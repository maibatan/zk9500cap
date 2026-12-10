//! libsilkidcap.so thay thế cho ZKFinger SDK 5.3 Linux (ZK10.0), điều khiển đầu đọc ZK9500.
//!
//! libzkfp.so của SDK nạp "libsilkidcap.so" theo tên (DT_NEEDED) và chỉ gọi 10 hàm sensor*
//! bên dưới. Bản gốc chỉ nhận cứng 1b55:0120 và nói giao thức của cảm biến đó; với ZK9500
//! (1b55:0124) nó đọc EEPROM ra 0 byte rồi tự đóng thiết bị. Thư viện này giữ NGUYÊN ABI
//! (chữ ký, mã tham số, mã lỗi — lấy từ objdump của bản gốc) nhưng nói giao thức ZK9500
//! (src/device.rs). libzkfp.so + libzkfinger10.so (thuật toán) giữ nguyên nên mẫu vân tay vẫn
//! là chuẩn ZK10, tương thích với mẫu tạo từ Windows.

pub mod device;

use device::{Device, Frame};
use rusb::Context;
use std::ffi::{c_int, c_uint, c_void};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{Mutex, MutexGuard};
use std::time::{Duration, Instant};

// Mã lỗi giống bản gốc.
const ERR_INVALID_HANDLE: c_int = -2;
const ERR_BUFFER_TOO_SMALL: c_int = -3;
const ERR_NOT_SUPPORTED: c_int = -5;
const ERR_NO_DEVICE: c_int = -19;
const ERR_USB: c_int = -1;

const REOPEN_INTERVAL: Duration = Duration::from_secs(2);

fn debug_enabled() -> bool {
    std::env::var_os("ZK9500CAP_DEBUG").is_some()
}

/// File log LUÔN ghi (không cần biến môi trường): app GUI (HHH-Bridge) không có terminal nên
/// stderr mất hết, mà "lúc chụp được lúc không" chỉ chẩn đoán được nếu biết mỗi lần chạm thư
/// viện đã thấy gì. Chỉ ghi sự kiện (mở/đóng, mỗi ảnh, lỗi) — không ghi từng lần hỏi 0xEA.
/// Đổi đường dẫn bằng ZK9500CAP_LOG; quá 1 MB thì đổi tên thành .1 rồi ghi file mới.
fn log_path() -> std::path::PathBuf {
    std::env::var_os("ZK9500CAP_LOG")
        .map(Into::into)
        .unwrap_or_else(|| "/tmp/zk9500cap.log".into())
}

static LOG_LOCK: Mutex<()> = Mutex::new(());

fn write_log(msg: &str) {
    use std::io::Write;
    let _g = lock(&LOG_LOCK);
    let path = log_path();
    if std::fs::metadata(&path).map(|m| m.len() > 1 << 20).unwrap_or(false) {
        let mut old = path.clone().into_os_string();
        old.push(".1");
        let _ = std::fs::rename(&path, old);
    }
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default();
    // Giờ UTC dạng HH:MM:SS.mmm — đủ để ghép với log của Bridge (Bridge ghi giờ địa phương).
    let (s, ms) = (now.as_secs(), now.subsec_millis());
    let line = format!(
        "{:02}:{:02}:{:02}.{:03}Z pid {} {}\n",
        s / 3600 % 24,
        s / 60 % 60,
        s % 60,
        ms,
        std::process::id(),
        msg
    );
    if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(&path) {
        let _ = f.write_all(line.as_bytes());
    }
}

/// Sự kiện quan trọng: luôn vào file log, và ra stderr khi bật ZK9500CAP_DEBUG.
macro_rules! log {
    ($($t:tt)*) => {{
        let m = format!($($t)*);
        if debug_enabled() { eprintln!("[zk9500cap] {m}"); }
        write_log(&m);
    }};
}

/// Chi tiết: chỉ khi bật ZK9500CAP_DEBUG (stderr + file log).
macro_rules! dbg_log {
    ($($t:tt)*) => {
        if debug_enabled() {
            let m = format!($($t)*);
            eprintln!("[zk9500cap] {m}");
            write_log(&m);
        }
    };
}

/// Độ sáng trung bình và độ tương phản (độ lệch chuẩn) của ảnh — ảnh "trắng trơn" (σ thấp) là
/// ngón đặt hờ/khô, thuật toán sẽ không trích được mẫu (ZKFP_ERR_EXTRACT_FP = -9).
fn image_stats(img: &[u8]) -> (u32, u32) {
    if img.is_empty() {
        return (0, 0);
    }
    let n = img.len() as f64;
    let sum: u64 = img.iter().map(|&b| b as u64).sum();
    let sq: u64 = img.iter().map(|&b| (b as u64) * (b as u64)).sum();
    let mean = sum as f64 / n;
    let var = (sq as f64 / n - mean * mean).max(0.0);
    (mean.round() as u32, var.sqrt().round() as u32)
}

/// Mọi hàm xuất ra C đều đi qua đây: panic không được phép vượt ranh giới FFI.
fn guard<T>(fallback: T, f: impl FnOnce() -> T) -> T {
    catch_unwind(AssertUnwindSafe(f)).unwrap_or(fallback)
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|p| p.into_inner())
}

// ── Trạng thái toàn cục ─────────────────────────────────────────────────────────────

struct Global {
    ctx: Option<Context>,
    /// Địa chỉ các handle còn sống. libzkfp.so giữ g_hDevice SAU khi CloseDevice và thuật
    /// toán vẫn có thể gọi sensorCheckLic trên nó -> chỉ deref con trỏ có trong danh sách này.
    live: Vec<usize>,
}

static GLOBAL: Mutex<Global> = Mutex::new(Global { ctx: None, live: Vec::new() });

fn context(g: &mut Global) -> Option<Context> {
    if g.ctx.is_none() {
        match Context::new() {
            Ok(c) => g.ctx = Some(c),
            Err(e) => {
                dbg_log!("libusb init lỗi: {e}");
                return None;
            }
        }
    }
    g.ctx.clone()
}

fn device_count() -> c_int {
    let ctx = match context(&mut lock(&GLOBAL)) {
        Some(c) => c,
        None => return 0,
    };
    device::enumerate(&ctx).map(|v| v.len() as c_int).unwrap_or(0)
}

// ── Handle trả cho libzkfp.so ───────────────────────────────────────────────────────

/// Thông tin cố định của đầu đọc, giữ lại để vẫn trả lời được tham số khi đang mở lại.
#[derive(Clone)]
struct Info {
    vid: u16,
    pid: u16,
    width: u16,
    height: u16,
    dpi: u32,
    manufacturer: String,
    model: String,
    serial: String,
    custom: [u8; 16],
}

struct Inner {
    dev: Option<Device>,
    last_reopen: Instant,
    /// Số lần hỏi 0xEA ra "chưa có tay" kể từ ảnh trước (chỉ để ghi log).
    idle_polls: u64,
    /// Số lần LIÊN TIẾP 0xEA trả lời bất thường; đủ ODD_LIMIT thì coi đầu đọc kẹt -> reset.
    odd_polls: u32,
}

/// ~2 giây hỏi liên tục (app hỏi mỗi ~200 ms) mà 0xEA vẫn trả lời bất thường.
const ODD_LIMIT: u32 = 10;

pub struct Sensor {
    info: Info,
    inner: Mutex<Inner>,
}

impl Sensor {
    /// Rút/cắm lại đầu đọc: mở lại đúng thiết bị (theo serial), tối đa mỗi 2 giây một lần.
    /// Luôn reset cổng USB trước (rút-cắm bằng phần mềm): chỉ gọi khi mất thiết bị / lỗi / kẹt,
    /// và trước đây mở lại mà không reset thì đầu đọc đang kẹt vẫn kẹt — người dùng phải rút
    /// cáp ra cắm lại mới chụp tiếp được.
    fn reopen(&self, inner: &mut Inner) {
        if inner.last_reopen.elapsed() < REOPEN_INTERVAL {
            return;
        }
        inner.last_reopen = Instant::now();
        inner.dev = None;
        inner.odd_polls = 0;
        let ctx = match context(&mut lock(&GLOBAL)) {
            Some(c) => c,
            None => return,
        };
        let list = match device::enumerate(&ctx) {
            Ok(l) => l,
            Err(e) => {
                log!("mở lại: liệt kê USB lỗi: {e}");
                return;
            }
        };
        if list.is_empty() {
            log!("mở lại: KHÔNG thấy đầu đọc 1b55:0124 trên USB (rút cáp / chập chờn / VM nhả thiết bị?)");
            return;
        }
        for d in list {
            match Device::open(&d, true) {
                Ok(dev) if dev.serial == self.info.serial || self.info.serial.is_empty() => {
                    log!("đã mở lại đầu đọc {}", dev.serial);
                    inner.dev = Some(dev);
                    return;
                }
                Ok(dev) => dbg_log!("mở lại: bỏ qua đầu đọc khác SN {}", dev.serial),
                Err(e) => log!("mở lại lỗi: {e}"),
            }
        }
    }
}

/// Chỉ trả về &Sensor nếu con trỏ đúng là handle còn sống do sensorOpen cấp.
fn sensor<'a>(h: *mut c_void) -> Option<&'a Sensor> {
    if h.is_null() || !lock(&GLOBAL).live.contains(&(h as usize)) {
        return None;
    }
    // SAFETY: địa chỉ nằm trong `live` <=> Box<Sensor> chưa bị sensorClose giải phóng.
    Some(unsafe { &*(h as *const Sensor) })
}

// ── 10 hàm mà libzkfp.so nhập từ libsilkidcap.so ────────────────────────────────────

/// 0 nếu có ít nhất một đầu đọc; -19 nếu không (libzkfp đổi thành ZKFP_ERR_INIT = -2).
#[no_mangle]
pub extern "C" fn sensorInit() -> c_int {
    guard(ERR_NO_DEVICE, || {
        let n = device_count();
        dbg_log!("sensorInit: {n} đầu đọc ZK9500");
        if n > 0 { 0 } else { ERR_NO_DEVICE }
    })
}

#[no_mangle]
pub extern "C" fn sensorGetCount() -> c_int {
    guard(0, device_count)
}

/// Giải phóng ngữ cảnh libusb nếu không còn handle nào mở (ZKFPM_Terminate).
#[no_mangle]
pub extern "C" fn sensorFree() -> c_int {
    guard(0, || {
        let mut g = lock(&GLOBAL);
        if g.live.is_empty() {
            g.ctx = None;
        }
        0
    })
}

#[no_mangle]
pub extern "C" fn sensorOpen(index: c_int) -> *mut c_void {
    guard(std::ptr::null_mut(), || {
        let ctx = match context(&mut lock(&GLOBAL)) {
            Some(c) => c,
            None => return std::ptr::null_mut(),
        };
        let list = match device::enumerate(&ctx) {
            Ok(l) => l,
            Err(e) => {
                dbg_log!("liệt kê USB lỗi: {e}");
                return std::ptr::null_mut();
            }
        };
        let Some(d) = usize::try_from(index).ok().and_then(|i| list.get(i)) else {
            dbg_log!("sensorOpen({index}): chỉ có {} đầu đọc", list.len());
            return std::ptr::null_mut();
        };
        let dev = match Device::open(d, false) {
            Ok(dev) => dev,
            Err(e) => {
                log!("sensorOpen({index}) lỗi: {e}");
                return std::ptr::null_mut();
            }
        };
        log!(
            "mở {} {} SN {} ({}x{} @{}dpi, thông số {})",
            dev.manufacturer,
            dev.model,
            dev.serial,
            dev.width,
            dev.height,
            dev.dpi,
            if dev.settings_from_eeprom { "từ EEPROM" } else { "MẶC ĐỊNH (EEPROM lạ)" }
        );
        let info = Info {
            vid: dev.vid,
            pid: dev.pid,
            width: dev.width,
            height: dev.height,
            dpi: dev.dpi,
            manufacturer: dev.manufacturer.clone(),
            model: dev.model.clone(),
            serial: dev.serial.clone(),
            custom: dev.custom,
        };
        let s = Box::new(Sensor {
            info,
            inner: Mutex::new(Inner { dev: Some(dev), last_reopen: Instant::now(), idle_polls: 0, odd_polls: 0 }),
        });
        let p = Box::into_raw(s) as *mut c_void;
        lock(&GLOBAL).live.push(p as usize);
        p
    })
}

#[no_mangle]
pub extern "C" fn sensorClose(h: *mut c_void) -> c_int {
    guard(ERR_INVALID_HANDLE, || {
        let mut g = lock(&GLOBAL);
        let Some(pos) = g.live.iter().position(|&p| p == h as usize) else {
            return ERR_INVALID_HANDLE;
        };
        g.live.swap_remove(pos);
        drop(g);
        log!("sensorClose");
        // SAFETY: vừa gỡ khỏi `live` nên không ai khác còn lấy được con trỏ này.
        drop(unsafe { Box::from_raw(h as *mut Sensor) });
        0
    })
}

/// Một lần thử chụp, không chặn. Trả số byte ảnh (rộng x cao) khi có ngón tay, 0 khi chưa có,
/// âm khi lỗi. Tham số thứ 3 bị bỏ qua có chủ đích: CZKFPHelper::AcquireTemplate KHÔNG nạp
/// thanh ghi edx trước khi gọi (giá trị rác) — bản gốc cũng luôn chép rộng x cao byte.
#[no_mangle]
pub extern "C" fn sensorCapture(h: *mut c_void, buf: *mut u8, _size: c_int) -> c_int {
    guard(ERR_USB, || {
        let Some(s) = sensor(h) else { return ERR_INVALID_HANDLE };
        if buf.is_null() {
            return ERR_INVALID_HANDLE;
        }
        let mut inner = lock(&s.inner);
        if inner.dev.is_none() {
            s.reopen(&mut inner);
        }
        let idle = inner.idle_polls;
        let Some(dev) = inner.dev.as_mut() else { return ERR_NO_DEVICE };
        let t = Instant::now();
        let mut odd = None;
        let (ret, mut err) = match dev.capture() {
            Ok(Frame::Image(img)) => {
                // SAFETY: libzkfp cấp buffer rộng x cao (kiểm tra ở AcquireTemplateImage /
                // ZKFPM_AcquireFingerprint), đúng bằng img.len().
                unsafe { std::ptr::copy_nonoverlapping(img.as_ptr(), buf, img.len()) };
                let (mean, sigma) = image_stats(img);
                log!(
                    "chụp OK {} byte, {} ms, sáng TB {mean}, tương phản σ {sigma}{} (sau {idle} lần hỏi chưa có tay)",
                    img.len(),
                    t.elapsed().as_millis(),
                    if sigma < 20 { " — ẢNH NHẠT: ngón đặt hờ/khô/bẩn, mặt kính bẩn?" } else { "" }
                );
                (img.len() as c_int, None)
            }
            Ok(Frame::NoFinger) => (0, None),
            Ok(Frame::Odd { len, value }) => {
                odd = Some((len, value));
                (0, None)
            }
            Ok(Frame::Incomplete { got, drained, error }) => {
                log!(
                    "có tay nhưng ảnh THIẾU: {got}/{} byte sau {} ms ({}), đã dọn {drained} byte rác trên EP 0x82",
                    s.info.width as usize * s.info.height as usize,
                    t.elapsed().as_millis(),
                    error.map(|e| e.to_string()).unwrap_or_else(|| "gói ngắn".into())
                );
                (0, None)
            }
            Err(e) => (if matches!(e, rusb::Error::NoDevice) { ERR_NO_DEVICE } else { ERR_USB }, Some(e)),
        };
        if ret == 0 {
            inner.idle_polls += 1;
        } else {
            inner.idle_polls = 0;
        }
        match odd {
            Some((len, value)) => {
                inner.odd_polls += 1;
                if inner.odd_polls == 1 {
                    log!("0xEA (có tay?) trả lời BẤT THƯỜNG: {len} byte, giá trị {value:#04x} — đầu đọc có thể đang kẹt");
                }
                if inner.odd_polls >= ODD_LIMIT {
                    log!("0xEA bất thường {} lần liên tiếp -> coi đầu đọc kẹt, reset USB", inner.odd_polls);
                    err = Some(rusb::Error::Other);
                }
            }
            None => {
                if inner.odd_polls > 0 && err.is_none() {
                    log!("0xEA trả lời bình thường trở lại sau {} lần bất thường", inner.odd_polls);
                }
                inner.odd_polls = 0;
            }
        }
        if let Some(e) = err {
            log!("chụp lỗi USB: {e} sau {} ms -> mở lại đầu đọc ngay", t.elapsed().as_millis());
            inner.dev = None;
            // Lỗi giữa chừng (không phải rút cáp) thì mở lại NGAY: trước đây bị chặn bởi khoảng
            // 2 s tính từ lần mở trước -> mất thêm 2 s (~10 lần hỏi) không chụp được gì.
            inner.last_reopen = Instant::now().checked_sub(REOPEN_INTERVAL).unwrap_or(inner.last_reopen);
            s.reopen(&mut inner);
        }
        ret
    })
}

fn int_param(s: &Sensor, code: c_int) -> c_int {
    let i = &s.info;
    match code {
        1 => i.width as c_int,
        2 => i.height as c_int,
        3 => i.dpi as c_int,
        4 => 7,
        5 | 6 | 107 | 200 | 201 | 1016 | 2001..=2003 => 0,
        106 => i.width as c_int * i.height as c_int,
        1015 => (i.vid as u32 | (i.pid as u32) << 16) as c_int,
        2004 => -1,
        _ => ERR_NOT_SUPPORTED,
    }
}

/// Mã: 1 rộng, 2 cao, 3 dpi, 106 rộng x cao, 1015 VID|PID<<16 ...
#[no_mangle]
pub extern "C" fn sensorGetParameter(h: *mut c_void, code: c_int) -> c_int {
    guard(ERR_USB, || match sensor(h) {
        Some(s) => int_param(s, code),
        None => ERR_INVALID_HANDLE,
    })
}

fn is_int_code(code: c_int) -> bool {
    matches!(code, 1..=7 | 101..=107 | 200..=201 | 1002..=1016 | 2001..=2004)
}

/// ZKFPM_GetParameters đi thẳng xuống đây. Số nguyên: 4 byte LE. Chuỗi: 1101 hãng, 1102 model,
/// 1103 serial (không kèm NUL trong *size, như bản gốc), 1104 = 16 byte custom SN.
#[no_mangle]
pub extern "C" fn sensorGetParameterEx(
    h: *mut c_void,
    code: c_int,
    buf: *mut u8,
    size: *mut c_int,
) -> c_int {
    guard(ERR_USB, || {
        let Some(s) = sensor(h) else { return ERR_INVALID_HANDLE };
        if buf.is_null() || size.is_null() {
            return ERR_INVALID_HANDLE;
        }
        // SAFETY: con trỏ do ZKFPM_GetParameters của người gọi cấp, *size là dung lượng buf.
        let cap = unsafe { *size };
        let write = |bytes: &[u8], reported: usize| -> c_int {
            unsafe {
                std::ptr::copy_nonoverlapping(bytes.as_ptr(), buf, bytes.len());
                *size = reported as c_int;
            }
            0
        };
        if is_int_code(code) {
            if cap < 4 {
                return ERR_BUFFER_TOO_SMALL;
            }
            return write(&int_param(s, code).to_le_bytes(), 4);
        }
        let text = match code {
            1101 => &s.info.manufacturer,
            1102 => &s.info.model,
            1103 => &s.info.serial,
            1104 => {
                if cap < 16 {
                    return ERR_BUFFER_TOO_SMALL;
                }
                return write(&s.info.custom, 16);
            }
            _ => return ERR_NOT_SUPPORTED,
        };
        let len = text.len();
        if (cap as usize) < len || cap < 0 {
            return ERR_BUFFER_TOO_SMALL;
        }
        if (cap as usize) > len {
            let mut z = text.as_bytes().to_vec();
            z.push(0);
            write(&z, len)
        } else {
            write(text.as_bytes(), len)
        }
    })
}

/// Tham số ghi (đèn/còi/...) chưa có ý nghĩa trên ZK9500 -> nhận và bỏ qua để
/// ZKFPM_SetParameters không báo lỗi.
#[no_mangle]
pub extern "C" fn sensorSetParameter(h: *mut c_void, code: c_int, value: c_int) -> c_int {
    guard(ERR_USB, || {
        if sensor(h).is_none() {
            return ERR_INVALID_HANDLE;
        }
        dbg_log!("sensorSetParameter({code}, {value}) bỏ qua");
        0
    })
}

#[no_mangle]
pub extern "C" fn sensorSetParameterEx(
    h: *mut c_void,
    code: c_int,
    buf: *const u8,
    size: c_int,
) -> c_int {
    guard(ERR_USB, || {
        if h.is_null() || buf.is_null() {
            return ERR_INVALID_HANDLE;
        }
        if !is_int_code(code) || code == 1015 || code == 1016 {
            return ERR_NOT_SUPPORTED;
        }
        if size < 4 {
            return ERR_BUFFER_TOO_SMALL;
        }
        // SAFETY: size >= 4 byte do người gọi cấp.
        let value = unsafe { std::ptr::read_unaligned(buf as *const c_int) };
        sensorSetParameter(h, code, value)
    })
}

/// Callback bản quyền của thuật toán (libzkfp: BIOKEY_SET_CHECK_CALLBACK -> CheckValue ->
/// sensorCheckLic(g_hDevice, challenge, ptr)). Trả nguyên 4 byte firmware trả lời.
#[no_mangle]
pub extern "C" fn sensorCheckLic(h: *mut c_void, challenge: c_uint, _ptr: *mut c_void) -> c_int {
    guard(ERR_USB, || {
        let Some(s) = sensor(h) else { return ERR_INVALID_HANDLE };
        let mut inner = lock(&s.inner);
        if inner.dev.is_none() {
            s.reopen(&mut inner);
        }
        let Some(dev) = inner.dev.as_ref() else { return ERR_NO_DEVICE };
        match dev.license_response(challenge) {
            Ok(v) => v as c_int,
            Err(e) => {
                log!("sensorCheckLic({challenge:#x}) lỗi: {e}");
                ERR_USB
            }
        }
    })
}
