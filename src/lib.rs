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
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

// Mã lỗi giống bản gốc.
const ERR_INVALID_HANDLE: c_int = -2;
const ERR_BUFFER_TOO_SMALL: c_int = -3;
const ERR_NOT_SUPPORTED: c_int = -5;
const ERR_NO_DEVICE: c_int = -19;
const ERR_USB: c_int = -1;

const REOPEN_INTERVAL: Duration = Duration::from_secs(2);
/// Số lần thử trong một sensorOpen / sensorCheckLic.
const OPEN_ATTEMPTS: u32 = 3;
const RETRY_DELAY: Duration = Duration::from_millis(300);
const REENUMERATE_TIMEOUT: Duration = Duration::from_secs(4);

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

/// struct tm của glibc x86_64/aarch64 (9 int + long tm_gmtoff + const char* tm_zone).
#[repr(C)]
struct Tm {
    tm_sec: c_int,
    tm_min: c_int,
    tm_hour: c_int,
    tm_mday: c_int,
    tm_mon: c_int,
    tm_year: c_int,
    tm_wday: c_int,
    tm_yday: c_int,
    tm_isdst: c_int,
    tm_gmtoff: std::ffi::c_long,
    tm_zone: *const std::ffi::c_char,
}

extern "C" {
    fn localtime_r(t: *const i64, out: *mut Tm) -> *mut Tm;
    fn getuid() -> c_uint;
}

/// "dd/MM/yyyy HH:mm:ss.mmm" theo GIỜ MÁY — cùng kiểu với log của HHH-Bridge để đối chiếu.
fn timestamp() -> String {
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default();
    let secs = now.as_secs() as i64;
    // SAFETY: localtime_r chỉ ghi vào `tm` do mình cấp; tm_zone trỏ vào bộ nhớ tĩnh của libc.
    let mut tm: Tm = unsafe { std::mem::zeroed() };
    if unsafe { localtime_r(&secs, &mut tm) }.is_null() {
        return format!("{secs}.{:03}", now.subsec_millis());
    }
    format!(
        "{:02}/{:02}/{} {:02}:{:02}:{:02}.{:03}",
        tm.tm_mday,
        tm.tm_mon + 1,
        tm.tm_year + 1900,
        tm.tm_hour,
        tm.tm_min,
        tm.tm_sec,
        now.subsec_millis()
    )
}

fn append_line(path: &std::path::Path, line: &str) -> bool {
    use std::io::Write;
    if std::fs::metadata(path).map(|m| m.len() > 1 << 20).unwrap_or(false) {
        let mut old = path.as_os_str().to_owned();
        old.push(".1");
        let _ = std::fs::rename(path, old);
    }
    std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)
        .and_then(|mut f| f.write_all(line.as_bytes()))
        .is_ok()
}

fn write_log(msg: &str) {
    let _g = lock(&LOG_LOCK);
    let line = format!("{} pid {} {}\n", timestamp(), std::process::id(), msg);
    let path = log_path();
    if append_line(&path, &line) {
        return;
    }
    // File do user khác tạo (vd. chạy run-test.sh/zkprobe bằng sudo -> chủ là root; /tmp có
    // sticky bit nên cũng không đổi tên được) -> ghi sang file riêng của user này.
    // SAFETY: getuid() không có điều kiện lỗi.
    let uid = unsafe { getuid() };
    let mut alt = path.into_os_string();
    alt.push(format!(".uid{uid}"));
    append_line(std::path::Path::new(&alt), &line);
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
    /// Các handle còn sống: (địa chỉ trả cho libzkfp, Sensor). libzkfp.so giữ g_hDevice SAU khi
    /// CloseDevice và thuật toán vẫn có thể gọi sensorCheckLic trên nó -> chỉ dùng handle có
    /// trong danh sách này. Giữ Arc (không phải con trỏ thô): sensorClose chạy song song với
    /// sensorCapture đang dở (app đóng thiết bị khi thread chụp chưa dừng hẳn) thì Sensor chỉ bị
    /// giải phóng khi lần chụp đó xong — trước đây là use-after-free, chết cả tiến trình app.
    live: Vec<(usize, Arc<Sensor>)>,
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
    /// Lần mở lại trước đã reset và thiết bị được nhận lại từ đầu: lần này không reset nữa, nếu
    /// không thì cứ reset -> biến mất -> reset mãi.
    just_reset: bool,
    got_image: bool,
}

/// Phiên vừa đóng đã hỏi khá lâu mà không được ảnh nào. Đầu đọc có thể kẹt ở trạng thái 0xEA mãi là
/// "chưa có tay", không có lỗi nào để nhận ra -> lần mở sau reset cổng USB.
static WAS_SILENT: AtomicBool = AtomicBool::new(false);
/// Số lần hỏi (~200 ms mỗi lần) từ ảnh cuối cùng: phiên chưa có ảnh nào / phiên đã từng có ảnh.
const SILENT_POLLS_NEW: u64 = 5;
const SILENT_POLLS_USED: u64 = 100;

/// 0xEA trả lời SAI ĐỘ DÀI (khác 1 byte) ~10 lần liên tiếp (~2 s, app hỏi mỗi ~200 ms): chắc
/// chắn là kẹt -> reset.
const ODD_LIMIT_BAD_LEN: u32 = 10;
/// Đúng 1 byte nhưng giá trị khác 0/1: chưa biết firmware có dùng giá trị khác cho trạng thái
/// hợp lệ nào không (vd. tay vẫn đặt sau khi đã gửi ảnh) -> chỉ reset khi kéo dài ~10 s, để
/// không reset liên tục khi người dùng để yên ngón tay.
const ODD_LIMIT_BAD_VALUE: u32 = 50;

pub struct Sensor {
    info: Info,
    inner: Mutex<Inner>,
    /// Đã sensorClose/sensorFree: lần chụp còn dở không được mở lại thiết bị nữa.
    closed: AtomicBool,
}

impl Sensor {
    /// Rút/cắm lại đầu đọc: mở lại đúng thiết bị (theo serial), tối đa mỗi 2 giây một lần.
    /// Luôn reset cổng USB trước (rút-cắm bằng phần mềm): chỉ gọi khi mất thiết bị / lỗi / kẹt,
    /// và trước đây mở lại mà không reset thì đầu đọc đang kẹt vẫn kẹt — người dùng phải rút
    /// cáp ra cắm lại mới chụp tiếp được.
    fn reopen(&self, inner: &mut Inner) {
        if self.closed.load(Ordering::SeqCst) || inner.last_reopen.elapsed() < REOPEN_INTERVAL {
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
            match Device::open(&d, !inner.just_reset) {
                Ok(dev) if dev.serial == self.info.serial || self.info.serial.is_empty() => {
                    log!("đã mở lại đầu đọc {}", dev.serial);
                    inner.dev = Some(dev);
                    inner.just_reset = false;
                    return;
                }
                Ok(dev) => dbg_log!("mở lại: bỏ qua đầu đọc khác SN {}", dev.serial),
                Err(e) => {
                    log!("mở lại lỗi: {e}");
                    inner.just_reset = !inner.just_reset && matches!(e, rusb::Error::NotFound);
                }
            }
        }
    }
}

impl Sensor {
    /// Nhả thiết bị NGAY, kể cả khi thread khác đang chụp dở (chờ lần chụp đó xong). Trước đây để
    /// lần chụp dở tự nhả sau -> app đóng rồi mở lại liền thì gặp "Resource busy".
    /// Không được giữ khoá GLOBAL khi gọi: reopen() giữ `inner` rồi mới lấy GLOBAL.
    fn shut(&self) {
        self.closed.store(true, Ordering::SeqCst);
        lock(&self.inner).dev = None;
    }

    fn force_reopen(&self, inner: &mut Inner) {
        inner.dev = None;
        inner.last_reopen = Instant::now().checked_sub(REOPEN_INTERVAL).unwrap_or(inner.last_reopen);
        self.reopen(inner);
    }
}

/// Đóng các handle còn sống đang giữ đúng thiết bị ở `loc`. CZKFPHelper::OpenDevice mà khởi tạo
/// thuật toán lỗi thì trả NULL nhưng KHÔNG gọi sensorClose: handle đó không ai đóng được nữa và
/// giữ interface USB tới khi thoát tiến trình -> mọi lần mở sau đều "Resource busy".
fn release_stale(loc: (u8, u8)) {
    let live: Vec<_> = lock(&GLOBAL).live.clone();
    for (p, s) in live {
        let same = lock(&s.inner).dev.as_ref().is_some_and(|d| d.location() == loc);
        if same {
            log!("sensorOpen: handle cũ chưa đóng còn giữ đầu đọc -> đóng nó");
            s.shut();
            lock(&GLOBAL).live.retain(|(q, _)| *q != p);
        }
    }
}

/// Mở đầu đọc thứ `index`. Chỉ reset cổng USB khi phiên trước chờ mãi không được ảnh nào hoặc lần mở
/// trước lỗi; lần thử cuối không reset, phòng máy/VM không chịu được reset.
fn open_device(index: c_int) -> Option<Device> {
    let index = usize::try_from(index).ok()?;
    let mut reset = WAS_SILENT.swap(false, Ordering::SeqCst);
    if reset {
        log!("sensorOpen: phiên trước chờ mãi không được ảnh nào -> reset cổng USB trước khi mở");
    }
    let mut failures = 0;
    // Reset xong thiết bị có thể biến mất rồi hiện lại với địa chỉ mới, udev cấp quyền trễ một chút.
    let mut returning: Option<Instant> = None;
    loop {
        let waiting = returning.is_some_and(|t| t.elapsed() < REENUMERATE_TIMEOUT);
        let ctx = context(&mut lock(&GLOBAL))?;
        let list = device::enumerate(&ctx).unwrap_or_default();
        let result = match list.get(index) {
            Some(d) => {
                release_stale((d.bus_number(), d.address()));
                Device::open(d, reset)
            }
            None => Err(rusb::Error::NoDevice),
        };
        match result {
            Ok(dev) => {
                if let Some(e) = dev.reset_error {
                    log!("sensorOpen: không reset được cổng USB: {e}");
                }
                return Some(dev);
            }
            Err(rusb::Error::NotFound) if reset => {
                log!("sensorOpen: reset xong đầu đọc được nhận lại từ đầu, chờ nó hiện ra");
                reset = false;
                returning = Some(Instant::now());
            }
            Err(rusb::Error::NoDevice | rusb::Error::NotFound | rusb::Error::Access) if waiting => {}
            Err(e) => {
                failures += 1;
                log!("sensorOpen({index}) lỗi (lần {failures}/{OPEN_ATTEMPTS}): {e}");
                if failures >= OPEN_ATTEMPTS || matches!(e, rusb::Error::Access) || list.is_empty() {
                    return None;
                }
                reset = failures + 1 < OPEN_ATTEMPTS;
            }
        }
        std::thread::sleep(RETRY_DELAY);
    }
}

/// Sensor của handle `h` nếu đó đúng là handle còn sống do sensorOpen cấp.
fn sensor(h: *mut c_void) -> Option<Arc<Sensor>> {
    if h.is_null() {
        return None;
    }
    lock(&GLOBAL).live.iter().find(|(p, _)| *p == h as usize).map(|(_, s)| Arc::clone(s))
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

/// Đóng mọi handle còn sót rồi giải phóng ngữ cảnh libusb (ZKFPM_Terminate).
#[no_mangle]
pub extern "C" fn sensorFree() -> c_int {
    guard(0, || {
        let stale = std::mem::take(&mut lock(&GLOBAL).live);
        for (_, s) in &stale {
            log!("sensorFree: handle chưa đóng -> đóng nó");
            s.shut();
        }
        drop(stale);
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
        let Some(dev) = open_device(index) else { return std::ptr::null_mut() };
        log!(
            "mở {} {} SN {} ({}x{} @{}dpi, thông số {}, firmware {:02x?})",
            dev.manufacturer,
            dev.model,
            dev.serial,
            dev.width,
            dev.height,
            dev.dpi,
            if dev.settings_from_eeprom { "từ EEPROM" } else { "MẶC ĐỊNH (EEPROM lạ)" },
            dev.firmware
        );
        if dev.stale > 0 {
            log!("đã dọn {} byte ảnh còn kẹt từ phiên trước", dev.stale);
        }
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
        let s = Arc::new(Sensor {
            info,
            inner: Mutex::new(Inner { dev: Some(dev), last_reopen: Instant::now(), idle_polls: 0, odd_polls: 0, just_reset: false, got_image: false }),
            closed: AtomicBool::new(false),
        });
        // Địa chỉ của Sensor trong Arc chỉ dùng làm SỐ định danh, không bao giờ deref.
        let p = Arc::as_ptr(&s) as *mut c_void;
        lock(&GLOBAL).live.push((p as usize, s));
        p
    })
}

#[no_mangle]
pub extern "C" fn sensorClose(h: *mut c_void) -> c_int {
    guard(ERR_INVALID_HANDLE, || {
        let mut g = lock(&GLOBAL);
        let Some(pos) = g.live.iter().position(|(p, _)| *p == h as usize) else {
            return ERR_INVALID_HANDLE;
        };
        let (_, s) = g.live.swap_remove(pos);
        drop(g);
        log!("sensorClose");
        s.shut();
        let inner = lock(&s.inner);
        let limit = if inner.got_image { SILENT_POLLS_USED } else { SILENT_POLLS_NEW };
        WAS_SILENT.store(inner.idle_polls >= limit, Ordering::SeqCst);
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
            Ok(Frame::Raw { got, count }) => {
                log!(
                    "đầu đọc gửi ẢNH THÔ {got} byte thay vì ảnh đã xử lý (lần {count} liên tiếp) -> đã đọc hết, đặt lại chế độ, {} ms",
                    t.elapsed().as_millis()
                );
                (0, None)
            }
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
        if ret > 0 {
            inner.got_image = true;
        }
        match odd {
            Some((len, value)) => {
                inner.odd_polls += 1;
                if inner.odd_polls == 1 {
                    log!("0xEA (có tay?) trả lời BẤT THƯỜNG: {len} byte, giá trị {value:#04x} — đầu đọc có thể đang kẹt");
                }
                let limit = if len == 1 { ODD_LIMIT_BAD_VALUE } else { ODD_LIMIT_BAD_LEN };
                if inner.odd_polls >= limit {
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
            // Lỗi giữa chừng (không phải rút cáp) thì mở lại NGAY: trước đây bị chặn bởi khoảng
            // 2 s tính từ lần mở trước -> mất thêm 2 s (~10 lần hỏi) không chụp được gì.
            s.force_reopen(&mut inner);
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
        Some(s) => int_param(&s, code),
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
            return write(&int_param(&s, code).to_le_bytes(), 4);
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
        // Thuật toán chỉ hỏi MỘT lần lúc khởi tạo, sai là OpenDevice hỏng hẳn -> phải cố trả lời.
        for attempt in 1..=OPEN_ATTEMPTS {
            match inner.dev.as_ref().map(|d| d.license_response(challenge)) {
                Some(Ok(v)) => return v as c_int,
                Some(Err(e)) => log!("sensorCheckLic({challenge:#x}) lỗi (lần {attempt}/{OPEN_ATTEMPTS}): {e}"),
                None => log!("sensorCheckLic({challenge:#x}): chưa mở lại được đầu đọc (lần {attempt}/{OPEN_ATTEMPTS})"),
            }
            if attempt < OPEN_ATTEMPTS {
                std::thread::sleep(RETRY_DELAY);
                s.force_reopen(&mut inner);
            }
        }
        ERR_USB
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn image_stats_mean_and_contrast() {
        assert_eq!(image_stats(&[]), (0, 0));
        assert_eq!(image_stats(&[128; 100]), (128, 0));
        // nửa 0 nửa 200: TB 100, σ 100
        let mut v = vec![0u8; 50];
        v.extend([200u8; 50]);
        assert_eq!(image_stats(&v), (100, 100));
    }

    #[test]
    fn timestamp_is_local_bridge_style() {
        // dd/MM/yyyy HH:mm:ss.mmm
        let t = timestamp();
        let b = t.as_bytes();
        assert_eq!(t.len(), 23, "{t}");
        assert_eq!((b[2], b[5], b[10], b[13], b[16], b[19]), (b'/', b'/', b' ', b':', b':', b'.'), "{t}");
        assert!(t[6..10].parse::<u32>().unwrap() >= 2024, "{t}");
    }

    #[test]
    fn unknown_handle_is_rejected() {
        assert!(sensor(std::ptr::null_mut()).is_none());
        assert!(sensor(0x1234 as *mut c_void).is_none());
        assert_eq!(sensorClose(0x1234 as *mut c_void), ERR_INVALID_HANDLE);
        assert_eq!(sensorCapture(0x1234 as *mut c_void, [0u8; 4].as_mut_ptr(), 4), ERR_INVALID_HANDLE);
    }
}
