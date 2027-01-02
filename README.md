# zk9500cap

`libsilkidcap.so` thay thế cho **ZKFinger SDK 5.3 Linux (ZK10.0)**, để đầu đọc vân tay
**ZKTeco ZK9500 (USB `1b55:0124`)** chạy được trên Linux.

`libsilkidcap.so` gốc trong SDK chỉ nhận cứng `1b55:0120`. Nó đọc EEPROM của ZK9500 bằng
những lệnh mà ZK9500 trả về 0 byte, nên `ZKFPM_OpenDevice` luôn trả NULL. Thư viện này giữ
nguyên ABI mà `libzkfp.so` gọi, nhưng nói giao thức của ZK9500. `libzkfp.so` và
`libzkfinger10.so` (thuật toán) **giữ nguyên**, nên mẫu vân tay vẫn là chuẩn ZK10 và tương
thích với mẫu tạo trên Windows.

## ABI (lấy từ objdump libzkfp.so / libsilkidcap.so gốc)

| Hàm | Ghi chú |
|---|---|
| `int sensorInit(void)` | 0 nếu có đầu đọc, -19 nếu không |
| `int sensorGetCount(void)` | |
| `int sensorFree(void)` | |
| `void* sensorOpen(int index)` | NULL nếu lỗi |
| `int sensorClose(void* h)` | |
| `int sensorCapture(void* h, u8* buf, int size)` | không chặn chờ; >0 = số byte ảnh, 0 = chưa có tay. `size` là rác khi gọi từ `AcquireTemplate`, nên bỏ qua |
| `int sensorGetParameter(void* h, int code)` | 1 rộng, 2 cao, 3 dpi, 106 rộng×cao, 1015 VID\|PID<<16 |
| `int sensorGetParameterEx(h, code, buf, int* size)` | số nguyên 4 byte; 1101 hãng, 1102 model, 1103 serial, 1104 custom 16 byte |
| `int sensorSetParameterEx(h, code, buf, size)` | nhận rồi bỏ qua |
| `int sensorCheckLic(h, u32 challenge, void*)` | callback bản quyền của thuật toán, chuyển xuống firmware |

## Giao thức ZK9500

Giải mã từ USBPcap khi chạy `libzkfp.dll` trên Windows. Mọi lệnh là vendor control trên EP0,
riêng ảnh đi qua bulk IN `0x82`.

| Bước | Lệnh |
|---|---|
| Mở | `SET_CONFIGURATION 1`, claim if 0, OUT `0xE0`, OUT `0x80` + 16 byte 0, bulk IN 4 byte |
| EEPROM | IN `0xE7` wIndex=địa chỉ, 1 byte mỗi lần. `0x30..0x3b` = exposure, gain R/G1/G2/B, checksum (u16 LE); `0x70..0x75` = LED Main1/2, Side1/2, Anti1/2 |
| LED | OUT `0xE1` wValue=`(mức<<8)\|1` wIndex=`0..5` |
| CMOS | OUT `0xE3` wValue=gain, wIndex=`a5 a6`(R) `a3 a4`(G1) `a9 aa`(G2) `a7 a8`(B); exposure: wIndex 3 = byte cao, 4 = byte thấp |
| Bật chụp | OUT `0xE1`: (1, `0x53`), (0, `0x32`), (1, `0x31`), (3, `0x30`) |
| Có tay? | IN `0xEA` 1 byte: `01` = có ngón tay, ảnh đang chờ trên EP `0x82` |
| Ảnh | bulk IN `0x82`, 112500 byte = 300×375 ảnh xám 8 bit. Đây đã là ảnh cuối, trùng từng byte với ảnh `libzkfp.dll` đưa cho thuật toán |
| Ảnh thô | GPIO `0x31` = 1: firmware xử lý rồi gửi 300×375. GPIO `0x31` = 0: gửi nguyên cảm biến 1600×1200 = 1920000 byte (plugin Windows dùng cho firmware cũ, xem GPIO IN `0x55`: byte đầu > 4 hoặc byte sau > 0 là tự xử lý được) |
| Bản quyền | IN `0xF3` wValue=challenge>>16 wIndex=challenge&0xffff, 4 byte, u32 LE |
| Đóng | OUT `0xE1` wValue 0, wIndex `0x15`, `0x30`, `0x31` |

## Build (WSL Ubuntu)

```bash
scripts/build.sh        # dist/libsilkidcap.so, dist/zkprobe, dist/zkfp-selftest + unit test
scripts/wsl-smoke.sh    # libzkfp.so thật + thư viện này, không cần thiết bị (Init phải ra -2)
scripts/package-vm.sh   # ~/Downloads/zk9500-test.tar.gz để thử trên máy có đầu đọc
```

Thư viện link động `libusb-1.0.so.0` của hệ thống và cần **glibc ≥ 2.34** (Ubuntu 22.04+).
Không dùng feature `vendored-libusb` cho bản phát hành: build trên glibc ≥ 2.38 thì libusb kéo
theo `__isoc23_*` (GLIBC_2.38).

## Log

Thư viện **luôn** ghi sự kiện vào `/tmp/zk9500cap.log` (đổi bằng `ZK9500CAP_LOG`, quá 1 MB thì
đổi tên thành `.1`; không ghi được — vd. file do `sudo` tạo — thì ghi sang `/tmp/zk9500cap.log.uid<uid>`): mở/đóng/mở lại đầu đọc, mỗi ảnh chụp được (thời gian, độ sáng, độ tương
phản σ), ảnh thiếu/lệch khung, lỗi USB. Giờ ghi theo giờ máy, cùng kiểu log của HHH-Bridge. `ZK9500CAP_DEBUG=1` thêm chi tiết và
in cả ra stderr.

Đọc log khi "lúc chụp được lúc không":

| Thấy trong log | Nghĩa |
|---|---|
| không có dòng nào lúc chạm tay | firmware (0xEA) không báo có ngón tay: ngón khô/đặt hờ, mặt kính bẩn, hoặc đầu đọc |
| `chụp OK … σ < 20 — ẢNH NHẠT` | có ảnh nhưng quá nhạt, thuật toán sẽ trả -9 (không trích được mẫu) |
| `ảnh THIẾU` / `chụp lỗi USB` / `mở lại` | đường USB rớt gói: cáp, hub, cổng, hoặc USB passthrough của máy ảo |
| `gửi ẢNH THÔ 1920000 byte` | đầu đọc không vào chế độ ảnh đã xử lý; thư viện đọc hết ảnh đó rồi đặt lại chế độ, lần hỏi sau có ảnh đúng |
| `0xEA … BẤT THƯỜNG` rồi `reset USB` | đầu đọc kẹt (trả lời lệnh "có tay?" sai dạng); thư viện tự reset cổng USB như rút-cắm lại |
| `mở lại: KHÔNG thấy đầu đọc` | thiết bị biến mất khỏi USB của máy (VM bị host lấy lại thiết bị / rớt nguồn) — phải xử lý ở máy thật |

## Xử lý ảnh hỏng

Ảnh thiếu (timeout giữa chừng, gói ngắn, overflow) thì phần còn lại nằm trên EP `0x82` và
thành đầu của ảnh sau. Vì vậy sau mỗi ảnh hỏng, và ngay sau khi mở thiết bị, thư viện đọc bỏ
hết dữ liệu còn kẹt. Ba ảnh hỏng liên tiếp thì coi như lỗi USB và mở lại thiết bị ngay (không
chờ 2 giây như khi rút cáp).

Đầu đọc kẹt: `0xEA` trả lời khác "1 byte 0/1" thì trước đây bị coi là "chưa có tay" nên
`AcquireFingerprint` trả -8 mãi, phải rút cáp cắm lại. Trả sai độ dài 10 lần liên tiếp (~2 giây), hoặc đúng 1
byte nhưng giá trị lạ 50 lần liên tiếp (~10 giây, phòng giá trị hợp lệ chưa biết khi để yên
tay), thì coi là kẹt. Mọi lần mở lại sau lỗi đều reset cổng USB trước (`libusb_reset_device`).

## Mở / đóng

- `sensorClose` nhả USB ngay, kể cả khi thread khác đang chụp dở, và lần chụp dở đó không mở lại thiết bị nữa.
- `CZKFPHelper::OpenDevice` khởi tạo thuật toán lỗi (`Init zkfinger10 failed`) thì trả NULL mà không gọi
  `sensorClose`. `sensorOpen` và `sensorFree` tự đóng các handle bị bỏ rơi đó; nếu không, mọi lần mở sau đều
  `Resource busy` cho tới khi thoát tiến trình.
- `sensorOpen` chỉ reset cổng USB khi phiên trước chờ mãi không được ảnh nào (đầu đọc có thể kẹt mà vẫn trả lời
  `0xEA` = "chưa có tay"), hoặc khi lần mở trước lỗi. Thử tối đa 3 lần, lần cuối không reset.
- Trước khi reset luôn đọc hết EP `0x82`. Log máy thật 02/01/2027: đầu đọc gửi ảnh thô, bản cũ đọc dở (`Overflow`) rồi
  reset giữa chừng -> `0xEA` vẫn báo có tay nhưng không gửi byte nào, vài giây sau đầu đọc rớt khỏi USB.
- `sensorCheckLic` lỗi cũng thử lại tối đa 3 lần: thuật toán chỉ hỏi một lần, lúc mở đầu đọc lần đầu trong tiến trình.
