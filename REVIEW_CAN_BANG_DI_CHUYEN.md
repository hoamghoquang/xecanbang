# Checklist Test & Các Bước Còn Lại (`Carbonfix`)

Nhánh: `Carbonfix` (`Core/Src/main.c` đã fix xong Bước 1–4, build 0 lỗi / 0 cảnh báo).

---

## 1. Phần cần bạn test thực tế & điền kết quả
> Nạp ST-Link (`pio run -t upload` — tắt nguồn motor hoặc bấm giữ/thả `RESET` nếu báo `unable to connect`), sau đó test 4 mục dưới đây:

| Tình huống test | Cần quan sát | Kết quả thực tế (bạn điền) |
|---|---|---|
| **1. Đứng yên 10–15 s** (không bấm phím) | Có đứng ổn không? Có trôi về tiến hay lùi không? | |
| **2. Giữ `W` (Tiến) 2–3 s rồi thả** | Đi có mượt không? Giữ lâu có tăng tốc dần rồi ngã không? Lúc thả có bật ngã ngược hay lao tiếp không? | |
| **3. Giữ `S` (Lùi) 2–3 s rồi thả** | Có lùi được không hay vẫn đơ/yếu? So với tiến mạnh hay yếu hơn? | |
| **4. Giữ `A` / `D` (Quẹo)** | Quẹo có bị giật hay đổ không? | |

**Thông số bổ sung (nếu có cắm ST-Link xem Live Expressions — không bắt buộc):**
- Điện áp pin lúc test: `... V` | Mặt sàn: `...`
- Đứng yên ít trôi nhất: `gocX ≈ ...°`, `buGocTuDong ≈ ...°`
- Khi giữ `W`: `tocDoUocLuong ≈ ...`, `gocX ≈ ...°`, `heSoTinCanBang ≈ ...`
- Khi giữ `S`: `tocDoUocLuong ≈ ...`, `gocX ≈ ...°`, `heSoTinCanBang ≈ ...`

---

## 2. Các bước còn lại chưa làm (làm tiếp dựa trên kết quả mục 1)

| Nếu test mục 1 gặp lỗi này | Việc sẽ làm tiếp |
|---|---|
| **Chạy 20% hơi yếu / 1 chiều lùi vẫn ì hoặc đơ** | 1) Chỉnh lại tâm `gocCanBangDeg` hoặc nhích `DRIVE_FWD/BACK_SPEED_PWM` (`230–260`).<br>2) Nếu vẫn yếu: làm **Bước 0 + Bước 6** — thêm phím test đo bảng 4 số vùng chết (trái/phải × tiến/lùi) ở 18 kHz rồi bù đối xứng khi chạy 2 bánh. |
| **Giữ nút > 3 s vẫn tăng tốc dần / trôi mất kiểm soát** | Tăng `DRIVE_HOLD_DECAY` (`0.8f → 1.5f`), hoặc làm **Bước 5** — hiệu chuẩn lệch gyro X lúc khởi động + dò lại `gocCanBangDeg` + tăng mượt `tau` lọc góc lên `0.6 s` khi chạy. |
| **Đang chạy bị rung/lắc** | Hạ `KP_DRIVE` (`55 → 48–50`), tăng nhẹ `KD_DRIVE` (`2.8 → 3.1`). |
| **Thả nút bị bật ngã ngược** | Giảm `DRIVE_BRAKE_TILT_DEG` (`2.2 → 1.5`) và `DRIVE_STOP_RATE` (`1200 → 700`). |
| **Thả nút vẫn lao tới** | Tăng `KP_HOLD` (`62 → 70`) và `DRIVE_BRAKE_TILT_DEG` (`2.2 → 2.6`). |
| **Vùng chết quá lớn (`> 250–300`) ở 18 kHz** | Cân nhắc hạ tần số PWM xuống `4–8 kHz` (cần tune lại PID đứng yên). |

---

## 3. Xem biến Live & chỉnh nóng 8 thông số ngay trên điều khiển Bluetooth
- Mở [dieu_khien_xe.bat](dieu_khien_xe.bat) (Windows) hoặc `python3 dieukhien_linux.py` (Linux):
  - Dòng `Live BT` cập nhật 5 lần/giây (`X=gocX D=gocDat C=trim B=buTuDong K=gocLai V=tocDo H=tinCay L/R=PWM U=khanCap S=trangThai`).
  - Dòng `Thong so` hiện đủ 8 thông số đang chạy trên xe.
- **Phím chỉnh nóng không cần nạp lại:** bấm `1..8` chọn mục → bấm **`-`** (giảm) hoặc **`+`** (tăng, hỗ trợ cả phím `+` bên Numpad và phím `=/+`) → bấm `0` về mặc định → bấm `P` lưu cả Live + 8 thông số vào `bt_log.txt`:
  - `1:C` (`gocCanBangDeg`, ±0.1°) | `2:KP` (`kpChay`, ±2) | `3:KD` (`kdChay`, ±0.2) | `4:KH` (`kpGiu`, ±2)
  - `5:SP` (`tocDoChayPwm`, ±20) | `6:DT` (`gocChayMax`, ±0.2°) | `7:BT` (`gocPhanhMax`, ±0.2°) | `8:DC` (`heSoGiamLau`, ±0.2)
- *(Hoặc dùng [xem_bien_stlink.bat](xem_bien_stlink.bat) khi cắm ST-Link trên bàn.)*
