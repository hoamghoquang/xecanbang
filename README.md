# Xe Tự Cân Bằng 2 Bánh (`xecanbang`)

Dự án xe tự cân bằng 2 bánh dùng **STM32F103C8T6 (Blue Pill)**, cảm biến **MPU6050**, mạch cầu H **L298N** và module Bluetooth **HC-05** (build & nạp bằng PlatformIO / STM32Cube HAL).

---

## 1. Sơ đồ phần cứng & chân kết nối
| Thiết bị | Chân trên STM32F103C8T6 | Ghi chú |
|---|---|---|
| **MPU6050 (I2C1)** | `PB6` (SCL), `PB7` (SDA) | `100 kHz`, gắn ngược `180°` |
| **Motor trái (L298N)** | `PA0` (`TIM2_CH1` PWM), `PB12` / `PB13` (chiều) | PWM `18 kHz` (`PSC=3, ARR=999`) |
| **Motor phải (L298N)** | `PA1` (`TIM2_CH2` PWM), `PB14` / `PB15` (chiều) | PWM `18 kHz` (`PSC=3, ARR=999`) |
| **HC-05 (USART2)** | `PA2` (TX), `PA3` (RX), `PA4` (STATE, tùy chọn) | `9600 baud`, MAC `00:26:01:03:05:82` |
| **LED báo Bluetooth** | `PC13` (active-LOW) | Tắt: chưa kết nối \| Nháy `1s`: mới nối \| Sáng luôn: đã kết nối |

---

## 2. Cơ chế hoạt động chính (`Core/Src/main.c`)
- **Vòng điều khiển `5 ms` (`200 Hz`):** đọc `ay, az, gx` từ MPU6050, lọc bù góc (`FILTER_TAU_S = 0.20s` khi đứng/chạy, `0.80s` khi bật dậy).
- **Đứng yên cân bằng:**
  - Lệch `< 2.5°`: luân phiên 1 bánh mỗi `100 ms` (`KP_ONE = 90`, `KD_ONE = 3.8`).
  - Lệch `>= 2.5°` hoặc quẹo tại chỗ: bật 2 bánh (`KP_TWO = 50`, `KD_TWO = 2.5`).
  - Chống trôi dịu (`IDLE_SPEED_KP = 0.0018`, `IDLE_TRIM_KI = 0.0015`).
- **Di chuyển chậm 20% + hãm tỉ lệ nghịch + gồng phanh 100%:**
  - Chạy cố định **2 bánh** (`KP_DRIVE = 55`, `KD_DRIVE = 2.8`), tốc độ hành trình mục tiêu **20%** (`DRIVE_FWD/BACK_SPEED_PWM = 200`).
  - Giữ nút càng lâu, góc nghiêng chạy giảm tỉ lệ nghịch `1 / (1 + 0.8 * t)` (tối thiểu `0.25x = 0.5°`); nếu vượt tốc `20%` sẽ tự nghiêng ngược tối đa `±2.2°` để hãm giữ nguyên tốc độ.
  - **Ưu tiên cân bằng (`balanceTrust`):** nghiêng `> 3.0° → 6.0°` hoặc lắc `> 50°/s → 110°/s` tự hạ lệnh chạy/quẹo về `0%`.
  - **Giữ gồng dừng (`KP_HOLD = 62`, `KD_HOLD = 3.2`):** mở toàn bộ **100% công suất (`MOTOR_LIMIT = 1000`)** để gồng phanh và cứu ngã dứt khoát.
- **Tự bật dậy (`Standup_RunPID`):** nghiêng `>= 25°` → nghỉ `1s` → lấy đà ngược `150 ms` (`500 PWM`) → nghỉ đệm `25 ms` → tăng lực mượt `40 ms` → PID 2 bánh (`KP = 45`, `KD = 2.0`, giới hạn `850 PWM`), xong khi góc `<= 5°` và `|rate| <= 80°/s`.
- **Ngắt động cơ an toàn:** phím `Z` tắt motor (`tatDongCo = 1`) không ngắt Bluetooth, phím `Y` bật lại.

---

## 3. Bảng thông số chính (`Core/Src/main.c`)
| Nhóm | Thông số | Giá trị hiện tại |
|---|---|---|
| **Góc & ngưỡng** | `BALANCE_TRIM_DEFAULT_DEG` (`gocCanBangDeg`) | `-1.5f` (chỉnh được qua Live Expressions) |
| | `REACT_ANGLE_DEG` / `RELEASE_ANGLE_DEG` | `0.2f` / `0.1f` |
| | `TWO_WHEEL_ANGLE_DEG` / `FALL_ANGLE_DEG` | `2.5f` / `25.0f` |
| | `WHEEL_SWITCH_MS` | `100U` (`100 ms`) |
| **PID đứng yên** | `KP_ONE` / `KD_ONE` | `90.0f` / `3.8f` |
| | `KP_TWO` / `KD_TWO` | `50.0f` / `2.5f` |
| **PID chạy & gồng** | `KP_DRIVE` / `KD_DRIVE` | `55.0f` / `2.8f` |
| | `KP_HOLD` / `KD_HOLD` | `62.0f` / `3.2f` |
| **Lái 20% & hãm** | `DRIVE_TILT_DEG` / `DRIVE_BRAKE_TILT_DEG` | `2.0f` / `2.2f` |
| | `DRIVE_FWD_SPEED_PWM` / `DRIVE_BACK_SPEED_PWM` | `200.0f` / `200.0f` |
| | `DRIVE_SPEED_KP` / `DRIVE_SPEED_RATE` / `DRIVE_STOP_RATE` | `0.010f` / `500.0f` / `1200.0f` |
| | `DRIVE_HOLD_DECAY` / `DRIVE_HOLD_MIN_SCALE` | `0.8f` / `0.25f` |
| | `DRIVE_SAFE_ANGLE_DEG` → `DRIVE_LIMIT_ANGLE_DEG` | `3.0f` → `6.0f` |
| | `DRIVE_SAFE_RATE_DPS` → `DRIVE_LIMIT_RATE_DPS` | `50.0f` → `110.0f` |
| | `TURN_PWM_MAX` / `TURN_PWM_RATE` | `70.0f` / `500.0f` |
| **Bật dậy** | `KP_STANDUP` / `KD_STANDUP` / `STANDUP_PWM_LIMIT` | `45.0f` / `2.0f` / `850` |

---

## 4. Hướng dẫn tinh chỉnh nhanh khi xe bị ngã (`Core/Src/main.c`)
> Nguyên tắc: mỗi lần chỉ chỉnh **1 thông số** để dễ quan sát tác dụng.

| Kiểu ngã thực tế | Thông số cần chỉnh | Cách chỉnh gợi ý |
|---|---|---|
| **1. Vừa bấm chạy đã chúi ngã ngay** (giật lúc mới bắt đầu) | `DRIVE_TILT_DEG`, `DRIVE_SPEED_RATE` | Giảm `DRIVE_TILT_DEG`: `2.0f` → `1.5f` (hoặc `1.3f`)<br>Giảm `DRIVE_SPEED_RATE`: `500.0f` → `350.0f` |
| **2. Chạy được 1–2 giây rồi tăng tốc dần và ngã** | `DRIVE_HOLD_DECAY`, `DRIVE_FWD/BACK_SPEED_PWM` | Tăng `DRIVE_HOLD_DECAY`: `0.8f` → `1.5f` (hãm nhanh hơn)<br>Giảm `DRIVE_FWD/BACK_SPEED_PWM`: `200.0f` → `150.0f` |
| **3. Vừa thả nút thì bật ngã ngược ra sau** (phanh gắt quá) | `DRIVE_BRAKE_TILT_DEG`, `DRIVE_STOP_RATE` | Giảm `DRIVE_BRAKE_TILT_DEG`: `2.2f` → `1.5f`<br>Giảm `DRIVE_STOP_RATE`: `1200.0f` → `700.0f` |
| **4. Thả nút mà xe vẫn lao tới rồi ngã** (phanh yếu quá) | `KP_HOLD`, `KD_HOLD`, `DRIVE_BRAKE_TILT_DEG` | Tăng `KP_HOLD`: `62.0f` → `70.0f` (`KD_HOLD`: `3.2f` → `3.6f`)<br>Tăng `DRIVE_BRAKE_TILT_DEG`: `2.2f` → `2.6f` |
| **5. Đang chạy bị rung/lắc qua lại rồi đổ** (dư gain 2 bánh) | `KP_DRIVE`, `KD_DRIVE` | Hạ `KP_DRIVE`: `55.0f` → `48.0f`–`50.0f`<br>Tăng nhẹ `KD_DRIVE`: `2.8f` → `3.1f` |
| **6. Nghiêng nhiều mới chịu cứu cân bằng** | `DRIVE_SAFE_ANGLE_DEG`, `DRIVE_LIMIT_ANGLE_DEG` | Hạ `DRIVE_SAFE_ANGLE_DEG`: `3.0f` → `2.2f`<br>Hạ `DRIVE_LIMIT_ANGLE_DEG`: `6.0f` → `4.5f` |
| **7. Chỉ ngã 1 chiều** (ví dụ tiến hay chúi còn lùi yếu) | `BALANCE_TRIM_DEFAULT_DEG` (`gocCanBangDeg`) | Nhích từng `0.2°` (`-1.5f` → `-1.3f` hoặc `-1.7f`) cho tới khi 2 chiều cân lực |
| **8. Mức 20% hơi yếu, không đủ thắng ma sát tĩnh L298N** | `DRIVE_FWD_SPEED_PWM`, `DRIVE_BACK_SPEED_PWM` | Nhích nhẹ từ `200.0f` lên `230.0f`–`250.0f` |

---

## 5. Build, nạp firmware & điều khiển

### Build & nạp (PlatformIO + ST-Link)
```powershell
pio run
pio run -t upload
```
> Nếu ST-Link báo `Error: init mode failed (unable to connect to the target)`: tắt nguồn motor hoặc bấm giữ/thả nút `RESET` trên Blue Pill ngay lúc nạp.

### Điều khiển Bluetooth
- **Windows:** chạy [dieu_khien_xe.bat](dieu_khien_xe.bat) (tự dò cổng Outgoing COM của HC-05 theo MAC `002601030582` qua [dieu_khien_xe.ps1](dieu_khien_xe.ps1)).
- **Linux:** chạy `python3 dieukhien_linux.py` ([dieukhien_linux.py](dieukhien_linux.py)).
- **Phím tắt:** `W/A/S/D` (hoặc phím mũi tên trên Linux) để di chuyển, `Z` ngắt động cơ (giữ Bluetooth), `Y` bật lại động cơ, `Q`/`ESC` thoát.
