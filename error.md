# Báo Cáo Review Code & Trạng Thái Sửa Lỗi (`xecanbang`)

Ngày cập nhật: 2026-11-29  
File chính: `Core/Src/main.c`, `dieu_khien_xe.ps1`, `dieukhien_linux.py`

---

## Trạng thái hiện tại trong `Core/Src/main.c`

### 1. Đã ổn định / đã xử lý xong
- **Cân bằng đứng yên (`0fdb8ef — ổn_ktroi_chuacontrol`):** giữ nguyên 100% (`KP_ONE = 90`, `KD_ONE = 3.8`, `WHEEL_SWITCH_MS = 100U`, `KP_TWO = 50`, `KD_TWO = 2.5`, `IDLE_SPEED_KP = 0.0018`, `IDLE_TRIM_KI = 0.0015`, `FILTER_TAU_S = 0.20f`, `MOTOR_LIMIT = 1000`).
- **Tự bật dậy (`Standup_RunPID`), đèn `PC13`, phím ngắt/bật motor `Z`/`Y`, rớt Bluetooth nguồn:** đã xử lý ổn định.

### 2. Chế độ di chuyển mới: Chạy êm 20% + Hãm tỉ lệ nghịch theo thời gian + Giữ gồng 100%
- **Tách riêng 3 trạng thái rõ ràng:**
  1. **Đứng yên:** dùng nguyên bộ cân bằng 1 bánh cũ (`KP_ONE = 90 / KD_ONE = 3.8`, `IDLE_SPEED_KP = 0.0018`).
  2. **Chạy chậm 20% (`KP_DRIVE = 55`, `KD_DRIVE = 2.8`):**
     - Tốc độ mục tiêu cố định **20%** (`DRIVE_FWD_SPEED_PWM = 200`, `DRIVE_BACK_SPEED_PWM = 200` trên thang `1000`), tăng tốc êm trong `~0.4s` (`DRIVE_SPEED_RATE = 500`).
     - **Giảm góc tỉ lệ nghịch theo thời gian giữ nút (`driveHoldSec`):** `holdScale = max(0.25, 1 / (1 + 0.8 * t))`. Lúc mới bấm cho phép nghiêng tối đa `2.0°`, giữ `1s` hạ còn `~1.1°`, giữ `2s` còn `~0.76°`, giữ lâu kẹp ở `0.5°` để chạy đều, không tích gia tốc.
     - **Tự hãm ngay khi vượt 20%:** nếu tốc độ ước lượng `|signedSpeed| > 200`, hệ thống lập tức nghiêng ngược tối đa `±2.2°` (`DRIVE_BRAKE_TILT_DEG`) để kìm tốc về đúng `20%`.
     - **Ưu tiên cân bằng (`balanceTrust`):** nghiêng quá `3.0° → 6.0°` hoặc lắc quá `50°/s → 110°/s` sẽ tự hạ lệnh chạy/quẹo về `0%`.
  3. **Giữ gồng phanh khi thả nút / cứu ngã (`KP_HOLD = 62`, `KD_HOLD = 3.2`):**
     - Mở trần công suất lên **100% (`MOTOR_LIMIT = 1000`)** thay vì kẹp `850` như trước, giúp lực gồng dừng và cứu ngã đủ mạnh, dứt khoát.
     - Khi tốc độ giảm dưới `6%` (`DRIVE_STOP_DONE_PWM = 60`) hoặc hết `650 ms`, nội suy mượt `driveBlend` về đứng cân bằng 1 bánh cũ.

---

## Trạng thái build & hạn chế còn tồn đọng
- **Build (`pio run`):** thành công **0 lỗi / 0 cảnh báo** (`RAM: 1.9% / 384 B`, `Flash: 24.9% / 16328 B`). Chờ cắm ST-Link nạp (`pio run -t upload`).
- **Hạn chế phần cứng / cần tinh chỉnh nhẹ sau khi test thực tế:**
  1. **Không có Encoder đo tốc độ bánh thật:** tốc độ `20%` vẫn ước lượng từ PWM trung bình `idleSpeedPwm`; nếu `200` hơi yếu không đủ thắng ma sát tĩnh L298N ở `18 kHz` thì nhích `DRIVE_FWD_SPEED_PWM` / `DRIVE_BACK_SPEED_PWM` lên `230–250`, nếu giữ lâu thấy chạy hơi nhanh thì tăng `DRIVE_HOLD_DECAY` lên `1.2f`.
  2. **Xoay vòng nhẹ (yaw) khi đứng cân bằng 1 bánh:** do đổi bánh theo đồng hồ `100 ms` và chưa dùng trục `gz` khóa hướng (giữ nguyên để không ảnh hưởng cảm giác cân bằng cũ).
