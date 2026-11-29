/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

#include "main.h"
#include "stm32f1xx_hal.h"

/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PTD */
typedef enum {
  BALANCE_STARTING = 0,
  BALANCE_RUNNING = 1,
  BALANCE_MPU_ERROR = 3,
  BALANCE_LOOP_LATE = 4,
  BALANCE_INIT_ERROR = 5,
  BALANCE_PAUSED = 6,
  BALANCE_STANDING_UP = 7
} BalanceStatus;
/* USER CODE END PTD */

/* USER CODE BEGIN PD */

// Góc cân bằng (mặc định -1.5°; biến gocCanBangDeg chỉnh trực tiếp qua Live Expressions)
#define BALANCE_TRIM_DEFAULT_DEG -1.5f
#define BALANCE_TRIM_DEG (gocCanBangDeg)
#define REACT_ANGLE_DEG 0.2f
#define RELEASE_ANGLE_DEG 0.1f
#define TWO_WHEEL_ANGLE_DEG 2.5f
#define FALL_ANGLE_DEG                                                         \
  25.0f // Lệch quá ngưỡng này -> tạm nghỉ rồi bật dậy bằng PID
#define PAUSE_DURATION_MS                                                      \
  1000U // Thời gian chờ xe nằm yên trước khi bật dậy (ms)
#define WHEEL_SWITCH_MS 100U

#define MOTOR_LIMIT 1000
#define INTEGRAL_LIMIT 50.0f

// PID bật dậy 2 bánh (lấy đà ngược -> nghỉ đệm chống sụt áp -> bật bằng PID)
#define STANDUP_BACKSWING_MS 150U // Thời gian lấy đà ngược (ms), đặt 0 để tắt
#define STANDUP_BACKSWING_PWM 500 // PWM lấy đà ngược (0..MOTOR_LIMIT)
#define STANDUP_SWITCH_DEAD_MS                                                 \
  25U // Nghỉ đệm (ms) trước khi đảo chiều để tránh sốc dòng sụt áp
#define STANDUP_RAMP_MS                                                        \
  40U                    // Tăng dần lực bật trong 40ms tránh sập nguồn/lỗi I2C
#define KP_STANDUP 45.0f // Lực dựng xe theo góc lệch
#define KI_STANDUP 0.0f  // Để 0 khi mới chỉnh, tăng nhẹ nếu nằm lì
#define KD_STANDUP 2.0f  // Hãm đà khi xe lên gần 0° để không lật ngược
#define STANDUP_PWM_LIMIT                                                      \
  850 // Giới hạn PWM khi bật dậy (tránh sụt áp pin khi có tải)
#define STANDUP_INTEGRAL_LIMIT 300.0f
#define STANDUP_DONE_ANGLE                                                     \
  5.0f // Góc <= 5° và tốc độ <= 80°/s -> chuyển về cân bằng
#define STANDUP_DONE_RATE 80.0f
#define STANDUP_TIMEOUT_MS 1500U // Quá 1.5s chưa dựng được -> nghỉ rồi thử lại
#define STANDUP_FILTER_TAU_S                                                   \
  0.80f // Tin gyro hơn lúc bật dậy để tránh nhiễu gia tốc

#if STANDUP_PWM_LIMIT < 1 || STANDUP_PWM_LIMIT > MOTOR_LIMIT
#error "STANDUP_PWM_LIMIT must be between 1 and MOTOR_LIMIT"
#endif
#if PAUSE_DURATION_MS < 1 || STANDUP_TIMEOUT_MS < 1
#error "Wait and standup timeout durations must be positive"
#endif

// PID một bánh (lệch < TWO_WHEEL_ANGLE_DEG) - khớp lực với bộ 2 bánh (~2x)
#define KP_ONE 90.0f
#define KI_ONE 0.0f
#define KD_ONE 3.8f

// PID hai bánh (lệch từ TWO_WHEEL_ANGLE_DEG đến FALL_ANGLE_DEG & quẹo tại chỗ)
#define KP_TWO 50.0f
#define KI_TWO 0.0f
#define KD_TWO 2.5f

// PID hai bánh tách riêng khi chạy (êm) và khi gồng dừng (chắc) - Bước 2 (D1)
#define KP_DRIVE 55.0f
#define KD_DRIVE 2.8f
#define KP_HOLD 62.0f
#define KD_HOLD 3.2f

// Chống trôi dịu khi đứng yên (đúng bản 0fdb8ef ổn, không trôi) + đóng băng
// tự bù 1s sau khi dừng để không bị lệch trim - Bước 1 (D3)
#define IDLE_SPEED_TAU_S 0.25f   // Lọc mượt tốc độ bánh ước lượng
#define IDLE_SPEED_KP 0.0018f    // Nghiêng ngược rất dịu để hãm trôi êm
#define IDLE_SPEED_MAX_TILT 1.8f // Góc hãm trôi tối đa (độ)
#define IDLE_TRIM_KI                                                           \
  0.0015f // Tự bù góc cân bằng rất chậm khi hơi lệch trọng tâm
#define IDLE_TRIM_MAX_DEG 1.5f    // Giới hạn tự bù (±1.5°)
#define IDLE_TRIM_ACTIVE_DEG 5.0f // Chỉ tự bù khi xe đang đứng thẳng (< 5°)
#define IDLE_TRIM_ACTIVE_RATE 40.0f
#define IDLE_TRIM_HOLD_OFF_MS                                                  \
  1000U // Chờ 1s sau khi dừng hẳn mới cho phép tự bù trọng tâm trở lại

// Vòng điều khiển và bộ lọc góc
#define CONTROL_PERIOD_MS 5U
#define CONTROL_MAX_LATE_MS 15U
#define MPU_READ_TIMEOUT_MS 4U
#define FILTER_TAU_S 0.20f
#define MPU_MOUNT_OFFSET_DEG 180.0f

// Chiều điều khiển và chiều lắp motor
#define CONTROL_SIGN 1.0f
#define LEFT_MOTOR_SIGN 1
#define RIGHT_MOTOR_SIGN 1

// MPU6050
#define RAD_TO_DEG 57.2957795f
#define MPU_ADDR_AD0_LOW (0x68U << 1)
#define MPU_ADDR_AD0_HIGH (0x69U << 1)
#define MPU_WHO_AM_I 0x75U
#define MPU_PWR_MGMT_1 0x6BU
#define MPU_SMPLRT_DIV 0x19U
#define MPU_CONFIG 0x1AU
#define MPU_GYRO_CONFIG 0x1BU
#define MPU_ACCEL_CONFIG 0x1CU
#define MPU_ACCEL_XOUT_H 0x3BU
#define MPU_GYRO_SCALE 65.5f

// Điều khiển Bluetooth (HC-05: TXD -> PA3, RXD -> PA2, 9600 baud)
// Bước 3 (Phương án 1): vòng tốc độ ngoài (20%) -> góc nghiêng trong (±2.0°)
// + giảm góc tỉ lệ nghịch khi giữ lâu + gồng phanh 100% + ưu tiên cân bằng mượt (D5)
#define BT_BAUD_RATE 9600U
#define BT_TELEMETRY_MS 200U // Gửi biến live qua Bluetooth mỗi 200ms (5Hz, không chặn PID)
#define BT_TX_BUF_SIZE 112U
#define BT_TIMEOUT_MS                                                          \
  250U // Lệnh quá 250ms không còn mới -> bỏ qua ngay (realtime)
#define DRIVE_TILT_DEG                                                         \
  2.0f // Góc nghiêng tối đa lúc bắt đầu chạy (±2.0° là GIỚI HẠN, không giữ cứng)
#define DRIVE_BRAKE_TILT_DEG                                                   \
  2.2f // Góc nghiêng ngược tối đa khi hãm quá tốc hoặc gồng dừng
#define DRIVE_FWD_SPEED_PWM                                                    \
  200.0f // Tốc độ hành trình tiến mục tiêu 20% (200/1000)
#define DRIVE_BACK_SPEED_PWM                                                   \
  200.0f // Tốc độ hành trình lùi mục tiêu 20% (200/1000)
#define DRIVE_SPEED_KP                                                         \
  0.010f // Sai số tốc độ -> góc đặt (0.01 * 200 = 2.0°; vượt 20% -> hãm ngay)
#define DRIVE_SPEED_RATE                                                       \
  500.0f // Ramp mượt tốc độ mục tiêu 0 -> 20% trong ~0.4s
#define DRIVE_STOP_RATE                                                        \
  1200.0f // Hạ tốc mục tiêu về 0 trong ~0.17s -> phanh êm, bỏ timer phanh cứng
#define DRIVE_HOLD_DECAY                                                       \
  0.8f // Giữ nút càng lâu, trần góc chạy giảm tỉ lệ nghịch: 1 / (1 + 0.8 * s)
#define DRIVE_HOLD_MIN_SCALE                                                   \
  0.25f // Mức trần nhỏ nhất khi giữ lâu (25% của 2° = 0.5°)
#define DRIVE_STOP_DONE_PWM                                                    \
  60.0f // Bánh chậm dưới 6% -> chuyển mượt về đứng cân bằng 1 bánh
#define DRIVE_STOP_MAX_MS 650U // Thời gian gồng dừng tối đa sau khi thả nút (ms)
#define DRIVE_SAFE_ANGLE_DEG                                                   \
  3.0f // Nghiêng <= 3°: chạy đủ; lớn hơn bắt đầu giảm lệnh nhường cân bằng
#define DRIVE_LIMIT_ANGLE_DEG                                                  \
  6.0f // Nghiêng >= 6°: hạ lệnh chạy về 0% -> gồng 100% cứu cân bằng ngay
#define DRIVE_SAFE_RATE_DPS                                                    \
  50.0f // Lắc <= 50°/s: bình thường; lớn hơn bắt đầu giảm lệnh chạy
#define DRIVE_LIMIT_RATE_DPS                                                   \
  110.0f // Lắc >= 110°/s: hạ lệnh chạy về 0% ngay để chống té
#define DRIVE_SIGN -1.0f
#define TURN_PWM_MAX                                                           \
  70.0f // Giảm lực quẹo trái/phải (7%/bánh) để quẹo êm, đỡ lố
#define TURN_PWM_RATE 500.0f // Tăng giảm lực quẹo mượt hơn, không giật đầu xe
#define TURN_SIGN -1.0f
#define DRIVE_ABORT_ANGLE 12.0f
#define DRIVE_ABORT_RATE 220.0f
#define BALANCE_RESERVE_PWM 950.0f

// LED báo kết nối Bluetooth trên PC13 (Blue Pill: mức LOW là SÁNG, HIGH là TẮT)
// Chưa kết nối: TẮT | Vừa kết nối (1s): NHÁY NHANH | Thành công: SÁNG LUÔN
#define BT_STATE_PORT GPIOA
#define BT_STATE_PIN GPIO_PIN_4
#define BT_LED_PORT GPIOC
#define BT_LED_PIN GPIO_PIN_13
#define BT_LED_ACTIVE_LOW                                                      \
  1 // Blue Pill PC13: 1 = LOW sáng (để sáng hẳn khi kết nối)
#define BT_LED_ON_STATE (BT_LED_ACTIVE_LOW ? GPIO_PIN_RESET : GPIO_PIN_SET)
#define BT_LED_OFF_STATE (BT_LED_ACTIVE_LOW ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define BT_LED_BLINK_MS 100U          // Tốc độ nháy khi đang kết nối (ms)
#define BT_LED_CONNECT_BLINK_MS 1000U // Nháy trong 1 giây rồi sáng xanh luôn
#define BT_CONNECTED_TIMEOUT_MS 2000U

// PA0 = PWM trái, PA1 = PWM phải
// PB12/PB13 = chiều trái, PB14/PB15 = chiều phải
#define PWM_PRESCALER 3U
#define PWM_PERIOD 999U
#define MOTOR_INPUT_PINS (GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15)
#define MOTOR_ENABLE_PINS (GPIO_PIN_0 | GPIO_PIN_1)

/* USER CODE END PD */

/* USER CODE BEGIN PM */
/* USER CODE END PM */

I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
volatile float gocThoMPU;
volatile float gocTrongLuc;
volatile uint32_t soMauMPU;
volatile uint32_t soLoiMPU;
volatile uint32_t loiI2C;

volatile float gocX = 0.0f;
volatile float tocDoGocX = 0.0f;
volatile int16_t lenhMotor = 0;
volatile BalanceStatus trangThai = BALANCE_STARTING;

volatile char lenhBluetooth = 'S';
volatile uint32_t soByteBluetooth;
volatile uint32_t soLoiBluetooth;
volatile uint32_t lastBluetoothMs;
volatile uint32_t lastBluetoothRxMs;
volatile uint32_t soLenhBluetoothHopLe;
volatile uint8_t daKetNoiBluetooth;
volatile uint8_t tatDongCo = 0U;
volatile float gocCanBangDeg = BALANCE_TRIM_DEFAULT_DEG;
volatile float kpChay = KP_DRIVE;
volatile float kdChay = KD_DRIVE;
volatile float kpGiu = KP_HOLD;
volatile float tocDoChayPwm = DRIVE_FWD_SPEED_PWM;
volatile float gocChayMax = DRIVE_TILT_DEG;
volatile float gocPhanhMax = DRIVE_BRAKE_TILT_DEG;
volatile float heSoGiamLau = DRIVE_HOLD_DECAY;
volatile uint8_t mucChinhThongSo = 1U;
volatile float gocDat = BALANCE_TRIM_DEFAULT_DEG;
volatile float buGocTuDong = 0.0f;
volatile float nghiengDieuKhien;
volatile float lenhQuay;
volatile float heSoTinCanBang = 1.0f;
volatile float tocDoUocLuong = 0.0f;
volatile uint8_t uuTienCanBang;
volatile int16_t lenhTrai;
volatile int16_t lenhPhai;

volatile uint32_t thoiGianDungMs;

static uint16_t mpuAddress;
volatile uint32_t demLanGiat;
static uint32_t standupSinceMs;
static float standupIntegral;
static int8_t standupLiftDir;
static uint32_t pausedSinceMs;
static bool seedAngle;
static int8_t correctionSide = 0;
static bool balanceWithLeft = true;
static uint32_t lastWheelSwitchMs;
static float integralPWM;
static uint32_t lastControlMs;
static bool btWasConnected;
static bool btLedOn;
static uint32_t btLedLastMs;
static uint32_t btConnectedSinceMs;
static float driveSpeedCmd;
static float driveBlend;
static float driveHoldSec;
static int8_t driveHoldDir;
static bool btStopping;
static uint32_t btStopSinceMs;
static bool hasDrivenOnce;
static uint32_t lastDriveActiveMs;
static float idleSpeedPwm;
static char btTxBuf[BT_TX_BUF_SIZE];
static volatile uint8_t btTxIdx;
static volatile uint8_t btTxLen;
static volatile uint8_t btSendParams = 1U;
static uint8_t btTelemetryCount;
static uint32_t lastTelemetryMs;
/* USER CODE END PV */

void SystemClock_Config(void);
void Error_Handler(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void Bluetooth_Init(void);

/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
static float WrapAngle(float angle) {
  while (angle > 180.0f) {
    angle -= 360.0f;
  }
  while (angle < -180.0f) {
    angle += 360.0f;
  }
  return angle;
}

static void Motor_Stop(void) {
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0U);
  htim2.Instance->EGR = TIM_EGR_UG;

  HAL_GPIO_WritePin(GPIOB, MOTOR_INPUT_PINS, GPIO_PIN_RESET);

  lenhMotor = 0;
  lenhTrai = 0;
  lenhPhai = 0;
  idleSpeedPwm = 0.0f;
  tocDoUocLuong = 0.0f;
}

static void Motor_SetWheel(int16_t command, int sign, uint32_t channel,
                           uint16_t pin1, uint16_t pin2,
                           volatile int16_t *previous) {
  if (command == 0 && *previous == 0) {
    return;
  }

  if (command == 0 || (command > 0 && *previous < 0) ||
      (command < 0 && *previous > 0)) {
    // Khi đảo chiều, ngắt PWM bánh này trong một chu kỳ điều khiển.
    __HAL_TIM_SET_COMPARE(&htim2, channel, 0U);
    htim2.Instance->EGR = TIM_EGR_UG;
    HAL_GPIO_WritePin(GPIOB, pin1 | pin2, GPIO_PIN_RESET);
    *previous = 0;
    return;
  }

  if (*previous == 0) {
    uint32_t highPin = command * sign > 0 ? pin1 : pin2;
    uint32_t lowPin = command * sign > 0 ? pin2 : pin1;

    GPIOB->BSRR = (lowPin << 16U) | highPin;
  }

  uint32_t magnitude = (uint32_t)(command > 0 ? command : -command);
  uint32_t compare = magnitude * (PWM_PERIOD + 1U) / MOTOR_LIMIT;

  __HAL_TIM_SET_COMPARE(&htim2, channel, compare);
  *previous = command;
}

static void Motor_SetLeft(int16_t command) {
  Motor_SetWheel(command, LEFT_MOTOR_SIGN, TIM_CHANNEL_1, GPIO_PIN_12,
                 GPIO_PIN_13, &lenhTrai);
}

static void Motor_SetRight(int16_t command) {
  Motor_SetWheel(command, RIGHT_MOTOR_SIGN, TIM_CHANNEL_2, GPIO_PIN_14,
                 GPIO_PIN_15, &lenhPhai);
}

static void UpdateCorrectionSide(float error) {
  int8_t side = correctionSide;

  if (error >= REACT_ANGLE_DEG) {
    side = 1;
  } else if (error <= -REACT_ANGLE_DEG) {
    side = -1;
  } else if (fabsf(error) <= RELEASE_ANGLE_DEG || error * side < 0.0f) {
    side = 0;
  }

  correctionSide = side;
}

static void Motor_Set(int16_t common, int16_t turn, bool useTwoWheels) {
  // Đổi lượt theo thời gian khi đứng yên 1 bánh, không chặn vòng PID 5 ms.
  uint32_t now = HAL_GetTick();
  uint32_t periods = (now - lastWheelSwitchMs) / WHEEL_SWITCH_MS;
  if (periods > 0U) {
    lastWheelSwitchMs += periods * WHEEL_SWITCH_MS;
    if ((periods & 1U) != 0U) {
      balanceWithLeft = !balanceWithLeft;
    }
  }

  if (useTwoWheels) {
    Motor_SetLeft((int16_t)(common + turn));
    Motor_SetRight((int16_t)(common - turn));
  } else if (balanceWithLeft) {
    // Ngắt bánh nghỉ trước khi cấp PWM cho bánh đến lượt.
    Motor_SetRight(0);
    Motor_SetLeft((int16_t)(common + turn));
  } else {
    Motor_SetLeft(0);
    Motor_SetRight((int16_t)(common - turn));
  }

  lenhMotor = common;
}

static bool MPU_Write(uint8_t reg, uint8_t value) {
  return HAL_I2C_Mem_Write(&hi2c1, mpuAddress, reg, I2C_MEMADD_SIZE_8BIT,
                           &value, 1U, 20U) == HAL_OK;
}

static int16_t ReadSigned16(const uint8_t *bytes) {
  return (int16_t)(((uint16_t)bytes[0] << 8U) | bytes[1]);
}

static bool MPU_Read(float *angle, float *rate) {
  uint8_t raw[10];

  if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET ||
      HAL_I2C_Mem_Read(&hi2c1, mpuAddress, MPU_ACCEL_XOUT_H,
                       I2C_MEMADD_SIZE_8BIT, raw, sizeof(raw),
                       MPU_READ_TIMEOUT_MS) != HAL_OK) {
    loiI2C = HAL_I2C_GetError(&hi2c1);
    ++soLoiMPU;
    return false;
  }

  int16_t ay = ReadSigned16(&raw[2]);
  int16_t az = ReadSigned16(&raw[4]);
  int16_t gx = ReadSigned16(&raw[8]);

  if (ay == 0 && az == 0) {
    ++soLoiMPU;
    return false;
  }

  gocThoMPU = atan2f((float)ay, (float)az) * RAD_TO_DEG;
  gocTrongLuc = WrapAngle(gocThoMPU - MPU_MOUNT_OFFSET_DEG);
  ++soMauMPU;

  *angle = gocTrongLuc;
  *rate = (float)gx / MPU_GYRO_SCALE;
  return true;
}

static bool MPU_Init(void) {
  uint8_t id;
  HAL_Delay(100U);

  mpuAddress = MPU_ADDR_AD0_LOW;
  if (HAL_I2C_IsDeviceReady(&hi2c1, mpuAddress, 2U, 10U) != HAL_OK) {
    mpuAddress = MPU_ADDR_AD0_HIGH;
    if (HAL_I2C_IsDeviceReady(&hi2c1, mpuAddress, 2U, 10U) != HAL_OK) {
      return false;
    }
  }

  if (HAL_I2C_Mem_Read(&hi2c1, mpuAddress, MPU_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,
                       &id, 1U, 20U) != HAL_OK ||
      id != 0x68U || !MPU_Write(MPU_PWR_MGMT_1, 0x80U)) {
    return false;
  }

  HAL_Delay(100U);

  if (!MPU_Write(MPU_PWR_MGMT_1, 0x01U) || !MPU_Write(MPU_CONFIG, 0x03U) ||
      !MPU_Write(MPU_SMPLRT_DIV, 0x03U) || !MPU_Write(MPU_GYRO_CONFIG, 0x08U) ||
      !MPU_Write(MPU_ACCEL_CONFIG, 0x00U)) {
    return false;
  }

  HAL_Delay(100U);
  return true;
}

static float Clamp(float value, float limit) {
  return fmaxf(-limit, fminf(value, limit));
}

static float ClampRange(float value, float minValue, float maxValue) {
  return fmaxf(minValue, fminf(value, maxValue));
}

static void Bluetooth_Clear(void) {
  uint32_t interruptMask = __get_PRIMASK();
  __disable_irq();
  lenhBluetooth = 'S';
  __set_PRIMASK(interruptMask);

  nghiengDieuKhien = 0.0f;
  lenhQuay = 0.0f;
  heSoTinCanBang = 1.0f;
  driveSpeedCmd = 0.0f;
  driveBlend = 0.0f;
  driveHoldSec = 0.0f;
  driveHoldDir = 0;
  btStopping = false;
  gocDat = WrapAngle(BALANCE_TRIM_DEG + buGocTuDong);
}

static float Approach(float current, float target, float maximumStep) {
  return current + Clamp(target - current, maximumStep);
}

static void Bluetooth_Update(float dt, float angle, float rate,
                             float baseDemand) {
  uint32_t interruptMask = __get_PRIMASK();
  __disable_irq();
  char command = lenhBluetooth;
  uint32_t receivedMs = lastBluetoothMs;
  __set_PRIMASK(interruptMask);

  float driveTargetSpeed = 0.0f;
  float turnTarget = 0.0f;
  float trimAngle = WrapAngle(BALANCE_TRIM_DEG + buGocTuDong);
  float absTilt = fabsf(WrapAngle(angle - trimAngle));
  float absRate = fabsf(rate);

  uuTienCanBang = absTilt >= DRIVE_ABORT_ANGLE ||
                  absRate >= DRIVE_ABORT_RATE ||
                  fabsf(baseDemand) >= BALANCE_RESERVE_PWM;

  if (uuTienCanBang) {
    // Khẩn cấp: dồn toàn bộ lực cứu cân bằng.
    Bluetooth_Clear();
    return;
  }

  uint32_t now = HAL_GetTick();
  if (now - receivedMs < BT_TIMEOUT_MS) {
    float speedTarget = tocDoChayPwm;
    switch (command) {
    case 'F':
      driveTargetSpeed = -DRIVE_SIGN * speedTarget;
      break;
    case 'B':
      driveTargetSpeed = DRIVE_SIGN * speedTarget;
      break;
    case 'L':
      turnTarget = -TURN_SIGN * TURN_PWM_MAX;
      break;
    case 'R':
      turnTarget = TURN_SIGN * TURN_PWM_MAX;
      break;
    case 'G':
      driveTargetSpeed = -DRIVE_SIGN * speedTarget;
      turnTarget = -TURN_SIGN * TURN_PWM_MAX;
      break;
    case 'I':
      driveTargetSpeed = -DRIVE_SIGN * speedTarget;
      turnTarget = TURN_SIGN * TURN_PWM_MAX;
      break;
    case 'H':
      driveTargetSpeed = DRIVE_SIGN * speedTarget;
      turnTarget = -TURN_SIGN * TURN_PWM_MAX;
      break;
    case 'J':
      driveTargetSpeed = DRIVE_SIGN * speedTarget;
      turnTarget = TURN_SIGN * TURN_PWM_MAX;
      break;
    default:
      break;
    }
  }

  float signedSpeed = CONTROL_SIGN * idleSpeedPwm;

  // Bước 4 (D5): giảm mượt lệnh chạy/quẹo từ 1 -> 0 khi thân nghiêng/lắc mạnh
  // thay vì xóa cứng đột ngột giữa lúc đang chạy.
  float tiltPenalty = fmaxf(
      0.0f, fminf(1.0f, (absTilt - DRIVE_SAFE_ANGLE_DEG) /
                            (DRIVE_LIMIT_ANGLE_DEG - DRIVE_SAFE_ANGLE_DEG)));
  float ratePenalty = fmaxf(
      0.0f, fminf(1.0f, (absRate - DRIVE_SAFE_RATE_DPS) /
                            (DRIVE_LIMIT_RATE_DPS - DRIVE_SAFE_RATE_DPS)));
  float balanceTrust = 1.0f - fmaxf(tiltPenalty, ratePenalty);
  heSoTinCanBang = balanceTrust;

  lenhQuay = Approach(lenhQuay, turnTarget * balanceTrust, TURN_PWM_RATE * dt);

  if (driveTargetSpeed != 0.0f) {
    int8_t dir = driveTargetSpeed > 0.0f ? 1 : -1;
    if (dir != driveHoldDir) {
      driveHoldDir = dir;
      driveHoldSec = 0.0f;
    } else {
      driveHoldSec = fminf(driveHoldSec + dt, 10.0f);
    }
    btStopping = false;
    driveBlend = Approach(driveBlend, 1.0f, 5.0f * dt);
    driveSpeedCmd =
        Approach(driveSpeedCmd, driveTargetSpeed, DRIVE_SPEED_RATE * dt);
  } else {
    driveHoldDir = 0;
    driveHoldSec = 0.0f;
    driveSpeedCmd = Approach(driveSpeedCmd, 0.0f, DRIVE_STOP_RATE * dt);
    if (driveBlend > 0.0f) {
      if (!btStopping) {
        btStopping = true;
        btStopSinceMs = now;
      }
      bool stillSlowing = fabsf(driveSpeedCmd) > 5.0f ||
                          (fabsf(signedSpeed) > DRIVE_STOP_DONE_PWM &&
                           (now - btStopSinceMs) < DRIVE_STOP_MAX_MS);
      if (!stillSlowing) {
        driveBlend = Approach(driveBlend, 0.0f, 2.5f * dt);
        if (driveBlend <= 0.001f) {
          driveBlend = 0.0f;
          btStopping = false;
        }
      }
    }
  }

  if (driveBlend > 0.001f) {
    hasDrivenOnce = true;
    lastDriveActiveMs = now;
  }

  // Bước 1 (D3): đóng băng tự bù trọng tâm khi đang chạy/dừng và chờ thêm 1s
  // sau khi dừng hẳn để tránh tích lũy lệch giữa tiến và lùi.
  bool trimAllowed =
      driveBlend <= 0.001f &&
      (!hasDrivenOnce || (now - lastDriveActiveMs) >= IDLE_TRIM_HOLD_OFF_MS);
  if (trimAllowed && absTilt < IDLE_TRIM_ACTIVE_DEG &&
      absRate < IDLE_TRIM_ACTIVE_RATE) {
    buGocTuDong =
        Clamp(buGocTuDong + IDLE_TRIM_KI * signedSpeed * dt, IDLE_TRIM_MAX_DEG);
    trimAngle = WrapAngle(BALANCE_TRIM_DEG + buGocTuDong);
  }

  // Bước 3 (Phương án 1): vòng tốc độ ngoài -> góc đặt trong giới hạn ±gocChayMax.
  float effectiveTargetSpeed = driveSpeedCmd * balanceTrust;
  float speedKp = IDLE_SPEED_KP + driveBlend * (DRIVE_SPEED_KP - IDLE_SPEED_KP);
  float rawTilt = speedKp * (signedSpeed - effectiveTargetSpeed);
  float brakeMaxTilt =
      IDLE_SPEED_MAX_TILT +
      driveBlend * (gocPhanhMax - IDLE_SPEED_MAX_TILT);
  float speedTilt;
  if (driveHoldDir != 0 && rawTilt * (float)driveHoldDir < 0.0f) {
    float holdScale = fmaxf(DRIVE_HOLD_MIN_SCALE,
                            1.0f / (1.0f + heSoGiamLau * driveHoldSec));
    float driveMaxTilt =
        IDLE_SPEED_MAX_TILT +
        driveBlend * (gocChayMax * holdScale - IDLE_SPEED_MAX_TILT);
    speedTilt = Clamp(rawTilt, driveMaxTilt);
  } else {
    speedTilt = Clamp(rawTilt, brakeMaxTilt);
  }
  nghiengDieuKhien = driveBlend > 0.001f ? speedTilt : 0.0f;
  gocDat = WrapAngle(trimAngle + speedTilt);
}

static void Bluetooth_Receive(uint8_t data) {
  if (data >= 'a' && data <= 'z') {
    data -= 'a' - 'A';
  }

  switch (data) {
  case 'F':
  case 'B':
  case 'L':
  case 'R':
  case 'G':
  case 'I':
  case 'H':
  case 'J':
  case 'S':
    ++soLenhBluetoothHopLe;
    lastBluetoothRxMs = HAL_GetTick();
    if (trangThai == BALANCE_RUNNING) {
      lastBluetoothMs = lastBluetoothRxMs;
      lenhBluetooth = (char)data;
    }
    break;
  case 'Z':
    ++soLenhBluetoothHopLe;
    lastBluetoothRxMs = HAL_GetTick();
    tatDongCo = 1U;
    lenhBluetooth = 'S';
    break;
  case 'Y':
    ++soLenhBluetoothHopLe;
    lastBluetoothRxMs = HAL_GetTick();
    tatDongCo = 0U;
    lenhBluetooth = 'S';
    break;
  case '1':
  case '2':
  case '3':
  case '4':
  case '5':
  case '6':
  case '7':
  case '8':
    ++soLenhBluetoothHopLe;
    lastBluetoothRxMs = HAL_GetTick();
    mucChinhThongSo = (uint8_t)(data - '0');
    btSendParams = 1U;
    break;
  case '0':
    ++soLenhBluetoothHopLe;
    lastBluetoothRxMs = HAL_GetTick();
    gocCanBangDeg = BALANCE_TRIM_DEFAULT_DEG;
    kpChay = KP_DRIVE;
    kdChay = KD_DRIVE;
    kpGiu = KP_HOLD;
    tocDoChayPwm = DRIVE_FWD_SPEED_PWM;
    gocChayMax = DRIVE_TILT_DEG;
    gocPhanhMax = DRIVE_BRAKE_TILT_DEG;
    heSoGiamLau = DRIVE_HOLD_DECAY;
    btSendParams = 1U;
    break;
  case '[':
  case '-':
  case ']':
  case '=':
  case '+': {
    ++soLenhBluetoothHopLe;
    lastBluetoothRxMs = HAL_GetTick();
    float dir = (data == '[' || data == '-') ? -1.0f : 1.0f;
    switch (mucChinhThongSo) {
    case 1U:
      gocCanBangDeg = ClampRange(gocCanBangDeg + dir * 0.1f, -8.0f, 8.0f);
      break;
    case 2U:
      kpChay = ClampRange(kpChay + dir * 2.0f, 30.0f, 85.0f);
      break;
    case 3U:
      kdChay = ClampRange(kdChay + dir * 0.2f, 1.0f, 5.5f);
      break;
    case 4U:
      kpGiu = ClampRange(kpGiu + dir * 2.0f, 35.0f, 90.0f);
      break;
    case 5U:
      tocDoChayPwm = ClampRange(tocDoChayPwm + dir * 20.0f, 80.0f, 450.0f);
      break;
    case 6U:
      gocChayMax = ClampRange(gocChayMax + dir * 0.2f, 0.8f, 4.0f);
      break;
    case 7U:
      gocPhanhMax = ClampRange(gocPhanhMax + dir * 0.2f, 0.8f, 4.0f);
      break;
    case 8U:
      heSoGiamLau = ClampRange(heSoGiamLau + dir * 0.2f, 0.0f, 3.0f);
      break;
    default:
      break;
    }
    btSendParams = 1U;
    break;
  }
  case '?':
    ++soLenhBluetoothHopLe;
    lastBluetoothRxMs = HAL_GetTick();
    btSendParams = 1U;
    break;
  default:
    break;
  }
}

static uint8_t BtAppendStr(char *buf, uint8_t pos, uint8_t cap,
                           const char *str) {
  while (*str != '\0' && pos + 1U < cap) {
    buf[pos++] = *str++;
  }
  return pos;
}

static uint8_t BtAppendInt(char *buf, uint8_t pos, uint8_t cap, int32_t val) {
  char tmp[12];
  uint8_t n = 0U;
  uint32_t mag;

  if (val < 0) {
    if (pos + 1U < cap) {
      buf[pos++] = '-';
    }
    mag = (uint32_t)(-(val + 1)) + 1U;
  } else {
    mag = (uint32_t)val;
  }

  do {
    tmp[n++] = (char)('0' + (mag % 10U));
    mag /= 10U;
  } while (mag > 0U && n < sizeof(tmp));

  while (n > 0U && pos + 1U < cap) {
    buf[pos++] = tmp[--n];
  }
  return pos;
}

static uint8_t BtAppendFixed1(char *buf, uint8_t pos, uint8_t cap, float val) {
  int32_t scaled = (int32_t)lroundf(val * 10.0f);
  if (scaled < 0) {
    if (pos + 1U < cap) {
      buf[pos++] = '-';
    }
    scaled = -scaled;
  }
  pos = BtAppendInt(buf, pos, cap, scaled / 10);
  if (pos + 1U < cap) {
    buf[pos++] = '.';
  }
  if (pos + 1U < cap) {
    buf[pos++] = (char)('0' + (scaled % 10));
  }
  return pos;
}

// Gửi dòng telemetry (X=...) hoặc dòng thông số chỉnh nóng (P ...) qua ngắt
// TXEIE (hoàn toàn không chặn vòng PID 5ms).
static void Bluetooth_SendTelemetry(uint32_t now) {
  if (daKetNoiBluetooth == 0U || (USART2->CR1 & USART_CR1_TXEIE) != 0U) {
    return;
  }

  bool sendParamsNow = btSendParams != 0U;
  if (!sendParamsNow && (now - lastTelemetryMs) < BT_TELEMETRY_MS) {
    return;
  }

  uint8_t p = 0U;
  if (sendParamsNow || ++btTelemetryCount >= 10U) {
    btSendParams = 0U;
    btTelemetryCount = 0U;
    if (!sendParamsNow) {
      lastTelemetryMs = now;
    }
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, "P SEL=");
    p = BtAppendInt(btTxBuf, p, BT_TX_BUF_SIZE, (int32_t)mucChinhThongSo);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " 1:C=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, gocCanBangDeg);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " 2:KP=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, kpChay);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " 3:KD=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, kdChay);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " 4:KH=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, kpGiu);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " 5:SP=");
    p = BtAppendInt(btTxBuf, p, BT_TX_BUF_SIZE, (int32_t)lroundf(tocDoChayPwm));
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " 6:DT=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, gocChayMax);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " 7:BT=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, gocPhanhMax);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " 8:DC=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, heSoGiamLau);
  } else {
    lastTelemetryMs = now;
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, "X=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, gocX);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " D=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, gocDat);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " C=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, gocCanBangDeg);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " B=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, buGocTuDong);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " K=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, nghiengDieuKhien);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " V=");
    p = BtAppendInt(btTxBuf, p, BT_TX_BUF_SIZE, (int32_t)lroundf(tocDoUocLuong));
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " H=");
    p = BtAppendFixed1(btTxBuf, p, BT_TX_BUF_SIZE, heSoTinCanBang);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " L=");
    p = BtAppendInt(btTxBuf, p, BT_TX_BUF_SIZE, (int32_t)lenhTrai);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " R=");
    p = BtAppendInt(btTxBuf, p, BT_TX_BUF_SIZE, (int32_t)lenhPhai);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " U=");
    p = BtAppendInt(btTxBuf, p, BT_TX_BUF_SIZE, (int32_t)uuTienCanBang);
    p = BtAppendStr(btTxBuf, p, BT_TX_BUF_SIZE, " S=");
    p = BtAppendInt(btTxBuf, p, BT_TX_BUF_SIZE, (int32_t)trangThai);
  }
  if (p < BT_TX_BUF_SIZE) {
    btTxBuf[p++] = '\n';
  }

  btTxIdx = 0U;
  btTxLen = p;
  USART2->CR1 |= USART_CR1_TXEIE;
}

void USART2_IRQHandler(void) {
  uint32_t status = USART2->SR;

  if (status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE |
                USART_SR_PE)) {
    uint8_t data = (uint8_t)USART2->DR;

    if (status & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
      ++soLoiBluetooth;
      if (status & (USART_SR_FE | USART_SR_PE)) {
        lenhBluetooth = 'S';
      }
    } else {
      ++soByteBluetooth;
      Bluetooth_Receive(data);
    }
  }

  if ((USART2->CR1 & USART_CR1_TXEIE) != 0U && (status & USART_SR_TXE) != 0U) {
    if (btTxIdx < btTxLen) {
      USART2->DR = (uint8_t)btTxBuf[btTxIdx++];
    } else {
      USART2->CR1 &= ~USART_CR1_TXEIE;
    }
  }
}

static void Bluetooth_Init(void) {
  __HAL_RCC_USART2_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  MODIFY_REG(AFIO->MAPR, AFIO_MAPR_USART2_REMAP | AFIO_MAPR_SWJ_CFG,
             AFIO_MAPR_SWJ_CFG_JTAGDISABLE);

  GPIO_InitTypeDef pin = {0};

  pin.Pin = GPIO_PIN_2;
  pin.Mode = GPIO_MODE_AF_PP;
  pin.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &pin);

  pin.Pin = GPIO_PIN_3;
  pin.Mode = GPIO_MODE_INPUT;
  pin.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &pin);

  // Chân STATE của HC-05 (nối vào PA4; kéo xuống để nếu không nối luôn đọc
  // LOW).
  pin.Pin = BT_STATE_PIN;
  pin.Mode = GPIO_MODE_INPUT;
  pin.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(BT_STATE_PORT, &pin);

  // LED PC13 (tích cực mức CAO, ban đầu tắt).
  HAL_GPIO_WritePin(BT_LED_PORT, BT_LED_PIN, BT_LED_OFF_STATE);
  pin.Pin = BT_LED_PIN;
  pin.Mode = GPIO_MODE_OUTPUT_PP;
  pin.Pull = GPIO_NOPULL;
  pin.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BT_LED_PORT, &pin);

  USART2->CR1 = 0U;
  USART2->CR2 = 0U;
  USART2->CR3 = 0U;
  USART2->BRR = (HAL_RCC_GetPCLK1Freq() + BT_BAUD_RATE / 2U) / BT_BAUD_RATE;

  (void)USART2->SR;
  (void)USART2->DR;

  HAL_NVIC_SetPriority(USART2_IRQn, 3U, 0U);
  HAL_NVIC_EnableIRQ(USART2_IRQn);

  USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
}

static void Bluetooth_UpdateLed(uint32_t now) {
  uint32_t interruptMask = __get_PRIMASK();
  __disable_irq();
  uint32_t validCount = soLenhBluetoothHopLe;
  uint32_t rxMs = lastBluetoothRxMs;
  __set_PRIMASK(interruptMask);

  bool stateHigh =
      HAL_GPIO_ReadPin(BT_STATE_PORT, BT_STATE_PIN) == GPIO_PIN_SET;
  bool rxActive = validCount > 0U && (now - rxMs < BT_CONNECTED_TIMEOUT_MS);
  bool connected = stateHigh || rxActive;
  daKetNoiBluetooth = connected ? 1U : 0U;

  if (!connected) {
    // Chưa kết nối / mất kết nối -> tắt đèn PC13.
    HAL_GPIO_WritePin(BT_LED_PORT, BT_LED_PIN, BT_LED_OFF_STATE);
    btLedOn = false;
    btWasConnected = false;
    return;
  }

  if (!btWasConnected) {
    // Vừa kết nối -> nháy nhanh trong BT_LED_CONNECT_BLINK_MS.
    btWasConnected = true;
    btConnectedSinceMs = now;
    btLedOn = true;
    btLedLastMs = now;
    HAL_GPIO_WritePin(BT_LED_PORT, BT_LED_PIN, BT_LED_ON_STATE);
    return;
  }

  if (now - btConnectedSinceMs < BT_LED_CONNECT_BLINK_MS) {
    if (now - btLedLastMs >= BT_LED_BLINK_MS) {
      btLedLastMs = now;
      btLedOn = !btLedOn;
      HAL_GPIO_WritePin(BT_LED_PORT, BT_LED_PIN,
                        btLedOn ? BT_LED_ON_STATE : BT_LED_OFF_STATE);
    }
    return;
  }

  // Kết nối thành công ổn định -> sáng xanh PC13 luôn.
  btLedOn = true;
  HAL_GPIO_WritePin(BT_LED_PORT, BT_LED_PIN, BT_LED_ON_STATE);
}

static void Standup_RunPID(uint32_t now, float dt, float angle, float rate) {
  float error = WrapAngle(BALANCE_TRIM_DEG - angle);
  if (fabsf(error) <= STANDUP_DONE_ANGLE && fabsf(rate) <= STANDUP_DONE_RATE) {
    integralPWM = 0.0f;
    standupIntegral = 0.0f;
    correctionSide = 0;
    lastWheelSwitchMs = now;
    thoiGianDungMs = 0U;
    trangThai = BALANCE_RUNNING;
    return;
  }

  if (now - standupSinceMs >= STANDUP_TIMEOUT_MS) {
    Motor_Stop();
    standupIntegral = 0.0f;
    pausedSinceMs = now;
    thoiGianDungMs = 0U;
    trangThai = BALANCE_PAUSED;
    return;
  }

  uint32_t elapsedStandup = now - standupSinceMs;

  // Giai đoạn 1: lấy đà ngược ngắn.
  if (STANDUP_BACKSWING_MS > 0U && elapsedStandup < STANDUP_BACKSWING_MS) {
    int16_t backCmd = (int16_t)lroundf(
        CONTROL_SIGN * (float)(-standupLiftDir * STANDUP_BACKSWING_PWM));
    Motor_SetLeft(backCmd);
    Motor_SetRight(backCmd);
    lenhMotor = backCmd;
    return;
  }

  // Giai đoạn đệm: ngắt motor ngắn khi đổi chiều để giảm dòng đỉnh tránh sụt
  // áp.
  uint32_t liftStartMs = STANDUP_BACKSWING_MS > 0U
                             ? (STANDUP_BACKSWING_MS + STANDUP_SWITCH_DEAD_MS)
                             : 0U;
  if (elapsedStandup < liftStartMs) {
    Motor_Stop();
    return;
  }

  float pd = KP_STANDUP * error - KD_STANDUP * rate;
  float nextIntegral =
      Clamp(standupIntegral + KI_STANDUP * error * dt, STANDUP_INTEGRAL_LIMIT);
  float nextPWM = pd + nextIntegral;
  if (fabsf(nextPWM) <= STANDUP_PWM_LIMIT || nextPWM * error < 0.0f) {
    standupIntegral = nextIntegral;
  }

  // Tăng dần giới hạn PWM trong STANDUP_RAMP_MS đầu để tránh sốc dòng trên mặt
  // đất.
  float liftLimit = (float)STANDUP_PWM_LIMIT;
  uint32_t liftElapsed = elapsedStandup - liftStartMs;
  if (STANDUP_RAMP_MS > 0U && liftElapsed < STANDUP_RAMP_MS) {
    float scale = 0.5f + 0.5f * ((float)liftElapsed / (float)STANDUP_RAMP_MS);
    liftLimit *= scale;
  }

  float pwm = Clamp(pd + standupIntegral, liftLimit);
  int16_t command = (int16_t)lroundf(CONTROL_SIGN * pwm);
  Motor_SetLeft(command);
  Motor_SetRight(command);
  lenhMotor = command;
}

static bool Balance_CanDrive(uint32_t now, float dt, float angle, float rate) {
  float deviation = fabsf(WrapAngle(angle - BALANCE_TRIM_DEG));

  if (trangThai == BALANCE_STANDING_UP) {
    Standup_RunPID(now, dt, angle, rate);
    return trangThai == BALANCE_RUNNING;
  }

  if (trangThai == BALANCE_RUNNING && deviation < FALL_ANGLE_DEG) {
    return true;
  }

  if (trangThai == BALANCE_PAUSED && deviation <= STANDUP_DONE_ANGLE &&
      fabsf(rate) <= STANDUP_DONE_RATE) {
    lastWheelSwitchMs = now;
    thoiGianDungMs = 0U;
    trangThai = BALANCE_RUNNING;
    return true;
  }

  if (trangThai != BALANCE_PAUSED) {
    trangThai = BALANCE_PAUSED;
    Motor_Stop();
    buGocTuDong *= 0.5f;
    Bluetooth_Clear();
    integralPWM = 0.0f;
    standupIntegral = 0.0f;
    correctionSide = 0;
    pausedSinceMs = now;
    thoiGianDungMs = 0U;
  }

  thoiGianDungMs = now - pausedSinceMs;
  if (thoiGianDungMs < PAUSE_DURATION_MS) {
    return false;
  }

  // Bắt đầu bật dậy: lấy đà ngược ngắn rồi chuyển sang PID 2 bánh vòng kín.
  float startError = WrapAngle(BALANCE_TRIM_DEG - angle);
  standupLiftDir = startError >= 0.0f ? 1 : -1;
  standupSinceMs = now;
  standupIntegral = 0.0f;
  thoiGianDungMs = 0U;
  ++demLanGiat;
  trangThai = BALANCE_STANDING_UP;
  Standup_RunPID(now, dt, angle, rate);
  return trangThai == BALANCE_RUNNING;
}

static bool Balance_Update(float dt) {
  float accelAngle;
  float rate;
  if (!MPU_Read(&accelAngle, &rate)) {
    return false;
  }

  float angle = accelAngle;
  if (!seedAngle) {
    float predicted = WrapAngle(gocX + rate * dt);
    float tau =
        trangThai == BALANCE_STANDING_UP ? STANDUP_FILTER_TAU_S : FILTER_TAU_S;
    float correction = dt / (tau + dt);
    angle =
        WrapAngle(predicted + correction * WrapAngle(accelAngle - predicted));
  }
  seedAngle = false;
  gocX = angle;
  tocDoGocX = rate;

  if (tatDongCo != 0U) {
    Motor_Stop();
    Bluetooth_Clear();
    integralPWM = 0.0f;
    standupIntegral = 0.0f;
    correctionSide = 0;
    thoiGianDungMs = 0U;
    trangThai = BALANCE_PAUSED;
    pausedSinceMs = HAL_GetTick();
    return true;
  }

  if (!Balance_CanDrive(HAL_GetTick(), dt, angle, rate)) {
    return true;
  }

  float baseError = WrapAngle(BALANCE_TRIM_DEG + buGocTuDong - angle);
  bool baseTwo = fabsf(baseError) >= TWO_WHEEL_ANGLE_DEG;
  float baseDemand = (baseTwo ? KP_TWO : KP_ONE) * baseError -
                     (baseTwo ? KD_TWO : KD_ONE) * rate + integralPWM;
  Bluetooth_Update(dt, angle, rate, baseDemand);

  float error = WrapAngle(gocDat - angle);
  UpdateCorrectionSide(error);

  bool driveMode = driveBlend > 0.05f;
  bool turning = fabsf(lenhQuay) >= 0.5f;

  if (correctionSide == 0 && !driveMode) {
    integralPWM = 0.0f;
    idleSpeedPwm += (dt / (IDLE_SPEED_TAU_S + dt)) * (0.0f - idleSpeedPwm);
    tocDoUocLuong = idleSpeedPwm;
    int16_t idleTurn = (int16_t)lroundf(lenhQuay);
    Motor_Set(0, idleTurn, idleTurn != 0);
    return true;
  }

  // Bước 2 (D1): khi đang chạy/dừng luôn chạy 2 bánh đồng nhất (bỏ luân phiên
  // 15ms), nội suy mượt KP/KD theo driveBlend, trần công suất 100% để gồng cứu ngã.
  bool two = driveMode || turning || (fabsf(error) >= TWO_WHEEL_ANGLE_DEG);
  float targetKp = btStopping ? kpGiu : kpChay;
  float targetKd = btStopping ? KD_HOLD : kdChay;
  float twoKp = KP_TWO + driveBlend * (targetKp - KP_TWO);
  float twoKd = KD_TWO + driveBlend * (targetKd - KD_TWO);
  float kp = two ? twoKp : KP_ONE;
  float ki = two ? KI_TWO : KI_ONE;
  float kd = two ? twoKd : KD_ONE;

  float pd = kp * error - kd * rate;
  float nextIntegral = Clamp(integralPWM + ki * error * dt, INTEGRAL_LIMIT);
  float nextPWM = pd + nextIntegral;

  const float pwmLimit = (float)MOTOR_LIMIT;

  if (fabsf(nextPWM) <= pwmLimit || nextPWM * error < 0.0f) {
    integralPWM = nextIntegral;
  }

  float pwm = Clamp(pd + integralPWM, pwmLimit);
  int16_t command = (int16_t)lroundf(CONTROL_SIGN * pwm);
  idleSpeedPwm +=
      (dt / (IDLE_SPEED_TAU_S + dt)) * ((float)command - idleSpeedPwm);
  tocDoUocLuong = idleSpeedPwm;

  float turnRoom = pwmLimit - fabsf((float)command);
  int16_t turn = (int16_t)lroundf(Clamp(lenhQuay, turnRoom));

  Motor_Set(command, turn, two);
  return true;
}
/* USER CODE END 0 */

int main(void) {
  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  Bluetooth_Init();

  /* USER CODE BEGIN 2 */
  Motor_Stop();

  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK) {
    Error_Handler();
  }

  bool mpuReady = MPU_Init();
  trangThai = mpuReady ? BALANCE_RUNNING : BALANCE_MPU_ERROR;
  seedAngle = true;

  Bluetooth_Clear();
  lastControlMs = HAL_GetTick();
  lastWheelSwitchMs = lastControlMs;

  uint32_t lastMPURetryMs = lastControlMs;
  uint32_t lastDiagnosticMs = lastControlMs;
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t loopNow = HAL_GetTick();
    Bluetooth_UpdateLed(loopNow);
    Bluetooth_SendTelemetry(loopNow);

    if (trangThai != BALANCE_RUNNING && trangThai != BALANCE_PAUSED &&
        trangThai != BALANCE_STANDING_UP) {
      Bluetooth_Clear();

      uint32_t now = HAL_GetTick();
      if (now - lastDiagnosticMs < 50U) {
        continue;
      }
      lastDiagnosticMs = now;

      // Sau lỗi MPU hoặc trễ vòng lặp, motor khóa đến khi reset.
      // Vẫn đọc MPU để quan sát góc trong Live Expressions.
      if (!mpuReady && now - lastMPURetryMs >= 1000U) {
        lastMPURetryMs = now;
        mpuReady = MPU_Init();
      }

      float angle;
      float rate;

      if (mpuReady && MPU_Read(&angle, &rate)) {
        gocX = angle;
        tocDoGocX = rate;
      } else if (mpuReady) {
        mpuReady = false;
        lastMPURetryMs = HAL_GetTick();
      }
      continue;
    }

    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - lastControlMs;

    if (elapsed < CONTROL_PERIOD_MS) {
      continue;
    }
    lastControlMs = now;

    BalanceStatus status = BALANCE_LOOP_LATE;
    if (elapsed <= CONTROL_MAX_LATE_MS) {
      status = Balance_Update((float)elapsed * 0.001f) ? BALANCE_RUNNING
                                                       : BALANCE_MPU_ERROR;
    }

    if (status != BALANCE_RUNNING) {
      Motor_Stop();
      Bluetooth_Clear();
      trangThai = status;
    }
  }
  /* USER CODE END 3 */
}

void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
    Error_Handler();
  }
}

static void MX_I2C1_Init(void) {
  /* USER CODE BEGIN I2C1_Init 0 */
  __HAL_RCC_I2C1_CLK_ENABLE();

  GPIO_InitTypeDef pins = {0};
  pins.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  pins.Mode = GPIO_MODE_AF_OD;
  pins.Pull = GPIO_NOPULL;
  pins.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &pins);
  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */
  /* USER CODE END I2C1_Init 1 */

  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

  if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
    Error_Handler();
  }

  /* USER CODE BEGIN I2C1_Init 2 */
  /* USER CODE END I2C1_Init 2 */
}

static void MX_TIM2_Init(void) {
  /* USER CODE BEGIN TIM2_Init 0 */
  __HAL_RCC_TIM2_CLK_ENABLE();
  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */
  /* USER CODE END TIM2_Init 1 */

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = PWM_PRESCALER;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = PWM_PERIOD;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) {
    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }

  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) {
    Error_Handler();
  }

  /* USER CODE BEGIN TIM2_Init 2 */
  GPIO_InitTypeDef pins = {0};
  pins.Pin = MOTOR_ENABLE_PINS;
  pins.Mode = GPIO_MODE_AF_PP;
  pins.Pull = GPIO_NOPULL;
  pins.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &pins);
  /* USER CODE END TIM2_Init 2 */
}

static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOB, MOTOR_INPUT_PINS, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = MOTOR_INPUT_PINS;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  __HAL_RCC_AFIO_CLK_ENABLE();

  MODIFY_REG(AFIO->MAPR,
             AFIO_MAPR_I2C1_REMAP | AFIO_MAPR_TIM2_REMAP | AFIO_MAPR_SWJ_CFG,
             AFIO_MAPR_SWJ_CFG_JTAGDISABLE);

  // Giữ các chân EN ở mức thấp trong lúc cấu hình timer.
  HAL_GPIO_WritePin(GPIOA, MOTOR_ENABLE_PINS, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = MOTOR_ENABLE_PINS;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOA, MOTOR_ENABLE_PINS, GPIO_PIN_RESET);

  GPIO_InitTypeDef pins = {0};
  pins.Pin = MOTOR_ENABLE_PINS;
  pins.Mode = GPIO_MODE_OUTPUT_PP;
  pins.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &pins);

  lenhMotor = 0;
  trangThai = BALANCE_INIT_ERROR;

  __disable_irq();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  (void)file;
  (void)line;
  Error_Handler();
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
