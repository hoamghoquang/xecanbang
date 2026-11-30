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

// Góc đặt và ngưỡng chuyển chế độ
#define BALANCE_TRIM_DEG -1.5f
#define REACT_ANGLE_DEG 0.2f
#define RELEASE_ANGLE_DEG 0.1f
#define TWO_WHEEL_ANGLE_DEG 2.5f
#define FALL_ANGLE_DEG                                                         \
  15.0f // Lệch quá ngưỡng này -> tạm nghỉ rồi bật dậy bằng PID
#define PAUSE_DURATION_MS                                                      \
  600U // Thời gian chờ xe nằm yên trước khi bật dậy (ms)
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

// PID hai bánh khi đứng yên (lệch từ TWO_WHEEL_ANGLE_DEG đến FALL_ANGLE_DEG)
#define KP_TWO 50.0f
#define KI_TWO 0.0f
#define KD_TWO 2.5f

// PID di chuyển 2 bánh đồng đều (tách riêng khỏi PID đứng yên; bỏ KI để không
// bị windup giật hoặc đẩy ngược lúc phanh)
#define KP_DRIVE 65.0f
#define KI_DRIVE 0.0f
#define KD_DRIVE 3.2f
#define KP_DRIVE_BRAKE 68.0f // PID gồng phanh 2 bánh khi vừa thả nút chạy
#define KI_DRIVE_BRAKE 0.0f
#define KD_DRIVE_BRAKE 3.4f
#define DRIVE_INTEGRAL_LIMIT 120.0f

// Chống trôi dịu khi đứng yên (không làm giật hay rung cảm giác cân bằng cũ)
#define IDLE_SPEED_TAU_S 0.25f   // Lọc mượt tốc độ bánh ước lượng
#define IDLE_SPEED_KP 0.0018f    // Nghiêng ngược rất dịu để hãm trôi êm
#define IDLE_SPEED_MAX_TILT 1.8f // Góc hãm trôi tối đa (độ)
#define IDLE_TRIM_KI                                                           \
  0.0015f // Tự bù góc cân bằng rất chậm khi hơi lệch trọng tâm
#define IDLE_TRIM_MAX_DEG 1.5f    // Giới hạn tự bù (±1.5°)
#define IDLE_TRIM_ACTIVE_DEG 5.0f // Chỉ tự bù khi xe đang đứng thẳng (< 5°)
#define IDLE_TRIM_ACTIVE_RATE 40.0f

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
#define BT_BAUD_RATE 9600U
#define BT_TIMEOUT_MS                                                          \
  250U // Lệnh quá 250ms không còn mới -> bỏ qua ngay (realtime)
#define DRIVE_FWD_TILT_DEG                                                     \
  1.4f // Đề-pa khỏe 1.4°, rồi giảm dịu theo tốc độ để đi đều không lao ngã
#define DRIVE_BACK_TILT_DEG                                                    \
  1.4f // Đề-pa lùi 1.4°, rồi giảm dịu theo tốc độ để đi đều không lao ngã
#define DRIVE_MAX_TILT_DEG                                                     \
  2.0f // Ngưỡng khóa góc max 2.0°: vượt quá kéo về ngay
#define DRIVE_OVER_TILT_KP                                                     \
  50.0f // Lực khóa góc chặt khi vượt quá DRIVE_MAX_TILT_DEG
#define DRIVE_TILT_RATE 6.0f      // Tốc độ vào góc êm khi tiến
#define DRIVE_BACK_TILT_RATE 6.0f // Tốc độ vào góc êm khi lùi
#define DRIVE_SPEED_KP                                                         \
  0.0022f // Hạ nhẹ góc nghiêng khi bánh đã có tốc độ -> chạy đều, không tăng
          // tốc mãi đến ngã
#define DRIVE_MAX_SPEED_BACKOFF 1.0f // Mức hạ góc tối đa theo tốc độ
#define DRIVE_MIN_TILT_DEG 0.35f     // Giữ góc tối thiểu để xe vẫn lăn đều
#define IDLE_TRIM_HOLD_OFF_MS                                                  \
  800U // Đóng băng buGocTuDong 800ms sau khi dừng để quán tính không làm lệch
       // góc cân bằng gốc
#define DRIVE_BRAKE_TILT_DEG                                                   \
  1.2f // Nghiêng ngược gọn 1.2° khi thả nút để hãm đà về thẳng
#define DRIVE_BRAKE_MS 130U // Thời gian giật phanh tối đa khi thả nút (ms)
#define DRIVE_BRAKE_EXIT_DEG                                                   \
  0.4f // Nhả phanh khi thân đã ngả ngược qua thẳng 0.4° để triệt tiêu đà
#define DRIVE_SIGN -1.0f
#define TURN_PWM_MAX 110.0f // Lực quẹo vi sai khi đứng yên / chạy chậm
#define TURN_ONE_SIDE_PWM                                                      \
  350 // Từ mức PWM này trở lên (chạy nhanh / max tốc): rẽ bằng cách giảm bánh
      // phía trong
#define TURN_HIGH_SPEED_REDUCE                                                 \
  250.0f // Mức giảm tốc độ bánh còn lại khi đang chạy nhanh/max tốc (PWM)
#define TURN_PWM_RATE 900.0f // Phản hồi quẹo nhanh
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
volatile float gocDat = BALANCE_TRIM_DEG;
volatile float buGocTuDong = 0.0f;
volatile float nghiengDieuKhien;
volatile float lenhQuay;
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
static float driveIntegralPWM;
static uint32_t lastControlMs;
static bool btWasConnected;
static bool btLedOn;
static uint32_t btLedLastMs;
static uint32_t btConnectedSinceMs;
static int8_t btBrakeDir;
static uint32_t btBrakeSinceMs;
static bool hasDriven;
static uint32_t lastDriveMs;
static float idleSpeedPwm;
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

static void Motor_Set(int16_t common, int16_t turn, bool useTwoWheels,
                      uint32_t switchMs) {
  // Đổi lượt theo thời gian, không chặn vòng PID 5 ms.
  uint32_t now = HAL_GetTick();
  uint32_t periods = (now - lastWheelSwitchMs) / switchMs;
  if (periods > 0U) {
    lastWheelSwitchMs += periods * switchMs;
    if ((periods & 1U) != 0U) {
      balanceWithLeft = !balanceWithLeft;
    }
  }

  if (useTwoWheels) {
    int32_t left = (int32_t)common;
    int32_t right = (int32_t)common;

    if (turn != 0) {
      int32_t absCommon = common >= 0 ? common : -common;
      if (absCommon >= TURN_ONE_SIDE_PWM) {
        // Đang chạy nhanh / max tốc: giữ bánh ngoài ở lực đẩy tối đa,
        // chỉ giảm tốc độ bánh còn lại để rẽ hướng mà không mất lực cân bằng.
        float scale = fabsf((float)turn) / TURN_PWM_MAX;
        if (scale > 1.0f) {
          scale = 1.0f;
        }
        int32_t reduce = (int32_t)lroundf(scale * TURN_HIGH_SPEED_REDUCE);
        if (common < 0) {
          if (turn > 0) {
            left += reduce; // Tiến + rẽ trái -> giảm bánh trái
            if (left > 0) {
              left = 0;
            }
          } else {
            right += reduce; // Tiến + rẽ phải -> giảm bánh phải
            if (right > 0) {
              right = 0;
            }
          }
        } else {
          if (turn > 0) {
            right -= reduce; // Lùi + xoay trái -> giảm bánh phải
            if (right < 0) {
              right = 0;
            }
          } else {
            left -= reduce; // Lùi + xoay phải -> giảm bánh trái
            if (left < 0) {
              left = 0;
            }
          }
        }
      } else {
        // Đứng yên / chạy chậm: xoay vi sai 2 bánh như cũ.
        int32_t limit = MOTOR_LIMIT;
        left += turn;
        right -= turn;
        if (left > limit) {
          right -= (left - limit);
          left = limit;
        } else if (left < -limit) {
          right += (-limit - left);
          left = -limit;
        }
        if (right > limit) {
          left -= (right - limit);
          right = limit;
        } else if (right < -limit) {
          left += (-limit - right);
          right = -limit;
        }
      }
    }

    Motor_SetLeft((int16_t)left);
    Motor_SetRight((int16_t)right);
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

static void Bluetooth_Clear(void) {
  uint32_t interruptMask = __get_PRIMASK();
  __disable_irq();
  lenhBluetooth = 'S';
  __set_PRIMASK(interruptMask);

  nghiengDieuKhien = 0.0f;
  lenhQuay = 0.0f;
  btBrakeDir = 0;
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

  float driveTarget = 0.0f;
  float turnTarget = 0.0f;

  uuTienCanBang =
      fabsf(WrapAngle(angle - BALANCE_TRIM_DEG)) >= DRIVE_ABORT_ANGLE ||
      fabsf(rate) >= DRIVE_ABORT_RATE ||
      fabsf(baseDemand) >= BALANCE_RESERVE_PWM;

  uint32_t now = HAL_GetTick();
  if (now - receivedMs < BT_TIMEOUT_MS) {
    switch (command) {
    case 'F':
      driveTarget = DRIVE_SIGN * DRIVE_FWD_TILT_DEG;
      break;
    case 'B':
      driveTarget = -DRIVE_SIGN * DRIVE_BACK_TILT_DEG;
      break;
    case 'L':
      turnTarget = -TURN_SIGN * TURN_PWM_MAX;
      break;
    case 'R':
      turnTarget = TURN_SIGN * TURN_PWM_MAX;
      break;
    case 'G':
      driveTarget = DRIVE_SIGN * DRIVE_FWD_TILT_DEG;
      turnTarget = -TURN_SIGN * TURN_PWM_MAX;
      break;
    case 'I':
      driveTarget = DRIVE_SIGN * DRIVE_FWD_TILT_DEG;
      turnTarget = TURN_SIGN * TURN_PWM_MAX;
      break;
    case 'H':
      driveTarget = -DRIVE_SIGN * DRIVE_BACK_TILT_DEG;
      turnTarget = -TURN_SIGN * TURN_PWM_MAX;
      break;
    case 'J':
      driveTarget = -DRIVE_SIGN * DRIVE_BACK_TILT_DEG;
      turnTarget = TURN_SIGN * TURN_PWM_MAX;
      break;
    default:
      break;
    }
  }

  // Luôn giữ nhận lệnh rẽ (A/D) kể cả khi chạy max tốc sát lúc ngã;
  // nếu uuTienCanBang bật thì chỉ hủy nghiêng tiến/lùi để ưu tiên cứu cân bằng.
  lenhQuay = Approach(lenhQuay, turnTarget, TURN_PWM_RATE * dt);

  if (uuTienCanBang) {
    driveTarget = 0.0f;
  }

  if (driveTarget != 0.0f) {
    btBrakeDir = 0;
    hasDriven = true;
    lastDriveMs = now;
    // Hạ dịu góc nghiêng theo tốc độ bánh để xe đi đều, không lao tăng tốc mãi.
    float speedBackoff =
        Clamp(CONTROL_SIGN * DRIVE_SPEED_KP * idleSpeedPwm,
              DRIVE_MAX_SPEED_BACKOFF);
    if (driveTarget * speedBackoff > 0.0f) {
      speedBackoff = 0.0f;
    }
    float effectiveTarget = driveTarget + speedBackoff;
    if (driveTarget > 0.0f && effectiveTarget < DRIVE_MIN_TILT_DEG) {
      effectiveTarget = DRIVE_MIN_TILT_DEG;
    } else if (driveTarget < 0.0f && effectiveTarget > -DRIVE_MIN_TILT_DEG) {
      effectiveTarget = -DRIVE_MIN_TILT_DEG;
    }
    float tiltRate = (command == 'B' || command == 'H' || command == 'J')
                         ? DRIVE_BACK_TILT_RATE
                         : DRIVE_TILT_RATE;
    nghiengDieuKhien =
        Clamp(Approach(nghiengDieuKhien, effectiveTarget, tiltRate * dt),
              DRIVE_MAX_TILT_DEG);
    gocDat = WrapAngle(BALANCE_TRIM_DEG + buGocTuDong + nghiengDieuKhien);
    return;
  }

  // Vừa thả nút chạy thẳng -> giật phanh ngược góc ngay lập tức để hãm đà về
  // thẳng (chỉ thoát khi thân đã ngả ngược qua thẳng 0.4° hoặc hết 130ms).
  if (btBrakeDir == 0 && fabsf(nghiengDieuKhien) >= 0.25f) {
    btBrakeDir = nghiengDieuKhien > 0.0f ? -1 : 1;
    btBrakeSinceMs = now;
  }
  nghiengDieuKhien = 0.0f;

  float trimAngle = WrapAngle(BALANCE_TRIM_DEG + buGocTuDong);

  if (btBrakeDir != 0) {
    lastDriveMs = now;
    float signedTilt = (float)btBrakeDir * WrapAngle(angle - trimAngle);
    if ((now - btBrakeSinceMs) >= DRIVE_BRAKE_MS ||
        signedTilt >= DRIVE_BRAKE_EXIT_DEG) {
      btBrakeDir = 0;
      gocDat = trimAngle;
    } else {
      gocDat = WrapAngle(trimAngle + (float)btBrakeDir * DRIVE_BRAKE_TILT_DEG);
    }
    return;
  }

  // Đứng yên: phanh chống trôi dịu + tự bù lệch góc nhỏ (khóa buGocTuDong
  // 800ms sau khi vừa dừng để quán tính không làm lệch góc cân bằng gốc).
  float signedSpeed = CONTROL_SIGN * idleSpeedPwm;
  bool trimAllowed = !hasDriven || (now - lastDriveMs) >= IDLE_TRIM_HOLD_OFF_MS;
  if (trimAllowed &&
      fabsf(WrapAngle(angle - trimAngle)) < IDLE_TRIM_ACTIVE_DEG &&
      fabsf(rate) < IDLE_TRIM_ACTIVE_RATE) {
    buGocTuDong =
        Clamp(buGocTuDong + IDLE_TRIM_KI * signedSpeed * dt, IDLE_TRIM_MAX_DEG);
    trimAngle = WrapAngle(BALANCE_TRIM_DEG + buGocTuDong);
  }
  float speedTilt = Clamp(IDLE_SPEED_KP * signedSpeed, IDLE_SPEED_MAX_TILT);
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
  default:
    break;
  }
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
    driveIntegralPWM = 0.0f;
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
    driveIntegralPWM = 0.0f;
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
    driveIntegralPWM = 0.0f;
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

  float baseError = WrapAngle(BALANCE_TRIM_DEG - angle);
  bool baseTwo = fabsf(baseError) >= TWO_WHEEL_ANGLE_DEG;
  float baseDemand = (baseTwo ? KP_TWO : KP_ONE) * baseError -
                     (baseTwo ? KD_TWO : KD_ONE) * rate + integralPWM;
  Bluetooth_Update(dt, angle, rate, baseDemand);

  float error = WrapAngle(gocDat - angle);
  UpdateCorrectionSide(error);

  if (correctionSide == 0 && fabsf(nghiengDieuKhien) < 0.1f &&
      btBrakeDir == 0) {
    integralPWM = 0.0f;
    driveIntegralPWM = 0.0f;
    idleSpeedPwm += (dt / (IDLE_SPEED_TAU_S + dt)) * (0.0f - idleSpeedPwm);
    int16_t idleTurn = (int16_t)lroundf(lenhQuay);
    Motor_Set(0, idleTurn, idleTurn != 0, WHEEL_SWITCH_MS);
    return true;
  }

  // Khi đang di chuyển, nếu góc nghiêng thực tế vượt quá DRIVE_MAX_TILT_DEG
  // thì cộng thêm lực giữ để ép duy trì dưới góc max đó.
  bool driving = fabsf(nghiengDieuKhien) >= 0.1f;
  bool braking = btBrakeDir != 0;
  bool turning = fabsf(lenhQuay) >= 0.5f;
  bool inDrivePid = driving || braking;

  float overTilt = 0.0f;
  if (driving) {
    float trimAngle = WrapAngle(BALANCE_TRIM_DEG + buGocTuDong);
    float tilt = WrapAngle(angle - trimAngle);
    if (tilt > DRIVE_MAX_TILT_DEG) {
      overTilt = DRIVE_MAX_TILT_DEG - tilt;
    } else if (tilt < -DRIVE_MAX_TILT_DEG) {
      overTilt = -DRIVE_MAX_TILT_DEG - tilt;
    }
  }

  // Chọn bộ PID tách riêng:
  // - Đứng yên: giữ nguyên 100% KP_ONE/KD_ONE (1 bánh 100ms) và KP_TWO/KD_TWO.
  // - Đang lái / phanh / quẹo: luôn chạy đồng đều cả 2 bánh bằng bộ PID di
  //   chuyển riêng (KP_DRIVE / KI_DRIVE / KD_DRIVE) giữ chặt góc ~1.0°.
  bool two =
      driving || turning || braking || (fabsf(error) >= TWO_WHEEL_ANGLE_DEG);

  float kp;
  float ki;
  float kd;
  if (braking) {
    kp = KP_DRIVE_BRAKE;
    ki = KI_DRIVE_BRAKE;
    kd = KD_DRIVE_BRAKE;
  } else if (driving) {
    kp = KP_DRIVE;
    ki = KI_DRIVE;
    kd = KD_DRIVE;
  } else {
    kp = two ? KP_TWO : KP_ONE;
    ki = two ? KI_TWO : KI_ONE;
    kd = two ? KD_TWO : KD_ONE;
  }

  const float pwmLimit = (float)MOTOR_LIMIT;
  float pd = kp * error + DRIVE_OVER_TILT_KP * overTilt - kd * rate;

  float pwm;
  if (inDrivePid) {
    integralPWM = 0.0f;
    if (braking) {
      driveIntegralPWM = 0.0f;
      pwm = Clamp(pd, pwmLimit);
    } else {
      float nextDriveI =
          Clamp(driveIntegralPWM + ki * error * dt, DRIVE_INTEGRAL_LIMIT);
      float nextPWM = pd + nextDriveI;
      if (fabsf(nextPWM) <= pwmLimit || nextPWM * error < 0.0f) {
        driveIntegralPWM = nextDriveI;
      }
      pwm = Clamp(pd + driveIntegralPWM, pwmLimit);
    }
  } else {
    driveIntegralPWM = 0.0f;
    float nextIntegral = Clamp(integralPWM + ki * error * dt, INTEGRAL_LIMIT);
    float nextPWM = pd + nextIntegral;
    if (fabsf(nextPWM) <= pwmLimit || nextPWM * error < 0.0f) {
      integralPWM = nextIntegral;
    }
    pwm = Clamp(pd + integralPWM, pwmLimit);
  }

  int16_t command = (int16_t)lroundf(CONTROL_SIGN * pwm);
  idleSpeedPwm +=
      (dt / (IDLE_SPEED_TAU_S + dt)) * ((float)command - idleSpeedPwm);

  // Không bóp turn theo (pwmLimit - |command|) để khi chạy nhanh / max tốc vẫn
  // rẽ được bằng cách giảm tốc độ bánh còn lại bên trong Motor_Set().
  int16_t turn = (int16_t)lroundf(Clamp(lenhQuay, TURN_PWM_MAX));

  Motor_Set(command, turn, two || turn != 0, WHEEL_SWITCH_MS);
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
    Bluetooth_UpdateLed(HAL_GetTick());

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
