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
  BALANCE_KICKING = 7
} BalanceStatus;
/* USER CODE END PTD */

/* USER CODE BEGIN PD */

// Góc đặt và ngưỡng chuyển chế độ
#define BALANCE_TRIM_DEG     -1.5f
#define REACT_ANGLE_DEG       0.5f
#define RELEASE_ANGLE_DEG     0.4f
#define PAUSE_ANGLE_DEG       5.0f
#define PAUSE_DURATION_MS     1000U  // Thời gian chờ trước mỗi cú giật (ms)
#define KICK_PWM_PERCENT       100   // PWM cấp cho mỗi bánh khi giật (1..100%)
#define KICK_DURATION_MS       90U  // Thời gian cấp PWM cho cả hai bánh (ms)
#define KICK_SIGN               1
#if KICK_PWM_PERCENT < 1 || KICK_PWM_PERCENT > 100
#error "KICK_PWM_PERCENT must be between 1 and 100"
#endif
#if PAUSE_DURATION_MS < 1 || KICK_DURATION_MS < 1
#error "Wait and kick durations must be positive"
#endif
#define WHEEL_SWITCH_MS       100U

// PID một bánh
#define KP_ONE               100.0f
#define KI_ONE                0.0f
#define KD_ONE                3.3f

#define MOTOR_LIMIT          1000
#define INTEGRAL_LIMIT       50.0f

// Vòng điều khiển và bộ lọc góc
#define CONTROL_PERIOD_MS     5U
#define CONTROL_MAX_LATE_MS  15U
#define MPU_READ_TIMEOUT_MS   4U
#define FILTER_TAU_S          0.20f
#define MPU_MOUNT_OFFSET_DEG 180.0f

// Chiều điều khiển và chiều lắp motor
#define CONTROL_SIGN          1.0f
#define LEFT_MOTOR_SIGN       1
#define RIGHT_MOTOR_SIGN      1

// MPU6050
#define RAD_TO_DEG           57.2957795f
#define MPU_ADDR_AD0_LOW     (0x68U << 1)
#define MPU_ADDR_AD0_HIGH    (0x69U << 1)
#define MPU_WHO_AM_I         0x75U
#define MPU_PWR_MGMT_1       0x6BU
#define MPU_SMPLRT_DIV       0x19U
#define MPU_CONFIG           0x1AU
#define MPU_GYRO_CONFIG      0x1BU
#define MPU_ACCEL_CONFIG     0x1CU
#define MPU_ACCEL_XOUT_H     0x3BU
#define MPU_GYRO_SCALE       65.5f

// Điều khiển Bluetooth
#define BT_BAUD_RATE         9600U
#define BT_TIMEOUT_MS         500U
#define DRIVE_TILT_DEG          1.0f
#define DRIVE_TILT_RATE         2.0f
#define DRIVE_SIGN             -1.0f
#define TURN_PWM_MAX           60.0f
#define TURN_PWM_RATE         200.0f
#define TURN_SIGN               1.0f
#define DRIVE_ABORT_ANGLE       8.0f
#define DRIVE_ABORT_RATE       60.0f
#define BALANCE_RESERVE_PWM   850.0f

// PA0 = PWM trái, PA1 = PWM phải
// PB12/PB13 = chiều trái, PB14/PB15 = chiều phải
#define PWM_PRESCALER         3U
#define PWM_PERIOD          999U
#define MOTOR_INPUT_PINS    (GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15)
#define MOTOR_ENABLE_PINS   (GPIO_PIN_0 | GPIO_PIN_1)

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
volatile float gocDat = BALANCE_TRIM_DEG;
volatile float nghiengDieuKhien;
volatile float lenhQuay;
volatile uint8_t uuTienCanBang;
volatile int16_t lenhTrai;
volatile int16_t lenhPhai;

volatile uint32_t thoiGianDungMs;

static uint16_t mpuAddress;
volatile uint32_t demLanGiat;
static uint32_t kickSinceMs;
static uint32_t pausedSinceMs;
static bool seedAngle;
static int8_t correctionSide = 0;
static bool balanceWithLeft = true;
static uint32_t lastWheelSwitchMs;
static float integralPWM;
static uint32_t lastControlMs;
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
static float WrapAngle(float angle)
{
  while (angle > 180.0f) {
    angle -= 360.0f;
  }
  while (angle < -180.0f) {
    angle += 360.0f;
  }
  return angle;
}

static void Motor_Stop(void)
{
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0U);
  htim2.Instance->EGR = TIM_EGR_UG;

  HAL_GPIO_WritePin(GPIOB, MOTOR_INPUT_PINS, GPIO_PIN_RESET);

  lenhMotor = 0;
  lenhTrai = 0;
  lenhPhai = 0;
}

static void Motor_SetWheel(int16_t command, int sign, uint32_t channel,
                           uint16_t pin1, uint16_t pin2,
                           volatile int16_t *previous)
{
  if (command == 0 && *previous == 0) {
    return;
  }

  if (command == 0 ||
      (command > 0 && *previous < 0) ||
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
    uint32_t lowPin  = command * sign > 0 ? pin2 : pin1;

    GPIOB->BSRR = (lowPin << 16U) | highPin;
  }

  uint32_t magnitude = (uint32_t)(command > 0 ? command : -command);
  uint32_t compare = magnitude * (PWM_PERIOD + 1U) / MOTOR_LIMIT;

  __HAL_TIM_SET_COMPARE(&htim2, channel, compare);
  *previous = command;
}

static void Motor_SetLeft(int16_t command)
{
  Motor_SetWheel(command, LEFT_MOTOR_SIGN, TIM_CHANNEL_1,
                 GPIO_PIN_12, GPIO_PIN_13, &lenhTrai);
}

static void Motor_SetRight(int16_t command)
{
  Motor_SetWheel(command, RIGHT_MOTOR_SIGN, TIM_CHANNEL_2,
                 GPIO_PIN_14, GPIO_PIN_15, &lenhPhai);
}

static void UpdateCorrectionSide(float error)
{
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

static void Motor_Set(int16_t common, int16_t turn)
{
  // Đổi lượt theo thời gian, không chặn vòng PID 5 ms.
  uint32_t periods = (HAL_GetTick() - lastWheelSwitchMs) / WHEEL_SWITCH_MS;
  lastWheelSwitchMs += periods * WHEEL_SWITCH_MS;

  if ((periods & 1U) != 0U) {
    balanceWithLeft = !balanceWithLeft;
  }

  // Ngắt bánh nghỉ trước khi cấp PWM cho bánh đến lượt.
  if (balanceWithLeft) {
    Motor_SetRight(0);
    Motor_SetLeft(common + turn);
  } else {
    Motor_SetLeft(0);
    Motor_SetRight(common - turn);
  }

  lenhMotor = common;
}

static bool MPU_Write(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(&hi2c1, mpuAddress, reg,
                           I2C_MEMADD_SIZE_8BIT,
                           &value, 1U, 20U) == HAL_OK;
}

static int16_t ReadSigned16(const uint8_t *bytes)
{
  return (int16_t)(((uint16_t)bytes[0] << 8U) | bytes[1]);
}

static bool MPU_Read(float *angle, float *rate)
{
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

static bool MPU_Init(void)
{
  uint8_t id;
  HAL_Delay(100U);

  mpuAddress = MPU_ADDR_AD0_LOW;
  if (HAL_I2C_IsDeviceReady(&hi2c1, mpuAddress, 2U, 10U) != HAL_OK) {
    mpuAddress = MPU_ADDR_AD0_HIGH;
    if (HAL_I2C_IsDeviceReady(&hi2c1, mpuAddress, 2U, 10U) != HAL_OK) {
      return false;
    }
  }

  if (HAL_I2C_Mem_Read(&hi2c1, mpuAddress, MPU_WHO_AM_I,
                       I2C_MEMADD_SIZE_8BIT, &id, 1U, 20U) != HAL_OK ||
      id != 0x68U || !MPU_Write(MPU_PWR_MGMT_1, 0x80U)) {
    return false;
  }

  HAL_Delay(100U);

  if (!MPU_Write(MPU_PWR_MGMT_1, 0x01U) ||
      !MPU_Write(MPU_CONFIG, 0x03U) ||
      !MPU_Write(MPU_SMPLRT_DIV, 0x03U) ||
      !MPU_Write(MPU_GYRO_CONFIG, 0x08U) ||
      !MPU_Write(MPU_ACCEL_CONFIG, 0x00U)) {
    return false;
  }

  HAL_Delay(100U);
  return true;
}

static float Clamp(float value, float limit)
{
  return fmaxf(-limit, fminf(value, limit));
}

static void Bluetooth_Clear(void)
{
  uint32_t interruptMask = __get_PRIMASK();
  __disable_irq();
  lenhBluetooth = 'S';
  __set_PRIMASK(interruptMask);

  nghiengDieuKhien = 0.0f;
  lenhQuay = 0.0f;
  gocDat = BALANCE_TRIM_DEG;
}

static float Approach(float current, float target, float maximumStep)
{
  return current + Clamp(target - current, maximumStep);
}

static void Bluetooth_Update(float dt, float angle, float rate,
                             float baseDemand)
{
  uint32_t interruptMask = __get_PRIMASK();
  __disable_irq();
  char command = lenhBluetooth;
  uint32_t receivedMs = lastBluetoothMs;
  __set_PRIMASK(interruptMask);

  float driveTarget = 0.0f;
  float turnTarget = 0.0f;

  uuTienCanBang = fabsf(angle - BALANCE_TRIM_DEG) >= DRIVE_ABORT_ANGLE ||
                  fabsf(rate) >= DRIVE_ABORT_RATE ||
                  fabsf(baseDemand) >= BALANCE_RESERVE_PWM;

  if (uuTienCanBang) {
    Bluetooth_Clear();
    return;
  }

  if (HAL_GetTick() - receivedMs < BT_TIMEOUT_MS) {
    switch (command) {
      case 'F': driveTarget = DRIVE_SIGN * DRIVE_TILT_DEG; break;
      case 'B': driveTarget = -DRIVE_SIGN * DRIVE_TILT_DEG; break;
      case 'L': turnTarget = -TURN_SIGN * TURN_PWM_MAX; break;
      case 'R': turnTarget = TURN_SIGN * TURN_PWM_MAX; break;
      default: break;
    }
  }

  nghiengDieuKhien = Approach(nghiengDieuKhien, driveTarget,
                              DRIVE_TILT_RATE * dt);
  lenhQuay = Approach(lenhQuay, turnTarget, TURN_PWM_RATE * dt);
  gocDat = BALANCE_TRIM_DEG + nghiengDieuKhien;
}

static void Bluetooth_Receive(uint8_t data)
{
  if (data >= 'a' && data <= 'z') {
    data -= 'a' - 'A';
  }

  switch (data) {
    case 'F':
    case 'B':
    case 'L':
    case 'R':
    case 'S':
      if (trangThai == BALANCE_RUNNING) {
        lastBluetoothMs = HAL_GetTick();
        lenhBluetooth = (char)data;
      }
      break;
    default:
      break;
  }
}

void USART2_IRQHandler(void)
{
  uint32_t status = USART2->SR;

  if (status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE |
                USART_SR_FE | USART_SR_PE)) {
    uint8_t data = (uint8_t)USART2->DR;

    if (status & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
      ++soLoiBluetooth;
      lenhBluetooth = 'S';
    } else {
      ++soByteBluetooth;
      Bluetooth_Receive(data);
    }
  }
}

static void Bluetooth_Init(void)
{
  __HAL_RCC_USART2_CLK_ENABLE();

  MODIFY_REG(AFIO->MAPR,
             AFIO_MAPR_USART2_REMAP | AFIO_MAPR_SWJ_CFG,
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

  USART2->CR1 = 0U;
  USART2->CR2 = 0U;
  USART2->CR3 = 0U;
  USART2->BRR = (HAL_RCC_GetPCLK1Freq() + BT_BAUD_RATE / 2U) /
                BT_BAUD_RATE;

  (void)USART2->SR;
  (void)USART2->DR;

  HAL_NVIC_SetPriority(USART2_IRQn, 3U, 0U);
  HAL_NVIC_EnableIRQ(USART2_IRQn);

  USART2->CR1 = USART_CR1_UE | USART_CR1_TE |
                USART_CR1_RE | USART_CR1_RXNEIE;
}

static void Kick_UpdatePulse(uint32_t now)
{
  if (now - kickSinceMs >= KICK_DURATION_MS) {
    Motor_Stop();
    pausedSinceMs = now;
    thoiGianDungMs = 0U;
    seedAngle = true;
    trangThai = BALANCE_PAUSED;
  }
}

static bool Balance_CanDrive(uint32_t now, float angle)
{
  float magnitude = fabsf(angle);
  if (magnitude < PAUSE_ANGLE_DEG) {
    if (trangThai != BALANCE_RUNNING) {
      lastWheelSwitchMs = now;
      thoiGianDungMs = 0U;
      trangThai = BALANCE_RUNNING;
    }
    return true;
  }

  if (trangThai != BALANCE_PAUSED) {
    trangThai = BALANCE_PAUSED;
    Motor_Stop();
    Bluetooth_Clear();
    integralPWM = 0.0f;
    correctionSide = 0;
    pausedSinceMs = now;
    thoiGianDungMs = 0U;
  }

  thoiGianDungMs = now - pausedSinceMs;
  if (thoiGianDungMs < PAUSE_DURATION_MS) {
    return false;
  }

  int direction = angle > 0.0f ? -1 : 1;
  int magnitudePWM = (int)(MOTOR_LIMIT * KICK_PWM_PERCENT / 100);
  int16_t command = (int16_t)(direction * KICK_SIGN * magnitudePWM);
  Motor_SetLeft(command);
  Motor_SetRight(command);
  htim2.Instance->EGR = TIM_EGR_UG;
  lenhMotor = command;
  kickSinceMs = HAL_GetTick();
  ++demLanGiat;
  trangThai = BALANCE_KICKING;
  return false;
}

static bool Balance_Update(float dt)
{
  float accelAngle;
  float rate;
  if (!MPU_Read(&accelAngle, &rate)) {
    return false;
  }

  float angle = accelAngle;
  if (!seedAngle) {
    float predicted = WrapAngle(gocX + rate * dt);
    float correction = dt / (FILTER_TAU_S + dt);
    angle = WrapAngle(predicted + correction * WrapAngle(accelAngle - predicted));
  }
  seedAngle = false;
  gocX = angle;
  tocDoGocX = rate;

  if (!Balance_CanDrive(HAL_GetTick(), angle)) {
    return true;
  }

  float baseError = WrapAngle(BALANCE_TRIM_DEG - angle);
  float baseDemand = KP_ONE * baseError - KD_ONE * rate + integralPWM;
  Bluetooth_Update(dt, angle, rate, baseDemand);

  float error = WrapAngle(gocDat - angle);
  UpdateCorrectionSide(error);

  if (correctionSide == 0) {
    integralPWM = 0.0f;
    Motor_Set(0, (int16_t)lroundf(lenhQuay));
    return true;
  }

  float pd = KP_ONE * error - KD_ONE * rate;
  float nextIntegral = Clamp(integralPWM + KI_ONE * error * dt,
                             INTEGRAL_LIMIT);
  float nextPWM = pd + nextIntegral;

  if (fabsf(nextPWM) <= MOTOR_LIMIT || nextPWM * error < 0.0f) {
    integralPWM = nextIntegral;
  }

  float pwm = Clamp(pd + integralPWM, MOTOR_LIMIT);
  int16_t command = (int16_t)lroundf(CONTROL_SIGN * pwm);

  float turnRoom = (float)MOTOR_LIMIT - fabsf((float)command);
  int16_t turn = (int16_t)lroundf(Clamp(lenhQuay, turnRoom));

  Motor_Set(command, turn);
  return true;
}
/* USER CODE END 0 */

int main(void)
{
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
    if (trangThai == BALANCE_KICKING) {
      uint32_t now = HAL_GetTick();
      Kick_UpdatePulse(now);
      lastControlMs = now;
      continue;
    }

    if (trangThai != BALANCE_RUNNING && trangThai != BALANCE_PAUSED) {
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
      status = Balance_Update((float)elapsed * 0.001f) ?
               BALANCE_RUNNING : BALANCE_MPU_ERROR;
    }

    if (status != BALANCE_RUNNING) {
      Motor_Stop();
      Bluetooth_Clear();
      trangThai = status;
    }
  }
  /* USER CODE END 3 */
}

void SystemClock_Config(void)
{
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

static void MX_I2C1_Init(void)
{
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

static void MX_TIM2_Init(void)
{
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

static void MX_GPIO_Init(void)
{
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

void Error_Handler(void)
{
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
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  (void)file;
  (void)line;
  Error_Handler();
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
