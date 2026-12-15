/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Complete 6-DOF Robotic Arm Controller Firmware
  *                   Target: STM32F446RE Nucleo
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* Private define ------------------------------------------------------------*/
#define DHT11_PORT          GPIOA
#define DHT11_PIN           GPIO_PIN_1
#define MPU6050_ADDR        (0x68 << 1)
#define MPU6050_PWR_MGMT    0x6B
#define MPU6050_ACCEL_X     0x3B

#define PCA9685_ADDR        (0x40 << 1)
#define PCA9685_MODE1       0x00
#define PCA9685_PRESCALE    0xFE
#define LED0_ON_L           0x06

#define CH_MG995_BASE       0
#define CH_MG995_SHOULDER   1
#define CH_MG995_ELBOW      2
#define CH_SG90_WRIST_P     3
#define CH_SG90_WRIST_R     4
#define CH_SG90_CLAW        5
#define NUM_SERVOS          6

/* Motion smoothing: each servo moves at most SERVO_MAX_STEP_DEG per
 * SERVO_UPDATE_MS, i.e. 2 deg / 20 ms = 100 deg/s. */
#define SERVO_UPDATE_MS     20U
#define SERVO_MAX_STEP_DEG  2.0f
#define SERVO_DEADBAND_DEG  0.05f

/* ACS712 current sensor on PA0 (ADC1_IN0).
 * Sensitivity by chip marking: ELC-05B = 185, ELC-20A = 100, ELC-30A = 66 mV/A.
 * The ACS712 runs on 5 V and idles at 2.5 V. OUT is wired straight to PA0
 * with NO divider, so the current must flow the "reverse" way through the
 * sensor: then OUT only goes DOWN from 2.5 V (to ~0.5 V at 5 A) and never
 * exceeds 3.3 V. Check with a multimeter: OUT must drop below 2.5 V when the
 * servos work; if it rises, swap the two screw-terminal wires.
 * With a 10k/20k divider instead, set ACS712_DIVIDER to (20.0f / 30.0f). */
#define ACS712_MV_PER_A     185.0f
#define ACS712_DIVIDER      1.0f
#define ACS712_SAMPLES      64U
#define ACS712_FILTER_ALPHA 0.5f
#define ADC_VREF            3.3f

/* Collision detection: current is sampled every SERVO_UPDATE_MS (20 ms).
 * COLLISION_CONFIRM_SAMPLES samples in a row above the threshold = collision.
 * The threshold can be changed at runtime with "$CFG,THRESH,<amps>". */
#define COLLISION_THRESHOLD_A     1.5f
#define COLLISION_CONFIRM_SAMPLES 3U     /* 3 x 20 ms = 60 ms */
#define COLLISION_BACKOFF_DEG     8.0f   /* Reflex: move back this far */
#define COLLISION_BLANK_MS        1000U  /* Ignore after boot and RESUME */

#define TELEMETRY_PERIOD_MS 100U   /* 10 Hz telemetry to ESP32 */
#define DHT11_PERIOD_MS     1000U  /* DHT11 needs >= 1 s between reads */

/* Peripheral Handles --------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
TIM_HandleTypeDef htim2;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;
I2C_HandleTypeDef hi2c1;

/* Buffers and State Variables -----------------------------------------------*/
char ros_tx_buf[128];

uint8_t ros_rx_byte = 0;
char ros_rx_buf[64];
uint8_t ros_rx_idx = 0;
volatile uint8_t ros_cmd_flag = 0;

uint8_t esp_rx_byte = 0;
char esp_rx_buf[64];
uint8_t esp_rx_idx = 0;
/* Joint command "<b,s,e,wp,wr,c>" from the ESP32 dashboard, same format as
 * ROS. The ISR copies it here; the main loop applies it. */
char esp_cmd_buf[64];
volatile uint8_t esp_cmd_flag = 0;
volatile uint8_t estop_active = 0;
volatile uint8_t estop_pending = 0;   /* Set by ISR, servos cut in main loop */

/* Collision state. On collision the arm backs off and then HOLDS its
 * position (PWM stays on, so the arm does not drop) until RESUME. */
volatile uint8_t collision_active = 0;
volatile uint8_t collision_rearm = 0;  /* Set by ISR on RESUME */
float collision_threshold_a = COLLISION_THRESHOLD_A;
uint8_t collision_over_count = 0;
uint32_t collision_ignore_until = 0;
float collision_peak_a = 0.0f;

/* Per-servo motion state, indexed by PCA9685 channel */
static const uint8_t servo_is_mg995[NUM_SERVOS] = {1, 1, 1, 0, 0, 0};
float servo_current[NUM_SERVOS] = {90.0f, 90.0f, 90.0f, 90.0f, 90.0f, 0.0f};
float servo_target[NUM_SERVOS]  = {90.0f, 90.0f, 90.0f, 90.0f, 90.0f, 0.0f};

float current_amps = 0.0f;
float acs712_zero_v = 1.65f;
float acs712_filtered_a = 0.0f;
uint8_t dht_temp = 0;
uint8_t dht_humid = 0;
uint8_t dht_fail = 0;
uint8_t dht_err = 0, dht_idle = 0;
uint8_t dht_raw[5] = {0, 0, 0, 0, 0};
int16_t raw_ax = 0, raw_ay = 0, raw_az = 0;
float ax_g = 0.0f, ay_g = 0.0f, az_g = 0.0f;
float gx_dps = 0.0f, gy_dps = 0.0f, gz_dps = 0.0f;
uint8_t mpu_ok = 0;
uint8_t mpu_whoami = 0;
char imu_tx_buf[96];
float vibration_dynamic = 0.0f;

/* Function Prototypes -------------------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);

void delay_us(uint32_t us);
void DHT11_Set_Output(void);
void DHT11_Set_Input(void);
uint8_t DHT11_Read(uint8_t *temperature, uint8_t *humidity);
float Read_ACS712_Current(void);
void ACS712_Calibrate(void);
void MPU6050_Init_Device(void);
void MPU6050_Read_Sensor(void);
void PCA9685_Init(void);
void PCA9685_SetPWM(uint8_t channel, uint16_t on, uint16_t off);
void Servo_SetAngle(uint8_t channel, uint8_t is_mg995, float angle);
void Emergency_Stop_Servos(void);
void Servo_SetTarget(uint8_t channel, float angle);
void Servo_UpdateSmoothing(void);

/* Helper Functions & Hardware Drivers ---------------------------------------*/
void delay_us(uint32_t us)
{
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  while (__HAL_TIM_GET_COUNTER(&htim2) < us);
}

void DHT11_Set_Output(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = DHT11_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(DHT11_PORT, &GPIO_InitStruct);
}

void DHT11_Set_Input(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = DHT11_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(DHT11_PORT, &GPIO_InitStruct);
}

uint8_t DHT11_Read(uint8_t *temperature, uint8_t *humidity)
{
  uint8_t data[5] = {0, 0, 0, 0, 0};
  uint32_t timeout = 0;

  /* Diagnostics, sent to ROS as $DHT,err,idle,b0..b4:
   * err 0 ok, 1 no response (line stays high), 2 response stuck low,
   * 3 response stuck high, 4+i timeout in bit i, 50 checksum wrong.
   * idle = pin level before the start pulse (1 = pull-up present). */
  DHT11_Set_Input();
  dht_idle = (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_SET);
  dht_err = 0;

  DHT11_Set_Output();
  HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_RESET);
  HAL_Delay(18);

  HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_SET);
  delay_us(30);

  DHT11_Set_Input();
  (void)timeout;

/* Wait while the pin is at `level`, at most `us` microseconds (TIM2 = 1 MHz).
 * On timeout record the error code and give up. */
#define DHT_WAIT_WHILE(level, us, code)                                   \
  do {                                                                    \
    __HAL_TIM_SET_COUNTER(&htim2, 0);                                     \
    while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == (level))            \
      if (__HAL_TIM_GET_COUNTER(&htim2) > (us)) { dht_err = (code);       \
                                                  return 0; }             \
  } while (0)

  DHT_WAIT_WHILE(GPIO_PIN_SET, 200, 1);     /* sensor pulls low ~80 us */
  DHT_WAIT_WHILE(GPIO_PIN_RESET, 200, 2);   /* ... then high ~80 us */
  DHT_WAIT_WHILE(GPIO_PIN_SET, 200, 3);

  for (int i = 0; i < 40; i++)
  {
    DHT_WAIT_WHILE(GPIO_PIN_RESET, 200, 4 + i);   /* ~50 us low gap */
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_SET)
    {
      if (__HAL_TIM_GET_COUNTER(&htim2) > 200)
      {
        dht_err = 4 + i;
        return 0;
      }
    }
    /* High pulse: ~26-28 us = 0, ~70 us = 1 */
    if (__HAL_TIM_GET_COUNTER(&htim2) > 45)
    {
      data[i / 8] |= (1 << (7 - (i % 8)));
    }
  }
#undef DHT_WAIT_WHILE

  for (int k = 0; k < 5; k++)
  {
    dht_raw[k] = data[k];
  }
  if (data[4] == ((data[0] + data[1] + data[2] + data[3]) & 0xFF))
  {
    *humidity = data[0];
    *temperature = data[2];
    return 1;
  }
  dht_err = 50;
  return 0;
}

/* Average ACS712_SAMPLES conversions and return the voltage at the MCU pin. */
static float ACS712_ReadPinVoltage(void)
{
  uint32_t adc_accum = 0;
  uint16_t ok = 0;

  for (uint16_t i = 0; i < ACS712_SAMPLES; i++)
  {
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
    {
      adc_accum += HAL_ADC_GetValue(&hadc1);
      ok++;
    }
    HAL_ADC_Stop(&hadc1);
  }
  if (ok == 0) return 0.0f;
  return ((float)adc_accum / ok) * ADC_VREF / 4095.0f;
}

/* Measure the zero-current output. Call while no servo is being driven. */
void ACS712_Calibrate(void)
{
  float sum = 0.0f;
  for (uint8_t i = 0; i < 20; i++)
  {
    sum += ACS712_ReadPinVoltage();
    HAL_Delay(5);
  }
  acs712_zero_v = sum / 20.0f;
}

float Read_ACS712_Current(void)
{
  float v = ACS712_ReadPinVoltage();
  /* Sensitivity as seen at the pin, after the divider */
  float amps = fabsf((v - acs712_zero_v) /
                     (ACS712_MV_PER_A * 0.001f * ACS712_DIVIDER));
  /* Light low-pass filter to tame ACS712 noise */
  acs712_filtered_a += ACS712_FILTER_ALPHA * (amps - acs712_filtered_a);
  return acs712_filtered_a;
}

/* Wake and configure the MPU6050. Sets mpu_ok on success. Safe to call
 * again later (the main loop retries every second while it is missing,
 * so the sensor can be plugged in while the board runs). */
void MPU6050_Init_Device(void)
{
  uint8_t who = 0;
  uint8_t data;

  mpu_ok = 0;
  if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x75, 1, &who, 1, 10) != HAL_OK)
  {
    return;
  }
  /* Genuine MPU6050 says 0x68; many GY-521 clones say 0x70/0x72/0x98 */
  if (who == 0x00 || who == 0xFF)
  {
    return;
  }
  mpu_whoami = who;

  data = 0x01;  /* Wake up, clock from X gyro PLL */
  HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_PWR_MGMT, 1, &data, 1, 10);
  HAL_Delay(5);
  data = 0x09;  /* Sample rate = 1 kHz / (1 + 9) = 100 Hz */
  HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x19, 1, &data, 1, 10);
  data = 0x03;  /* Digital low-pass filter ~44 Hz */
  HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x1A, 1, &data, 1, 10);
  data = 0x00;  /* Gyro +-250 deg/s (131 LSB per deg/s) */
  HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x1B, 1, &data, 1, 10);
  data = 0x00;  /* Accel +-2 g (16384 LSB per g) */
  if (HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x1C, 1, &data, 1, 10) == HAL_OK)
  {
    mpu_ok = 1;
  }
}

/* Read accel + gyro (14 bytes from 0x3B). Clears mpu_ok on failure. */
void MPU6050_Read_Sensor(void)
{
  uint8_t b[14];
  if (!mpu_ok)
  {
    return;
  }
  if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_ACCEL_X, 1, b, 14, 10) != HAL_OK)
  {
    mpu_ok = 0;            /* Retried by the main loop */
    vibration_dynamic = 0.0f;
    return;
  }
  raw_ax = (int16_t)(b[0] << 8 | b[1]);
  raw_ay = (int16_t)(b[2] << 8 | b[3]);
  raw_az = (int16_t)(b[4] << 8 | b[5]);
  /* b[6..7] is the chip temperature, unused */
  int16_t raw_gx = (int16_t)(b[8] << 8 | b[9]);
  int16_t raw_gy = (int16_t)(b[10] << 8 | b[11]);
  int16_t raw_gz = (int16_t)(b[12] << 8 | b[13]);

  ax_g = (float)raw_ax / 16384.0f;
  ay_g = (float)raw_ay / 16384.0f;
  az_g = (float)raw_az / 16384.0f;
  gx_dps = (float)raw_gx / 131.0f;
  gy_dps = (float)raw_gy / 131.0f;
  gz_dps = (float)raw_gz / 131.0f;

  float total_g = sqrtf((ax_g * ax_g) + (ay_g * ay_g) + (az_g * az_g));
  vibration_dynamic = fabsf(total_g - 1.0f);
}

void PCA9685_Init(void)
{
  uint8_t mode = 0x10;
  HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDR, PCA9685_MODE1, 1, &mode, 1, 100);

  uint8_t prescale = 0x79; /* 50 Hz PWM frequency */
  HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDR, PCA9685_PRESCALE, 1, &prescale, 1, 100);

  mode = 0x20;
  HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDR, PCA9685_MODE1, 1, &mode, 1, 100);
  HAL_Delay(5);
}

void PCA9685_SetPWM(uint8_t channel, uint16_t on, uint16_t off)
{
  uint8_t data[4];
  data[0] = on & 0xFF;
  data[1] = on >> 8;
  data[2] = off & 0xFF;
  data[3] = off >> 8;
  HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDR, (LED0_ON_L + (4 * channel)), 1, data, 4, 100);
}

void Servo_SetAngle(uint8_t channel, uint8_t is_mg995, float angle)
{
  if (angle < 0.0f) angle = 0.0f;
  if (angle > 180.0f) angle = 180.0f;

  uint16_t min_ticks = is_mg995 ? 143 : 102;
  uint16_t max_ticks = is_mg995 ? 471 : 492;

  uint16_t off_ticks = (uint16_t)(min_ticks + ((angle / 180.0f) * (max_ticks - min_ticks)));
  PCA9685_SetPWM(channel, 0, off_ticks);
}

void Emergency_Stop_Servos(void)
{
  for (uint8_t ch = 0; ch < NUM_SERVOS; ch++)
  {
    PCA9685_SetPWM(ch, 0, 0);
    /* Forget any unfinished move so RESUME does not continue it */
    servo_target[ch] = servo_current[ch];
  }
}

void Servo_SetTarget(uint8_t channel, float angle)
{
  if (angle < 0.0f) angle = 0.0f;
  if (angle > 180.0f) angle = 180.0f;
  servo_target[channel] = angle;
}

/* Move each servo one rate-limited step toward its target.
 * Call every SERVO_UPDATE_MS. Only writes channels that actually move. */
void Servo_UpdateSmoothing(void)
{
  for (uint8_t ch = 0; ch < NUM_SERVOS; ch++)
  {
    float diff = servo_target[ch] - servo_current[ch];
    if (fabsf(diff) < SERVO_DEADBAND_DEG)
    {
      continue;
    }
    if (diff > SERVO_MAX_STEP_DEG)  diff = SERVO_MAX_STEP_DEG;
    if (diff < -SERVO_MAX_STEP_DEG) diff = -SERVO_MAX_STEP_DEG;

    servo_current[ch] += diff;
    Servo_SetAngle(ch, servo_is_mg995[ch], servo_current[ch]);
  }
}

/* Reflex after a collision: every joint that was still moving reverses by
 * COLLISION_BACKOFF_DEG. Joints that were standing still keep their place. */
void Collision_Trigger(float amps)
{
  collision_active = 1;
  collision_peak_a = amps;
  for (uint8_t ch = 0; ch < NUM_SERVOS; ch++)
  {
    float diff = servo_target[ch] - servo_current[ch];
    if (fabsf(diff) < SERVO_DEADBAND_DEG)
    {
      servo_target[ch] = servo_current[ch];
      continue;
    }
    float back = (diff > 0.0f) ? -COLLISION_BACKOFF_DEG : COLLISION_BACKOFF_DEG;
    float t = servo_current[ch] + back;
    if (t < 0.0f) t = 0.0f;
    if (t > 180.0f) t = 180.0f;
    servo_target[ch] = t;
  }
}

/* Handle "$..." control lines from ROS 2 (USB). Returns 1 if handled. */
static int Handle_Ros_Control(const char *s, uint32_t now)
{
  if (strncmp(s, "$CMD,RESUME", 11) == 0)
  {
    estop_active = 0;
    collision_active = 0;
    collision_over_count = 0;
    collision_ignore_until = now + COLLISION_BLANK_MS;
    return 1;
  }
  if (strncmp(s, "$CMD,HALT", 9) == 0)
  {
    estop_active = 1;
    estop_pending = 1;
    return 1;
  }
  if (strncmp(s, "$CFG,THRESH,", 12) == 0)
  {
    char *end;
    float v = strtof(s + 12, &end);
    if (end != s + 12 && v > 0.05f && v < 5.0f)
    {
      collision_threshold_a = v;
    }
    return 1;
  }
  return 0;
}

/* Parse "<b,s,e,wp,wr,c>" into out[6]. Returns 1 on success.
 * Uses strtof because newlib-nano's sscanf cannot read %f unless the
 * build links -u _scanf_float, which this project does not. */
static int Parse_Ros_Command(const char *s, float out[NUM_SERVOS])
{
  if (*s++ != '<')
  {
    return 0;
  }
  for (uint8_t i = 0; i < NUM_SERVOS; i++)
  {
    char *end;
    out[i] = strtof(s, &end);
    if (end == s)
    {
      return 0;
    }
    s = end;
    if (*s++ != ((i < NUM_SERVOS - 1) ? ',' : '>'))
    {
      return 0;
    }
  }
  return 1;
}

/* A noise/framing/overrun error (e.g. while plugging in the ESP32 wires)
 * makes HAL abort interrupt reception. Clear the error and start listening
 * again, dropping the partial line, so commands keep working. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  __HAL_UART_CLEAR_OREFLAG(huart);
  if (huart->Instance == USART2)
  {
    ros_rx_idx = 0;
    HAL_UART_Receive_IT(&huart2, &ros_rx_byte, 1);
  }
  else if (huart->Instance == USART6)
  {
    esp_rx_idx = 0;
    HAL_UART_Receive_IT(&huart6, &esp_rx_byte, 1);
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    if (ros_rx_byte == '\n' || ros_rx_byte == '\r')
    {
      if (ros_rx_idx > 0)
      {
        ros_rx_buf[ros_rx_idx] = '\0';
        ros_cmd_flag = 1;
        ros_rx_idx = 0;
      }
    }
    else if (ros_rx_idx < sizeof(ros_rx_buf) - 1)
    {
      ros_rx_buf[ros_rx_idx++] = (char)ros_rx_byte;
    }
    HAL_UART_Receive_IT(&huart2, &ros_rx_byte, 1);
  }

  if (huart->Instance == USART6)
  {
    if (esp_rx_byte == '\n' || esp_rx_byte == '\r')
    {
      if (esp_rx_idx > 0)
      {
        esp_rx_buf[esp_rx_idx] = '\0';
        if (strncmp(esp_rx_buf, "$CMD,HALT", 9) == 0)
        {
          /* No I2C from the ISR: it could collide with a transfer the main
           * loop is in the middle of. The main loop cuts the servos. */
          estop_active = 1;
          estop_pending = 1;
        }
        else if (strncmp(esp_rx_buf, "$CMD,RESUME", 11) == 0)
        {
          estop_active = 0;
          collision_active = 0;
          collision_rearm = 1;  /* Main loop restarts the blanking window */
        }
        else if (esp_rx_buf[0] == '<' && !esp_cmd_flag)
        {
          memcpy(esp_cmd_buf, esp_rx_buf, esp_rx_idx + 1);
          esp_cmd_flag = 1;
        }
        esp_rx_idx = 0;
      }
    }
    else if (esp_rx_idx < sizeof(esp_rx_buf) - 1)
    {
      esp_rx_buf[esp_rx_idx++] = (char)esp_rx_byte;
    }
    HAL_UART_Receive_IT(&huart6, &esp_rx_byte, 1);
  }
}

/* Main Entry Point ----------------------------------------------------------*/
int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_USART6_UART_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_I2C1_Init();

  HAL_TIM_Base_Start(&htim2);

  HAL_UART_Receive_IT(&huart2, &ros_rx_byte, 1);
  HAL_UART_Receive_IT(&huart6, &esp_rx_byte, 1);

  /* Zero the current sensor before the PCA9685 starts driving servos */
  HAL_Delay(200);
  ACS712_Calibrate();

  PCA9685_Init();
  MPU6050_Init_Device();

  /* Set neutral position on startup (jumps directly; servo position is
   * unknown at power-up so there is nothing to smooth from) */
  for (uint8_t ch = 0; ch < NUM_SERVOS; ch++)
  {
    Servo_SetAngle(ch, servo_is_mg995[ch], servo_current[ch]);
  }

  HAL_Delay(500);

  uint32_t last_servo_tick = HAL_GetTick();
  uint32_t last_telemetry_tick = last_servo_tick;
  uint32_t last_dht_tick = last_servo_tick - DHT11_PERIOD_MS; /* read at once */
  collision_ignore_until = last_servo_tick + COLLISION_BLANK_MS;
  uint32_t last_mpu_try = last_servo_tick;

  while (1)
  {
    uint32_t now = HAL_GetTick();

    /* 1. Emergency stop requested by ESP32 (flag set in UART ISR) */
    if (estop_pending)
    {
      estop_pending = 0;
      Emergency_Stop_Servos();
    }

    /* 2. Accept new ROS 2 joint angle targets */
    if (ros_cmd_flag)
    {
      char cmd[sizeof(ros_rx_buf)];
      __disable_irq();
      memcpy(cmd, ros_rx_buf, sizeof(cmd));
      ros_cmd_flag = 0;
      __enable_irq();

      /* Commands arriving during E-stop or collision are dropped */
      /* Values arrive in PCA9685 channel order: b, s, e, wp, wr, c */
      float angles[NUM_SERVOS];
      if (Handle_Ros_Control(cmd, now))
      {
        /* RESUME / HALT / threshold change handled */
      }
      else if (!estop_active && !collision_active &&
               Parse_Ros_Command(cmd, angles))
      {
        for (uint8_t ch = 0; ch < NUM_SERVOS; ch++)
        {
          Servo_SetTarget(ch, angles[ch]);
        }
      }
    }

    /* 2b. Joint targets from the ESP32 dashboard (manual / automate mode).
     * Same rules as ROS: dropped during E-stop or collision hold. */
    if (esp_cmd_flag)
    {
      char cmd[sizeof(esp_cmd_buf)];
      __disable_irq();
      memcpy(cmd, esp_cmd_buf, sizeof(cmd));
      esp_cmd_flag = 0;
      __enable_irq();

      float angles[NUM_SERVOS];
      if (!estop_active && !collision_active &&
          Parse_Ros_Command(cmd, angles))
      {
        for (uint8_t ch = 0; ch < NUM_SERVOS; ch++)
        {
          Servo_SetTarget(ch, angles[ch]);
        }
      }
    }

    /* 3. Step servos toward their targets every SERVO_UPDATE_MS */
    if ((now - last_servo_tick) >= SERVO_UPDATE_MS)
    {
      last_servo_tick = now;

      if (collision_rearm)
      {
        collision_rearm = 0;
        collision_over_count = 0;
        collision_ignore_until = now + COLLISION_BLANK_MS;
      }

      /* Collision check at 50 Hz */
      current_amps = Read_ACS712_Current();
      if (!estop_active && !collision_active &&
          (int32_t)(now - collision_ignore_until) >= 0)
      {
        if (current_amps > collision_threshold_a)
        {
          if (++collision_over_count >= COLLISION_CONFIRM_SAMPLES)
          {
            Collision_Trigger(current_amps);
          }
        }
        else
        {
          collision_over_count = 0;
        }
      }

      /* Still runs during a collision so the back-off move happens */
      if (!estop_active)
      {
        Servo_UpdateSmoothing();
      }

      /* IMU at 50 Hz: read all 6 axes and stream them to ROS 2 (USB only;
       * the ESP32 keeps getting just the $LOG line):
       * $IMU,ms,ax,ay,az,gx,gy,gz   accel in g, gyro in deg/s */
      if (!mpu_ok && (now - last_mpu_try) >= 1000U)
      {
        last_mpu_try = now;
        MPU6050_Init_Device();
      }
      MPU6050_Read_Sensor();
      if (mpu_ok)
      {
        int n = snprintf(imu_tx_buf, sizeof(imu_tx_buf),
                         "$IMU,%lu,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
                         (unsigned long)now, ax_g, ay_g, az_g,
                         gx_dps, gy_dps, gz_dps);
        if (n > 0 && n < (int)sizeof(imu_tx_buf))
        {
          HAL_UART_Transmit(&huart2, (uint8_t *)imu_tx_buf, n, 10);
        }
      }
    }

    /* 4. Sample sensors and send telemetry to ESP32 at 10 Hz */
    if ((now - last_telemetry_tick) >= TELEMETRY_PERIOD_MS)
    {
      last_telemetry_tick = now;

      /* DHT11 read blocks ~25 ms, so only do it once per second */
      if ((now - last_dht_tick) >= DHT11_PERIOD_MS)
      {
        last_dht_tick = now;
        /* One failed read (checksum or timing glitch) keeps the last good
         * value; only after 5 failures in a row report 0/0 = "no sensor". */
        uint8_t t, h;
        if (DHT11_Read(&t, &h) && h > 0 && h <= 100 && t <= 60)
        {
          dht_temp = t;
          dht_humid = h;
          dht_fail = 0;
        }
        else if (++dht_fail >= 5)
        {
          dht_fail = 5;
          dht_temp = 0;
          dht_humid = 0;
        }
        /* Diagnostic line for ROS (USB only) */
        int dn = snprintf(imu_tx_buf, sizeof(imu_tx_buf),
                          "$DHT,%u,%u,%u,%u,%u,%u,%u\n", dht_err, dht_idle,
                          dht_raw[0], dht_raw[1], dht_raw[2], dht_raw[3],
                          dht_raw[4]);
        if (dn > 0 && dn < (int)sizeof(imu_tx_buf))
        {
          HAL_UART_Transmit(&huart2, (uint8_t *)imu_tx_buf, dn, 10);
        }
      }

      /* One telemetry line, sent to both the ESP32 (USART6) and ROS 2
       * (USART2, USB), with the angles each servo is actually being driven
       * to (after smoothing):
       * $LOG,ms,amps,vib,temp,humid,a0..a5,estop
       * estop: 0 = running, 1 = emergency stop, 2 = collision (holding)
       * Documented for the ESP32 side in ESP32_CONTEXT.md. */
      int len = snprintf(ros_tx_buf, sizeof(ros_tx_buf),
                     "$LOG,%lu,%.3f,%.3f,%u,%u,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%u\n",
                     (unsigned long)now, current_amps, vibration_dynamic,
                     dht_temp, dht_humid,
                     servo_current[0], servo_current[1], servo_current[2],
                     servo_current[3], servo_current[4], servo_current[5],
                     estop_active ? 1u : (collision_active ? 2u : 0u));
      if (len > 0 && len < (int)sizeof(ros_tx_buf))
      {
        HAL_UART_Transmit(&huart6, (uint8_t *)ros_tx_buf, len, 50);
        HAL_UART_Transmit(&huart2, (uint8_t *)ros_tx_buf, len, 50);
      }

      /* Heartbeat LED */
      HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }
  }
}

/* Hardware Configuration Functions ------------------------------------------*/
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;   /* TIM2 clock 84 MHz / 84 = 1 tick per us */
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART6_UART_Init(void)
{
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif
