/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file  
  * @brief 
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  int16_t x_r, y_r, z_r;                 // raw counts
  float x, y, z;                         // scaled (g for accel, dps for gyro)
  float x_offset, y_offset, z_offset;    // calibration offsets
} sensor;

typedef struct {
  float kp, ki, kd;
  float integral;                        // accumulated error (deg*s)
  float i_limit;                         // anti-windup clamp on integral
} pid_ctrl_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---- Timing: ONE dt used by the filter AND the PID ---- */
#define DT            0.01f      // 100 Hz, must match TIM6 (PSC 4799, ARR 99 @ 48 MHz)
#define ALPHA         0.98f      // gyro weight
#define RAD_TO_DEG    57.2958f
#define CAL_SAMPLES   200
/* ---- Telemetry switch ---- */
#define ENABLE_LOGGING 1         // 1 = UART telemetry + I2C diagnostics, 0 = all logging code removed
#define UART_DIVIDER  5          // 100 Hz / 5 = 20 Hz print rate

#define ACC_SCALE     0.0039f    // g per LSB (10-bit, 3.9 mg/LSB)
#define GYRO_SENS     0.00875f   // dps per LSB at 245 dps
#define ACC_SIGN      1.0f       // flip to -1.0f if the angle sign is wrong
#define GYRO_SIGN     1.0f       // flip to -1.0f if gyro and accel disagree

/* ---- PID tuning (starting values, units: PWM counts per degree etc.) ---- */
#define SETPOINT_DEG  0.0f       // upright = 0 deg
#define KP            32.0f     // 40 deg error -> saturated output
#define KI            0.0f       // removes steady lean / offset
#define KD            0.9f       // acts on gyro rate (damping)
#define I_LIMIT       10.0f      // max |integral| in deg*s  -> max I term = KI*10
#define DEADBAND_DEG  1.0f       // |error| below this -> motors off (no twitching)

/* ---- Motor settings ---- */
#define PWM_MAX       999       // = TIM3 ARR
#define PWM_MIN       0          // minimum duty that actually starts the motors
#define RIGHT_INVERT  1          // set to 1 if the right motor turns the wrong way
#define LEFT_INVERT   1          // set to 1 if the left motor turns the wrong way
#define STOP          0
#define FORWARD       1
#define BACKWARD      2

/* Gyroscope (SPI) */
#define G_CTRL_REG1   0x20
#define G_CTRL_REG1_V 0xCF       // 760 Hz ODR, power on, XYZ enabled
#define G_OUT_X_L     0x28
#define G_OUT_X_H     0x29
#define G_OUT_Y_L     0x2A
#define G_OUT_Y_H     0x2B
#define G_OUT_Z_L     0x2C
#define G_OUT_Z_H     0x2D
#define SPI_READ_BIT  0x80       // bit 7 = 1 -> read, bit 6 = 0 -> no auto-increment

/* Accelerometer (I2C) */
#define LSM_W         0x32
#define LSM_R         0x33
#define A_CTRL_REG1   0x20
#define A_CTRL_REG4   0x23
#define A_OUT_X_L     0x28
#define A_OUT_X_H     0x29
#define A_OUT_Y_L     0x2A
#define A_OUT_Y_H     0x2B
#define A_OUT_Z_L     0x2C
#define A_OUT_Z_H     0x2D
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart1;

PCD_HandleTypeDef hpcd_USB_FS;

/* USER CODE BEGIN PV */
sensor acc  = {0};
sensor gyro = {0};

pid_ctrl_t pid = { KP, KI, KD, 0.0f, I_LIMIT };

volatile float shared_angle  = 0;     // filtered angle
volatile float shared_acc    = 0;     // accelerometer angle
volatile float shared_gyro   = 0;     // gyro rate
volatile float shared_output = 0;     // PID output (signed, PWM counts)

#if ENABLE_LOGGING
volatile float shared_acc_xyz[3]  = {0};   // accel x,y,z in g (offset removed)
volatile float shared_gyro_xyz[3] = {0};   // gyro x,y,z in dps (offset removed)
#endif

volatile uint8_t  display_flag = 0;
volatile uint32_t i2c_errors   = 0;
volatile uint8_t  acc_ctrl1_readback = 0;   // should read 0x67 if the accel init worked
volatile uint32_t i2c_last_status = 0;      // HAL status of last failed I2C call (1=ERROR 2=BUSY 3=TIMEOUT)
volatile uint32_t i2c_last_code   = 0;      // hi2c1.ErrorCode of last failure
volatile uint8_t  i2c_found[4]    = {0};    // 7-bit addresses that answered the bus scan
volatile uint8_t  i2c_nfound      = 0;

#if ENABLE_LOGGING
char msg[256];
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USB_PCD_Init(void);
/* USER CODE BEGIN PFP */

static inline void cs_low(void)  { HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET); }
static inline void cs_high(void) { HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET); }

/* ---------- Gyroscope (SPI) ---------- */
void gyro_write_reg(uint8_t reg, uint8_t val) {
  uint8_t tx[2] = { (uint8_t)(reg & 0x3F), val };
  uint8_t rx[2];
  cs_low();
  HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 10);
  cs_high();
}

// Read one register: transmit the address, then receive the value
uint8_t gyro_read_reg(uint8_t reg) {
  uint8_t cmd = SPI_READ_BIT | reg;
  uint8_t val = 0;
  cs_low();
  HAL_SPI_Transmit(&hspi1, &cmd, 1, 5);
  HAL_SPI_Receive(&hspi1, &val, 1, 5);
  cs_high();
  return val;
}

// Read a low/high register pair and merge into a signed 16-bit value
int16_t gyro_read_axis(uint8_t low_reg, uint8_t high_reg) {
  uint8_t low  = gyro_read_reg(low_reg);
  uint8_t high = gyro_read_reg(high_reg);
  return (int16_t)(((uint16_t)high << 8) | low);
}

void Init_Gyro(void) {
  cs_high();                                    // CS idles high
  gyro_write_reg(G_CTRL_REG1, G_CTRL_REG1_V);   // power on, enable XYZ
}

// Raw reads, scaled to dps, offset removed
void Read_Gyro(sensor *g) {
  // Control only needs the Y rate; X and Z are read just for the log
  g->y_r = gyro_read_axis(G_OUT_Y_L, G_OUT_Y_H);
  g->y = g->y_r * GYRO_SENS - g->y_offset;
#if ENABLE_LOGGING
  g->x_r = gyro_read_axis(G_OUT_X_L, G_OUT_X_H);
  g->z_r = gyro_read_axis(G_OUT_Z_L, G_OUT_Z_H);
  g->x = g->x_r * GYRO_SENS - g->x_offset;
  g->z = g->z_r * GYRO_SENS - g->z_offset;
#endif
}

/* ---------- Accelerometer (I2C): one register per read ---------- */
uint8_t lsm_read_reg(uint8_t reg) {
  uint8_t val = 0;
  HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, LSM_R, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 5);
  if (st != HAL_OK) {
    i2c_errors++;
    i2c_last_status = (uint32_t)st;
    i2c_last_code   = hi2c1.ErrorCode;
  }
  return val;
}

void lsm_write_reg(uint8_t reg, uint8_t val) {
  HAL_I2C_Mem_Write(&hi2c1, LSM_W, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 10);
}

// Low + high byte merged, shifted right 6 (10-bit left-justified data)
int16_t lsm_read_axis(uint8_t low_reg, uint8_t high_reg) {
  uint8_t low  = lsm_read_reg(low_reg);
  uint8_t high = lsm_read_reg(high_reg);
  return ((int16_t)(((uint16_t)high << 8) | low)) >> 6;
}

void Init_LSM(void) {
  lsm_write_reg(A_CTRL_REG1, 0x67);   // 200 Hz, normal mode, XYZ enabled
  lsm_write_reg(A_CTRL_REG4, 0x80);   // BDU on, +-2g
}

void Read_LSM(sensor *a) {
  // Control only needs X and Z (atan2); Y is read just for the log
  a->x_r = lsm_read_axis(A_OUT_X_L, A_OUT_X_H);
  a->z_r = lsm_read_axis(A_OUT_Z_L, A_OUT_Z_H);
  a->x = a->x_r * ACC_SCALE - a->x_offset;
  a->z = a->z_r * ACC_SCALE - a->z_offset;
#if ENABLE_LOGGING
  a->y_r = lsm_read_axis(A_OUT_Y_L, A_OUT_Y_H);
  a->y = a->y_r * ACC_SCALE - a->y_offset;
#endif
}

/* ---------- Calibration (board flat and still) ---------- */
void Offset_Gyro(sensor *g) {
  float sx = 0, sy = 0, sz = 0;
  g->x_offset = g->y_offset = g->z_offset = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    Read_Gyro(g);
    sx += g->x; sy += g->y; sz += g->z;
    HAL_Delay(10);
  }
  g->x_offset = sx / CAL_SAMPLES;
  g->y_offset = sy / CAL_SAMPLES;
  g->z_offset = sz / CAL_SAMPLES;
}

void Offset_LSM(sensor *a) {
  float sx = 0, sy = 0, sz = 0;
  a->x_offset = a->y_offset = a->z_offset = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    Read_LSM(a);
    sx += a->x; sy += a->y; sz += a->z;
    HAL_Delay(10);
  }
  a->x_offset = sx / CAL_SAMPLES;
  a->y_offset = sy / CAL_SAMPLES;
  a->z_offset = -1.0f + sz / CAL_SAMPLES;   // flat board should read +1 g on Z
}

/* ---------- Angle math ---------- */
// Tilt about the Y axis: gravity moves between the X and Z axes
float Acc_Angle(const sensor *a) {
  return ACC_SIGN * atan2f(a->x, a->z) * RAD_TO_DEG;
}

// angle = 0.98 * (angle + gyro * dt) + 0.02 * acc
float Filter_Angle(float prev_angle, float gyro_rate, float acc_angle) {
  return ALPHA * (prev_angle + gyro_rate * DT) + (1.0f - ALPHA) * acc_angle;
}

/* ---------- PID controller ---------- */
// error = angle - setpoint, so a forward tilt (+angle) gives a positive output.
// P : proportional to the current error
// I : integral of error * DT, clamped (anti-windup)
// D : derivative of the error. The setpoint is constant, so d(error)/dt equals
//     the angle rate, which the gyro measures directly (less noisy than
//     differentiating the angle).
float PID_Update(pid_ctrl_t *p, float setpoint, float angle, float rate_dps) {
  float error = angle - setpoint;

  p->integral += error * DT;
  if (p->integral >  p->i_limit) p->integral =  p->i_limit;   // anti-windup
  if (p->integral < -p->i_limit) p->integral = -p->i_limit;

  float out = p->kp * error + p->ki * p->integral + p->kd * rate_dps;

  if (out >  (float)PWM_MAX) out =  (float)PWM_MAX;           // output saturation
  if (out < -(float)PWM_MAX) out = -(float)PWM_MAX;

  // Dead band: tiny angles -> motors off, and don't let the integral creep
  if (fabsf(error) < DEADBAND_DEG) {
    out = 0.0f;
    p->integral = 0.0f;
  }
  return out;
}

void PID_Reset(pid_ctrl_t *p) { p->integral = 0.0f; }

/* ---------- Motors ---------- */
void setRightMotor(uint8_t dir, uint16_t speed) {
  if (speed > PWM_MAX) speed = PWM_MAX;
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, speed);
  if (dir == FORWARD) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
  } else if (dir == BACKWARD) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
  }
}

void setLeftMotor(uint8_t dir, uint16_t speed) {
  if (speed > PWM_MAX) speed = PWM_MAX;
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, speed);
  if (dir == FORWARD) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_7, GPIO_PIN_RESET);
  } else if (dir == BACKWARD) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_7, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_7, GPIO_PIN_RESET);
  }
}

static uint8_t flip_dir(uint8_t d) {
  if (d == FORWARD)  return BACKWARD;
  if (d == BACKWARD) return FORWARD;
  return STOP;
}

// Signed control output -> direction (sign) + PWM duty (magnitude)
void Motors_Drive(float u) {
  uint8_t dir;
  uint16_t duty;

  if (u == 0.0f) {
    dir = STOP;
    duty = 0;
  } else {
    dir = (u > 0.0f) ? FORWARD : BACKWARD;
    float mag = fabsf(u);                                     // 0..PWM_MAX
    // map 0..PWM_MAX onto PWM_MIN..PWM_MAX to beat motor static friction
    duty = (uint16_t)(PWM_MIN + (mag / (float)PWM_MAX) * (float)(PWM_MAX - PWM_MIN));
  }

  uint8_t r_dir = RIGHT_INVERT ? flip_dir(dir) : dir;
  uint8_t l_dir = LEFT_INVERT  ? flip_dir(dir) : dir;
  setRightMotor(r_dir, duty);
  setLeftMotor(l_dir, duty);
}

/* ---------- UART output ---------- */
#if ENABLE_LOGGING
// Float -> text without needing "-u _printf_float" (newlib-nano drops %f).
// decimals = 2 or 3.
static int put_fixed(char *dst, size_t n, float v, int decimals) {
  int32_t scale = (decimals == 3) ? 1000 : 100;
  int32_t s = (int32_t)(v * (float)scale + (v >= 0.0f ? 0.5f : -0.5f));
  const char *sign = (s < 0) ? "-" : "";
  if (s < 0) s = -s;
  if (decimals == 3)
    return snprintf(dst, n, "%s%ld.%03ld", sign, (long)(s / 1000), (long)(s % 1000));
  return snprintf(dst, n, "%s%ld.%02ld", sign, (long)(s / 100), (long)(s % 100));
}

// Labeled output, one line per sample, e.g.:
// AX:-0.056 AY:0.002 AZ:0.998 | GX:0.12 GY:0.45 GZ:-0.08 | ACC_ANG:-3.21 ANGLE:-3.10 OUT:-310
// AX/AY/AZ in g, GX/GY/GZ in dps, angles in degrees, OUT in PWM counts
void Print_Data(float acc_a, float gyro_r, float angle, float out,
                const float a[3], const float g[3]) {
  (void)gyro_r;
  char ax[16], ay[16], az[16], gx[16], gy[16], gz[16], aa[16], an[16];
  put_fixed(ax, sizeof(ax), a[0], 3);
  put_fixed(ay, sizeof(ay), a[1], 3);
  put_fixed(az, sizeof(az), a[2], 3);
  put_fixed(gx, sizeof(gx), g[0], 2);
  put_fixed(gy, sizeof(gy), g[1], 2);
  put_fixed(gz, sizeof(gz), g[2], 2);
  put_fixed(aa, sizeof(aa), acc_a, 2);
  put_fixed(an, sizeof(an), angle, 2);

  int len = snprintf(msg, sizeof(msg),
      "AX:%s AY:%s AZ:%s | GX:%s GY:%s GZ:%s | ACC_ANG:%s ANGLE:%s OUT:%d | I2CERR:%lu CTRL1:0x%02X STAT:%lu CODE:0x%02lX FOUND:%u [%02X %02X %02X %02X]\r\n",
      ax, ay, az, gx, gy, gz, aa, an, (int)out,
      (unsigned long)i2c_errors, (unsigned)acc_ctrl1_readback,
      (unsigned long)i2c_last_status, (unsigned long)i2c_last_code,
      (unsigned)i2c_nfound,
      (unsigned)i2c_found[0], (unsigned)i2c_found[1],
      (unsigned)i2c_found[2], (unsigned)i2c_found[3]);
  if (len > 0) HAL_UART_Transmit(&huart1, (uint8_t*)msg, (uint16_t)len, HAL_MAX_DELAY);
}
#endif /* ENABLE_LOGGING */

/* ---------- 100 Hz control loop (TIM6 ISR) ---------- */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM6) return;

#if ENABLE_LOGGING
  static uint8_t counter = 0;
#endif

  HAL_GPIO_WritePin(GPIOE, LD3_Pin, GPIO_PIN_SET);   // scope: high = ISR running

  // Step 1: read sensors
  Read_LSM(&acc);
  Read_Gyro(&gyro);

  // Step 2: angle from accel, rate from gyro (Y axis), complementary filter
  float acc_angle  = Acc_Angle(&acc);
  float gyro_rate  = GYRO_SIGN * gyro.y;
  float new_angle  = Filter_Angle(shared_angle, gyro_rate, acc_angle);

  // Step 3: PID on the filtered angle (same DT as the filter)
  float control = PID_Update(&pid, SETPOINT_DEG, new_angle, gyro_rate);

  // Step 4: drive the motors
  Motors_Drive(control);

  // Step 5: publish shared values
  shared_acc    = acc_angle;
  shared_gyro   = gyro_rate;
  shared_angle  = new_angle;
  shared_output = control;

#if ENABLE_LOGGING
  shared_acc_xyz[0]  = acc.x;   shared_acc_xyz[1]  = acc.y;   shared_acc_xyz[2]  = acc.z;
  shared_gyro_xyz[0] = gyro.x;  shared_gyro_xyz[1] = gyro.y;  shared_gyro_xyz[2] = gyro.z;

  // Step 6: slow down UART rate (100 Hz / 5 = 20 Hz)
  if (++counter >= UART_DIVIDER) {
    counter = 0;
    display_flag = 1;
  }
#endif

  HAL_GPIO_WritePin(GPIOE, LD3_Pin, GPIO_PIN_RESET);
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_TIM3_Init();
  MX_TIM6_Init();
  MX_USART1_UART_Init();
  MX_USB_PCD_Init();
  /* USER CODE BEGIN 2 */
  // PWM outputs first, motors off
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  Motors_Drive(0.0f);

  Init_Gyro();
  HAL_Delay(100);

#if ENABLE_LOGGING
  // Diagnostic: scan the I2C bus and remember which 7-bit addresses respond
  for (uint8_t addr = 1; addr < 128; addr++) {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 1, 5) == HAL_OK) {
      if (i2c_nfound < 4) i2c_found[i2c_nfound] = addr;
      i2c_nfound++;
    }
  }
#endif

  Init_LSM();
  HAL_Delay(100);
#if ENABLE_LOGGING
  acc_ctrl1_readback = lsm_read_reg(A_CTRL_REG1);   // diagnostic: expect 0x67
#endif

  Offset_Gyro(&gyro);       // keep the board still and flat (about 2 s)
  Offset_LSM(&acc);

  Read_LSM(&acc);
  shared_angle = Acc_Angle(&acc);        // start the filter at the real angle
  PID_Reset(&pid);

  HAL_TIM_Base_Start_IT(&htim6);         // start the 100 Hz loop last
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#if ENABLE_LOGGING
    if (display_flag) {
      display_flag = 0;

      // Snapshot so the ISR can't change values mid-copy
      float a[3], g[3], s_acc, s_gyro, s_angle, s_out;
      __disable_irq();
      a[0] = shared_acc_xyz[0];  a[1] = shared_acc_xyz[1];  a[2] = shared_acc_xyz[2];
      g[0] = shared_gyro_xyz[0]; g[1] = shared_gyro_xyz[1]; g[2] = shared_gyro_xyz[2];
      s_acc   = shared_acc;
      s_gyro  = shared_gyro;
      s_angle = shared_angle;
      s_out   = shared_output;
      __enable_irq();

      Print_Data(s_acc, s_gyro, s_angle, s_out, a, g);
    }
#endif
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB|RCC_PERIPHCLK_USART1
                              |RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.USBClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x2000090E;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 47;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 47;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USB Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_PCD_Init(void)
{

  /* USER CODE BEGIN USB_Init 0 */

  /* USER CODE END USB_Init 0 */

  /* USER CODE BEGIN USB_Init 1 */

  /* USER CODE END USB_Init 1 */
  hpcd_USB_FS.Instance = USB;
  hpcd_USB_FS.Init.dev_endpoints = 8;
  hpcd_USB_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_FS.Init.battery_charging_enable = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_Init 2 */

  /* USER CODE END USB_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, CS_I2C_SPI_Pin|GPIO_PIN_7|LD4_Pin|LD3_Pin
                          |LD5_Pin|LD7_Pin|LD9_Pin|LD10_Pin
                          |LD8_Pin|LD6_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pins : DRDY_Pin MEMS_INT3_Pin MEMS_INT4_Pin MEMS_INT1_Pin
                           MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = DRDY_Pin|MEMS_INT3_Pin|MEMS_INT4_Pin|MEMS_INT1_Pin
                          |MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : CS_I2C_SPI_Pin PE7 LD4_Pin LD3_Pin
                           LD5_Pin LD7_Pin LD9_Pin LD10_Pin
                           LD8_Pin LD6_Pin */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin|GPIO_PIN_7|LD4_Pin|LD3_Pin
                          |LD5_Pin|LD7_Pin|LD9_Pin|LD10_Pin
                          |LD8_Pin|LD6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB2 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
