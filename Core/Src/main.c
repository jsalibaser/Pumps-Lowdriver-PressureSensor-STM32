/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Combined ABP pressure sensor + BP7 mp-Lowdriver pressure search
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "pump_pressure_map.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct
{
  uint16_t targetVpp;
  uint16_t targetHz;
  uint16_t expectedPressurePa;
  uint8_t gainSel;
  uint8_t amplitude;
  uint8_t freqByte;
} PumpSetting_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* I2C addresses */
#define ABP_ADDR_7BIT          0x28U
#define ABP_ADDR_8BIT          (ABP_ADDR_7BIT << 1)

#define MPLOW_ADDR_7BIT        0x59U
#define MPLOW_ADDR_8BIT        (MPLOW_ADDR_7BIT << 1)

/* ABP pressure sensor constants */
#define ABP_P_MIN_PSI          0.0f
#define ABP_P_MAX_PSI          1.0f

#define ABP_OUT_MIN            1638.0f
#define ABP_OUT_MAX            14746.0f

#define PSI_TO_PA              6894.76f

/* mp-Lowdriver registers */
#define REG_STATUS             0x00U
#define REG_CONFIG             0x01U
#define REG_CONTROL            0x02U
#define REG_PAGE               0xFFU

#define PAGE_CONTROL           0x00U
#define PAGE_MEMORY            0x01U

/* Timing */
#define LED_BLINK_MS           500U
#define STATUS_PRINT_MS        2000U
#define PRESSURE_SAMPLE_MS     100U
#define BUTTON_DEBOUNCE_MS     250U

/* Pump waveform parameters */
#define RUN_CYCLES             100U
#define RUN_ENVELOPE           0x00U

/*
  Pressure search settings

  MAP_PRESSURE_STEP_PA = approximate jump between tested map values.
  Example: 67 Pa -> about 117 Pa threshold -> next available map point.
*/
#define MAP_PRESSURE_STEP_PA   50U

/*
  After applying each pump setting:
  wait SETTLE_TIME_MS, then average AVG_SAMPLE_COUNT readings.
*/
#define SETTLE_TIME_MS         200U
#define AVG_SAMPLE_COUNT       8U
#define AVG_SAMPLE_INTERVAL_MS 100U

/*
  Set to 1 to use startup zero-offset calibration.
  Set to 0 if you want raw pressure only.
*/
#define USE_ZERO_OFFSET        1U

#define PUMP_TOTAL_COUNT       (PUMP_VPP_COUNT * PUMP_HZ_COUNT)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define CHK(msg)              uart_printf("[CHK] %s\r\n", msg)
#define CHK_HEX(label, val)   uart_printf("[CHK] %s: 0x%02X\r\n", label, (unsigned)(val))
#define CHK_ST(label, st)     uart_printf("[CHK] %s: %s (%d)\r\n", label, ((st)==HAL_OK) ? "OK" : "FAIL", (int)(st))
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* Pressure variables for SWV plotting */
volatile float g_pressure_pa = 0.0f;
volatile float g_pressure_psi = 0.0f;
volatile uint16_t g_pressure_counts = 0;
volatile uint8_t g_sensor_status = 0;
volatile float g_pressure_offset_pa = 0.0f;

/* Pump state */
static uint8_t g_testRunning = 0U;
static uint8_t g_sequenceDone = 0U;

static uint8_t g_buttonWasPressed = 0U;
static uint32_t g_lastButtonPressTime = 0U;

static PumpSetting_t g_currentSetting = {0U, 0U, 0U, 0U, 0U, 0U};

/*
  These remember the last successfully selected map point.

  Example behavior:
  - First B1 press for 300 Pa starts from the lowest mapped setting.
  - If 300 Pa is reached at a certain map point, that point is saved.
  - Next B1 press for 400 Pa starts searching from that saved point upward.
  - Next B1 press for 500 Pa starts from the 400 Pa selected point upward.
*/
static uint8_t g_haveLastSelectedMapPoint = 0U;
static uint16_t g_lastSelectedFlatIndex = 0U;
static uint16_t g_lastSelectedMapPressurePa = 0U;

/*
  Target pressures.
  Each B1 press moves to the next target.
  After the final target, next B1 press stops the pump.
*/
static const uint16_t g_targetPressureTable[] =
{
  270U, 370U, 470U, 570U, 670U, 770U, 870U, 970U, 1070U, 1170U
};

#define TARGET_COUNT (sizeof(g_targetPressureTable) / sizeof(g_targetPressureTable[0]))

static uint16_t g_targetIndex = 0U;
static uint16_t g_currentTargetStep = 0U;
static uint16_t g_currentTargetPressurePa = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);

/* USER CODE BEGIN PFP */

/* Utility */
static void uart_printf(const char *fmt, ...);
static void I2C_ScanDevices(void);

/* ABP pressure sensor */
static void ABP_CheckSensor(void);
static float ABP_ReadPressureRawPa(void);
static int32_t ABP_ReadPressurePaInt(void);
static int32_t ABP_ReadAveragePressurePa(void);
static void ABP_CalibrateZeroOffset(void);
static void ABP_ReadPressureAndPrint(void);

/* mp-Lowdriver */
static HAL_StatusTypeDef mp_write_reg(uint8_t reg, uint8_t val);
static HAL_StatusTypeDef mp_read_reg(uint8_t reg, uint8_t *val);
static HAL_StatusTypeDef mp_write_burst(uint8_t startReg, const uint8_t *data, uint16_t len);
static HAL_StatusTypeDef mp_select_page(uint8_t page);
static HAL_StatusTypeDef mp_lowdriver_init_sine_preset(uint8_t gainSel,
                                                       uint8_t amplitude,
                                                       uint8_t freqByte,
                                                       uint8_t cycles,
                                                       uint8_t envelope);
static HAL_StatusTypeDef mp_lowdriver_stop(void);

/* Pump setting helpers */
static uint8_t calc_freq_byte(uint16_t freqHz);
static void calc_vpp_gain_amp(uint16_t vpp, uint8_t *gainSel, uint8_t *amplitude);
static PumpSetting_t pump_make_setting_from_map(uint16_t flatIndex);

/* Pressure search */
static HAL_StatusTypeDef pump_search_and_apply_target(uint16_t targetPressurePa);
static void handle_button_press(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void uart_printf(const char *fmt, ...)
{
  char buf[260];
  va_list args;

  va_start(args, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  if (n > 0)
  {
    HAL_UART_Transmit(&huart2,
                      (uint8_t *)buf,
                      (uint16_t)strnlen(buf, sizeof(buf)),
                      200);
  }
}

/* I2C Scanner */
static void I2C_ScanDevices(void)
{
  char msg[80];
  HAL_StatusTypeDef ret;
  uint8_t addr;
  uint8_t found = 0;

  uart_printf("\r\n================================\r\n");
  uart_printf("STM32 I2C Scanner\r\n");
  uart_printf("================================\r\n");

  for (addr = 0x08; addr <= 0x77; addr++)
  {
    ret = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 3, 100);

    if (ret == HAL_OK)
    {
      sprintf(msg, "I2C device found at 0x%02X\r\n", addr);
      uart_printf("%s", msg);
      found++;
    }
  }

  if (found == 0)
  {
    uart_printf("No I2C devices found.\r\n");
  }
  else
  {
    sprintf(msg, "Scan complete. %d device(s) found.\r\n", found);
    uart_printf("%s", msg);
  }

  uart_printf("================================\r\n");
}

/* ABP Pressure Sensor */
static void ABP_CheckSensor(void)
{
  HAL_StatusTypeDef ret;

  uart_printf("\r\nChecking ABP pressure sensor at 0x28...\r\n");

  ret = HAL_I2C_IsDeviceReady(&hi2c1, ABP_ADDR_8BIT, 3, 100);

  if (ret == HAL_OK)
  {
    uart_printf("[OK] ABP sensor detected at 0x28\r\n");
  }
  else
  {
    uart_printf("[ERR] ABP sensor NOT detected at 0x28\r\n");
  }
}

static float ABP_ReadPressureRawPa(void)
{
  uint8_t data[4];
  HAL_StatusTypeDef ret;

  uint8_t status;
  uint16_t pressure_counts;
  uint16_t temperature_counts;

  float pressure_psi;
  float pressure_pa;
  float temperature_c;

  ret = HAL_I2C_Master_Receive(&hi2c1, ABP_ADDR_8BIT, data, 4, 100);

  if (ret != HAL_OK)
  {
    return -999999.0f;
  }

  status = (data[0] & 0xC0U) >> 6;
  pressure_counts = ((uint16_t)(data[0] & 0x3FU) << 8) | data[1];

  temperature_counts = ((uint16_t)data[2] << 3) | (data[3] >> 5);

  pressure_psi = ((pressure_counts - ABP_OUT_MIN) *
                 (ABP_P_MAX_PSI - ABP_P_MIN_PSI)) /
                 (ABP_OUT_MAX - ABP_OUT_MIN) + ABP_P_MIN_PSI;

  pressure_pa = pressure_psi * PSI_TO_PA;

  temperature_c = ((float)temperature_counts * 200.0f / 2047.0f) - 50.0f;
  (void)temperature_c;

  g_sensor_status = status;
  g_pressure_counts = pressure_counts;
  g_pressure_psi = pressure_psi;

  return pressure_pa;
}

static int32_t ABP_ReadPressurePaInt(void)
{
  float raw_pa;
  float pressure_pa;

  raw_pa = ABP_ReadPressureRawPa();

  if (raw_pa < -100000.0f)
  {
    return -1;
  }

  pressure_pa = raw_pa - g_pressure_offset_pa;

  if (pressure_pa < 0.0f)
  {
    pressure_pa = 0.0f;
  }

  g_pressure_pa = pressure_pa;

  return (int32_t)(pressure_pa * 1.0f);
}

static int32_t ABP_ReadAveragePressurePa(void)
{
  int32_t p;
  int64_t sum = 0;
  uint16_t valid = 0U;

  for (uint16_t i = 0U; i < AVG_SAMPLE_COUNT; i++)
  {
    p = ABP_ReadPressurePaInt();

    if (p >= 0)
    {
      sum += p;
      valid++;
    }

    HAL_Delay(AVG_SAMPLE_INTERVAL_MS);
  }

  if (valid == 0U)
  {
    return -1;
  }

  return (int32_t)(sum / valid);
}

static void ABP_CalibrateZeroOffset(void)
{
  float sum = 0.0f;
  float raw_pa;
  uint16_t valid_samples = 0U;

  uart_printf("\r\n[ABP] Calibrating zero offset...\r\n");
  uart_printf("[ABP] Keep sensor line open to atmosphere during calibration.\r\n");

  HAL_Delay(1000);

  for (uint8_t i = 0U; i < 100U; i++)
  {
    raw_pa = ABP_ReadPressureRawPa();

    if (raw_pa > -100000.0f)
    {
      sum += raw_pa;
      valid_samples++;
    }

    HAL_Delay(20);
  }

  if (valid_samples > 0U)
  {
#if USE_ZERO_OFFSET
    g_pressure_offset_pa = sum / valid_samples;
#else
    g_pressure_offset_pa = 0.0f;
#endif

    uart_printf("[ABP] Zero offset = %ld Pa from %u samples\r\n",
                (long)((int32_t)g_pressure_offset_pa),
                (unsigned)valid_samples);
  }
  else
  {
    g_pressure_offset_pa = 0.0f;
    uart_printf("[ABP] Zero calibration failed. Offset set to 0 Pa.\r\n");
  }
}

static void ABP_ReadPressureAndPrint(void)
{
  int32_t pressure_pa_int;

  pressure_pa_int = ABP_ReadPressurePaInt();

  if (pressure_pa_int < 0)
  {
    uart_printf("[ABP_ERR] Failed to read ABP sensor\r\n");
    return;
  }

  /*
    CSV output:
    time_ms,target_step,target_vpp,target_hz,pressure_pa,pressure_counts,status
  */
  uart_printf("%lu,%u,%u,%u,%ld,%u,%u\r\n",
              (uint32_t)HAL_GetTick(),
              (unsigned)g_currentTargetStep,
              (unsigned)g_currentSetting.targetVpp,
              (unsigned)g_currentSetting.targetHz,
              (long)pressure_pa_int,
              (unsigned)g_pressure_counts,
              (unsigned)g_sensor_status);
}

/* mp-Lowdriver Functions */
static HAL_StatusTypeDef mp_write_reg(uint8_t reg, uint8_t val)
{
  return HAL_I2C_Mem_Write(&hi2c1,
                           MPLOW_ADDR_8BIT,
                           reg,
                           I2C_MEMADD_SIZE_8BIT,
                           &val,
                           1,
                           200);
}

static HAL_StatusTypeDef mp_read_reg(uint8_t reg, uint8_t *val)
{
  return HAL_I2C_Mem_Read(&hi2c1,
                          MPLOW_ADDR_8BIT,
                          reg,
                          I2C_MEMADD_SIZE_8BIT,
                          val,
                          1,
                          200);
}

static HAL_StatusTypeDef mp_write_burst(uint8_t startReg, const uint8_t *data, uint16_t len)
{
  return HAL_I2C_Mem_Write(&hi2c1,
                           MPLOW_ADDR_8BIT,
                           startReg,
                           I2C_MEMADD_SIZE_8BIT,
                           (uint8_t *)data,
                           len,
                           400);
}

static HAL_StatusTypeDef mp_select_page(uint8_t page)
{
  uint8_t buf[2];

  buf[0] = REG_PAGE;
  buf[1] = page;

  return HAL_I2C_Master_Transmit(&hi2c1,
                                 MPLOW_ADDR_8BIT,
                                 buf,
                                 2,
                                 200);
}

static HAL_StatusTypeDef mp_lowdriver_stop(void)
{
  HAL_StatusTypeDef st;

  st = mp_select_page(PAGE_CONTROL);
  if (st != HAL_OK) return st;

  st = mp_write_reg(REG_CONTROL, 0x00U);
  if (st != HAL_OK) return st;

  return HAL_OK;
}

static HAL_StatusTypeDef mp_lowdriver_init_sine_preset(uint8_t gainSel,
                                                       uint8_t amplitude,
                                                       uint8_t freqByte,
                                                       uint8_t cycles,
                                                       uint8_t envelope)
{
  HAL_StatusTypeDef st;

  if (freqByte == 0U)
  {
    freqByte = 1U;
  }

  st = mp_lowdriver_stop();
  if (st != HAL_OK) return st;

  st = mp_select_page(PAGE_CONTROL);
  if (st != HAL_OK) return st;

  {
    uint8_t ctrlBlock[4] =
    {
      (uint8_t)(gainSel & 0x03U),
      0x00U,
      0x01U,
      0x00U
    };

    st = mp_write_burst(REG_CONFIG, ctrlBlock, sizeof(ctrlBlock));
    if (st != HAL_OK) return st;
  }

  st = mp_select_page(PAGE_MEMORY);
  if (st != HAL_OK) return st;

  {
    uint8_t memBlock[10] =
    {
      0x05U,
      0x80U,
      0x06U,
      0x00U,
      0x09U,
      0x00U,
      amplitude,
      freqByte,
      cycles,
      envelope
    };

    st = mp_write_burst(0x00U, memBlock, sizeof(memBlock));
    if (st != HAL_OK) return st;
  }

  HAL_Delay(10);

  st = mp_select_page(PAGE_CONTROL);
  if (st != HAL_OK) return st;

  st = mp_write_reg(REG_CONTROL, 0x01U);
  if (st != HAL_OK) return st;

  return HAL_OK;
}

/* Pump Setting Helpers */
static uint8_t calc_freq_byte(uint16_t freqHz)
{
  uint16_t fb;

  fb = (uint16_t)(((uint32_t)freqHz * 51U + 200U) / 400U);

  if (fb < 1U)
  {
    fb = 1U;
  }

  if (fb > 255U)
  {
    fb = 255U;
  }
  return (uint8_t)fb;
}

static void calc_vpp_gain_amp(uint16_t vpp, uint8_t *gainSel, uint8_t *amplitude)
{
  uint32_t amp;

  if (vpp <= 50U)
  {
    *gainSel = 0U;
    amp = ((uint32_t)vpp * 255U + 25U) / 50U;
  }
  else if (vpp <= 100U)
  {
    *gainSel = 1U;
    amp = ((uint32_t)vpp * 255U + 50U) / 100U;
  }
  else
  {
    *gainSel = 2U;
    amp = ((uint32_t)vpp * 255U + 75U) / 150U;
  }

  if (amp < 1U)
  {
    amp = 1U;
  }

  if (amp > 255U)
  {
    amp = 255U;
  }

  *amplitude = (uint8_t)amp;
}

static PumpSetting_t pump_make_setting_from_map(uint16_t flatIndex)
{
  PumpSetting_t setting;
  uint16_t row;
  uint16_t col;

  row = flatIndex / PUMP_HZ_COUNT;
  col = flatIndex % PUMP_HZ_COUNT;

  setting.targetVpp = g_vppValues[row];
  setting.targetHz = g_hzValues[col];
  setting.expectedPressurePa = g_pressureMapPa[row][col];

  calc_vpp_gain_amp(setting.targetVpp,
                    &setting.gainSel,
                    &setting.amplitude);

  setting.freqByte = calc_freq_byte(setting.targetHz);

  return setting;
}

/* Pressure Search Control */
static HAL_StatusTypeDef pump_search_and_apply_target(uint16_t targetPressurePa)
{
  uint32_t nextMapPressurePa = 0U;
  uint16_t attemptCount = 0U;

  /*
    IMPORTANT:
    Do not restart from the lowest setting after every target.

    If a previous target was already reached, start the next search from
    the previously selected mapped pressure. This makes the 400 Pa search
    continue from the final 300 Pa setting, the 500 Pa search continue from
    the final 400 Pa setting, and so on.
  */
  if (g_haveLastSelectedMapPoint != 0U)
  {
    nextMapPressurePa = (uint32_t)g_lastSelectedMapPressurePa;
  }
  else
  {
    nextMapPressurePa = 0U;
  }

  uart_printf("\r\n[CTRL] Target pressure = %u Pa\r\n",
              (unsigned)targetPressurePa);

  if (g_haveLastSelectedMapPoint != 0U)
  {
    uart_printf("[CTRL] Starting from previous selected map point: flat=%u, map=%u Pa.\r\n",
                (unsigned)g_lastSelectedFlatIndex,
                (unsigned)g_lastSelectedMapPressurePa);
  }
  else
  {
    uart_printf("[CTRL] Starting from lowest mapped setting.\r\n");
  }

  uart_printf("[CTRL] Map-pressure interval = about %u Pa\r\n",
              (unsigned)MAP_PRESSURE_STEP_PA);

  while (attemptCount < PUMP_TOTAL_COUNT)
  {
    uint16_t bestFlat = 0U;
    uint16_t bestMapPressure = 65535U;
    uint8_t found = 0U;

    /*
      Find the lowest map pressure that is at least nextMapPressurePa.
      This creates approximate 50 Pa jumps through the pressure map.
    */
    for (uint16_t flat = 0U; flat < PUMP_TOTAL_COUNT; flat++)
    {
      uint16_t row = flat / PUMP_HZ_COUNT;
      uint16_t col = flat % PUMP_HZ_COUNT;
      uint16_t mapPressure = g_pressureMapPa[row][col];

      if ((uint32_t)mapPressure < nextMapPressurePa)
      {
        continue;
      }

      if (mapPressure < bestMapPressure)
      {
        bestMapPressure = mapPressure;
        bestFlat = flat;
        found = 1U;
      }
    }

    if (!found)
    {
      break;
    }

    attemptCount++;

    g_currentSetting = pump_make_setting_from_map(bestFlat);

    uart_printf("\r\n[CTRL] Trying candidate %u: %u Vpp, %u Hz, map=%u Pa, gain=%u, amp=%u, freqByte=%u\r\n",
                (unsigned)attemptCount,
                (unsigned)g_currentSetting.targetVpp,
                (unsigned)g_currentSetting.targetHz,
                (unsigned)g_currentSetting.expectedPressurePa,
                (unsigned)g_currentSetting.gainSel,
                (unsigned)g_currentSetting.amplitude,
                (unsigned)g_currentSetting.freqByte);

    HAL_StatusTypeDef st = mp_lowdriver_init_sine_preset(g_currentSetting.gainSel,
                                                         g_currentSetting.amplitude,
                                                         g_currentSetting.freqByte,
                                                         RUN_CYCLES,
                                                         RUN_ENVELOPE);

    if (st != HAL_OK)
    {
      uart_printf("[ERR] Failed to apply pump setting\r\n");
      mp_lowdriver_stop();
      g_testRunning = 0U;
      return HAL_ERROR;
    }

    g_testRunning = 1U;

    uart_printf("[CTRL] Settling for %u ms...\r\n",
                (unsigned)SETTLE_TIME_MS);

    HAL_Delay(SETTLE_TIME_MS);

    int32_t avgPressurePa = ABP_ReadAveragePressurePa();

    if (avgPressurePa < 0)
    {
      uart_printf("[ERR] Failed to read average pressure\r\n");
      mp_lowdriver_stop();
      g_testRunning = 0U;
      return HAL_ERROR;
    }

    uart_printf("[CTRL] Target=%u Pa | Map=%u Pa | Measured=%ld Pa | Setting=%u Vpp, %u Hz\r\n",
                (unsigned)targetPressurePa,
                (unsigned)g_currentSetting.expectedPressurePa,
                (long)avgPressurePa,
                (unsigned)g_currentSetting.targetVpp,
                (unsigned)g_currentSetting.targetHz);

    /*
      Stop at the first measured pressure that is above the target.
      Since we move upward through the map, this should be slightly above.
    */
    if (avgPressurePa >= targetPressurePa)
    {
      uart_printf("[OK] Selected setting for target %u Pa\r\n",
                  (unsigned)targetPressurePa);

      uart_printf("[OK] %u Vpp, %u Hz | map=%u Pa | measured=%ld Pa\r\n",
                  (unsigned)g_currentSetting.targetVpp,
                  (unsigned)g_currentSetting.targetHz,
                  (unsigned)g_currentSetting.expectedPressurePa,
                  (long)avgPressurePa);

      /*
        Save this successful map point.
        The next target search will begin from this point upward instead
        of restarting from the lowest mapped pressure.
      */
      g_lastSelectedFlatIndex = bestFlat;
      g_lastSelectedMapPressurePa = bestMapPressure;
      g_haveLastSelectedMapPoint = 1U;

      return HAL_OK;
    }

    /*
      Skip ahead by about 50 Pa in the map.
      The next tested candidate will be the lowest available map pressure
      greater than or equal to this threshold.
    */
    nextMapPressurePa = (uint32_t)bestMapPressure + (uint32_t)MAP_PRESSURE_STEP_PA;

    uart_printf("[CTRL] Measured pressure still below target. Next map threshold = %lu Pa\r\n",
                (unsigned long)nextMapPressurePa);
  }

  uart_printf("[WARN] Target pressure %u Pa was not reached. Pump stopped.\r\n",
              (unsigned)targetPressurePa);

  mp_lowdriver_stop();
  g_testRunning = 0U;

  /*
    Do not lock the sequence.
    This allows you to press B1 again after fixing leaks or changing setup.
  */
  g_sequenceDone = 0U;

  return HAL_ERROR;
}

static void handle_button_press(void)
{
  if (g_sequenceDone)
  {
    uart_printf("[BTN] Sequence already done. Driver is stopped.\r\n");
    return;
  }

  if (g_targetIndex < TARGET_COUNT)
  {
    uint16_t targetPressurePa = g_targetPressureTable[g_targetIndex];

    g_currentTargetPressurePa = targetPressurePa;
    g_currentTargetStep = g_targetIndex + 1U;

    uart_printf("\r\n[BTN] B1 pressed. Searching for target pressure %u Pa.\r\n",
                (unsigned)targetPressurePa);

    if (pump_search_and_apply_target(targetPressurePa) == HAL_OK)
    {
      g_targetIndex++;

      uart_printf("[BTN] Target pressure reached. Pump remains running.\r\n");
      uart_printf("[BTN] Next button press will search for the next target.\r\n");
    }
    else
    {
      uart_printf("[BTN] Failed to reach target pressure.\r\n");
      uart_printf("[BTN] System is still ready. Press B1 to try again.\r\n");
    }
  }
  else
  {
    uart_printf("[BTN] Final button press. Stopping driver.\r\n");

    mp_lowdriver_stop();

    g_testRunning = 0U;
    g_sequenceDone = 1U;

    g_currentSetting.targetVpp = 0U;
    g_currentSetting.targetHz = 0U;
    g_currentSetting.expectedPressurePa = 0U;
    g_currentTargetPressurePa = 0U;
    g_currentTargetStep = 0U;
    g_haveLastSelectedMapPoint = 0U;
    g_lastSelectedFlatIndex = 0U;
    g_lastSelectedMapPressurePa = 0U;

    uart_printf("[OK] Sequence complete. Driver stopped.\r\n");
  }
}

/* USER CODE END 0 */

int main(void)
{
  HAL_Init();

  SystemClock_Config();

  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */

  HAL_Delay(500);

  uart_printf("\r\nSystem started.\r\n");
  uart_printf("ABP pressure sensor + BP7 target-pressure search\r\n");

  I2C_ScanDevices();

  ABP_CheckSensor();

  ABP_CalibrateZeroOffset();

  uart_printf("\r\nChecking mp-Lowdriver at 0x59...\r\n");

  if (HAL_I2C_IsDeviceReady(&hi2c1, MPLOW_ADDR_8BIT, 5, 200) != HAL_OK)
  {
    uart_printf("[ERR] mp-Lowdriver not responding at 0x59\r\n");
    g_testRunning = 0U;
    g_sequenceDone = 1U;
  }
  else
  {
    uart_printf("[OK] mp-Lowdriver detected at 0x59\r\n");
    mp_lowdriver_stop();
  }

  uart_printf("\r\nCSV format:\r\n");
  uart_printf("time_ms,target_step,target_vpp,target_hz,pressure_pa,pressure_counts,status\r\n");

  uart_printf("\r\n[INFO] Target-pressure search ready.\r\n");
  uart_printf("[INFO] Target count: %u\r\n", (unsigned)TARGET_COUNT);
  uart_printf("[INFO] Map-pressure step: %u Pa\r\n", (unsigned)MAP_PRESSURE_STEP_PA);
  uart_printf("[INFO] Settle time: %u ms\r\n", (unsigned)SETTLE_TIME_MS);
  uart_printf("[INFO] Average samples: %u samples every %u ms\r\n",
              (unsigned)AVG_SAMPLE_COUNT,
              (unsigned)AVG_SAMPLE_INTERVAL_MS);
  uart_printf("[INFO] Press B1 / PC13 to search for the next target pressure.\r\n");
  uart_printf("[INFO] After the final target, press B1 again to stop.\r\n");

  g_testRunning = 0U;
  g_sequenceDone = 0U;
  g_buttonWasPressed = 0U;
  g_targetIndex = 0U;
  g_currentTargetStep = 0U;
  g_currentTargetPressurePa = 0U;
  g_haveLastSelectedMapPoint = 0U;
  g_lastSelectedFlatIndex = 0U;
  g_lastSelectedMapPressurePa = 0U;

  /* USER CODE END 2 */

  while (1)
  {
    /* USER CODE BEGIN 3 */

    static uint32_t t_led = 0U;
    static uint32_t t_status = 0U;
    static uint32_t t_pressure = 0U;

    uint32_t now = HAL_GetTick();

    /* Heartbeat LED */
    if ((now - t_led) >= LED_BLINK_MS)
    {
      t_led = now;
      HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }

    /*
      B1 / PC13 on most STM32 Nucleo boards:
      Not pressed = GPIO_PIN_SET
      Pressed     = GPIO_PIN_RESET
    */
    GPIO_PinState buttonState = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);

    if (buttonState == GPIO_PIN_RESET)
    {
      if (g_buttonWasPressed == 0U)
      {
        if ((now - g_lastButtonPressTime) >= BUTTON_DEBOUNCE_MS)
        {
          g_lastButtonPressTime = now;
          g_buttonWasPressed = 1U;

          handle_button_press();
        }
      }
    }
    else
    {
      g_buttonWasPressed = 0U;
    }

    /* Read and print ABP pressure every PRESSURE_SAMPLE_MS */
    if ((now - t_pressure) >= PRESSURE_SAMPLE_MS)
    {
      t_pressure = now;
      ABP_ReadPressureAndPrint();
    }

    /* Periodic status print */
    if ((now - t_status) >= STATUS_PRINT_MS)
    {
      uint8_t sr = 0U;
      t_status = now;

      if (mp_read_reg(REG_STATUS, &sr) == HAL_OK)
      {
        if (g_testRunning)
        {
          uart_printf("[STAT] RUNNING target_step=%u/%u target_pressure=%u Pa setting=%u Vpp, %u Hz map=%u Pa STATUS=0x%02X\r\n",
                      (unsigned)g_currentTargetStep,
                      (unsigned)TARGET_COUNT,
                      (unsigned)g_currentTargetPressurePa,
                      (unsigned)g_currentSetting.targetVpp,
                      (unsigned)g_currentSetting.targetHz,
                      (unsigned)g_currentSetting.expectedPressurePa,
                      (unsigned)sr);
        }
        else if (g_sequenceDone)
        {
          uart_printf("[STAT] SEQUENCE DONE / STOPPED STATUS=0x%02X\r\n",
                      (unsigned)sr);
        }
        else
        {
          uart_printf("[STAT] WAITING FOR BUTTON next_target=%u/%u STATUS=0x%02X\r\n",
                      (unsigned)(g_targetIndex + 1U),
                      (unsigned)TARGET_COUNT,
                      (unsigned)sr);
        }
      }
      else
      {
        uart_printf("[STAT] Lowdriver STATUS read FAIL\r\n");
      }
    }

    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 4;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK |
                                RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 |
                                RCC_CLOCKTYPE_PCLK2;

  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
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

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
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
