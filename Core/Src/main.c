/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Combined ABP pressure sensor + BP7 mp-Lowdriver selected settings
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  PUMP_MODE_SEQUENCE = 1,
} PumpMode_t;

typedef struct
{
  uint16_t targetVpp;
  uint16_t targetHz;
  uint16_t actualPressurePa;
  uint8_t gainSel;
  uint8_t amplitude;
  uint8_t freqByte;
} PumpSetting_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* =========================
   I2C ADDRESSES
   ========================= */

/* ABP pressure sensor */
#define ABP_ADDR_7BIT          0x28U
#define ABP_ADDR_8BIT          (ABP_ADDR_7BIT << 1)

/* mp-Lowdriver */
#define MPLOW_ADDR_7BIT        0x59U
#define MPLOW_ADDR_8BIT        (MPLOW_ADDR_7BIT << 1)

/* =========================
   ABP SENSOR CONSTANTS
   ========================= */

#define ABP_P_MIN_PSI          0.0f
#define ABP_P_MAX_PSI          1.0f

#define ABP_OUT_MIN            1638.0f
#define ABP_OUT_MAX            14746.0f

#define PSI_TO_PA              6894.76f

/* =========================
   mp-Lowdriver registers
   ========================= */

#define REG_STATUS             0x00U
#define REG_CONFIG             0x01U
#define REG_CONTROL            0x02U
#define REG_PAGE               0xFFU

#define PAGE_CONTROL           0x00U
#define PAGE_MEMORY            0x01U

/* =========================
   Timing
   ========================= */

#define LED_BLINK_MS           500U
#define STATUS_PRINT_MS        2000U
#define PRESSURE_SAMPLE_MS     100U
#define BUTTON_DEBOUNCE_MS     250U

/* Pump waveform parameters */
#define RUN_CYCLES             100U
#define RUN_ENVELOPE           0x00U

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

/* Pump variables */
static PumpMode_t g_pumpMode = PUMP_MODE_SEQUENCE;

static uint8_t g_testRunning = 0U;
static uint16_t g_settingIndex = 0U;
static uint8_t g_sequenceDone = 0U;

static uint8_t g_buttonWasPressed = 0U;
static uint32_t g_lastButtonPressTime = 0U;

static PumpSetting_t g_currentSetting = {0U, 0U, 0U, 0U, 0U, 0U};

/*
  Selected settings only.
  Each B1 press moves to the next row.
  After the final row, next B1 press stops the pump.
*/
static const PumpSetting_t g_settingTable[] =
{
  //{ 10U,  75U,  107U, 0U,  51U,  10U },
  //{ 10U, 175U,  151U, 0U,  51U,  22U },
  //{ 15U,  75U,  237U, 0U,  77U,  10U },
  //{ 20U,  50U,  260U, 0U, 102U,   6U },
  //{ 15U, 125U,  291U, 0U,  77U,  16U },
  { 15U, 375U,  352U, 0U,  77U,  48U },
  //{ 20U, 100U,  425U, 0U, 102U,  13U },
  { 20U, 125U,  465U, 0U, 102U,  16U },
  //{ 20U, 150U,  495U, 0U, 102U,  19U },
  { 20U, 225U,  547U, 0U, 102U,  29U },
  //{ 25U, 100U,  599U, 0U, 128U,  13U },
  { 25U, 125U,  651U, 0U, 128U,  16U }, // 500 Pascals
  //{ 25U, 150U,  695U, 0U, 128U,  19U },
  { 25U, 200U,  754U, 0U, 128U,  26U },
  //{ 25U, 275U,  798U, 0U, 128U,  35U },
  { 30U, 125U,  840U, 0U, 153U,  16U }, //650 Pascals
  { 30U, 150U,  898U, 0U, 153U,  19U }, //700 Pascals
  //{ 50U,  50U,  957U, 0U, 255U,   6U }, //700 Pascals
  { 30U, 225U, 1006U, 0U, 153U,  29U }, //820 Pascals
  { 30U, 300U, 1055U, 0U, 153U,  38U }, //870 Pascals
  { 30U, 400U, 1102U, 0U, 153U,  51U }, //920 Pascals
  //{ 40U, 100U, 1137U, 0U, 204U,  13U }, //880 Pascals
  //{ 35U, 200U, 1219U, 0U, 179U,  26U }, //990 Pascals
  { 35U, 225U, 1254U, 0U, 179U,  29U }, //1020 Pascals
  //{ 35U, 275U, 1304U, 0U, 179U,  35U },
  { 35U, 350U, 1354U, 0U, 179U,  45U }, //1120 Pacals
  //{ 35U, 400U, 1389U, 0U, 179U,  51U },
  //{ 45U, 125U, 1452U, 0U, 230U,  16U },
  //{ 40U, 225U, 1502U, 0U, 204U,  29U },
  { 45U, 150U, 1553U, 0U, 230U,  19U }, //1250 Pascals
  //{ 40U, 325U, 1608U, 0U, 204U,  41U },
  { 50U, 125U, 1649U, 0U, 255U,  16U }, //1310 Pascals
  { 45U, 200U, 1714U, 0U, 230U,  26U }, //1400 Pascals
  { 45U, 225U, 1766U, 0U, 230U,  29U }, //1460 Pascals
  //{ 45U, 250U, 1808U, 0U, 230U,  32U },
  { 50U, 175U, 1853U, 0U, 255U,  22U },//1500 Pascals
  //{ 45U, 325U, 1895U, 0U, 230U,  41U },
  { 50U, 200U, 1951U, 0U, 255U,  26U },//1600 Pascals
  //{ 45U, 400U, 1993U, 0U, 230U,  51U },
  { 75U, 75U, 2106U, 1U, 190, 10U},//1650 Pascals
  {70U, 100U, 2223U, 1U, 178U, 13U},//1770 Pascals
  {55U, 300U, 2344U, 1U, 140U, 38U}//2000 Pascals
};

#define SETTING_COUNT          (sizeof(g_settingTable) / sizeof(g_settingTable[0]))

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

/* Button sequence */
static HAL_StatusTypeDef pump_apply_setting(uint16_t index);
static void handle_button_press(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void uart_printf(const char *fmt, ...)
{
  char buf[240];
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

/* =========================
   I2C scanner
   ========================= */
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

/* =========================
   ABP Pressure Sensor
   ========================= */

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

static void ABP_CalibrateZeroOffset(void)
{
  float sum = 0.0f;
  float raw_pa;
  uint16_t valid_samples = 0;

  uart_printf("\r\n[ABP] Calibrating zero offset...\r\n");
  uart_printf("[ABP] Keep sensor/chip line open to atmosphere during calibration.\r\n");

  HAL_Delay(1000);

  for (uint8_t i = 0; i < 100; i++)
  {
    raw_pa = ABP_ReadPressureRawPa();

    int32_t rawPa = (int32_t)(raw_pa * 1.0f);

    uart_printf("[ABP] Pressure reading = %ld Pa\r\n", rawPa);

    if (raw_pa > -100000.0f)
    {
      sum += raw_pa;
      valid_samples++;
    }

    HAL_Delay(100);
  }

  if (valid_samples > 0)
  {
    g_pressure_offset_pa = sum / valid_samples;

    g_pressure_offset_pa = 0.0f;

    int32_t offset = (int32_t)(g_pressure_offset_pa * 1.0f);

    uart_printf("[ABP] Zero offset = %ld Pa from %u samples\r\n",
                offset,
                valid_samples);

    /*
      Set this to 0 if you do not want offset correction.
      Remove this line if you want to apply the calculated offset.
    */
    g_pressure_offset_pa = 0.0f;
  }
  else
  {
    g_pressure_offset_pa = 0.0f;
    uart_printf("[ABP] Zero calibration failed. Offset set to 0 Pa.\r\n");
  }
}

static void ABP_ReadPressureAndPrint(void)
{
  float raw_pa;
  float pressure_pa;

  raw_pa = ABP_ReadPressureRawPa();

  if (raw_pa < -100000.0f)
  {
    uart_printf("[ABP_ERR] Failed to read ABP sensor\r\n");
    return;
  }

  pressure_pa = raw_pa - g_pressure_offset_pa;

  if (pressure_pa < 0.0f)
  {
    pressure_pa = 0.0f;
  }

  g_pressure_pa = pressure_pa;

  int32_t pressure_pa_int = (int32_t)(pressure_pa * 1.0f);

  /*
    CSV output:
    time_ms,setting_index,target_vpp,target_hz,pressure_pa,pressure_counts,status
  */
  uart_printf("%lu,%u,%u,%u,%ld,%u,%u\r\n",
              (uint32_t)HAL_GetTick(),
              (unsigned)g_settingIndex,
              (unsigned)g_currentSetting.targetVpp,
              (unsigned)g_currentSetting.targetHz,
              pressure_pa_int,
              (unsigned)g_pressure_counts,
              (unsigned)g_sensor_status);
}

/* =========================
   mp-Lowdriver Functions
   ========================= */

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

  st = mp_write_reg(REG_CONTROL, 0x00U);  /* GO = 0 */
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

  st = mp_write_reg(REG_CONTROL, 0x01U);  /* GO = 1 */
  if (st != HAL_OK) return st;

  return HAL_OK;
}

/* =========================
   Button Sequence
   ========================= */

static HAL_StatusTypeDef pump_apply_setting(uint16_t index)
{
  HAL_StatusTypeDef st;

  if (index >= SETTING_COUNT)
  {
    uart_printf("[ERR] Invalid setting index %u\r\n", (unsigned)index);
    return HAL_ERROR;
  }

  g_currentSetting = g_settingTable[index];

  uart_printf("\r\n[SET] Applying setting %u/%u: %u Vpp, %u Hz, expected=%u Pa, gain=%u, amp=%u, freqByte=%u\r\n",
              (unsigned)(index + 1U),
              (unsigned)SETTING_COUNT,
              (unsigned)g_currentSetting.targetVpp,
              (unsigned)g_currentSetting.targetHz,
              (unsigned)g_currentSetting.actualPressurePa,
              (unsigned)g_currentSetting.gainSel,
              (unsigned)g_currentSetting.amplitude,
              (unsigned)g_currentSetting.freqByte);

  st = mp_lowdriver_init_sine_preset(g_currentSetting.gainSel,
                                     g_currentSetting.amplitude,
                                     g_currentSetting.freqByte,
                                     RUN_CYCLES,
                                     RUN_ENVELOPE);

  if (st == HAL_OK)
  {
    uart_printf("[OK] Setting applied\r\n");
  }
  else
  {
    uart_printf("[ERR] Failed to apply pump setting\r\n");
  }

  return st;
}

static void handle_button_press(void)
{
  HAL_StatusTypeDef st;

  if (g_sequenceDone)
  {
    uart_printf("[BTN] Sequence already done. Driver is stopped.\r\n");
    return;
  }

  if (g_settingIndex < SETTING_COUNT)
  {
    uart_printf("[BTN] B1 pressed. Moving to next selected setting.\r\n");

    st = pump_apply_setting(g_settingIndex);

    if (st == HAL_OK)
    {
      g_testRunning = 1U;

      uart_printf("[OK] Running setting %u/%u: %u Vpp, %u Hz, expected=%u Pa\r\n",
                  (unsigned)(g_settingIndex + 1U),
                  (unsigned)SETTING_COUNT,
                  (unsigned)g_currentSetting.targetVpp,
                  (unsigned)g_currentSetting.targetHz,
                  (unsigned)g_currentSetting.actualPressurePa);

      g_settingIndex++;
    }
    else
    {
      uart_printf("[ERR] Failed to apply setting. Stopping driver.\r\n");
      mp_lowdriver_stop();
      g_testRunning = 0U;
      g_sequenceDone = 1U;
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
    g_currentSetting.actualPressurePa = 0U;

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
  uart_printf("Combined ABP pressure sensor + BP7 selected settings\r\n");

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
  uart_printf("time_ms,setting_index,target_vpp,target_hz,pressure_pa,pressure_counts,status\r\n");

  uart_printf("\r\n[INFO] Selected setting sequence ready.\r\n");
  uart_printf("[INFO] Total settings: %u\r\n", (unsigned)SETTING_COUNT);
  uart_printf("[INFO] Press B1 / PC13 to move to the next setting.\r\n");
  uart_printf("[INFO] After the final setting, press B1 again to stop.\r\n");

  g_pumpMode = PUMP_MODE_SEQUENCE;
  g_testRunning = 0U;
  g_settingIndex = 0U;
  g_sequenceDone = 0U;
  g_buttonWasPressed = 0U;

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
      uint8_t sr = 0;
      t_status = now;

      if (mp_read_reg(REG_STATUS, &sr) == HAL_OK)
      {
        if (g_testRunning)
        {
          uint16_t currentIndex = 0U;

          if (g_settingIndex > 0U)
          {
            currentIndex = g_settingIndex - 1U;
          }

          uart_printf("[STAT] RUNNING setting=%u/%u target=%u Vpp freq=%u Hz expected=%u Pa STATUS=0x%02X\r\n",
                      (unsigned)(currentIndex + 1U),
                      (unsigned)SETTING_COUNT,
                      (unsigned)g_currentSetting.targetVpp,
                      (unsigned)g_currentSetting.targetHz,
                      (unsigned)g_currentSetting.actualPressurePa,
                      (unsigned)sr);
        }
        else if (g_sequenceDone)
        {
          uart_printf("[STAT] SEQUENCE DONE / STOPPED STATUS=0x%02X\r\n",
                      (unsigned)sr);
        }
        else
        {
          uart_printf("[STAT] WAITING FOR BUTTON next=%u/%u STATUS=0x%02X\r\n",
                      (unsigned)(g_settingIndex + 1U),
                      (unsigned)SETTING_COUNT,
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
