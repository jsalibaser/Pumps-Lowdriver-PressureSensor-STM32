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
#include "abp_sensor.h"
#include "mp_lowdriver.h"
#include "pump_controller.h"
#include "pump_pressure_map.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* =========================
   Timing
   ========================= */

#define LED_BLINK_MS           500U
#define STATUS_PRINT_MS        2000U
#define PRESSURE_SAMPLE_MS     100U
#define BUTTON_DEBOUNCE_MS     250U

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

static uint8_t g_buttonWasPressed = 0U;
static uint32_t g_lastButtonPressTime = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);

/* USER CODE BEGIN PFP */

/* Utility */
static void I2C_ScanDevices(void);

static void ABP_ReadPressureAndPrint(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void uart_printf(const char *fmt, ...)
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

static void ABP_ReadPressureAndPrint(void)
{
  float raw_pa;
  float pressure_pa;
  const PumpSetting_t *currentSetting = PumpController_GetCurrentSetting();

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
              (unsigned)PumpController_GetSettingIndex(),
              (unsigned)currentSetting->targetVpp,
              (unsigned)currentSetting->targetHz,
              pressure_pa_int,
              (unsigned)g_pressure_counts,
              (unsigned)g_sensor_status);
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
    PumpController_SetDriverUnavailable();
  }
  else
  {
    uart_printf("[OK] mp-Lowdriver detected at 0x59\r\n");
    mp_lowdriver_stop();
  }

  uart_printf("\r\nCSV format:\r\n");
  uart_printf("time_ms,setting_index,target_vpp,target_hz,pressure_pa,pressure_counts,status\r\n");

  uart_printf("\r\n[INFO] Selected setting sequence ready.\r\n");
  uart_printf("[INFO] Total settings: %u\r\n", (unsigned)PumpController_GetSettingCount());
  uart_printf("[INFO] Press B1 / PC13 to move to the next setting.\r\n");
  uart_printf("[INFO] After the final setting, press B1 again to stop.\r\n");

  PumpController_Init();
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

          PumpController_HandleButtonPress();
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

      if (mp_read_reg(MPLOW_REG_STATUS, &sr) == HAL_OK)
      {
        if (PumpController_IsTestRunning())
        {
          uint16_t currentIndex = 0U;
          uint16_t settingIndex = PumpController_GetSettingIndex();
          const PumpSetting_t *currentSetting = PumpController_GetCurrentSetting();

          if (settingIndex > 0U)
          {
            currentIndex = settingIndex - 1U;
          }

          uart_printf("[STAT] RUNNING setting=%u/%u target=%u Vpp freq=%u Hz expected=%u Pa STATUS=0x%02X\r\n",
                      (unsigned)(currentIndex + 1U),
                      (unsigned)PumpController_GetSettingCount(),
                      (unsigned)currentSetting->targetVpp,
                      (unsigned)currentSetting->targetHz,
                      (unsigned)currentSetting->actualPressurePa,
                      (unsigned)sr);
        }
        else if (PumpController_IsSequenceDone())
        {
          uart_printf("[STAT] SEQUENCE DONE / STOPPED STATUS=0x%02X\r\n",
                      (unsigned)sr);
        }
        else
        {
          uart_printf("[STAT] WAITING FOR BUTTON next=%u/%u STATUS=0x%02X\r\n",
                      (unsigned)(PumpController_GetSettingIndex() + 1U),
                      (unsigned)PumpController_GetSettingCount(),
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
