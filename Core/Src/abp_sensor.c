/*
 * abp_sensor.c
 *
 * Honeywell ABP pressure-sensor support over I2C.
 */

#include "abp_sensor.h"
#include "main.h"

/* ABP pressure sensor I2C address. HAL I2C APIs expect the left-shifted form. */
#define ABP_ADDR_7BIT          0x28U
#define ABP_ADDR_8BIT          (ABP_ADDR_7BIT << 1)

/* ABP 0-1 psi transfer function constants. */
#define ABP_P_MIN_PSI          0.0f
#define ABP_P_MAX_PSI          1.0f
#define ABP_OUT_MIN            1638.0f
#define ABP_OUT_MAX            14746.0f
#define PSI_TO_PA              6894.76f

extern I2C_HandleTypeDef hi2c1;

volatile float g_pressure_pa = 0.0f;
volatile float g_pressure_psi = 0.0f;
volatile uint16_t g_pressure_counts = 0;
volatile uint8_t g_sensor_status = 0;
volatile float g_pressure_offset_pa = 0.0f;

void ABP_CheckSensor(void)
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

float ABP_ReadPressureRawPa(void)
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

void ABP_CalibrateZeroOffset(void)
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
