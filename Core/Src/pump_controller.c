/*
 * pump_controller.c
 *
 * Existing selected pump-setting sequence and pressure-target application
 * logic. No control algorithm changes are introduced here.
 */

#include "pump_controller.h"
#include "abp_sensor.h"
#include "main.h"
#include "mp_lowdriver.h"

typedef enum
{
  PUMP_MODE_SEQUENCE = 1,
} PumpMode_t;

/* Pump waveform parameters */
#define RUN_CYCLES             100U
#define RUN_ENVELOPE           0x00U

static PumpMode_t g_pumpMode = PUMP_MODE_SEQUENCE;

static uint8_t g_testRunning = 0U;
static uint16_t g_settingIndex = 0U;
static uint8_t g_sequenceDone = 0U;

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

static HAL_StatusTypeDef pump_apply_setting_control(uint16_t pressure)
{
  HAL_StatusTypeDef st;

  int16_t index = 0;

  g_currentSetting = g_settingTable[index];

  int32_t pressure_pa_int = (int32_t)(ABP_ReadPressureRawPa() * 1.0f);
  while (pressure_pa_int <= pressure){
	  st = mp_lowdriver_init_sine_preset(g_currentSetting.gainSel,
	                                       g_currentSetting.amplitude,
	                                       g_currentSetting.freqByte,
	                                       RUN_CYCLES,
	                                       RUN_ENVELOPE);

	  if (st == HAL_OK){
		  uart_printf("[OK] Setting applied\r\n");
	  }
	  else{
		  uart_printf("[ERR] Failed to apply pump setting\r\n");
	  }
	  index++;
	  g_currentSetting = g_settingTable[index];

	  HAL_Delay(50);

	  pressure_pa_int = (int32_t)(ABP_ReadPressureRawPa() * 1.0f);

	  HAL_Delay(50);

	  pressure_pa_int = (int32_t)(ABP_ReadPressureRawPa() * 1.0f);
  }

  uart_printf("\r\n[SET] Applying setting %u/%u: %u Vpp, %u Hz, expected=%u Pa, gain=%u, amp=%u, freqByte=%u\r\n",
              (unsigned)(index + 1U),
              (unsigned)SETTING_COUNT,
              (unsigned)g_currentSetting.targetVpp,
              (unsigned)g_currentSetting.targetHz,
              (unsigned)g_currentSetting.actualPressurePa,
              (unsigned)g_currentSetting.gainSel,
              (unsigned)g_currentSetting.amplitude,
              (unsigned)g_currentSetting.freqByte);

  return st;
}

void PumpController_Init(void)
{
  g_pumpMode = PUMP_MODE_SEQUENCE;
  g_testRunning = 0U;
  g_settingIndex = 0U;
  g_sequenceDone = 0U;
}

void PumpController_SetDriverUnavailable(void)
{
  g_testRunning = 0U;
  g_sequenceDone = 1U;
}

void PumpController_HandleButtonPress(void)
{
  if (g_sequenceDone)
  {
    uart_printf("[BTN] Sequence already done. Driver is stopped.\r\n");
    return;
  }

  if (g_settingIndex < SETTING_COUNT)
  {
    uart_printf("[BTN] B1 pressed. Moving to next selected setting.\r\n");

    pump_apply_setting_control(800);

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

uint8_t PumpController_IsTestRunning(void)
{
  return g_testRunning;
}

uint8_t PumpController_IsSequenceDone(void)
{
  return g_sequenceDone;
}

uint16_t PumpController_GetSettingIndex(void)
{
  return g_settingIndex;
}

uint16_t PumpController_GetSettingCount(void)
{
  return (uint16_t)SETTING_COUNT;
}

const PumpSetting_t *PumpController_GetCurrentSetting(void)
{
  return &g_currentSetting;
}
