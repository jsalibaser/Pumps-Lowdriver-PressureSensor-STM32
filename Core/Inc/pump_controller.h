/*
 * pump_controller.h
 *
 * Selected pump-setting table and the existing pressure-target application
 * routine used by the button-driven test sequence.
 */

#ifndef INC_PUMP_CONTROLLER_H_
#define INC_PUMP_CONTROLLER_H_

#include <stdint.h>

typedef struct
{
  uint16_t targetVpp;
  uint16_t targetHz;
  uint16_t actualPressurePa;
  uint8_t gainSel;
  uint8_t amplitude;
  uint8_t freqByte;
} PumpSetting_t;

/* Reset the existing selected-setting sequence state. */
void PumpController_Init(void);

/* Preserve the current startup behavior when the Lowdriver is unavailable. */
void PumpController_SetDriverUnavailable(void);

/* Apply the existing button-triggered pressure-target routine. */
void PumpController_HandleButtonPress(void);

uint8_t PumpController_IsTestRunning(void);
uint8_t PumpController_IsSequenceDone(void);
uint16_t PumpController_GetSettingIndex(void);
uint16_t PumpController_GetSettingCount(void);
const PumpSetting_t *PumpController_GetCurrentSetting(void);

#endif /* INC_PUMP_CONTROLLER_H_ */
