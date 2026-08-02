/*
 * mp_lowdriver.h
 *
 * Bartels mp-Lowdriver register interface used to start, stop, and configure
 * the selected pump waveform.
 */

#ifndef INC_MP_LOWDRIVER_H_
#define INC_MP_LOWDRIVER_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* HAL I2C APIs expect this address in the left-shifted 8-bit form. */
#define MPLOW_ADDR_7BIT        0x59U
#define MPLOW_ADDR_8BIT        (MPLOW_ADDR_7BIT << 1)

#define MPLOW_REG_STATUS       0x00U

/* Read one mp-Lowdriver register over I2C. */
HAL_StatusTypeDef mp_read_reg(uint8_t reg, uint8_t *val);

/* Configure and start the existing sine preset. Amplitude and frequency use raw register bytes. */
HAL_StatusTypeDef mp_lowdriver_init_sine_preset(uint8_t gainSel,
                                                uint8_t amplitude,
                                                uint8_t freqByte,
                                                uint8_t cycles,
                                                uint8_t envelope);

/* Stop the mp-Lowdriver by clearing GO on the control page. */
HAL_StatusTypeDef mp_lowdriver_stop(void);

#endif /* INC_MP_LOWDRIVER_H_ */
