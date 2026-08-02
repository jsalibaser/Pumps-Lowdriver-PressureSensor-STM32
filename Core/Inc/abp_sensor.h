/*
 * abp_sensor.h
 *
 * ABP pressure-sensor interface for raw pressure reads, status tracking,
 * and zero-offset calibration. Pressure values are reported in pascals.
 */

#ifndef INC_ABP_SENSOR_H_
#define INC_ABP_SENSOR_H_

#include <stdint.h>

/* Pressure variables kept global for SWV plotting and existing status output. */
extern volatile float g_pressure_pa;
extern volatile float g_pressure_psi;
extern volatile uint16_t g_pressure_counts;
extern volatile uint8_t g_sensor_status;
extern volatile float g_pressure_offset_pa;

/* Print whether the ABP sensor responds at its configured I2C address. */
void ABP_CheckSensor(void);

/* Read one raw ABP pressure sample and return pressure in pascals. */
float ABP_ReadPressureRawPa(void);

/* Run the existing 100-sample atmospheric zero-offset calibration routine. */
void ABP_CalibrateZeroOffset(void);

#endif /* INC_ABP_SENSOR_H_ */
