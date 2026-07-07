/*
 * pump_pressure_map.h
 *
 *  Created on: Jul 7, 2026
 *      Author: Jehad Alibaser
 */

#ifndef INC_PUMP_PRESSURE_MAP_H_
#define INC_PUMP_PRESSURE_MAP_H_

#include <stdint.h>

#define PUMP_VPP_COUNT   29U
#define PUMP_HZ_COUNT    15U

extern const uint16_t g_vppValues[PUMP_VPP_COUNT];
extern const uint16_t g_hzValues[PUMP_HZ_COUNT];
extern const uint16_t g_pressureMapPa[PUMP_VPP_COUNT][PUMP_HZ_COUNT];

#endif /* INC_PUMP_PRESSURE_MAP_H_ */
