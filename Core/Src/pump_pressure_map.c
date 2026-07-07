/*
 * pump_pressure_map.c
 *
 *  Created on: Jul 7, 2026
 *      Author: Jehad Alibaser
 */


#include "pump_pressure_map.h"

const uint16_t g_vppValues[PUMP_VPP_COUNT] =
{
  10U, 15U, 20U, 25U, 30U,
  35U, 40U, 45U, 50U, 55U,
  60U, 65U, 70U, 75U, 80U,
  85U, 90U, 95U, 100U, 105U,
  110U, 115U, 120U, 125U, 130U,
  135U, 140U, 145U, 150U
};

const uint16_t g_hzValues[PUMP_HZ_COUNT] =
{
  50U, 75U, 100U, 125U, 150U,
  175U, 200U, 225U, 250U, 275U,
  300U, 325U, 350U, 375U, 400U
};

const uint16_t g_pressureMapPa[PUMP_VPP_COUNT][PUMP_HZ_COUNT] =
{
  {   67U,  107U,  128U,  140U,  147U,  151U,  155U,  159U,  161U,  162U,  162U,  160U,  159U,  159U,  160U },
  {  160U,  237U,  269U,  291U,  310U,  322U,  335U,  342U,  343U,  353U,  352U,  353U,  354U,  352U,  359U },
  {  260U,  364U,  425U,  465U,  495U,  514U,  535U,  547U,  557U,  564U,  566U,  570U,  572U,  573U,  580U }

  /* continue the rest of the rows here */
};
