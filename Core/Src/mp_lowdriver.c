/*
 * mp_lowdriver.c
 *
 * Bartels mp-Lowdriver I2C register access and waveform preset setup.
 */

#include "mp_lowdriver.h"

/* mp-Lowdriver register map used by the existing firmware. */
#define REG_CONFIG             0x01U
#define REG_CONTROL            0x02U
#define REG_PAGE               0xFFU

#define PAGE_CONTROL           0x00U
#define PAGE_MEMORY            0x01U

extern I2C_HandleTypeDef hi2c1;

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

HAL_StatusTypeDef mp_read_reg(uint8_t reg, uint8_t *val)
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

HAL_StatusTypeDef mp_lowdriver_stop(void)
{
  HAL_StatusTypeDef st;

  st = mp_select_page(PAGE_CONTROL);
  if (st != HAL_OK) return st;

  st = mp_write_reg(REG_CONTROL, 0x00U);  /* GO = 0 */
  if (st != HAL_OK) return st;

  return HAL_OK;
}

HAL_StatusTypeDef mp_lowdriver_init_sine_preset(uint8_t gainSel,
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
