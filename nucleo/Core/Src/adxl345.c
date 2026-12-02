#include "adxl345.h"

static I2C_HandleTypeDef *hi2c;
static uint8_t addr7 = 0x53;           /* SDO low = 0x53, SDO high = 0x1D */

static HAL_StatusTypeDef wr(uint8_t reg, uint8_t val) {
  return HAL_I2C_Mem_Write(hi2c, addr7 << 1, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 50);
}
static HAL_StatusTypeDef rd(uint8_t reg, uint8_t *buf, uint16_t n) {
  return HAL_I2C_Mem_Read(hi2c, addr7 << 1, reg, I2C_MEMADD_SIZE_8BIT, buf, n, 50);
}

uint8_t adxl_addr(void) { return addr7; }

int adxl_init(I2C_HandleTypeDef *h, uint8_t thresh_62p5mg) {
  uint8_t id = 0, dummy;
  hi2c = h;
  addr7 = 0x53;
  if (rd(ADXL_REG_DEVID, &id, 1) != HAL_OK || id != 0xE5) {
    addr7 = 0x1D;
    if (rd(ADXL_REG_DEVID, &id, 1) != HAL_OK || id != 0xE5) return -1;
  }
  wr(ADXL_REG_POWER_CTL, 0x00);          /* standby while configuring */
  wr(ADXL_REG_DATA_FORMAT, 0x00);        /* +/-2 g, INT active high   */
  wr(ADXL_REG_BW_RATE, 0x0A);            /* 100 Hz output rate        */
  wr(ADXL_REG_THRESH_ACT, thresh_62p5mg);/* 62.5 mg per LSB           */
  wr(ADXL_REG_ACT_INACT, 0xFF);          /* activity AC XYZ + inactivity AC XYZ */
  wr(ADXL_REG_INT_MAP, 0x00);            /* all interrupts -> INT1    */
  wr(ADXL_REG_INT_ENABLE, 0x10);         /* Activity interrupt only   */
  rd(ADXL_REG_INT_SOURCE, &dummy, 1);    /* clear pending             */
  wr(ADXL_REG_POWER_CTL, 0x08);          /* measurement mode          */
  return 0;
}

HAL_StatusTypeDef adxl_read_int_source(uint8_t *src) {
  return rd(ADXL_REG_INT_SOURCE, src, 1);
}

HAL_StatusTypeDef adxl_read_xyz(int16_t *x, int16_t *y, int16_t *z) {
  uint8_t b[6];
  HAL_StatusTypeDef s = rd(ADXL_REG_DATAX0, b, 6);
  if (s != HAL_OK) return s;
  *x = (int16_t)(b[1] << 8 | b[0]);
  *y = (int16_t)(b[3] << 8 | b[2]);
  *z = (int16_t)(b[5] << 8 | b[4]);
  return HAL_OK;
}

void adxl_set_inactivity(uint8_t thresh_62p5mg, uint8_t time_s) {
  wr(ADXL_REG_THRESH_INACT, thresh_62p5mg);
  wr(ADXL_REG_TIME_INACT,   time_s);
}

void adxl_arm_activity(void) {
  uint8_t dummy;
  rd(ADXL_REG_INT_SOURCE, &dummy, 1);       /* clear any pending interrupt */
  wr(ADXL_REG_INT_ENABLE, ADXL_INT_ACTIVITY);
}

void adxl_arm_inactivity(void) {
  uint8_t dummy;
  rd(ADXL_REG_INT_SOURCE, &dummy, 1);       /* clear any pending interrupt */
  wr(ADXL_REG_INT_ENABLE, ADXL_INT_INACTIVITY);
}

HAL_StatusTypeDef adxl_set_odr(uint8_t bw_rate_reg) {
  return wr(ADXL_REG_BW_RATE, bw_rate_reg);
}
