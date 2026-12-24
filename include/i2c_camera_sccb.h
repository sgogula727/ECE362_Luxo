// i2c_camera_sccb.h - SCCB: the OV7670's register bus (I2C-like, GP18 SIOD / GP19 SIOC).
#ifndef I2C_CAMERA_SCCB_H
#define I2C_CAMERA_SCCB_H

#include <stdint.h>

void    sccb_init(void);
int     sccb_write(uint8_t reg, uint8_t val);       // returns 1 if all 3 bytes were acked
uint8_t sccb_read(uint8_t reg, int *acked);        // acked may be NULL

#endif
