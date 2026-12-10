#ifndef I2C_H
#define I2C_H

#include <stdint.h>
#include "stm32l476xx.h"

/* I2C1, PB8 = SCL, PB9 = SDA, AF4, open-drain. Master write only. */
void I2C1_Init(void);
int  I2C1_WriteBlocking(uint8_t addr, const uint8_t *buf, uint32_t n);   /* init only; 0 = ACKed */

/* non-blocking pieces for the OLED pump */
void I2C1_Begin(uint8_t addr, uint32_t n);   /* START + address, AUTOEND after n bytes (n <= 255) */
void I2C1_Recover(void);

#endif
