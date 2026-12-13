/* ds18b20.h — minimal single-sensor DS18B20 driver (1-Wire bit-bang on an open-drain GPIO) */
#ifndef DS18B20_H
#define DS18B20_H

#include <stdbool.h>
#include <stdint.h>

void  delay_us_init(void);           /* enables the DWT cycle counter used for us delays */
void  delay_us(uint32_t us);

bool  ds18b20_present(void);         /* 1-Wire reset + presence pulse */
bool  ds18b20_start_conversion(void);/* 12-bit conversion takes up to 750 ms */
bool  ds18b20_read_c(float *t_c);    /* reads the last conversion; false on missing sensor / CRC error */

#endif
