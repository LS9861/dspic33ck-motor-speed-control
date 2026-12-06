/*
 * ina228.h - prototypes for the custom INA228 I2C driver (ina228.c)
 */

#ifndef INA228_H
#define INA228_H

void          ina228_init(void);
unsigned long ina228_vbus(void);     /* 20-bit raw, 0xFFFFF on error */
unsigned long ina228_vshunt(void);   /* 20-bit raw, 0xFFFFF on error */
unsigned long ina228_id(void);       /* DEVICE_ID, 0xFFFF on error */
void          ina228_read_all(unsigned long *vbus, unsigned long *vsh);

#endif
