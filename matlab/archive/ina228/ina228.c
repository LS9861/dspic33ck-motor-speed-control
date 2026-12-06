/*
 * ina228.c - minimal polled I2C driver for INA228 on dsPIC33CK64MC105
 *
 * Pins:  SCL = RB8 (SCL1), SDA = RB9 (SDA1)   [ALTI2C1 fuse = ON]
 * Bus:   100 kHz, polled, every call has a timeout so it can never hang.
 *
 * Exposed to Simulink through C Function Call blocks:
 *   void          ina228_init(void);       once at power-up
 *   unsigned long ina228_vbus(void);       20-bit raw, 0xFFFFF on error
 *   unsigned long ina228_vshunt(void);     20-bit raw (2's complement), 0xFFFFF on error
 *   unsigned long ina228_id(void);         DEVICE_ID, 0xFFFF on error
 */

#include <xc.h>
#include <stdint.h>

#define INA_ADDR      0x40u
#define I2C_TIMEOUT   10000u

static uint8_t  i2c_ok;
static uint8_t  inited;

static void i2c_init(void)
{
    ANSELBbits.ANSELB8 = 0;
    ANSELBbits.ANSELB9 = 0;
    TRISBbits.TRISB8   = 1;
    TRISBbits.TRISB9   = 1;
    LATBbits.LATB8     = 1;
    LATBbits.LATB9     = 1;

    IEC1bits.MI2C1IE   = 0;        /* polled, no interrupt */
    IFS1bits.MI2C1IF   = 0;

    I2C1CONL = 0;                  /* reset module */
    I2C1CONH = 0;
    I2C1BRG  = 0x01FF;             /* ~100 kHz at FCY = 100 MHz */
    I2C1CONLbits.I2CEN = 1;
}

static uint16_t i2c_wait_idle(void)
{
    uint16_t n = 0;
    while ((I2C1STATbits.TRSTAT != 0 || I2C1STATbits.TBF != 0) && n++ < I2C_TIMEOUT) { }
    return (n < I2C_TIMEOUT);
}

static void i2c_start(void)
{
    I2C1CONLbits.SEN = 1;
    while (I2C1CONLbits.SEN) { }
}

static void i2c_restart(void)
{
    I2C1CONLbits.RSEN = 1;
    while (I2C1CONLbits.RSEN) { }
}

static void i2c_stop(void)
{
    I2C1CONLbits.PEN = 1;
    while (I2C1CONLbits.PEN) { }
}

static uint8_t i2c_write(uint8_t b)      /* returns 1 on ACK */
{
    uint16_t n = 0;
    I2C1TRN = b;
    while (I2C1STATbits.TRSTAT && n++ < I2C_TIMEOUT) { }
    if (n >= I2C_TIMEOUT) return 0;
    return (I2C1STATbits.ACKSTAT == 0);
}

static uint8_t i2c_read(uint8_t ack)     /* ack=1 -> ACK, ack=0 -> NAK */
{
    uint16_t n = 0;
    I2C1CONLbits.RCEN = 1;
    while (!I2C1STATbits.RBF && n++ < I2C_TIMEOUT) { }
    if (n >= I2C_TIMEOUT) return 0xFF;

    uint8_t v = I2C1RCV;
    I2C1CONLbits.ACKDT = ack ? 0 : 1;
    I2C1CONLbits.ACKEN = 1;
    while (I2C1CONLbits.ACKEN) { }
    return v;
}

/* read n bytes from register reg; returns 1 on success */
static uint8_t ina_read(uint8_t reg, uint8_t *buf, uint8_t n)
{
    uint8_t i;

    if (!inited) { ina228_init(); inited = 1; }

    i2c_wait_idle();

    i2c_start();
    i2c_ok = i2c_write((uint8_t)(INA_ADDR << 1));        /* address + write */
    if (!i2c_ok) { i2c_stop(); return 0; }

    if (!i2c_write(reg)) { i2c_stop(); return 0; }

    i2c_restart();
    if (!i2c_write((uint8_t)((INA_ADDR << 1) | 1))) { i2c_stop(); return 0; }

    for (i = 0; i < n; i++) {
        buf[i] = i2c_read((i + 1) < n);
    }

    i2c_stop();
    return 1;
}

void ina228_init(void)
{
    uint8_t d[2];

    i2c_init();

    /* read DEVICE_ID once so the bus is exercised at start-up */
    ina_read(0x3F, d, 2);
}

unsigned long ina228_vbus(void)
{
    uint8_t d[3];
    unsigned long raw;

    if (!ina_read(0x05, d, 3)) return 0xFFFFFUL;
    raw = ((unsigned long)d[0] << 16) | ((unsigned long)d[1] << 8) | d[2];
    return (raw >> 4) & 0xFFFFFUL;            /* 20-bit, 195.3125 uV/LSB */
}

unsigned long ina228_vshunt(void)
{
    uint8_t d[3];
    unsigned long raw;

    if (!ina_read(0x04, d, 3)) return 0xFFFFFUL;
    raw = ((unsigned long)d[0] << 16) | ((unsigned long)d[1] << 8) | d[2];
    return (raw >> 4) & 0xFFFFFUL;            /* 20-bit, 2's complement */
}

unsigned long ina228_id(void)
{
    uint8_t d[2];
    if (!ina_read(0x3F, d, 2)) return 0xFFFFUL;
    return ((unsigned long)d[0] << 8) | d[1];
}

void ina228_read_all(unsigned long *vbus, unsigned long *vsh)
{
    *vbus = ina228_vbus();
    *vsh  = ina228_vshunt();
}