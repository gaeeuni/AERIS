/*
 * ds18b20.c — DS18B20 on ONEWIRE pin (PB5, open-drain, pull-up on the module).
 *
 * 1-Wire slots need microsecond timing, so every slot runs inside a FreeRTOS critical
 * section (taskENTER_CRITICAL masks the kernel tick and all ISRs at or below
 * configMAX_SYSCALL_INTERRUPT_PRIORITY). The longest masked window is the 480 us reset;
 * byte transfers are done slot by slot so other tasks/ISRs can run in between.
 */
#include "ds18b20.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

#define OW_LOW()   (ONEWIRE_GPIO_Port->BRR  = ONEWIRE_Pin)
#define OW_REL()   (ONEWIRE_GPIO_Port->BSRR = ONEWIRE_Pin)   /* open drain: release = pull-up */
#define OW_READ()  ((ONEWIRE_GPIO_Port->IDR & ONEWIRE_Pin) != 0)

void delay_us_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((DWT->CYCCNT - start) < ticks) { }
}

static bool ow_reset(void)
{
    bool present;
    OW_LOW();
    delay_us(480);              /* interrupts stay on: a longer low pulse is fine, and no UART bytes are lost */
    taskENTER_CRITICAL();
    OW_REL();
    delay_us(70);
    present = !OW_READ();
    taskEXIT_CRITICAL();
    delay_us(410);
    return present;
}

static void ow_write_bit(bool b)
{
    taskENTER_CRITICAL();
    OW_LOW();
    delay_us(b ? 6 : 60);
    OW_REL();
    delay_us(b ? 64 : 10);
    taskEXIT_CRITICAL();
}

static bool ow_read_bit(void)
{
    bool b;
    taskENTER_CRITICAL();
    OW_LOW();
    delay_us(3);
    OW_REL();
    delay_us(10);
    b = OW_READ();
    delay_us(53);
    taskEXIT_CRITICAL();
    return b;
}

static void ow_write(uint8_t v)
{
    for (int i = 0; i < 8; i++) ow_write_bit((v >> i) & 1U);
}

static uint8_t ow_read(void)
{
    uint8_t v = 0;
    for (int i = 0; i < 8; i++) if (ow_read_bit()) v |= (uint8_t)(1U << i);
    return v;
}

static uint8_t crc8(const uint8_t *d, int n)
{
    uint8_t crc = 0;
    while (n--) {
        uint8_t in = *d++;
        for (int i = 0; i < 8; i++) {
            uint8_t mix = (crc ^ in) & 1U;
            crc >>= 1;
            if (mix) crc ^= 0x8C;
            in >>= 1;
        }
    }
    return crc;
}

bool ds18b20_present(void) { return ow_reset(); }

bool ds18b20_start_conversion(void)
{
    if (!ow_reset()) return false;
    ow_write(0xCC);                 /* skip ROM (single sensor on the bus) */
    ow_write(0x44);                 /* convert T */
    return true;
}

bool ds18b20_read_c(float *t_c)
{
    uint8_t s[9];
    if (!ow_reset()) return false;
    ow_write(0xCC);
    ow_write(0xBE);                 /* read scratchpad */
    for (int i = 0; i < 9; i++) s[i] = ow_read();
    if (crc8(s, 8) != s[8]) return false;
    if ((s[4] & 0x1FU) != 0x1FU) return false;   /* config byte: a line stuck low reads all 0 and passes the CRC */
    int16_t raw = (int16_t)((s[1] << 8) | s[0]);
    *t_c = raw / 16.0f;
    return true;
}
