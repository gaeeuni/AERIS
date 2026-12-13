#ifndef SPI_PANEL_H
#define SPI_PANEL_H
#include "xil_types.h"

/* Zybo (SPI master) <-> Uno PIU panel (SPI slave), L7.
 * Software SPI through AXI GPIO on Pmod JE: mode 0, MSB first, ~100 kHz,
 * 32-byte frames at 20 Hz. Frame layout = Uno sketch (STATUS 0x01 out, PANEL 0x81 back).
 * NOTE: the Uno returns the PANEL it prepared after the PREVIOUS STATUS (one frame late). */
#define PANEL_FRAME_LEN 32

typedef struct {
    u32 ok, crc_err, bad_fmt;          /* PANEL frames received */
    u8  uno_link_lost;                 /* PN_LINK reported by the Uno */
    u8  btn;                           /* debounced button bits (b0 ARM .. b4 PAGE) */
    u8  evt_seq, evt_id;               /* pending button event */
    u16 uno_rx_ok, uno_rx_err, uno_retx;
    u8  hwm_scan, hwm_spi, hwm_alarm;
    u16 uno_free_ram;
    u8  qdrop, shortfr;
} panel_stats_t;

int  spi_panel_start(void);            /* 0 = OK; runs the CRC self test, creates the 20 Hz task */
void spi_panel_print(void);            /* one-line summary for the stat task */
#endif
