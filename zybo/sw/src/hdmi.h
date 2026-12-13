/* HDMI output: AXI VDMA (MM2S, free running) scans an 800x600 RGB888 buffer in DDR.
 * Pixel clock 40 MHz (800x600@60 Hz), TMDS sent by hdmi_tx.v on the Zybo HDMI TX connector. */
#ifndef HDMI_H
#define HDMI_H
#include <stdint.h>
int  hdmi_init(void);                              /* 0 = OK */
void hdmi_present(const uint16_t *rgb565, int w, int h);  /* convert + show */
void hdmi_print(void);
#endif
