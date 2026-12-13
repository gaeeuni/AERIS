#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include <semphr.h>
#include <timers.h>
#include <avr/pgmspace.h>
#include <util/delay.h>
#include <string.h>

#define LCD_ADDR          0x27
#define SERIAL_DEBUG      1
#define SHOW_LINK_LOST    0

#define LINK_TIMEOUT_MS   2000

#define EVT_SHOW_MS       2000
#define EVT_GIVEUP_SENDS  80

#define PIN_BTN_ARM     2
#define PIN_BTN_ALIGN   3
#define PIN_BTN_AUTO    4
#define PIN_BTN_RTB     5
#define PIN_BTN_PAGE    6

#define PIN_LED_GREEN   8
#define PIN_LED_YELLOW  9
#define PIN_LED_RED     A0

#define FRAME_LEN    32
#define SYNC_BYTE    0xA5
#define TYPE_STATUS  0x01
#define TYPE_PANEL   0x81
#define CRC_OFS      30

enum {
  ST_SYNC = 0, ST_TYPE, ST_SEQ,
  ST_AUTH,
  ST_PHASE,
  ST_ALERT,
  ST_THERM,
  ST_EVT_ACK,
  ST_EVT_RESULT,
  ST_PAGE,
  ST_FLAGS
};

enum {
  PN_SYNC = 0, PN_TYPE, PN_SEQ,
  PN_EVT_SEQ,
  PN_EVT_ID,
  PN_BTN,
  PN_LAST_ST_SEQ,
  PN_LINK,
  PN_RXOK_L, PN_RXOK_H,
  PN_RXERR_L, PN_RXERR_H,
  PN_RETX_L, PN_RETX_H,
  PN_HWM_SCAN, PN_HWM_SPI, PN_HWM_ALARM,
  PN_FREE_L, PN_FREE_H,
  PN_QDROP,
  PN_SHORT
};

enum { EVT_NONE = 0, EVT_ARM, EVT_ALIGN, EVT_AUTO, EVT_RTB, EVT_PAGE };
enum { AUTH_INHIBIT = 0, AUTH_STANDBY, AUTH_READY, AUTH_ACTIVE };
enum { ALERT_NORMAL = 0, ALERT_CAUTION, ALERT_WARNING };
enum { THERM_INIT = 0, THERM_NORMAL, THERM_WARNING, THERM_LIMIT, THERM_UNKNOWN };

static const char AUTH_N[4][5]  PROGMEM = { "INH ", "STBY", "RDY ", "ACT " };
static const char PHASE_N[8][5] PROGMEM = { "GND ", "TKOF", "XWND", "DNWD", "BASE", "FNL ", "LDG ", "DIVT" };
static const char ALERT_N[3][5] PROGMEM = { "NORM", "CAUT", "WARN" };
static const char THERM_N[5][5] PROGMEM = { "INIT", "NORM", "WARN", "LIM ", "UNK " };
static const char EVT_N[6][6]   PROGMEM = { "---  ", "ARM  ", "ALIGN", "AUTO ", "RTB  ", "PAGE " };
static const char BTN_C[5]      PROGMEM = { 'A', 'L', 'U', 'R', 'P' };

struct PanelState {
  uint8_t    auth, phase, alert, therm, page;
  uint8_t    evtPending, pendId;
  uint8_t    lastEvtId, lastEvtResult;
  TickType_t lastEvtTick;
  uint16_t   rxOk, rxErr, retx;
};

static PanelState        gState;
static SemaphoreHandle_t gStateMutex;
static QueueHandle_t     gEvtQueue;
static SemaphoreHandle_t gFrameSem;
static TimerHandle_t     gLinkTimer;
static volatile uint8_t  gLinkLost  = 1;
static volatile uint8_t  gBtnStable = 0;
static volatile uint8_t  gQueueDrops = 0;
static volatile uint8_t  gShortFrames = 0;
static uint16_t          gFreeRamAtStart = 0;
static TaskHandle_t      hScan, hSpi, hAlarm;

static uint16_t crc16(const uint8_t *d, uint8_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= (uint16_t)(*d++) << 8;
    for (uint8_t i = 0; i < 8; i++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}
static void putCrc(uint8_t *f) {
  uint16_t c = crc16(f, CRC_OFS);
  f[CRC_OFS] = (uint8_t)c;
  f[CRC_OFS + 1] = (uint8_t)(c >> 8);
}
static bool crcOk(const uint8_t *f) {
  uint16_t c = crc16(f, CRC_OFS);
  return f[CRC_OFS] == (uint8_t)c && f[CRC_OFS + 1] == (uint8_t)(c >> 8);
}

#if SERIAL_DEBUG
static void serInit(void) {
  UCSR0A = _BV(U2X0); UBRR0 = 16;
  UCSR0B = _BV(TXEN0); UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
}
static void serCh(char c) {
  for (uint16_t n = 0; n < 2000 && !(UCSR0A & _BV(UDRE0)); n++) {}
  UDR0 = (uint8_t)c;
}
static void serP(const char *p) { char c; while ((c = (char)pgm_read_byte(p++)) != 0) serCh(c); }
static void serPn(const char *p, uint8_t n) { while (n--) serCh((char)pgm_read_byte(p++)); }
static void serU(uint16_t v) {
  char d[5]; uint8_t n = 0;
  do { d[n++] = (char)('0' + v % 10); v /= 10; } while (v);
  while (n) serCh(d[--n]);
}
#endif

#define LCD_RS  0x01
#define LCD_EN  0x04
#define LCD_BL  0x08

static bool twiWait(void) {
  uint16_t t = 0;
  while (!(TWCR & _BV(TWINT))) if (++t > 2000) return false;
  return true;
}
static void pcfWrite2(uint8_t a, uint8_t b) {
  TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);  if (!twiWait()) goto stop;
  TWDR = (uint8_t)(LCD_ADDR << 1);  TWCR = _BV(TWINT) | _BV(TWEN);  if (!twiWait()) goto stop;
  TWDR = a;                          TWCR = _BV(TWINT) | _BV(TWEN);  if (!twiWait()) goto stop;
  TWDR = b;                          TWCR = _BV(TWINT) | _BV(TWEN);  twiWait();
stop:
  TWCR = _BV(TWINT) | _BV(TWSTO) | _BV(TWEN);
}
static void lcdNibble(uint8_t nib, uint8_t rs) {
  uint8_t v = (uint8_t)((nib << 4) | LCD_BL | rs);
  pcfWrite2(v | LCD_EN, v);
}
static void lcdByte(uint8_t b, uint8_t rs) {
  lcdNibble(b >> 4, rs);
  lcdNibble(b & 0x0F, rs);
}
static void lcdCmd(uint8_t c)  { lcdByte(c, 0); }
static void lcdChar(char ch)   { lcdByte((uint8_t)ch, LCD_RS); }
static void lcdGoto(uint8_t col, uint8_t row) { lcdCmd((uint8_t)(0x80 | (row ? 0x40 : 0x00) | col)); }

static void lcdInit(void) {
  digitalWrite(SDA, HIGH); digitalWrite(SCL, HIGH);
  TWSR = 0;
  TWBR = (uint8_t)(((F_CPU / 100000UL) - 16) / 2);
  TWCR = _BV(TWEN);
  _delay_ms(50);
  lcdNibble(0x03, 0); _delay_ms(5);
  lcdNibble(0x03, 0); _delay_ms(1);
  lcdNibble(0x03, 0); _delay_ms(1);
  lcdNibble(0x02, 0); _delay_ms(1);
  lcdCmd(0x28);
  lcdCmd(0x0C);
  lcdCmd(0x06);
  lcdCmd(0x01); _delay_ms(2);
}
static void lcdPrintP(const char *pgmStr) {
  char ch;
  while ((ch = (char)pgm_read_byte(pgmStr++)) != 0) lcdChar(ch);
}

static volatile uint8_t spiRx[FRAME_LEN];
static volatile uint8_t spiRxReady[FRAME_LEN];
static volatile uint8_t spiTxActive[FRAME_LEN];
static volatile uint8_t spiTxNext[FRAME_LEN];
static volatile uint8_t spiIdx = 0;
static volatile uint8_t spiTxNextValid = 0;

ISR(SPI_STC_vect) {
  uint8_t i = spiIdx;
  uint8_t b = SPDR;
  if (i < FRAME_LEN) {
    spiRx[i] = b;
    i++;
    spiIdx = i;
    SPDR = (i < FRAME_LEN) ? spiTxActive[i] : 0x00;
  }
}

ISR(PCINT0_vect) {
  if (PINB & _BV(PB2)) {
    if (spiIdx == FRAME_LEN) {
      for (uint8_t k = 0; k < FRAME_LEN; k++) spiRxReady[k] = spiRx[k];
      BaseType_t woken = pdFALSE;
      xSemaphoreGiveFromISR(gFrameSem, &woken);
      (void)woken;
    } else if (spiIdx > 0) {
      gShortFrames++;
    }
    if (spiTxNextValid) {
      for (uint8_t k = 0; k < FRAME_LEN; k++) spiTxActive[k] = spiTxNext[k];
      spiTxNextValid = 0;
    }
    spiIdx = 0;
    SPDR = spiTxActive[0];
  } else {
    spiIdx = 0;
  }
}

static void spiSlaveInit(void) {
  pinMode(10, INPUT);  pinMode(11, INPUT);  pinMode(13, INPUT);
  pinMode(12, OUTPUT);
  SPCR = _BV(SPE) | _BV(SPIE);
  (void)SPSR; (void)SPDR;
  SPDR = spiTxActive[0];
  PCMSK0 |= _BV(PCINT2);
  PCICR  |= _BV(PCIE0);
}

static uint8_t gNextEvtSeq = 0;
static uint8_t gPendSeq = 0, gPendId = 0, gPendSends = 0;
static uint8_t gPanelSeq = 0, gLastStSeq = 0;

static void linkTimerCb(TimerHandle_t) { gLinkLost = 1; }

static uint8_t hwm(TaskHandle_t h) {
  return (uint8_t)uxTaskGetStackHighWaterMark(h);
}

static void processStatus(const uint8_t *rx) {
  uint8_t ok = (rx[ST_SYNC] == SYNC_BYTE) && (rx[ST_TYPE] == TYPE_STATUS) && crcOk(rx);

  if (ok && gLinkLost) {
    gPendSeq = 0; gPendId = 0; gPendSends = 0;
    xQueueReset(gEvtQueue);
  }
  uint8_t acked = ok && gPendSeq != 0 && rx[ST_EVT_ACK] == gPendSeq;

  xSemaphoreTake(gStateMutex, portMAX_DELAY);
  if (!ok) {
    gState.rxErr++;
  } else {
    gState.rxOk++;
    gState.auth  = rx[ST_AUTH];
    gState.phase = rx[ST_PHASE];
    gState.alert = rx[ST_ALERT];
    gState.therm = rx[ST_THERM];
    gState.page  = rx[ST_PAGE];
    if (acked) {
      gState.lastEvtId     = gPendId;
      gState.lastEvtResult = rx[ST_EVT_RESULT];
      gState.lastEvtTick   = xTaskGetTickCount();
    }
    if (acked || gPendSeq == 0) gState.evtPending = 0;
  }
  xSemaphoreGive(gStateMutex);

  if (ok) {
    gLastStSeq = rx[ST_SEQ];
    if (acked) { gPendSeq = 0; gPendId = 0; gPendSends = 0; }
    gLinkLost = 0;
    xTimerReset(gLinkTimer, 0);
  }
}

static void buildPanel(uint8_t *tx) {

  if (gPendSeq != 0 && gPendSends >= EVT_GIVEUP_SENDS) {
    gPendSeq = 0; gPendId = 0; gPendSends = 0;
    xSemaphoreTake(gStateMutex, portMAX_DELAY);
    gState.evtPending = 0;
    xSemaphoreGive(gStateMutex);
  }

  if (gPendSeq == 0) {
    uint8_t id;
    if (xQueueReceive(gEvtQueue, &id, 0) == pdPASS) {
      if (gNextEvtSeq == 0) gNextEvtSeq = (uint8_t)(micros() | 1);
      gPendSeq = gNextEvtSeq++;
      if (gNextEvtSeq == 0) gNextEvtSeq = 1;
      gPendId = id;
      gPendSends = 0;
    }
  }

  uint16_t rxOk, rxErr, retx;
  xSemaphoreTake(gStateMutex, portMAX_DELAY);
  if (gPendSeq != 0) {
    if (gPendSends >= 2) gState.retx++;
    if (gPendSends < 255) gPendSends++;
    gState.evtPending = 1;
    gState.pendId = gPendId;
  }
  rxOk = gState.rxOk; rxErr = gState.rxErr; retx = gState.retx;
  xSemaphoreGive(gStateMutex);

  memset(tx, 0, FRAME_LEN);
  tx[PN_SYNC]        = SYNC_BYTE;
  tx[PN_TYPE]        = TYPE_PANEL;
  tx[PN_SEQ]         = gPanelSeq++;
  tx[PN_EVT_SEQ]     = gPendSeq;
  tx[PN_EVT_ID]      = gPendId;
  tx[PN_BTN]         = gBtnStable;
  tx[PN_LAST_ST_SEQ] = gLastStSeq;
  tx[PN_LINK]        = gLinkLost;
  tx[PN_RXOK_L]  = (uint8_t)rxOk;  tx[PN_RXOK_H]  = (uint8_t)(rxOk >> 8);
  tx[PN_RXERR_L] = (uint8_t)rxErr; tx[PN_RXERR_H] = (uint8_t)(rxErr >> 8);
  tx[PN_RETX_L]  = (uint8_t)retx;  tx[PN_RETX_H]  = (uint8_t)(retx >> 8);
  tx[PN_HWM_SCAN]  = hwm(hScan);
  tx[PN_HWM_SPI]   = hwm(hSpi);
  tx[PN_HWM_ALARM] = hwm(hAlarm);
  tx[PN_FREE_L] = (uint8_t)gFreeRamAtStart; tx[PN_FREE_H] = (uint8_t)(gFreeRamAtStart >> 8);
  tx[PN_QDROP] = gQueueDrops;
  tx[PN_SHORT] = gShortFrames;
  putCrc(tx);
}

static uint8_t gRx[FRAME_LEN], gTx[FRAME_LEN];

static void TaskSpi(void *) {
  for (;;) {
    xSemaphoreTake(gFrameSem, portMAX_DELAY);
    taskENTER_CRITICAL();
    for (uint8_t k = 0; k < FRAME_LEN; k++) gRx[k] = spiRxReady[k];
    taskEXIT_CRITICAL();

    processStatus(gRx);
    buildPanel(gTx);

    uint8_t loaded = 0;
    taskENTER_CRITICAL();
    if (PINB & _BV(PB2)) {
      for (uint8_t k = 0; k < FRAME_LEN; k++) spiTxActive[k] = gTx[k];
      spiTxNextValid = 0;
      SPDR = spiTxActive[0];
      loaded = 1;
    }
    taskEXIT_CRITICAL();
    if (!loaded) {
      spiTxNextValid = 0;
      for (uint8_t k = 0; k < FRAME_LEN; k++) spiTxNext[k] = gTx[k];
      spiTxNextValid = 1;
    }
  }
}

static const uint8_t BTN_PIN[5] = { PIN_BTN_ARM, PIN_BTN_ALIGN, PIN_BTN_AUTO, PIN_BTN_RTB, PIN_BTN_PAGE };
static const uint8_t BTN_EVT[5] = { EVT_ARM, EVT_ALIGN, EVT_AUTO, EVT_RTB, EVT_PAGE };

static void TaskScan(void *) {
  uint8_t lastRaw = 0, stable = 0;
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    uint8_t raw = 0;
    for (uint8_t i = 0; i < 5; i++)
      if (digitalRead(BTN_PIN[i]) == LOW) raw |= (uint8_t)(1 << i);

    uint8_t changed = (uint8_t)((raw ^ stable) & ~(raw ^ lastRaw));
    if (changed) {
      uint8_t pressed = changed & raw;
      stable ^= changed;
      for (uint8_t i = 0; i < 5; i++) {
        if (!(pressed & (1 << i))) continue;
        uint8_t id = BTN_EVT[i];
        if (gLinkLost || xQueueSend(gEvtQueue, &id, 0) != pdPASS) gQueueDrops++;
      }
    }
    lastRaw = raw;
    gBtnStable = stable;
    xTaskDelayUntil(&wake, 1);
  }
}

static char gLine[2][16];
static char gShown[2][16];
static PanelState gSnap;

static void putP(char *dst, uint8_t pos, const char *pgm, uint8_t n) {
  for (uint8_t i = 0; i < n && (uint8_t)(pos + i) < 16; i++) dst[pos + i] = (char)pgm_read_byte(pgm + i);
}

static void TaskAlarm(void *) {
  uint8_t cnt = 0;
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    xSemaphoreTake(gStateMutex, portMAX_DELAY);
    gSnap = gState;
    xSemaphoreGive(gStateMutex);
    uint8_t lost  = SHOW_LINK_LOST ? gLinkLost : 0;
    uint8_t blink = (cnt & 0x08) ? 1 : 0;

    uint8_t g = 0, y = 0, r = 0;
    if (lost) {
      r = blink;
    } else {
      if (gSnap.auth == AUTH_ACTIVE) g = 1;
      else if (gSnap.auth == AUTH_READY) g = blink;
      if (gSnap.alert == ALERT_CAUTION || gSnap.therm == THERM_WARNING) y = 1;
      else if (gSnap.evtPending) y = blink;
      if (gSnap.alert == ALERT_WARNING || gSnap.therm == THERM_LIMIT || gSnap.auth == AUTH_INHIBIT) r = 1;
    }
    digitalWrite(PIN_LED_GREEN, g);
    digitalWrite(PIN_LED_YELLOW, y);
    digitalWrite(PIN_LED_RED, r);

    if ((cnt % 10) == 0) {
      memset(gLine, ' ', sizeof(gLine));
      if (lost) {

        memcpy(gLine[0], "NO LINK", 7);
        uint8_t b = gBtnStable;
        for (uint8_t i = 0; i < 5; i++) gLine[0][11 + i] = (b & (1 << i)) ? (char)pgm_read_byte(&BTN_C[i]) : '-';
        memcpy(gLine[1], "!! LINK LOST !! ", 16);
      } else {

        putP(gLine[0], 0, AUTH_N[gSnap.auth < 4 ? gSnap.auth : 0], 4);
        putP(gLine[0], 5, PHASE_N[gSnap.phase < 8 ? gSnap.phase : 0], 4);
        gLine[0][12] = 'P'; gLine[0][13] = 'G'; gLine[0][14] = (char)('0' + gSnap.page % 10);

        uint8_t showEvt = gSnap.lastEvtId != 0 &&
                          (TickType_t)(xTaskGetTickCount() - gSnap.lastEvtTick) < pdMS_TO_TICKS(EVT_SHOW_MS);
        if (gSnap.evtPending) {
          memcpy(gLine[1], "EVT:      SEND..", 16);
          putP(gLine[1], 4, EVT_N[gSnap.pendId < 6 ? gSnap.pendId : 0], 5);
        } else if (showEvt) {
          memcpy(gLine[1], "EVT:", 4);
          putP(gLine[1], 4, EVT_N[gSnap.lastEvtId < 6 ? gSnap.lastEvtId : 0], 5);
          memcpy(&gLine[1][10], gSnap.lastEvtResult == 1 ? "OK    " : (gSnap.lastEvtResult == 2 ? "REJECT" : "ACK   "), 6);
        } else {
          memcpy(gLine[1], "AL:      TH:    ", 16);
          putP(gLine[1], 3,  ALERT_N[gSnap.alert < 3 ? gSnap.alert : 0], 4);
          putP(gLine[1], 12, THERM_N[gSnap.therm < 5 ? gSnap.therm : 4], 4);
        }
      }
      for (uint8_t row = 0; row < 2; row++)
        for (uint8_t col = 0; col < 16; col++)
          if (gShown[row][col] != gLine[row][col]) {
            lcdGoto(col, row);
            lcdChar(gLine[row][col]);
            gShown[row][col] = gLine[row][col];
          }
    }
#if SERIAL_DEBUG

    if ((cnt & 31) == 0) {
      static uint16_t prevOk = 0;
      uint16_t rate = (uint16_t)(gSnap.rxOk - prevOk);
      prevOk = gSnap.rxOk;
      serP(gLinkLost ? (gSnap.rxOk ? PSTR("LINK DOWN ") : PSTR("NO FRAME  ")) : PSTR("LINK OK   "));
      serP(PSTR("rx=")); serU(gSnap.rxOk);
      serP(PSTR(" (+")); serU(rate); serP(PSTR("/s) err=")); serU(gSnap.rxErr);
      serP(PSTR(" retx=")); serU(gSnap.retx);
      serP(PSTR(" | ")); serPn(AUTH_N[gSnap.auth < 4 ? gSnap.auth : 0], 4);
      serCh(' ');       serPn(PHASE_N[gSnap.phase < 8 ? gSnap.phase : 0], 4);
      serP(PSTR(" PG")); serU(gSnap.page);
      serP(PSTR(" | AL:")); serPn(ALERT_N[gSnap.alert < 3 ? gSnap.alert : 0], 4);
      serP(PSTR(" TH:"));   serPn(THERM_N[gSnap.therm < 5 ? gSnap.therm : 4], 4);
      serP(PSTR(" | btn="));
      uint8_t b = gBtnStable;
      for (uint8_t i = 0; i < 5; i++) serCh((b & (1 << i)) ? (char)pgm_read_byte(&BTN_C[i]) : '-');
      if (gSnap.evtPending) {
        serP(PSTR(" | evt=")); serPn(EVT_N[gSnap.pendId < 6 ? gSnap.pendId : 0], 5); serP(PSTR(" SEND"));
      } else if (gSnap.lastEvtId != 0) {
        serP(PSTR(" | last=")); serPn(EVT_N[gSnap.lastEvtId < 6 ? gSnap.lastEvtId : 0], 5);
        serP(gSnap.lastEvtResult == 1 ? PSTR(" OK") : (gSnap.lastEvtResult == 2 ? PSTR(" REJECT") : PSTR(" ACK")));
      }
      serP(PSTR("\r\n"));
    }
#endif
    cnt++;
    xTaskDelayUntil(&wake, 2);
  }
}

static void fatalBlink(void) {
  cli();
  for (;;) {
    digitalWrite(PIN_LED_RED, HIGH); digitalWrite(PIN_LED_YELLOW, LOW);  _delay_ms(100);
    digitalWrite(PIN_LED_RED, LOW);  digitalWrite(PIN_LED_YELLOW, HIGH); _delay_ms(100);
  }
}
void vApplicationMallocFailedHook(void) { fatalBlink(); }
void vApplicationStackOverflowHook(TaskHandle_t, char *) { fatalBlink(); }

extern char *__brkval;
extern char __heap_start;

void setup() {
  for (uint8_t i = 0; i < 5; i++) pinMode(BTN_PIN[i], INPUT_PULLUP);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);

  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_YELLOW, HIGH); digitalWrite(PIN_LED_RED, HIGH);
  _delay_ms(300);
  digitalWrite(PIN_LED_GREEN, LOW);  digitalWrite(PIN_LED_YELLOW, LOW);  digitalWrite(PIN_LED_RED, LOW);

#if SERIAL_DEBUG
  serInit();
  serP(PSTR("\r\n[AERIS PIU] boot. 1 line/s: link rx(+frames/s) err retx | auth phase page | alert therm | buttons | event\r\n"));
#endif
  lcdInit();
  lcdGoto(0, 0); lcdPrintP(PSTR("AERIS PIU"));
  lcdGoto(0, 1); lcdPrintP(PSTR("booting..."));
  memset(gShown, 0, sizeof(gShown));

  memset(&gState, 0, sizeof(gState));
  gState.auth  = AUTH_STANDBY;
  gState.therm = THERM_UNKNOWN;

  gStateMutex = xSemaphoreCreateMutex();
  gEvtQueue   = xQueueCreate(4, sizeof(uint8_t));
  gFrameSem   = xSemaphoreCreateBinary();
  gLinkTimer  = xTimerCreate("lnk", pdMS_TO_TICKS(LINK_TIMEOUT_MS), pdFALSE, NULL, linkTimerCb);

  xTaskCreate(TaskSpi,   "spi",   144, NULL, 3, &hSpi);
  xTaskCreate(TaskScan,  "scan",  112, NULL, 2, &hScan);
  xTaskCreate(TaskAlarm, "alarm", 144, NULL, 1, &hAlarm);

  memset((void *)spiTxActive, 0, FRAME_LEN);
  spiTxActive[PN_SYNC] = SYNC_BYTE; spiTxActive[PN_TYPE] = TYPE_PANEL; spiTxActive[PN_LINK] = 1;
  {
    uint8_t tmp[FRAME_LEN];
    for (uint8_t k = 0; k < FRAME_LEN; k++) tmp[k] = spiTxActive[k];
    putCrc(tmp);
    spiTxActive[CRC_OFS] = tmp[CRC_OFS]; spiTxActive[CRC_OFS + 1] = tmp[CRC_OFS + 1];
  }
  spiSlaveInit();

  char top;
  gFreeRamAtStart = (uint16_t)(&top - (__brkval ? __brkval : &__heap_start));

}

void loop() {

}
