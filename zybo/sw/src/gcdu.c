/* AERIS GCDU - PFD renderer, UDP frame sender and demo data.
 * (Comments are ASCII only on purpose: tools/make_gcdu_font.py collects every
 *  non-ASCII character of this file, so only the UI strings may contain them.)
 */
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "xil_printf.h"
#include "xtime_l.h"
#include "lwip/sockets.h"
#include "gcdu.h"
#include "n2_state.h"
#include "hdmi.h"
#include "gcdu_font.h"

#define NL "\015\012"

/* ------------------------------------------------------------------ */
/* configuration                                                       */
/* ------------------------------------------------------------------ */
#define GCDU_DST_IP    "192.168.50.1"
#define GCDU_DST_PORT  5007
#define GCDU_CHUNK     1400          /* payload bytes per UDP packet */
#define GCDU_PERIOD_MS 100           /* 10 Hz */
#define GCDU_RING      128           /* packet buffers in flight */
#define GCDU_PKT_STRIDE 1472         /* 16 + 1400 rounded up (multiple of 32) */
#define GCDU_PACE_US   40            /* gap between UDP packets (keeps the EMAC TX ring from overflowing) */

/* ------------------------------------------------------------------ */
/* frame buffer + clipping                                             */
/* ------------------------------------------------------------------ */
uint16_t gcdu_fb[GCDU_WIDTH * GCDU_HEIGHT] __attribute__((aligned(64)));

static int cx0, cy0, cx1, cy1;       /* clip rectangle [x0,x1) x [y0,y1) */

#define RGB(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

static void set_clip(int x0, int y0, int x1, int y1)
{
    cx0 = x0 < 0 ? 0 : x0;
    cy0 = y0 < 0 ? 0 : y0;
    cx1 = x1 > GCDU_WIDTH ? GCDU_WIDTH : x1;
    cy1 = y1 > GCDU_HEIGHT ? GCDU_HEIGHT : y1;
}

static void clip_all(void) { set_clip(0, 0, GCDU_WIDTH, GCDU_HEIGHT); }

static inline void put_px(int x, int y, uint16_t c)
{
    if (x >= cx0 && x < cx1 && y >= cy0 && y < cy1)
        gcdu_fb[y * GCDU_WIDTH + x] = c;
}

static void fill_rect(int x, int y, int w, int h, uint16_t c)
{
    int x1 = x + w, y1 = y + h;
    if (x < cx0) x = cx0;
    if (y < cy0) y = cy0;
    if (x1 > cx1) x1 = cx1;
    if (y1 > cy1) y1 = cy1;
    for (int j = y; j < y1; j++) {
        uint16_t *p = &gcdu_fb[j * GCDU_WIDTH + x];
        for (int i = x; i < x1; i++) *p++ = c;
    }
}

static void rect_border(int x, int y, int w, int h, uint16_t c, int t)
{
    fill_rect(x, y, w, t, c);
    fill_rect(x, y + h - t, w, t, c);
    fill_rect(x, y, t, h, c);
    fill_rect(x + w - t, y, t, h, c);
}

static void hline(int x0, int x1, int y, uint16_t c) { fill_rect(x0, y, x1 - x0 + 1, 1, c); }

static void line(int x0, int y0, int x1, int y1, uint16_t c, int th)
{
    int dx = x1 > x0 ? x1 - x0 : x0 - x1;
    int dy = y1 > y0 ? y1 - y0 : y0 - y1;
    int sx = x0 < x1 ? 1 : -1;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx - dy;
    int steep = dy > dx;
    for (;;) {
        for (int k = -(th / 2); k < th - th / 2; k++) {
            if (steep) put_px(x0 + k, y0, c);
            else       put_px(x0, y0 + k, c);
        }
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 <  dx) { err += dx; y0 += sy; }
    }
}

static void disc(int cx, int cy, int r, uint16_t c)
{
    for (int y = -r; y <= r; y++)
        for (int x = -r; x <= r; x++)
            if (x * x + y * y <= r * r) put_px(cx + x, cy + y, c);
}

/* filled triangle (bounding box + edge functions) */
static void tri_fill(int ax, int ay, int bx, int by, int cx, int cy, uint16_t c)
{
    int minx = ax < bx ? (ax < cx ? ax : cx) : (bx < cx ? bx : cx);
    int maxx = ax > bx ? (ax > cx ? ax : cx) : (bx > cx ? bx : cx);
    int miny = ay < by ? (ay < cy ? ay : cy) : (by < cy ? by : cy);
    int maxy = ay > by ? (ay > cy ? ay : cy) : (by > cy ? by : cy);
    for (int y = miny; y <= maxy; y++) {
        for (int x = minx; x <= maxx; x++) {
            int w0 = (bx - ax) * (y - ay) - (by - ay) * (x - ax);
            int w1 = (cx - bx) * (y - by) - (cy - by) * (x - bx);
            int w2 = (ax - cx) * (y - cy) - (ay - cy) * (x - cx);
            if ((w0 >= 0 && w1 >= 0 && w2 >= 0) || (w0 <= 0 && w1 <= 0 && w2 <= 0))
                put_px(x, y, c);
        }
    }
}

/* ------------------------------------------------------------------ */
/* small math (no libm): degrees in, float out                         */
/* ------------------------------------------------------------------ */
static float fsin(float d)
{
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    float x = d * 0.017453292f;
    if (x > 1.5707963f) x = 3.1415927f - x;
    else if (x < -1.5707963f) x = -3.1415927f - x;
    float x2 = x * x;
    return x * (1.0f - x2 * (1.0f / 6.0f - x2 * (1.0f / 120.0f - x2 * (1.0f / 5040.0f - x2 / 362880.0f))));
}
static float fcos(float d) { return fsin(d + 90.0f); }

/* ------------------------------------------------------------------ */
/* text                                                                */
/* ------------------------------------------------------------------ */
static uint16_t blend565(uint16_t bg, uint16_t fg, unsigned a)
{
    unsigned br = (bg >> 11) & 31, bgc = (bg >> 5) & 63, bb = bg & 31;
    unsigned fr = (fg >> 11) & 31, fgc = (fg >> 5) & 63, fb = fg & 31;
    unsigned r = (fr * a + br * (255 - a)) / 255;
    unsigned g = (fgc * a + bgc * (255 - a)) / 255;
    unsigned b = (fb * a + bb * (255 - a)) / 255;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

static uint32_t utf8_next(const char **ps)
{
    const uint8_t *p = (const uint8_t *)*ps;
    uint32_t c = *p++;
    if (c < 0x80) {
    } else if ((c & 0xE0) == 0xC0 && p[0]) {
        c = ((c & 0x1F) << 6) | (p[0] & 0x3F); p += 1;
    } else if ((c & 0xF0) == 0xE0 && p[0] && p[1]) {
        c = ((c & 0x0F) << 12) | ((p[0] & 0x3F) << 6) | (p[1] & 0x3F); p += 2;
    } else {
        c = '?';
    }
    *ps = (const char *)p;
    return c;
}

static const gfont_glyph_t *find_glyph(const gfont_t *f, uint32_t cp)
{
    int lo = 0, hi = (int)f->n - 1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if (f->g[mid].cp == cp) return &f->g[mid];
        if (f->g[mid].cp < cp) lo = mid + 1; else hi = mid - 1;
    }
    return 0;
}

static int text_width(const gfont_t *f, const char *s)
{
    int w = 0;
    while (*s) {
        const gfont_glyph_t *g = find_glyph(f, utf8_next(&s));
        if (g) w += g->adv;
    }
    return w;
}

static void text(const gfont_t *f, int x, int y, const char *s, uint16_t col)
{
    while (*s) {
        const gfont_glyph_t *g = find_glyph(f, utf8_next(&s));
        if (!g) continue;
        const uint8_t *bm = f->bits + g->off;
        for (int j = 0; j < g->h; j++) {
            int py = y + g->yo + j;
            if (py < cy0 || py >= cy1) continue;
            for (int i = 0; i < g->w; i++) {
                int pxx = x + g->xo + i;
                if (pxx < cx0 || pxx >= cx1) continue;
                unsigned a = bm[j * g->w + i];
                if (!a) continue;
                uint16_t *d = &gcdu_fb[py * GCDU_WIDTH + pxx];
                *d = (a == 255) ? col : blend565(*d, col, a);
            }
        }
        x += g->adv;
    }
}

static void text_r(const gfont_t *f, int xr, int y, const char *s, uint16_t col)
{
    text(f, xr - text_width(f, s), y, s, col);
}

static void text_c(const gfont_t *f, int xc, int y, const char *s, uint16_t col)
{
    text(f, xc - text_width(f, s) / 2, y, s, col);
}

/* pseudo bold: draw twice with 1 px offset */
static void text_b(const gfont_t *f, int x, int y, const char *s, uint16_t col)
{
    text(f, x, y, s, col);
    text(f, x + 1, y, s, col);
}

/* integer to text, returns the length */
static int itoa_s(char *d, int v)
{
    char t[12];
    int n = 0, len = 0;
    unsigned u;
    if (v < 0) { d[len++] = '-'; u = (unsigned)(-v); } else u = (unsigned)v;
    do { t[n++] = (char)('0' + u % 10); u /= 10; } while (u);
    while (n) d[len++] = t[--n];
    d[len] = 0;
    return len;
}

static void cat_int(char *d, int v) { itoa_s(d + strlen(d), v); }

/* ------------------------------------------------------------------ */
/* colors                                                              */
/* ------------------------------------------------------------------ */
#define C_BG      RGB(0x0b, 0x0e, 0x14)
#define C_PANEL   RGB(0x1c, 0x24, 0x33)
#define C_EDGE    RGB(0x3a, 0x45, 0x57)
#define C_WHITE   RGB(0xf2, 0xf4, 0xf8)
#define C_GRAY    RGB(0xa8, 0xb0, 0xbd)
#define C_DGRAY   RGB(0x55, 0x5e, 0x6c)
#define C_GREEN   RGB(0x8f, 0xdc, 0x9a)
#define C_GREENBG RGB(0x16, 0x2a, 0x1e)
#define C_GREENED RGB(0x3c, 0x7a, 0x45)
#define C_YELLOW  RGB(0xf2, 0xd8, 0x6c)
#define C_RED     RGB(0xe5, 0x73, 0x73)
#define C_REDBG   RGB(0x6b, 0x2f, 0x31)
#define C_CYAN    RGB(0x6a, 0xb7, 0xe8)
#define C_LAV     RGB(0xb9, 0xa0, 0xf0)
#define C_SKY     RGB(0x5b, 0x7f, 0xbf)
#define C_GROUND  RGB(0x8a, 0x64, 0x46)
#define C_BLACK   RGB(0x00, 0x00, 0x00)
#define C_BROWNBG RGB(0x2e, 0x27, 0x1b)
#define C_BROWNED RGB(0x9c, 0x7a, 0x2b)

/* layout (800x600) */
#define ATT_X 114
#define ATT_Y 93
#define ATT_W 388
#define ATT_H 282
#define PITCH_PPD 6.6f

/* ------------------------------------------------------------------ */
/* PFD pieces                                                          */
/* ------------------------------------------------------------------ */
static void draw_attitude(const gcdu_state_t *s)
{
    const int cx = ATT_X + ATT_W / 2, cy = ATT_Y + ATT_H / 2;
    float roll = s->roll_x10 / 10.0f;
    float pitch = s->pitch_x10 / 10.0f;
    float sr = fsin(roll), cr = fcos(roll);
    /* horizon center H = C + down * (pitch * ppd), down = (sr, cr) */
    float hx = cx + sr * pitch * PITCH_PPD;
    float hy = cy + cr * pitch * PITCH_PPD;

    set_clip(ATT_X, ATT_Y, ATT_X + ATT_W, ATT_Y + ATT_H);
    fill_rect(ATT_X, ATT_Y, ATT_W, ATT_H, C_SKY);
    /* ground = points with (x-hx)*sr + (y-hy)*cr > 0 */
    for (int y = ATT_Y; y < ATT_Y + ATT_H; y++) {
        float k = (y - hy) * cr;
        int xs;
        if (sr > -0.0001f && sr < 0.0001f) {
            if (k > 0) fill_rect(ATT_X, y, ATT_W, 1, C_GROUND);
            continue;
        }
        float xb = hx - k / sr;                 /* boundary x on this row */
        if (sr > 0) {
            xs = (int)xb; if (xb > 0 && xb != (float)xs) xs++;
            fill_rect(xs, y, ATT_X + ATT_W - xs, 1, C_GROUND);
        } else {
            xs = (int)xb;
            if (xs > ATT_X) fill_rect(ATT_X, y, xs - ATT_X, 1, C_GROUND);
        }
    }
    /* horizon line */
    float dxv = cr, dyv = -sr;                  /* along the horizon */
    line((int)(hx - dxv * 500), (int)(hy - dyv * 500), (int)(hx + dxv * 500), (int)(hy + dyv * 500), C_WHITE, 2);
    /* pitch ladder (every 5 deg) */
    for (int a = -20; a <= 20; a += 5) {
        if (a == 0) continue;
        float d = (pitch - a) * PITCH_PPD;
        float px0 = cx + sr * d, py0 = cy + cr * d;
        float half = 32.0f;
        line((int)(px0 - dxv * half), (int)(py0 - dyv * half), (int)(px0 + dxv * half), (int)(py0 + dyv * half), C_WHITE, 2);
    }
    /* roll arc + fixed pointer */
    {
        const float R = 165.0f;
        const int acy = ATT_Y + 10 + (int)R;
        int px_prev = 0, py_prev = 0;
        for (int t = -35; t <= 35; t += 1) {
            int xx = (int)(cx + R * fsin((float)t));
            int yy = (int)(acy - R * fcos((float)t));
            if (t > -35) line(px_prev, py_prev, xx, yy, C_WHITE, 1);
            px_prev = xx; py_prev = yy;
        }
        int ty = ATT_Y + 12;
        tri_fill(cx - 7, ty, cx + 7, ty, cx, ty + 12, C_WHITE);
    }
    /* aircraft symbol (fixed) */
    line(cx - 80, cy - 3, cx - 22, cy - 3, C_YELLOW, 3);
    line(cx + 22, cy - 3, cx + 80, cy - 3, C_YELLOW, 3);
    line(cx - 22, cy - 3, cx - 22, cy + 7, C_YELLOW, 3);
    line(cx + 22, cy - 3, cx + 22, cy + 7, C_YELLOW, 3);
    disc(cx, cy - 3, 4, C_YELLOW);
    clip_all();
}

/* vertical tape: speed (ticks on the right) or altitude (ticks on the left) */
static void draw_vtape(int bx, int by, int bw, int bh, int val, int step, float ppu,
                       int ticks_on_right, const char *unit)
{
    const gfont_t *fm = &gfont_m;
    int cyc = by + bh / 2;
    fill_rect(bx, by, bw, bh, C_PANEL);
    rect_border(bx, by, bw, bh, C_EDGE, 1);
    set_clip(bx + 1, by + 1, bx + bw - 1, by + bh - 1);
    int span = (int)((bh / 2) / ppu) + step;
    int v0 = ((val - span) / step) * step;
    for (int v = v0; v <= val + span; v += step) {
        if (v < 0) continue;
        float dy = (v - val) * ppu;
        int y = cyc - (int)(dy + (dy >= 0 ? 0.5f : -0.5f));
        if (y > cyc - 32 && y < cyc + 32) continue;       /* hidden behind the value box */
        char b[12];
        itoa_s(b, v);
        int ty = y - fm->line / 2;
        int label_ok = (ty >= by + 2) && (ty + fm->line <= by + bh - 2);
        if (ticks_on_right) {
            hline(bx + bw - 30, bx + bw - 4, y, C_WHITE);
            if (label_ok) text_r(fm, bx + bw - 38, ty, b, C_WHITE);
        } else {
            hline(bx + 3, bx + 24, y, C_WHITE);
            if (label_ok) text_r(fm, bx + bw - 9, ty, b, C_WHITE);
        }
    }
    clip_all();
    /* value box */
    char b[12];
    itoa_s(b, val);
    fill_rect(bx + 3, cyc - 21, bw - 6, 42, C_BLACK);
    rect_border(bx + 3, cyc - 21, bw - 6, 42, C_WHITE, 2);
    text_c(&gfont_l, bx + bw / 2, cyc - gfont_l.line / 2, b, C_WHITE);
    text_c(&gfont_s, bx + bw / 2, by + bh + 7, unit, C_GRAY);
}

/* fixed V-speed markers on the speed tape (letters in small boxes at the right edge) */
static void draw_vspeeds(int bx, int by, int bw, int bh, int val, float ppu)
{
    static const struct { int v; const char *l; uint16_t c; } vs[6] = {
        { 55, "R", RGB(0xf2, 0xd8, 0x6c) },   /* Vr  */
        { 62, "X", RGB(0x6a, 0xb7, 0xe8) },   /* Vx  */
        { 65, "F", RGB(0xe5, 0x73, 0x73) },   /* FIN */
        { 68, "G", RGB(0xb9, 0xa0, 0xf0) },   /* Vg  */
        { 74, "Y", RGB(0x8f, 0xdc, 0x9a) },   /* Vy  */
        { 82, "P", RGB(0xf0, 0xa0, 0x50) },   /* PAT */
    };
    int cyc = by + bh / 2;
    set_clip(bx + 1, by + 1, bx + bw - 1, by + bh - 1);
    for (int i = 0; i < 6; i++) {
        float dy = (vs[i].v - val) * ppu;
        int y = cyc - (int)(dy + (dy >= 0 ? 0.5f : -0.5f));
        if (y < by + 9 || y > by + bh - 9) continue;
        if (y > cyc - 28 && y < cyc + 28) continue;       /* behind the value box */
        int x = bx + bw - ((i & 1) ? 17 : 31);            /* two columns so close speeds do not overlap */
        fill_rect(x, y - 7, 14, 14, vs[i].c);
        rect_border(x, y - 7, 14, 14, C_BLACK, 1);
        text_c(&gfont_s, x + 7, y - gfont_s.line / 2, vs[i].l, C_BLACK);
    }
    clip_all();
}

/* flap position gauge, 0..30 deg, lower left corner of the attitude window */
static void draw_flaps(const gcdu_state_t *s)
{
    int x = ATT_X + 6, y = ATT_Y + ATT_H - 108, w = 58, h = 102;
    fill_rect(x, y, w, h, C_PANEL);
    rect_border(x, y, w, h, C_EDGE, 1);
    text_c(&gfont_s, x + w / 2, y + 3, "FLAPS", C_GRAY);
    int ty0 = y + 24, ty1 = y + 62;                         /* track: 0 deg at top, 30 deg at bottom */
    int tx = x + 18;
    fill_rect(tx - 2, ty0, 5, ty1 - ty0 + 1, C_BLACK);
    rect_border(tx - 3, ty0 - 1, 7, ty1 - ty0 + 3, C_DGRAY, 1);
    int d = s->flap_deg; if (d > 30) d = 30;
    for (int t = 0; t <= 30; t += 10) {                      /* 0 / 10 / 20 / 30 */
        int yy = ty0 + t * (ty1 - ty0) / 30;
        hline(tx + 5, tx + 10, yy, C_GRAY);
    }
    text(&gfont_s, tx + 13, ty0 - 7, "0", C_GRAY);
    text(&gfont_s, tx + 13, ty1 - 7, "30", C_GRAY);
    int my = ty0 + d * (ty1 - ty0) / 30;                     /* current position marker */
    fill_rect(tx - 9, my - 3, 19, 7, C_WHITE);
    rect_border(tx - 9, my - 3, 19, 7, C_BLACK, 1);
    char b[8]; b[0] = 0; cat_int(b, d);
    strcat(b, "°");
    text_c(&gfont_m, x + w / 2, y + h - gfont_m.line - 3, b, C_WHITE);
}

static void draw_heading(const gcdu_state_t *s)
{
    const int x = 12, y = 415, w = 600, h = 100;
    const int cxh = x + w / 2;
    const float ppd = 8.7f;
    fill_rect(x, y, w, h, C_PANEL);
    rect_border(x, y, w, h, C_EDGE, 1);
    text(&gfont_s, 22, y + 5, "진방위", C_GRAY);
    /* tape */
    set_clip(x + 2, y + 24, x + w - 2, y + 66);
    hline(x + 15, x + w - 15, y + 52, C_WHITE);
    int hdg = ((s->hdg_deg % 360) + 360) % 360;
    int v0 = ((hdg - 40) / 10) * 10 - 10;
    for (int v = v0; v <= hdg + 50; v += 10) {
        int xx = cxh + (int)((v - hdg) * ppd + ((v - hdg) >= 0 ? 0.5f : -0.5f));
        char b[8];
        int vv = ((v % 360) + 360) % 360;
        b[0] = (char)('0' + vv / 100);
        b[1] = (char)('0' + (vv / 10) % 10);
        b[2] = (char)('0' + vv % 10);
        b[3] = 0;
        line(xx, y + 46, xx, y + 57, C_WHITE, 1);
        if (xx > cxh - 54 && xx < cxh + 54) continue;
        if (xx < x + 26 || xx > x + w - 26) continue;
        text_c(&gfont_m, xx, y + 20, b, C_WHITE);
    }
    clip_all();
    /* value box + pointer */
    {
        char b[12];
        b[0] = (char)('0' + hdg / 100);
        b[1] = (char)('0' + (hdg / 10) % 10);
        b[2] = (char)('0' + hdg % 10);
        b[3] = 0;
        strcat(b, "°");
        fill_rect(cxh - 38, y + 24, 76, 32, C_BLACK);
        rect_border(cxh - 38, y + 24, 76, 32, C_WHITE, 2);
        text_c(&gfont_m, cxh, y + 28, b, C_WHITE);
        tri_fill(cxh - 8, y + 70, cxh + 8, y + 70, cxh, y + 58, C_YELLOW);
    }
    /* bottom texts */
    {
        char b[40];
        strcpy(b, "VS ");
        cat_int(b, s->vs_fpm);
        strcat(b, " ft/min");
        text_r(&gfont_s, x + w - 10, y + 5, b, C_CYAN);

        strcpy(b, "GS ");
        cat_int(b, s->gs_kt);
        strcat(b, " kt");
        text(&gfont_s, 22, y + 75, b, C_GRAY);

        strcpy(b, "목표 고도 ");
        cat_int(b, s->tgt_alt_ft);
        strcat(b, " ft");
        text_r(&gfont_s, x + w - 10, y + 75, b, C_LAV);
    }
}

static void draw_invalid(int x, int y, int w, int h)
{
    fill_rect(x, y, w, h, C_PANEL);
    rect_border(x, y, w, h, C_EDGE, 1);
    text_c(&gfont_l, x + w / 2, y + h / 2 - 14, "---", C_GRAY);
}

static void draw_status_panel(const gcdu_state_t *s)
{
    const int x = 622, y = 94, w = 166, h = 315;
    const int xl = x + 10, xr = x + w - 8;
    char b[40];
    fill_rect(x, y, w, h, C_PANEL);
    rect_border(x, y, w, h, C_EDGE, 1);
    text_b(&gfont_m, xl, y + 6, "시스템 상태", C_WHITE);

    text(&gfont_s, xl, y + 38, "엔진 RPM", C_GRAY);
    b[0] = 0; if (s->inst_invalid) strcpy(b, "---"); else cat_int(b, s->rpm);
    text_r(&gfont_l, xr, y + 54, b, s->inst_invalid ? C_GRAY : C_GREEN);

    text(&gfont_s, xl, y + 92, "장치 온도", C_GRAY);
    if (s->temp_na) {
        strcpy(b, "--.- C");
    } else {
        int t = s->temp_x10;
        int neg = t < 0;
        if (neg) t = -t;
        b[0] = 0;
        if (neg) strcat(b, "-");
        cat_int(b, t / 10);
        strcat(b, ".");
        cat_int(b, t % 10);
        strcat(b, "°C");
    }
    text_r(&gfont_l, xr, y + 108, b, C_YELLOW);
    {   /* temperature bar: 0..55 degC */
        int bx = xl, by = y + 140, bw = w - 20;
        int fillw = s->temp_na ? 0 : (s->temp_x10 * bw) / 550;
        if (fillw < 0) fillw = 0;
        if (fillw > bw) fillw = bw;
        fill_rect(bx, by, bw, 7, C_DGRAY);
        fill_rect(bx, by, fillw, 7, C_YELLOW);
    }

    text(&gfont_s, xl, y + 168, "냉각계통", C_GRAY);
    if (s->fan_fault)          text_b(&gfont_m, xl, y + 182, "팬 고장", C_RED);
    else if (s->cooling_fault) text_b(&gfont_m, xl, y + 182, "고장", C_RED);
    else if (s->therm_sev == 2) text_b(&gfont_m, xl, y + 182, "경고", C_YELLOW);
    else                       text_b(&gfont_m, xl, y + 182, "정상", C_GREEN);

    if (s->comm_ok) text_b(&gfont_m, xl, y + 280, "통신 정상", C_GREEN);
    else            text_b(&gfont_m, xl, y + 280, "통신 끊김", C_RED);
}

void gcdu_render(const gcdu_state_t *s)
{
    clip_all();
    fill_rect(0, 0, GCDU_WIDTH, GCDU_HEIGHT, C_BG);

    /* top bar */
    fill_rect(12, 8, 776, 31, C_PANEL);
    rect_border(12, 8, 776, 31, C_EDGE, 1);
    text_b(&gfont_m, 22, 14, "AERIS PFD", C_WHITE);
    text_c(&gfont_m, 396, 14, s->gps_ok ? "GPS 유효" : "GPS 없음", s->gps_ok ? C_GREEN : C_RED);
    text_r(&gfont_m, 778, 14, s->hil_active ? "HIL 세션 활성" : "HIL 세션 없음", C_GRAY);

    /* mode bar */
    fill_rect(12, 45, 776, 37, C_GREENBG);
    rect_border(12, 45, 776, 37, C_GREENED, 1);
    if (s->ap_text)    text_b(&gfont_m, 22, 54, s->ap_text, C_GREEN);
    if (s->lat_mode)   text(&gfont_m, 300, 54, s->lat_mode, C_GREEN);
    if (s->vert_mode)  text(&gfont_m, 459, 54, s->vert_mode, C_GREEN);
    if (s->extra_mode) text_r(&gfont_m, 778, 54, s->extra_mode, C_YELLOW);

    /* tapes + attitude */
    if (s->inst_invalid) {
        draw_invalid(12, 94, 92, 282);
        draw_invalid(104, 94, 409, 282);
        draw_invalid(513, 94, 99, 282);
    } else {
        draw_vtape(12, 94, 92, 282, s->ias_kt, 10, 4.1f, 1, "IAS kt");
        draw_vspeeds(12, 94, 92, 282, s->ias_kt, 4.1f);
        draw_attitude(s);
        draw_flaps(s);
        draw_vtape(513, 94, 99, 282, s->alt_ft, 100, 0.41f, 0, "ALT ft");
    }

    draw_status_panel(s);
    if (s->inst_invalid) draw_invalid(12, 415, 600, 100); else draw_heading(s);

    /* destination box */
    fill_rect(622, 415, 166, 100, C_BROWNBG);
    rect_border(622, 415, 166, 100, C_BROWNED, 2);
    text(&gfont_s, 634, 423, "목적지", C_YELLOW);
    if (s->dest_name) text_b(&gfont_m, 634, 446, s->dest_name, C_WHITE);
    if (s->dest_sub)  text(&gfont_s, 634, 478, s->dest_sub, C_YELLOW);

    /* alert banner */
    if (s->alert_main) {
        fill_rect(12, 526, 776, 60, C_REDBG);
        text_c(&gfont_m, 400, 533, s->alert_main, C_WHITE);
        if (s->alert_sub) text_c(&gfont_s, 400, 562, s->alert_sub, RGB(0xe8, 0xc8, 0xc8));
    } else {
        fill_rect(12, 526, 776, 60, C_PANEL);
        rect_border(12, 526, 776, 60, C_EDGE, 1);
        text_c(&gfont_s, 400, 548, "경고 없음", C_GRAY);
    }
}

/* ------------------------------------------------------------------ */
/* state: demo generator now, real STATE later                         */
/* ------------------------------------------------------------------ */
static gcdu_state_t g_state;
static volatile int g_use_demo = 1;

void gcdu_set_state(const gcdu_state_t *s)
{
    g_state = *s;
    g_use_demo = 0;
}

static void demo_state(gcdu_state_t *s, unsigned ms)
{
    float t = ms / 1000.0f;
    memset(s, 0, sizeof(*s));
    s->roll_x10  = (int)(120.0f * fsin(t * 40.0f));          /* +-12 deg, 9 s period */
    s->flap_deg = (uint8_t)(((ms / 4000) % 4) * 10);               /* demo: 0,10,20,30 */
    s->pitch_x10 = (int)(20.0f + 40.0f * fsin(t * 25.0f));   /* about 2 +- 4 deg     */
    s->ias_kt    = 90 + (int)(8.0f * fsin(t * 30.0f));
    s->alt_ft    = 2900 + (int)(60.0f * fsin(t * 20.0f));
    s->hdg_deg   = 300 + (int)(25.0f * fsin(t * 15.0f));
    s->vs_fpm    = -300 + (int)(200.0f * fsin(t * 45.0f));
    s->gs_kt     = 94;
    s->tgt_alt_ft = 3000;
    s->rpm       = 2300 + (int)(40.0f * fsin(t * 90.0f));
    s->temp_x10  = 472 + (int)(15.0f * fsin(t * 12.0f));
    s->gps_ok = 1;
    s->hil_active = 1;
    s->comm_ok = 1;
    s->ap_text = "자동비행 작동";
    s->lat_mode = "NAV";
    s->vert_mode = "ALT HOLD";
    s->dest_name = "인천";
    s->dest_sub = "비상 회항";

    unsigned phase = (ms / 4000) % 3;     /* 12 s cycle: alert, quiet, alert-less runway states */
    s->rwy_state = (uint8_t)phase;
    s->rwy_dev_x10 = (int)(60.0f * fsin(t * 50.0f));
    if (phase != 1) {
        s->cooling_fault = 1;
        s->extra_mode = "비상 회항";
        s->alert_main = "열 한계 도달 — 냉각계통 고장";
        s->alert_sub = "비상 회항 진행 중";
    }
}

/* ------------------------------------------------------------------ */
/* UDP sender + 10 Hz task                                             */
/* ------------------------------------------------------------------ */
static volatile uint32_t st_frames, st_pkts, st_err, st_retry, st_render_ms, st_send_ms;
static uint32_t frame_id;

static void spin_us(unsigned us)
{
    XTime now, end;
    XTime_GetTime(&now);
    end = now + (XTime)us * (COUNTS_PER_SECOND / 1000000);
    do { XTime_GetTime(&now); } while (now < end);
}

static int send_frame(int sock, struct sockaddr_in *dst)
{
    /* lwIP sendto() does not copy UDP data (PBUF_REF); the EMAC DMA reads the buffer
     * after the call returns.  Rotate through a ring so a buffer is not reused
     * while it may still be queued for transmission. */
    static uint8_t pkt_ring[GCDU_RING][GCDU_PKT_STRIDE] __attribute__((aligned(64)));
    const uint8_t *src = (const uint8_t *)gcdu_fb;
    const uint32_t total = GCDU_WIDTH * GCDU_HEIGHT * 2;
    const uint16_t cnt = (uint16_t)((total + GCDU_CHUNK - 1) / GCDU_CHUNK);

    for (uint16_t i = 0; i < cnt; i++) {
        uint32_t off = (uint32_t)i * GCDU_CHUNK;
        uint32_t n = total - off;
        uint8_t *pkt = pkt_ring[i % GCDU_RING];
        if (n > GCDU_CHUNK) n = GCDU_CHUNK;
        pkt[0] = 0x52; pkt[1] = 0xAE;                   /* magic 0xAE52 little endian */
        pkt[2] = 1;                                     /* version */
        pkt[3] = 1;                                     /* format 1 = RGB565 little endian */
        pkt[4] = (uint8_t)frame_id; pkt[5] = (uint8_t)(frame_id >> 8);
        pkt[6] = (uint8_t)(frame_id >> 16); pkt[7] = (uint8_t)(frame_id >> 24);
        pkt[8] = (uint8_t)GCDU_WIDTH; pkt[9] = (uint8_t)(GCDU_WIDTH >> 8);
        pkt[10] = (uint8_t)GCDU_HEIGHT; pkt[11] = (uint8_t)(GCDU_HEIGHT >> 8);
        pkt[12] = (uint8_t)i; pkt[13] = (uint8_t)(i >> 8);
        pkt[14] = (uint8_t)cnt; pkt[15] = (uint8_t)(cnt >> 8);
        memcpy(pkt + 16, src + off, n);
        spin_us(GCDU_PACE_US);

        int tries = 0;
        for (;;) {
            int r = sendto(sock, pkt, 16 + n, 0, (struct sockaddr *)dst, sizeof(*dst));
            if (r >= 0) { st_pkts++; break; }
            st_retry++;
            if (++tries > 5) { st_err++; return -1; }
            vTaskDelay(1);                              /* TX queue / heap full: wait one tick */
        }
    }
    frame_id++;
    return 0;
}

/* ---- live STATE from N2 (see N2_STATE_spec.md) ---- */
static volatile int g_rwy_state = 0, g_rwy_dev = 0;
void gcdu_set_runway(int state, int dev_x10) { g_rwy_dev = dev_x10; g_rwy_state = state; }

static int n2_live(gcdu_state_t *s)
{
    static int seen = 0;
    n2_display_t d; char tbuf[16];
    n2_display_get(&d);
    if (d.state_age_ms == UINT32_MAX) return 0;
    const n2_state_t n = d.state;
    seen = 1;
    memset(s, 0, sizeof(*s));
    s->rwy_state = (uint8_t)g_rwy_state; s->rwy_dev_x10 = g_rwy_dev;
    s->inst_invalid = 1; s->temp_na = 1;
    if (!d.state_fresh) {                  /* STATE missing/expired: no numbers, no old values */
        s->extra_mode = "N2 LINK LOST";
        s->alert_main = "N2 통신 두절"; s->alert_sub = "STATE 수신 없음";
        return 1;
    }
    s->inst_invalid = !d.instruments_valid;
    s->temp_na = !d.temperature_valid;
    n2_display_temperature(&d, tbuf);
    (void)tbuf;
    {   /* N3 thermal packet (B4, relayed by N2): fan fault + case temperature */
        A135Therm th; u32 tage;
        if (n2_thermal_get(&th, &tage) && tage < 500) {
            u16 reason = (u16)(th.p[9] | (th.p[10] << 8));
            u16 valid  = (u16)(th.p[11] | (th.p[12] << 8));
            int  case100 = (int)(int16_t)(th.p[14] | (th.p[15] << 8));
            s->therm_sev = th.p[8];
            if (reason & 0x0010u) s->fan_fault = 1;
            if ((valid & 1u) && case100 != -32768) { s->temp_x10 = case100 / 10; s->temp_na = 0; }
        }
    }
    s->ias_kt = (n.ias_x10 + 5) / 10; s->alt_ft = n.alt_ft; s->hdg_deg = (n.hdg_x10 + 5) / 10 % 360;
    s->gs_kt = (n.gs_x10 + 5) / 10; s->vs_fpm = n.vs_fpm; s->tgt_alt_ft = n.tgt_alt_ft;
    s->flap_deg = n.flap_deg;
    s->pitch_x10 = n.pitch_x10; s->roll_x10 = n.roll_x10; s->rpm = n.rpm; s->temp_x10 = d.temperature_valid ? n.temp_x10 : 0;
    s->gps_ok = n.flags & 1; s->hil_active = (n.flags >> 1) & 1;
    s->comm_ok = (n.flags >> 2) & 1; s->cooling_fault = (n.flags >> 3) & 1;
    static const char *const ap[]   = { 0, "자동비행 대기", "자동비행 준비", "자동비행 작동" };
    static const char *const lat[]  = { 0, "HDG", "NAV", "LOC", "RWY" };
    static const char *const vert[] = { 0, "ALT HOLD", "V/S", "GS", "FLARE" };
    static const char *const ext[]  = { 0, "비상 회항", "복행" };
    static const char *const dn[]   = { 0, "인천", "인천" };
    static const char *const ds[]   = { 0, "비상 회항", "정상 접근" };
    static const char *const am[]   = { 0, "열 한계 도달 — 냉각계통 고장", "GPS 신호 상실", "통신 두절", "시뮬레이터 관측 없음" };
    static const char *const as[]   = { 0, "비상 회항 진행 중", "관성 항법으로 전환", "N2 링크 확인", "MSFS 세션 시작 대기" };
    if (n.ap_state < 4) s->ap_text = ap[n.ap_state];
    if (n.lat_mode < 5) s->lat_mode = lat[n.lat_mode];
    if (n.vert_mode < 5) s->vert_mode = vert[n.vert_mode];
    if (n.extra_mode < 3) s->extra_mode = ext[n.extra_mode];
    if (n.dest_id < 3) { s->dest_name = dn[n.dest_id]; s->dest_sub = ds[n.dest_id]; }
    if (n.alert_code < 5) { s->alert_main = am[n.alert_code]; s->alert_sub = as[n.alert_code]; }
    /* cooling fault alone = thermal warning only, NOT an active diversion */
    if (s->fan_fault && !s->alert_main) { s->alert_main = "냉각 팬 고장"; s->alert_sub = "N3 팬 정지 신호 (회항 요청은 심각도 3)"; }
    else if (s->therm_sev == 2 && !s->alert_main) { s->alert_main = "열 경고"; s->alert_sub = "냉각 필요"; }
    if (s->cooling_fault && !s->alert_main) { s->alert_main = am[1]; s->alert_sub = "열 경고 (회항 여부는 MISSION 기준)"; }
    if (!d.instruments_valid) s->extra_mode = "NO SIM OBSERVATION";
    else if (!d.mission_fresh) s->extra_mode = "MISSION STALE / INHIBIT";
    else if (d.diversion_preview) s->extra_mode = "DIVERSION PREVIEW";
    else if (d.straight_preview) s->extra_mode = "STRAIGHT PREVIEW";
    (void)seen;
    return 1;
}

static void gcdu_task(void *arg)
{
    (void)arg;
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port = htons(GCDU_DST_PORT);
    dst.sin_addr.s_addr = inet_addr(GCDU_DST_IP);

    TickType_t last = xTaskGetTickCount();
    for (;;) {
        gcdu_state_t s;
        unsigned now = (unsigned)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        if (!g_use_demo) s = g_state;
        else if (!n2_live(&s)) {
            demo_state(&s, now);
            s.comm_ok = 0;                                         /* no N2 packet yet: the link is NOT ok */
            if (g_rwy_state) { s.rwy_state = (uint8_t)g_rwy_state; s.rwy_dev_x10 = g_rwy_dev; }  /* real CNN result wins over the demo */
        }

        TickType_t t0 = xTaskGetTickCount();
        gcdu_render(&s);
        hdmi_present(gcdu_fb, GCDU_WIDTH, GCDU_HEIGHT);
        TickType_t t1 = xTaskGetTickCount();
        st_render_ms = (uint32_t)((t1 - t0) * portTICK_PERIOD_MS);
        st_frames++;

        if (sock >= 0) {
            send_frame(sock, &dst);
            st_send_ms = (uint32_t)((xTaskGetTickCount() - t1) * portTICK_PERIOD_MS);
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(GCDU_PERIOD_MS));
    }
}

int gcdu_start(void)
{
    gcdu_state_t s;
    demo_state(&s, 0);
    gcdu_render(&s);                                    /* first frame ready immediately */
    xil_printf("hdmi_init=%d (0=OK)" NL, hdmi_init());
    if (xTaskCreate(gcdu_task, "gcdu", 4096, 0, tskIDLE_PRIORITY + 1, 0) != pdPASS) return -1;
    return 0;
}

void gcdu_print(void)
{
    xil_printf("GCDU: frames=%u pkts=%u send_err=%u retry=%u render~%ums send~%ums fb=0x%08x" NL,
               (unsigned)st_frames, (unsigned)st_pkts, (unsigned)st_err, (unsigned)st_retry,
               (unsigned)st_render_ms, (unsigned)st_send_ms, (unsigned)(uintptr_t)gcdu_fb);
}
