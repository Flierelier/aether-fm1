/* SPDX-License-Identifier: GPL-3.0-only WITH GPL-3.0-linking-exception
 * AETHER-FM1 — 240x240 RGB565 Band-DMA Spatial Renderer & Full FM-1 Control Surface
 *
 * Exact M-VAVE FM-1 physical hardware layout (from app/board/fm1_input.h):
 *   Potentiometer: ctrl.knob = MASTER
 *   Encoders:
 *     [0] SELECT    (top-left next to MASTER)    -> Select Planet / Nebula / Resonator
 *     [1] ALGORITHM (bottom-left next to PRESET) -> Scale selector (6 harmonic scales)
 *     [2] KNOB 1    (right row, 1st)             -> Live page parameter 1
 *     [3] KNOB 2    (right row, 2nd)             -> Live page parameter 2
 *     [4] KNOB 3    (right row, 3rd)             -> Live page parameter 3
 *     [5] KNOB 4    (right row, 4th)             -> Live page parameter 4
 *     [6] PRESETS   (bottom-left under MASTER)   -> Ambient Preset selector
 *   Buttons (0..13):
 *     0:OCT-  1:OCT+  2:FX  3:SEL  4:ENV  5:LFO  6:EDIT  7:GLO
 *     8:HOME  9:SAVE 10:ARP 11:SEQ 12:PLAY 13:REC
 *
 * Renders 1 non-blocking 16-row DMA band (240x16 = 7,680 B) per control tick so
 * SPI LCD transfers NEVER interfere with real-time audio rendering!
 */
#include "aether_fm1_ui.h"
#include "aether_fm1_dsp.h"
#include <string.h>

/* Physical FM-1 encoder indices */
enum {
    ENC_SELECT    = 0,
    ENC_ALGORITHM = 1,
    ENC_KNOB1     = 2,
    ENC_KNOB2     = 3,
    ENC_KNOB3     = 4,
    ENC_KNOB4     = 5,
    ENC_PRESETS   = 6
};

/* Physical FM-1 panel button indices (matching M-VAVE FM-1 faceplate & LEDs 0..13) */
enum {
    BTN_OCT_DOWN = 0,
    BTN_OCT_UP   = 1,
    BTN_FX       = 2,
    BTN_SEL      = 3,
    BTN_ENV      = 4,
    BTN_LFO      = 5,
    BTN_EDIT     = 6,
    BTN_GLO      = 7,
    BTN_HOME     = 8,
    BTN_SAVE     = 9,
    BTN_ARP      = 10,
    BTN_SEQ      = 11,
    BTN_PLAY     = 12,
    BTN_REC      = 13
};

/* RGB565 cosmic palette */
enum {
    COL_BG       = 0x0022, /* deep obsidian indigo */
    COL_HUD_BG   = 0x0864,
    COL_TILE_BG  = 0x1086,
    COL_TILE_SEP = 0x2128,
    COL_GRID     = 0x10A5,
    COL_GRID_RT  = 0x19CE,
    COL_TEXT     = 0xEF7D,
    COL_DIM      = 0x6B6D,
    COL_CYAN     = 0x07FF,
    COL_AMBER    = 0xFD20,
    COL_ROSE     = 0xF9CA,
    COL_GREEN    = 0x2F4C,
    COL_INDIGO   = 0x73BF,
    COL_WHITE    = 0xFFFF
};

enum { BAND_ROWS = 16U, BAND_COUNT = FM1_SCREEN_HEIGHT / BAND_ROWS };

/* Single 7,680-byte DMA scratch band (borrowed by SPI DMA while pending) */
static uint16_t s_band[FM1_SCREEN_WIDTH * BAND_ROWS];
static uint8_t s_cur_band;
static uint8_t s_ui_page;
static uint8_t s_selected_obj; /* 0..num_planets-1, then nebulas, then resonators */
static uint32_t s_prev_keys;
static uint32_t s_prev_buttons;
static uint32_t s_last_phys_ms;
static uint32_t s_last_band_ms;
static uint32_t s_arp_press_ms;
static uint32_t s_zen_count;
static uint16_t s_last_battery;
static uint16_t s_last_knob_adc;
static uint8_t s_knob_init;
static uint8_t s_held_key_idx;
static uint8_t s_arp_led_ticks;
static uint8_t s_arp_long_fired;
static uint8_t s_toast_ticks;
static char s_toast_msg[18];

/* Compact 5x7 uppercase bitmap font (digits 0-9, A-Z) */
static const uint8_t s_font[36][5] = {
    {0x3e,0x51,0x49,0x45,0x3e}, {0x00,0x42,0x7f,0x40,0x00}, {0x42,0x61,0x51,0x49,0x46},
    {0x21,0x41,0x45,0x4b,0x31}, {0x18,0x14,0x12,0x7f,0x10}, {0x27,0x45,0x45,0x45,0x39},
    {0x3c,0x4a,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03}, {0x36,0x49,0x49,0x49,0x36},
    {0x06,0x49,0x49,0x29,0x1e}, {0x7e,0x11,0x11,0x11,0x7e}, {0x7f,0x49,0x49,0x49,0x36},
    {0x3e,0x41,0x41,0x41,0x22}, {0x7f,0x41,0x41,0x22,0x1c}, {0x7f,0x49,0x49,0x49,0x41},
    {0x7f,0x09,0x09,0x09,0x01}, {0x3e,0x41,0x49,0x49,0x7a}, {0x7f,0x08,0x08,0x08,0x7f},
    {0x00,0x41,0x7f,0x41,0x00}, {0x20,0x40,0x41,0x3f,0x01}, {0x7f,0x08,0x14,0x22,0x41},
    {0x7f,0x40,0x40,0x40,0x40}, {0x7f,0x02,0x0c,0x02,0x7f}, {0x7f,0x04,0x08,0x10,0x7f},
    {0x3e,0x41,0x41,0x41,0x3e}, {0x7f,0x09,0x09,0x09,0x06}, {0x3e,0x41,0x51,0x21,0x5e},
    {0x7f,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7f,0x01,0x01},
    {0x3f,0x40,0x40,0x40,0x3f}, {0x1f,0x20,0x40,0x20,0x1f}, {0x3f,0x40,0x38,0x40,0x3f},
    {0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}
};

static int clamp_int(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static void show_toast(const char *msg) {
    size_t n = 0;
    if (msg) {
        while (msg[n] && n < sizeof(s_toast_msg) - 1U) {
            s_toast_msg[n] = msg[n];
            n++;
        }
    }
    s_toast_msg[n] = '\0';
    s_toast_ticks = 36U; /* ~1.2 seconds at 30 Hz */
}

/* ============================================================================
 * OBJECT SELECTION HELPERS (P1..P3, N1..N2, R1..R4)
 * ============================================================================ */

static uint8_t total_selectable_objects(void) {
    uint8_t n = (uint8_t)(g_aether.num_planets + g_aether.num_nebulas + g_aether.num_resonators);
    return n ? n : 1U;
}

static void clamp_selected_obj(void) {
    uint8_t n = total_selectable_objects();
    if (s_selected_obj >= n) s_selected_obj = 0U;
}

/* kind: 0 = planet, 1 = nebula, 2 = resonator */
static void decode_selected_obj(uint8_t *kind, uint8_t *idx) {
    clamp_selected_obj();
    if (s_selected_obj < g_aether.num_planets) {
        *kind = 0U;
        *idx = s_selected_obj;
    } else if (s_selected_obj < (uint8_t)(g_aether.num_planets + g_aether.num_nebulas)) {
        *kind = 1U;
        *idx = (uint8_t)(s_selected_obj - g_aether.num_planets);
    } else {
        *kind = 2U;
        *idx = (uint8_t)(s_selected_obj - g_aether.num_planets - g_aether.num_nebulas);
    }
}

static void format_obj_tag(char out[6]) {
    uint8_t kind = 0, idx = 0;
    decode_selected_obj(&kind, &idx);
    out[0] = kind == 0 ? 'P' : (kind == 1 ? 'N' : 'R');
    out[1] = (char)('1' + idx);
    uint8_t muted = 0;
    if (kind == 0 && idx < g_aether.num_planets) muted = g_aether.planets[idx].muted;
    else if (kind == 1 && idx < g_aether.num_nebulas) muted = g_aether.nebulas[idx].muted;
    else if (kind == 2 && idx < g_aether.num_resonators) muted = g_aether.resonators[idx].muted;
    out[2] = muted ? 'M' : '\0';
    out[3] = '\0';
}

/* ============================================================================
 * BAND-CLIPPED RGB565 DRAWING PRIMITIVES (ZERO FULL-FRAME BUFFER NEEDED!)
 * ============================================================================ */

static unsigned s_band_top;

static inline void put_px(int x, int y, uint16_t col) {
    if (x < 0 || x >= (int)FM1_SCREEN_WIDTH) return;
    int ry = y - (int)s_band_top;
    if (ry < 0 || ry >= (int)BAND_ROWS) return;
    s_band[(unsigned)ry * FM1_SCREEN_WIDTH + (unsigned)x] = col;
}

static void fill_rect(int x, int y, int w, int h, uint16_t col) {
    if (w <= 0 || h <= 0) return;
    int y0 = y < (int)s_band_top ? (int)s_band_top : y;
    int y1 = y + h > (int)(s_band_top + BAND_ROWS) ? (int)(s_band_top + BAND_ROWS) : y + h;
    int x0 = x < 0 ? 0 : x;
    int x1 = x + w > (int)FM1_SCREEN_WIDTH ? (int)FM1_SCREEN_WIDTH : x + w;
    for (int py = y0; py < y1; ++py) {
        uint16_t *row = s_band + (unsigned)(py - (int)s_band_top) * FM1_SCREEN_WIDTH + (unsigned)x0;
        for (int px = x0; px < x1; ++px) *row++ = col;
    }
}

static void draw_line(int x0, int y0, int x1, int y1, uint16_t col) {
    int dx = x1 - x0; if (dx < 0) dx = -dx;
    int dy = y1 - y0; if (dy < 0) dy = -dy;
    int sx = x0 < x1 ? 1 : -1;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx - dy;
    for (int steps = 0; steps < 340; ++steps) {
        put_px(x0, y0, col);
        if (x0 == x1 && y0 == y1) break;
        int e2 = err << 1;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 < dx)  { err += dx; y0 += sy; }
    }
}

static void draw_circle(int cx, int cy, int r, uint16_t col, int dashed) {
    if (r <= 0 || cy + r < (int)s_band_top || cy - r >= (int)(s_band_top + BAND_ROWS)) return;
    int x = r, y = 0, err = 1 - x;
    int cnt = 0;
    while (x >= y) {
        if (!dashed || ((cnt & 3) == 0)) {
            put_px(cx + x, cy + y, col); put_px(cx + y, cy + x, col);
            put_px(cx - y, cy + x, col); put_px(cx - x, cy + y, col);
            put_px(cx - x, cy - y, col); put_px(cx - y, cy - x, col);
            put_px(cx + y, cy - x, col); put_px(cx + x, cy - y, col);
        }
        y++; cnt++;
        if (err < 0) err += 2 * y + 1;
        else { x--; err += 2 * (y - x) + 1; }
    }
}

static void fill_circle(int cx, int cy, int r, uint16_t col) {
    if (r <= 0 || cy + r < (int)s_band_top || cy - r >= (int)(s_band_top + BAND_ROWS)) return;
    int y0 = cy - r < (int)s_band_top ? (int)s_band_top : cy - r;
    int y1 = cy + r >= (int)(s_band_top + BAND_ROWS) ? (int)(s_band_top + BAND_ROWS) - 1 : cy + r;
    int r2 = r * r;
    for (int py = y0; py <= y1; ++py) {
        int dy = py - cy;
        int rem = r2 - dy * dy;
        if (rem < 0) continue;
        int dx = 0;
        while ((dx + 1) * (dx + 1) <= rem) dx++;
        int x0 = cx - dx < 0 ? 0 : cx - dx;
        int x1 = cx + dx >= (int)FM1_SCREEN_WIDTH ? (int)FM1_SCREEN_WIDTH - 1 : cx + dx;
        uint16_t *row = s_band + (unsigned)(py - (int)s_band_top) * FM1_SCREEN_WIDTH + (unsigned)x0;
        for (int px = x0; px <= x1; ++px) *row++ = col;
    }
}

static void draw_text(int x, int y, const char *s, uint16_t fg) {
    if (!s || y + 7 <= (int)s_band_top || y >= (int)(s_band_top + BAND_ROWS)) return;
    for (; *s; ++s, x += 6) {
        char c = *s;
        if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
        static const uint8_t dash[5]  = {0x08,0x08,0x08,0x08,0x08};
        static const uint8_t plus[5]  = {0x08,0x08,0x3E,0x08,0x08};
        static const uint8_t colon[5] = {0x00,0x36,0x36,0x00,0x00};
        static const uint8_t dot[5]   = {0x00,0x60,0x60,0x00,0x00};
        static const uint8_t slash[5] = {0x20,0x10,0x08,0x04,0x02};
        static const uint8_t pct[5]   = {0x63,0x13,0x08,0x64,0x63};
        const uint8_t *g = NULL;
        if (c >= '0' && c <= '9') g = s_font[c - '0'];
        else if (c >= 'A' && c <= 'Z') g = s_font[10 + (c - 'A')];
        else if (c == '-') g = dash;
        else if (c == '+') g = plus;
        else if (c == ':') g = colon;
        else if (c == '.') g = dot;
        else if (c == '/') g = slash;
        else if (c == '%') g = pct;
        if (!g) continue;
        for (int col = 0; col < 5; ++col) {
            uint8_t bits = g[col];
            for (int row = 0; row < 7; ++row) {
                if (bits & (1U << row)) put_px(x + col, y + row, fg);
            }
        }
    }
}

static void fmt_uint(char *buf, uint32_t v) {
    int i = 0;
    if (v == 0U) {
        buf[i++] = '0';
    } else {
        char tmp[12];
        int k = 0;
        while (v && k < 10) {
            tmp[k++] = (char)('0' + (v % 10U));
            v /= 10U;
        }
        while (k > 0) buf[i++] = tmp[--k];
    }
    buf[i] = '\0';
}

static void fmt_pct(char *buf, uint32_t val, uint32_t max_val) {
    uint32_t p = max_val ? (val * 100U) / max_val : 0U;
    if (p > 100U) p = 100U;
    fmt_uint(buf, p);
    size_t n = strlen(buf);
    buf[n] = '%';
    buf[n + 1U] = '\0';
}

static void draw_uint(int x, int y, uint32_t v, uint16_t fg) {
    char buf[12];
    fmt_uint(buf, v);
    draw_text(x, y, buf, fg);
}

/* Integer cos/sin lookup from 0..255 angle -> -127..+127 */
static int8_t fast_cos8(uint8_t a) {
    uint8_t q = (uint8_t)(a + 64U);
    int sign = 1;
    if (q >= 128U) { sign = -1; q = (uint8_t)(q - 128U); }
    if (q > 64U) q = (uint8_t)(128U - q);
    int32_t v = (int32_t)q * (128 - (int32_t)q);
    int32_t out = (v * 127) / 4096;
    if (out > 127) out = 127;
    return (int8_t)(sign * out);
}

static int8_t fast_sin8(uint8_t a) {
    return fast_cos8((uint8_t)(a - 64U));
}

/* ============================================================================
 * SHARED TOP HUD & 4-KNOB LIVE FOOTER BAR (KNOB 1..4)
 * ============================================================================ */

static const char *const k_scale_short[AETHER_SCALE_COUNT] = {
    "LYD", "DOR", "PEN", "HIR", "JST", "MIC"
};
static const char *const k_voice_short[AETHER_VOICE_COUNT] = {
    "FELT", "FRIP", "HARP", "CHOR"
};
static const char *const k_preset_short[AETHER_PRESET_COUNT] = {
    "EVENING", "AIRPORT", "DISCRET", "APOLLO",
    "PLATEAU", "ON LAND", "HIRAJOS", "THURSDA"
};
static const char *const k_preset_toast[AETHER_PRESET_COUNT] = {
    "1/8 EVENING STAR", "2/8 AIRPORTS", "3/8 DISCREET", "4/8 APOLLO",
    "5/8 PLATEAUX", "6/8 ON LAND", "7/8 HIRAJOSHI", "8/8 THURSDAY"
};
static const char *const k_page_tag[AETHER_PAGE_COUNT] = {
    "HOME", "FX1", "FX2", "LFO", "ENV1", "ENV2", "EDIT", "GLO"
};

static void fmt_ms_or_sec(char *out, uint32_t ms) {
    if (ms < 1000U) {
        fmt_uint(out, ms);
        strcat(out, "MS");
    } else {
        uint32_t tenths = (ms + 50U) / 100U;
        uint32_t whole = tenths / 10U;
        uint32_t frac = tenths % 10U;
        fmt_uint(out, whole);
        if (whole < 10U) {
            size_t len = strlen(out);
            out[len] = '.';
            out[len + 1U] = (char)('0' + frac);
            out[len + 2U] = 'S';
            out[len + 3U] = '\0';
        } else {
            strcat(out, "S");
        }
    }
}

static const char *chord_label(int8_t semi) {
    switch (semi) {
        case 0: return "I";
        case 2: return "II";
        case 4: return "III";
        case 5: return "IV";
        case 7: return "V";
        case 9: return "VI";
        default: return "TR";
    }
}

typedef struct {
    const char *label;
    char val[10];
    uint32_t cur;
    uint32_t max;
    uint16_t col;
} knob_tile_t;

static void render_top_hud(void) {
    if (s_band_top != 0U) return;
    fill_rect(0, 0, 240, 15, COL_HUD_BG);

    /* Left: current page badge + scale + chord */
    draw_text(4, 4, k_page_tag[s_ui_page % AETHER_PAGE_COUNT], COL_CYAN);
    draw_text(32, 4, k_scale_short[g_aether.scale % AETHER_SCALE_COUNT], COL_TEXT);
    draw_text(54, 4, chord_label(g_aether.transpose_semi), COL_AMBER);

    if (s_toast_ticks) {
        fill_rect(76, 2, 114, 11, COL_TILE_BG);
        draw_text(80, 4, s_toast_msg, COL_GREEN);
    } else {
        /* Middle: active timed drone countdown or selected object + live tape/freeze badges */
        if (g_aether.drone_hold_ticks > 0U) {
            uint32_t secs = ((uint32_t)g_aether.drone_hold_ticks + 29U) / 30U;
            char dbuf[8] = "D:";
            fmt_uint(dbuf + 2, secs);
            draw_text(72, 4, dbuf, COL_AMBER);
        } else {
            char obj[6];
            format_obj_tag(obj);
            draw_text(74, 4, obj, COL_WHITE);
        }
        draw_text(98, 4, g_aether.frip_rec ? "REC" : "HLD", g_aether.frip_rec ? COL_ROSE : COL_AMBER);
        if (g_aether.frip_half_speed) draw_text(122, 4, ".5", COL_INDIGO);
        if (g_aether.frip_reverse)    draw_text(138, 4, "RV", COL_AMBER);
        if (g_aether.shimmer_freeze)  draw_text(154, 4, "FZ", COL_CYAN);
        draw_text(172, 4, g_aether.sim_playing ? "RUN" : "PAU", g_aether.sim_playing ? COL_GREEN : COL_DIM);
    }

    /* Right: live compact output peak meter */
    int bar_w = (g_aether.meter_peak * 40) >> 8;
    fill_rect(196, 5, 40, 5, 0x18E3);
    fill_rect(196, 5, bar_w, 5, bar_w > 34 ? COL_ROSE : (bar_w > 26 ? COL_AMBER : COL_GREEN));
}

static void render_knob_footer(const knob_tile_t tiles[4]) {
    if (s_band_top + BAND_ROWS <= 212U) return;
    fill_rect(0, 212, 240, 28, COL_TILE_BG);
    fill_rect(0, 212, 240, 1, COL_TILE_SEP);
    for (int i = 0; i < 4; ++i) {
        int x0 = i * 60;
        if (i > 0) fill_rect(x0, 213, 1, 27, COL_TILE_SEP);
        draw_text(x0 + 4, 215, tiles[i].label, tiles[i].col);
        draw_text(x0 + 4, 226, tiles[i].val, COL_TEXT);
        /* Bottom fill bar */
        fill_rect(x0 + 4, 236, 52, 2, 0x18E3);
        int w = tiles[i].max ? (int)((tiles[i].cur * 52U) / tiles[i].max) : 0;
        if (w > 52) w = 52;
        fill_rect(x0 + 4, 236, w, 2, tiles[i].col);
    }
}

/* Compute global average planet values for ENV page readout */
static uint8_t avg_planet_level(void) {
    if (!g_aether.num_planets) return 0;
    uint32_t sum = 0;
    for (unsigned i = 0; i < g_aether.num_planets; ++i) sum += g_aether.planets[i].level;
    return (uint8_t)(sum / g_aether.num_planets);
}
static uint8_t avg_planet_cutoff(void) {
    if (!g_aether.num_planets) return 0;
    uint32_t sum = 0;
    for (unsigned i = 0; i < g_aether.num_planets; ++i) sum += g_aether.planets[i].cutoff;
    return (uint8_t)(sum / g_aether.num_planets);
}

static void build_page_tiles(knob_tile_t t[4]) {
    memset(t, 0, 4U * sizeof(knob_tile_t));
    t[0].col = COL_AMBER;
    t[1].col = COL_CYAN;
    t[2].col = COL_GREEN;
    t[3].col = COL_ROSE;

    if (s_ui_page == AETHER_PAGE_SPACE) {
        t[0].label = "K1 GRAV"; t[0].cur = g_aether.gravity_q6;    t[0].max = 160; fmt_pct(t[0].val, t[0].cur, 160);
        t[1].label = "K2 TIME"; t[1].cur = g_aether.time_scale_q6; t[1].max = 160; fmt_pct(t[1].val, t[1].cur, 160);
        t[2].label = "K3 CHRD"; t[2].cur = (uint32_t)(g_aether.transpose_semi + 12); t[2].max = 24;
        strcpy(t[2].val, chord_label(g_aether.transpose_semi));
        t[3].label = "K4 FRIC"; t[3].cur = g_aether.friction;      t[3].max = 64;  fmt_pct(t[3].val, t[3].cur, 64);
    } else if (s_ui_page == AETHER_PAGE_FX) {
        t[0].label = "K1 SHIM"; t[0].cur = g_aether.shimmer_mix;   t[0].max = 255; fmt_pct(t[0].val, t[0].cur, 255);
        t[1].label = "K2 SDEC"; t[1].cur = g_aether.shimmer_decay; t[1].max = 255; fmt_pct(t[1].val, t[1].cur, 255);
        t[2].label = "K3 TMIX"; t[2].cur = g_aether.frip_mix;      t[2].max = 255; fmt_pct(t[2].val, t[2].cur, 255);
        t[3].label = "K4 TDEC"; t[3].cur = g_aether.frip_decay;    t[3].max = 242; fmt_pct(t[3].val, t[3].cur, 242);
    } else if (s_ui_page == AETHER_PAGE_FX2) {
        uint32_t pt = g_aether.pp_time < 32U ? 32U : g_aether.pp_time;
        uint32_t pp_ms = 118U + ((pt - 32U) * 598U) / 223U;
        t[0].label = "K1 CHOR"; t[0].cur = g_aether.chorus_mix;  t[0].max = 255; fmt_pct(t[0].val, t[0].cur, 255);
        t[1].label = "K2 PMIX"; t[1].cur = g_aether.pp_mix;      t[1].max = 255; fmt_pct(t[1].val, t[1].cur, 255);
        t[2].label = "K3 PTIM"; t[2].cur = pt - 32U;             t[2].max = 223;
        fmt_uint(t[2].val, pp_ms);
        strcat(t[2].val, "MS");
        t[3].label = "K4 PFDB"; t[3].cur = g_aether.pp_feedback; t[3].max = 216; fmt_pct(t[3].val, t[3].cur, 216);
    } else if (s_ui_page == AETHER_PAGE_LFO) {
        t[0].label = "K1 LOOP"; t[0].cur = g_aether.frip_loop_scale; t[0].max = 255; fmt_pct(t[0].val, t[0].cur, 255);
        t[1].label = "K2 HALF"; t[1].cur = g_aether.frip_half_speed; t[1].max = 1;
        strcpy(t[1].val, g_aether.frip_half_speed ? "0.5X" : "1.0X");
        t[2].label = "K3 REV";  t[2].cur = g_aether.frip_reverse;    t[2].max = 1;
        strcpy(t[2].val, g_aether.frip_reverse ? "ON" : "OFF");
        t[3].label = "K4 FRZ";  t[3].cur = g_aether.shimmer_freeze;  t[3].max = 1;
        strcpy(t[3].val, g_aether.shimmer_freeze ? "HOLD" : "OFF");
    } else if (s_ui_page == AETHER_PAGE_ENV) {
        t[0].label = "K1 ATK"; t[0].cur = g_aether.env_attack;  t[0].max = 255;
        fmt_ms_or_sec(t[0].val, aether_fm1_attack_ms(g_aether.env_attack));
        t[1].label = "K2 DEC"; t[1].cur = g_aether.env_decay;   t[1].max = 255;
        fmt_ms_or_sec(t[1].val, aether_fm1_decay_ms(g_aether.env_decay));
        t[2].label = "K3 SUS"; t[2].cur = g_aether.env_sustain; t[2].max = 255;
        fmt_pct(t[2].val, g_aether.env_sustain, 255);
        t[3].label = "K4 REL"; t[3].cur = g_aether.env_release; t[3].max = 255;
        fmt_ms_or_sec(t[3].val, aether_fm1_release_ms(g_aether.env_release));
    } else if (s_ui_page == AETHER_PAGE_ENV2) {
        uint8_t dl = avg_planet_level();
        uint8_t dc = avg_planet_cutoff();
        t[0].label = "K1 VOIC"; t[0].cur = g_aether.play_voice; t[0].max = AETHER_VOICE_COUNT - 1;
        strcpy(t[0].val, k_voice_short[g_aether.play_voice % AETHER_VOICE_COUNT]);
        t[1].label = "K2 DRON"; t[1].cur = dl; t[1].max = 255; fmt_pct(t[1].val, dl, 255);
        t[2].label = "K3 DTIM"; t[2].cur = g_aether.drone_dur_sec; t[2].max = 24;
        fmt_uint(t[2].val, g_aether.drone_dur_sec);
        strcat(t[2].val, "S");
        t[3].label = "K4 CUTF"; t[3].cur = dc; t[3].max = 255; fmt_pct(t[3].val, dc, 255);
    } else if (s_ui_page == AETHER_PAGE_EDIT) {
        uint8_t kind = 0, idx = 0;
        decode_selected_obj(&kind, &idx);
        if (kind == 0 && idx < g_aether.num_planets) {
            const aether_planet_t *p = &g_aether.planets[idx];
            t[0].label = "K1 POSX"; t[0].cur = (uint32_t)(p->x >> 8); t[0].max = 240; fmt_uint(t[0].val, t[0].cur);
            t[1].label = "K2 POSY"; t[1].cur = (uint32_t)(p->y >> 8); t[1].max = 210; fmt_uint(t[1].val, t[1].cur);
            t[2].label = "K3 MASS"; t[2].cur = (uint32_t)p->mass_q8;  t[2].max = 768; fmt_pct(t[2].val, t[2].cur, 768);
            t[3].label = "K4 CUTF"; t[3].cur = p->cutoff;             t[3].max = 255; fmt_pct(t[3].val, t[3].cur, 255);
        } else if (kind == 1 && idx < g_aether.num_nebulas) {
            const aether_nebula_t *n = &g_aether.nebulas[idx];
            t[0].label = "K1 POSX"; t[0].cur = (uint32_t)(n->x >> 8); t[0].max = 240; fmt_uint(t[0].val, t[0].cur);
            t[1].label = "K2 POSY"; t[1].cur = (uint32_t)(n->y >> 8); t[1].max = 210; fmt_uint(t[1].val, t[1].cur);
            t[2].label = "K3 SIZE"; t[2].cur = n->radius;             t[2].max = 64;  fmt_uint(t[2].val, n->radius);
            t[3].label = "K4 DENS"; t[3].cur = n->density;            t[3].max = 16;  fmt_uint(t[3].val, n->density);
        } else if (idx < g_aether.num_resonators) {
            const aether_resonator_t *r = &g_aether.resonators[idx];
            uint32_t mx = (uint32_t)((r->x1 + r->x2) >> 9);
            uint32_t my = (uint32_t)((r->y1 + r->y2) >> 9);
            t[0].label = "K1 POSX"; t[0].cur = mx; t[0].max = 240; fmt_uint(t[0].val, mx);
            t[1].label = "K2 POSY"; t[1].cur = my; t[1].max = 210; fmt_uint(t[1].val, my);
            t[2].label = "K3 TILT"; t[2].cur = 50; t[2].max = 100; strcpy(t[2].val, "ROT");
            t[3].label = "K4 HARM"; t[3].cur = r->harmonicity_q4; t[3].max = 96; fmt_uint(t[3].val, r->harmonicity_q4);
        }
    } else {
        t[0].label = "K1 SCAL"; t[0].cur = g_aether.scale; t[0].max = AETHER_SCALE_COUNT - 1;
        strcpy(t[0].val, k_scale_short[g_aether.scale % AETHER_SCALE_COUNT]);
        t[1].label = "K2 PRST"; t[1].cur = g_aether.preset_id; t[1].max = AETHER_PRESET_COUNT - 1;
        strcpy(t[1].val, g_aether.zen_seed ? "ZEN RND" : k_preset_short[g_aether.preset_id % AETHER_PRESET_COUNT]);
        t[2].label = "K3 SHAM"; t[2].cur = g_aether.shimmer_amount; t[2].max = 255; fmt_pct(t[2].val, t[2].cur, 255);
        t[3].label = "K4 ECOS"; t[3].cur = g_aether.frip_eco_send;  t[3].max = 255; fmt_pct(t[3].val, t[3].cur, 255);
    }
}

/* ============================================================================
 * PAGE RENDERERS (CALLED ONCE PER 16-ROW BAND)
 * ============================================================================ */

static void draw_param_row(int y, const char *label, uint32_t val, uint32_t max_val, uint16_t col) {
    draw_text(8, y, label, COL_TEXT);
    fill_rect(104, y + 1, 96, 6, 0x18E3);
    int w = max_val ? (int)((val * 96U) / max_val) : 0;
    if (w > 96) w = 96;
    fill_rect(104, y + 1, w, 6, col);
    char pct[10];
    fmt_pct(pct, val, max_val);
    draw_text(206, y, pct, COL_CYAN);
}

static void render_space_canvas(void) {
    fill_rect(0, (int)s_band_top, 240, (int)BAND_ROWS, COL_BG);

    uint8_t sel_kind = 0, sel_idx = 0;
    decode_selected_obj(&sel_kind, &sel_idx);

    /* Subtle horizontal harmonic elevation grid lines (canvas y = 16..211) */
    for (int gy = 24; gy <= 204; gy += 24) {
        if (gy >= (int)s_band_top && gy < (int)(s_band_top + BAND_ROWS)) {
            uint16_t gc = (gy == 72 || gy == 120 || gy == 168) ? COL_GRID_RT : COL_GRID;
            fill_rect(0, gy, 240, 1, gc);
        }
    }

    /* Frippertronics rotating dual asynchronous tape orbits */
    if (g_aether.frip_enabled) {
        draw_circle(120, 114, 70, g_aether.frip_rec ? 0x3884 : 0x2943, 1);
        draw_circle(120, 114, 82, 0x09AD, 1);

        for (unsigned i = 0; i < AETHER_TAPE_BEADS; ++i) {
            if (!g_aether.tape_beads[i].active) continue;
            int bxL = 120 + (fast_cos8(g_aether.tape_beads[i].angle_l) * 70) / 127;
            int byL = 114 + (fast_sin8(g_aether.tape_beads[i].angle_l) * 70) / 127;
            int bxR = 120 + (fast_cos8(g_aether.tape_beads[i].angle_r) * 82) / 127;
            int byR = 114 + (fast_sin8(g_aether.tape_beads[i].angle_r) * 82) / 127;
            fill_rect(bxL - 1, byL - 1, 2, 2, g_aether.tape_beads[i].color565);
            put_px(bxR, byR, COL_CYAN);
        }

        int hxL = 120 + (fast_cos8(g_aether.tape_head_l) * 70) / 127;
        int hyL = 114 + (fast_sin8(g_aether.tape_head_l) * 70) / 127;
        fill_circle(hxL, hyL, 2, g_aether.frip_rec ? COL_ROSE : COL_AMBER);

        int hxR = 120 + (fast_cos8(g_aether.tape_head_r) * 82) / 127;
        int hyR = 114 + (fast_sin8(g_aether.tape_head_r) * 82) / 127;
        fill_circle(hxR, hyR, 2, COL_CYAN);
    }

    /* Granular Nebulas */
    for (unsigned i = 0; i < g_aether.num_nebulas; ++i) {
        const aether_nebula_t *n = &g_aether.nebulas[i];
        int nx = n->x >> 8, ny = n->y >> 8;
        uint16_t col = n->muted ? COL_DIM : n->color565;
        draw_circle(nx, ny, (int)n->radius, col, 1);
        draw_circle(nx, ny, (int)(n->radius >> 1), 0x3190, 1);
        if (!n->muted && n->energy > 40) {
            draw_circle(nx, ny, (int)n->radius - 3, COL_INDIGO, 0);
        }
        if (sel_kind == 1U && sel_idx == i) {
            draw_circle(nx, ny, (int)n->radius + 3, COL_WHITE, 0);
        }
    }

    /* Drone Planets + gravity field rings */
    for (unsigned i = 0; i < g_aether.num_planets; ++i) {
        const aether_planet_t *p = &g_aether.planets[i];
        int px = p->x >> 8, py = p->y >> 8;
        draw_circle(px, py, (int)p->gravity_radius, 0x2126, 1);
        draw_circle(px, py, (int)(p->gravity_radius >> 1), 0x39A8, 1);
        fill_circle(px, py, (int)p->radius, p->muted ? COL_DIM : p->color565);
        fill_circle(px - 2, py - 2, (int)(p->radius >> 2) + 1, COL_WHITE);
        if (sel_kind == 0U && sel_idx == i) {
            draw_circle(px, py, (int)p->radius + 4, COL_WHITE, 0);
        }
    }

    /* Resonator Lines (with physical midpoint pluck vibration!) */
    for (unsigned i = 0; i < g_aether.num_resonators; ++i) {
        const aether_resonator_t *r = &g_aether.resonators[i];
        int x1 = r->x1 >> 8, y1 = r->y1 >> 8;
        int x2 = r->x2 >> 8, y2 = r->y2 >> 8;
        int is_sel = (sel_kind == 2U && sel_idx == i);
        uint16_t col = r->muted ? COL_DIM : (is_sel || r->vibration > 50 ? COL_WHITE : r->color565);
        if (r->vibration > 12) {
            int mx = (x1 + x2) >> 1;
            int my = (y1 + y2) >> 1;
            int disp = (fast_sin8(r->vib_phase) * (int)r->vibration) >> 11;
            draw_line(x1, y1, mx, my + disp, col);
            draw_line(mx, my + disp, x2, y2, col);
        } else {
            draw_line(x1, y1, x2, y2, col);
        }
        fill_circle(x1, y1, is_sel ? 3 : 2, is_sel ? COL_WHITE : r->color565);
        fill_circle(x2, y2, is_sel ? 3 : 2, is_sel ? COL_WHITE : r->color565);
    }

    /* Expanding bursts */
    for (unsigned i = 0; i < AETHER_BURST_MAX; ++i) {
        if (!g_aether.bursts[i].active) continue;
        int r = 2 + (int)g_aether.bursts[i].age;
        draw_circle(g_aether.bursts[i].x, g_aether.bursts[i].y, r, g_aether.bursts[i].color565, 0);
    }

    /* Particles + fading trails */
    for (unsigned i = 0; i < g_aether.num_particles; ++i) {
        const aether_particle_t *pt = &g_aether.particles[i];
        if (!pt->active) continue;
        for (unsigned k = 0; k < AETHER_TRAIL_LEN; ++k) {
            put_px(pt->trail_x[k], pt->trail_y[k], COL_DIM);
        }
        fill_circle(pt->x >> 8, pt->y >> 8, (int)pt->radius, pt->color565);
        put_px(pt->x >> 8, pt->y >> 8, COL_WHITE);
    }

    /* On EDIT page, show selected object hint bar right above footer */
    if (s_ui_page == AETHER_PAGE_EDIT && s_band_top <= 208U && s_band_top + BAND_ROWS > 196U) {
        fill_rect(0, 198, 240, 14, COL_HUD_BG);
        char tag[6];
        format_obj_tag(tag);
        draw_text(6, 201, "OBJ:", COL_DIM);
        draw_text(34, 201, tag, COL_WHITE);
        draw_text(64, 201, "SELECT:NEXT", COL_CYAN);
        draw_text(142, 201, "EDIT+SEL:MUTE", COL_AMBER);
    }
}

static void render_fx_band(void) {
    fill_rect(0, (int)s_band_top, 240, (int)BAND_ROWS, COL_BG);
    draw_text(8, 24, "SHIMMER REVERB + FRIPPERTAPE", COL_CYAN);
    draw_param_row(48,  "K1 SHIM MIX",  g_aether.shimmer_mix,    255, COL_AMBER);
    draw_param_row(74,  "K2 SHIM DEC",  g_aether.shimmer_decay,  255, COL_CYAN);
    draw_param_row(100, "K3 TAPE MIX",  g_aether.frip_mix,       255, COL_GREEN);
    draw_param_row(126, "K4 TAPE DEC",  g_aether.frip_decay,     242, COL_ROSE);
    draw_param_row(154, "SHIM OCTAVE",  g_aether.shimmer_amount, 255, COL_INDIGO);
    draw_text(8, 180, "PRESS FX AGAIN: CHORUS + PPONG", COL_AMBER);
    draw_text(8, 195, "SAVE:WIPE TAPE  HOME+SAVE:FLASH", COL_DIM);
}

static void render_fx2_band(void) {
    uint32_t pt = g_aether.pp_time < 32U ? 32U : g_aether.pp_time;
    uint32_t pp_ms = 118U + ((pt - 32U) * 598U) / 223U;
    fill_rect(0, (int)s_band_top, 240, (int)BAND_ROWS, COL_BG);
    draw_text(8, 24, "STEREO CHORUS + PING-PONG DLY", COL_CYAN);
    draw_param_row(52,  "K1 CHOR MIX",  g_aether.chorus_mix,  255, COL_AMBER);
    draw_param_row(80,  "K2 PPONG MIX", g_aether.pp_mix,      255, COL_CYAN);
    draw_text(8, 108, "K3 PPONG MS", COL_TEXT);
    fill_rect(104, 109, 96, 6, 0x18E3);
    fill_rect(104, 109, (int)(((pt - 32U) * 96U) / 223U), 6, COL_GREEN);
    draw_uint(206, 108, pp_ms, COL_CYAN);
    draw_param_row(136, "K4 PPONG FB",  g_aether.pp_feedback, 216, COL_ROSE);
    draw_text(8, 172, "QUADRATURE CHORUS + L/R BOUNCE", COL_DIM);
    draw_text(8, 190, "PRESS FX: HOME   HOME+SAVE:FLSH", COL_DIM);
}

static void render_lfo_band(void) {
    fill_rect(0, (int)s_band_top, 240, (int)BAND_ROWS, COL_BG);
    draw_text(8, 24, "FRIPPERTRONICS TAPE REELS", COL_AMBER);

    /* Dual animated tape reels */
    draw_circle(74, 86, 34, g_aether.frip_rec ? COL_ROSE : COL_AMBER, 0);
    draw_circle(74, 86, 12, COL_DIM, 0);
    int axL = 74 + (fast_cos8(g_aether.tape_head_l) * 28) / 127;
    int ayL = 86 + (fast_sin8(g_aether.tape_head_l) * 28) / 127;
    draw_line(74, 86, axL, ayL, COL_WHITE);

    draw_circle(166, 86, 34, COL_CYAN, 0);
    draw_circle(166, 86, 12, COL_DIM, 0);
    int axR = 166 + (fast_cos8(g_aether.tape_head_r) * 28) / 127;
    int ayR = 86 + (fast_sin8(g_aether.tape_head_r) * 28) / 127;
    draw_line(166, 86, axR, ayR, COL_WHITE);

    draw_param_row(134, "K1 LOOP LEN", g_aether.frip_loop_scale, 255, COL_AMBER);
    draw_text(8, 158, "K2 SPEED:", COL_DIM);
    draw_text(74, 158, g_aether.frip_half_speed ? "0.5X OCT DOWN" : "1.0X NORMAL", COL_CYAN);
    draw_text(8, 174, "K3 DIRECT:", COL_DIM);
    draw_text(74, 174, g_aether.frip_reverse ? "REVERSE TAPE" : "FORWARD TAPE", COL_GREEN);
    draw_text(8, 190, "K4 FREEZE:", COL_DIM);
    draw_text(74, 190, g_aether.shimmer_freeze ? "INFINITE PAD ON" : "OFF", COL_ROSE);
}

static void draw_adsr_row(int y, const char *label, uint8_t val, const char *txt, uint16_t col) {
    draw_text(8, y, label, COL_TEXT);
    fill_rect(82, y + 1, 108, 6, 0x18E3);
    int w = (int)(((uint32_t)val * 108U) / 255U);
    if (w > 108) w = 108;
    fill_rect(82, y + 1, w, 6, col);
    draw_text(196, y, txt, COL_CYAN);
}

static void render_env_band(void) {
    fill_rect(0, (int)s_band_top, 240, (int)BAND_ROWS, COL_BG);
    draw_text(8, 22, "PLAY ADSR ENVELOPE", COL_GREEN);
    draw_text(182, 22, k_voice_short[g_aether.play_voice % AETHER_VOICE_COUNT], COL_AMBER);

    /* Live 4-stage ADSR curve visual box (x=10..230, y=36..106) */
    fill_rect(10, 36, 220, 70, 0x0843);
    fill_rect(10, 36, 220, 1, COL_TILE_SEP);
    fill_rect(10, 105, 220, 1, COL_TILE_SEP);
    fill_rect(10, 36, 1, 70, COL_TILE_SEP);
    fill_rect(229, 36, 1, 70, COL_TILE_SEP);
    fill_rect(12, 70, 216, 1, COL_GRID);

    int x0 = 16;
    int y0 = 101;
    int y_top = 43;
    int y_sus = y0 - (int)(((uint32_t)g_aether.env_sustain * (uint32_t)(y0 - y_top)) / 255U);
    int x_a = x0 + 4 + (int)(((uint32_t)g_aether.env_attack * 50U) / 255U);
    int x_d = x_a + 6 + (int)(((uint32_t)g_aether.env_decay * 48U) / 255U);
    int x_s = x_d + 36;
    int x_r = x_s + 6 + (int)(((uint32_t)g_aether.env_release * 54U) / 255U);
    if (x_r > 224) x_r = 224;

    draw_line(x0, y0, x_a, y_top, COL_AMBER);
    draw_line(x0, y0 - 1, x_a, y_top - 1, COL_AMBER);
    draw_line(x_a, y_top, x_d, y_sus, COL_CYAN);
    draw_line(x_a, y_top + 1, x_d, y_sus + 1, COL_CYAN);
    draw_line(x_d, y_sus, x_s, y_sus, COL_GREEN);
    draw_line(x_d, y_sus + 1, x_s, y_sus + 1, COL_GREEN);
    draw_line(x_s, y_sus, x_r, y0, COL_ROSE);
    draw_line(x_s, y_sus + 1, x_r, y0 + 1, COL_ROSE);

    fill_circle(x_a, y_top, 2, COL_AMBER);
    fill_circle(x_d, y_sus, 2, COL_CYAN);
    fill_circle(x_s, y_sus, 2, COL_GREEN);

    char b[10];
    fmt_ms_or_sec(b, aether_fm1_attack_ms(g_aether.env_attack));
    draw_adsr_row(114, "K1 ATK", g_aether.env_attack, b, COL_AMBER);
    fmt_ms_or_sec(b, aether_fm1_decay_ms(g_aether.env_decay));
    draw_adsr_row(132, "K2 DEC", g_aether.env_decay, b, COL_CYAN);
    fmt_pct(b, g_aether.env_sustain, 255);
    draw_adsr_row(150, "K3 SUS", g_aether.env_sustain, b, COL_GREEN);
    fmt_ms_or_sec(b, aether_fm1_release_ms(g_aether.env_release));
    draw_adsr_row(168, "K4 REL", g_aether.env_release, b, COL_ROSE);

    draw_text(8, 192, "PRESS ENV AGAIN: VOICE & DRONE", COL_AMBER);
}

static void render_env2_band(void) {
    fill_rect(0, (int)s_band_top, 240, (int)BAND_ROWS, COL_BG);
    draw_text(8, 24, "PLAY VOICE & DRONE PLANETS", COL_GREEN);

    draw_text(8, 46, "K1 PLAY VOICE:", COL_DIM);
    draw_text(104, 46, k_voice_short[g_aether.play_voice % AETHER_VOICE_COUNT], COL_AMBER);
    draw_text(144, 46, "OCT:", COL_DIM);
    if (g_aether.octave_shift < 0) {
        draw_text(172, 46, "-", COL_CYAN);
        draw_uint(178, 46, (uint32_t)(-g_aether.octave_shift), COL_CYAN);
    } else {
        draw_text(172, 46, "+", COL_CYAN);
        draw_uint(178, 46, (uint32_t)g_aether.octave_shift, COL_CYAN);
    }

    draw_param_row(76,  "K2 DRONE LVL", avg_planet_level(),       255, COL_CYAN);
    draw_param_row(102, "K3 DRONE SEC", g_aether.drone_dur_sec,    24, COL_GREEN);
    draw_param_row(128, "K4 CUTOFF",    avg_planet_cutoff(),      255, COL_ROSE);

    draw_text(8, 160, "PRESS SEL: TRIGGER TIMED DRONE", COL_AMBER);
    draw_text(8, 175, "HOLD KEY + SEL: TUNE DRONE KEY", COL_DIM);
    draw_text(8, 190, "PRESS ENV: HOME   HOLD ARP: ZEN", COL_DIM);
}

static void render_diag_band(void) {
    struct fm1_audio_stats astats;
    memset(&astats, 0, sizeof astats);
    fm1_audio_stats_read(&astats);

    fill_rect(0, (int)s_band_top, 240, (int)BAND_ROWS, COL_BG);
    draw_text(8, 22, "AETHER-FM1 SYSTEM & OVERLOAD", COL_GREEN);

    draw_text(8, 42,  "STATIC SRAM:", COL_DIM);
    draw_uint(110, 42, (uint32_t)aether_fm1_static_ram_bytes(), COL_CYAN);
    draw_text(154, 42, "B", COL_DIM);

    draw_text(8, 60,  "AUDIO BLOCKS:", COL_DIM);
    draw_uint(110, 60, astats.blocks, COL_TEXT);

    draw_text(8, 78,  "OVERRUNS:", COL_DIM);
    draw_uint(110, 78, astats.overruns, astats.overruns ? COL_ROSE : COL_GREEN);

    draw_text(8, 96,  "VOICES / GRN:", COL_DIM);
    draw_uint(110, 96, g_aether.active_voices, COL_AMBER);
    draw_text(124, 96, "/", COL_DIM);
    draw_uint(134, 96, g_aether.active_grains, COL_INDIGO);

    draw_text(8, 114, "CPU LOAD:", COL_DIM);
    draw_uint(110, 114, g_aether.cpu_load_pct, g_aether.cpu_load_pct > 70 ? COL_ROSE : COL_CYAN);
    draw_text(128, 114, "%", COL_DIM);

    draw_text(8, 132, "BATTERY ADC:", COL_DIM);
    draw_uint(110, 132, s_last_battery, COL_GREEN);

    draw_param_row(156, "K3 SHIM AMT", g_aether.shimmer_amount, 255, COL_GREEN);
    draw_param_row(178, "K4 ECO SEND", g_aether.frip_eco_send,  255, COL_ROSE);
}

/* ============================================================================
 * FLASH PERSISTENCE (COMPACT SNAPSHOT IN USER FLASH SECTOR 0)
 * ============================================================================ */

#define AETHER_FLASH_MAGIC 0xAE74E206U

typedef struct {
    uint32_t magic;
    uint32_t zen_seed;
    uint8_t preset_id, scale, play_voice, gravity_q6;
    uint8_t time_scale_q6, friction, shimmer_mix, shimmer_decay;
    uint8_t shimmer_amount, shimmer_freeze, frip_rec, frip_decay;
    uint8_t frip_mix, frip_eco_send, frip_half_speed, frip_reverse;
    uint8_t frip_loop_scale;
    int8_t transpose_semi;
    uint8_t drone_dur_sec;
    uint8_t chorus_mix;
    uint8_t pp_mix, pp_time, pp_feedback, reserved;
    uint8_t env_attack, env_decay, env_sustain, env_release;
    uint32_t checksum;
} aether_flash_record_t;

static uint32_t record_checksum(const aether_flash_record_t *r) {
    const uint8_t *p = (const uint8_t *)r;
    uint32_t h = 2166136261U;
    for (size_t i = 0; i < sizeof(*r) - sizeof(r->checksum); ++i) {
        h ^= p[i];
        h *= 16777619U;
    }
    return h;
}

int aether_ui_save_flash(void) {
    if (fm1_flash_size() < FM1_FLASH_SECTOR_BYTES) return -1;
    aether_flash_record_t rec;
    memset(&rec, 0, sizeof rec);
    rec.magic = AETHER_FLASH_MAGIC;
    rec.zen_seed = g_aether.zen_seed;
    rec.preset_id = g_aether.preset_id;
    rec.scale = g_aether.scale;
    rec.play_voice = g_aether.play_voice;
    rec.gravity_q6 = g_aether.gravity_q6;
    rec.time_scale_q6 = g_aether.time_scale_q6;
    rec.friction = g_aether.friction;
    rec.shimmer_mix = g_aether.shimmer_mix;
    rec.shimmer_decay = g_aether.shimmer_decay;
    rec.shimmer_amount = g_aether.shimmer_amount;
    rec.shimmer_freeze = g_aether.shimmer_freeze;
    rec.frip_rec = g_aether.frip_rec;
    rec.frip_decay = g_aether.frip_decay;
    rec.frip_mix = g_aether.frip_mix;
    rec.frip_eco_send = g_aether.frip_eco_send;
    rec.frip_half_speed = g_aether.frip_half_speed;
    rec.frip_reverse = g_aether.frip_reverse;
    rec.frip_loop_scale = g_aether.frip_loop_scale;
    rec.transpose_semi = g_aether.transpose_semi;
    rec.drone_dur_sec = g_aether.drone_dur_sec;
    rec.chorus_mix = g_aether.chorus_mix;
    rec.pp_mix = g_aether.pp_mix;
    rec.pp_time = g_aether.pp_time;
    rec.pp_feedback = g_aether.pp_feedback;
    rec.env_attack = g_aether.env_attack;
    rec.env_decay = g_aether.env_decay;
    rec.env_sustain = g_aether.env_sustain;
    rec.env_release = g_aether.env_release;
    rec.checksum = record_checksum(&rec);

    if (fm1_flash_erase(0U) != FM1_FLASH_OK) return -1;
    if (fm1_flash_write(0U, &rec, sizeof rec) != FM1_FLASH_OK) return -1;
    show_toast("FLASH SAVED!");
    return 0;
}

int aether_ui_load_flash(void) {
    if (fm1_flash_size() < FM1_FLASH_SECTOR_BYTES) return -1;
    aether_flash_record_t rec;
    if (fm1_flash_read(0U, &rec, sizeof rec) != FM1_FLASH_OK) return -1;
    if (rec.magic != AETHER_FLASH_MAGIC || rec.checksum != record_checksum(&rec)) return -1;

    if (rec.zen_seed != 0U) aether_fm1_randomize_meditative(rec.zen_seed);
    else aether_fm1_load_preset(rec.preset_id);
    g_aether.scale = rec.scale % AETHER_SCALE_COUNT;
    g_aether.play_voice = rec.play_voice % AETHER_VOICE_COUNT;
    g_aether.gravity_q6 = rec.gravity_q6;
    g_aether.time_scale_q6 = rec.time_scale_q6;
    g_aether.friction = rec.friction;
    g_aether.shimmer_mix = rec.shimmer_mix;
    g_aether.shimmer_decay = rec.shimmer_decay;
    g_aether.shimmer_amount = rec.shimmer_amount;
    g_aether.shimmer_freeze = rec.shimmer_freeze ? 1U : 0U;
    g_aether.frip_rec = rec.frip_rec ? 1U : 0U;
    g_aether.frip_decay = rec.frip_decay > 242U ? 242U : rec.frip_decay;
    g_aether.frip_mix = rec.frip_mix;
    g_aether.frip_eco_send = rec.frip_eco_send;
    g_aether.frip_half_speed = rec.frip_half_speed ? 1U : 0U;
    g_aether.frip_reverse = rec.frip_reverse ? 1U : 0U;
    g_aether.frip_loop_scale = rec.frip_loop_scale < 64U ? 64U : rec.frip_loop_scale;
    g_aether.transpose_semi = rec.transpose_semi;
    g_aether.drone_dur_sec = (rec.drone_dur_sec >= 4U && rec.drone_dur_sec <= 24U) ? rec.drone_dur_sec : 10U;
    g_aether.chorus_mix = rec.chorus_mix;
    g_aether.pp_mix = rec.pp_mix;
    g_aether.pp_time = rec.pp_time < 32U ? 152U : rec.pp_time;
    g_aether.pp_feedback = rec.pp_feedback > 216U ? 216U : rec.pp_feedback;
    g_aether.env_attack = rec.env_attack;
    g_aether.env_decay = rec.env_decay;
    g_aether.env_sustain = rec.env_sustain;
    g_aether.env_release = rec.env_release;
    return 0;
}

/* ============================================================================
 * ENCODER ACTION HELPERS (1-TO-1 WITH FM-1 FACEPLATE)
 * ============================================================================ */

static int step_sign(int16_t d) {
    return d > 0 ? 1 : (d < 0 ? -1 : 0);
}

static void cycle_selected_object(int dir) {
    uint8_t n = total_selectable_objects();
    int next = ((int)s_selected_obj + dir) % (int)n;
    if (next < 0) next += (int)n;
    s_selected_obj = (uint8_t)next;
    char msg[18] = "OBJ ";
    format_obj_tag(msg + 4);
    show_toast(msg);
}

static void toggle_selected_mute(void) {
    uint8_t kind = 0, idx = 0;
    decode_selected_obj(&kind, &idx);
    uint8_t muted = 0;
    if (kind == 0 && idx < g_aether.num_planets) {
        g_aether.planets[idx].muted = (uint8_t)!g_aether.planets[idx].muted;
        muted = g_aether.planets[idx].muted;
    } else if (kind == 1 && idx < g_aether.num_nebulas) {
        g_aether.nebulas[idx].muted = (uint8_t)!g_aether.nebulas[idx].muted;
        muted = g_aether.nebulas[idx].muted;
    } else if (kind == 2 && idx < g_aether.num_resonators) {
        g_aether.resonators[idx].muted = (uint8_t)!g_aether.resonators[idx].muted;
        muted = g_aether.resonators[idx].muted;
    }
    show_toast(muted ? "OBJ MUTED" : "OBJ ACTIVE");
}

static void apply_page_knobs(int16_t k1, int16_t k2, int16_t k3, int16_t k4) {
    if (s_ui_page == AETHER_PAGE_SPACE) {
        if (k1) g_aether.gravity_q6    = (uint8_t)clamp_int((int)g_aether.gravity_q6 + k1 * 4, 0, 160);
        if (k2) g_aether.time_scale_q6 = (uint8_t)clamp_int((int)g_aether.time_scale_q6 + k2 * 4, 12, 160);
        if (k3) aether_fm1_cycle_chord(step_sign(k3));
        if (k4) g_aether.friction      = (uint8_t)clamp_int((int)g_aether.friction + k4 * 2, 0, 64);
    } else if (s_ui_page == AETHER_PAGE_FX) {
        if (k1) g_aether.shimmer_mix   = (uint8_t)clamp_int((int)g_aether.shimmer_mix + k1 * 8, 0, 255);
        if (k2) g_aether.shimmer_decay = (uint8_t)clamp_int((int)g_aether.shimmer_decay + k2 * 6, 32, 248);
        if (k3) g_aether.frip_mix      = (uint8_t)clamp_int((int)g_aether.frip_mix + k3 * 8, 0, 255);
        if (k4) g_aether.frip_decay    = (uint8_t)clamp_int((int)g_aether.frip_decay + k4 * 6, 40, 242);
    } else if (s_ui_page == AETHER_PAGE_FX2) {
        if (k1) g_aether.chorus_mix  = (uint8_t)clamp_int((int)g_aether.chorus_mix + k1 * 8, 0, 255);
        if (k2) g_aether.pp_mix      = (uint8_t)clamp_int((int)g_aether.pp_mix + k2 * 8, 0, 255);
        if (k3) g_aether.pp_time     = (uint8_t)clamp_int((int)g_aether.pp_time + k3 * 6, 32, 255);
        if (k4) g_aether.pp_feedback = (uint8_t)clamp_int((int)g_aether.pp_feedback + k4 * 6, 0, 216);
    } else if (s_ui_page == AETHER_PAGE_LFO) {
        if (k1) g_aether.frip_loop_scale = (uint8_t)clamp_int((int)g_aether.frip_loop_scale + k1 * 8, 64, 255);
        if (k2) g_aether.frip_half_speed = k2 > 0 ? 1U : 0U;
        if (k3) g_aether.frip_reverse    = k3 > 0 ? 1U : 0U;
        if (k4) g_aether.shimmer_freeze  = k4 > 0 ? 1U : 0U;
    } else if (s_ui_page == AETHER_PAGE_ENV) {
        if (k1) g_aether.env_attack  = (uint8_t)clamp_int((int)g_aether.env_attack  + k1 * 8, 0, 255);
        if (k2) g_aether.env_decay   = (uint8_t)clamp_int((int)g_aether.env_decay   + k2 * 8, 0, 255);
        if (k3) g_aether.env_sustain = (uint8_t)clamp_int((int)g_aether.env_sustain + k3 * 8, 0, 255);
        if (k4) g_aether.env_release = (uint8_t)clamp_int((int)g_aether.env_release + k4 * 8, 0, 255);
    } else if (s_ui_page == AETHER_PAGE_ENV2) {
        if (k1) {
            int v = ((int)g_aether.play_voice + step_sign(k1)) % AETHER_VOICE_COUNT;
            if (v < 0) v += AETHER_VOICE_COUNT;
            g_aether.play_voice = (uint8_t)v;
            aether_fm1_apply_voice_adsr(g_aether.play_voice);
        }
        if (k2) {
            for (unsigned i = 0; i < g_aether.num_planets; ++i)
                g_aether.planets[i].level = (uint8_t)clamp_int((int)g_aether.planets[i].level + k2 * 8, 0, 255);
        }
        if (k3) {
            g_aether.drone_dur_sec = (uint8_t)clamp_int((int)g_aether.drone_dur_sec + step_sign(k3) * 2, 4, 24);
        }
        if (k4) {
            for (unsigned i = 0; i < g_aether.num_planets; ++i)
                g_aether.planets[i].cutoff = (uint8_t)clamp_int((int)g_aether.planets[i].cutoff + k4 * 8, 0, 255);
        }
    } else if (s_ui_page == AETHER_PAGE_EDIT) {
        uint8_t kind = 0, idx = 0;
        decode_selected_obj(&kind, &idx);
        if (kind == 0 && idx < g_aether.num_planets) {
            aether_planet_t *p = &g_aether.planets[idx];
            if (k1 || k2) {
                aether_fm1_nudge_planet(idx, k1 * 4, k2 * 4);
                /* Keep inside visible canvas above knob bar */
                if (p->y > (194 << 8)) p->y = (194 << 8);
            }
            if (k3) p->mass_q8 = (int16_t)clamp_int((int)p->mass_q8 + k3 * 24, 64, 768);
            if (k4) p->cutoff  = (uint8_t)clamp_int((int)p->cutoff + k4 * 8, 0, 255);
        } else if (kind == 1 && idx < g_aether.num_nebulas) {
            aether_nebula_t *n = &g_aether.nebulas[idx];
            if (k1) n->x = (int32_t)clamp_int((n->x >> 8) + k1 * 4, 24, 216) << 8;
            if (k2) n->y = (int32_t)clamp_int((n->y >> 8) + k2 * 4, 28, 190) << 8;
            if (k3) n->radius  = (uint16_t)clamp_int((int)n->radius + k3 * 2, 18, 64);
            if (k4) n->density = (uint8_t)clamp_int((int)n->density + k4, 1, 16);
        } else if (idx < g_aether.num_resonators) {
            aether_resonator_t *r = &g_aether.resonators[idx];
            if (k1) {
                int dx = k1 * 4;
                int x1 = (r->x1 >> 8) + dx, x2 = (r->x2 >> 8) + dx;
                if (x1 >= 12 && x1 <= 228 && x2 >= 12 && x2 <= 228) {
                    r->x1 = (int32_t)x1 << 8;
                    r->x2 = (int32_t)x2 << 8;
                }
            }
            if (k2) {
                int dy = k2 * 4;
                int y1 = (r->y1 >> 8) + dy, y2 = (r->y2 >> 8) + dy;
                if (y1 >= 22 && y1 <= 194 && y2 >= 22 && y2 <= 194) {
                    r->y1 = (int32_t)y1 << 8;
                    r->y2 = (int32_t)y2 << 8;
                }
            }
            if (k3) aether_fm1_rotate_resonator(idx, k3);
            if (k4) r->harmonicity_q4 = (uint8_t)clamp_int((int)r->harmonicity_q4 + k4 * 4, 8, 96);
        }
    } else {
        /* GLO / DIAG page */
        if (k1) {
            int sc = ((int)g_aether.scale + step_sign(k1)) % AETHER_SCALE_COUNT;
            if (sc < 0) sc += AETHER_SCALE_COUNT;
            g_aether.scale = (uint8_t)sc;
        }
        if (k2) {
            int pr = ((int)g_aether.preset_id + step_sign(k2)) % AETHER_PRESET_COUNT;
            if (pr < 0) pr += AETHER_PRESET_COUNT;
            aether_fm1_load_preset((uint8_t)pr);
            clamp_selected_obj();
            show_toast(k_preset_toast[g_aether.preset_id % AETHER_PRESET_COUNT]);
        }
        if (k3) g_aether.shimmer_amount = (uint8_t)clamp_int((int)g_aether.shimmer_amount + k3 * 8, 0, 255);
        if (k4) g_aether.frip_eco_send  = (uint8_t)clamp_int((int)g_aether.frip_eco_send + k4 * 8, 0, 255);
    }
}

/* ============================================================================
 * CONTROL TASK ENTRY POINTS (HARDWARE PANEL + MIDI + BAND DMA)
 * ============================================================================ */

void aether_ui_init(void) {
    fm1_controls_init();
    for (unsigned i = 0; i < 41U; ++i) fm1_led_set(i, 0);
    fm1_screen_init();
    aether_fm1_init();
    (void)aether_ui_load_flash();
    s_cur_band = 0;
    s_ui_page = AETHER_PAGE_SPACE;
    s_selected_obj = 0;
    s_prev_keys = 0;
    s_prev_buttons = 0;
    s_arp_led_ticks = 0;
    s_arp_press_ms = 0;
    s_arp_long_fired = 0;
    s_zen_count = 1U;
    s_toast_ticks = 0;
    s_toast_msg[0] = '\0';
    s_last_phys_ms = fm1_millis();
}

static void trigger_zen_random(uint32_t now) {
    s_zen_count++;
    uint32_t seed = now ^ (g_aether.sim_ticks * 2654435761U) ^ g_aether.prng_state ^ (s_zen_count * 0x9E3779B9U);
    if (seed == 0U) seed = 0xAE741978U;
    aether_fm1_randomize_meditative(seed);
    clamp_selected_obj();
    s_arp_led_ticks = 18U;
    char msg[18];
    strcpy(msg, "ZEN ");
    strcat(msg, k_scale_short[g_aether.scale % AETHER_SCALE_COUNT]);
    strcat(msg, " ");
    strcat(msg, k_voice_short[g_aether.play_voice % AETHER_VOICE_COUNT]);
    show_toast(msg);
}

void aether_ui_control_tick(void) {
    struct fm1_controls ctrl;
    fm1_controls_read(&ctrl);
    s_last_battery = ctrl.battery;
    uint32_t now = fm1_millis();

    /* Physical MASTER potentiometer (ADC 0..1023 -> 0..127) with +/-6 count hysteresis
     * to completely eliminate analog ADC jitter / zipper noise */
    if (ctrl.knob <= 1023U) {
        int diff = (int)ctrl.knob - (int)s_last_knob_adc;
        if (!s_knob_init || diff >= 6 || diff <= -6 || ctrl.knob < 8U || ctrl.knob > 1015U) {
            s_knob_init = 1U;
            s_last_knob_adc = ctrl.knob;
            uint8_t master = (uint8_t)(ctrl.knob >> 3);
            if (master < 4U) master = 0U;
            g_aether.master_level = master;
        }
    }

    /* 1. 27 physical piano keys: full polyphonic true 4-stage ADSR!
     *    - Key down: Attack -> Decay -> holds at Sustain level while key is held
     *    - Key up:   Release tail to pure silence
     *    - Press SEL while holding a key to trigger a Manual Timed Drone on that key's pitch */
    uint32_t new_keys = ctrl.keys & ~s_prev_keys;
    uint32_t rel_keys = s_prev_keys & ~ctrl.keys;
    for (uint8_t k = 0; k < 27U; ++k) {
        if (new_keys & (1U << k)) {
            aether_fm1_play_key(k);
            s_held_key_idx = k;
        }
        if (rel_keys & (1U << k)) {
            aether_fm1_release_key(k);
        }
        fm1_led_set(14U + k, (ctrl.keys & (1U << k)) != 0);
    }
    s_prev_keys = ctrl.keys;

    /* 2. 14 panel buttons matching the exact FM-1 faceplate */
    uint32_t pressed = ctrl.buttons & ~s_prev_buttons;
    uint32_t released = s_prev_buttons & ~ctrl.buttons;
    uint32_t held = ctrl.buttons;
    s_prev_buttons = ctrl.buttons;

    /* Page navigation buttons (upper row + HOME) */
    if (pressed & (1U << BTN_HOME)) s_ui_page = AETHER_PAGE_SPACE;
    if (pressed & (1U << BTN_FX)) {
        if (s_ui_page == AETHER_PAGE_FX) s_ui_page = AETHER_PAGE_FX2;
        else if (s_ui_page == AETHER_PAGE_FX2) s_ui_page = AETHER_PAGE_SPACE;
        else s_ui_page = AETHER_PAGE_FX;
    }
    if (pressed & (1U << BTN_LFO))  s_ui_page = (s_ui_page == AETHER_PAGE_LFO)  ? AETHER_PAGE_SPACE : AETHER_PAGE_LFO;
    if (pressed & (1U << BTN_ENV)) {
        if (s_ui_page == AETHER_PAGE_ENV) s_ui_page = AETHER_PAGE_ENV2;
        else if (s_ui_page == AETHER_PAGE_ENV2) s_ui_page = AETHER_PAGE_SPACE;
        else s_ui_page = AETHER_PAGE_ENV;
    }
    if (pressed & (1U << BTN_EDIT)) s_ui_page = (s_ui_page == AETHER_PAGE_EDIT) ? AETHER_PAGE_SPACE : AETHER_PAGE_EDIT;
    if (pressed & (1U << BTN_GLO))  s_ui_page = (s_ui_page == AETHER_PAGE_DIAG) ? AETHER_PAGE_SPACE : AETHER_PAGE_DIAG;

    /* SEL button:
     *   - Holding EDIT + SEL: mute/unmute selected object
     *   - On EDIT page: cycle selected object
     *   - On HOME/FX/LFO/ENV/GLO: manually trigger timed Drone Swell (tuned to held key if pressed!) */
    if (pressed & (1U << BTN_SEL)) {
        if (held & (1U << BTN_EDIT)) {
            toggle_selected_mute();
        } else if (s_ui_page == AETHER_PAGE_EDIT) {
            cycle_selected_object(1);
        } else if (g_aether.drone_hold_ticks > 0U) {
            aether_fm1_release_drone();
            show_toast("DRONE FADE OUT");
        } else {
            uint8_t drone_midi = (ctrl.keys != 0U) ? aether_fm1_key_to_midi(s_held_key_idx) : 0U;
            aether_fm1_trigger_drone(drone_midi);
            char msg[18] = "DRONE ";
            fmt_uint(msg + 6, g_aether.drone_dur_sec);
            strcat(msg, "S");
            show_toast(msg);
        }
    }

    /* Direct live performance buttons */
    if (pressed & (1U << BTN_PLAY)) {
        g_aether.sim_playing = (uint8_t)!g_aether.sim_playing;
        if (!g_aether.sim_playing) {
            aether_fm1_release_drone();
            show_toast("STILLNESS");
        } else {
            show_toast("SPACE RUN");
        }
    }
    if (pressed & (1U << BTN_REC)) {
        g_aether.frip_rec = (uint8_t)!g_aether.frip_rec;
        show_toast(g_aether.frip_rec ? "TAPE OVERDUB" : "TAPE HOLD");
    }
    if (pressed & (1U << BTN_ARP)) {
        if (held & (1U << BTN_HOME)) {
            trigger_zen_random(now);
            s_arp_long_fired = 1U;
        } else {
            s_arp_press_ms = now;
            s_arp_long_fired = 0U;
        }
    }
    if ((held & (1U << BTN_ARP)) && !s_arp_long_fired && (uint32_t)(now - s_arp_press_ms) >= 480U) {
        trigger_zen_random(now);
        s_arp_long_fired = 1U;
    }
    if (released & (1U << BTN_ARP)) {
        if (!s_arp_long_fired) {
            aether_fm1_kinetic_pulse();
            s_arp_led_ticks = 8U;
            show_toast("KINETIC PULSE");
        }
        s_arp_long_fired = 0U;
    }
    if (pressed & (1U << BTN_SEQ)) {
        g_aether.shimmer_freeze = (uint8_t)!g_aether.shimmer_freeze;
        show_toast(g_aether.shimmer_freeze ? "SHIMMER FREEZE" : "FREEZE OFF");
    }
    if (pressed & (1U << BTN_OCT_DOWN)) {
        if (g_aether.octave_shift > -2) g_aether.octave_shift--;
    }
    if (pressed & (1U << BTN_OCT_UP)) {
        if (g_aether.octave_shift < 2) g_aether.octave_shift++;
    }
    if (pressed & (1U << BTN_SAVE)) {
        if (held & (1U << BTN_HOME)) {
            if (aether_ui_save_flash() != 0) show_toast("FLASH ERR");
        } else {
            aether_fm1_wipe_tape();
            show_toast("TAPE WIPED");
        }
    }

    /* 3. Always-active left encoders: SELECT, ALGORITHM, PRESETS */
    if (ctrl.encoders[ENC_SELECT]) {
        cycle_selected_object(step_sign(ctrl.encoders[ENC_SELECT]));
    }
    if (ctrl.encoders[ENC_ALGORITHM]) {
        int sc = ((int)g_aether.scale + step_sign(ctrl.encoders[ENC_ALGORITHM])) % AETHER_SCALE_COUNT;
        if (sc < 0) sc += AETHER_SCALE_COUNT;
        g_aether.scale = (uint8_t)sc;
        char msg[18] = "SCALE: ";
        strcpy(msg + 7, k_scale_short[g_aether.scale]);
        show_toast(msg);
    }
    if (ctrl.encoders[ENC_PRESETS]) {
        int pr = ((int)g_aether.preset_id + step_sign(ctrl.encoders[ENC_PRESETS])) % AETHER_PRESET_COUNT;
        if (pr < 0) pr += AETHER_PRESET_COUNT;
        aether_fm1_load_preset((uint8_t)pr);
        clamp_selected_obj();
        show_toast(k_preset_toast[g_aether.preset_id % AETHER_PRESET_COUNT]);
    }

    /* 4. Context-sensitive KNOB 1..4 (encoders[2..5]) matching bottom LCD tiles */
    if (ctrl.encoders[ENC_KNOB1] || ctrl.encoders[ENC_KNOB2] ||
        ctrl.encoders[ENC_KNOB3] || ctrl.encoders[ENC_KNOB4]) {
        apply_page_knobs(ctrl.encoders[ENC_KNOB1], ctrl.encoders[ENC_KNOB2],
                         ctrl.encoders[ENC_KNOB3], ctrl.encoders[ENC_KNOB4]);
    }

    /* Update all 14 panel button LEDs */
    fm1_led_set(BTN_OCT_DOWN, g_aether.octave_shift < 0);
    fm1_led_set(BTN_OCT_UP,   g_aether.octave_shift > 0);
    fm1_led_set(BTN_HOME,     s_ui_page == AETHER_PAGE_SPACE);
    fm1_led_set(BTN_FX,       s_ui_page == AETHER_PAGE_FX || s_ui_page == AETHER_PAGE_FX2);
    fm1_led_set(BTN_LFO,      s_ui_page == AETHER_PAGE_LFO || g_aether.frip_half_speed || g_aether.frip_reverse);
    fm1_led_set(BTN_ENV,      s_ui_page == AETHER_PAGE_ENV || s_ui_page == AETHER_PAGE_ENV2);
    fm1_led_set(BTN_EDIT,     s_ui_page == AETHER_PAGE_EDIT);
    fm1_led_set(BTN_GLO,      s_ui_page == AETHER_PAGE_DIAG);
    fm1_led_set(BTN_SEL,      s_ui_page == AETHER_PAGE_EDIT || g_aether.drone_hold_ticks > 0U);
    fm1_led_set(BTN_PLAY,     g_aether.sim_playing);
    fm1_led_set(BTN_REC,      g_aether.frip_rec);
    fm1_led_set(BTN_ARP,      s_arp_led_ticks > 0U);
    fm1_led_set(BTN_SEQ,      g_aether.shimmer_freeze);
    fm1_led_set(BTN_SAVE,     s_toast_ticks > 0U && s_toast_msg[0] == 'F');

    /* 5. Step 2D physics at bounded 30 Hz (~33 ms interval) on control task */
    if ((uint32_t)(now - s_last_phys_ms) >= 33U) {
        s_last_phys_ms = now;
        aether_fm1_physics_step();
        if (s_toast_ticks) s_toast_ticks--;
        if (s_arp_led_ticks) s_arp_led_ticks--;

        uint32_t est = 7U + (uint32_t)g_aether.num_planets * 2U
                          + (uint32_t)g_aether.active_voices * 2U
                          + (uint32_t)g_aether.active_grains * 2U;
        if (est > 99U) est = 99U;
        g_aether.cpu_load_pct = (uint8_t)est;
    }

    /* 6. Submit 1 non-blocking 240x16 DMA band paced at ~22 FPS (every 3 ms)
     *    so SPI LCD DMA never competes with audio DMA on the internal SRAM bus! */
    if ((uint32_t)(now - s_last_band_ms) >= 3U && fm1_screen_pending() == 0) {
        s_last_band_ms = now;
        knob_tile_t tiles[4];
        build_page_tiles(tiles);

        s_band_top = (unsigned)s_cur_band * BAND_ROWS;
        if (s_ui_page == AETHER_PAGE_SPACE || s_ui_page == AETHER_PAGE_EDIT) {
            render_space_canvas();
        } else if (s_ui_page == AETHER_PAGE_FX) {
            render_fx_band();
        } else if (s_ui_page == AETHER_PAGE_FX2) {
            render_fx2_band();
        } else if (s_ui_page == AETHER_PAGE_LFO) {
            render_lfo_band();
        } else if (s_ui_page == AETHER_PAGE_ENV) {
            render_env_band();
        } else if (s_ui_page == AETHER_PAGE_ENV2) {
            render_env2_band();
        } else {
            render_diag_band();
        }
        render_top_hud();
        render_knob_footer(tiles);

        (void)fm1_screen_submit(0, s_band_top, FM1_SCREEN_WIDTH, BAND_ROWS, s_band, FM1_SCREEN_WIDTH * BAND_ROWS);
        s_cur_band = (uint8_t)((s_cur_band + 1U) % BAND_COUNT);
    }
}

void aether_ui_handle_midi(const uint8_t *msg, size_t bytes) {
    if (!msg || bytes < 2U) return;
    uint8_t status = msg[0] & 0xF0U;
    if (status == 0x90U && bytes >= 3U && msg[2] > 0U) {
        aether_fm1_note_on(msg[1], msg[2], 1);
    } else if (status == 0x80U || (status == 0x90U && bytes >= 3U && msg[2] == 0U)) {
        aether_fm1_note_off(msg[1]);
    } else if (status == 0xB0U && bytes >= 3U) {
        if (msg[1] == 1U)  g_aether.shimmer_mix = (uint8_t)(msg[2] << 1);
        if (msg[1] == 64U) g_aether.shimmer_freeze = msg[2] >= 64U ? 1U : 0U;
    }
}
