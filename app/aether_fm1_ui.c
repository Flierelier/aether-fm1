/* SPDX-License-Identifier: GPL-3.0-only WITH GPL-3.0-linking-exception
 * AETHER-FM1 — 240x240 RGB565 Band-DMA Spatial Renderer & Tactile Panel Controller
 *
 * Renders 1 non-blocking 16-row DMA band (240x16 = 7,680 B) per control tick so
 * SPI LCD transfers NEVER interfere with real-time audio rendering!
 */
#include "aether_fm1_ui.h"
#include "aether_fm1_dsp.h"
#include <string.h>

/* Physical FM-1 panel button indices (matching M-VAVE FM-1 board wiring in fm1_input.h) */
enum {
    BTN_OCT_DOWN = 0,
    BTN_OCT_UP   = 1,
    BTN_FX       = 2,
    BTN_SCL      = 3,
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
static uint8_t s_selected_obj; /* 0..2 planets, 3..6 resonators */
static uint32_t s_prev_keys;
static uint32_t s_prev_buttons;
static uint32_t s_last_phys_ms;
static uint16_t s_last_battery;
static uint8_t s_flash_msg_ticks;

/* Compact 5x7 uppercase bitmap font (digits 0-9, A-Z, basic symbols) */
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
        ++cnt; ++y;
        if (err < 0) err += 2 * y + 1;
        else { --x; err += 2 * (y - x + 1); }
    }
}

static void fill_circle(int cx, int cy, int r, uint16_t col) {
    if (r <= 0 || cy + r < (int)s_band_top || cy - r >= (int)(s_band_top + BAND_ROWS)) return;
    for (int dy = -r; dy <= r; ++dy) {
        int py = cy + dy;
        if (py < (int)s_band_top || py >= (int)(s_band_top + BAND_ROWS)) continue;
        for (int dx = -r; dx <= r; ++dx) {
            if (dx * dx + dy * dy <= r * r) put_px(cx + dx, py, col);
        }
    }
}

static void draw_text(int x, int y, const char *s, uint16_t fg) {
    if (!s || y + 7 <= (int)s_band_top || y >= (int)(s_band_top + BAND_ROWS)) return;
    for (; *s; ++s, x += 6) {
        char c = *s;
        if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
        const uint8_t *g = NULL;
        static const uint8_t g_dot[5]   = {0,0,0x60,0x60,0};
        static const uint8_t g_col[5]   = {0,0,0x36,0x36,0};
        static const uint8_t g_sl[5]    = {0x60,0x18,0x06,0x01,0};
        static const uint8_t g_dash[5]  = {0x08,0x08,0x08,0x08,0x08};
        static const uint8_t g_pct[5]   = {0x63,0x13,0x08,0x64,0x63};
        if (c >= '0' && c <= '9') g = s_font[c - '0'];
        else if (c >= 'A' && c <= 'Z') g = s_font[10 + (c - 'A')];
        else if (c == '.') g = g_dot;
        else if (c == ':') g = g_col;
        else if (c == '/') g = g_sl;
        else if (c == '-') g = g_dash;
        else if (c == '%') g = g_pct;
        if (!g) continue;
        for (int col = 0; col < 5; ++col) {
            uint8_t bits = g[col];
            for (int row = 0; row < 7; ++row) {
                if (bits & (1U << row)) put_px(x + col, y + row, fg);
            }
        }
    }
}

static void draw_uint(int x, int y, uint32_t v, uint16_t fg) {
    char buf[12];
    int i = 0;
    if (v == 0) { buf[i++] = '0'; }
    else {
        char tmp[12]; int k = 0;
        while (v && k < 10) { tmp[k++] = (char)('0' + (v % 10U)); v /= 10U; }
        while (k > 0) buf[i++] = tmp[--k];
    }
    buf[i] = '\0';
    draw_text(x, y, buf, fg);
}

/* Integer cos/sin lookup from 0..255 angle -> -127..+127 */
static int8_t fast_cos8(uint8_t a) {
    /* Quarter-wave triangle-parabolic approx for UI orbits */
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
 * PAGE RENDERERS (CALLED ONCE PER 16-ROW BAND)
 * ============================================================================ */

static const char *const k_scale_short[AETHER_SCALE_COUNT] = {
    "LYD", "DOR", "PEN", "HIR", "JST", "MIC"
};
static const char *const k_voice_short[AETHER_VOICE_COUNT] = {
    "FELT", "FRIP", "HARP", "CHOR"
};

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

static void render_space_band(void) {
    fill_rect(0, (int)s_band_top, 240, (int)BAND_ROWS, COL_BG);

    /* Subtle horizontal harmonic elevation grid lines (every 20px) */
    for (int gy = 24; gy <= 216; gy += 24) {
        if (gy >= (int)s_band_top && gy < (int)(s_band_top + BAND_ROWS)) {
            uint16_t gc = (gy == 72 || gy == 120 || gy == 168) ? COL_GRID_RT : COL_GRID;
            fill_rect(0, gy, 240, 1, gc);
        }
    }

    /* Frippertronics rotating dual asynchronous tape orbits */
    if (g_aether.frip_enabled) {
        draw_circle(120, 120, 74, g_aether.frip_rec ? 0x3884 : 0x2943, 1);
        draw_circle(120, 120, 86, 0x09AD, 1);

        /* Orbiting tape memory beads */
        for (unsigned i = 0; i < AETHER_TAPE_BEADS; ++i) {
            if (!g_aether.tape_beads[i].active) continue;
            int bxL = 120 + (fast_cos8(g_aether.tape_beads[i].angle_l) * 74) / 127;
            int byL = 120 + (fast_sin8(g_aether.tape_beads[i].angle_l) * 74) / 127;
            int bxR = 120 + (fast_cos8(g_aether.tape_beads[i].angle_r) * 86) / 127;
            int byR = 120 + (fast_sin8(g_aether.tape_beads[i].angle_r) * 86) / 127;
            fill_rect(bxL - 1, byL - 1, 2, 2, g_aether.tape_beads[i].color565);
            put_px(bxR, byR, COL_CYAN);
        }

        /* Moving L & R playhead dots */
        int hxL = 120 + (fast_cos8(g_aether.tape_head_l) * 74) / 127;
        int hyL = 120 + (fast_sin8(g_aether.tape_head_l) * 74) / 127;
        fill_circle(hxL, hyL, 2, g_aether.frip_rec ? COL_ROSE : COL_AMBER);

        int hxR = 120 + (fast_cos8(g_aether.tape_head_r) * 86) / 127;
        int hyR = 120 + (fast_sin8(g_aether.tape_head_r) * 86) / 127;
        fill_circle(hxR, hyR, 2, COL_CYAN);
    }

    /* Granular Nebulas */
    for (unsigned i = 0; i < g_aether.num_nebulas; ++i) {
        const aether_nebula_t *n = &g_aether.nebulas[i];
        int nx = n->x >> 8, ny = n->y >> 8;
        draw_circle(nx, ny, (int)n->radius, n->color565, 1);
        draw_circle(nx, ny, (int)(n->radius >> 1), 0x3190, 1);
        if (n->energy > 40) {
            draw_circle(nx, ny, (int)n->radius - 3, COL_INDIGO, 0);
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
        if (s_selected_obj == i) draw_circle(px, py, (int)p->radius + 3, COL_WHITE, 0);
    }

    /* Resonator Lines (with physical midpoint pluck vibration!) */
    for (unsigned i = 0; i < g_aether.num_resonators; ++i) {
        const aether_resonator_t *r = &g_aether.resonators[i];
        int x1 = r->x1 >> 8, y1 = r->y1 >> 8;
        int x2 = r->x2 >> 8, y2 = r->y2 >> 8;
        uint16_t col = r->muted ? COL_DIM : (r->vibration > 50 ? COL_WHITE : r->color565);
        if (r->vibration > 12) {
            int mx = (x1 + x2) >> 1;
            int my = (y1 + y2) >> 1;
            int disp = (fast_sin8(r->vib_phase) * (int)r->vibration) >> 11;
            draw_line(x1, y1, mx, my + disp, col);
            draw_line(mx, my + disp, x2, y2, col);
        } else {
            draw_line(x1, y1, x2, y2, col);
        }
        fill_circle(x1, y1, 2, r->color565);
        fill_circle(x2, y2, 2, r->color565);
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

    /* Top HUD (rows 0..15) */
    if (s_band_top == 0) {
        fill_rect(0, 0, 240, 15, COL_HUD_BG);
        draw_text(4, 4, k_scale_short[g_aether.scale % AETHER_SCALE_COUNT], COL_CYAN);
        draw_text(28, 4, chord_label(g_aether.transpose_semi), COL_AMBER);
        draw_text(52, 4, k_voice_short[g_aether.play_voice % AETHER_VOICE_COUNT], COL_TEXT);
        draw_text(86, 4, g_aether.frip_rec ? "REC" : "HLD", g_aether.frip_rec ? COL_ROSE : COL_AMBER);
        if (g_aether.frip_half_speed) draw_text(112, 4, "0.5", COL_INDIGO);
        if (g_aether.frip_reverse) draw_text(138, 4, "REV", COL_AMBER);
        if (g_aether.shimmer_freeze) draw_text(164, 4, "FRZ", COL_CYAN);
        if (s_flash_msg_ticks) draw_text(194, 4, "SAVED", COL_GREEN);
        else draw_text(194, 4, g_aether.sim_playing ? "RUN" : "PAU", g_aether.sim_playing ? COL_GREEN : COL_AMBER);
    }

    /* Bottom HUD (rows 224..239) */
    if (s_band_top == 224) {
        fill_rect(0, 224, 240, 16, COL_HUD_BG);
        draw_text(4, 229, "OUT", COL_DIM);
        int bar_w = (g_aether.meter_peak * 64) >> 8;
        fill_rect(26, 230, 64, 5, 0x18E3);
        fill_rect(26, 230, bar_w, 5, bar_w > 54 ? COL_AMBER : COL_GREEN);

        draw_text(98, 229, "V:", COL_DIM);
        draw_uint(110, 229, g_aether.active_voices, COL_TEXT);
        draw_text(122, 229, "G:", COL_DIM);
        draw_uint(134, 229, g_aether.active_grains, COL_INDIGO);

        draw_text(152, 229, "CPU:", COL_DIM);
        draw_uint(176, 229, g_aether.cpu_load_pct, g_aether.cpu_load_pct > 70 ? COL_ROSE : COL_CYAN);
        draw_text(196, 229, "%", COL_DIM);
        draw_text(210, 229, "FM1", COL_AMBER);
    }
}

static void draw_param_row(int y, const char *label, uint32_t val, uint32_t max_val, uint16_t col) {
    draw_text(8, y, label, COL_TEXT);
    fill_rect(104, y + 1, 96, 6, 0x18E3);
    int w = max_val ? (int)((val * 96U) / max_val) : 0;
    if (w > 96) w = 96;
    fill_rect(104, y + 1, w, 6, col);
    draw_uint(206, y, val, COL_CYAN);
}

static void render_params_band(void) {
    fill_rect(0, (int)s_band_top, 240, (int)BAND_ROWS, COL_BG);
    fill_rect(0, 0, 240, 16, COL_HUD_BG);
    draw_text(6, 5, "AETHER-FM1 ENCODERS K1-K7", COL_CYAN);

    draw_param_row(28,  "K1 GRAVITY",  g_aether.gravity_q6,      160, COL_AMBER);
    draw_param_row(50,  "K2 TIME SPD", g_aether.time_scale_q6,   160, COL_CYAN);
    draw_param_row(72,  "K3 CHORD",    (uint32_t)(g_aether.transpose_semi + 12), 24, COL_GREEN);
    draw_param_row(94,  "K4 SHIMMER",  g_aether.shimmer_mix,     255, COL_INDIGO);
    draw_param_row(116, "K5 TAPE DEC", g_aether.frip_decay,      242, COL_ROSE);
    draw_param_row(138, "K6 TAPE MIX", g_aether.frip_mix,        255, COL_AMBER);
    draw_param_row(160, "K7 LOOP LEN", g_aether.frip_loop_scale, 255, COL_CYAN);

    draw_text(8, 188, "REC:TAPE  FX:FREEZE  ARP:PULSE", COL_DIM);
    draw_text(8, 202, "LFO:0.5X  ENV:REV    SCL:SCALE", COL_DIM);
    draw_text(8, 216, "SEQ:VOICE GLO:PRESET SAVE:WIPE", COL_DIM);
}

static void render_diag_band(void) {
    struct fm1_audio_stats astats;
    memset(&astats, 0, sizeof astats);
    fm1_audio_stats_read(&astats);

    fill_rect(0, (int)s_band_top, 240, (int)BAND_ROWS, COL_BG);
    fill_rect(0, 0, 240, 16, COL_HUD_BG);
    draw_text(6, 5, "AETHER-FM1 OVERLOAD GUARD", COL_GREEN);

    draw_text(8, 30,  "SRAM STATIC BYTES:", COL_DIM);
    draw_uint(132, 30, (uint32_t)aether_fm1_static_ram_bytes(), COL_CYAN);

    draw_text(8, 52,  "AUDIO BLOCKS:", COL_DIM);
    draw_uint(132, 52, astats.blocks, COL_TEXT);

    draw_text(8, 74,  "AUDIO OVERRUNS:", COL_DIM);
    draw_uint(132, 74, astats.overruns, astats.overruns ? COL_ROSE : COL_GREEN);

    draw_text(8, 96,  "PEAK TICKS:", COL_DIM);
    draw_uint(132, 96, astats.peak_ticks, COL_AMBER);

    draw_text(8, 118, "CPU LOAD PCT:", COL_DIM);
    draw_uint(132, 118, g_aether.cpu_load_pct, COL_CYAN);

    draw_text(8, 140, "BATTERY ADC:", COL_DIM);
    draw_uint(132, 140, s_last_battery, COL_GREEN);

    draw_text(8, 176, "FIXED-POINT Q15/Q23 ZERO MALLOC", COL_TEXT);
    draw_text(8, 194, "PRESS HOME FOR 2D SPACE VIEW", COL_AMBER);
}

/* ============================================================================
 * FLASH PERSISTENCE (COMPACT 64-BYTE SNAPSHOT IN USER FLASH SECTOR 0)
 * ============================================================================ */

#define AETHER_FLASH_MAGIC 0xAE74E201U

typedef struct {
    uint32_t magic;
    uint8_t preset_id, scale, play_voice, gravity_q6;
    uint8_t time_scale_q6, friction, shimmer_mix, shimmer_decay;
    uint8_t shimmer_freeze, frip_rec, frip_decay, frip_mix;
    uint8_t frip_half_speed, frip_reverse, frip_loop_scale;
    int8_t transpose_semi;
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
    rec.preset_id = g_aether.preset_id;
    rec.scale = g_aether.scale;
    rec.play_voice = g_aether.play_voice;
    rec.gravity_q6 = g_aether.gravity_q6;
    rec.time_scale_q6 = g_aether.time_scale_q6;
    rec.friction = g_aether.friction;
    rec.shimmer_mix = g_aether.shimmer_mix;
    rec.shimmer_decay = g_aether.shimmer_decay;
    rec.shimmer_freeze = g_aether.shimmer_freeze;
    rec.frip_rec = g_aether.frip_rec;
    rec.frip_decay = g_aether.frip_decay;
    rec.frip_mix = g_aether.frip_mix;
    rec.frip_half_speed = g_aether.frip_half_speed;
    rec.frip_reverse = g_aether.frip_reverse;
    rec.frip_loop_scale = g_aether.frip_loop_scale;
    rec.transpose_semi = g_aether.transpose_semi;
    rec.checksum = record_checksum(&rec);

    if (fm1_flash_erase(0U) != FM1_FLASH_OK) return -1;
    if (fm1_flash_write(0U, &rec, sizeof rec) != FM1_FLASH_OK) return -1;
    s_flash_msg_ticks = 45;
    return 0;
}

int aether_ui_load_flash(void) {
    if (fm1_flash_size() < FM1_FLASH_SECTOR_BYTES) return -1;
    aether_flash_record_t rec;
    if (fm1_flash_read(0U, &rec, sizeof rec) != FM1_FLASH_OK) return -1;
    if (rec.magic != AETHER_FLASH_MAGIC || rec.checksum != record_checksum(&rec)) return -1;

    aether_fm1_load_preset(rec.preset_id);
    g_aether.scale = rec.scale % AETHER_SCALE_COUNT;
    g_aether.play_voice = rec.play_voice % AETHER_VOICE_COUNT;
    g_aether.gravity_q6 = rec.gravity_q6;
    g_aether.time_scale_q6 = rec.time_scale_q6;
    g_aether.friction = rec.friction;
    g_aether.shimmer_mix = rec.shimmer_mix;
    g_aether.shimmer_decay = rec.shimmer_decay;
    g_aether.shimmer_freeze = rec.shimmer_freeze ? 1U : 0U;
    g_aether.frip_rec = rec.frip_rec ? 1U : 0U;
    g_aether.frip_decay = rec.frip_decay > 242U ? 242U : rec.frip_decay;
    g_aether.frip_mix = rec.frip_mix;
    g_aether.frip_half_speed = rec.frip_half_speed ? 1U : 0U;
    g_aether.frip_reverse = rec.frip_reverse ? 1U : 0U;
    g_aether.frip_loop_scale = rec.frip_loop_scale < 64U ? 64U : rec.frip_loop_scale;
    g_aether.transpose_semi = rec.transpose_semi;
    return 0;
}

/* ============================================================================
 * CONTROL TASK ENTRY POINTS (HARDWARE PANEL + MIDI + BAND DMA)
 * ============================================================================ */

void aether_ui_init(void) {
    fm1_controls_init();
    fm1_screen_init();
    aether_fm1_init();
    (void)aether_ui_load_flash();
    s_cur_band = 0;
    s_ui_page = AETHER_PAGE_SPACE;
    s_prev_keys = 0;
    s_prev_buttons = 0;
    s_last_phys_ms = fm1_millis();
}

static int clamp_int(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

void aether_ui_control_tick(void) {
    struct fm1_controls ctrl;
    fm1_controls_read(&ctrl);
    s_last_battery = ctrl.battery;

    /* Physical master potentiometer (ADC 0..1023 -> 0..127) */
    uint8_t master = (uint8_t)(ctrl.knob >> 3);
    if (master < 4U) master = 0U;
    g_aether.master_level = master;

    /* 1. 27 physical piano keys (rising edges trigger Eno/Fripp note + travelling particle!) */
    uint32_t new_keys = ctrl.keys & ~s_prev_keys;
    for (uint8_t k = 0; k < 27U; ++k) {
        if (new_keys & (1U << k)) {
            aether_fm1_play_key(k);
        }
        fm1_led_set(14U + k, (ctrl.keys & (1U << k)) != 0);
    }
    s_prev_keys = ctrl.keys;

    /* 2. 14 panel buttons */
    uint32_t pressed = ctrl.buttons & ~s_prev_buttons;
    uint32_t held = ctrl.buttons;
    s_prev_buttons = ctrl.buttons;

    if (pressed & (1U << BTN_REC))   g_aether.frip_rec = (uint8_t)!g_aether.frip_rec;
    if (pressed & (1U << BTN_PLAY))  g_aether.sim_playing = (uint8_t)!g_aether.sim_playing;
    if (pressed & (1U << BTN_ARP))   aether_fm1_kinetic_pulse();
    if (pressed & (1U << BTN_FX))    g_aether.shimmer_freeze = (uint8_t)!g_aether.shimmer_freeze;
    if (pressed & (1U << BTN_LFO))   g_aether.frip_half_speed = (uint8_t)!g_aether.frip_half_speed;
    if (pressed & (1U << BTN_ENV))   g_aether.frip_reverse = (uint8_t)!g_aether.frip_reverse;
    if (pressed & (1U << BTN_SCL))   g_aether.scale = (uint8_t)((g_aether.scale + 1U) % AETHER_SCALE_COUNT);
    if (pressed & (1U << BTN_SEQ))   g_aether.play_voice = (uint8_t)((g_aether.play_voice + 1U) % AETHER_VOICE_COUNT);
    if (pressed & (1U << BTN_GLO))   aether_fm1_load_preset((uint8_t)((g_aether.preset_id + 1U) % AETHER_PRESET_COUNT));
    if (pressed & (1U << BTN_OCT_DOWN) && g_aether.octave_shift > -2) g_aether.octave_shift--;
    if (pressed & (1U << BTN_OCT_UP) && g_aether.octave_shift < 2)    g_aether.octave_shift++;
    if (pressed & (1U << BTN_HOME))  s_ui_page = AETHER_PAGE_SPACE;
    if (pressed & (1U << BTN_EDIT))  s_ui_page = (uint8_t)((s_ui_page + 1U) % AETHER_PAGE_COUNT);
    if (pressed & (1U << BTN_SAVE)) {
        if (held & (1U << BTN_HOME)) (void)aether_ui_save_flash();
        else aether_fm1_wipe_tape();
    }

    /* Update panel status LEDs */
    fm1_led_set(BTN_REC,  g_aether.frip_rec);
    fm1_led_set(BTN_PLAY, g_aether.sim_playing);
    fm1_led_set(BTN_FX,   g_aether.shimmer_freeze);
    fm1_led_set(BTN_LFO,  g_aether.frip_half_speed);
    fm1_led_set(BTN_ENV,  g_aether.frip_reverse);
    fm1_led_set(BTN_EDIT, s_ui_page != AETHER_PAGE_SPACE);

    /* 3. 7 Endless 360-degree rotary encoders (K1..K7) */
    if (ctrl.encoders[0]) {
        g_aether.gravity_q6 = (uint8_t)clamp_int((int)g_aether.gravity_q6 + ctrl.encoders[0] * 4, 0, 160);
    }
    if (ctrl.encoders[1]) {
        g_aether.time_scale_q6 = (uint8_t)clamp_int((int)g_aether.time_scale_q6 + ctrl.encoders[1] * 4, 12, 160);
    }
    if (ctrl.encoders[2]) {
        aether_fm1_cycle_chord(ctrl.encoders[2] > 0 ? 1 : -1);
    }
    if (ctrl.encoders[3]) {
        g_aether.shimmer_mix = (uint8_t)clamp_int((int)g_aether.shimmer_mix + ctrl.encoders[3] * 8, 0, 255);
    }
    if (ctrl.encoders[4]) {
        g_aether.frip_decay = (uint8_t)clamp_int((int)g_aether.frip_decay + ctrl.encoders[4] * 6, 40, 242);
    }
    if (ctrl.encoders[5]) {
        g_aether.frip_mix = (uint8_t)clamp_int((int)g_aether.frip_mix + ctrl.encoders[5] * 8, 0, 255);
    }
    if (ctrl.encoders[6]) {
        if (held & (1U << BTN_EDIT)) {
            aether_fm1_nudge_planet(0, 0, -ctrl.encoders[6] * 4);
        } else {
            g_aether.frip_loop_scale = (uint8_t)clamp_int((int)g_aether.frip_loop_scale + ctrl.encoders[6] * 8, 64, 255);
        }
    }

    /* 4. Step 2D physics at bounded 30 Hz (~33 ms interval) on control task */
    uint32_t now = fm1_millis();
    if ((uint32_t)(now - s_last_phys_ms) >= 33U) {
        s_last_phys_ms = now;
        aether_fm1_physics_step();
        if (s_flash_msg_ticks) s_flash_msg_ticks--;

        /* Estimate live CPU load from voice/grain count (and hardware peak_ticks on board) */
        uint32_t est = 7U + (uint32_t)g_aether.num_planets * 2U
                          + (uint32_t)g_aether.active_voices * 2U
                          + (uint32_t)g_aether.active_grains * 2U;
        if (est > 99U) est = 99U;
        g_aether.cpu_load_pct = (uint8_t)est;
    }

    /* 5. Submit 1 non-blocking 240x16 DMA band per control tick (never blocks audio!) */
    if (fm1_screen_pending() == 0) {
        s_band_top = (unsigned)s_cur_band * BAND_ROWS;
        if (s_ui_page == AETHER_PAGE_SPACE) render_space_band();
        else if (s_ui_page == AETHER_PAGE_PARAMS) render_params_band();
        else render_diag_band();

        (void)fm1_screen_submit(0, s_band_top, FM1_SCREEN_WIDTH, BAND_ROWS, s_band, FM1_SCREEN_WIDTH * BAND_ROWS);
        s_cur_band = (uint8_t)((s_cur_band + 1U) % BAND_COUNT);
    }
}

void aether_ui_handle_midi(const uint8_t *msg, size_t bytes) {
    if (!msg || bytes < 2U) return;
    uint8_t status = msg[0] & 0xF0U;
    if (status == 0x90U && bytes >= 3U && msg[2] > 0U) {
        aether_fm1_note_on(msg[1], msg[2], 1);
    } else if (status == 0xB0U && bytes >= 3U) {
        if (msg[1] == 1U)  g_aether.shimmer_mix = (uint8_t)(msg[2] << 1);
        if (msg[1] == 64U) g_aether.shimmer_freeze = msg[2] >= 64U ? 1U : 0U;
    }
}
