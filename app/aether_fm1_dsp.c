/* SPDX-License-Identifier: GPL-3.0-only WITH GPL-3.0-linking-exception
 * AETHER-FM1 — Pure Fixed-Point Q15/Q23 Audio Engine & 2D Physics Simulation
 * Zero float/double/malloc in the 44.118 kHz real-time audio path.
 */
#include "aether_fm1_dsp.h"
#include <string.h>

/* ============================================================================
 * 1. STATIC SRAM AUDIO BUFFERS & LOOKUP TABLES (Strictly < 56 KiB total!)
 * ============================================================================ */

aether_state_t g_aether;

/* Polyphonic voice pools in SRAM */
static aether_fm_voice_t s_fm_voices[AETHER_MAX_FM_VOICES];
static aether_grain_t s_grains[AETHER_MAX_GRAINS];

/* Frippertronics Dual Asynchronous Stereo Tape Reels (8-bit u-law companded) */
static uint8_t s_tape_l[AETHER_TAPE_L_LEN];
static uint8_t s_tape_r[AETHER_TAPE_R_LEN];
static uint32_t s_tape_pos_l, s_tape_pos_r;
static uint8_t s_tape_dec_l, s_tape_dec_r;
static int32_t s_tape_acc_l, s_tape_acc_r;
static int16_t s_tape_prev_l, s_tape_cur_l;
static int16_t s_tape_prev_r, s_tape_cur_r;
static int32_t s_tape_lp_l, s_tape_lp_r;
static int32_t s_tape_hp_l, s_tape_hp_r;
static int32_t s_tape_out_lp_l, s_tape_out_lp_r;
static int32_t s_sheen_lp_l, s_sheen_lp_r;
static int32_t s_declick_l, s_declick_r;
static int32_t s_master_q15;
static uint32_t s_wipe_cursor;

/* 4-Line Hadamard FDN Shimmer Reverb (int16 delay lines = 12,312 bytes) */
static int16_t s_fdn0[AETHER_FDN0_LEN];
static int16_t s_fdn1[AETHER_FDN1_LEN];
static int16_t s_fdn2[AETHER_FDN2_LEN];
static int16_t s_fdn3[AETHER_FDN3_LEN];
static uint16_t s_fdn_pos[4];
static int32_t s_fdn_lp[4];
static int32_t s_shim_hp_l, s_shim_hp_r;

/* Studio Stereo Chorus (Roland Dimension-D / Juno style, 4 KiB int16) */
static int16_t s_chor_l[AETHER_CHORUS_LEN];
static int16_t s_chor_r[AETHER_CHORUS_LEN];
static uint16_t s_chor_pos;
static uint32_t s_chor_lfo_l, s_chor_lfo_r;

/* Warm 16-bit Stereo Ping-Pong Delay (11.03 kHz, up to 742 ms/side, 32 KiB int16) */
static int16_t s_pp_l[AETHER_PP_LEN];
static int16_t s_pp_r[AETHER_PP_LEN];
static uint16_t s_pp_pos;
static uint16_t s_pp_time_cur;
static uint8_t s_pp_dec;
static int32_t s_pp_acc_l, s_pp_acc_r;
static int16_t s_pp_prev_l, s_pp_cur_l;
static int16_t s_pp_prev_r, s_pp_cur_r;
static int32_t s_pp_lp_l, s_pp_lp_r;
static int32_t s_pp_out_lp_l, s_pp_out_lp_r;

/* Lock-free single-producer/single-consumer note/grain queue from control -> audio */
enum { AETHER_CMD_Q_LEN = 16 };
typedef struct {
    uint8_t type; /* 1=fm_voice, 2=grain, 3=wipe, 4=note_off */
    uint8_t note_tag;
    aether_fm_voice_t fm;
    aether_grain_t gr;
} aether_cmd_t;

static aether_cmd_t s_cmd_q[AETHER_CMD_Q_LEN];
static volatile uint8_t s_cmd_w, s_cmd_r;

/* Built-in 2048-sample harmonic ambient pad table (initialized once at boot, 4 KiB) */
static int16_t s_pad_table[AETHER_PAD_LEN];

/* 256-entry full-wave Q15 sine LUT (512 B in SRAM audio data) */
static int16_t s_sine_lut[256] FM1_AUDIO_DATA;

/* 256-entry u-law decode LUT (512 B in SRAM audio data) */
static int16_t s_ulaw_dec[256] FM1_AUDIO_DATA;

/* 128-entry MIDI note -> 32-bit phase increment at 44118 Hz (512 B in SRAM) */
static uint32_t s_midi_inc[128] FM1_AUDIO_DATA;

/* 17-point exponential ADSR delta LUTs (Q15 decrement per 32 samples, ZERO division in SRAM IRQ!)
 * Maps raw 0..255 -> Decay 80 ms .. 6.0 s and Release 80 ms .. 10.0 s */
static const uint16_t s_dec_delta_lut[17] FM1_AUDIO_DATA = {
    2052, 1594, 949, 566, 362, 248, 179, 134,
    105,  83,   68,  57,  48,  41,  35,  31,  27
};
static const uint16_t s_rel_delta_lut[17] FM1_AUDIO_DATA = {
    2052, 1380, 696, 381, 233, 155, 110, 82,
    64,   51,   41,  34,  29,  25,  21,  19,  16
};

static inline __attribute__((always_inline)) uint16_t lut_interp17(const uint16_t lut[17], uint8_t raw) {
    unsigned idx = raw >> 4;
    unsigned frac = raw & 15U;
    int32_t a = (int32_t)lut[idx];
    int32_t b = (int32_t)lut[idx + 1U];
    return (uint16_t)(a + (((b - a) * (int32_t)frac) >> 4));
}

/* ============================================================================
 * 2. COMPACT INTEGER MATH & AUDIO HELPERS (100% SRAM-SAFE)
 * ============================================================================ */

static inline __attribute__((always_inline)) int32_t clamp_s32(int32_t v, int32_t lo, int32_t hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Fast integer linear-interpolated sine from 32-bit phase -> Q15 (-32767..32767) */
static inline __attribute__((always_inline)) int16_t fast_sine_q15(uint32_t phase) {
    uint32_t idx = phase >> 24;
    uint32_t frac = (phase >> 16) & 0xFFU;
    int32_t a = s_sine_lut[idx];
    int32_t b = s_sine_lut[(idx + 1U) & 0xFFU];
    return (int16_t)(a + (((b - a) * (int32_t)frac) >> 8));
}

/* Fast triangle wave from 32-bit phase -> Q15 */
static inline __attribute__((always_inline)) int16_t fast_tri_q15(uint32_t phase) {
    uint32_t p = phase >> 16; /* 0..65535 */
    int32_t v = (p < 32768U) ? ((int32_t)(p << 1) - 32768) : (32767 - (int32_t)((p - 32768U) << 1));
    return (int16_t)v;
}

/* Soft piecewise saturator for Q15 -> Q15 (ZERO division, pure 32-bit shift!) */
static inline __attribute__((always_inline)) int16_t soft_clip_q15(int32_t x) {
    if (x >= 32767) return 32767;
    if (x <= -32767) return -32767;
    /* Gentle analog knee above +/-24576: 2/3 ~= 43691 / 65536 */
    int32_t ax = x < 0 ? -x : x;
    if (ax > 24576) {
        int32_t over = ax - 24576;
        int32_t compressed = 24576 + ((over * 43691) >> 16);
        if (compressed > 32767) compressed = 32767;
        return (int16_t)(x < 0 ? -compressed : compressed);
    }
    return (int16_t)x;
}

/* G.711 u-law encode: 16-bit signed linear -> 8-bit companded (14-bit dynamic range!) */
static inline __attribute__((always_inline)) uint8_t ulaw_encode(int16_t sample) {
    uint8_t sign = 0;
    int32_t pcm = sample;
    if (pcm < 0) {
        pcm = -pcm;
        sign = 0x80U;
    }
    pcm += 132;
    if (pcm > 32767) pcm = 32767;

    uint8_t exp = 7;
    for (int32_t mask = 0x4000; (pcm & mask) == 0 && exp > 0; mask >>= 1) {
        --exp;
    }
    uint8_t mant = (uint8_t)((pcm >> (exp + 3)) & 0x0FU);
    return (uint8_t)(~(sign | (exp << 4) | mant));
}

/* Integer square root for 2D physics distances (runs only on control task) */
static uint32_t isqrt32(uint32_t n) {
    uint32_t x = n;
    uint32_t y = (x + 1U) >> 1;
    while (y < x) {
        x = y;
        y = (x + n / x) >> 1;
    }
    return x;
}

static uint32_t next_prng(void) {
    uint32_t t = (g_aether.prng_state += 0x6d2b79f5U);
    t = (t ^ (t >> 15)) * (t | 1U);
    t ^= t + (t ^ (t >> 7)) * (t | 61U);
    return t ^ (t >> 14);
}

static void push_cmd(const aether_cmd_t *cmd) {
    uint8_t next_w = (uint8_t)((s_cmd_w + 1U) % AETHER_CMD_Q_LEN);
    if (next_w == s_cmd_r) return; /* drop gracefully if saturated */
    s_cmd_q[s_cmd_w] = *cmd;
    s_cmd_w = next_w;
}

static void push_burst(uint8_t kind, uint8_t x, uint8_t y, uint16_t color565) {
    for (unsigned i = 0; i < AETHER_BURST_MAX; ++i) {
        if (!g_aether.bursts[i].active) {
            g_aether.bursts[i].active = 1;
            g_aether.bursts[i].kind = kind;
            g_aether.bursts[i].x = x;
            g_aether.bursts[i].y = y;
            g_aether.bursts[i].age = 0;
            g_aether.bursts[i].color565 = color565;
            return;
        }
    }
}

static void imprint_tape_bead(uint16_t color565) {
    if (!g_aether.frip_enabled || !g_aether.frip_rec) return;
    unsigned slot = 0;
    uint8_t lowest = 255;
    for (unsigned i = 0; i < AETHER_TAPE_BEADS; ++i) {
        if (!g_aether.tape_beads[i].active) { slot = i; break; }
        if (g_aether.tape_beads[i].alpha < lowest) { lowest = g_aether.tape_beads[i].alpha; slot = i; }
    }
    g_aether.tape_beads[slot].active = 1;
    g_aether.tape_beads[slot].angle_l = g_aether.tape_head_l;
    g_aether.tape_beads[slot].angle_r = g_aether.tape_head_r;
    g_aether.tape_beads[slot].alpha = 240;
    g_aether.tape_beads[slot].color565 = color565;
}

/* ============================================================================
 * 3. LOOKUP TABLE INITIALIZATION (BOOT ONLY, NO RUNTIME FLOAT!)
 * ============================================================================ */

/* Pure integer Bhaskara-refined sine approximation used once at boot to fill s_sine_lut */
static int16_t boot_sine_q15(unsigned idx256) {
    /* Map 0..255 -> quadrant 0..64 with sign */
    unsigned q = idx256 & 255U;
    int sign = 1;
    if (q >= 128U) { sign = -1; q -= 128U; }
    if (q > 64U) q = 128U - q;
    /* Bhaskara I formula in degrees x = q * 90 / 64:
     * sin(x) ~= 4*x*(180-x) / (40500 - x*(180-x))  (error < 0.0016!) */
    int64_t x = (int64_t)q * 9000 / 64; /* 0..9000 (0.01 deg units) */
    int64_t p = x * (18000 - x);        /* max 81,000,000 */
    int64_t num = 4 * p * 32767;
    int64_t den = 405000000LL - p;
    int32_t val = (int32_t)(num / den);
    if (val > 32767) val = 32767;
    return (int16_t)(sign * val);
}

static void init_tables(void) {
    /* 1. 256-entry Q15 Sine LUT */
    for (unsigned i = 0; i < 256; ++i) {
        s_sine_lut[i] = boot_sine_q15(i);
    }

    /* 2. 256-entry G.711 u-law decode LUT */
    for (unsigned i = 0; i < 256; ++i) {
        uint8_t u = (uint8_t)(~i);
        int32_t sign = (u & 0x80U) ? -1 : 1;
        uint8_t exp = (uint8_t)((u >> 4) & 0x07U);
        uint8_t mant = (uint8_t)(u & 0x0FU);
        int32_t mag = (((int32_t)mant << 3) + 132) << exp;
        mag -= 132;
        if (mag > 32767) mag = 32767;
        s_ulaw_dec[i] = (int16_t)(sign * mag);
    }

    /* 3. Exact 12-TET MIDI 0..127 -> 32-bit phase increment at 44118 Hz
     * Anchor: MIDI 69 = 440.0 Hz -> inc = 440 * 2^32 / 44118 = 42834315
     * Exact semitone multipliers for 0..11 in Q16: 2^(n/12) * 65536 */
    static const uint32_t semi_q16[12] = {
        65536U, 69433U, 73562U, 77936U, 82570U, 87480U,
        92682U, 98193U, 104032U, 110218U, 116772U, 123715U
    };
    /* C0 = MIDI 12 -> 16.3516 Hz -> inc = 1591846 */
    for (unsigned m = 0; m < 128; ++m) {
        unsigned oct = m / 12U;
        unsigned deg = m % 12U;
        /* Base C-1 (MIDI 0) = 8.175799 Hz -> inc = 795923 */
        uint64_t inc = ((uint64_t)795923ULL * semi_q16[deg]) >> 16;
        if (oct <= 10) inc <<= oct;
        if (inc > 0x7FFFFFFFULL) inc = 0x7FFFFFFFULL;
        s_midi_inc[m] = (uint32_t)inc;
    }

    /* 4. Warm harmonic ambient pad table (2048 samples, seamless loop: fundamental + fifth + oct + 9th) */
    for (unsigned i = 0; i < AETHER_PAD_LEN; ++i) {
        uint32_t p1 = (i * 4U) << 21;  /* 4 cycles */
        uint32_t p2 = (i * 6U) << 21;  /* Fifth (6 cycles) */
        uint32_t p3 = (i * 8U) << 21;  /* Octave */
        uint32_t p4 = (i * 9U) << 21;  /* 9th color */
        uint32_t p5 = (i * 12U) << 21; /* 12th sheen */
        int32_t sum = ((int32_t)fast_sine_q15(p1) * 90
                     + (int32_t)fast_sine_q15(p2 + 0x20000000U) * 62
                     + (int32_t)fast_sine_q15(p3 + 0x55000000U) * 48
                     + (int32_t)fast_sine_q15(p4 + 0x91000000U) * 32
                     + (int32_t)fast_sine_q15(p5 + 0xC3000000U) * 20) >> 8;
        s_pad_table[i] = soft_clip_q15(sum);
    }
}

/* ============================================================================
 * 4. GLOBAL HARMONIC QUANTIZER (EXACT 6 SCALES MATCHING DESKTOP/AU)
 * ============================================================================ */

static const uint8_t k_scale_lydian[7]    = {0, 2, 4, 6, 7, 9, 11};
static const uint8_t k_scale_dorian[7]    = {0, 2, 3, 5, 7, 9, 10};
static const uint8_t k_scale_minpent[5]   = {0, 3, 5, 7, 10};
static const uint8_t k_scale_hirajoshi[5] = {0, 2, 3, 7, 8};
/* Just Intonation ratios in Q16 relative to C2 (65.41 Hz) */
static const uint32_t k_just_q16[7] = {
    65536U, 73728U, 81920U, 87381U, 98304U, 109227U, 122880U
};

uint32_t aether_midi_to_phase_inc(int32_t midi_q8) {
    if (midi_q8 < 12 * 256) midi_q8 = 12 * 256;
    if (midi_q8 > 115 * 256) midi_q8 = 115 * 256;
    unsigned base = (unsigned)(midi_q8 >> 8);
    unsigned frac = (unsigned)(midi_q8 & 255);
    uint32_t a = s_midi_inc[base];
    uint32_t b = s_midi_inc[base + 1U];
    return a + (uint32_t)(((uint64_t)(b - a) * frac) >> 8);
}

uint8_t aether_quantize_y_to_midi(uint8_t y, uint8_t scale, int8_t oct_off, int8_t transpose) {
    int32_t inv_y = 239 - (int32_t)y; /* 0 bottom -> 239 top */
    if (inv_y < 0) inv_y = 0;
    if (inv_y > 239) inv_y = 239;

    const uint8_t *iv = k_scale_lydian;
    unsigned count = 7;
    int root = 36; /* C2 */

    switch (scale) {
        case AETHER_SCALE_C_LYDIAN:      iv = k_scale_lydian; count = 7; root = 36; break;
        case AETHER_SCALE_D_DORIAN:      iv = k_scale_dorian; count = 7; root = 38; break;
        case AETHER_SCALE_A_MIN_PENT:    iv = k_scale_minpent; count = 5; root = 33; break;
        case AETHER_SCALE_FS_HIRAJOSHI:  iv = k_scale_hirajoshi; count = 5; root = 42; break;
        default:                         iv = k_scale_lydian; count = 7; root = 36; break;
    }

    unsigned total = count * 4U; /* 4 octaves */
    unsigned idx = ((unsigned)inv_y * total + 120U) / 240U;
    if (idx > total) idx = total;
    int oct = (int)(idx / count);
    unsigned deg = idx % count;
    int midi = root + oct * 12 + (int)iv[deg] + (int)oct_off * 12 + (int)transpose;
    if (midi < 24) midi = 24;
    if (midi > 108) midi = 108;
    return (uint8_t)midi;
}

uint32_t aether_quantize_y_to_inc(uint8_t y, uint8_t scale, int8_t oct_off, int8_t transpose) {
    if (scale == AETHER_SCALE_CONTINUOUS) {
        int32_t inv_y = 239 - (int32_t)y;
        /* 4 octaves continuous from C2 (36) to C6 (84) */
        int32_t midi_q8 = (36 + oct_off * 12 + transpose) * 256 + (inv_y * 48 * 256) / 239;
        return aether_midi_to_phase_inc(midi_q8);
    }
    if (scale == AETHER_SCALE_JUST_INTONATION) {
        int32_t inv_y = 239 - (int32_t)y;
        unsigned total = 28U;
        unsigned idx = ((unsigned)inv_y * total + 120U) / 240U;
        if (idx > total) idx = total;
        int oct = (int)(idx / 7U) + (int)oct_off;
        unsigned deg = idx % 7U;
        /* C2 = MIDI 36, apply transpose in 12-TET on root then pure just ratio */
        int root_midi = 36 + (int)transpose;
        if (root_midi < 12) root_midi = 12;
        if (root_midi > 72) root_midi = 72;
        uint64_t inc = ((uint64_t)s_midi_inc[root_midi] * k_just_q16[deg]) >> 16;
        if (oct > 0) inc <<= (unsigned)oct;
        else if (oct < 0) inc >>= (unsigned)(-oct);
        if (inc > 0x7FFFFFFFULL) inc = 0x7FFFFFFFULL;
        return (uint32_t)inc;
    }
    uint8_t midi = aether_quantize_y_to_midi(y, scale, oct_off, transpose);
    return s_midi_inc[midi];
}

static void pan_gains_from_x(uint8_t x, int16_t *out_l, int16_t *out_r) {
    /* Linear-blended constant-power approximation in Q15 */
    int32_t r = ((int32_t)x * 30000) / 239 + 1400;
    int32_t l = 32800 - r;
    *out_l = (int16_t)clamp_s32(l, 2000, 32767);
    *out_r = (int16_t)clamp_s32(r, 2000, 32767);
}

/* ============================================================================
 * 5. PRESETS & INITIALIZATION
 * ============================================================================ */

static uint16_t s_pad_bloom_ticks;

void aether_fm1_load_preset(uint8_t preset_id) {
    if (preset_id >= AETHER_PRESET_COUNT) preset_id = 0;

    /* Preserve master level & drone duration; clear audio tails cleanly */
    uint8_t saved_lvl = g_aether.master_level ? g_aether.master_level : 108U;
    uint8_t saved_dur = (g_aether.drone_dur_sec >= 4U && g_aether.drone_dur_sec <= 24U) ? g_aether.drone_dur_sec : 10U;
    s_master_q15 = 0; /* smooth click-free fade-in on preset switch */
    memset(&g_aether, 0, sizeof g_aether);
    memset(s_fm_voices, 0, sizeof s_fm_voices);
    memset(s_grains, 0, sizeof s_grains);

    g_aether.preset_id = preset_id;
    g_aether.master_level = saved_lvl;
    g_aether.drone_dur_sec = saved_dur;
    g_aether.drone_hold_ticks = 0U; /* manual timed drone: silent until played! */
    g_aether.drone_manual_inc = 0U;
    g_aether.sim_playing = 1;
    g_aether.prng_state = 19751978U + preset_id * 9973U;

    g_aether.shimmer_mix = 165;
    g_aether.shimmer_decay = 212;
    g_aether.shimmer_amount = 160;
    g_aether.shimmer_freeze = 0;

    g_aether.chorus_mix = 112;       /* ~44% liquid Dimension-D stereo width */
    g_aether.pp_mix = 118;           /* ~46% warm stereo ping-pong delay */
    g_aether.pp_time = 152;          /* ~430 ms per side (L -> R -> L) */
    g_aether.pp_feedback = 132;      /* ~52% smooth decaying echoes */

    g_aether.frip_enabled = 1;
    g_aether.frip_rec = 1;
    g_aether.frip_decay = 224;       /* ~88% sound-on-sound */
    g_aether.frip_mix = 162;
    g_aether.frip_eco_send = 110;
    g_aether.frip_loop_scale = 235;  /* near-full reel length */

    if (preset_id == AETHER_PRESET_EVENING_STAR) {
        g_aether.scale = AETHER_SCALE_C_LYDIAN;
        g_aether.play_voice = AETHER_VOICE_ENO_FELT;
        g_aether.gravity_q6 = 44;
        g_aether.time_scale_q6 = 40;
        g_aether.friction = 3;

        g_aether.num_planets = 2;
        g_aether.planets[0] = (aether_planet_t){
            .x = 76 << 8, .y = 148 << 8, .radius = 12, .gravity_radius = 86,
            .mass_q8 = 320, .polarity = 1, .octave_offset = -1, .osc2_semi = 7,
            .sub_level = 150, .fm_depth = 34, .cutoff = 56, .prox_cutoff_mod = 120,
            .level = 155, .color565 = 0xFD20 /* amber */
        };
        g_aether.planets[1] = (aether_planet_t){
            .x = 168 << 8, .y = 98 << 8, .radius = 10, .gravity_radius = 74,
            .mass_q8 = 245, .polarity = 1, .octave_offset = 0, .osc2_semi = 12,
            .sub_level = 90, .fm_depth = 20, .cutoff = 78, .prox_cutoff_mod = 110,
            .level = 115, .color565 = 0x3DFD /* sky cyan */
        };

        g_aether.num_nebulas = 1;
        g_aether.nebulas[0] = (aether_nebula_t){
            .x = 124 << 8, .y = 92 << 8, .radius = 44, .pad_kind = 2,
            .density = 5, .pitch_shift = 0, .level = 175, .color565 = 0x845F /* indigo */
        };

        g_aether.num_resonators = 2;
        g_aether.resonators[0] = (aether_resonator_t){
            .x1 = 28 << 8, .y1 = 76 << 8, .x2 = 96 << 8, .y2 = 46 << 8,
            .harmonicity_q4 = 16, .mod_index = 68, .release_sec_q4 = 96,
            .level = 195, .octave_offset = 0, .color565 = 0x07FF /* cyan */
        };
        g_aether.resonators[1] = (aether_resonator_t){
            .x1 = 142 << 8, .y1 = 190 << 8, .x2 = 212 << 8, .y2 = 138 << 8,
            .harmonicity_q4 = 44, .mod_index = 96, .release_sec_q4 = 108,
            .level = 185, .octave_offset = 0, .color565 = 0xA45F /* violet */
        };

        g_aether.num_particles = 3;
        g_aether.particles[0] = (aether_particle_t){
            .x = 58 * 256, .y = 104 * 256, .vx = 24 * 256, .vy = -16 * 256,
            .radius = 3, .voice_enabled = 0, .octave_offset = 0, .level = 64,
            .active = 1, .color565 = 0xFFE8
        };
        g_aether.particles[1] = (aether_particle_t){
            .x = 148 * 256, .y = 166 * 256, .vx = -26 * 256, .vy = -14 * 256,
            .radius = 3, .voice_enabled = 0, .octave_offset = 1, .level = 60,
            .active = 1, .color565 = 0xBFFF
        };
        g_aether.particles[2] = (aether_particle_t){
            .x = 178 * 256, .y = 64 * 256, .vx = -20 * 256, .vy = 22 * 256,
            .radius = 3, .voice_enabled = 0, .octave_offset = 0, .level = 58,
            .active = 1, .color565 = 0xF5FF
        };
    } else if (preset_id == AETHER_PRESET_AIRPORTS) {
        /* Ambient 1: Music for Airports (1978) — sparse felt piano, choir loops, wide stillness */
        g_aether.scale = AETHER_SCALE_C_LYDIAN;
        g_aether.play_voice = AETHER_VOICE_ENO_FELT;
        g_aether.gravity_q6 = 34;
        g_aether.time_scale_q6 = 36;
        g_aether.friction = 2;
        g_aether.shimmer_mix = 195;
        g_aether.shimmer_decay = 232;
        g_aether.shimmer_amount = 145;
        g_aether.frip_decay = 234;
        g_aether.frip_mix = 185;
        g_aether.frip_eco_send = 165;
        g_aether.frip_half_speed = 1; /* 5.94s / 9.28s asynchronous tape loops */
        g_aether.frip_loop_scale = 250;

        g_aether.num_planets = 1;
        g_aether.planets[0] = (aether_planet_t){
            .x = 116 << 8, .y = 158 << 8, .radius = 11, .gravity_radius = 92,
            .mass_q8 = 210, .polarity = 1, .octave_offset = -1, .osc2_semi = 7,
            .sub_level = 115, .fm_depth = 14, .cutoff = 42, .prox_cutoff_mod = 90,
            .level = 108, .color565 = 0x5E7F /* soft airport sky blue */
        };

        g_aether.num_nebulas = 2;
        g_aether.nebulas[0] = (aether_nebula_t){
            .x = 76 << 8, .y = 84 << 8, .radius = 48, .pad_kind = 2, /* choir ah */
            .density = 4, .pitch_shift = 0, .level = 195, .color565 = 0x9CDF
        };
        g_aether.nebulas[1] = (aether_nebula_t){
            .x = 166 << 8, .y = 104 << 8, .radius = 46, .pad_kind = 2, /* choir 5th/oct */
            .density = 3, .pitch_shift = 7, .level = 175, .color565 = 0xB5FF
        };

        g_aether.num_resonators = 2;
        g_aether.resonators[0] = (aether_resonator_t){
            .x1 = 36 << 8, .y1 = 62 << 8, .x2 = 118 << 8, .y2 = 44 << 8,
            .harmonicity_q4 = 16, .mod_index = 42, .release_sec_q4 = 136,
            .level = 185, .octave_offset = 0, .color565 = 0xFFE8
        };
        g_aether.resonators[1] = (aether_resonator_t){
            .x1 = 136 << 8, .y1 = 172 << 8, .x2 = 214 << 8, .y2 = 148 << 8,
            .harmonicity_q4 = 16, .mod_index = 48, .release_sec_q4 = 148,
            .level = 175, .octave_offset = -1, .color565 = 0x87FF
        };

        g_aether.num_particles = 2;
        g_aether.particles[0] = (aether_particle_t){
            .x = 64 * 256, .y = 92 * 256, .vx = 24 * 256, .vy = -12 * 256,
            .radius = 3, .voice_enabled = 1, .octave_offset = 0, .level = 58,
            .active = 1, .color565 = 0xFFFF
        };
        g_aether.particles[1] = (aether_particle_t){
            .x = 174 * 256, .y = 112 * 256, .vx = -22 * 256, .vy = 16 * 256,
            .radius = 3, .voice_enabled = 0, .octave_offset = 0, .level = 52,
            .active = 1, .color565 = 0xBFFF
        };
    } else if (preset_id == AETHER_PRESET_DISCREET_MUSIC) {
        /* Discreet Music (1975) — self-generating slow tape system in D Dorian */
        g_aether.scale = AETHER_SCALE_D_DORIAN;
        g_aether.play_voice = AETHER_VOICE_WARM_CHOIR;
        g_aether.gravity_q6 = 44;
        g_aether.time_scale_q6 = 32;
        g_aether.friction = 1;
        g_aether.shimmer_mix = 155;
        g_aether.shimmer_decay = 224;
        g_aether.shimmer_amount = 96;
        g_aether.frip_decay = 236;
        g_aether.frip_mix = 205;
        g_aether.frip_eco_send = 195; /* ecosystem heavily feeds asynchronous tape */
        g_aether.frip_loop_scale = 255;

        g_aether.num_planets = 2;
        g_aether.planets[0] = (aether_planet_t){
            .x = 84 << 8, .y = 144 << 8, .radius = 12, .gravity_radius = 88,
            .mass_q8 = 260, .polarity = 1, .octave_offset = -1, .osc2_semi = 7,
            .sub_level = 135, .fm_depth = 18, .cutoff = 40, .prox_cutoff_mod = 85,
            .level = 128, .color565 = 0x5D94 /* muted sage teal */
        };
        g_aether.planets[1] = (aether_planet_t){
            .x = 162 << 8, .y = 116 << 8, .radius = 10, .gravity_radius = 82,
            .mass_q8 = 230, .polarity = 1, .octave_offset = 0, .osc2_semi = 5,
            .sub_level = 75, .fm_depth = 16, .cutoff = 52, .prox_cutoff_mod = 95,
            .level = 105, .color565 = 0x8E7A
        };

        g_aether.num_nebulas = 1;
        g_aether.nebulas[0] = (aether_nebula_t){
            .x = 122 << 8, .y = 92 << 8, .radius = 48, .pad_kind = 0, /* warm analog pad */
            .density = 4, .pitch_shift = 0, .level = 185, .color565 = 0x6B58
        };

        g_aether.num_resonators = 2;
        g_aether.resonators[0] = (aether_resonator_t){
            .x1 = 38 << 8, .y1 = 84 << 8, .x2 = 104 << 8, .y2 = 54 << 8,
            .harmonicity_q4 = 16, .mod_index = 36, .release_sec_q4 = 128,
            .level = 168, .octave_offset = 0, .color565 = 0xA6F7
        };
        g_aether.resonators[1] = (aether_resonator_t){
            .x1 = 144 << 8, .y1 = 178 << 8, .x2 = 208 << 8, .y2 = 144 << 8,
            .harmonicity_q4 = 24, .mod_index = 44, .release_sec_q4 = 140,
            .level = 162, .octave_offset = 0, .color565 = 0xDEBA
        };

        g_aether.num_particles = 3;
        g_aether.particles[0] = (aether_particle_t){
            .x = 68 * 256, .y = 112 * 256, .vx = 26 * 256, .vy = -18 * 256,
            .radius = 3, .voice_enabled = 1, .octave_offset = 0, .level = 62,
            .active = 1, .color565 = 0xFFE8
        };
        g_aether.particles[1] = (aether_particle_t){
            .x = 172 * 256, .y = 84 * 256, .vx = -24 * 256, .vy = 20 * 256,
            .radius = 3, .voice_enabled = 1, .octave_offset = 0, .level = 58,
            .active = 1, .color565 = 0xBFFF
        };
        g_aether.particles[2] = (aether_particle_t){
            .x = 120 * 256, .y = 166 * 256, .vx = 20 * 256, .vy = -24 * 256,
            .radius = 3, .voice_enabled = 0, .octave_offset = 0, .level = 54,
            .active = 1, .color565 = 0xD7FF
        };
    } else if (preset_id == AETHER_PRESET_APOLLO) {
        /* Apollo: Atmospheres & Soundtracks (1983 — An Ending / Ascent) */
        g_aether.scale = AETHER_SCALE_C_LYDIAN;
        g_aether.play_voice = AETHER_VOICE_FRIPP_SUSTAIN;
        g_aether.gravity_q6 = 52;
        g_aether.time_scale_q6 = 44;
        g_aether.friction = 2;
        g_aether.shimmer_mix = 218;
        g_aether.shimmer_decay = 238;
        g_aether.shimmer_amount = 225; /* signature Daniel Lanois / Eno octave shimmer! */
        g_aether.frip_decay = 230;
        g_aether.frip_mix = 178;
        g_aether.frip_eco_send = 140;
        g_aether.frip_loop_scale = 244;

        g_aether.num_planets = 2;
        g_aether.planets[0] = (aether_planet_t){
            .x = 88 << 8, .y = 152 << 8, .radius = 13, .gravity_radius = 98,
            .mass_q8 = 340, .polarity = 1, .octave_offset = -1, .osc2_semi = 12,
            .sub_level = 170, .fm_depth = 26, .cutoff = 62, .prox_cutoff_mod = 130,
            .level = 165, .color565 = 0xFE46 /* lunar gold */
        };
        g_aether.planets[1] = (aether_planet_t){
            .x = 164 << 8, .y = 88 << 8, .radius = 11, .gravity_radius = 84,
            .mass_q8 = 260, .polarity = 1, .octave_offset = 0, .osc2_semi = 7,
            .sub_level = 95, .fm_depth = 22, .cutoff = 88, .prox_cutoff_mod = 125,
            .level = 135, .color565 = 0x4EBF /* orbital blue */
        };

        g_aether.num_nebulas = 2;
        g_aether.nebulas[0] = (aether_nebula_t){
            .x = 118 << 8, .y = 76 << 8, .radius = 46, .pad_kind = 2,
            .density = 6, .pitch_shift = 12, .level = 185, .color565 = 0x9C9F
        };
        g_aether.nebulas[1] = (aether_nebula_t){
            .x = 148 << 8, .y = 148 << 8, .radius = 42, .pad_kind = 0,
            .density = 4, .pitch_shift = 0, .level = 165, .color565 = 0x5B5F
        };

        g_aether.num_resonators = 1;
        g_aether.resonators[0] = (aether_resonator_t){
            .x1 = 44 << 8, .y1 = 66 << 8, .x2 = 144 << 8, .y2 = 44 << 8,
            .harmonicity_q4 = 32, .mod_index = 64, .release_sec_q4 = 152,
            .level = 178, .octave_offset = 0, .color565 = 0x07FF
        };

        g_aether.num_particles = 3;
        g_aether.particles[0] = (aether_particle_t){
            .x = 56 * 256, .y = 118 * 256, .vx = 34 * 256, .vy = -26 * 256,
            .radius = 3, .voice_enabled = 1, .octave_offset = 0, .level = 72,
            .active = 1, .color565 = 0xFFFF
        };
        g_aether.particles[1] = (aether_particle_t){
            .x = 182 * 256, .y = 126 * 256, .vx = -32 * 256, .vy = -20 * 256,
            .radius = 3, .voice_enabled = 1, .octave_offset = 1, .level = 64,
            .active = 1, .color565 = 0xBFFF
        };
        g_aether.particles[2] = (aether_particle_t){
            .x = 112 * 256, .y = 184 * 256, .vx = 28 * 256, .vy = -30 * 256,
            .radius = 3, .voice_enabled = 0, .octave_offset = 0, .level = 58,
            .active = 1, .color565 = 0xFFE8
        };
    } else if (preset_id == AETHER_PRESET_PLATEAUX) {
        /* Ambient 2: The Plateaux of Mirror (Eno & Harold Budd, 1980) */
        g_aether.scale = AETHER_SCALE_D_DORIAN;
        g_aether.play_voice = AETHER_VOICE_ENO_FELT;
        g_aether.gravity_q6 = 46;
        g_aether.time_scale_q6 = 46;
        g_aether.friction = 4;
        g_aether.shimmer_mix = 205;
        g_aether.shimmer_decay = 234;
        g_aether.shimmer_amount = 185;
        g_aether.frip_decay = 216;
        g_aether.frip_mix = 152;
        g_aether.frip_eco_send = 115;
        g_aether.frip_loop_scale = 220;

        g_aether.num_planets = 1;
        g_aether.planets[0] = (aether_planet_t){
            .x = 120 << 8, .y = 160 << 8, .radius = 12, .gravity_radius = 96,
            .mass_q8 = 275, .polarity = 1, .octave_offset = -1, .osc2_semi = 7,
            .sub_level = 145, .fm_depth = 18, .cutoff = 46, .prox_cutoff_mod = 100,
            .level = 130, .color565 = 0xAD7F /* silver mirror */
        };

        g_aether.num_nebulas = 1;
        g_aether.nebulas[0] = (aether_nebula_t){
            .x = 120 << 8, .y = 92 << 8, .radius = 44, .pad_kind = 1, /* glass pad */
            .density = 5, .pitch_shift = 0, .level = 172, .color565 = 0x679F
        };

        g_aether.num_resonators = 3;
        g_aether.resonators[0] = (aether_resonator_t){
            .x1 = 30 << 8, .y1 = 68 << 8, .x2 = 104 << 8, .y2 = 44 << 8,
            .harmonicity_q4 = 16, .mod_index = 54, .release_sec_q4 = 144,
            .level = 192, .octave_offset = 0, .color565 = 0xE7FF
        };
        g_aether.resonators[1] = (aether_resonator_t){
            .x1 = 136 << 8, .y1 = 46 << 8, .x2 = 210 << 8, .y2 = 74 << 8,
            .harmonicity_q4 = 56, .mod_index = 88, .release_sec_q4 = 132,
            .level = 176, .octave_offset = 1, .color565 = 0x07FF
        };
        g_aether.resonators[2] = (aether_resonator_t){
            .x1 = 68 << 8, .y1 = 124 << 8, .x2 = 172 << 8, .y2 = 118 << 8,
            .harmonicity_q4 = 24, .mod_index = 62, .release_sec_q4 = 136,
            .level = 182, .octave_offset = 0, .color565 = 0xB5FF
        };

        g_aether.num_particles = 3;
        g_aether.particles[0] = (aether_particle_t){
            .x = 58 * 256, .y = 94 * 256, .vx = 32 * 256, .vy = -22 * 256,
            .radius = 3, .voice_enabled = 1, .octave_offset = 0, .level = 64,
            .active = 1, .color565 = 0xFFFF
        };
        g_aether.particles[1] = (aether_particle_t){
            .x = 184 * 256, .y = 96 * 256, .vx = -30 * 256, .vy = -18 * 256,
            .radius = 3, .voice_enabled = 0, .octave_offset = 0, .level = 58,
            .active = 1, .color565 = 0xBFFF
        };
        g_aether.particles[2] = (aether_particle_t){
            .x = 122 << 8, .y = 58 << 8, .vx = 18 << 8, .vy = 32 << 8,
            .radius = 3, .voice_enabled = 1, .octave_offset = 1, .level = 56,
            .active = 1, .color565 = 0xFFE8
        };
    } else if (preset_id == AETHER_PRESET_ON_LAND) {
        /* Ambient 4: On Land (1982) — deep serene nocturnal marshland & warm reverse clouds */
        g_aether.scale = AETHER_SCALE_A_MIN_PENT;
        g_aether.play_voice = AETHER_VOICE_WARM_CHOIR;
        g_aether.gravity_q6 = 44;
        g_aether.time_scale_q6 = 30;
        g_aether.friction = 4;
        g_aether.shimmer_mix = 192;
        g_aether.shimmer_decay = 236;
        g_aether.shimmer_amount = 88;
        g_aether.frip_decay = 232;
        g_aether.frip_mix = 185;
        g_aether.frip_eco_send = 148;
        g_aether.frip_half_speed = 1;
        g_aether.frip_reverse = 1;
        g_aether.frip_loop_scale = 248;

        g_aether.num_planets = 2;
        g_aether.planets[0] = (aether_planet_t){
            .x = 72 << 8, .y = 162 << 8, .radius = 13, .gravity_radius = 90,
            .mass_q8 = 280, .polarity = 1, .octave_offset = -2, .osc2_semi = 7,
            .sub_level = 165, .fm_depth = 18, .cutoff = 36, .prox_cutoff_mod = 95,
            .level = 138, .color565 = 0x4B28 /* dark moss */
        };
        g_aether.planets[1] = (aether_planet_t){
            .x = 170 << 8, .y = 136 << 8, .radius = 11, .gravity_radius = 84,
            .mass_q8 = 240, .polarity = 1, .octave_offset = -1, .osc2_semi = 12,
            .sub_level = 115, .fm_depth = 16, .cutoff = 42, .prox_cutoff_mod = 95,
            .level = 112, .color565 = 0x730B /* peat amber */
        };

        g_aether.num_nebulas = 2;
        g_aether.nebulas[0] = (aether_nebula_t){
            .x = 92 << 8, .y = 114 << 8, .radius = 48, .pad_kind = 0,
            .density = 4, .pitch_shift = -12, .level = 175, .color565 = 0x39CE
        };
        g_aether.nebulas[1] = (aether_nebula_t){
            .x = 156 << 8, .y = 96 << 8, .radius = 44, .pad_kind = 2,
            .density = 3, .pitch_shift = 0, .level = 160, .color565 = 0x528A
        };

        g_aether.num_resonators = 1;
        g_aether.resonators[0] = (aether_resonator_t){
            .x1 = 76 << 8, .y1 = 180 << 8, .x2 = 166 << 8, .y2 = 174 << 8,
            .harmonicity_q4 = 24, .mod_index = 44, .release_sec_q4 = 152,
            .level = 156, .octave_offset = -1, .color565 = 0x9C68
        };

        g_aether.num_particles = 2;
        g_aether.particles[0] = (aether_particle_t){
            .x = 84 << 8, .y = 74 << 8, .vx = 20 << 8, .vy = 14 << 8,
            .radius = 3, .voice_enabled = 0, .octave_offset = -1, .level = 60,
            .active = 1, .color565 = 0xAD55
        };
        g_aether.particles[1] = (aether_particle_t){
            .x = 162 * 256, .y = 122 * 256, .vx = -18 * 256, .vy = -14 * 256,
            .radius = 3, .voice_enabled = 0, .octave_offset = -1, .level = 58,
            .active = 1, .color565 = 0x7BEF
        };
    } else if (preset_id == AETHER_PRESET_HIRAJOSHI) {
        g_aether.scale = AETHER_SCALE_FS_HIRAJOSHI;
        g_aether.play_voice = AETHER_VOICE_GLASS_HARP;
        g_aether.gravity_q6 = 46;
        g_aether.time_scale_q6 = 38;
        g_aether.friction = 3;

        g_aether.num_planets = 1;
        g_aether.planets[0] = (aether_planet_t){
            .x = 120 << 8, .y = 128 << 8, .radius = 13, .gravity_radius = 100,
            .mass_q8 = 300, .polarity = 1, .octave_offset = -1, .osc2_semi = 7,
            .sub_level = 130, .fm_depth = 20, .cutoff = 48, .prox_cutoff_mod = 100,
            .level = 140, .color565 = 0xC43F
        };

        g_aether.num_nebulas = 1;
        g_aether.nebulas[0] = (aether_nebula_t){
            .x = 64 << 8, .y = 124 << 8, .radius = 42, .pad_kind = 1,
            .density = 4, .pitch_shift = 0, .level = 162, .color565 = 0x2EB7
        };

        g_aether.num_resonators = 3;
        g_aether.resonators[0] = (aether_resonator_t){
            .x1 = 72 << 8, .y1 = 52 << 8, .x2 = 172 << 8, .y2 = 48 << 8,
            .harmonicity_q4 = 44, .mod_index = 48, .release_sec_q4 = 124,
            .level = 170, .octave_offset = 0, .color565 = 0x07FF
        };
        g_aether.resonators[1] = (aether_resonator_t){
            .x1 = 186 << 8, .y1 = 80 << 8, .x2 = 198 << 8, .y2 = 172 << 8,
            .harmonicity_q4 = 24, .mod_index = 38, .release_sec_q4 = 112,
            .level = 165, .octave_offset = 0, .color565 = 0xFD20
        };
        g_aether.resonators[2] = (aether_resonator_t){
            .x1 = 54 << 8, .y1 = 190 << 8, .x2 = 156 << 8, .y2 = 196 << 8,
            .harmonicity_q4 = 32, .mod_index = 52, .release_sec_q4 = 132,
            .level = 162, .octave_offset = -1, .color565 = 0x36B3
        };

        g_aether.num_particles = 2;
        g_aether.particles[0] = (aether_particle_t){
            .x = 74 << 8, .y = 88 << 8, .vx = 26 << 8, .vy = 14 << 8,
            .radius = 3, .voice_enabled = 0, .level = 60, .active = 1, .color565 = 0xFFE8
        };
        g_aether.particles[1] = (aether_particle_t){
            .x = 158 * 256, .y = 148 * 256, .vx = -24 * 256, .vy = -20 * 256,
            .radius = 3, .voice_enabled = 0, .level = 60, .active = 1, .color565 = 0xBFFF
        };
    } else {
        /* JUST INTONATION DRIFT */
        g_aether.scale = AETHER_SCALE_JUST_INTONATION;
        g_aether.play_voice = AETHER_VOICE_FRIPP_SUSTAIN;
        g_aether.gravity_q6 = 48;
        g_aether.time_scale_q6 = 50;
        g_aether.friction = 2;
        g_aether.frip_reverse = 1;
        g_aether.frip_decay = 232;

        g_aether.num_planets = 1;
        g_aether.planets[0] = (aether_planet_t){
            .x = 92 << 8, .y = 136 << 8, .radius = 12, .gravity_radius = 96,
            .mass_q8 = 270, .polarity = 1, .octave_offset = -1, .osc2_semi = 7,
            .sub_level = 165, .fm_depth = 24, .cutoff = 50, .prox_cutoff_mod = 120,
            .level = 160, .color565 = 0x3DFD
        };

        g_aether.num_nebulas = 2;
        g_aether.nebulas[0] = (aether_nebula_t){
            .x = 88 << 8, .y = 78 << 8, .radius = 44, .pad_kind = 2,
            .density = 5, .pitch_shift = 0, .level = 175, .color565 = 0xC43F
        };
        g_aether.nebulas[1] = (aether_nebula_t){
            .x = 166 << 8, .y = 142 << 8, .radius = 42, .pad_kind = 0,
            .density = 4, .pitch_shift = -12, .level = 165, .color565 = 0x845F
        };

        g_aether.num_resonators = 1;
        g_aether.resonators[0] = (aether_resonator_t){
            .x1 = 124 << 8, .y1 = 56 << 8, .x2 = 202 << 8, .y2 = 84 << 8,
            .harmonicity_q4 = 32, .mod_index = 54, .release_sec_q4 = 140,
            .level = 185, .octave_offset = 0, .color565 = 0x36B3
        };

        g_aether.num_particles = 2;
        g_aether.particles[0] = (aether_particle_t){
            .x = 58 << 8, .y = 82 << 8, .vx = 30 << 8, .vy = 18 << 8,
            .radius = 3, .voice_enabled = 1, .level = 74, .active = 1, .color565 = 0xFFE8
        };
        g_aether.particles[1] = (aether_particle_t){
            .x = 174 * 256, .y = 104 * 256, .vx = -26 * 256, .vy = 20 * 256,
            .radius = 3, .voice_enabled = 1, .octave_offset = 1, .level = 64,
            .active = 1, .color565 = 0xBFFF
        };
    }

    /* Seed initial trail coordinates cleanly; keep particles as silent fireflies
     * so empty space has true stillness between resonator & nebula events. */
    for (unsigned i = 0; i < g_aether.num_particles; ++i) {
        g_aether.particles[i].voice_enabled = 0;
        uint8_t px = (uint8_t)(g_aether.particles[i].x >> 8);
        uint8_t py = (uint8_t)(g_aether.particles[i].y >> 8);
        for (unsigned k = 0; k < AETHER_TRAIL_LEN; ++k) {
            g_aether.particles[i].trail_x[k] = px;
            g_aether.particles[i].trail_y[k] = py;
        }
    }
    aether_fm1_apply_voice_adsr(g_aether.play_voice);
    s_pad_bloom_ticks = 240U; /* calm ~8 s opening space before first distant pad */
}

static uint32_t zen_next(uint32_t *st) {
    uint32_t x = *st ? *st : 0x6D2B79F5U;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *st = x;
    return x;
}

static int zen_range(uint32_t *st, int lo, int hi) {
    if (hi <= lo) return lo;
    return lo + (int)(zen_next(st) % (uint32_t)(hi - lo + 1));
}

static void trigger_ambient_pad_swell(uint8_t x, uint8_t y, int8_t oct_off, uint8_t level, uint8_t delay_blocks);

void aether_fm1_randomize_meditative(uint32_t seed) {
    if (seed == 0U) seed = 0xAE741978U;
    uint32_t rng = seed;

    /* Preserve master level & drone duration; gently fade/clear previous voices & tape */
    uint8_t saved_lvl = g_aether.master_level ? g_aether.master_level : 108U;
    uint8_t saved_dur = (g_aether.drone_dur_sec >= 4U && g_aether.drone_dur_sec <= 24U) ? g_aether.drone_dur_sec : 10U;
    uint8_t saved_preset = g_aether.preset_id;
    s_master_q15 = 0; /* smooth click-free fade-in on Zen Random */
    memset(&g_aether, 0, sizeof g_aether);
    memset(s_fm_voices, 0, sizeof s_fm_voices);
    memset(s_grains, 0, sizeof s_grains);

    g_aether.preset_id = saved_preset;
    g_aether.zen_seed = seed;
    g_aether.master_level = saved_lvl;
    g_aether.drone_dur_sec = saved_dur;
    g_aether.drone_hold_ticks = 0U; /* manual timed drone: silent until played! */
    g_aether.drone_manual_inc = 0U;
    g_aether.sim_playing = 1;
    g_aether.prng_state = zen_next(&rng);

    /* 1. Curated serene scales only (never chaotic microtonal noise) */
    static const uint8_t k_zen_scales[5] = {
        AETHER_SCALE_C_LYDIAN,
        AETHER_SCALE_D_DORIAN,
        AETHER_SCALE_A_MIN_PENT,
        AETHER_SCALE_FS_HIRAJOSHI,
        AETHER_SCALE_JUST_INTONATION
    };
    static const int8_t k_zen_roots[3] = {0, 5, 7};
    static const int8_t k_zen_osc2[3] = {0, 7, 12};
    static const int8_t k_zen_neb_pitch[4] = {-12, 0, 0, 7};
    static const uint8_t k_zen_harm[4] = {16, 24, 32, 44};
    static const uint16_t k_zen_pcol[5] = {0x5E7F, 0xFD20, 0x5D94, 0xAD7F, 0x9C9F};
    static const uint16_t k_zen_ncol[4] = {0x845F, 0x679F, 0x9CDF, 0x5B5F};
    static const uint16_t k_zen_rcol[4] = {0x07FF, 0xFFE8, 0xB5FF, 0xA6F7};

    g_aether.scale = k_zen_scales[zen_next(&rng) % 5U];
    g_aether.transpose_semi = k_zen_roots[zen_next(&rng) % 3U];
    g_aether.play_voice = (uint8_t)(zen_next(&rng) % AETHER_VOICE_COUNT);

    /* 2. Calm, floating physics (never frantic pinball collisions) */
    g_aether.gravity_q6    = (uint8_t)zen_range(&rng, 28, 56);
    g_aether.time_scale_q6 = (uint8_t)zen_range(&rng, 26, 48);
    g_aether.friction      = (uint8_t)zen_range(&rng, 1, 5);

    /* 3. Lush Shimmer & asynchronous Frippertronics tape (smooth wipe avoids clash) */
    g_aether.shimmer_mix    = (uint8_t)zen_range(&rng, 168, 218);
    g_aether.shimmer_decay  = (uint8_t)zen_range(&rng, 218, 240);
    g_aether.shimmer_amount = (uint8_t)zen_range(&rng, 110, 205);
    g_aether.shimmer_freeze = 0;

    g_aether.chorus_mix     = (uint8_t)zen_range(&rng, 88, 152);
    g_aether.pp_mix         = (uint8_t)zen_range(&rng, 92, 156);
    g_aether.pp_time        = (uint8_t)zen_range(&rng, 108, 224);
    g_aether.pp_feedback    = (uint8_t)zen_range(&rng, 104, 160);

    g_aether.frip_enabled    = 1;
    g_aether.frip_rec        = 1;
    g_aether.frip_decay      = (uint8_t)zen_range(&rng, 216, 236);
    g_aether.frip_mix        = (uint8_t)zen_range(&rng, 152, 198);
    g_aether.frip_eco_send   = (uint8_t)zen_range(&rng, 115, 175);
    g_aether.frip_half_speed = (uint8_t)((zen_next(&rng) & 1U) != 0U);
    g_aether.frip_reverse    = (uint8_t)((zen_next(&rng) % 5U) < 2U);
    g_aether.frip_loop_scale = (uint8_t)zen_range(&rng, 212, 255);
    g_aether.frip_wipe_blocks = 24; /* gentle fade-clear of old tape memory */

    /* 4. 1 or 2 warm, silky Drone Planets (strictly bounded cutoff & FM) */
    g_aether.num_planets = (uint8_t)zen_range(&rng, 1, 2);
    for (unsigned i = 0; i < g_aether.num_planets; ++i) {
        int px = g_aether.num_planets == 1
            ? zen_range(&rng, 88, 152)
            : (i == 0 ? zen_range(&rng, 58, 98) : zen_range(&rng, 142, 184));
        int py = i == 0 ? zen_range(&rng, 134, 172) : zen_range(&rng, 92, 132);
        g_aether.planets[i] = (aether_planet_t){
            .x = px * 256,
            .y = py * 256,
            .radius = (uint16_t)(i == 0 ? 12 : 10),
            .gravity_radius = (uint16_t)zen_range(&rng, 76, 98),
            .mass_q8 = (int16_t)zen_range(&rng, 200, 310),
            .polarity = 1,
            .octave_offset = (int8_t)(i == 0 ? -1 : 0),
            .osc2_semi = k_zen_osc2[zen_next(&rng) % 3U],
            .sub_level = (uint8_t)(i == 0 ? zen_range(&rng, 115, 165) : zen_range(&rng, 60, 100)),
            .fm_depth = (uint8_t)zen_range(&rng, 10, 30),
            .cutoff = (uint8_t)zen_range(&rng, 38, 72),
            .prox_cutoff_mod = (uint8_t)zen_range(&rng, 85, 125),
            .level = (uint8_t)(i == 0 ? zen_range(&rng, 110, 146) : zen_range(&rng, 88, 118)),
            .color565 = k_zen_pcol[(zen_next(&rng) + i) % 5U]
        };
    }

    /* 5. 1 or 2 lush Granular Nebulas */
    g_aether.num_nebulas = (uint8_t)zen_range(&rng, 1, 2);
    for (unsigned i = 0; i < g_aether.num_nebulas; ++i) {
        int nx = i == 0 ? zen_range(&rng, 68, 126) : zen_range(&rng, 128, 176);
        int ny = zen_range(&rng, 72, 132);
        g_aether.nebulas[i] = (aether_nebula_t){
            .x = nx * 256,
            .y = ny * 256,
            .radius = (uint16_t)zen_range(&rng, 38, 52),
            .pad_kind = (uint8_t)(zen_next(&rng) % 3U),
            .density = (uint8_t)zen_range(&rng, 3, 6),
            .pitch_shift = k_zen_neb_pitch[zen_next(&rng) % 4U],
            .level = (uint8_t)zen_range(&rng, 155, 190),
            .color565 = k_zen_ncol[(zen_next(&rng) + i) % 4U]
        };
    }

    /* 6. 1 to 3 gentle harp/chime Resonator Lines (long serene tails) */
    g_aether.num_resonators = (uint8_t)zen_range(&rng, 1, 3);
    for (unsigned i = 0; i < g_aether.num_resonators; ++i) {
        int x1 = i == 0 ? zen_range(&rng, 26, 62)
               : (i == 1 ? zen_range(&rng, 132, 162) : zen_range(&rng, 64, 96));
        int y1 = i == 0 ? zen_range(&rng, 52, 86)
               : (i == 1 ? zen_range(&rng, 150, 184) : zen_range(&rng, 114, 144));
        int x2 = x1 + zen_range(&rng, 56, 82);
        if (x2 > 218) x2 = 218;
        int y2 = y1 + zen_range(&rng, -26, 22);
        if (y2 < 34) y2 = 34;
        if (y2 > 188) y2 = 188;
        g_aether.resonators[i] = (aether_resonator_t){
            .x1 = x1 * 256, .y1 = y1 * 256,
            .x2 = x2 * 256, .y2 = y2 * 256,
            .harmonicity_q4 = k_zen_harm[zen_next(&rng) % 4U],
            .mod_index = (uint8_t)zen_range(&rng, 34, 78),
            .release_sec_q4 = (uint8_t)zen_range(&rng, 108, 154),
            .level = (uint8_t)zen_range(&rng, 155, 186),
            .octave_offset = (int8_t)(i == 2 ? -1 : 0),
            .color565 = k_zen_rcol[(zen_next(&rng) + i) % 4U]
        };
    }

    /* 7. 2 or 3 slow drifting firefly Particles */
    g_aether.num_particles = (uint8_t)zen_range(&rng, 2, 3);
    for (unsigned i = 0; i < g_aether.num_particles; ++i) {
        int px = zen_range(&rng, 44, 196);
        int py = zen_range(&rng, 52, 174);
        int vx = zen_range(&rng, 16, 30) * ((zen_next(&rng) & 1U) ? 1 : -1);
        int vy = zen_range(&rng, 14, 26) * ((zen_next(&rng) & 1U) ? 1 : -1);
        g_aether.particles[i] = (aether_particle_t){
            .x = px * 256, .y = py * 256,
            .vx = vx * 256, .vy = vy * 256,
            .radius = 3,
            .voice_enabled = 0, /* silent drifting firefly — allows true pockets of silence */
            .octave_offset = (int8_t)(i == 1U ? 1 : 0),
            .level = (uint8_t)zen_range(&rng, 50, 68),
            .active = 1,
            .color565 = i == 0 ? 0xFFE8 : (i == 1 ? 0xBFFF : 0xF5FF)
        };
        for (unsigned k = 0; k < AETHER_TRAIL_LEN; ++k) {
            g_aether.particles[i].trail_x[k] = (uint8_t)px;
            g_aether.particles[i].trail_y[k] = (uint8_t)py;
        }
    }

    aether_fm1_apply_voice_adsr(g_aether.play_voice);

    /* 8. Immediately bloom 1 gossamer slow-swelling ambient pad tone, then let silence breathe */
    uint8_t pad1_y = (uint8_t)zen_range(&rng, 84, 146);
    trigger_ambient_pad_swell((uint8_t)zen_range(&rng, 56, 184), pad1_y, 0, 78, 0);
    s_pad_bloom_ticks = 480U; /* next organic pad swell in ~16 seconds (allows stillness!) */
}

void aether_fm1_init(void) {
    init_tables();
    memset(s_tape_l, 0xFF, sizeof s_tape_l); /* 0xFF = u-law silence (0) */
    memset(s_tape_r, 0xFF, sizeof s_tape_r);
    memset(s_fdn0, 0, sizeof s_fdn0);
    memset(s_fdn1, 0, sizeof s_fdn1);
    memset(s_fdn2, 0, sizeof s_fdn2);
    memset(s_fdn3, 0, sizeof s_fdn3);
    memset(s_fdn_pos, 0, sizeof s_fdn_pos);
    memset(s_fdn_lp, 0, sizeof s_fdn_lp);
    memset(s_chor_l, 0, sizeof s_chor_l);
    memset(s_chor_r, 0, sizeof s_chor_r);
    s_chor_pos = 0;
    s_chor_lfo_l = 0U;
    s_chor_lfo_r = 0x40000000U; /* 90-degree quadrature stereo width */
    memset(s_pp_l, 0, sizeof s_pp_l);
    memset(s_pp_r, 0, sizeof s_pp_r);
    s_pp_pos = 0;
    s_pp_time_cur = 4600U;
    s_pp_dec = 0;
    s_pp_acc_l = s_pp_acc_r = 0;
    s_pp_prev_l = s_pp_cur_l = s_pp_prev_r = s_pp_cur_r = 0;
    s_pp_lp_l = s_pp_lp_r = s_pp_out_lp_l = s_pp_out_lp_r = 0;
    s_cmd_w = s_cmd_r = 0;
    aether_fm1_load_preset(AETHER_PRESET_EVENING_STAR);
}

/* ============================================================================
 * 6. VOICE TRIGGERING & LIVE PERFORM ACTIONS (CONTROL TASK)
 * ============================================================================ */

static void queue_fm_voice(const aether_fm_voice_t *v) {
    aether_cmd_t cmd;
    memset(&cmd, 0, sizeof cmd);
    cmd.type = 1;
    cmd.fm = *v;
    push_cmd(&cmd);
}

static void queue_grain(const aether_grain_t *g) {
    aether_cmd_t cmd;
    memset(&cmd, 0, sizeof cmd);
    cmd.type = 2;
    cmd.gr = *g;
    push_cmd(&cmd);
}

static void queue_note_off(uint8_t note_tag) {
    aether_cmd_t cmd;
    memset(&cmd, 0, sizeof cmd);
    cmd.type = 4;
    cmd.note_tag = note_tag;
    push_cmd(&cmd);
}

uint32_t aether_fm1_attack_ms(uint8_t raw) {
    return 20U + ((uint32_t)raw * (uint32_t)raw * 3980U) / 65025U;
}

uint32_t aether_fm1_decay_ms(uint8_t raw) {
    return 80U + ((uint32_t)raw * (uint32_t)raw * 5920U) / 65025U;
}

uint32_t aether_fm1_release_ms(uint8_t raw) {
    return 80U + ((uint32_t)raw * (uint32_t)raw * 9920U) / 65025U;
}

void aether_fm1_apply_voice_adsr(uint8_t play_voice) {
    if (play_voice == AETHER_VOICE_FRIPP_SUSTAIN) {
        g_aether.env_attack  = 104; /* ~680 ms silky ebow swell */
        g_aether.env_decay   = 120; /* ~1.39 s */
        g_aether.env_sustain = 225; /* ~88% endless singing sustain */
        g_aether.env_release = 158; /* ~3.9 s velvet tail */
    } else if (play_voice == AETHER_VOICE_WARM_CHOIR) {
        g_aether.env_attack  = 160; /* ~1.58 s slow cathedral pad bloom */
        g_aether.env_decay   = 140; /* ~1.86 s */
        g_aether.env_sustain = 212; /* ~83% lush hold */
        g_aether.env_release = 192; /* ~5.7 s ethereal tail */
    } else if (play_voice == AETHER_VOICE_GLASS_HARP) {
        g_aether.env_attack  = 44;  /* ~138 ms bowed glass bloom */
        g_aether.env_decay   = 128; /* ~1.57 s clear decay */
        g_aether.env_sustain = 45;  /* ~18% crystalline sustain */
        g_aether.env_release = 136; /* ~2.9 s shimmer release */
    } else {
        /* ENO FELT PIANO */
        g_aether.env_attack  = 28;  /* ~68 ms soft felt cushion */
        g_aether.env_decay   = 108; /* ~1.14 s warm piano decay */
        g_aether.env_sustain = 78;  /* ~31% soft sustain */
        g_aether.env_release = 112; /* ~2.0 s natural release */
    }
}

static void trigger_ambient_pad_swell(uint8_t x, uint8_t y, int8_t oct_off, uint8_t level, uint8_t delay_blocks) {
    aether_fm_voice_t v;
    memset(&v, 0, sizeof v);
    v.active = 1;
    v.voice_kind = 4; /* warm choir / velvet ambient pad */
    v.env_stage = AETHER_ENV_ATTACK;
    v.note_tag = 0xFFU; /* one-shot autonomous swell */
    v.use_adsr = 0;
    v.delay_blocks = delay_blocks;
    v.inc_c = aether_quantize_y_to_inc(y, g_aether.scale, oct_off, g_aether.transpose_semi);
    v.inc_m = v.inc_c * 2U;
    /* Warm detuned fifth harmonic for lush Brian Eno / Apollo pad bloom */
    v.inc_o = (uint32_t)(((uint64_t)v.inc_c * 3U) >> 1) + (v.inc_c >> 9);
    v.attack_step = 8388607 / 132000; /* ~3.0 s ultra-smooth slow swell */
    v.release_delta = 16;             /* ~10.3 s gentle meditative fade-out */
    v.mod_env_q15 = 380;
    v.mod_decay_mul = 32740;
    v.lp_alpha = 4200;                /* warm silky lowpass (~900 Hz) */
    pan_gains_from_x(x, &v.pan_l, &v.pan_r);
    int32_t sc = (int32_t)level;
    v.pan_l = (int16_t)((v.pan_l * sc) >> 7);
    v.pan_r = (int16_t)((v.pan_r * sc) >> 7);
    v.shimmer_send = 238;
    v.tape_send = (uint8_t)((g_aether.frip_eco_send * 3U) >> 2);
    queue_fm_voice(&v);
    push_burst(1, x, y, 0x9CDF);
    imprint_tape_bead(0x9CDF);
}

static void trigger_resonator_voice(const aether_resonator_t *r, uint8_t hit_x, uint8_t hit_y, uint8_t vel) {
    if (r->muted) return;
    aether_fm_voice_t v;
    memset(&v, 0, sizeof v);
    v.active = 1;
    v.voice_kind = 0;
    v.env_stage = AETHER_ENV_ATTACK;
    v.note_tag = 0xFFU; /* one-shot resonator string */
    v.use_adsr = 0;
    v.inc_c = aether_quantize_y_to_inc(hit_y, g_aether.scale, r->octave_offset, g_aether.transpose_semi);
    v.inc_m = (uint32_t)(((uint64_t)v.inc_c * r->harmonicity_q4) >> 4);
    v.attack_step = (int32_t)(8388607 / 2200); /* ~50ms cushioned soft harp/bell bloom */
    /* Map release_sec_q4 (8..160 = 0.5..10 s) cleanly to release_delta */
    uint32_t rel_ms = ((uint32_t)r->release_sec_q4 * 1000U) >> 4;
    if (rel_ms < 250U) rel_ms = 250U;
    uint32_t rdel = 164180U / rel_ms;
    if (rdel < 16U) rdel = 16U;
    if (rdel > 800U) rdel = 800U;
    v.release_delta = (uint16_t)rdel;
    v.mod_env_q15 = ((int32_t)r->mod_index * (int32_t)(64 + ((vel * 160) >> 8))) >> 3;
    if (v.mod_env_q15 > 2600) v.mod_env_q15 = 2600;
    v.mod_decay_mul = 32660;
    v.lp_alpha = (uint16_t)(3600U + ((uint32_t)vel * 5200U) / 255U); /* silky warm highs */
    pan_gains_from_x(hit_x, &v.pan_l, &v.pan_r);
    /* Balanced ambient level so collisions never poke out harshly */
    int32_t scale = ((int32_t)r->level * (int32_t)(64 + ((vel * 160) >> 8))) >> 10;
    v.pan_l = (int16_t)((v.pan_l * scale) >> 7);
    v.pan_r = (int16_t)((v.pan_r * scale) >> 7);
    v.shimmer_send = 225;
    v.tape_send = g_aether.frip_eco_send;
    queue_fm_voice(&v);
}

static void trigger_play_note(uint8_t midi_note, uint8_t velocity, uint8_t spawn_particle, uint8_t note_tag) {
    int m = (int)midi_note + (int)g_aether.transpose_semi + (int)g_aether.octave_shift * 12;
    if (m < 24) m = 24;
    if (m > 108) m = 108;

    uint8_t norm_y = (uint8_t)clamp_s32(230 - ((m - 36) * 210) / 48, 22, 222);
    uint8_t norm_x = (uint8_t)clamp_s32(24 + ((m - 36) * 192) / 48, 20, 220);

    aether_fm_voice_t v;
    memset(&v, 0, sizeof v);
    v.active = 1;
    v.env_stage = AETHER_ENV_ATTACK;
    v.note_tag = note_tag;
    v.use_adsr = 1;
    v.inc_c = s_midi_inc[m];

    /* Compute Attack / Decay / Sustain / Release directly from live ADSR parameters */
    uint32_t atk_ms = aether_fm1_attack_ms(g_aether.env_attack);
    uint32_t atk_samples = (atk_ms * 44118U) / 1000U;
    if (atk_samples < 128U) atk_samples = 128U;
    v.attack_step = (int32_t)(8388607U / atk_samples);
    if (v.attack_step < 1) v.attack_step = 1;
    v.sustain_q23 = (int32_t)g_aether.env_sustain * 32896;
    v.decay_delta = lut_interp17(s_dec_delta_lut, g_aether.env_decay);
    v.release_delta = lut_interp17(s_rel_delta_lut, g_aether.env_release);

    uint8_t pv = g_aether.play_voice;
    if (pv == AETHER_VOICE_FRIPP_SUSTAIN) {
        v.voice_kind = 2;
        v.is_vibrato = 1;
        v.inc_m = 115000U; /* ~1.18 Hz ultra-subtle breathing ebow drift (zero wobble!) */
        v.inc_o = v.inc_c + (v.inc_c >> 9);
        v.mod_env_q15 = 1;
        v.mod_decay_mul = 32767;
        v.lp_alpha = 4800;
    } else if (pv == AETHER_VOICE_WARM_CHOIR) {
        v.voice_kind = 4;
        v.inc_m = v.inc_c * 2U;
        v.inc_o = (uint32_t)(((uint64_t)v.inc_c * 3U) >> 1) + (v.inc_c >> 9); /* warm detuned fifth */
        v.mod_env_q15 = 380;
        v.mod_decay_mul = 32740;
        v.lp_alpha = 4200;
    } else if (pv == AETHER_VOICE_GLASS_HARP) {
        v.voice_kind = 3;
        v.inc_m = (uint32_t)(((uint64_t)v.inc_c * 44U) >> 4); /* 2.75 soft bowed glass */
        v.inc_o = v.inc_c * 2U;
        v.mod_env_q15 = 1400;
        v.mod_decay_mul = 32690;
        v.lp_alpha = 7600;
    } else {
        /* ENO FELT PIANO — ultra-soft damped felt cushion, zero hard transient */
        v.voice_kind = 1;
        v.inc_m = v.inc_c * 2U;
        v.inc_o = v.inc_c * 2U;
        v.mod_env_q15 = 720;
        v.mod_decay_mul = 32620;
        v.lp_alpha = 4400;
    }

    /* Gentle ambient keyboard level so played notes blend smoothly into drones & shimmer */
    int32_t vel_scale = 26 + ((int32_t)velocity * 38) / 127;
    pan_gains_from_x(norm_x, &v.pan_l, &v.pan_r);
    v.pan_l = (int16_t)((v.pan_l * vel_scale) >> 7);
    v.pan_r = (int16_t)((v.pan_r * vel_scale) >> 7);
    v.shimmer_send = 235;
    v.tape_send = 220;
    queue_fm_voice(&v);

    /* Optional Evening Star reverse-bloom echo (one-shot) */
    if (g_aether.frip_reverse) {
        aether_fm_voice_t rev;
        memset(&rev, 0, sizeof rev);
        rev.active = 1;
        rev.voice_kind = 5;
        rev.env_stage = AETHER_ENV_ATTACK;
        rev.note_tag = 0xFFU;
        rev.use_adsr = 0;
        rev.delay_blocks = 160; /* ~0.46s delayed backwards bloom */
        rev.inc_c = v.inc_c * 2U;
        rev.attack_step = 8388607 / 42000; /* ~0.95s slow backwards swell */
        rev.release_delta = 1800;          /* crisp backwards cutoff */
        rev.lp_alpha = 11000;
        rev.pan_l = (int16_t)(v.pan_r >> 1);
        rev.pan_r = (int16_t)(v.pan_l >> 1);
        rev.shimmer_send = 240;
        rev.tape_send = 240;
        queue_fm_voice(&rev);
    }

    push_burst(0, norm_x, norm_y, 0x07E0);
    imprint_tape_bead(0xFD20);

    if (spawn_particle) {
        unsigned slot = g_aether.num_particles;
        if (slot >= AETHER_MAX_PARTICLES) {
            slot = (unsigned)(next_prng() % AETHER_MAX_PARTICLES);
        } else {
            g_aether.num_particles++;
        }
        aether_particle_t *pt = &g_aether.particles[slot];
        memset(pt, 0, sizeof *pt);
        pt->active = 1;
        pt->x = (int32_t)norm_x << 8;
        pt->y = (int32_t)norm_y << 8;
        int32_t r1 = (int32_t)(next_prng() & 31U) - 16;
        pt->vx = (norm_x < 120 ? 20 : -20) * 256;
        pt->vy = (r1 - 8) * 256;
        pt->radius = 3;
        pt->voice_enabled = 0; /* played note already sounds; particle excites strings & nebulas */
        pt->level = 64;
        pt->color565 = 0xBFFF;
        for (unsigned k = 0; k < AETHER_TRAIL_LEN; ++k) {
            pt->trail_x[k] = norm_x;
            pt->trail_y[k] = norm_y;
        }
    }
}

void aether_fm1_note_on(uint8_t midi_note, uint8_t velocity, uint8_t spawn_particle) {
    trigger_play_note(midi_note, velocity, spawn_particle, (uint8_t)(128U + (midi_note & 127U)));
}

void aether_fm1_note_off(uint8_t midi_note) {
    queue_note_off((uint8_t)(128U + (midi_note & 127U)));
}

uint8_t aether_fm1_key_to_midi(uint8_t key_index_0_26) {
    /* Map the 27 physical FM-1 keys cleanly into quantized scale degrees! */
    uint8_t y = (uint8_t)clamp_s32(226 - ((int32_t)key_index_0_26 * 196) / 26, 20, 226);
    return aether_quantize_y_to_midi(y, g_aether.scale, 0, 0);
}

void aether_fm1_play_key(uint8_t key_index_0_26) {
    if (key_index_0_26 >= 27U) return;
    trigger_play_note(aether_fm1_key_to_midi(key_index_0_26), 104, 1, key_index_0_26);
}

void aether_fm1_release_key(uint8_t key_index_0_26) {
    if (key_index_0_26 >= 27U) return;
    queue_note_off(key_index_0_26);
}

void aether_fm1_trigger_drone(uint8_t midi_note_or_0) {
    uint8_t dur = g_aether.drone_dur_sec;
    if (dur < 4U) dur = 4U;
    if (dur > 24U) dur = 24U;
    g_aether.drone_hold_ticks = (uint16_t)dur * 30U;

    if (midi_note_or_0 > 0U) {
        int m = (int)midi_note_or_0 + (int)g_aether.transpose_semi + (int)g_aether.octave_shift * 12 - 12;
        if (m < 24) m = 24;
        if (m > 84) m = 84;
        g_aether.drone_manual_inc = s_midi_inc[m];
    } else {
        g_aether.drone_manual_inc = 0U;
    }

    /* Visual ripple around active planets */
    for (unsigned j = 0; j < g_aether.num_planets; ++j) {
        push_burst(1, (uint8_t)(g_aether.planets[j].x >> 8),
                      (uint8_t)(g_aether.planets[j].y >> 8),
                      g_aether.planets[j].color565);
    }
}

void aether_fm1_release_drone(void) {
    g_aether.drone_hold_ticks = 0U;
}

void aether_fm1_kinetic_pulse(void) {
    for (unsigned i = 0; i < g_aether.num_particles; ++i) {
        aether_particle_t *pt = &g_aether.particles[i];
        int32_t dx = (pt->x >> 8) - 120;
        int32_t dy = (pt->y >> 8) - 120;
        uint32_t len = isqrt32((uint32_t)(dx * dx + dy * dy));
        if (len < 4U) len = 4U;
        pt->vx += ((-dy * 42) / (int32_t)len + (dx * 16) / (int32_t)len) * 256;
        pt->vy += ((dx * 42) / (int32_t)len + (dy * 16) / (int32_t)len) * 256;
        push_burst(0, (uint8_t)(pt->x >> 8), (uint8_t)(pt->y >> 8), 0xFD20);
    }
}

void aether_fm1_wipe_tape(void) {
    g_aether.frip_wipe_blocks = 80;
    for (unsigned i = 0; i < AETHER_TAPE_BEADS; ++i) g_aether.tape_beads[i].active = 0;
    aether_cmd_t cmd;
    memset(&cmd, 0, sizeof cmd);
    cmd.type = 3;
    push_cmd(&cmd);
}

void aether_fm1_cycle_chord(int delta) {
    static const int8_t chords[6] = {0, 2, 4, 5, 7, 9};
    int cur_idx = 0;
    for (int i = 0; i < 6; ++i) {
        if (chords[i] == g_aether.transpose_semi) { cur_idx = i; break; }
    }
    cur_idx = (cur_idx + delta) % 6;
    if (cur_idx < 0) cur_idx += 6;
    g_aether.transpose_semi = chords[cur_idx];
}

void aether_fm1_nudge_planet(uint8_t planet_idx, int dx, int dy) {
    if (planet_idx >= g_aether.num_planets) return;
    int32_t nx = (g_aether.planets[planet_idx].x >> 8) + dx;
    int32_t ny = (g_aether.planets[planet_idx].y >> 8) + dy;
    g_aether.planets[planet_idx].x = clamp_s32(nx, 24, 216) << 8;
    g_aether.planets[planet_idx].y = clamp_s32(ny, 30, 210) << 8;
}

void aether_fm1_rotate_resonator(uint8_t res_idx, int delta) {
    if (res_idx >= g_aether.num_resonators) return;
    aether_resonator_t *r = &g_aether.resonators[res_idx];
    int32_t ny1 = (r->y1 >> 8) + delta * 3;
    int32_t ny2 = (r->y2 >> 8) - delta * 3;
    r->y1 = clamp_s32(ny1, 30, 216) << 8;
    r->y2 = clamp_s32(ny2, 30, 216) << 8;
}

/* ============================================================================
 * 7. 30 Hz DETERMINISTIC 2D PHYSICS (RUNS ON CONTROL TASK — ZERO IRQ LOAD!)
 * ============================================================================ */

void aether_fm1_physics_step(void) {
    g_aether.sim_ticks++;

    /* Update visual playhead angles & fade bursts/beads */
    uint32_t eff_len_l = (AETHER_TAPE_L_LEN * (uint32_t)g_aether.frip_loop_scale) >> 8;
    uint32_t eff_len_r = (AETHER_TAPE_R_LEN * (uint32_t)g_aether.frip_loop_scale) >> 8;
    if (eff_len_l < 1024U) eff_len_l = 1024U;
    if (eff_len_r < 1024U) eff_len_r = 1024U;
    g_aether.tape_head_l = (uint8_t)(((s_tape_pos_l % eff_len_l) * 255U) / eff_len_l);
    g_aether.tape_head_r = (uint8_t)(((s_tape_pos_r % eff_len_r) * 255U) / eff_len_r);

    for (unsigned i = 0; i < AETHER_BURST_MAX; ++i) {
        if (g_aether.bursts[i].active) {
            if (++g_aether.bursts[i].age >= 20U) g_aether.bursts[i].active = 0;
        }
    }
    uint8_t bead_fade = (uint8_t)clamp_s32((256 - g_aether.frip_decay) >> 4, 1, 8);
    for (unsigned i = 0; i < AETHER_TAPE_BEADS; ++i) {
        if (g_aether.tape_beads[i].active) {
            if (g_aether.tape_beads[i].alpha <= bead_fade) g_aether.tape_beads[i].active = 0;
            else g_aether.tape_beads[i].alpha = (uint8_t)(g_aether.tape_beads[i].alpha - bead_fade);
        }
    }

    /* Manual timed Drone Planet countdown ALWAYS runs (even when physics is paused!)
     * so drones strictly respect their time limit and smoothly fade out to silence. */
    if (g_aether.drone_hold_ticks > 0U) {
        g_aether.drone_hold_ticks--;
    }

    /* Update Drone Planet pitch/filter targets even while paused so manual drones track keys */
    for (unsigned j = 0; j < g_aether.num_planets; ++j) {
        aether_planet_t *pl = &g_aether.planets[j];
        uint8_t py = (uint8_t)clamp_s32(pl->y >> 8, 0, 239);
        uint8_t px = (uint8_t)clamp_s32(pl->x >> 8, 0, 239);
        uint32_t inc1 = (g_aether.drone_manual_inc != 0U)
            ? (j == 0U ? g_aether.drone_manual_inc
                       : (uint32_t)(((uint64_t)g_aether.drone_manual_inc * 98193ULL) >> 16))
            : aether_quantize_y_to_inc(py, g_aether.scale, pl->octave_offset, g_aether.transpose_semi);
        pl->phase_inc = inc1;
        uint32_t inc2 = (pl->osc2_semi == 12) ? (inc1 * 2U)
                      : (pl->osc2_semi == 7)  ? (uint32_t)(((uint64_t)inc1 * 98193ULL) >> 16)
                                              : inc1;
        pl->phase_inc2 = inc2 + (inc2 >> 9);
        pan_gains_from_x(px, &pl->pan_l, &pl->pan_r);

        uint32_t cut = (uint32_t)pl->cutoff + (((uint32_t)pl->proximity * pl->prox_cutoff_mod) >> 8);
        if (cut > 255U) cut = 255U;
        uint32_t tide_phase = ((g_aether.sim_ticks >> 1) * (2U + j) + j * 97U) & 255U;
        uint32_t tide_tri = tide_phase < 128U ? tide_phase : (255U - tide_phase);
        uint32_t breath_q8 = 166U + ((tide_tri * 90U) >> 7);
        uint32_t eff_cut = (cut * breath_q8) >> 8;
        pl->eff_alpha = (uint16_t)(700U + eff_cut * 68U);
        uint32_t fmd = (uint32_t)pl->fm_depth + (pl->proximity >> 1);
        pl->eff_fm_shift = (uint16_t)(fmd > 255U ? 255U : fmd);
    }

    if (!g_aether.sim_playing) return;

    /* Decay resonator vibration, cooldowns, nebula energy & planet proximity */
    for (unsigned i = 0; i < g_aether.num_resonators; ++i) {
        aether_resonator_t *r = &g_aether.resonators[i];
        r->vibration = (uint8_t)((r->vibration * 224U) >> 8);
        r->vib_phase = (uint8_t)(r->vib_phase + 38U);
        for (unsigned j = 0; j < AETHER_MAX_PARTICLES; ++j) {
            if (r->cooldown[j]) r->cooldown[j]--;
        }
    }
    for (unsigned i = 0; i < g_aether.num_nebulas; ++i) {
        g_aether.nebulas[i].energy = (uint8_t)((g_aether.nebulas[i].energy * 218U) >> 8);
    }
    for (unsigned i = 0; i < g_aether.num_planets; ++i) {
        g_aether.planets[i].proximity = 0;
    }

    /* Effective dt scaled by time_scale_q6 (base 1/30 s) */
    int32_t dt_q8 = (g_aether.time_scale_q6 * 256) / (64 * 30); /* Q8 seconds (~8.5 @ 1.0x) */
    if (dt_q8 < 1) dt_q8 = 1;
    int32_t drag_q8 = 256 - ((int32_t)g_aether.friction >> 2);
    if (drag_q8 < 220) drag_q8 = 220;

    for (unsigned pi = 0; pi < g_aether.num_particles; ++pi) {
        aether_particle_t *pt = &g_aether.particles[pi];
        if (!pt->active) continue;

        int32_t px = pt->x >> 8;
        int32_t py = pt->y >> 8;
        int32_t ax = 0, ay = 0;

        /* 1. Gravity from Drone Planets */
        for (unsigned j = 0; j < g_aether.num_planets; ++j) {
            aether_planet_t *pl = &g_aether.planets[j];
            int32_t dx = (pl->x >> 8) - px;
            int32_t dy = (pl->y >> 8) - py;
            int32_t dist_sq = dx * dx + dy * dy;
            uint32_t dist = isqrt32((uint32_t)dist_sq);
            if (dist < pl->gravity_radius && dist > 1U) {
                uint32_t prox = ((pl->gravity_radius - dist) * 230U) / pl->gravity_radius;
                uint32_t psum = (uint32_t)pl->proximity + prox;
                pl->proximity = (uint8_t)(psum > 255U ? 255U : psum);

                int32_t f_num = ((int32_t)g_aether.gravity_q6 * (int32_t)pl->mass_q8 * (int32_t)pl->polarity) >> 5;
                int32_t f_mag = (f_num * 96) / (dist_sq + 120);
                ax += (dx * f_mag) / (int32_t)dist;
                ay += (dy * f_mag) / (int32_t)dist;
            }
        }

        /* Symplectic Euler integration */
        pt->vx = (((pt->vx + ((ax * dt_q8) >> 1)) * drag_q8) >> 8);
        pt->vy = (((pt->vy + ((ay * dt_q8) >> 1)) * drag_q8) >> 8);

        /* Speed clamp (<= 115 px/s in 240x240 space) */
        int32_t svx = pt->vx >> 8, svy = pt->vy >> 8;
        uint32_t spd = isqrt32((uint32_t)(svx * svx + svy * svy));
        if (spd > 115U) {
            pt->vx = (pt->vx * 115) / (int32_t)spd;
            pt->vy = (pt->vy * 115) / (int32_t)spd;
            spd = 115U;
        }
        pt->speed_norm = (uint8_t)((spd * 255U) / 115U);

        int32_t prev_x = px, prev_y = py;
        pt->x += (pt->vx * dt_q8) >> 8;
        pt->y += (pt->vy * dt_q8) >> 8;

        /* Wall bounce inside 240x240 frame (leave 18px top/bottom HUD margin) */
        if (pt->x < (6 << 8)) { pt->x = 6 << 8; pt->vx = (pt->vx < 0 ? -pt->vx : pt->vx); }
        else if (pt->x > (233 << 8)) { pt->x = 233 << 8; pt->vx = -(pt->vx > 0 ? pt->vx : -pt->vx); }
        if (pt->y < (22 << 8)) { pt->y = 22 << 8; pt->vy = (pt->vy < 0 ? -pt->vy : pt->vy); }
        else if (pt->y > (220 << 8)) { pt->y = 220 << 8; pt->vy = -(pt->vy > 0 ? pt->vy : -pt->vy); }

        px = pt->x >> 8;
        py = pt->y >> 8;

        /* 2. Resonator Line Collisions */
        for (unsigned ri = 0; ri < g_aether.num_resonators; ++ri) {
            aether_resonator_t *r = &g_aether.resonators[ri];
            int32_t ax1 = r->x1 >> 8, ay1 = r->y1 >> 8;
            int32_t bx2 = r->x2 >> 8, by2 = r->y2 >> 8;
            int32_t ldx = bx2 - ax1, ldy = by2 - ay1;
            int32_t len_sq = ldx * ldx + ldy * ldy;
            if (len_sq < 16) continue;

            int32_t t_q8 = clamp_s32((((px - ax1) * ldx + (py - ay1) * ldy) * 256) / len_sq, 0, 256);
            int32_t cx = ax1 + ((t_q8 * ldx) >> 8);
            int32_t cy = ay1 + ((t_q8 * ldy) >> 8);
            int32_t ddx = px - cx, ddy = py - cy;

            if (ddx * ddx + ddy * ddy <= 36) { /* 6px collision radius */
                uint32_t llen = isqrt32((uint32_t)len_sq);
                if (llen < 1U) llen = 1U;
                /* Normal vector in Q8 */
                int32_t nx = (-ldy * 256) / (int32_t)llen;
                int32_t ny = (ldx * 256) / (int32_t)llen;
                if ((prev_x - cx) * nx + (prev_y - cy) * ny < 0) { nx = -nx; ny = -ny; }

                int32_t vn = ((pt->vx >> 8) * nx + (pt->vy >> 8) * ny) >> 8;
                if (vn < 0) {
                    pt->vx -= (2 * vn * nx);
                    pt->vy -= (2 * vn * ny);
                    pt->x = (cx << 8) + nx * 6;
                    pt->y = (cy << 8) + ny * 6;

                    if (r->cooldown[pi] == 0) {
                        r->cooldown[pi] = 28; /* ~0.93 s breathing space between string touches */
                        uint8_t vel = (uint8_t)clamp_s32((-vn) * 4, 35, 255);
                        if (vel > r->vibration) r->vibration = vel;
                        r->last_hit_t = (uint8_t)(t_q8 > 255 ? 255 : t_q8);
                        trigger_resonator_voice(r, (uint8_t)clamp_s32(cx, 0, 239), (uint8_t)clamp_s32(cy, 0, 239), vel);
                        push_burst(0, (uint8_t)clamp_s32(cx, 0, 239), (uint8_t)clamp_s32(cy, 0, 239), r->color565);
                        imprint_tape_bead(r->color565);
                    }
                }
            }
        }

        /* 3. Granular Nebula Cloud Triggers */
        for (unsigned ni = 0; ni < g_aether.num_nebulas; ++ni) {
            aether_nebula_t *neb = &g_aether.nebulas[ni];
            int32_t ndx = px - (neb->x >> 8);
            int32_t ndy = py - (neb->y >> 8);
            uint32_t ndist = isqrt32((uint32_t)(ndx * ndx + ndy * ndy));
            if (ndist <= neb->radius) {
                uint8_t pres = (uint8_t)clamp_s32(((int32_t)(neb->radius - ndist) * 255) / (int32_t)neb->radius, 40, 255);
                if (pres > neb->energy) neb->energy = pres;
                if (!neb->muted) {
                    uint16_t step_acc = (uint16_t)(neb->density * (16U + (pt->speed_norm >> 3)));
                    neb->grain_acc[pi] = (uint16_t)(neb->grain_acc[pi] + step_acc);
                    if (neb->grain_acc[pi] >= 480U) {
                        neb->grain_acc[pi] -= 480U;
                        aether_grain_t gr;
                        memset(&gr, 0, sizeof gr);
                        gr.active = 1;
                        gr.pad_kind = neb->pad_kind;
                        uint32_t rel_x = (uint32_t)clamp_s32(((ndx + (int32_t)neb->radius) * 1024) / (int32_t)(neb->radius * 2U), 0, 2000);
                        gr.read_pos_q12 = ((rel_x + (next_prng() & 127U)) % AETHER_PAD_LEN) << 12;
                        /* Pitch ratio from particle Y relative to C4 (s_midi_inc[60]) */
                        uint32_t inc = aether_quantize_y_to_inc((uint8_t)clamp_s32(py, 0, 239), g_aether.scale, 0, g_aether.transpose_semi);
                        uint32_t ref = s_midi_inc[60];
                        uint32_t rate_q12 = (uint32_t)(((uint64_t)inc << 12) / (ref ? ref : 1U));
                        if (neb->pitch_shift <= -12) rate_q12 >>= 1;
                        else if (neb->pitch_shift >= 12) rate_q12 <<= 1;
                        gr.rate_q12 = (uint32_t)clamp_s32((int32_t)rate_q12, 1024, 16384);
                        gr.dur_samples = 14000; /* ~317ms lush overlapping grain */
                        pan_gains_from_x((uint8_t)clamp_s32(px, 0, 239), &gr.pan_l, &gr.pan_r);
                        gr.gain = (uint8_t)(((uint32_t)neb->level * pres) >> 9);
                        queue_grain(&gr);
                        push_burst(1, (uint8_t)clamp_s32(px, 0, 239), (uint8_t)clamp_s32(py, 0, 239), neb->color565);
                    }
                }
            }
        }

        /* Update particle DSP pitch & pan targets (100% lock-free word writes) */
        pt->phase_inc = aether_quantize_y_to_inc((uint8_t)clamp_s32(py, 0, 239), g_aether.scale, pt->octave_offset, g_aether.transpose_semi);
        pan_gains_from_x((uint8_t)clamp_s32(px, 0, 239), &pt->pan_l, &pt->pan_r);

        /* Append visual trail point */
        pt->trail_head = (uint8_t)((pt->trail_head + 1U) % AETHER_TRAIL_LEN);
        pt->trail_x[pt->trail_head] = (uint8_t)clamp_s32(px, 0, 239);
        pt->trail_y[pt->trail_head] = (uint8_t)clamp_s32(py, 0, 239);
    }

    /* Autonomous slow-swelling ambient pads (in Zen Random & Eno pad presets) */
    uint8_t pad_mode = (g_aether.zen_seed != 0U)
        || g_aether.preset_id == AETHER_PRESET_AIRPORTS
        || g_aether.preset_id == AETHER_PRESET_DISCREET_MUSIC
        || g_aether.preset_id == AETHER_PRESET_APOLLO
        || g_aether.preset_id == AETHER_PRESET_ON_LAND
        || g_aether.preset_id == AETHER_PRESET_JUST_DRIFT;
    if (pad_mode) {
        if (s_pad_bloom_ticks > 0U) {
            s_pad_bloom_ticks--;
        } else {
            /* 35% chance of an intentional Eno silence breath so distant reverb can dissolve */
            if (g_aether.active_voices < 4U && (next_prng() % 100U) >= 35U) {
                uint8_t px = (uint8_t)(38U + (next_prng() % 164U));
                uint8_t py = (uint8_t)(62U + (next_prng() % 98U));
                int8_t oct = (g_aether.preset_id == AETHER_PRESET_ON_LAND) ? -1 : 0;
                uint8_t lvl = (uint8_t)(62U + (next_prng() % 22U));
                trigger_ambient_pad_swell(px, py, oct, lvl, 0);
            }
            /* Generous 15 .. 28 second gap so silence and distant reverb memory can shine */
            s_pad_bloom_ticks = (uint16_t)(450U + (next_prng() % 390U));
        }
    }
}

/* ============================================================================
 * 8. REAL-TIME FIXED-POINT AUDIO ENGINE (FM1_AUDIO_CODE IN SRAM, 128 FRAMES)
 * ============================================================================ */

FM1_AUDIO_CODE void aether_fm1_render(int32_t *output_q23, unsigned frames) {
    if (!output_q23 || frames != FM1_BLOCK_FRAMES) return;

    /* 1. Drain control->audio command queue (lock-free, bounded <= 8 commands/block) */
    unsigned drained = 0;
    while (s_cmd_r != s_cmd_w && drained < 8U) {
        const aether_cmd_t *cmd = &s_cmd_q[s_cmd_r];
        if (cmd->type == 1) {
            /* Spawn FM voice into free slot, or quietest active slot (de-clicked!) */
            unsigned slot = 0;
            int32_t quietest = 0x7FFFFFFF;
            for (unsigned i = 0; i < AETHER_MAX_FM_VOICES; ++i) {
                if (!s_fm_voices[i].active) { slot = i; break; }
                if (s_fm_voices[i].env_q23 < quietest) {
                    quietest = s_fm_voices[i].env_q23;
                    slot = i;
                }
            }
            if (s_fm_voices[slot].active) {
                int32_t env15 = s_fm_voices[slot].env_q23 >> 8;
                int32_t old_sig = (s_fm_voices[slot].lp_state * env15) >> 15;
                s_declick_l += (old_sig * (int32_t)s_fm_voices[slot].pan_l) >> 15;
                s_declick_r += (old_sig * (int32_t)s_fm_voices[slot].pan_r) >> 15;
            }
            s_fm_voices[slot] = cmd->fm;
        } else if (cmd->type == 2) {
            /* Never hard-cut an active grain! Only spawn into a truly free slot -> zero grain clicks */
            for (unsigned i = 0; i < AETHER_MAX_GRAINS; ++i) {
                if (!s_grains[i].active) {
                    s_grains[i] = cmd->gr;
                    break;
                }
            }
        } else if (cmd->type == 3) {
            /* Progressive wipe (handled 256 B/block below — never stall the 2.9 ms audio IRQ!) */
            s_wipe_cursor = AETHER_TAPE_R_LEN;
            s_tape_prev_l = s_tape_cur_l = s_tape_prev_r = s_tape_cur_r = 0;
            s_tape_lp_l = s_tape_lp_r = s_tape_hp_l = s_tape_hp_r = 0;
            s_tape_out_lp_l = s_tape_out_lp_r = 0;
        } else if (cmd->type == 4) {
            /* True ADSR Note-Off: smoothly transition held note(s) into Release stage */
            uint8_t tag = cmd->note_tag;
            for (unsigned i = 0; i < AETHER_MAX_FM_VOICES; ++i) {
                if (s_fm_voices[i].active && s_fm_voices[i].note_tag == tag &&
                    s_fm_voices[i].env_stage != AETHER_ENV_RELEASE) {
                    s_fm_voices[i].env_stage = AETHER_ENV_RELEASE;
                }
            }
        }
        s_cmd_r = (uint8_t)((s_cmd_r + 1U) % AETHER_CMD_Q_LEN);
        ++drained;
    }

    /* Progressive non-blocking tape zeroing (256 bytes/block = <5 us, zero DMA overruns!) */
    if (s_wipe_cursor > 0U) {
        unsigned chunk = s_wipe_cursor > 256U ? 256U : (unsigned)s_wipe_cursor;
        uint32_t start = s_wipe_cursor - chunk;
        for (unsigned i = 0; i < chunk; ++i) {
            uint32_t idx = start + i;
            if (idx < AETHER_TAPE_L_LEN) s_tape_l[idx] = 0xFFU;
            s_tape_r[idx] = 0xFFU;
        }
        s_wipe_cursor = start;
    }

    if (g_aether.frip_wipe_blocks) g_aether.frip_wipe_blocks--;

    /* Pre-calculate per-block live ADSR targets (zero division in SRAM IRQ!) */
    const int32_t live_sustain_q23 = (int32_t)g_aether.env_sustain * 32896;
    const uint16_t live_decay_delta = lut_interp17(s_dec_delta_lut, g_aether.env_decay);
    const uint16_t live_release_delta = lut_interp17(s_rel_delta_lut, g_aether.env_release);

    /* Pre-calculate per-block Frippertronics & Shimmer constants */
    const uint32_t eff_len_l = (AETHER_TAPE_L_LEN * (uint32_t)g_aether.frip_loop_scale) >> 8;
    const uint32_t eff_len_r = (AETHER_TAPE_R_LEN * (uint32_t)g_aether.frip_loop_scale) >> 8;
    const uint32_t safe_len_l = eff_len_l < 1024U ? 1024U : eff_len_l;
    const uint32_t safe_len_r = eff_len_r < 1024U ? 1024U : eff_len_r;
    const uint8_t dec_lim_l = g_aether.frip_half_speed ? 16U : 8U;
    const uint8_t dec_lim_r = g_aether.frip_half_speed ? 20U : 10U;
    const int32_t inv_dec_l_q8 = g_aether.frip_half_speed ? 16 : 32;  /* 256 / 16 or 256 / 8 */
    const int32_t inv_dec_r_q8 = g_aether.frip_half_speed ? 13 : 26;  /* ~256 / 20 or ~256 / 10 */
    const int32_t tape_fb_q8 = (g_aether.frip_enabled && !g_aether.frip_wipe_blocks) ? (int32_t)g_aether.frip_decay : 0;
    const int32_t tape_mix_q8 = (g_aether.frip_enabled && !g_aether.frip_wipe_blocks) ? (int32_t)g_aether.frip_mix : 0;
    const uint8_t tape_rec = g_aether.frip_enabled && g_aether.frip_rec && !g_aether.frip_wipe_blocks;

    const int32_t shim_fb_q15 = g_aether.shimmer_freeze
        ? 32690 /* infinite ambient chord hold */
        : (20600 + (((int32_t)g_aether.shimmer_decay * 10500) >> 8)); /* +6 dB headroom, long distant tail */
    const int32_t shim_in_shift = g_aether.shimmer_freeze ? 6 : 3;
    const int32_t shim_mix_q8 = (int32_t)g_aether.shimmer_mix;
    const int32_t shim_amt_q8 = (int32_t)g_aether.shimmer_amount;
    const int32_t chor_mix_q8 = (int32_t)g_aether.chorus_mix;
    const int32_t pp_mix_q8   = (int32_t)g_aether.pp_mix;
    const int32_t pp_fb_q8    = (int32_t)(g_aether.pp_feedback > 216U ? 216U : g_aether.pp_feedback);
    /* Map pp_time (32..255) -> 1300..7900 samples @ 11.03 kHz (~118..716 ms per side) */
    uint32_t pp_t = g_aether.pp_time < 32U ? 32U : g_aether.pp_time;
    const uint16_t pp_time_tgt = (uint16_t)(1300U + ((pp_t - 32U) * 29U));
    const int32_t master_tgt_q15 = (int32_t)g_aether.master_level << 8;

    /* Count active voices & advance block age */
    uint8_t active_v = 0, active_g = 0;
    for (unsigned i = 0; i < AETHER_MAX_FM_VOICES; ++i) {
        if (s_fm_voices[i].active) {
            s_fm_voices[i].age_blocks++;
            if (s_fm_voices[i].delay_blocks) s_fm_voices[i].delay_blocks--;
            active_v++;
        }
    }
    for (unsigned i = 0; i < AETHER_MAX_GRAINS; ++i) {
        if (s_grains[i].active) active_g++;
    }
    g_aether.active_voices = active_v;
    g_aether.active_grains = active_g;

    int32_t block_peak = 0;

    /* 2. Inner 128-frame fixed-point DSP loop (ZERO float, ZERO division, ZERO malloc!) */
    for (unsigned n = 0; n < frames; ++n) {
        int32_t dry_l = 0, dry_r = 0;
        int32_t shim_in_l = 0, shim_in_r = 0;
        int32_t tape_in_l = 0, tape_in_r = 0;

        /* --- A. Drone Planets (max 3 — manually playable, time-limited, slow ~7s fade-out!) --- */
        for (unsigned i = 0; i < g_aether.num_planets; ++i) {
            aether_planet_t *pl = &g_aether.planets[i];
            uint16_t tgt = (pl->muted || g_aether.drone_hold_ticks == 0U) ? 0U : 32767U;
            if (pl->env_q15 < tgt) {
                /* ~1.5 s gentle velvet swell-in */
                if ((n & 1U) == 0U) pl->env_q15 = (uint16_t)(pl->env_q15 + 1U);
            } else if (pl->env_q15 > tgt) {
                /* ~7.5 s ultra-smooth exponential fade-out down to pure silence */
                if ((n & 7U) == 0U) {
                    uint16_t dec = (uint16_t)(((uint32_t)pl->env_q15 * 32764U) >> 15);
                    pl->env_q15 = (dec < pl->env_q15) ? dec : (uint16_t)(pl->env_q15 - 1U);
                }
            }
            if (pl->env_q15 < 2U) continue;

            pl->phase_fm += pl->phase_inc << 1;
            /* Gentle non-aliasing analog FM glow (never reverses phase or buzzes!) */
            int32_t fm_mod = ((int32_t)fast_sine_q15(pl->phase_fm) * (int32_t)pl->eff_fm_shift) >> 1;

            pl->phase1 += pl->phase_inc + (uint32_t)fm_mod;
            pl->phase2 += pl->phase_inc2 + (uint32_t)fm_mod;
            pl->phase_sub += pl->phase_inc >> 1;

            int32_t osc = ((int32_t)fast_sine_q15(pl->phase1) >> 1)
                        + ((int32_t)fast_tri_q15(pl->phase2) >> 2)
                        + (((int32_t)fast_sine_q15(pl->phase_sub) * (int32_t)pl->sub_level) >> 10);

            /* 1-pole resonant-feel lowpass */
            pl->lp_state += ((osc - pl->lp_state) * (int32_t)pl->eff_alpha) >> 15;
            int32_t sig = (pl->lp_state * (int32_t)pl->env_q15) >> 15;
            sig = (sig * (int32_t)pl->level) >> 10;

            int32_t sl = (sig * (int32_t)pl->pan_l) >> 15;
            int32_t sr = (sig * (int32_t)pl->pan_r) >> 15;
            dry_l += sl; dry_r += sr;
            shim_in_l += (sl * 3) >> 2; shim_in_r += (sr * 3) >> 2;
        }

        /* --- B. Particles Continuous Voices (max 6 — fade smoothly to 0 in stillness!) --- */
        for (unsigned i = 0; i < g_aether.num_particles; ++i) {
            aether_particle_t *pt = &g_aether.particles[i];
            if (!pt->active || !pt->voice_enabled) continue;
            uint16_t tgt = g_aether.sim_playing
                ? (uint16_t)((pt->level * (64U + ((pt->speed_norm * 191U) >> 8))) >> 2)
                : 0U;
            if (pt->env_q15 < tgt) pt->env_q15 = (uint16_t)(pt->env_q15 + 2U);
            else if (pt->env_q15 > tgt) pt->env_q15 = (uint16_t)(pt->env_q15 - 2U);
            if (pt->env_q15 < 8U) continue;

            pt->phase += pt->phase_inc;
            int32_t raw = fast_sine_q15(pt->phase);
            int32_t sig = (raw * (int32_t)pt->env_q15) >> 17;
            int32_t sl = (sig * (int32_t)pt->pan_l) >> 15;
            int32_t sr = (sig * (int32_t)pt->pan_r) >> 15;
            dry_l += sl; dry_r += sr;
            shim_in_l += sl; shim_in_r += sr;
        }

        /* --- C. Granular Nebula Overlapping Grains (max 4) --- */
        for (unsigned i = 0; i < AETHER_MAX_GRAINS; ++i) {
            aether_grain_t *gr = &s_grains[i];
            if (!gr->active) continue;
            if (++gr->age_samples >= gr->dur_samples) {
                gr->active = 0;
                continue;
            }
            /* Fast triangular envelope (0..255) using bit-shift approximation (zero division!) */
            uint32_t half = gr->dur_samples >> 1;
            uint32_t dist = gr->age_samples < half ? gr->age_samples : (gr->dur_samples - gr->age_samples);
            int32_t env = (int32_t)((dist * 37U) >> 10); /* 7000 * 37 / 1024 ~= 253 */
            if (env > 255) env = 255;

            uint32_t idx = (gr->read_pos_q12 >> 12) & (AETHER_PAD_LEN - 1U);
            uint32_t frac = (gr->read_pos_q12 >> 4) & 0xFFU;
            int32_t s0 = s_pad_table[idx];
            int32_t s1 = s_pad_table[(idx + 1U) & (AETHER_PAD_LEN - 1U)];
            int32_t samp = s0 + (((s1 - s0) * (int32_t)frac) >> 8);
            gr->read_pos_q12 += gr->rate_q12;

            int32_t sig = (((samp * env) >> 8) * (int32_t)gr->gain) >> 9;
            int32_t sl = (sig * (int32_t)gr->pan_l) >> 15;
            int32_t sr = (sig * (int32_t)gr->pan_r) >> 15;
            dry_l += sl; dry_r += sr;
            shim_in_l += sl; shim_in_r += sr;
        }

        /* --- D. Polyphonic FM Resonators & True 4-Stage ADSR Play Voices (max 8) --- */
        for (unsigned i = 0; i < AETHER_MAX_FM_VOICES; ++i) {
            aether_fm_voice_t *v = &s_fm_voices[i];
            if (!v->active || v->delay_blocks) continue;

            if (v->env_stage == AETHER_ENV_ATTACK) {
                v->env_q23 += v->attack_step;
                if (v->env_q23 >= 8388607) {
                    v->env_q23 = 8388607;
                    v->env_stage = v->use_adsr ? AETHER_ENV_DECAY : AETHER_ENV_RELEASE;
                }
            } else if ((n & 31U) == 0U) {
                /* Pure 32-bit exponential ADSR stepping @ 1378.7 Hz (zero 64-bit math / zero div!) */
                if (v->env_stage == AETHER_ENV_DECAY) {
                    int32_t sus = v->use_adsr ? live_sustain_q23 : v->sustain_q23;
                    uint16_t ddel = v->use_adsr ? live_decay_delta : v->decay_delta;
                    int32_t diff = v->env_q23 - sus;
                    if (diff <= 1024) {
                        v->env_q23 = sus;
                        if (sus < 512) {
                            v->env_q23 = 0;
                            v->active = 0;
                            continue;
                        }
                        v->env_stage = AETHER_ENV_SUSTAIN;
                    } else {
                        int32_t step = ((diff >> 11) * (int32_t)ddel) >> 4;
                        if (step < 2) step = 2;
                        v->env_q23 -= step;
                    }
                } else if (v->env_stage == AETHER_ENV_SUSTAIN) {
                    /* Smoothly track live Sustain knob changes while a key/chord is held */
                    int32_t sus = v->use_adsr ? live_sustain_q23 : v->sustain_q23;
                    int32_t err = sus - v->env_q23;
                    if (err > 1024 || err < -1024) {
                        v->env_q23 += err >> 5;
                    } else {
                        v->env_q23 = sus;
                    }
                } else {
                    /* AETHER_ENV_RELEASE */
                    uint16_t rdel = v->use_adsr ? live_release_delta : v->release_delta;
                    int32_t step = ((v->env_q23 >> 11) * (int32_t)rdel) >> 4;
                    if (step < 2) step = 2;
                    v->env_q23 -= step;
                    if (v->env_q23 < 512) {
                        v->env_q23 = 0;
                        v->active = 0;
                        continue;
                    }
                }
            }

            if ((n & 15U) == 0U && !v->is_vibrato) {
                v->mod_env_q15 = (v->mod_env_q15 * (int32_t)v->mod_decay_mul) >> 15;
            }

            v->phase_m += v->inc_m;
            int32_t mod_sig;
            if (v->is_vibrato) {
                /* Silky +/-3 cent proportional ebow drift (never siren wobble!) */
                mod_sig = ((int32_t)fast_sine_q15(v->phase_m) * (int32_t)(v->inc_c >> 16)) >> 4;
            } else {
                /* Clean, non-aliasing bell/harp FM modulation */
                mod_sig = ((int32_t)fast_sine_q15(v->phase_m) * v->mod_env_q15) >> 1;
            }
            v->phase_c += v->inc_c + (uint32_t)mod_sig;

            int32_t osc = (v->voice_kind == 2)
                        ? fast_tri_q15(v->phase_c)
                        : fast_sine_q15(v->phase_c);
            if (v->inc_o) {
                v->phase_o += v->inc_o;
                osc = (osc * 3 + (int32_t)fast_sine_q15(v->phase_o)) >> 2;
            }

            v->lp_state += ((osc - v->lp_state) * (int32_t)v->lp_alpha) >> 15;
            int32_t sig = (v->lp_state * (v->env_q23 >> 8)) >> 15;
            int32_t sl = (sig * (int32_t)v->pan_l) >> 15;
            int32_t sr = (sig * (int32_t)v->pan_r) >> 15;

            dry_l += sl; dry_r += sr;
            shim_in_l += (sl * (int32_t)v->shimmer_send) >> 8;
            shim_in_r += (sr * (int32_t)v->shimmer_send) >> 8;
            tape_in_l += (sl * (int32_t)v->tape_send) >> 8;
            tape_in_r += (sr * (int32_t)v->tape_send) >> 8;
        }

        /* --- D2. Studio Quadrature Stereo Chorus (liquid Juno/Dimension-D width, zero wobble!) --- */
        s_chor_l[s_chor_pos] = soft_clip_q15(dry_l);
        s_chor_r[s_chor_pos] = soft_clip_q15(dry_r);
        if (chor_mix_q8 > 0) {
            s_chor_lfo_l += 27250U; /* ~0.28 Hz */
            s_chor_lfo_r += 33100U; /* ~0.34 Hz quadrature */
            int32_t d_l_q8 = (512 << 8) + (((int32_t)fast_sine_q15(s_chor_lfo_l) * 140) >> 7);
            int32_t d_r_q8 = (512 << 8) + (((int32_t)fast_sine_q15(s_chor_lfo_r) * 140) >> 7);
            uint32_t i_l = ((uint32_t)s_chor_pos - (uint32_t)(d_l_q8 >> 8)) & (AETHER_CHORUS_LEN - 1U);
            uint32_t f_l = (uint32_t)(d_l_q8 & 0xFF);
            int32_t cl0 = s_chor_l[i_l];
            int32_t cl1 = s_chor_l[(i_l - 1U) & (AETHER_CHORUS_LEN - 1U)];
            int32_t chor_l = cl0 + (((cl1 - cl0) * (int32_t)f_l) >> 8);

            uint32_t i_r = ((uint32_t)s_chor_pos - (uint32_t)(d_r_q8 >> 8)) & (AETHER_CHORUS_LEN - 1U);
            uint32_t f_r = (uint32_t)(d_r_q8 & 0xFF);
            int32_t cr0 = s_chor_r[i_r];
            int32_t cr1 = s_chor_r[(i_r - 1U) & (AETHER_CHORUS_LEN - 1U)];
            int32_t chor_r = cr0 + (((cr1 - cr0) * (int32_t)f_r) >> 8);

            int32_t cw_l = (chor_l * chor_mix_q8) >> 9;
            int32_t cw_r = (chor_r * chor_mix_q8) >> 9;
            dry_l += cw_l;
            dry_r += cw_r;
            shim_in_l += cw_l >> 1;
            shim_in_r += cw_r >> 1;
        }
        s_chor_pos = (uint16_t)((s_chor_pos + 1U) & (AETHER_CHORUS_LEN - 1U));

        /* --- D3. Warm 16-bit Stereo Ping-Pong Delay (L -> R -> L, up to 742 ms/side!) --- */
        s_pp_acc_l += dry_l;
        s_pp_acc_r += dry_r;
        if (++s_pp_dec >= 4U) {
            s_pp_dec = 0;
            int32_t in_l = s_pp_acc_l >> 2;
            int32_t in_r = s_pp_acc_r >> 2;
            s_pp_acc_l = s_pp_acc_r = 0;

            /* Smoothly slew delay time to eliminate pitch-jump clicks when turning K3 PTIM */
            if (s_pp_time_cur < pp_time_tgt) s_pp_time_cur++;
            else if (s_pp_time_cur > pp_time_tgt) s_pp_time_cur--;

            uint32_t rd_idx = ((uint32_t)s_pp_pos - (uint32_t)s_pp_time_cur) & (AETHER_PP_LEN - 1U);
            int32_t raw_pl = s_pp_l[rd_idx];
            int32_t raw_pr = s_pp_r[rd_idx];

            /* Warm analog BBD damping LP inside feedback loop */
            s_pp_lp_l += ((raw_pl - s_pp_lp_l) * 11500) >> 15;
            s_pp_lp_r += ((raw_pr - s_pp_lp_r) * 11500) >> 15;

            s_pp_prev_l = s_pp_cur_l;
            s_pp_prev_r = s_pp_cur_r;
            s_pp_cur_l = (int16_t)clamp_s32(s_pp_lp_l, -32767, 32767);
            s_pp_cur_r = (int16_t)clamp_s32(s_pp_lp_r, -32767, 32767);

            /* True cross-channel Ping-Pong: Mono input -> Left -> Right -> Left ... */
            int32_t in_mono = (in_l + in_r) >> 1;
            int32_t wr_pl = ((in_mono * 3) >> 2) + ((s_pp_lp_r * pp_fb_q8) >> 8);
            int32_t wr_pr = ((s_pp_lp_l * pp_fb_q8) >> 8);
            if (wr_pl > -8 && wr_pl < 8) wr_pl = 0;
            if (wr_pr > -8 && wr_pr < 8) wr_pr = 0;
            s_pp_l[s_pp_pos] = soft_clip_q15(wr_pl);
            s_pp_r[s_pp_pos] = soft_clip_q15(wr_pr);
            s_pp_pos = (uint16_t)((s_pp_pos + 1U) & (AETHER_PP_LEN - 1U));
        }
        int32_t pp_interp_l = s_pp_prev_l + (((int32_t)(s_pp_cur_l - s_pp_prev_l) * (int32_t)s_pp_dec) >> 2);
        int32_t pp_interp_r = s_pp_prev_r + (((int32_t)(s_pp_cur_r - s_pp_prev_r) * (int32_t)s_pp_dec) >> 2);
        s_pp_out_lp_l += ((pp_interp_l - s_pp_out_lp_l) * 10500) >> 15;
        s_pp_out_lp_r += ((pp_interp_r - s_pp_out_lp_r) * 10500) >> 15;
        int32_t pp_l = (s_pp_out_lp_l * pp_mix_q8) >> 8;
        int32_t pp_r = (s_pp_out_lp_r * pp_mix_q8) >> 8;
        shim_in_l += pp_l >> 1;
        shim_in_r += pp_r >> 1;

        /* Ecosystem bleed into Frippertronics tape loops */
        tape_in_l += (dry_l * (int32_t)g_aether.frip_eco_send) >> 9;
        tape_in_r += (dry_r * (int32_t)g_aether.frip_eco_send) >> 9;

        /* --- E. Frippertronics Dual Asynchronous u-law Stereo Tape Reels (zero div!) --- */
        s_tape_acc_l += tape_in_l;
        if (++s_tape_dec_l >= dec_lim_l) {
            s_tape_dec_l = 0;
            int32_t in_avg = (s_tape_acc_l * inv_dec_l_q8) >> 8;
            s_tape_acc_l = 0;

            s_tape_prev_l = s_tape_cur_l;
            int32_t raw_l = s_ulaw_dec[s_tape_l[s_tape_pos_l]];
            /* Warm tape 1-pole LP + gentle HP mud removal */
            s_tape_lp_l += ((raw_l - s_tape_lp_l) * 14000) >> 15;
            s_tape_hp_l += ((s_tape_lp_l - s_tape_hp_l) * 320) >> 15;
            int32_t clean_l = s_tape_lp_l - s_tape_hp_l;
            s_tape_cur_l = (int16_t)clamp_s32(clean_l, -32767, 32767);

            int32_t wr_l = (tape_rec ? in_avg : 0) + ((clean_l * tape_fb_q8) >> 8) + ((s_tape_cur_r * tape_fb_q8) >> 12);
            if (wr_l > -18 && wr_l < 18) wr_l = 0; /* dissolve cleanly into pure silence */
            s_tape_l[s_tape_pos_l] = ulaw_encode(soft_clip_q15(wr_l));
            if (++s_tape_pos_l >= safe_len_l) s_tape_pos_l = 0;
        }

        s_tape_acc_r += tape_in_r;
        if (++s_tape_dec_r >= dec_lim_r) {
            s_tape_dec_r = 0;
            int32_t in_avg = (s_tape_acc_r * inv_dec_r_q8) >> 8;
            s_tape_acc_r = 0;

            s_tape_prev_r = s_tape_cur_r;
            int32_t raw_r = s_ulaw_dec[s_tape_r[s_tape_pos_r]];
            s_tape_lp_r += ((raw_r - s_tape_lp_r) * 12500) >> 15;
            s_tape_hp_r += ((s_tape_lp_r - s_tape_hp_r) * 280) >> 15;
            int32_t clean_r = s_tape_lp_r - s_tape_hp_r;
            s_tape_cur_r = (int16_t)clamp_s32(clean_r, -32767, 32767);

            int32_t wr_r = (tape_rec ? in_avg : 0) + ((clean_r * tape_fb_q8) >> 8) + ((s_tape_cur_l * tape_fb_q8) >> 12);
            if (wr_r > -18 && wr_r < 18) wr_r = 0; /* dissolve cleanly into pure silence */
            s_tape_r[s_tape_pos_r] = ulaw_encode(soft_clip_q15(wr_r));
            if (++s_tape_pos_r >= safe_len_r) s_tape_pos_r = 0;
        }

        /* Linear-interpolated tape readback + silky warm analog LP (zero u-law grit!) */
        int32_t raw_tl = s_tape_prev_l + ((((int32_t)(s_tape_cur_l - s_tape_prev_l) * (int32_t)s_tape_dec_l) * inv_dec_l_q8) >> 8);
        int32_t raw_tr = s_tape_prev_r + ((((int32_t)(s_tape_cur_r - s_tape_prev_r) * (int32_t)s_tape_dec_r) * inv_dec_r_q8) >> 8);
        s_tape_out_lp_l += ((raw_tl - s_tape_out_lp_l) * 6200) >> 15;
        s_tape_out_lp_r += ((raw_tr - s_tape_out_lp_r) * 6200) >> 15;
        int32_t tape_l = (s_tape_out_lp_l * tape_mix_q8) >> 8;
        int32_t tape_r = (s_tape_out_lp_r * tape_mix_q8) >> 8;
        shim_in_l += tape_l >> 1;
        shim_in_r += tape_r >> 1;

        /* --- F. 4-Line Hadamard FDN Shimmer Reverb + Infinite Freeze --- */
        int32_t r0 = s_fdn0[s_fdn_pos[0]];
        int32_t r1 = s_fdn1[s_fdn_pos[1]];
        int32_t r2 = s_fdn2[s_fdn_pos[2]];
        int32_t r3 = s_fdn3[s_fdn_pos[3]];

        /* Warm distant-hall 1-pole damping per line (distant reverb memory as tail fades) */
        s_fdn_lp[0] += ((r0 - s_fdn_lp[0]) * 8600) >> 15; r0 = s_fdn_lp[0];
        s_fdn_lp[1] += ((r1 - s_fdn_lp[1]) * 8100) >> 15; r1 = s_fdn_lp[1];
        s_fdn_lp[2] += ((r2 - s_fdn_lp[2]) * 7600) >> 15; r2 = s_fdn_lp[2];
        s_fdn_lp[3] += ((r3 - s_fdn_lp[3]) * 7100) >> 15; r3 = s_fdn_lp[3];

        /* Orthogonal 4x4 Hadamard matrix (scale = 1/2 = >>1, ZERO multiplies!) */
        int32_t m0 = (r0 + r1 + r2 + r3) >> 1;
        int32_t m1 = (r0 - r1 + r2 - r3) >> 1;
        int32_t m2 = (r0 + r1 - r2 - r3) >> 1;
        int32_t m3 = (r0 - r1 - r2 + r3) >> 1;

        int32_t wet_l = (r0 + r2) >> 1;
        int32_t wet_r = (r1 + r3) >> 1;

        /* Gentle, lowpass-smoothed celestial shimmer sheen (zero crunch or intermod grit!) */
        int32_t wl_lim = clamp_s32(wet_l, -16384, 16384);
        int32_t wr_lim = clamp_s32(wet_r, -16384, 16384);
        int32_t sq_l = (wl_lim * wl_lim) >> 15;
        int32_t sq_r = (wr_lim * wr_lim) >> 15;
        s_shim_hp_l += ((sq_l - s_shim_hp_l) * 800) >> 15;
        s_shim_hp_r += ((sq_r - s_shim_hp_r) * 800) >> 15;
        s_sheen_lp_l += (((sq_l - s_shim_hp_l) - s_sheen_lp_l) * 5400) >> 15;
        s_sheen_lp_r += (((sq_r - s_shim_hp_r) - s_sheen_lp_r) * 5400) >> 15;
        int32_t sheen_l = (s_sheen_lp_l * shim_amt_q8) >> 12;
        int32_t sheen_r = (s_sheen_lp_r * shim_amt_q8) >> 12;

        int32_t f_in_l = (shim_in_l >> shim_in_shift) + (sheen_l >> 3);
        int32_t f_in_r = (shim_in_r >> shim_in_shift) + (sheen_r >> 3);

        s_fdn0[s_fdn_pos[0]] = soft_clip_q15(((m0 * shim_fb_q15) >> 15) + f_in_l);
        s_fdn1[s_fdn_pos[1]] = soft_clip_q15(((m1 * shim_fb_q15) >> 15) + f_in_r);
        s_fdn2[s_fdn_pos[2]] = soft_clip_q15(((m2 * shim_fb_q15) >> 15) - f_in_l);
        s_fdn3[s_fdn_pos[3]] = soft_clip_q15(((m3 * shim_fb_q15) >> 15) + f_in_r);

        if (++s_fdn_pos[0] >= AETHER_FDN0_LEN) s_fdn_pos[0] = 0;
        if (++s_fdn_pos[1] >= AETHER_FDN1_LEN) s_fdn_pos[1] = 0;
        if (++s_fdn_pos[2] >= AETHER_FDN2_LEN) s_fdn_pos[2] = 0;
        if (++s_fdn_pos[3] >= AETHER_FDN3_LEN) s_fdn_pos[3] = 0;

        int32_t shim_l = ((wet_l + sheen_l) * shim_mix_q8) >> 8;
        int32_t shim_r = ((wet_r + sheen_r) * shim_mix_q8) >> 8;

        /* Decay voice-steal de-click residual smoothly (~12 ms exponential fade) */
        if (s_declick_l || s_declick_r) {
            dry_l += s_declick_l;
            dry_r += s_declick_r;
            s_declick_l = (s_declick_l * 32640) >> 15;
            s_declick_r = (s_declick_r * 32640) >> 15;
        }

        /* Smooth per-sample master volume ramp (eliminates ADC pot zipper noise!) */
        if (s_master_q15 < master_tgt_q15) {
            s_master_q15 += 4;
            if (s_master_q15 > master_tgt_q15) s_master_q15 = master_tgt_q15;
        } else if (s_master_q15 > master_tgt_q15) {
            s_master_q15 -= 4;
            if (s_master_q15 < master_tgt_q15) s_master_q15 = master_tgt_q15;
        }

        /* --- G. Master Sum, Soft Ceiling & Q15 -> Q23 Stereo Interleaved Output --- */
        int32_t sum_l = ((dry_l + pp_l + tape_l + shim_l) * s_master_q15) >> 15;
        int32_t sum_r = ((dry_r + pp_r + tape_r + shim_r) * s_master_q15) >> 15;
        int16_t out_l = soft_clip_q15(sum_l);
        int16_t out_r = soft_clip_q15(sum_r);

        output_q23[n * 2U]      = (int32_t)out_l * 256;
        output_q23[n * 2U + 1U] = (int32_t)out_r * 256;

        int32_t pk = (out_l < 0 ? -out_l : out_l) | (out_r < 0 ? -out_r : out_r);
        if (pk > block_peak) block_peak = pk;
    }

    uint8_t pk8 = (uint8_t)(block_peak >> 7);
    g_aether.meter_peak = (uint8_t)((g_aether.meter_peak * 3U + pk8) >> 2);
}

size_t aether_fm1_static_ram_bytes(void) {
    return sizeof(g_aether)
         + sizeof(s_fm_voices)
         + sizeof(s_grains)
         + sizeof(s_tape_l)
         + sizeof(s_tape_r)
         + sizeof(s_fdn0) + sizeof(s_fdn1) + sizeof(s_fdn2) + sizeof(s_fdn3)
         + sizeof(s_chor_l) + sizeof(s_chor_r)
         + sizeof(s_pp_l) + sizeof(s_pp_r)
         + sizeof(s_cmd_q)
         + sizeof(s_pad_table)
         + sizeof(s_sine_lut)
         + sizeof(s_ulaw_dec)
         + sizeof(s_midi_inc);
}
