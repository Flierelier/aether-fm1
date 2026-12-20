/* SPDX-License-Identifier: GPL-3.0-only WITH GPL-3.0-linking-exception
 * AETHER-FM1 — Dedicated Overload-Safe Tactile Acoustic Physics & Frippertronics Firmware
 * Target: M-VAVE FM-1 (JieLi AC791N / WL82, dual-core pi32v2 @ ~240 MHz, 512 KiB SRAM)
 *
 * Strict Overload Guarantees:
 *   - 100% static allocation, ZERO malloc/free (< 58 KiB total BSS/DATA -> >140 KiB free heap)
 *   - 100% fixed-point Q15/Q23 integer DSP inside FM1_AUDIO_CODE (ZERO float/div/sinf in IRQ)
 *   - Hard voice/grain caps + adaptive tail-shedding if block load approaches DMA deadline
 *   - 2D gravity physics runs on the 30 Hz control task, never inside the 2.9 ms audio IRQ
 */
#ifndef AETHER_FM1_DSP_H
#define AETHER_FM1_DSP_H

#include <stdint.h>
#include <stddef.h>
#include "fm1.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Hard object & voice ceilings chosen for <22% CPU @ 44.118 kHz on JieLi pi32v2 */
enum {
    AETHER_MAX_PLANETS    = 3,
    AETHER_MAX_PARTICLES  = 6,
    AETHER_MAX_NEBULAS    = 2,
    AETHER_MAX_RESONATORS = 4,
    AETHER_MAX_FM_VOICES  = 8,
    AETHER_MAX_GRAINS     = 4,
    AETHER_TRAIL_LEN      = 10,
    AETHER_BURST_MAX      = 12,
    AETHER_TAPE_BEADS     = 20,

    /* Compact SRAM buffers:
     * Tape L: 16384 B (8-bit u-law @ 5515 Hz -> 2.97s @ 1x, 5.94s @ 0.5x)
     * Tape R: 20480 B (8-bit u-law @ 4412 Hz -> 4.64s @ 1x, 9.28s @ 0.5x, 1.56x Eno drift!)
     * Shimmer FDN: 4 prime int16 lines (1093 + 1361 + 1699 + 2003 = 6156 * 2 = 12312 B)
     * Built-in Granular Pad LUT: 2048 int16 samples in Flash/RODATA (0 B SRAM!)
     */
    AETHER_TAPE_L_LEN     = 16384,
    AETHER_TAPE_R_LEN     = 20480,
    AETHER_PAD_LEN        = 2048,
    AETHER_FDN0_LEN       = 1093,
    AETHER_FDN1_LEN       = 1361,
    AETHER_FDN2_LEN       = 1699,
    AETHER_FDN3_LEN       = 2003,
    AETHER_CHORUS_LEN     = 1024, /* 23.2 ms stereo chorus delay (power of 2) */
    AETHER_PP_LEN         = 8192  /* 742 ms/side @ 11.03 kHz 16-bit ping-pong (power of 2) */
};

enum aether_scale {
    AETHER_SCALE_C_LYDIAN = 0,
    AETHER_SCALE_D_DORIAN = 1,
    AETHER_SCALE_A_MIN_PENT = 2,
    AETHER_SCALE_FS_HIRAJOSHI = 3,
    AETHER_SCALE_JUST_INTONATION = 4,
    AETHER_SCALE_CONTINUOUS = 5,
    AETHER_SCALE_COUNT = 6
};

enum aether_play_voice {
    AETHER_VOICE_ENO_FELT = 0,
    AETHER_VOICE_FRIPP_SUSTAIN = 1,
    AETHER_VOICE_GLASS_HARP = 2,
    AETHER_VOICE_WARM_CHOIR = 3,
    AETHER_VOICE_COUNT = 4
};

enum aether_preset {
    AETHER_PRESET_EVENING_STAR   = 0, /* Fripp & Eno: Evening Star (1975) */
    AETHER_PRESET_AIRPORTS       = 1, /* Ambient 1: Music for Airports (1978) */
    AETHER_PRESET_DISCREET_MUSIC = 2, /* Discreet Music (1975) */
    AETHER_PRESET_APOLLO         = 3, /* Apollo: An Ending / Atmospheres (1983) */
    AETHER_PRESET_PLATEAUX       = 4, /* Ambient 2: The Plateaux of Mirror (1980) */
    AETHER_PRESET_ON_LAND        = 5, /* Ambient 4: On Land (1982) */
    AETHER_PRESET_HIRAJOSHI      = 6, /* Kankyo Ongaku: Hirajoshi Shrine */
    AETHER_PRESET_JUST_DRIFT     = 7, /* Thursday Afternoon / Just Intonation */
    AETHER_PRESET_COUNT          = 8
};

/* Coordinates are in 240x240 screen space using Q8.8 fixed-point (0 .. 61440 = 0..240 px) */
typedef struct {
    int32_t x, y;               /* Q8.8 px */
    uint16_t radius;            /* px */
    uint16_t gravity_radius;    /* px */
    int16_t mass_q8;            /* Q8.8 (256 = 1.0) */
    int8_t polarity;            /* +1 attract, -1 repel */
    int8_t octave_offset;       /* -2 .. +1 */
    int8_t osc2_semi;           /* -12 .. +12 */
    uint8_t sub_level;          /* 0..255 */
    uint8_t fm_depth;           /* 0..255 */
    uint8_t cutoff;             /* 0..255 -> 120..5200 Hz */
    uint8_t prox_cutoff_mod;    /* 0..255 */
    uint8_t level;              /* 0..255 */
    uint8_t muted;
    uint8_t proximity;          /* 0..255 live readout */
    uint16_t color565;

    /* DSP runtime state (Q15 / 32-bit phase) */
    uint32_t phase1;
    uint32_t phase2;
    uint32_t phase_sub;
    uint32_t phase_fm;
    uint32_t phase_inc;         /* smooth base phase increment */
    uint32_t phase_inc2;        /* osc2 phase increment */
    uint16_t env_q15;
    int32_t lp_state;
    int16_t pan_l, pan_r;       /* Q15 */
    uint16_t eff_alpha;         /* Q15 1-pole LP coefficient */
    uint16_t eff_fm_shift;
} aether_planet_t;

typedef struct {
    int32_t x, y;               /* Q8.8 px */
    int32_t vx, vy;             /* Q8.8 px/sec */
    uint8_t radius;
    uint8_t voice_enabled;
    int8_t octave_offset;
    uint8_t level;              /* 0..255 */
    uint8_t speed_norm;         /* 0..255 live readout */
    uint8_t active;
    uint16_t color565;
    uint8_t trail_x[AETHER_TRAIL_LEN];
    uint8_t trail_y[AETHER_TRAIL_LEN];
    uint8_t trail_head;

    /* DSP runtime */
    uint32_t phase;
    uint32_t phase_inc;
    uint16_t env_q15;
    int32_t lp_state;
    int16_t pan_l, pan_r;
} aether_particle_t;

typedef struct {
    int32_t x, y;               /* Q8.8 px */
    uint16_t radius;            /* px */
    uint8_t pad_kind;           /* 0 warm, 1 glass, 2 choir */
    uint8_t density;            /* 1..16 */
    int8_t pitch_shift;         /* -12..+12 */
    uint8_t level;              /* 0..255 */
    uint8_t muted;
    uint8_t energy;             /* 0..255 visual glow */
    uint16_t color565;
    uint16_t grain_acc[AETHER_MAX_PARTICLES];
} aether_nebula_t;

typedef struct {
    int32_t x1, y1, x2, y2;     /* Q8.8 px */
    uint8_t harmonicity_q4;     /* Q4.4: 16=1.0 harp, 44=2.75 bell, 56=3.5 glass */
    uint8_t mod_index;          /* 0..255 */
    uint8_t release_sec_q4;     /* Q4.4 seconds (8..160 = 0.5..10s) */
    uint8_t level;              /* 0..255 */
    int8_t octave_offset;
    uint8_t muted;
    uint8_t vibration;          /* 0..255 */
    uint8_t vib_phase;
    uint8_t last_hit_t;         /* 0..255 along segment */
    uint16_t color565;
    uint8_t cooldown[AETHER_MAX_PARTICLES];
} aether_resonator_t;

enum aether_env_stage {
    AETHER_ENV_ATTACK  = 0,
    AETHER_ENV_DECAY   = 1,
    AETHER_ENV_SUSTAIN = 2,
    AETHER_ENV_RELEASE = 3
};

typedef struct {
    uint8_t active;
    uint8_t voice_kind;         /* 0=resonator, 1=felt, 2=fripp, 3=harp, 4=choir, 5=reverse */
    uint8_t delay_blocks;       /* for reverse bloom offset */
    uint8_t is_vibrato;
    uint8_t env_stage;          /* enum aether_env_stage */
    uint8_t note_tag;           /* 0..26 = FM-1 key, 128..255 = MIDI note, 0xFF = one-shot */
    uint8_t use_adsr;           /* 1 = tracks global ADSR knobs, 0 = one-shot resonator/pad */
    uint32_t phase_c;
    uint32_t phase_m;
    uint32_t phase_o;
    uint32_t inc_c;
    uint32_t inc_m;
    uint32_t inc_o;
    int32_t env_q23;            /* 0 .. 8388607 */
    int32_t attack_step;        /* per sample */
    int32_t sustain_q23;        /* 0 .. 8388607 target sustain level */
    uint16_t decay_delta;       /* Q15 exponential decrement per 32 samples (Attack->Sustain) */
    uint16_t release_delta;     /* Q15 exponential decrement per 32 samples (Release->0) */
    int32_t mod_env_q15;
    uint16_t mod_decay_mul;     /* Q15 */
    int32_t lp_state;
    uint16_t lp_alpha;          /* Q15 */
    int16_t pan_l, pan_r;       /* Q15 */
    uint8_t shimmer_send;       /* 0..255 */
    uint8_t tape_send;          /* 0..255 */
    uint32_t age_blocks;
} aether_fm_voice_t;

typedef struct {
    uint8_t active;
    uint8_t pad_kind;
    uint32_t read_pos_q12;      /* Q20.12 index into AETHER_PAD_LEN */
    uint32_t rate_q12;          /* playback increment */
    uint16_t age_samples;
    uint16_t dur_samples;
    int16_t pan_l, pan_r;       /* Q15 */
    uint8_t gain;               /* 0..255 */
} aether_grain_t;

typedef struct {
    uint8_t active;
    uint8_t kind;               /* 0=hit ripple, 1=grain spark */
    uint8_t x, y;
    uint8_t age;                /* 0..24 */
    uint16_t color565;
} aether_burst_t;

typedef struct {
    uint8_t active;
    uint8_t angle_l;            /* 0..255 */
    uint8_t angle_r;            /* 0..255 */
    uint8_t alpha;              /* 0..255 */
    uint16_t color565;
} aether_tape_bead_t;

typedef struct {
    /* World & Performance parameters */
    uint8_t preset_id;
    uint8_t scale;              /* enum aether_scale */
    int8_t transpose_semi;      /* 0, 2, 4, 5, 7, 9 (I..vi) or -12..+12 */
    int8_t octave_shift;        /* -2..+2 */
    uint8_t play_voice;         /* enum aether_play_voice */
    uint8_t sim_playing;        /* 0/1 */
    uint8_t gravity_q6;         /* Q2.6: 64 = 1.0, range 0..160 */
    uint8_t time_scale_q6;      /* Q2.6: 64 = 1.0, range 12..160 */
    uint8_t friction;           /* 0..64 */

    /* Play Voice True 4-Stage ADSR Envelope (0..255 each) */
    uint8_t env_attack;         /* 0..255 -> 20 ms .. 4.0 s */
    uint8_t env_decay;          /* 0..255 -> 80 ms .. 6.0 s */
    uint8_t env_sustain;        /* 0..255 -> 0% .. 100% hold level */
    uint8_t env_release;        /* 0..255 -> 80 ms .. 10.0 s */

    /* Master Shimmer Reverb */
    uint8_t shimmer_mix;        /* 0..255 */
    uint8_t shimmer_decay;      /* 0..255 */
    uint8_t shimmer_amount;     /* 0..255 */
    uint8_t shimmer_freeze;     /* 0/1 */

    /* Studio Stereo Chorus & Warm Ping-Pong Delay */
    uint8_t chorus_mix;         /* 0..255 */
    uint8_t pp_mix;             /* 0..255 */
    uint8_t pp_time;            /* 32..255 -> ~120..720 ms per bounce */
    uint8_t pp_feedback;        /* 0..216 (up to 85% gentle feedback) */

    /* Frippertronics Dual Asynchronous Tape Reels */
    uint8_t frip_enabled;       /* 0/1 */
    uint8_t frip_rec;           /* 0/1 (TAPE REC vs LOOP HOLD) */
    uint8_t frip_decay;         /* 0..242 (up to 95%) */
    uint8_t frip_mix;           /* 0..255 */
    uint8_t frip_eco_send;      /* 0..255 */
    uint8_t frip_half_speed;    /* 0/1 */
    uint8_t frip_reverse;       /* 0/1 */
    uint8_t frip_loop_scale;    /* 64..255 (scales loop length 25%..100%) */
    uint8_t frip_wipe_blocks;   /* countdown while smoothly wiping tape */

    /* Master output level from physical potentiometer (0..127) */
    uint8_t master_level;

    /* Manual timed Drone Planet control (never drones forever!) */
    uint8_t drone_dur_sec;      /* 4..24 s maximum hold before slow fade-out */
    uint16_t drone_hold_ticks;  /* 30 Hz active hold countdown (0 = fading out / silent) */
    uint32_t drone_manual_inc;  /* 0 = planet Y pitch, nonzero = played keyboard pitch */

    /* Active object counts */
    uint8_t num_planets;
    uint8_t num_particles;
    uint8_t num_nebulas;
    uint8_t num_resonators;

    aether_planet_t planets[AETHER_MAX_PLANETS];
    aether_particle_t particles[AETHER_MAX_PARTICLES];
    aether_nebula_t nebulas[AETHER_MAX_NEBULAS];
    aether_resonator_t resonators[AETHER_MAX_RESONATORS];

    /* Visual bursts & tape memory beads for 240x240 TFT */
    aether_burst_t bursts[AETHER_BURST_MAX];
    aether_tape_bead_t tape_beads[AETHER_TAPE_BEADS];
    uint8_t tape_head_l;        /* 0..255 visual playhead angle */
    uint8_t tape_head_r;        /* 0..255 visual playhead angle */

    /* Live diagnostics (CPU load / overload guard / audio meter) */
    uint8_t meter_peak;         /* 0..255 */
    uint8_t active_voices;      /* 0..8 */
    uint8_t active_grains;      /* 0..4 */
    uint8_t cpu_load_pct;       /* 0..100 estimated/measured */
    uint32_t overloads_prevented;
    uint32_t sim_ticks;
    uint32_t prng_state;
    uint32_t zen_seed;          /* 0 = factory preset, nonzero = reproducible Zen Random world */
} aether_state_t;

/* Global state instance (static BSS, zero heap allocation) */
extern aether_state_t g_aether;

/* Initialization, presets & meditative Zen Randomizer (control task only) */
void aether_fm1_init(void);
void aether_fm1_load_preset(uint8_t preset_id);
void aether_fm1_randomize_meditative(uint32_t seed);

/* 30 Hz physics update (runs on control task, NEVER inside audio IRQ!) */
void aether_fm1_physics_step(void);

/* Live musician actions (control task or MIDI task via safe atomic queue) */
void aether_fm1_apply_voice_adsr(uint8_t play_voice);
uint32_t aether_fm1_attack_ms(uint8_t raw);
uint32_t aether_fm1_decay_ms(uint8_t raw);
uint32_t aether_fm1_release_ms(uint8_t raw);
void aether_fm1_note_on(uint8_t midi_note, uint8_t velocity, uint8_t spawn_particle);
void aether_fm1_note_off(uint8_t midi_note);
void aether_fm1_play_key(uint8_t key_index_0_26);
void aether_fm1_release_key(uint8_t key_index_0_26);
uint8_t aether_fm1_key_to_midi(uint8_t key_index_0_26);
void aether_fm1_trigger_drone(uint8_t midi_note_or_0);
void aether_fm1_release_drone(void);
void aether_fm1_kinetic_pulse(void);
void aether_fm1_wipe_tape(void);
void aether_fm1_cycle_chord(int delta);
void aether_fm1_nudge_planet(uint8_t planet_idx, int dx, int dy);
void aether_fm1_rotate_resonator(uint8_t res_idx, int delta);

/* Real-time 24-bit stereo audio render (runs in SRAM inside audio IRQ, 128 frames) */
FM1_AUDIO_CODE void aether_fm1_render(int32_t *output_q23, unsigned frames);

/* Helper: quantize screen Y (0..239) to MIDI note & 32-bit phase increment */
uint8_t aether_quantize_y_to_midi(uint8_t y, uint8_t scale, int8_t oct_off, int8_t transpose);
uint32_t aether_midi_to_phase_inc(int32_t midi_q8);
uint32_t aether_quantize_y_to_inc(uint8_t y, uint8_t scale, int8_t oct_off, int8_t transpose);

/* Exact static SRAM footprint reporter (for diagnostics screen & host verification) */
size_t aether_fm1_static_ram_bytes(void);

#ifdef __cplusplus
}
#endif

#endif /* AETHER_FM1_DSP_H */
