/* SPDX-License-Identifier: GPL-3.0-only WITH GPL-3.0-linking-exception
 * AETHER-FM1 — 240x240 RGB565 Band-DMA Display & Physical Control Surface Driver
 */
#ifndef AETHER_FM1_UI_H
#define AETHER_FM1_UI_H

#include <stdint.h>
#include "fm1.h"

#ifdef __cplusplus
extern "C" {
#endif

enum aether_ui_page {
    AETHER_PAGE_SPACE = 0, /* HOME: 2D Physics Canvas + Gravity/Time/Chord/Friction */
    AETHER_PAGE_FX    = 1, /* FX1:  Shimmer Reverb & Frippertronics Tape Mix/Decay */
    AETHER_PAGE_FX2   = 2, /* FX2:  Stereo Chorus & Warm Ping-Pong Delay */
    AETHER_PAGE_LFO   = 3, /* LFO:  Frippertronics Tape Length/0.5x/Reverse/Freeze */
    AETHER_PAGE_ENV   = 4, /* ENV1: True 4-Stage Play Voice ADSR (Attack/Decay/Sustain/Release) */
    AETHER_PAGE_ENV2  = 5, /* ENV2: Play Voice, Drone Level, Drone Time & Cutoff */
    AETHER_PAGE_EDIT  = 6, /* EDIT: 2D Canvas + Move/Shape Selected Object (P/N/R) */
    AETHER_PAGE_DIAG  = 7, /* GLO:  Overload Guard, CPU, SRAM, Battery & Shimmer/Eco */
    AETHER_PAGE_COUNT = 8
};

void aether_ui_init(void);
void aether_ui_control_tick(void);
void aether_ui_handle_midi(const uint8_t *msg, size_t bytes);

/* Flash persistence (saves/restores active preset, scale, Frippertronics & tone settings) */
int aether_ui_save_flash(void);
int aether_ui_load_flash(void);

#ifdef __cplusplus
}
#endif

#endif /* AETHER_FM1_UI_H */
