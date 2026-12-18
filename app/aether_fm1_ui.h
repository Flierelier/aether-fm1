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
    AETHER_PAGE_SPACE = 0,
    AETHER_PAGE_PARAMS = 1,
    AETHER_PAGE_DIAG = 2,
    AETHER_PAGE_COUNT = 3
};

void aether_ui_init(void);
void aether_ui_control_tick(void);
void aether_ui_handle_midi(const uint8_t *msg, size_t bytes);

/* Flash persistence (saves/restores active preset, scale, Frippertronics & object positions) */
int aether_ui_save_flash(void);
int aether_ui_load_flash(void);

#ifdef __cplusplus
}
#endif

#endif /* AETHER_FM1_UI_H */
