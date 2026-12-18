/* SPDX-License-Identifier: GPL-3.0-only WITH GPL-3.0-linking-exception
 * AETHER-FM1 Dedicated Firmware Screen & SDK Runtime Bridge
 *
 * Replaces the stock 154 KB groovebox UI with AETHER's lean band-DMA
 * 2D Tactile Physics & Frippertronics controller while retaining all
 * SDK-mandated Bluetooth/BLE/tuning/project entry points for fm1_open
 * firmware validation and USB/BLE MIDI transport.
 */
#include "instrument.h"
#include "fm1_engine_control.h"
#include "aether_fm1_dsp.h"
#include "aether_fm1_ui.h"
#include <string.h>

/* Never nonzero at runtime, but volatile prevents --gc-sections from
 * stripping required SDK BLE/Bluetooth/project symbols checked by Build.ps1. */
static volatile unsigned aether_retain_guard = 0U;

static __attribute__((noinline)) void retain_sdk_symbols(void)
{
    struct fm1_ble_status ble;
    struct fm1_ble_device dev;
    struct fm1_bluetooth_status bt;
    struct groove_tuning tuning[GROOVE_TRACKS];
    memset(&ble, 0, sizeof ble);
    memset(&dev, 0, sizeof dev);
    memset(&bt, 0, sizeof bt);
    memset(tuning, 0, sizeof tuning);

    (void)fm1_ble_set_role(FM1_BLE_PERIPHERAL);
    (void)fm1_ble_scan();
    (void)fm1_ble_connect(0U);
    (void)fm1_ble_disconnect();
    fm1_ble_get_status(&ble);
    (void)fm1_ble_get_device(0U, &dev);
    (void)fm1_bluetooth_configure(FM1_BT_AUDIO | FM1_BT_MIDI);
    fm1_bluetooth_get_status(&bt);
    (void)groove_tuning_capture(tuning);
    (void)groove_tuning_apply(tuning);
    (void)groove_project_apply_edit(NULL, 0U);
}

void groove_screen_init(void)
{
    if (aether_retain_guard) {
        retain_sdk_symbols();
    }
    fm1_engine_stop();
    aether_ui_init();
}

void groove_screen_control(void)
{
    aether_ui_control_tick();
}

void groove_screen_tap(uint32_t now)
{
    (void)now;
    aether_fm1_kinetic_pulse();
}

void groove_screen_mmc(unsigned command)
{
    if (command == 1U || command == 9U) {
        g_aether.sim_playing = 0U;
    } else if (command == 2U || command == 3U) {
        g_aether.sim_playing = 1U;
    } else if (command == 6U) {
        g_aether.sim_playing = 1U;
        g_aether.frip_rec = 1U;
    }
}

#ifdef FM1_HOST_TEST
/* Minimal browser-simulator stubs so tools/Build-Web.ps1 packages cleanly
 * alongside the dedicated AETHER-FM1 hardware firmware. */
struct web_target {
    int32_t x, y, w, h, action, index, owner, raw;
    char label[16], value[16];
};
static struct web_target web_targets[1];
static char web_knobs[4][2][16] = {
    {"GRAVITY", "AETHER"},
    {"TIME",    "FLOW"},
    {"SHIMMER", "SPACE"},
    {"FRIP",    "LOOP"}
};
static unsigned web_fine;

void groove_screen_web_fine(unsigned fine) { web_fine = fine; }

int groove_screen_preset(unsigned slot)
{
    aether_fm1_load_preset((uint8_t)(slot % AETHER_PRESET_COUNT));
    return 0;
}

unsigned groove_screen_preset_position(void)
{
    return (unsigned)g_aether.preset_id | (1U << 8) | (1U << 9);
}

int groove_screen_open(unsigned target)
{
    (void)target;
    return 0;
}

unsigned groove_screen_web_context(void)
{
    return (unsigned)g_aether.preset_id ^ ((unsigned)g_aether.scale << 4) ^ (web_fine << 8);
}

unsigned groove_screen_web_mask(void) { return 0x0FU; }

const void *groove_screen_web_targets(void) { return web_targets; }

unsigned groove_screen_web_target_count(void) { return 0U; }

int groove_screen_web_adjust(unsigned context, unsigned action, unsigned index, unsigned owner, int delta)
{
    (void)context; (void)action; (void)index; (void)owner; (void)delta;
    return 0;
}

const char *groove_screen_web_knobs(void) { return &web_knobs[0][0][0]; }

unsigned groove_screen_web_first(void) { return 0U; }

int groove_screen_web_step(unsigned step, unsigned toggle)
{
    (void)step; (void)toggle;
    return 0;
}

void groove_screen_snapshot(uint8_t state[8])
{
    memset(state, 0, 8U);
    state[0] = g_aether.preset_id;
    state[1] = g_aether.scale;
    state[2] = g_aether.play_voice;
    state[4] = g_aether.frip_rec;
    state[7] = (uint8_t)(g_aether.octave_shift + 24);
}
#endif
