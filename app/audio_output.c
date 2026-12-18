/* SPDX-License-Identifier: GPL-3.0-only WITH GPL-3.0-linking-exception
 * AETHER-FM1 Audio Output Bridge:
 * Replaces stock groovebox audio with our overload-safe fixed-point Q15/Q23
 * AETHER-FM1 physics + Frippertronics + Shimmer engine running purely in SRAM.
 */
#include "audio_output.h"
#include "aether_fm1_dsp.h"
#include "fm1_engine_control.h"
#include "fm1_audio_io.h"

static unsigned output_gain;
static int32_t usb_pcm[FM1_BLOCK_WORDS] __attribute__((aligned(32)));
static int16_t bluetooth_pcm[FM1_BLOCK_WORDS] __attribute__((aligned(32)));

void fm1_output_reset(void) { output_gain = 0; }

static inline __attribute__((always_inline)) int32_t limit(int64_t value)
{
    if (((uint64_t)value + 8388608U) >> 24)
        return value < 0 ? -8388608 : 8388607;
    return (int32_t)value;
}

FM1_AUDIO_CODE void fm1_output_mix(int32_t *output)
{
    if (!output) return;

    /* Render dedicated AETHER-FM1 engine directly into the 24-bit stereo DMA buffer */
    aether_fm1_render(output, FM1_BLOCK_FRAMES);

    unsigned target = g_aether.master_level;
    if (target > 127U) target = 127U;
    int delta = (int)target - (int)output_gain;
    output_gain = (unsigned)((int)output_gain + (delta > 8 ? 8 : delta < -8 ? -8 : delta));

    uint16_t usb_gain[2] = {0, 0};
    int usb_frames = fm1_usb_audio_read(usb_pcm, FM1_BLOCK_FRAMES, usb_gain);
    unsigned left = ((unsigned)usb_gain[0] * output_gain) >> 7;
    unsigned right = ((unsigned)usb_gain[1] * output_gain) >> 7;

    if (usb_frames == FM1_BLOCK_FRAMES || usb_frames == -2) {
        for (unsigned i = 0; i < FM1_BLOCK_WORDS; ++i) {
            int64_t value = (int64_t)output[i];
            if (usb_frames == FM1_BLOCK_FRAMES)
                value += ((int64_t)usb_pcm[i] * ((i & 1U) ? right : left)) >> 7;
            output[i] = usb_frames == -2 ? 0 : limit(value);
        }
    }

    if (fm1_bluetooth_audio_read(bluetooth_pcm, FM1_BLOCK_FRAMES) == FM1_BLOCK_FRAMES) {
        for (unsigned i = 0; i < FM1_BLOCK_WORDS; ++i) {
            int32_t value = output[i] + (int32_t)bluetooth_pcm[i] * (int32_t)(output_gain * 2U);
            output[i] = value > 8388607 ? 8388607 : value < -8388608 ? -8388608 : value;
        }
    }

    (void)fm1_usb_audio_write(output, FM1_BLOCK_FRAMES);
}
