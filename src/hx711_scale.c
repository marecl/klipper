// hx711_scale.c - Optimized for low-latency probing
// Klipper 0.11.0 compatible
//
// Copyright (C) 2025
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <stdint.h>
#include "board/gpio.h"
#include "board/irq.h"
#include "board/misc.h"
#include "command.h"
#include "sched.h"
#include "trsync.h"

#define MAX_CHANNELS 4

struct hx711_chan {
    struct gpio_in dout;
    struct gpio_out sclk;
    int32_t tare;
    int32_t filtered;          // fixed-point (scale 256)
    uint16_t iir_alpha_fp;     // 0-256
    int32_t last_raw;
};

static struct {
    uint8_t oid;
    uint8_t count;
    struct hx711_chan chans[MAX_CHANNELS];

    // Probing state
    uint8_t probing;
    int32_t trigger_threshold;     // in filtered counts (after tare)
    uint8_t trigger_needed;
    uint8_t trigger_consecutive;
    struct trsync *ts;
    uint8_t trigger_reason;
} scale;

static int32_t hx711_read_one(struct hx711_chan *c)
{
    // Tight wait for data ready
    uint32_t start = timer_read_time();
    while (gpio_in_read(c->dout)) {
        if (timer_is_before(start + timer_from_us(8000), timer_read_time()))
            return c->last_raw;
    }

    int32_t val = 0;
    for (int i = 0; i < 24; i++) {
        gpio_out_write(c->sclk, 1);
        val = (val << 1) | gpio_in_read(c->dout);
        gpio_out_write(c->sclk, 0);
    }
    // Gain 128
    gpio_out_write(c->sclk, 1);
    gpio_out_write(c->sclk, 0);

    if (val & 0x800000)
        val |= 0xFF000000;

    c->last_raw = val;
    return val;
}

static void hx711_sample_and_check(void)
{
    int32_t sum = 0;

    for (int i = 0; i < scale.count; i++) {
        struct hx711_chan *c = &scale.chans[i];
        int32_t raw = hx711_read_one(c);
        int32_t delta = raw - c->tare;

        // Fixed-point IIR: filtered += (delta - filtered) * alpha / 256
        int32_t diff = delta - (c->filtered >> 8);
        c->filtered += (diff * c->iir_alpha_fp) >> 8;

        sum += c->filtered >> 8;
    }

    if (!scale.probing || !scale.ts)
        return;

    if (sum >= scale.trigger_threshold) {
        if (++scale.trigger_consecutive >= scale.trigger_needed) {
            irq_disable();
            trsync_do_trigger(scale.ts, scale.trigger_reason);
            irq_enable();
            scale.probing = 0;
        }
    } else {
        scale.trigger_consecutive = 0;
    }
}

// --- Commands ---

DECL_COMMAND(command_config_hx711_scale,
             "config_hx711_scale oid=%c count=%c");
void command_config_hx711_scale(uint32_t *args)
{
    scale.oid = args[0];
    scale.count = args[1] > MAX_CHANNELS ? MAX_CHANNELS : args[1];
}

DECL_COMMAND(command_add_hx711_chan,
             "add_hx711_chan oid=%c index=%c dout_pin=%u sclk_pin=%u iir_alpha=%u");
void command_add_hx711_chan(uint32_t *args)
{
    uint8_t idx = args[1];
    if (idx >= scale.count)
        return;
    struct hx711_chan *c = &scale.chans[idx];
    c->dout = gpio_in_setup(args[2], 0);
    c->sclk = gpio_out_setup(args[3], 0);
    c->iir_alpha_fp = args[4];          // already 0-256
    c->filtered = 0;
    c->tare = 0;
}

DECL_COMMAND(command_tare_hx711_scale, "tare_hx711_scale oid=%c samples=%c");
void command_tare_hx711_scale(uint32_t *args)
{
    uint8_t n = args[1] ? args[1] : 8;
    int32_t sums[MAX_CHANNELS] = {0};

    for (int s = 0; s < n; s++) {
        for (int i = 0; i < scale.count; i++)
            sums[i] += hx711_read_one(&scale.chans[i]);
    }
    for (int i = 0; i < scale.count; i++)
        scale.chans[i].tare = sums[i] / n;
}

DECL_COMMAND(command_query_hx711_scale, "query_hx711_scale oid=%c");
void command_query_hx711_scale(uint32_t *args)
{
    hx711_sample_and_check();
    sendf("hx711_scale_data oid=%c c0=%i c1=%i c2=%i c3=%i",
          scale.oid,
          scale.chans[0].filtered >> 8,
          scale.chans[1].filtered >> 8,
          scale.chans[2].filtered >> 8,
          scale.chans[3].filtered >> 8);
}

DECL_COMMAND(command_start_hx711_probe,
             "start_hx711_probe oid=%c threshold=%i needed=%c trsync_oid=%c reason=%c");
void command_start_hx711_probe(uint32_t *args)
{
    scale.trigger_threshold = args[1];
    scale.trigger_needed = args[2] ? args[2] : 1;
    scale.trigger_consecutive = 0;
    scale.ts = trsync_oid_lookup(args[3]);
    scale.trigger_reason = args[4];
    scale.probing = 1;
}

DECL_COMMAND(command_stop_hx711_probe, "stop_hx711_probe oid=%c");
void command_stop_hx711_probe(uint32_t *args)
{
    scale.probing = 0;
    scale.ts = NULL;
}

// Background sampling task (call from main loop or timer)
void
hx711_scale_task(void)
{
    if (scale.probing)
        hx711_sample_and_check();
}
DECL_TASK(hx711_scale_task);
