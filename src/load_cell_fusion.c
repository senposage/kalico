// Generic load cell sensor fusion
//
// Averages samples pushed by N independent sensors into a single fused
// stream.  Sensor-agnostic: any driver that can read an ADC value can
// attach a slot and call load_cell_fusion_report_sample().
//
// Copyright (C) 2026 Timo V
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "basecmd.h" // oid_alloc
#include "command.h" // DECL_COMMAND
#include "sched.h" // shutdown
#include "board/misc.h" // timer_read_time
#include "sensor_bulk.h" // sensor_bulk_report
#include "load_cell_probe.h" // load_cell_probe_report_sample
#include "load_cell_fusion.h"
#include <stdint.h>

#define MAX_FUSION_SENSORS 4
#define BYTES_PER_SAMPLE 4

struct load_cell_fusion_sensor {
    struct load_cell_fusion *fusion;
    int8_t direction;
    int32_t last_sample;
    uint8_t index;
    uint8_t updated;
    uint8_t has_error;
};

struct load_cell_fusion {
    struct sensor_bulk sb;
    struct load_cell_probe *lce;
    uint8_t oid;
    uint8_t sensor_count;
    uint8_t active;
    uint8_t dirty;
    uint32_t report_sample_count, ignored_inactive_count;
    uint32_t process_count, process_dirty_count, wait_updates_count;
    uint32_t fused_sample_count, error_sample_count, probe_report_count;
    uint32_t bulk_report_count, sensor_sample_count[MAX_FUSION_SENSORS];
    uint32_t last_report_clock, last_process_clock, last_bulk_clock;
    uint32_t last_fused_clock, max_report_to_fused_ticks;
    uint32_t last_process_ticks, max_process_ticks, max_fused_gap_ticks;
    uint16_t last_bulk_sequence;
    struct load_cell_fusion_sensor sensors[MAX_FUSION_SENSORS];
};

static uint_fast8_t
add_sample(struct load_cell_fusion *lcf, uint32_t counts)
{
    struct sensor_bulk *sb = &lcf->sb;
    sb->data[sb->data_count] = counts;
    sb->data[sb->data_count + 1] = counts >> 8;
    sb->data[sb->data_count + 2] = counts >> 16;
    sb->data[sb->data_count + 3] = counts >> 24;
    sb->data_count += BYTES_PER_SAMPLE;
    if (sb->data_count + BYTES_PER_SAMPLE > ARRAY_SIZE(sb->data)) {
        uint16_t sequence = sb->sequence;
        sensor_bulk_report(sb, lcf->oid);
        lcf->bulk_report_count++;
        lcf->last_bulk_sequence = sequence;
        lcf->last_bulk_clock = timer_read_time();
        return 1;
    }
    return 0;
}

static void
note_process_ticks(struct load_cell_fusion *lcf, uint32_t process_start)
{
    uint32_t process_ticks = timer_read_time() - process_start;
    lcf->last_process_ticks = process_ticks;
    if (process_ticks > lcf->max_process_ticks)
        lcf->max_process_ticks = process_ticks;
}

static void
note_fusion_output(struct load_cell_fusion *lcf, uint32_t output_clock)
{
    if (lcf->last_report_clock) {
        uint32_t report_to_fused = output_clock - lcf->last_report_clock;
        if (report_to_fused > lcf->max_report_to_fused_ticks)
            lcf->max_report_to_fused_ticks = report_to_fused;
    }
    if (lcf->last_fused_clock) {
        uint32_t fused_gap = output_clock - lcf->last_fused_clock;
        if (fused_gap > lcf->max_fused_gap_ticks)
            lcf->max_fused_gap_ticks = fused_gap;
    }
    lcf->last_fused_clock = output_clock;
}

/****************************************************************
 * MCU Commands
 ****************************************************************/

void
command_config_load_cell_fusion(uint32_t *args)
{
    struct load_cell_fusion *lcf = oid_alloc(args[0],
        command_config_load_cell_fusion, sizeof(*lcf));
    lcf->oid = args[0];
}
DECL_COMMAND(command_config_load_cell_fusion,
             "config_load_cell_fusion oid=%c");

void
command_load_cell_fusion_attach_probe(uint32_t *args)
{
    struct load_cell_fusion *lcf = oid_lookup(args[0],
        command_config_load_cell_fusion);
    lcf->lce = load_cell_probe_oid_lookup(args[1]);
}
DECL_COMMAND(command_load_cell_fusion_attach_probe,
             "load_cell_fusion_attach_probe oid=%c load_cell_probe_oid=%c");

void
command_query_load_cell_fusion(uint32_t *args)
{
    struct load_cell_fusion *lcf = oid_lookup(args[0],
        command_config_load_cell_fusion);
    if (!lcf->sensor_count)
        shutdown("load_cell_fusion: no sensors");
    sensor_bulk_reset(&lcf->sb);
    uint8_t i;
    for (i = 0; i < lcf->sensor_count; i++) {
        lcf->sensors[i].updated = 0;
        lcf->sensors[i].has_error = 0;
    }
    lcf->dirty = 0;
    lcf->active = args[1];
}
DECL_COMMAND(command_query_load_cell_fusion,
             "query_load_cell_fusion oid=%c active=%c");

void
command_query_load_cell_fusion_status(const uint32_t *args)
{
    uint8_t oid = args[0];
    struct load_cell_fusion *lcf = oid_lookup(oid,
        command_config_load_cell_fusion);
    uint32_t start_t = timer_read_time();
    sensor_bulk_status(&lcf->sb, oid, start_t, 0, 0);
}
DECL_COMMAND(command_query_load_cell_fusion_status,
             "query_load_cell_fusion_status oid=%c");

void
command_query_load_cell_fusion_diag(uint32_t *args)
{
    uint8_t oid = args[0];
    struct load_cell_fusion *lcf = oid_lookup(oid,
        command_config_load_cell_fusion);
    sendf("load_cell_fusion_diag oid=%c active=%c dirty=%c"
          " reports=%u ignored=%u process=%u process_dirty=%u wait=%u"
          " fused=%u"
          , oid, lcf->active, lcf->dirty, lcf->report_sample_count
          , lcf->ignored_inactive_count, lcf->process_count
          , lcf->process_dirty_count, lcf->wait_updates_count
          , lcf->fused_sample_count);
}
DECL_COMMAND_FLAGS(command_query_load_cell_fusion_diag, HF_IN_SHUTDOWN,
                   "query_load_cell_fusion_diag oid=%c");

void
command_query_load_cell_fusion_diag2(uint32_t *args)
{
    uint8_t oid = args[0];
    struct load_cell_fusion *lcf = oid_lookup(oid,
        command_config_load_cell_fusion);
    sendf("load_cell_fusion_diag2 oid=%c errors=%u probe=%u bulk=%u"
          " last_seq=%hu last_report_clock=%u last_process_clock=%u"
          " last_bulk_clock=%u"
          , oid, lcf->error_sample_count, lcf->probe_report_count
          , lcf->bulk_report_count, lcf->last_bulk_sequence
          , lcf->last_report_clock, lcf->last_process_clock
          , lcf->last_bulk_clock);
}
DECL_COMMAND_FLAGS(command_query_load_cell_fusion_diag2, HF_IN_SHUTDOWN,
                   "query_load_cell_fusion_diag2 oid=%c");

void
command_query_load_cell_fusion_sensor_diag(uint32_t *args)
{
    uint8_t oid = args[0];
    struct load_cell_fusion *lcf = oid_lookup(oid,
        command_config_load_cell_fusion);
    uint8_t i, updated_mask = 0, error_mask = 0;
    for (i = 0; i < lcf->sensor_count; i++) {
        if (lcf->sensors[i].updated)
            updated_mask |= 1 << i;
        if (lcf->sensors[i].has_error)
            error_mask |= 1 << i;
    }
    sendf("load_cell_fusion_sensor_diag oid=%c updated=%c errors=%c"
          " s0=%u s1=%u s2=%u s3=%u"
          , oid, updated_mask, error_mask, lcf->sensor_sample_count[0]
          , lcf->sensor_sample_count[1], lcf->sensor_sample_count[2]
          , lcf->sensor_sample_count[3]);
}
DECL_COMMAND_FLAGS(command_query_load_cell_fusion_sensor_diag, HF_IN_SHUTDOWN,
                   "query_load_cell_fusion_sensor_diag oid=%c");

void
command_query_load_cell_fusion_stall_diag(uint32_t *args)
{
    uint8_t oid = args[0];
    struct load_cell_fusion *lcf = oid_lookup(oid,
        command_config_load_cell_fusion);
    sendf("load_cell_fusion_stall_diag oid=%c"
          " max_report_to_fused=%u max_fused_gap=%u"
          " last_process_ticks=%u max_process_ticks=%u"
          " last_fused_clock=%u last_report_clock=%u"
          , oid, lcf->max_report_to_fused_ticks, lcf->max_fused_gap_ticks
          , lcf->last_process_ticks, lcf->max_process_ticks
          , lcf->last_fused_clock, lcf->last_report_clock);
}
DECL_COMMAND_FLAGS(command_query_load_cell_fusion_stall_diag, HF_IN_SHUTDOWN,
                   "query_load_cell_fusion_stall_diag oid=%c");


/****************************************************************
 * Public API (called by sensor drivers)
 ****************************************************************/

struct load_cell_fusion *
load_cell_fusion_oid_lookup(uint8_t oid)
{
    return oid_lookup(oid, command_config_load_cell_fusion);
}

struct load_cell_fusion_sensor *
load_cell_fusion_add_sensor(struct load_cell_fusion *lcf, uint8_t invert)
{
    if (lcf->sensor_count >= MAX_FUSION_SENSORS)
        shutdown("load_cell_fusion: too many sensors");
    struct load_cell_fusion_sensor *lcfs = &lcf->sensors[lcf->sensor_count++];
    lcfs->fusion = lcf;
    lcfs->index = lcf->sensor_count - 1;
    lcfs->direction = invert ? -1 : 1;
    return lcfs;
}

// Called by sensor drivers after reading their ADC
void
load_cell_fusion_report_sample(struct load_cell_fusion_sensor *lcfs,
                               int32_t sample, uint8_t is_error)
{
    struct load_cell_fusion *lcf = lcfs->fusion;
    lcf->report_sample_count++;
    if (lcfs->index < MAX_FUSION_SENSORS)
        lcf->sensor_sample_count[lcfs->index]++;
    lcf->last_report_clock = timer_read_time();
    if (!lcf->active) {
        lcf->ignored_inactive_count++;
        return;
    }

    lcfs->last_sample = sample;
    lcfs->updated = 1;
    lcfs->has_error = is_error;
    lcf->dirty = 1;
}

static void
load_cell_fusion_process_group(struct load_cell_fusion *lcf)
{
    lcf->process_count++;
    if (!lcf->active || !lcf->dirty)
        return;
    uint32_t process_start = timer_read_time();
    lcf->process_dirty_count++;
    lcf->last_process_clock = process_start;
    lcf->dirty = 0;

    // Wait until every sensor has reported at least once.
    uint8_t i;
    for (i = 0; i < lcf->sensor_count; i++) {
        if (!lcf->sensors[i].updated) {
            lcf->wait_updates_count++;
            note_process_ticks(lcf, process_start);
            return;
        }
    }

    // Error in any sensor: report the errored sample.
    for (i = 0; i < lcf->sensor_count; i++) {
        if (lcf->sensors[i].has_error) {
            lcf->error_sample_count++;
            note_fusion_output(lcf, timer_read_time());
            add_sample(lcf, lcf->sensors[i].last_sample);
            note_process_ticks(lcf, process_start);
            return;
        }
    }

    // Compute signed rolling average from the latest sample of each sensor.
    int32_t sum = 0;
    for (i = 0; i < lcf->sensor_count; i++)
        sum += lcf->sensors[i].direction * lcf->sensors[i].last_sample;
    int32_t fused = sum / lcf->sensor_count;
    lcf->fused_sample_count++;
    note_fusion_output(lcf, timer_read_time());
    add_sample(lcf, (uint32_t)fused);
    if (lcf->lce) {
        lcf->probe_report_count++;
        load_cell_probe_report_sample(lcf->lce, fused);
    }
    note_process_ticks(lcf, process_start);
}

void
load_cell_fusion_process_updates(void)
{
    uint8_t oid;
    struct load_cell_fusion *lcf;
    foreach_oid(oid, lcf, command_config_load_cell_fusion)
        load_cell_fusion_process_group(lcf);
}
