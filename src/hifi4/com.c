// Support for serial port over sharespace with msgbox interrupts
//
// Copyright (C) 2026  James Turton <james.turton@gmx.com>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "util.h" // memmove
#include "board/misc.h" // console_sendf
#include "board/pgm.h" // READP
#include "command.h" // DECL_CONSTANT
#include "sched.h" // sched_wake_tasks
#include "com.h" // msgbox_enable_tx_irq
#include "rpmsg.h"

#define RX_BUFFER_SIZE 192
#define TX_BUFFER_SIZE 192

static uint8_t receive_buf[RX_BUFFER_SIZE], receive_pos;
static uint8_t transmit_buf[TX_BUFFER_SIZE], transmit_pos;

DECL_CONSTANT("RECEIVE_WINDOW", RX_BUFFER_SIZE);
DECL_CONSTANT("TRANSMIT_WINDOW", TX_BUFFER_SIZE);

// RPMsg endpoint — set by rpmsg_transport_init()
static struct rpmsg_endpoint *klipper_ept;

void
com_set_endpoint(struct rpmsg_endpoint *ept)
{
    klipper_ept = ept;
}

/****************************************************************
 * Message block reading
 ****************************************************************/

static struct task_wake rpmsg_consume_wake;

// Called from RPMsg endpoint callback (interrupt context)
void
rpmsg_notify_rx(const void *data, uint32_t len)
{
    // Copy incoming RPMsg payload into the receive buffer
    uint_fast8_t rpos = receive_pos;
    uint_fast8_t space = sizeof(receive_buf) - rpos;

    if (len > space)
        len = space;  // Drop excess if buffer is full

    if (len > 0) {
        memcpy(&receive_buf[rpos], data, len);
        receive_pos = rpos + len;
    }

    sched_wake_task(&rpmsg_consume_wake);
}

// Process any incoming commands
void
rpmsg_consume_task(void)
{
    if (!sched_check_wake(&rpmsg_consume_wake))
        return;

    uint_fast8_t rpos = receive_pos, pop_count;

    // Process a message block
    int_fast8_t ret = command_find_and_dispatch(receive_buf, rpos, &pop_count);
    if (ret) {
        // Move buffer
        uint_fast8_t needcopy = rpos - pop_count;
        if (needcopy)
            memmove(receive_buf, &receive_buf[pop_count], needcopy);
        rpos = needcopy;
    }
    receive_pos = rpos;

    if (rpos)
        sched_wake_task(&rpmsg_consume_wake);
}
DECL_TASK(rpmsg_consume_task);

/****************************************************************
 * Message block sending
 ****************************************************************/

static struct task_wake rpmsg_send_wake;

enum {
    TX_MSG_OTHER,
    TX_MSG_SENSOR_BULK_DATA,
    TX_MSG_SENSOR_BULK_STATUS,
    TX_MSG_TRSYNC_STATE,
};

struct hifi4_tx_diag {
    uint32_t queued_msgs, queued_bytes;
    uint32_t sent_msgs, sent_bytes;
    uint32_t send_attempts, send_failures, drop_full;
    uint32_t bulk_data_queued, bulk_data_sent, bulk_data_dropped;
    uint32_t bulk_status_queued, bulk_status_sent, bulk_status_dropped;
    uint32_t trsync_queued, trsync_sent, trsync_dropped;
    uint32_t first_pending_clock, last_send_clock, max_pending_ticks;
    uint32_t send_failure_streak, max_send_failure_streak;
    uint8_t pending_msgs, pending_bulk_data, pending_bulk_status, pending_trsync;
    uint8_t max_pending_bytes;
    int32_t last_send_error;
};

static struct hifi4_tx_diag tx_diag;
static const struct command_encoder *tx_sensor_bulk_data_encoder;
static const struct command_encoder *tx_sensor_bulk_status_encoder;
static const struct command_encoder *tx_trsync_state_encoder;
static uint8_t tx_encoder_lookup_done;

static uint_fast8_t
tx_msg_type(const struct command_encoder *ce)
{
    if (!tx_encoder_lookup_done) {
        tx_sensor_bulk_data_encoder = ctr_lookup_encoder(
            "sensor_bulk_data oid=%c sequence=%hu data=%*s");
        tx_sensor_bulk_status_encoder = ctr_lookup_encoder(
            "sensor_bulk_status oid=%c clock=%u query_ticks=%u"
            " next_sequence=%hu buffered=%u possible_overflows=%hu");
        tx_trsync_state_encoder = ctr_lookup_encoder(
            "trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u");
        tx_encoder_lookup_done = 1;
    }
    if (ce == tx_sensor_bulk_data_encoder)
        return TX_MSG_SENSOR_BULK_DATA;
    if (ce == tx_sensor_bulk_status_encoder)
        return TX_MSG_SENSOR_BULK_STATUS;
    if (ce == tx_trsync_state_encoder)
        return TX_MSG_TRSYNC_STATE;
    return TX_MSG_OTHER;
}

static void
tx_diag_note_pending_age(void)
{
    if (!tx_diag.first_pending_clock)
        return;
    uint32_t pending_ticks = timer_read_time() - tx_diag.first_pending_clock;
    if (pending_ticks > tx_diag.max_pending_ticks)
        tx_diag.max_pending_ticks = pending_ticks;
}

static void
tx_diag_note_dropped(uint_fast8_t msg_type)
{
    tx_diag.drop_full++;
    if (msg_type == TX_MSG_SENSOR_BULK_DATA)
        tx_diag.bulk_data_dropped++;
    else if (msg_type == TX_MSG_SENSOR_BULK_STATUS)
        tx_diag.bulk_status_dropped++;
    else if (msg_type == TX_MSG_TRSYNC_STATE)
        tx_diag.trsync_dropped++;
}

static void
tx_diag_note_queued(uint_fast8_t msg_type, uint_fast8_t msglen,
                    uint_fast8_t pending_bytes)
{
    tx_diag.queued_msgs++;
    tx_diag.queued_bytes += msglen;
    if (!tx_diag.pending_msgs)
        tx_diag.first_pending_clock = timer_read_time();
    tx_diag.pending_msgs++;
    if (pending_bytes > tx_diag.max_pending_bytes)
        tx_diag.max_pending_bytes = pending_bytes;
    if (msg_type == TX_MSG_SENSOR_BULK_DATA) {
        tx_diag.bulk_data_queued++;
        tx_diag.pending_bulk_data++;
    } else if (msg_type == TX_MSG_SENSOR_BULK_STATUS) {
        tx_diag.bulk_status_queued++;
        tx_diag.pending_bulk_status++;
    } else if (msg_type == TX_MSG_TRSYNC_STATE) {
        tx_diag.trsync_queued++;
        tx_diag.pending_trsync++;
    }
}

static void
tx_diag_note_sent(uint_fast8_t sent_bytes)
{
    tx_diag_note_pending_age();
    tx_diag.sent_msgs += tx_diag.pending_msgs;
    tx_diag.sent_bytes += sent_bytes;
    tx_diag.bulk_data_sent += tx_diag.pending_bulk_data;
    tx_diag.bulk_status_sent += tx_diag.pending_bulk_status;
    tx_diag.trsync_sent += tx_diag.pending_trsync;
    tx_diag.pending_msgs = 0;
    tx_diag.pending_bulk_data = 0;
    tx_diag.pending_bulk_status = 0;
    tx_diag.pending_trsync = 0;
    tx_diag.first_pending_clock = 0;
    tx_diag.last_send_clock = timer_read_time();
    tx_diag.send_failure_streak = 0;
}

void
rpmsg_notify_send(void)
{
    sched_wake_task(&rpmsg_send_wake);
}

void
rpmsg_send_task(void)
{
    if (!sched_check_wake(&rpmsg_send_wake))
        return;

    uint_fast8_t tpos = transmit_pos;
    if (!tpos || !klipper_ept)
        return;

    // Don't attempt to send until Linux has connected
    if (klipper_ept->dst == RPMSG_ADDR_ANY)
        return;  // Drop data — Linux hasn't opened the tty yet

    // Send the entire pending buffer as one RPMsg message
    tx_diag.send_attempts++;
    int ret = rpmsg_sendto(klipper_ept, transmit_buf, tpos);
    if (ret < 0) {
        // No TX buffer available — retry later
        tx_diag.send_failures++;
        tx_diag.send_failure_streak++;
        if (tx_diag.send_failure_streak > tx_diag.max_send_failure_streak)
            tx_diag.max_send_failure_streak = tx_diag.send_failure_streak;
        tx_diag.last_send_error = ret;
        tx_diag_note_pending_age();
        sched_wake_task(&rpmsg_send_wake);
        return;
    }

    // All data sent successfully
    tx_diag_note_sent(tpos);
    transmit_pos = 0;
}
DECL_TASK(rpmsg_send_task);

void
command_query_hifi4_tx_diag(uint32_t *args)
{
    sendf("hifi4_tx_diag pending_bytes=%c pending_msgs=%c"
          " max_pending_bytes=%c queued_msgs=%u sent_msgs=%u"
          " send_attempts=%u send_failures=%u drop_full=%u sent_bytes=%u"
          " last_error=%i"
          , transmit_pos, tx_diag.pending_msgs, tx_diag.max_pending_bytes
          , tx_diag.queued_msgs, tx_diag.sent_msgs, tx_diag.send_attempts
          , tx_diag.send_failures, tx_diag.drop_full, tx_diag.sent_bytes
          , tx_diag.last_send_error);
}
DECL_COMMAND_FLAGS(command_query_hifi4_tx_diag, HF_IN_SHUTDOWN,
                   "query_hifi4_tx_diag");

void
command_query_hifi4_tx_msg_diag(uint32_t *args)
{
    sendf("hifi4_tx_msg_diag bulk_q=%u bulk_s=%u bulk_d=%u"
          " status_q=%u status_s=%u status_d=%u"
          " trsync_q=%u trsync_s=%u trsync_d=%u"
          , tx_diag.bulk_data_queued, tx_diag.bulk_data_sent
          , tx_diag.bulk_data_dropped, tx_diag.bulk_status_queued
          , tx_diag.bulk_status_sent, tx_diag.bulk_status_dropped
          , tx_diag.trsync_queued, tx_diag.trsync_sent
          , tx_diag.trsync_dropped);
}
DECL_COMMAND_FLAGS(command_query_hifi4_tx_msg_diag, HF_IN_SHUTDOWN,
                   "query_hifi4_tx_msg_diag");

void
command_query_hifi4_tx_stall_diag(uint32_t *args)
{
    uint32_t pending_ticks = 0;
    if (tx_diag.first_pending_clock)
        pending_ticks = timer_read_time() - tx_diag.first_pending_clock;
    sendf("hifi4_tx_stall_diag pending_ticks=%u max_pending_ticks=%u"
          " fail_streak=%u max_fail_streak=%u first_pending_clock=%u"
          " last_send_clock=%u"
          , pending_ticks, tx_diag.max_pending_ticks
          , tx_diag.send_failure_streak, tx_diag.max_send_failure_streak
          , tx_diag.first_pending_clock, tx_diag.last_send_clock);
}
DECL_COMMAND_FLAGS(command_query_hifi4_tx_stall_diag, HF_IN_SHUTDOWN,
                   "query_hifi4_tx_stall_diag");

void
console_sendf(const struct command_encoder *ce, va_list args)
{
    // Verify space for message
    uint_fast8_t tpos = transmit_pos, max_size = READP(ce->max_size);
    uint_fast8_t msg_type = tx_msg_type(ce);
    if (tpos + max_size > sizeof(transmit_buf)) {
        // Not enough space for message
        tx_diag_note_dropped(msg_type);
        return;
    }

    // Generate message
    uint8_t *buf = &transmit_buf[tpos];
    uint_fast8_t msglen = command_encode_and_frame(buf, ce, args);

    // Start message transmit
    uint_fast8_t pending_bytes = tpos + msglen;
    transmit_pos = pending_bytes;
    tx_diag_note_queued(msg_type, msglen, pending_bytes);
    rpmsg_notify_send();
}
