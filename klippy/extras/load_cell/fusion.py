# Load Cell Fusion Sensor
#
# Fuses readings from named sensor sections into a single stream using the
# MCU-side load_cell_fusion module.
#
# Config example:
#   [load_cell bed]
#   sensor_type: load_cell_fusion
#   sensors: left, !right
#
# Copyright (C) 2026 Timo V
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging

from klippy.extras import bulk_sensor
from klippy.extras.load_cell.hx71x import (
    SAMPLE_ERROR_DESYNC,
    SAMPLE_ERROR_LONG_READ,
    UPDATE_INTERVAL,
)
from klippy.extras.load_cell.interfaces import (
    BulkAdcData,
    BulkAdcDataCallback,
    LoadCellSensor,
)


class LoadCellFusion(LoadCellSensor):
    def _parse_sensor_ref(self, config, sensor_ref):
        invert = sensor_ref.startswith("!")
        sensor_name = sensor_ref[1:].strip() if invert else sensor_ref.strip()
        return sensor_name, invert

    def _load_sensor(self, config, sensor_name):
        try:
            return self.printer.load_object(config, sensor_name)
        except self.printer.config_error as error:
            if " " not in sensor_name:
                raise config.error(
                    "load_cell_fusion: unknown sensor '%s'"
                    " (expected full section name such as 'hx71x %s')"
                    % (sensor_name, sensor_name)
                ) from error
            raise

    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.sensor_type = "load_cell_fusion"
        self.last_error_count = 0
        self.consecutive_fails = 0
        self.debug_diagnostics = config.getboolean(
            "debug_diagnostics", False
        )
        self.debug_diagnostics_interval = config.getfloat(
            "debug_diagnostics_interval", 1.0, minval=0.1
        )
        self.next_diagnostics_time = 0.0
        sensor_refs = [
            self._parse_sensor_ref(config, sensor_ref)
            for sensor_ref in config.getlist("sensors")
        ]
        self.sensors = [
            self._load_sensor(config, section_name)
            for section_name, _invert in sensor_refs
        ]
        if not self.sensors:
            raise config.error("load_cell_fusion: no sensors specified")
        self.mcu = self.sensors[0].get_mcu()
        self.sensor_sps = self.sensors[0].get_samples_per_second()
        self.sps = self.sensor_sps * len(self.sensors)
        self.range = self.sensors[0].get_range()
        for sensor in self.sensors[1:]:
            if sensor.get_mcu() is not self.mcu:
                raise config.error(
                    "load_cell_fusion: all sensors must be on the same MCU"
                )
            if sensor.get_samples_per_second() != self.sensor_sps:
                raise config.error(
                    "load_cell_fusion: all sensors must have the same "
                    "sample rate"
                )
            if sensor.get_range() != self.range:
                raise config.error(
                    "load_cell_fusion: all sensors must have the same range"
                )
        self.oid = self.mcu.create_oid()
        self.mcu.add_config_cmd("config_load_cell_fusion oid=%d" % self.oid)
        for sensor, (_section_name, invert) in zip(self.sensors, sensor_refs):
            self.mcu.add_config_cmd(
                sensor.build_attach_fusion_cmd(self.oid, invert)
            )
        self.mcu.add_config_cmd(
            "query_load_cell_fusion oid=%d active=0" % self.oid,
            on_restart=True,
        )
        chip_smooth = self.sps * UPDATE_INTERVAL * 2
        self.ffreader = bulk_sensor.FixedFreqReader(self.mcu, chip_smooth, "<i")
        self.batch_bulk = bulk_sensor.BatchBulkHelper(
            self.printer, self._process_batch, self._start_measurements,
            self._finish_measurements, UPDATE_INTERVAL
        )
        self.restart_pending = False
        self.query_fusion_cmd = None
        self.query_fusion_diag_cmd = None
        self.query_fusion_diag2_cmd = None
        self.query_fusion_sensor_diag_cmd = None
        self.query_fusion_stall_diag_cmd = None
        self.query_hx71x_stall_diag_cmd = None
        self.query_hx71x_capture_diag_cmd = None
        self.query_load_cell_probe_diag_cmd = None
        self.query_hifi4_tx_diag_cmd = None
        self.query_hifi4_tx_msg_diag_cmd = None
        self.query_hifi4_tx_stall_diag_cmd = None
        self.attach_probe_cmd = None
        self.load_cell_probe_oid = None
        if self.mcu.is_non_critical:
            printer.register_event_handler(
                self.mcu.get_non_critical_disconnect_event_name(),
                self._handle_mcu_disconnect
            )
            printer.register_event_handler(
                self.mcu.get_non_critical_reconnect_event_name(),
                self._handle_mcu_reconnect
            )
        self.mcu.register_config_callback(self._build_config)

    def _build_config(self):
        self.query_fusion_cmd = self.mcu.lookup_command(
            "query_load_cell_fusion oid=%c active=%c")
        self.attach_probe_cmd = self.mcu.lookup_command(
            "load_cell_fusion_attach_probe oid=%c load_cell_probe_oid=%c")
        self.ffreader.setup_query_command(
            "query_load_cell_fusion_status oid=%c",
            oid=self.oid, cq=self.mcu.alloc_command_queue())
        if self.debug_diagnostics:
            self.query_fusion_diag_cmd = self.mcu.lookup_query_command(
                "query_load_cell_fusion_diag oid=%c",
                "load_cell_fusion_diag oid=%c active=%c dirty=%c"
                " reports=%u ignored=%u process=%u process_dirty=%u"
                " wait=%u fused=%u",
                oid=self.oid, cq=self.mcu.alloc_command_queue())
            self.query_fusion_diag2_cmd = self.mcu.lookup_query_command(
                "query_load_cell_fusion_diag2 oid=%c",
                "load_cell_fusion_diag2 oid=%c errors=%u probe=%u bulk=%u"
                " last_seq=%hu last_report_clock=%u last_process_clock=%u"
                " last_bulk_clock=%u",
                oid=self.oid, cq=self.mcu.alloc_command_queue())
            self.query_fusion_sensor_diag_cmd = self.mcu.lookup_query_command(
                "query_load_cell_fusion_sensor_diag oid=%c",
                "load_cell_fusion_sensor_diag oid=%c updated=%c errors=%c"
                " s0=%u s1=%u s2=%u s3=%u",
                oid=self.oid, cq=self.mcu.alloc_command_queue())
            self.query_fusion_stall_diag_cmd = self.mcu.lookup_query_command(
                "query_load_cell_fusion_stall_diag oid=%c",
                "load_cell_fusion_stall_diag oid=%c"
                " max_report_to_fused=%u max_fused_gap=%u"
                " last_process_ticks=%u max_process_ticks=%u"
                " last_fused_clock=%u last_report_clock=%u",
                oid=self.oid, cq=self.mcu.alloc_command_queue())
            self.query_hx71x_stall_diag_cmd = self.mcu.lookup_query_command(
                "query_hx71x_stall_diag oid=%c",
                "hx71x_stall_diag oid=%c ready=%u reads=%u"
                " pending_overflows=%u desync=%u long_read=%u"
                " max_ready_ticks=%u max_read_ticks=%u"
                " last_ready_clock=%u last_read_clock=%u"
                " last_read_ticks=%u",
                cq=self.mcu.alloc_command_queue())
            self.query_hx71x_capture_diag_cmd = self.mcu.lookup_query_command(
                "query_hx71x_capture_diag",
                "hx71x_capture_diag tasks=%u last_ticks=%u max_ticks=%u"
                " max_sensors=%u",
                cq=self.mcu.alloc_command_queue())
            self.query_load_cell_probe_diag_cmd = self.mcu.lookup_query_command(
                "query_load_cell_probe_diag oid=%c",
                "load_cell_probe_diag oid=%c samples=%u watchdog_ticks=%u"
                " errors=%u watchdog_errors=%u max_sample_gap=%u"
                " max_watchdog=%c last_sample_clock=%u"
                " last_watchdog_clock=%u last_error=%c",
                cq=self.mcu.alloc_command_queue())
            self.query_hifi4_tx_diag_cmd = self.mcu.lookup_query_command(
                "query_hifi4_tx_diag",
                "hifi4_tx_diag pending_bytes=%c pending_msgs=%c"
                " max_pending_bytes=%c queued_msgs=%u sent_msgs=%u"
                " send_attempts=%u send_failures=%u drop_full=%u"
                " sent_bytes=%u last_error=%i",
                cq=self.mcu.alloc_command_queue())
            self.query_hifi4_tx_msg_diag_cmd = self.mcu.lookup_query_command(
                "query_hifi4_tx_msg_diag",
                "hifi4_tx_msg_diag bulk_q=%u bulk_s=%u bulk_d=%u"
                " status_q=%u status_s=%u status_d=%u"
                " trsync_q=%u trsync_s=%u trsync_d=%u",
                cq=self.mcu.alloc_command_queue())
            self.query_hifi4_tx_stall_diag_cmd = self.mcu.lookup_query_command(
                "query_hifi4_tx_stall_diag",
                "hifi4_tx_stall_diag pending_ticks=%u max_pending_ticks=%u"
                " fail_streak=%u max_fail_streak=%u"
                " first_pending_clock=%u last_send_clock=%u",
                cq=self.mcu.alloc_command_queue())

    def get_mcu(self):
        return self.mcu

    def get_samples_per_second(self) -> int:
        return self.sps

    def get_range(self) -> tuple[int, int]:
        return self.range

    def add_client(self, callback: BulkAdcDataCallback):
        self.batch_bulk.add_client(callback)

    def attach_load_cell_probe(self, load_cell_probe_oid: int):
        self.load_cell_probe_oid = load_cell_probe_oid
        self.attach_probe_cmd.send([self.oid, load_cell_probe_oid])

    def _handle_mcu_disconnect(self):
        if self.batch_bulk.is_started:
            self.restart_pending = True
            self.ffreader.note_end()

    def _handle_mcu_reconnect(self):
        if (
            not self.restart_pending
            or not self.batch_bulk.is_started
            or self.printer.is_shutdown()
        ):
            return
        try:
            self._start_measurements()
        except Exception:
            logging.exception(
                "%s failed to restart '%s' measurements after MCU reconnect",
                self.sensor_type, self.name
            )
            return
        self.restart_pending = False

    def _convert_samples(self, samples):
        adc_factor = 1.0 / (1 << 23)
        count = 0
        for ptime, val in samples:
            if val == SAMPLE_ERROR_DESYNC or val == SAMPLE_ERROR_LONG_READ:
                self.last_error_count += 1
                break
            samples[count] = (round(ptime, 6), val, round(val * adc_factor, 9))
            count += 1
        del samples[count:]

    def _log_diagnostics(self, eventtime):
        if (
            not self.debug_diagnostics
            or eventtime < self.next_diagnostics_time
        ):
            return
        self.next_diagnostics_time = (
            eventtime + self.debug_diagnostics_interval
        )
        try:
            fusion = self.query_fusion_diag_cmd.send([self.oid])
            fusion2 = self.query_fusion_diag2_cmd.send([self.oid])
            sensors = self.query_fusion_sensor_diag_cmd.send([self.oid])
            fusion_stall = self.query_fusion_stall_diag_cmd.send([self.oid])
            hx_capture = self.query_hx71x_capture_diag_cmd.send()
            tx = self.query_hifi4_tx_diag_cmd.send()
            txmsg = self.query_hifi4_tx_msg_diag_cmd.send()
            txstall = self.query_hifi4_tx_stall_diag_cmd.send()
            hx_diags = []
            for sensor in self.sensors:
                sensor_oid = getattr(sensor, "oid", None)
                if sensor_oid is not None:
                    hx_diags.append(
                        self.query_hx71x_stall_diag_cmd.send([sensor_oid])
                    )
            probe = None
            if self.load_cell_probe_oid is not None:
                probe = self.query_load_cell_probe_diag_cmd.send(
                    [self.load_cell_probe_oid]
                )
        except Exception:
            logging.exception("%s diagnostic query failed", self.name)
            return
        rx = self.ffreader.get_debug_status()
        hx_text = ";".join([
            "oid=%d ready=%d reads=%d ovf=%d max_ready=%d max_read=%d"
            % (
                h["oid"], h["ready"], h["reads"], h["pending_overflows"],
                h["max_ready_ticks"], h["max_read_ticks"]
            )
            for h in hx_diags
        ])
        probe_text = "none"
        if probe is not None:
            probe_text = (
                "samples=%d watchdog_ticks=%d errors=%d watchdog_errors=%d"
                " max_gap=%d max_watchdog=%d"
                % (
                    probe["samples"], probe["watchdog_ticks"],
                    probe["errors"], probe["watchdog_errors"],
                    probe["max_sample_gap"], probe["max_watchdog"]
                )
            )
        logging.info(
            "%s diag '%s': reports=%d fused=%d wait=%d bulk=%d"
            " last_seq=%d rx_msgs=%d rx_last_seq=%d"
            " fusion_stall report_to_fused=%d fused_gap=%d"
            " process=%d/%d hx_capture=%d/%d/%d"
            " tx_bulk=%d/%d/%d tx_status=%d/%d/%d"
            " trsync=%d/%d/%d tx_fail=%d drop=%d pending=%d/%d"
            " tx_stall=%d/%d/%d/%d"
            " sensors=%d/%d/%d/%d updated=0x%x errors=0x%x"
            " hx=[%s] probe=[%s]",
            self.sensor_type, self.name,
            fusion["reports"], fusion["fused"], fusion["wait"],
            fusion2["bulk"], fusion2["last_seq"],
            rx.get("received_messages", 0), rx.get("last_sequence", 0),
            fusion_stall["max_report_to_fused"],
            fusion_stall["max_fused_gap"],
            fusion_stall["last_process_ticks"],
            fusion_stall["max_process_ticks"],
            hx_capture["tasks"], hx_capture["last_ticks"],
            hx_capture["max_ticks"],
            txmsg["bulk_q"], txmsg["bulk_s"], txmsg["bulk_d"],
            txmsg["status_q"], txmsg["status_s"], txmsg["status_d"],
            txmsg["trsync_q"], txmsg["trsync_s"], txmsg["trsync_d"],
            tx["send_failures"], tx["drop_full"], tx["pending_bytes"],
            tx["pending_msgs"], txstall["pending_ticks"],
            txstall["max_pending_ticks"], txstall["fail_streak"],
            txstall["max_fail_streak"], sensors["s0"], sensors["s1"],
            sensors["s2"], sensors["s3"], sensors["updated"],
            sensors["errors"], hx_text, probe_text
        )

    def _start_measurements(self):
        if self.mcu.non_critical_disconnected:
            self.restart_pending = True
            return
        self.consecutive_fails = 0
        self.last_error_count = 0
        rest_ticks = self.mcu.seconds_to_clock(1.0 / (10.0 * self.sensor_sps))
        for sensor in self.sensors:
            sensor.prepare_sampling()
        self.query_fusion_cmd.send([self.oid, 1])
        for sensor in self.sensors:
            sensor.start_sampling(rest_ticks)
        logging.info("%s starting '%s' measurements", self.sensor_type, self.name)
        self.ffreader.note_start()
        self.next_diagnostics_time = 0.0
        self.restart_pending = False

    def _finish_measurements(self):
        if self.printer.is_shutdown():
            return
        if self.mcu.non_critical_disconnected:
            self.restart_pending = True
            self.ffreader.note_end()
            return
        for sensor in self.sensors:
            sensor.stop_sampling()
        self.query_fusion_cmd.send_wait_ack([self.oid, 0])
        self.ffreader.note_end()
        logging.info("%s finished '%s' measurements", self.sensor_type, self.name)

    def _process_batch(self, eventtime) -> BulkAdcData:
        if self.mcu.non_critical_disconnected:
            self.restart_pending = True
            return None
        prev_overflows = self.ffreader.get_last_overflows()
        prev_error_count = self.last_error_count
        samples = self.ffreader.pull_samples()
        self._convert_samples(samples)
        self._log_diagnostics(eventtime)
        overflows = self.ffreader.get_last_overflows() - prev_overflows
        errors = self.last_error_count - prev_error_count
        if errors > 0:
            logging.error("%s: Forced sensor restart due to error", self.name)
            self._finish_measurements()
            self._start_measurements()
        elif overflows > 0:
            self.consecutive_fails += 1
            if self.consecutive_fails > 4:
                logging.error(
                    "%s: Forced sensor restart due to overflows", self.name
                )
                self._finish_measurements()
                self._start_measurements()
        else:
            self.consecutive_fails = 0
        return {
            "data": samples,
            "errors": self.last_error_count,
            "overflows": self.ffreader.get_last_overflows(),
        }


LOAD_CELL_FUSION_SENSOR_TYPE = {"load_cell_fusion": LoadCellFusion}
