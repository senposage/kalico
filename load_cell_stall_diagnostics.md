# Load Cell Stall Diagnostics

This document explains the live load-cell stall diagnostics added for the
HX71x -> fusion -> probe -> HIFI4 transmit path.

The diagnostics are opt-in.

```ini
[load_cell bed]
debug_diagnostics: True
debug_diagnostics_interval: 1.0
```

`debug_diagnostics_interval` is in host seconds. Lower values give more detail
but add more MCU query traffic on the same transport being measured.

## Time Units

Firmware timing fields are raw MCU clock ticks unless noted otherwise.

```text
seconds = ticks / CLOCK_FREQ
milliseconds = ticks * 1000 / CLOCK_FREQ
```

Use the bed MCU `CLOCK_FREQ` reported in the MCU config line for conversion.

## Log Shape

The host emits one line per interval while the fusion bulk client is active.

```text
load_cell_fusion diag 'bed':
  reports=R fused=F wait=W bulk=B last_seq=S
  rx_msgs=RM rx_last_seq=RS
  fusion_stall report_to_fused=RF fused_gap=FG process=LP/MP
  hx_capture=T/LT/MT
  tx_bulk=BQ/BS/BD tx_status=SQ/SS/SD
  trsync=TQ/TS/TD tx_fail=TF drop=D pending=PB/PM
  tx_stall=PT/MPT/FS/MFS
  sensors=S0/S1/S2/S3 updated=0xU errors=0xE
  hx=[...] probe=[...]
```

## Field Meanings

### Fusion Counters

```text
reports
  Number of HX samples delivered into load_cell_fusion_report_sample().

fused
  Number of fused samples emitted by load_cell_fusion_process_group().

wait
  Number of times fusion had dirty input but did not yet have all sensors
  marked updated.

bulk
  Number of sensor_bulk_data packets emitted by the fusion object.

last_seq
  Last fusion sensor_bulk_data sequence emitted by firmware.
```

What this proves:

```text
reports rises
  HX samples reached the fusion object.

fused rises
  Fusion produced fused samples.

bulk rises
  Fusion emitted sensor_bulk_data through sensor_bulk_report().

reports rises but fused stops
  The stall is at or before fusion output.
```

### Host Receive Counters

```text
rx_msgs
  Number of sensor_bulk_data packets Klippy received for the fusion oid.

rx_last_seq
  Last fusion sensor_bulk_data sequence Klippy received.
```

What this proves:

```text
bulk rises and rx_msgs/rx_last_seq does not
  Firmware emitted fusion bulk packets that Klippy did not receive or process
  by the time of the diagnostic query.
```

### Fusion Stall Timing

```text
fusion_stall report_to_fused=RF fused_gap=FG process=LP/MP

RF
  Maximum ticks between the last fusion input report and fusion output.

FG
  Maximum ticks between fused output samples.

LP
  Last load_cell_fusion_process_group() duration.

MP
  Maximum load_cell_fusion_process_group() duration.
```

What this proves:

```text
RF spikes
  Samples reached fusion, but fusion output was delayed.

FG spikes
  Fused output had a long gap.

MP spikes
  The fusion processing function itself took unusually long.
```

### HX Capture Timing

```text
hx_capture=T/LT/MT

T
  Number of hx71x_capture_task() executions.

LT
  Last hx71x_capture_task() duration.

MT
  Maximum hx71x_capture_task() duration.
```

What this proves:

```text
MT spikes
  The full HX capture task, including any reads and fusion processing, took
  unusually long.
```

### Per-HX Sensor Timing

Each HX entry is formatted as:

```text
oid=N ready=R reads=RD ovf=O max_ready=MR max_read=MX
```

Fields:

```text
ready
  Count of times hx71x_event() observed DOUT ready.

reads
  Count of hx71x_read_adc() executions.

ovf
  Count of times hx71x_event() found HX_PENDING still set from a previous
  sample.

max_ready
  Maximum ticks between DOUT ready being observed and hx71x_read_adc() starting.

max_read
  Maximum ticks spent inside hx71x_read_adc(), including hx71x_raw_read().
```

What this proves:

```text
ready rises but reads does not
  The timer observed ready data, but the capture task did not read it yet.

max_ready spikes
  Delay occurred between ready detection and task-level read.

max_read spikes
  Delay occurred inside the HX read path.

ovf rises
  hx71x_event() observed a previous pending sample that was not consumed.
```

### HIFI4 Transmit Counters

```text
tx_bulk=BQ/BS/BD
tx_status=SQ/SS/SD
trsync=TQ/TS/TD
```

Each group is:

```text
queued/sent/dropped
```

Fields:

```text
tx_bulk
  sensor_bulk_data messages.

tx_status
  sensor_bulk_status messages.

trsync
  trsync_state messages.
```

What this proves:

```text
bulk rises but tx_bulk queued does not
  Fusion emitted sensor_bulk_data, but HIFI4 did not accept it into local TX.

tx_bulk queued rises but sent does not
  HIFI4 local TX accepted the message, but rpmsg_sendto() did not complete.

tx_bulk sent rises but rx_msgs does not
  HIFI4 reports handoff to RPMsg, but Klippy did not receive/process the bulk
  packet by diagnostic time.

trsync dropped rises
  trsync_state was dropped by the HIFI4 local TX staging path.
```

### HIFI4 TX Stall Timing

```text
tx_fail=TF drop=D pending=PB/PM tx_stall=PT/MPT/FS/MFS
```

Fields:

```text
tx_fail
  Count of negative rpmsg_sendto() returns.

drop
  Count of local HIFI4 transmit buffer full drops.

PB
  Current pending bytes in HIFI4 transmit buffer.

PM
  Current pending messages in HIFI4 transmit buffer.

PT
  Current age in ticks of the oldest pending HIFI4 transmit buffer content.

MPT
  Maximum pending age observed.

FS
  Current consecutive rpmsg_sendto() failure streak.

MFS
  Maximum consecutive rpmsg_sendto() failure streak.
```

What this proves:

```text
drop rises
  console_sendf() rejected messages because transmit_buf was full.

tx_fail rises
  rpmsg_sendto() returned an error.

PT/MPT rises
  Messages sat in the HIFI4 local transmit buffer for that many ticks.

FS/MFS rises
  rpmsg_sendto() failed repeatedly without a successful send in between.
```

### Probe Diagnostics

Probe diagnostics appear only after the fusion object attaches a load-cell
probe oid.

```text
probe=[samples=S watchdog_ticks=W errors=E watchdog_errors=WE
       max_gap=MG max_watchdog=MW]
```

Fields:

```text
samples
  Number of fused samples delivered to load_cell_probe_report_sample() while
  homing was active.

watchdog_ticks
  Number of load_cell_probe watchdog timer firings while homing was active.

errors
  Number of probe trigger_error() calls.

watchdog_errors
  Number of trigger_error(ERROR_WATCHDOG) calls.

max_gap
  Maximum ticks between probe samples.

max_watchdog
  Maximum watchdog_count observed before a sample reset it.
```

What this proves:

```text
fused rises but probe samples does not
  Fusion output did not reach active probe sample processing.

probe max_gap rises
  The active probe saw a long gap between delivered fused samples.

watchdog_errors rises
  The MCU-side probe watchdog fired.
```

## Diagnostic Decision Table

```text
ready rises, reads stalls
  Stall is between HX ready detection and hx71x_capture_task read.

reads rises, reports stalls
  Stall is between hx71x_read_adc() and fusion report.

reports rises, fused stalls
  Stall is in fusion readiness/output path.

fused rises, probe samples stall during homing
  Stall is between fusion output and probe sample processing.

bulk rises, tx_bulk queued stalls
  sensor_bulk_report() ran, but final HIFI4 TX did not queue the message.

tx_bulk queued rises, tx_bulk sent stalls
  HIFI4 local TX queued the message, but RPMsg handoff did not complete.

tx_bulk sent rises, rx_msgs/rx_last_seq stalls
  DSP reports RPMsg handoff, but host did not receive/process the bulk packet.

trsync queued/sent/dropped changes near failure
  TRSYNC reporting was active on the same final TX path as bulk data.
```

## What These Logs Do Not Prove

```text
They do not prove why Linux did not recycle an RPMsg buffer.
They do not prove a specific CPU or memory pressure cause.
They do not prove a transport issue if the counters do not show a TX or RX gap.
They do not prove a crash cause after the bed MCU becomes unreachable.
```

They are designed to identify the last code stage that advanced before the
stall.
