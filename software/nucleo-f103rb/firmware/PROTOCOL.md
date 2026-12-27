# Yertle PC/RPi host protocol v1

## DMA transport measurement (0x8A)

GET_UART_STATS also returns MOTOR_TRANSPORT_STATS, 64 bytes of little-endian
u32 words: uptime_ms, mode (1 = F103 DMA port of Mowibox pattern), TX starts,
TX wire completions observed by task, UART IDLE events, RX buffer-full events,
TX DMA errors, RX DMA errors, SyncRead attempts, complete twelve-ID SyncReads,
feedback cycle attempts, complete two-block/twelve-ID feedback cycles, RX buffer
capacity (256), host RX mode (0=legacy ring, 1=circular DMA), host RX capacity
(1024 in circular mode), host RX DMA error count. No new request is needed.
Each counter has one serialized writer (bus task or equal-priority ISRs).
Complete SyncRead means all IDs 1..12 parsed; complete feedback means both
motion/current blocks for all twelve. Counts are since boot; PC summary subtracts
first/last samples and prints the actual MCU span. Boundary snapshots can catch
an in-progress transaction, so attempts/completions are not an atomic pair.
DMA full is fatal, not circular ring overflow. In DMA mode UART_STATS RX bytes
count bytes moved to memory, including discarded data and stop residue, not DR
reads by CPU. rx_interrupts counts UART IDLE/error events; UART_ISR_STATS port1
aggregates USART1 plus DMA1 Channel4/5 handler bodies. DMA errors are distinct
from UART Overrun/Framing/Noise/Parity flags. Do not interpret error-events per
DMA byte as corrupted byte count, bit error rate or packet failure rate.
USART2 circular mode uses DMA1 Channel6. Its RX bytes are DMA progress observed
by the host task, including later discarded bytes; rx_irq counts UART error
events only. ISR timing includes USART2 and both DMA channels.
RX peak is task-observed backlog (capped at capacity), not an exact historical
hardware high-water mark. Overflows count detected DMA overwrite events, not
lost bytes. UART errors keep their existing dedicated flag counters. All six
diagnostic frames remain <=64 bytes. Older clients can ignore the last three
metadata words, but must not label the new buffer as a 255-byte IRQ ring.

## Motor transaction diagnostics

### Optional per-motor-bus extension (0x91)

GET_UART_STATS sends the six v1 legacy frames unchanged, then (only when not
ARMED) five 0x91
sections for USART1 (motor IDs 1..6) and five for USART3 (IDs 7..12).
Legacy slot 0 is the aggregate of both buses; it must not be interpreted as
USART1-only or a single physical bus utilization. USART2 remains the host.
Payload header: version=1, USART number (1 or 3), section 0..4, reserved=0,
request sequence u16 little endian, reserved u16=0, uptime_ms u32. Section
data consists of u32 little endian words except packet prefixes in section 3:

* 0 (52 bytes total): tx bytes, rx bytes, rx IRQ, rx errors, overflows, peak,
  timeouts, configured motor ID mask, last completed motion/current masks.
* 1 (60): ISR calls, cumulative cycles low/high, max cycles, timing enabled,
  ORE/FE/NE/PE, historical SR/DR/cycle.
* 2 (64): last reason, then 12 counters in the same order as 0x87.
* 3 (52): TX/RX lengths and 16-byte TX/RX prefixes.
* 4 (60): current SR/BRR/CR1/CR3 and eight counters for TX start/complete,
  RX idle/full, TX/RX DMA errors, sync requests/completions.

Each section is a best-effort snapshot, not an atomic transaction. Legacy
0x87/0x88 remain combined-reason/latest-transaction advisory data, and the
legacy live registers remain USART1 only. Attribution for failures before a
bus transaction begins is best-effort; per-bus totals are diagnostics, not a
safety decision. An old host may ignore 0x91. A new host should correlate the
request sequence, allow old firmware without 0x91 and report incomplete sets.
Collection is intended for control-inactive use; the extra ten frames add
traffic and latency, and actual timing must be measured on hardware.

### UART receive-error detail (0x89)

GET_UART_STATS additionally returns UART_RX_ERRORS (0x89), a 64-byte payload:
u32 uptime_ms, then USART1 and USART2 each with seven u32 fields (ORE count,
FE count, NE count, PE count, last error SR, last error DR byte, last error
DWT cycle32), followed by u32 diagnostic snapshot maximum unmasked elapsed cycles.
All fields are little-endian. Counts accumulate since boot and wrap at 32 bits.
One error event may set multiple flags, so their sum need not equal rx_errors.
The SR/DR/cycle values are historical, captured in the ISR before clearing flags;
they do not describe the current UART state. DR data on errors is not reliable.
DWT cycle32 wraps and is not a timestamp in milliseconds.

Diagnostic copies and measurement hooks no longer mask interrupts. Snapshot
timing includes preemption during the copy, not an interrupt blackout or pure
CPU cost. Update firmware and PC client together: the final 0x89 field now has
this meaning rather than masked-body time. DWT availability is carried by
UART_ISR_STATS. No ISR RTOS API, printing or motor control change was added.
ISR-owned RX counters and task-owned TX/timeout counters are separate. The
host task reads independent aligned 32-bit fields; snapshots are not globally
simultaneous. ISR cycle accumulation uses two 32-bit words, read high/low/high
with up to three retries and a last-good fallback. Motor diagnostic writes are
serialized by the existing bus mutex; trace/last-error tuples are best-effort
and must not be used as coherent safety decisions. USART2 RX reconfiguration protection
now applies only during DMA/peripheral restart, not during normal byte reads.
Both UARTs use DMA RX, with USART1 transaction setup/teardown and USART2 circular
mode. The two buffer lifecycles are different.
Measurement storage/serialization remains in src/uart_diagnostics.c. Existing
0x85..0x88 layouts remain unchanged. Actual failure cause requires board tests.

GET_UART_STATS sends six responses: 0x85 UART_STATS, 0x86 UART_ISR_STATS,
0x87 MOTOR_DIAGNOSTICS, 0x88 MOTOR_TRACE, 0x89 UART_RX_ERRORS and 0x8A MOTOR_TRANSPORT_STATS. Existing 0x85/0x86 layouts remain
unchanged. No extra request or automatic motor motion is introduced.
Measurement storage, ISR accounting and diagnostic serialization are separated
into src/uart_diagnostics.c. Control/driver code calls measurement hooks only.

0x87 has 64 bytes: u32 uptime, u32 last reason (0xffffffff means none),
u32 motion/current masks (bits 0..11 for motion IDs 1..12, bits 16..27 for current),
u32 live USART1 SR, then twelve cumulative u32 counters in this order:
build_failed, tx_timeout, no_response, header_timeout, body_timeout, rx_error,
bad_length, bad_checksum, parse_error, id_or_data_length, servo_fault, valid_reply.
no_response means no byte was consumed before the RX deadline;
header_timeout means bytes arrived but a complete FF FF header was not found;
body_timeout means the header was found but the remaining frame was incomplete.
rx_error includes UART/DMA receive failure or exhausted RX DMA buffer;
UART_STATS distinguishes hardware errors from buffer overflow. Checksums are
the servo protocol's checksum, not host CRC16. Valid_reply counts parsed reply
frames, not complete twelve-motor feedback sets. Masks show the last completed read.

0x88 has 64 bytes: u32 uptime, attempted TX length, consumed RX length since
that TX, first 16 attempted TX bytes, first 16 consumed RX bytes, then u32
USART1 BRR, CR1, CR3, GPIOA CRH, and USART1 NVIC enabled (0/1).
All integers are little-endian. Previews are prefixes, not complete packet logs;
the current transaction can be in progress when sampled. TX preview does not
prove physical transmission, and RX preview excludes ISR-discarded bytes.
Snapshots never hold IRQ masking while sending responses. Host task stack is
2048 bytes to accommodate the result FIFO and nested diagnostic serialization.
These diagnostics identify the internal failure stage, not a definitive wiring,
motor power or baud-rate root cause. ISR measurement itself adds CPU overhead.

## UART ISR profiling

GET_UART_STATS (0x08) now returns the unchanged UART_STATS (0x85) followed
by UART_ISR_STATS (0x86). The latter has 44 little-endian bytes:
u32 uptime_ms, u32 CPU clock Hz, then USART1 and USART2 each containing
u32 ISR calls, u64 cumulative measured cycles (low word first), u32 maximum
measured cycles since boot; finally u32 enabled mask (bit 0 USART1, bit 1 USART2).
All counters are cumulative since boot. Calls wrap at 32 bits; cycles use 64 bits.
DWT CYCCNT is enabled once without resetting the shared counter. Each ISR exit,
including errors and buffer overflow, records an unsigned 32-bit cycle delta.
Disabled/non-running DWT is reported via the mask, not as zero CPU usage.

The measured span excludes hardware exception entry/return, compiler prologue/
epilogue and the final accounting operations. It includes most diagnostic
instrumentation and any preempting higher-priority ISR. USART1/2 and DMA1 Ch4/5 have the same
priority and do not preempt each other. These are approximate instrumented ISR
body costs, not total interrupt overhead or task deadline/latency measurements.
No printing or blocking operation is performed inside the ISR.
PC interval load (%) = delta cycles * 100000 / (CPU Hz * delta uptime_ms).
Average microseconds = delta cycles * 1000000 / (CPU Hz * delta calls).
Maximum is since boot, not the current sampling interval.

The NUCLEO-F103RB exposes this binary protocol on `USART2` through the ST-LINK
Virtual COM Port at 1000000 baud, 8 data bits, no parity, and one stop bit.
The transport baud changes together with the PC client; v1 message IDs,
COBS framing and CRC remain unchanged. See [HOST_LINK.md](HOST_LINK.md).

## Frame format

Each packet uses COBS framing with a `0x00` delimiter at both ends.

```text
0x00 | COBS(raw frame) | 0x00
```

The decoded little-endian frame is:

```text
u8   protocol_version     # 1
u8   message_type
u8   flags                # reserved, must be 0
u16  sequence
u16  payload_length       # phase 1 requests use 0
u8[] payload
u16  crc16_ccitt          # CRC-16/CCITT-FALSE over preceding raw bytes
```

## Implemented requests

| PC/RPi → F103 | Value | Result |
|---|---:|---|
| `HELLO` | `0x01` | Marks host link connected, then sends `HELLO_ACK` and `ACK` |
| `HEARTBEAT` | `0x02` | Refreshes the 1 s link timer and grants a control lease; the F103 FSM may enter `ARMED` after a safe stop completes |
| `GET_UART_STATS` | `0x08` | Read-only cumulative counters; replies with `UART_STATS`, no ARM or lease refresh |
| `GET_FSM_STATE` | `0x0A` | Read-only FSM query; replies with `FSM_STATE`, without refreshing the lease |
| `GET_POSITION_OFFSETS` | `0x0B` | Empty payload; schedules EEPROM offset reads for IDs 1..12, then returns `POSITION_OFFSETS` |
| `GET_MOTOR_REGISTER` | `0x0C` | Three bytes: ID, start address, length; DISARMED-only raw READ, returns `MOTOR_REGISTER` without an ACK |
| `SET_MOTOR_REGISTER` | `0x0D` | Allow-listed register write, DISARMED and directly verified torque OFF; final ACK/NACK only after read-back and EEPROM cleanup |

`SET_JOINT_TARGETS` (`0x06`) has a fixed 60-byte payload: for IDs 1..12 in
ascending order, five bytes each: position u16 LE [step], speed u16 LE [raw],
acceleration u8 [raw]. All 12 targets are required. It is accepted only while
connected and ARMED with no pending fault, target timeout or SAFE_STOP request;
position must be 0..4095 and speed 0..3400. ACK means
queued, not that the servo reached its goal. Invalid length/state/target or
queue failure returns NACK codes 2/5/8/9 respectively.
The actuator repeats its most recent valid target every 10 ms, but enters
DISARMED and starts a bounded 2048-step return before torque-off after 500 ms
without a fresh target.
The deadline is measured from successful target acceptance into the actuator
queue. That timestamp travels with the targets; dequeue never starts a new
500 ms interval. Failed/rejected enqueues and repeated motor-bus writes do not
refresh it. A queued target already 500 ms old is discarded before execution.
That target timeout invalidates the host lease; a later fresh HEARTBEAT can
make the FSM ready again once the return and torque-off have completed.
An independent link timeout remains 1000 ms and is refreshed ONLY by an
accepted PC HEARTBEAT. Initial HELLO starts a first-heartbeat grace period;
repeated HELLO on an established link does not refresh it. F103 sends
`F103_HEARTBEAT` every 1000 ms for PC status monitoring only: neither successful
nor failed TX refreshes the F103 watchdog. UART TC (final stop bit transmitted)
does not confirm PC receipt. The separate 500 ms target watchdog and
fresh-PC-heartbeat re-arm rule remain unchanged.

`GET_SENSOR_FEEDBACK` (`0x09`) is read-only and returns three `MOTOR_FEEDBACK`
(`0x8B`) frames, four IDs per frame. Each 56-byte payload contains sample
sequence u32 LE, sample uptime_ms u32 LE, valid mask u16 LE, first ID u8,
count u8 (=4), then four 11-byte entries: signed position/speed/load/current
u16 LE, voltage u8 (0.1 V), temperature u8 (deg C), servo error u8. The three
frames share one cached sensor snapshot. A zero bit in valid mask means that
ID's data must not be used. If no snapshot exists, NACK code 10 is returned.

The same request also returns one `IMU_FEEDBACK` (`0x8C`) frame with a 24-byte
payload: sample sequence u32 LE, sample uptime_ms u32 LE, valid u8, readiness
u8, then signed i16 LE accel X/Y/Z, temperature, gyro X/Y/Z in that
order. Sequence and uptime match the three motor frames. Raw scale is MPU-6050
at +/-2 g (16384 LSB/g) and +/-250 deg/s (131 LSB/(deg/s)); temperature in
degrees C is raw/340 + 36.53. When the IMU is absent or a read fails, valid=0
and all raw fields are zero; motor feedback remains available. The IMU uses hardware
I2C1 Fast-mode at approximately 395 kHz (32 MHz APB1, CCR=27, DUTY=0)
on PB6=SCL and PB7=SDA with external 3.3 V pull-ups. AD0 is low
for address 0x68. The sensor task retries initialization about one second
after a failure.

An empty `GET_SENSOR_FEEDBACK` request leaves the readiness byte (offset 9)
at zero for legacy clients. A one-byte request payload of `0x01` opts in to
readiness: `1` means not ready and `2` means ready. Readiness describes driver
initialization; the separate valid byte describes the measurement. Older
firmware rejects the extended request with NACK code 2 (invalid length), so
clients can retry with an empty payload. Request and reply types are unchanged.

HELLO capability `0x00010000` allows sensor option `0x03` (readiness plus IMU
I2C diagnostics). If a failure has occurred, IMU_FEEDBACK appends 29 bytes:
failure sequence, failure MCU uptime (zero before scheduler start), transfer
elapsed and stage elapsed in microseconds (four u32 LE); SR1, SR2, CR1 and
PB6/PB7 pin levels (four u16 LE); operation, stage, reason, MPU register and
detail (five u8). Detail is the observed byte for a WHO_AM_I mismatch. The
most recent failure is captured before I2C recovery and retained across valid
samples. Without a failure, the reply remains 24 bytes.

## EEPROM position-offset query

`GET_POSITION_OFFSETS` (`0x0B`) is a read-only request accepted in DISARMED
with the position backend ready and no pending safety action. ACK confirms
scheduling. A busy or unavailable offset request returns NACK code 11.
The host task makes one attempt per service pass, at least 20 ms apart.
The driver uses the shared motor-bus mutex and the DMA bus for the selected ID.
Healthy completion normally takes about 240 ms, with contention adding delay.
Re-arming waits for completion. If a stop/fault interrupts the batch,
completed IDs are retained and unread IDs report BUSY.
Each ID gets up to five total attempts (initial attempt included), stopping
at its first valid reply. Failed attempts do not advance to the next ID until
the fifth failure. On exhaustion the last attempt's raw/servo error/status is
returned with that ID invalid; other IDs are still read. Normal all-success
queries still use just 12 attempts; worst case uses 60 attempts (nominally
1.2 s at the 20 ms attempt spacing, not a guaranteed bound with contention/errors).
Retry counters reset at each ID and each new job. No prior query's values are
reused. The valid-value criteria below are unchanged. The PC default wait is
5 s with early completion; an explicit positive `--listen-ms` overrides it.

The eventual `POSITION_OFFSETS` (`0x8E`) payload is exactly 56 bytes, all
multi-byte fields little-endian:

```text
u16 request_sequence
u32 completion_uptime_ms
u16 valid_mask                 # bits 0..11 correspond to IDs 1..12
12 entries, ascending ID order:
    u16 raw_offset             # EEPROM addresses 31..32 (0x1F..0x20)
    u8  servo_error
    u8  driver_status
```

Driver status uses `motor_device_status_t`: 0 OK, 1 invalid argument,
2 not initialized, 3 bus busy, 4 protocol error, 5 UART error,
6 partial feedback (not emitted by this single-ID read API).
Valid requires status 0, matching reply ID, exactly two data bytes, valid
checksum, servo_error 0, and reserved bits 12..15 zero. Missing/failed motors
remain invalid; their zero-initialized values are NOT a measured zero offset.
The result is returned even if some or all IDs fail. Existing motor diagnostics
provide the detailed UART/parse failure reason.

Decode magnitude as `raw_offset & 0x07FF`; bit 11 (`0x0800`) denotes negative.
This is NOT a two's-complement integer. Range is -2047..2047 step; display
angle is `offset_steps * 360 / 4096` degrees. Zero is a legitimate stored
offset, not proof that calibration was never run. The value does not establish
physical calibration accuracy. Motors are read sequentially, not atomically.
Update firmware and client together; older firmware rejects request 0x0B.

## Read-only motor register query

`GET_MOTOR_REGISTER` (`0x0C`) adds a single-ID, read-only transaction. Existing
message values and layouts, including `0x0B` / `0x8E`, are unchanged. The
three-byte request payload is:

```text
u8 motor_id    # 1..12
u8 address     # 0..255
u8 length      # 1..32; address + length must be <=256 (no wrap)
```

The request is allowed only in DISARMED, with no pending fault, target timeout
or SAFE_STOP. Invalid payload size returns NACK code 2; invalid ID/length/address
span returns NACK code 12 (`ERROR_INVALID_REGISTER`); a prohibited state or
pending safety action returns NACK code 5. NACK retains its existing four-byte
layout: request type u8, request sequence u16 LE, error code u8.

A valid request gets `MOTOR_REGISTER` (`0x8F`), with no separate success ACK:

```text
u16 request_sequence   # little-endian, correlates with the request
u8  motor_id           # echoed
u8  address            # echoed
u8  length             # requested length, echoed even on failure
u8  status
u8  servo_error        # validated servo error bits, otherwise zero
u8  data[length]       # present ONLY when status=0
```

| status | Meaning |
|---:|---|
| 0 | OK: matching ID, exact data length, valid checksum, no servo error |
| 1 | BUSY: the maintenance slot or motor-bus mutex is unavailable, or a safety/state change cancels the accepted job before I/O |
| 2 | COMMUNICATION_ERROR: driver not initialized, TX/RX failure or timeout |
| 3 | REPLY_ERROR: invalid complete reply, checksum, ID or data-length mismatch |
| 4 | SERVO_ERROR: valid reply from the requested ID with nonzero error bits |

Successful payloads are `7 + length` bytes (maximum 39); failures are exactly
7 bytes, not padded with fake data. These status numbers are specific to this
message and are NOT the existing POSITION_OFFSETS driver-status enum.

The host task validates and stages the request, then directly calls the driver
for one bounded READ after processing incoming PC frames. The driver uses the
motor-bus mutex and DMA on USART1 for IDs 1..6 or USART3 for IDs 7..12. The host
sends the result over USART2. Regular feedback and IMU collection continue in
the sensor task, with motor feedback sharing the bus. Offset and register
requests share one exclusive maintenance slot. A second valid register request
gets status 1; a busy offset request gets NACK 11. Re-arming waits for the
pending operation to finish. A fault/stop before execution skips the READ
and yields status 1. The query does not establish a control lease or refresh
heartbeat/target deadlines.

The vendor parser validates the entire servo frame but only copies eight data
bytes to its reply structure. The driver therefore uses a 38-byte RX buffer
and copies raw data directly from the validated frame for this query. The
vendor submodule and existing feedback/offset decoding are unchanged. Sign,
units and register-specific interpretation belong to the PC/RPi client.

There is one firmware READ attempt and one bounded local response-TX attempt
per accepted request, not an internal retry loop. A lost response is recovered
by the client's response-timeout retry (up to two total attempts), correlated
by request sequence; failed statuses/NACKs are not response timeouts. The
PC/RPi API/CLI for this message is implemented separately, not in this RTOS
change. Existing clients can continue to use existing messages.

Example: ID 1, address 48, length 2 has request payload `01 30 02`.

## Verified motor register write

`SET_MOTOR_REGISTER` (`0x0D`) uses the existing ACK/NACK envelope and result TX
retry FIFO. There is no new response type. See
[MOTOR_REGISTER_WRITE.md](MOTOR_REGISTER_WRITE.md) for the exact payload,
allow-list, failure codes 13..17, bounded lock recovery, diagnostics and the
four-entry/60-second duplicate-suppression contract. GET/SET/offset work shares
one exclusive maintenance slot. The host task executes each job directly
through the driver and inhibits re-arming through completion. An unverified
EEPROM lock restore inhibits re-arming until verified recovery. Existing wire values/layouts are unchanged.

## Implemented responses

| F103 → PC/RPi | Value | Payload |
|---|---:|---|
| `ACK` | `0x80` | request type, request sequence, result code |
| `NACK` | `0x81` | request type, request sequence, error code |
| `HELLO_ACK` | `0x82` | firmware version, protocol version, capability bits |
| `EVENT` | `0x83` | state transition or host-link change |
| `F103_HEARTBEAT` | `0x84` | uptime, FSM state, host-link status, requested safety action, reserved byte (0), fault reason |
| `UART_STATS` | `0x85` | 60-byte UART diagnostic snapshot described below |
| `MOTOR_FEEDBACK` | `0x8B` | One of three four-motor cached feedback blocks described above |
| `IMU_FEEDBACK` | `0x8C` | Cached IMU sample described above |
| `FSM_STATE` | `0x8D` | Request sequence u16 LE, FSM state u8; no ACK for the query |
| `POSITION_OFFSETS` | `0x8E` | Correlated 56-byte result for all 12 EEPROM offset reads; see above |
| `MOTOR_REGISTER` | `0x8F` | Request sequence, ID, address, length, status, servo error, then raw bytes on success only |

### ACK/NACK local-TX retry

The ACK/NACK payload is unchanged: request type u8, request sequence u16 LE,
result code u8. Success ACK reports request acceptance, not servo execution or
arrival. If local UART TX fails, the original complete response is retained in
an eight-entry fixed FIFO. Up to three attempts total are made, with at least
10 ms between a failed attempt's completion and its retry. Responses age out
at 250 ms (checked when serviced); every individual UART attempt remains bounded
to 20 ms. Success removes the response, while expiry or exhausted attempts drop
it. A new frame begins with a zero delimiter to recover from partial TX.

Retries keep the original F103 frame sequence AND request/result payload.
The target command is not re-executed, and neither watchdog is refreshed by
response transmission. Retries/other telemetry can make F103 frame sequences
arrive out of numerical order; match replies using the payload request sequence.
When the FIFO is full, request consumption pauses until space is available;
safety checks and RX interrupts continue. Sustained overload can still exceed
the RX ring capacity. USART2 timeout diagnostics record failed UART attempts.
No new message type, PC retry policy, or remote receipt acknowledgement is added.
Local success with loss downstream still causes the PC's existing ACK timeout.

## UART statistics

Request payload is empty. The response contains `u32 uptime_ms`, then two
28-byte blocks in USART1, USART2 order. Each block has seven little-endian
`u32` fields: tx_bytes, rx_bytes, rx_interrupts, rx_errors, rx_overflows,
rx_peak, timeouts. Counters accumulate since boot and wrap at 32 bits.

Both ports count observed DMA traffic including data later discarded. USART1
uses transaction DMA; USART2 uses polled circular DMA progress. RX errors count
UART receive-error events and DMA transfer errors. Overflow counts buffer-full
events on USART1 or detected overwrite events on USART2, not lost bytes. Peak
is the since-boot observed DMA received position for USART1 (capacity 256), or
task-observed backlog for USART2 (capacity 1024, capped at capacity).
Timeouts count motor TX waits/RX byte waits that expire.
USART2 timeouts count failed bounded TX waits (20 ms per frame, including
final UART TC); successful local TX does not confirm remote receipt.

PC rates use differences between snapshots divided by MCU elapsed time.
For 8N1, wire utilization is bytes/sec * 10 / baud * 100. USART1 reports
TX+RX utilization of the shared servo bus; USART2 reports each direction
separately because it is full duplex. Turnaround/idle time, bus mutex waits,
CPU utilization and ISR execution time are not part of this utilization.
The stats request/reply traffic itself is included in USART2 counters.

## FSM

```text
BOOT --initialization complete--> DISARMED
DISARMED --healthy host lease, safe stop complete, no fault--> ARMED
ARMED --target timeout (500 ms)--> DISARMED + safe stop request
ARMED --heartbeat timeout--> DISARMED + safe stop request
ARMED or DISARMED --fault report--> FAULT
FAULT --torque OFF confirmed on all motors--> DISARMED
```

FSM values are `BOOT=0`, `DISARMED=1`, `ARMED=2`, and `FAULT=5`. Values 3 and
4 remain unused so an earlier v1 client still decodes `FAULT` correctly.

`DISARMED` means that external target control is not accepted. The F103 alone
owns FSM transitions. `HELLO` establishes the link; a valid `HEARTBEAT` grants
a lease, after which the F103 enters `ARMED` only when safe-stop has completed
and no fault is latched. Every completed safe stop revokes the control lease.
A heartbeat received during the stop can keep the link alive. Re-arming
requires a heartbeat received after completion. FAULT is released into
DISARMED when torque-off is confirmed on all motors, clearing the fault reason.
There is no remote fault reset command. The PC cannot command immediate
disarm/stop. Ceasing targets
triggers the 500 ms target watchdog; no accepted PC heartbeat RX for 1000 ms
triggers the link watchdog, regardless of outgoing F103 heartbeat TX.
Expiry and pending safety requests are handled before each valid request, not
after accepting a target. Once the link expires, HEARTBEAT alone is rejected;
HELLO must establish a new connection first. This does not change wire layouts.
RX processing yields after 128 bytes, two delimited frames, or an 8 ms budget
checked between requests. A request's complete reply may exceed that budget.
Neither means torque is removed immediately: the F103 first
attempts to return to 2048. An independent physical emergency stop is needed
where immediate torque removal is required.

`host_protocol_latch_fault()` requests an F103 safe stop. The v1 heartbeat
retains its former unsafe-reason byte at offset 7 with value 0. EVENT code 3
is reserved for compatibility. The PC owns current-threshold handling.

`actuator_task` owns target execution and safe stopping. Both modes discard or
block further host targets while stopping. With an eligible drive already active,
the actuator makes one return attempt to 2048. The position backend uses speed
200 raw and acceleration 10 raw. The PWM backend uses calibrated feedback and
moves its internal PID target by at most four steps per update toward 2048.

Return completion requires three consecutive fresh and complete samples with
all motors within 16 steps of center. Each motor outside tolerance must
improve its best error by at least 12 steps within 500 ms. The actuator advances
to torque-off on a stall, three unusable feedback opportunities, a servo fault,
three consecutive return transmission failures, or the 15 s return limit. A
stop with an ineligible drive goes straight to torque-off. The actuator
issues no explicit torque-ON command during a stop.

The actuator transmits torque OFF and reads the torque register on all twelve
motors. A failed write or missing/non-OFF readback keeps the stop pending and
the actuator only retries OFF and verification. The PWM backend sends its
final PWM zero once before this stage. On verified OFF the actuator
checks the physical motor mode, returns to READY when that check succeeds,
and calls `host_protocol_complete_safe_stop()`. A fresh heartbeat and target
are required for new motion. The v3 status still encodes position READY and
ACTIVE as 1 for existing clients. PWM READY and ACTIVE are 3 and 4.

The stop request is published before the DISARMED/FAULT state and its EVENT.
The actuator also observes pending fault and timeout flags before the host
task publishes a state. Motion/current reply servo-error bits remain
OR-combined per feedback cycle.

Target and feedback messages are implemented as described above. IMU feedback
is telemetry only; this version does not use it for actuator safety decisions.
Both backends validate motor feedback, including servo errors, voltage at or
below 4.0 V or above 7.4 V, and three consecutive samples at or above 60 C.
Current and load telemetry remain available for host-side policies.

## Persistent calibration capture capability (0x200)

GET_MOTOR_REGISTER still uses message 0x0C and response 0x8F. Successful reads
covering EEPROM bytes 31/32 update the F103 RAM + Flash calibration snapshot.
Status 5 in MOTOR_REGISTER means local calibration storage/value failure (not a
successful persisted observation). GET_POSITION_OFFSETS (0x0B) is DISARMED only;
its per-motor status 7 reports the same local storage failure. No motor EEPROM
writes occur. HELLO capability bit 0x200 advertises this persistence contract.
See CALIBRATION_CACHE.md for layout, boot, wear avoidance and failure recovery.

## Calibrated PWM position capability (0x400)

F103 PWM PID compares position-mode target raw values against current motor
feedback minus the cached signed offset, modulo4096. MOTOR_FEEDBACK 0x8B
continues to contain original encoder readings; PC applies its own one-time
snapshot normalization. Mode0 and direct PWM are unchanged. A missing offset
blocks PWM PID arming and produces stop reason15 CALIBRATION if a PID cycle
is attempted. Use the matching PC CLI to prevent mixed-reference startup.


## F103 task timing (0x94)

HELLO capability 0x00020000 advertises task timing. A host opts in by adding
bit 0x04 to the one-byte GET_SENSOR_FEEDBACK request with options 0x03
(resulting in 0x07). The usual feedback reply retains its existing layout.
The host task sends at most one optional timing frame per 100 ms, after normal
safety, result and report handling. An opt-in request remains valid for 500 ms.

The 64-byte timing payload holds schema (1), task (sensor=0, actuator=1,
host=2), flags (bit 0 IMU failure, bit 1 optical failure, bit 7 retained
failure snapshot), phase mask, and a little-endian u32 cycle sequence. It then
holds pairs of little-endian u32 values for the total and six phases.
Each pair is elapsed microseconds followed by scheduled microseconds.
Elapsed excludes the periodic sleep after the cycle. Scheduled counts time
between FreeRTOS switches, including ISR time while that task is selected.
The difference includes both preemption and blocking within a cycle.

Regular telemetry samples the most recent completed cycle for each task in
rotation. A newly recorded sensor failure cycle takes priority. The retained
slot holds the latest failure and can be overwritten by another failure.
The sensor cycle number matches the sensor feedback sequence.

### F103 calculated PID output (EVENT 10)

On a connected link in F103 position-PID PWM control, a 60-byte EVENT 10
payload records each complete 12-axis calculation, including a failed drive
attempt. Position-mode commands, direct PWM and safe return do not generate
these PID records. All integers are little-endian.

| Offset | Field |
|---:|---|
| 0 | Event code 10 (u8) |
| 1 | Schema 1 (u8) |
| 2 | Drive result (u8, YPWM status, 0 is success) |
| 3 | Reserved 0 (u8) |
| 4 | PID cycle counter since boot (u32) |
| 8 | Input motor sensor sample sequence (u32) |
| 12 | Input motor snapshot MCU uptime (u32, ms) |
| 16 | Host position target sequence (u16) |
| 18 | Motor mask (u16, bit 0 = ID 1) |
| 20 | PID interval (u32, ms) |
| 24 | Calculation-complete MCU uptime (u32, ms) |
| 28 | Drive attempt finished MCU uptime (u32, ms) |
| 32 | Cumulative firmware record drops (u32) |
| 36 | Signed PWM after polarity, 12 i16 values in ID order |

PWM is the calculated command per 1000 duty units. The drive result reports
the F103 output attempt, not what individual servos applied. The CLI logs this
as `f103_pid_output` separately from `tick.motors[].load`. Sequence and MCU
times identify the PID input and output without matching by host receive time.

The actuator publishes to a four-record FIFO without waiting. The host task
sends one compact record before optional six-part PID detail. Queue overflow,
disconnect discards and host UART send failures count toward the firmware
drop counter. Use the cycle counter to detect gaps in received records.

### Optical-flow SPI failure in feedback

HELLO capability `0x00040000` advertises SPI failure detail in optical feedback.
Set bit 3 (`0x08`) of GET_SENSOR_FEEDBACK's option byte to request it.
The `0x92` payload keeps its 44-byte base. With the option enabled and a
failure recorded, it appends the latest SPI snapshot as 14 metadata words
and 14 hardware words (little-endian uint32), for a total of 156 bytes.
Both sections start with the same failure sequence. The base measurement
validity remains independent of the retained failure. Request-size limits
and other reply types stay at 64 bytes. GET_UART_STATS still supports the
explicit first/latest SPI snapshot query via `0x93`.
