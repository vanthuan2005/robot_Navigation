# ESP32 base firmware

Production environment: `esp32dev_v2`, Arduino ESP32, binary UART0 at 460800 baud.
The environment name is retained for existing build/deployment commands; there
is no ASCII environment or build-time protocol selector.

AUTO no longer requires PS3 connection or unlock. Firmware advertises
`CAP_PS3_OPTIONAL` (bit 16); updated Jetson code only relaxes the PS3 gate when
this capability is received from the board. Flash this firmware and update
`rn_base` and `rn_safety` together. Existing boards without the capability keep
the old host-side PS3 requirement.

Connected PS3 D-Pad/START takeover and X emergency stop remain available.
Disconnect or lock stops MANUAL, but does not revoke a healthy AUTO lease.
An unconnected controller cannot issue stale manual commands. Motor faults and
ESTOP remain latched, with the existing local START acknowledgement; RViz cannot
clear them. Heartbeat, command, permit, stationary arming and control-loop
watchdogs are unchanged. This change has not yet been flashed or accepted on
physical hardware.

| File | Responsibility |
|---|---|
| `src/main.cpp` | Hardware setup and the ordered application loop |
| `include/base_safety.h` | Complete control-authority FSM and AUTO watchdogs |
| `include/base_protocol.h` | Wire format, CRC, COBS and bounded decoder |
| `include/record_state.h` | Recording requests, retries, ACKs and LED state |
| `src/speed_pid.cpp`, `include/speed_pid.h` | PID algorithm with no Arduino dependency |
| `src/wheel_control.cpp`, `include/wheel_control.h` | Two wheel controllers, reversal, stall/fault handling |
| `src/encoder.cpp` | Encoder interrupts, counts and RPM sampling |
| `src/motor.cpp` | BTS7960 enable/PWM output |
| `src/ps3_control.cpp` | Bluetooth callbacks, control lock and button events |
| `include/config.h` | Pins, gains and operating limits |
| `include/base_geometry.h` | Generated geometry; edit `config/base_geometry.json` instead |
| `include/debug_log.h` | Application text logging policy for binary UART |

The unused Serial PID experiment has been removed. PI gains, sampling,
reversal/stall limits, FSM/protocol and recording behavior are preserved.
No new FreeRTOS tasks or timer control loops were introduced.

The pending UART diagnostic update adds optional `LINK_DIAGNOSTICS` queries
(message 9, at most one response per second). It reports cumulative wheel
attempts/sends/TX drops, all TX drops, and maximum loop interval. Requests
require the negotiated host session and a new sequence, and never renew
motion/watchdog leases. Wheel payload, baudrate and control stage order stay
unchanged. This source addition requires a new firmware upload to appear on
hardware; a successful build alone does not deploy it.

The main loop captures `now` once and calls `receiveUart`, reads PS3 once, then
calls `updateControlState`, `controlWheels`, `updateRecording`, and
`publishTelemetry`. Sensor snapshots, post-PI fault handling, and event
consumption keep their original order. All application text logging goes through
`debug_log.h` and is disabled on UART0, including motor initialization failures.

## Software checks

From repository root:

```bash
python3 -B -m unittest discover -s ros2_ws/test -p test_firmware_native.py -v
pio run -d firmware/esp32_base -e esp32dev_v2
```

The native tests run the real binary application loop with fake peripherals
and compare real PI/wheel outputs to the frozen pre-split trace. See
[test/native/README.md](test/native/README.md). The wider host/MCU integration
can be run with `bash tools/check_stage02.sh --ros` in the ROS/Docker environment.

## Raised-wheel verification after each refactor commit

Software PASS does not mark a hardware test complete. For each tested commit,
record the firmware hash, config/geometry, operator, raw telemetry and outcome.
Use the same gains and wiring throughout comparison.

| Step | Software evidence | Raised-wheel hardware evidence |
|---|---|---|
| Retire ASCII / migrate recording tests | Binary-loop native test + PlatformIO build | Pending |
| Split PI and wheel control | Frozen output trace + binary-loop test + build | Pending |
| Extract loop stages | Binary-loop behavior/order checks + build | Pending |
| Unify logging | Native tests + real motor-driver log test + build | Pending |

With wheels securely raised, verify initial zero output, PS3 forward/turn/stop,
release-to-zero, forward/reverse waiting interval, X/ESTOP and local START fault
acknowledgement, binary recording Triangle/Square/LED, and explicit stationary
AUTO request without the former second START. Check both watchdogs using the
existing `tools/bench_auto_watchdog.py` only with its explicit bench opt-in and
an operator ready to stop. PS3's initial connection/unlock behavior is retained.
A cleared fault or recovered link must not automatically resume AUTO.

Do not mechanically block a powered wheel just to provoke a fault; stall and
wrong-direction boundary tests are covered by injected native samples.
Floor driving remains a separate integration check after raised-wheel checks.

## Live decoded monitor

```bash
python3 tools/monitor_base.py --port /dev/ttyUSB0 --log results/monitor.jsonl
```

This opens UART exclusively for reading and never sends motor/mode/permit
commands. Close it before another process owns the same UART. To view a bench
while that bench owns UART, use `--follow-log <bench.jsonl>` instead.

The completed refactor and measured raised-wheel checks are documented in
[the 2026-12-08 report](../../docs/firmware_refactor_20261208.md). Hardware checks
on each intermediate commit remain unverified; the final build has manual
operator confirmation and PASS for command/heartbeat watchdogs.

Operator acceptance update, 2026-12-08: the operator accepted all six remaining
hardware scenarios in the report to close the refactor. No additional physical
runs or measurement logs were produced for that acceptance. The two measured
watchdog PASS results remain separately documented.
