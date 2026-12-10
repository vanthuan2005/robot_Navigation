# Native firmware checks

Run from the repository root:

```bash
python3 -B -m unittest discover -s ros2_ws/test -p test_firmware_native.py -v
```

`test_binary_loop.cpp` runs the production binary main with fake UART, buttons,
encoder and wheel-controller APIs. It carries forward the valuable cases from
the retired ASCII recording tests, plus wrong-session/replayed ACK checks.

`trace_control.cpp` links the real PI and wheel controller against fake time,
RPM samples and motor outputs. `control_baseline.json` was captured **before
splitting pid.cpp**, from commit `462fc1d`, using GCC C++17 and the then-current
config. It records float outputs in hexadecimal, integer PWM, target/feedback,
fault flags, actual motor outputs and the number of motor writes.

The fixed scenarios cover startup/tracking/target clamping, no-new-sample,
PI saturation/unwinding/reset/invalid input/derivative, immediate stop, reversal
at 500 ms and five valid samples, noise resetting the stillness streak,
reversal timeouts at 2000 ms on both sides, stall at 1500 ms on both sides,
three wrong-direction samples with an intervening recovery, latched faults,
fault-clear refusal while moving and explicit clear/restart.

Normal test runs only compare with this fixture. Do not regenerate it merely
to make a refactor pass; intentional behavior changes require separate review.
No native test opens a physical serial device or drives motors.

`binary_loop_baseline.txt` was captured from the production main at `e47d242`,
before extracting loop stages. It freezes calls to time/PS3/wheel/encoder/GPIO
and the actual binary UART stream, including AUTO entry, post-PI fault handling,
local fault clearing and manual/ESTOP transitions. The trace must match exactly
following loop extraction; normal tests never update the fixture.

`test_motor_log.cpp` links the real motor driver against fake PWM/GPIO. Both
successful initialization and failed PWM attachment must leave the binary UART
free of text; the test also checks the existing signed PWM and stop behavior.
