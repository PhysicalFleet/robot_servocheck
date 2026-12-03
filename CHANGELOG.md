# Changelog

## 0.1.0 (2026-12-03)

- First release.
- Finds every Feetech STS/SMS servo on every servo controller board (CH343, CH340, FTDI, CP210x), at every standard baud rate, and reads model, firmware, ID, limits, homing offset, mode, position, load, voltage, temperature, current and status.
- Findings with fixes: no power or USB-only power, over-voltage, broken cables in the daisy chain, missing motors, duplicate IDs, wrong or mixed baud rates, overload/overheat/overcurrent/voltage/sensor flags, unreliable replies, voltage drop and fluctuation, motors outside their limits, wrong operating mode, ports used by another program, missing `dialout` permission, and LeRobot calibration files that do not match the motors.
- SO-100 / SO-101 joint names; `watch` for live positions, load, voltage and temperature; `ports` to list serial ports and who has them open.
- Read-only: only PING and READ are ever sent.
- No runtime dependencies on Linux and macOS (pyserial is used when installed, and needed on Windows); Python 3.8+.
