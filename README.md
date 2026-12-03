# Robot Servocheck

> Every SO-100 / SO-101 build I've helped with hit the same wall: `ConnectionError: Failed to sync read` or `Missing motor IDs`, and no idea which of the six motors, cables or the power supply is the problem. Two motors left on ID 1, a cable that is loose between the elbow and the wrist, a 5 V supply on 12 V motors, a gripper that tripped its overload protection. This tool asks every motor on the bus what it knows and tells you, in one screen, what is wrong. It is read-only, so it is safe to run on a robot at any time.

**Find every Feetech servo on a serial bus (SO-100, SO-101, LeKiwi, any STS3215 robot): IDs, baud rates, power, temperature, error flags and calibration, with the fix for each problem.**

```text
$ robot-servocheck
Servo bus check  ·  /dev/ttyACM0  ·  CH343 (Waveshare / Feetech bus servo board)  ·  1,000,000 baud
SO-100/SO-101 arm: 6 motors found

ID  JOINT          MODEL    FW     VOLTS   TEMP  POSITION  LIMITS     LOAD  TORQUE  READS  STATUS
 1  shoulder_pan   STS3215  3.10  12.1 V  33 °C      2051  857-3286     0%  on      20/20  ok
 2  shoulder_lift  STS3215  3.10  12.1 V  36 °C      2890  2037-3589   18%  on      20/20  ok
 3  elbow_flex     STS3215  3.10  12.1 V  35 °C      1043  769-2050     0%  on      20/20  ok
 4  wrist_flex     STS3215  3.10  11.9 V  34 °C      1990  26-2047      0%  on      20/20  ok
 5  wrist_roll     STS3215  3.10  11.8 V  32 °C      2033  0-4095       0%  on      20/20  ok
 6  gripper        STS3215  3.10  11.4 V  58 °C      1350  1042-3367    0%  on      20/20  overloaded

FINDINGS
✖ Motor 6 (gripper) reports: overloaded
    It hit its overload protection and drops its torque: something blocks the joint, or it holds
    too much load for too long (a gripper squeezing an object).
    fix: Remove the cause; power cycling the motors clears the flag.
▲ Motor 6 (gripper) is hot: 58 °C
    Above 55 °C at rest usually means it holds a load continuously.
▲ Voltage drops 0.7 V along the chain
    Motor 6 (gripper) sees 11.4 V, the best motor 12.1 V. A thin or long cable, or a bad
    connector, between them.
✔ Matches LeRobot calibration ~/.cache/huggingface/lerobot/calibration/robots/so101_follower/my_awesome_follower_arm.json
Read-only: this check only sends PING and READ; nothing was written to the motors.
```

## Try it in 30 seconds

No dependencies, no configuration, nothing to install on Linux or macOS (Python 3.8+):

```bash
git clone https://github.com/PhysicalFleet/robot_servocheck.git
cd robot_servocheck
python3 -m robot_servocheck
```

Or run it without cloning:

```bash
uvx --from git+https://github.com/PhysicalFleet/robot_servocheck robot-servocheck
```

It finds the servo controller board by itself (CH343, CH340, FTDI and CP210x USB adapters) and checks every board it finds, so a leader and a follower arm are checked together. Pass a port to check only that one: `robot-servocheck /dev/ttyACM0`. On Windows, `pip install pyserial` first and pass the port: `robot-servocheck COM5`.

## What it finds

| Problem | What you see |
|---|---|
| **No power to the motors** | `No servo answered on /dev/ttyACM0`, or `The motors see only 4.9 V`: USB does not power the motors |
| **Wrong supply** | `The motors get 12.2 V, above their 8.4 V maximum`: a 12 V supply on 7.4 V motors |
| **Broken cable in the chain** | `Motor 4 (wrist_flex), motor 5 (wrist_roll), motor 6 (gripper) do not answer` · the cable between motor 3 and motor 4 is the first suspect |
| **Duplicate IDs** | `ID 1 answers with garbled data`: two motors share an ID (new motors all ship as ID 1) |
| **Wrong baud rate** | Motors found at 115,200 instead of 1,000,000, or motors at different rates on one bus |
| **Protection tripped** | Overload, overheating, overcurrent, voltage and position-sensor flags, decoded per motor |
| **Bad contacts** | Motors that miss replies, voltage that drops along the chain or fluctuates |
| **Port problems** | The port is used by another program (and which one), your user is not in the `dialout` group |
| **Calibration** | Whether the homing offsets and ranges in the motors match your LeRobot calibration file, and joints outside their calibrated range |
| **Setup** | Motors in the wrong operating mode, slow reply delays, mismatched firmware |

## Watch the motors live

```bash
robot-servocheck watch
```

```text
Watching /dev/ttyACM0 at 1,000,000 baud  ·  Ctrl-C to stop  ·  move the joints by hand

 ID  JOINT          POSITION    SPEED    LOAD   VOLTS    TEMP   CURRENT  STATUS
  1  shoulder_pan       2051        0    0.0%   12.1V    33°C       0mA  ok
  2  shoulder_lift      2890        0   18.0%   12.1V    36°C      39mA  ok
  ...
```

Positions, speed, load, voltage, temperature and current, ten times a second. Move each joint by hand to check that every motor reports, that positions change smoothly over the whole range, and which way each one counts.

## Options

```bash
robot-servocheck ports                 # list serial ports, their USB chip and who has them open
robot-servocheck /dev/ttyACM0          # check one port
robot-servocheck --all-bauds           # also look for motors at other baud rates
robot-servocheck --ids 1-12            # scan fewer IDs (faster)
robot-servocheck --expect 1-9          # IDs that must be present (LeKiwi: 1-9)
robot-servocheck --calibration FILE    # compare with this LeRobot calibration file or folder
robot-servocheck --markdown            # paste into an issue or Discord
robot-servocheck --json                # for scripts
robot-servocheck --fail-on-problem     # exit 1 on a problem (assembly or production checks)
```

## Safe by design

- **Read-only.** It only ever sends PING and READ. The function that builds packets refuses every other instruction, so the tool cannot move a motor, change an ID or a setting, or switch torque on or off. The tests check every byte it sends.
- **One program per bus.** Before sending anything it checks whether another program (a teleoperation script, a robot driver) has the port open, then listens to the bus for a moment: if another program is talking to the motors, it stops. Two programs on one bus corrupt each other's replies.
- **Works with torque on or off.** It can run while the arm holds a pose; it reads, it does not command.

## How it works

It speaks the Feetech STS/SMS serial protocol directly: pings IDs 0-253 at 1,000,000 baud (and the other standard rates if nothing answers), then reads each motor's configuration and live registers (model, firmware, ID, baud, limits, homing offset, mode, position, load, voltage, temperature, current, status) and repeats the live read 20 times to measure reliability and voltage stability. With pyserial installed it uses pyserial; otherwise a small termios implementation for Linux and macOS that sets any baud rate, 1 Mbaud included.

LeRobot calibration files are looked for in the usual places (`~/.cache/huggingface/lerobot/calibration`, `$HF_LEROBOT_CALIBRATION`, `$HF_LEROBOT_HOME`).

## Contributing

Issues and pull requests are welcome, especially output from robots it gets wrong (`--markdown` makes that easy). Run the tests with `python3 -m pytest`: they use simulated motors, including on a pseudo-terminal. The checker has no runtime dependencies; please keep it that way.

## License and maintainers

Apache-2.0. Developed and maintained by [PhysicalFleet](https://physicalfleet.io/).

PhysicalFleet builds infrastructure to deploy, monitor and update fleets of robots in production. Robot Servocheck is our free, standalone tool for development: no account, nothing leaves your machine.

When you need more than one robot on your desk, [PhysicalFleet](https://physicalfleet.io/) is the complete platform for intelligent robots from development to production: teleoperation, fleet management, ROS and model monitoring, OTA updates and remote debugging. It has a free plan for prototyping on up to 3 devices.
