# Tuning the wheel speed controllers (autotune)

The Nano runs one speed controller (PI) per wheel. Autotune finds gains that make each wheel reach the speed it is asked for quickly, without overshoot or wobble. It then saves them in the Nano's EEPROM, so they survive power-off.

| File | What it is |
|---|---|
| `mbp_tune.py` | The tuner: `autotune`, plus `show`, `set`, `steps`, `identify`, `live` and `bench`. |
| `mbp_check.py` | A link check: is the Nano streaming cleanly at 50 Hz, with the right CPR? |
| `mbp_common.py` | Shared serial-protocol code. It must stay in the same folder as the two scripts. |
| `requirements.txt` | Python packages. |

Already done (3 Dec 2026):
- The motor and encoder directions were checked: both wheels roll forward and their counts go up.
- The CPR was measured at **3954** counts per wheel turn. It is in `firmware/asap_delivery_arduino/config.h` and in the ros2_control xacro.

Autotune is the next step.

## 1. Before you start

- **Firmware:** flash the current `firmware/asap_delivery_arduino`. Its `MAX_TARGET_RAD_S` is 60; autotune stops and tells you if the wheels are faster than that.
- **Robot on a box**, both wheels off the ground and free to spin. Autotune drives the motors at full speed in both directions for several minutes.
- **Battery charged.** Measure its voltage and write it down. Gains tuned on a flat battery are wrong on a full one.
- **ROS stopped.** Only one program can use the Nano's serial port. Stop `real_robot.launch.py` first.
- **Where to run it, best first:**
  1. **A laptop, Nano on the laptop's USB.** Recommended.
  2. **The Pi, Nano on the Pi's UART** (`/dev/ttyAMA0`, through the level shifter). This is the robot's normal wiring.
  3. **Not the Pi's USB port.** On 3 Dec the Pi 3 A+'s only USB port locked up under motor load ("dwc2 ... Channel can't be halted"), and the Pi had to be rebooted.

## 2. Install

On a laptop (Linux, macOS or Windows), from the repo folder:

```bash
python3 -m pip install -r tools/requirements.txt
```

On the Pi, use apt instead:

```bash
sudo apt install python3-serial python3-numpy python3-matplotlib
```

- **matplotlib is optional:** without it the tuner skips the plots and still tunes.
- **Linux serial access:** your user must be in the `dialout` group to open the serial port. Run `sudo usermod -aG dialout $USER`, then log out and back in.

## 3. Find the port and read the gains now

```bash
ls /dev/serial/by-id/          # Linux laptop: the Nano's USB serial (CH340 or FTDI)
python3 tools/mbp_tune.py show --port /dev/serial/by-id/<the Nano's>
```

- **Port names elsewhere:** on the Pi's UART, use `--port /dev/ttyAMA0`. On Windows, use the COM port from Device Manager, such as `--port COM5`.
- **Check:** `show` prints the protocol version, `CPR 3954/3954` and the gains. If the CPR isn't 3954, the Nano has old firmware: flash it again.
- **Lidar on USB:** always give `--port`. Without it, the tool takes the first serial port it finds, which may be the lidar's.

## 4. Run autotune

```bash
export MBP_TUNING_DIR=~/asap_tuning        # where the logs and plots go (default: ./tuning)
python3 tools/mbp_tune.py autotune --port <port> --max-pwm 150
```

1. **Confirm:** it asks you to confirm the wheels are off the ground. Answer, then keep hands clear.
2. **Identify:** it raises the open-loop power level step by step to measure each motor: the dead band, the top speed and how fast it responds. From that it works out first gains.
3. **Step tests:** it runs a set of speed steps on both wheels (start, stop, reverse, small and large) and scores each one. It adjusts the gains and repeats, trying up to 8 gain sets. Near the end it repeats each run 3 times, so one lucky run can't pass.
4. **Save:** if the scorecard passes, it saves the gains to the Nano's EEPROM.

Expect 5 to 15 minutes.

**`--max-pwm 150`** caps the motor power during the identify step. This robot's Pi shares its supply with the motors, and full power can brown it out. The step tests are scaled to the speed reached at PWM 150. If your supply is solid (a separate 5 V for the Pi, or a laptop over USB), you can leave out `--max-pwm`. Autotune then measures the true top speed, and you get more speed headroom.

### Reading the result

The last lines look like this:

```
AUTOTUNE 3/3: PASSED after 4 gain sets, 21 step runs (9.3 min). Report: ~/asap_tuning/<date>_autotune/report.md
Saved to the Nano's EEPROM.
  left  kp ... ki ... kd ... kff ... kff2 ... min_pwm ...
  right kp ... ki ... kd ... kff ... kff2 ... min_pwm ...

For ROS (ros2_control xacro, real branch): <param name="max_wheel_speed">X</param>  (70% of the measured top speed ...)
diff_drive_controller limits: linear.x.max_velocity <= X x wheel_radius (m/s); angular.z.max_velocity <= that / (wheel_separation / 2).
```

- **PASSED and saved:** the gains are in the Nano. Go to step 5.
- **"did not pass":** nothing is saved, and the Nano keeps its old gains. The report says which tests failed. The usual causes are:
  - a flat battery;
  - a wheel or tyre rubbing on the frame;
  - a loose encoder connector or motor wire;
  - the supply browning out (try a lower `--max-pwm`).

  Fix the cause and run it again. The output also names the least-bad gain set and the `set` command to keep it anyway. Use it only for testing.
- **"The firmware clamped the step target ...":** raise `MAX_TARGET_RAD_S` in `config.h`, reflash, and run again.

Every run leaves a folder in `$MBP_TUNING_DIR` with:
- `report.md`;
- a CSV of every 50 Hz frame;
- plots, if matplotlib is installed;
- a JSON summary.

## 5. Put the result into ROS

`X` below is the `max_wheel_speed` that autotune printed. The wheel radius is 0.034 m and the wheel separation is 0.1923 m.

1. **`asap_delivery_description/urdf/ros2_control/asap_delivery_ros2_control.xacro`:** set `<param name="max_wheel_speed">X</param>`. It is 4.4 now, a placeholder.
2. **`asap_delivery_bringup/config/asap_delivery_real_controllers.yaml`:**
   - `linear.x.max_velocity` (and `min_velocity`, negative) at most **X × 0.034** m/s. Indoors, staying lower is fine; 0.15 m/s now.
   - `angular.z.max_velocity` at most **X × 0.034 / 0.096** rad/s. Keep turns gentle (1.0 rad/s now, angular acceleration 1.5): fast turns make the wheels slip and blur the lidar scans.
3. **Nav2:** if you raised the limits, raise `vx_max` and `wz_max` in `asap_delivery_bringup/config/asap_delivery_nav2.yaml` to match, but not above them.
4. **Rebuild:** `colcon build --packages-select asap_delivery_description asap_delivery_bringup`.

## 6. Check

```bash
python3 tools/mbp_tune.py show --port <port>          # after a power-cycle: the new gains, from EEPROM
python3 tools/mbp_tune.py steps --port <port>         # optional: the test suite again, PASS/FAIL per test
```

Once the Nano is back on the Pi's UART:

```bash
python3 tools/mbp_check.py /dev/ttyAMA0 --seconds 30 --cpr 3954         # the link: OVERALL PASS
```

Reflashing the firmware normally keeps the EEPROM gains. A failed or retried upload has lost them before, so run `show` after every flash. If the gains are back to the defaults (kp 7.5, ki 70), set them again:

```bash
python3 tools/mbp_tune.py set --port <port> --kp <kp> --ki <ki>       # values from the autotune printout; saves to EEPROM
```

## Other commands

| Command | What it does |
|---|---|
| `show` | Print the gains in the Nano now. |
| `set --kp .. --ki .. [--min-pwm ..] [--side left\|right]` | Change gains and save them to EEPROM. |
| `steps` | The closed-loop test suite, scored PASS/FAIL. Gains given here apply to that run only. |
| `identify` | The open-loop motor measurement only, with suggested gains. |
| `live --lo 2 --hi 6` | Square-wave target while you type gains and watch them in PlotJuggler (`--udp 127.0.0.1:9870`). |
| `bench` | Directions and CPR by hand turns. Already done for this robot; run it again only after changing motors or encoders. |

`python3 tools/mbp_tune.py -h` lists every option.

## Send back

Send these back so the repo can be filled in:
- autotune's last lines (PASSED, the gains, `max_wheel_speed`);
- the battery voltage at the start;
- the robot's weight;
- the wheel separation measured from tyre centre to tyre centre.

The tools come from the MBP bridge kit (MoSH-B firmware v2, MBP v1 protocol). The pass/fail criteria are in `CRITERIA` in `mbp_tune.py` and in the kit's PID tuning guide.
