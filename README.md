# TriHard

Detects when a quadrotor loses a motor, works out which one and why, and (in a separate simulation) keeps it hovering on the three that are left.

Everything here is simulation only. Nothing has flown on a real drone.

![Three-rotor hover in MuJoCo](task1/results/lqr_takeoff_fail_hover_stills.png)

## What it does

- **Finds the failure inside PX4.** A PX4 module compares the turning the gyro measures with the turning the motor commands should cause. It names the failed motor and the cause: stopped motor, lost propeller, weak motor or loose connection.
- **Injects failures on purpose.** A patch to PX4's Gazebo bridge breaks a chosen motor without telling PX4's controllers.
- **Hovers on three rotors.** In MuJoCo, a controller lets the drone spin and holds its position.

## Results

| Test | Result |
|---|---|
| 80 injected failures in PX4 and Gazebo | 80 detected, 80 correct motor, 80 correct cause |
| Mean delay from the injection marker | 56 ms (worst 576 ms) |
| False alarms in an unseen 8-minute random flight | 1 |
| Three-rotor hover in MuJoCo, one motor cut at 3 m | 0.01 m height lost, steady after 5.4 s |

The cause relies on motor speed readings that the simulation makes up. The full method and numbers are in [task1/REPORT.md](task1/REPORT.md) and [task2/REPORT.md](task2/REPORT.md).

## Run it

You need Ubuntu 24.04 and Python 3.12. The PX4 part also needs PX4 v1.17 and Gazebo Harmonic. The commands assume both folders are in your home folder.

```bash
git clone https://github.com/BhaveshAgarwal67/TriHard.git ~/TriHard
cd ~/TriHard
python3 -m venv .venv
.venv/bin/pip install mujoco numpy scipy matplotlib pyulog pymavlink pandas "imageio[ffmpeg]"

# Three-rotor hover, no PX4 needed (under a minute)
cd task1 && ../.venv/bin/python run_benchmark.py --quick
```

For the PX4 part, follow [repro.md](repro.md). Terms are explained in [glossary.md](glossary.md).

## Limits

- The three-rotor controller runs only in MuJoCo. In PX4 the failure is detected, but the drone still crashes.
- The detector uses motor and body values copied from the simulated drone. A real one would need them measured.
- On vibration levels taken from real flight logs, the default threshold often fails and has to be raised. See [simreal/README.md](simreal/README.md).
- The raw flight logs (about 820 MB) are not here. The scripts make them again.

## Folders

| Folder | Contents |
|---|---|
| `setup/` | Getting PX4, Gazebo and MuJoCo running |
| `task1/` | Maths, controllers and the MuJoCo tests |
| `task2/` | PX4 module, failure injector, test runner and analysis |
| `simreal/` | Comparison with real flight logs |
| `trackB/` | Sizing a real drone that could hover on three motors |
| `models/` | The Skydio X2 model |

## Other people's work

- **PX4** (BSD 3-Clause, [LICENSE-PX4](LICENSE-PX4)): the patch in `task2/` changes PX4 files, the module follows PX4's `work_item` example, and `task2/models/x500_fdi` is based on PX4's x500 model.
- **Skydio X2 model** (Apache 2.0, [licence](models/skydio_x2/LICENSE)): from MuJoCo Menagerie, in `models/skydio_x2/`.
- **Real flight logs:** five public logs from PX4 Flight Review. They are linked in `simreal/README.md`, not copied here.
- **Three-rotor hover idea:** Mueller and D'Andrea, ICRA 2014. Other papers are listed in `task1/REPORT.md`.

Code and text were written with Claude (Anthropic) as an assistant.

My own code is under the [MIT licence](LICENSE).
