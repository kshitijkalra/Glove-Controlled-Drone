# Glove-Controlled Drone

A gesture-controlled quadcopter project. The system translates wrist pitch and roll into drone motion using an IMU-equipped glove, wireless communication, flight simulation, and an ESP32-based physical quadcopter prototype.

![Physical glove-controlled quadcopter prototype](docs/images/drone_prototype.png)

*Physical quadcopter prototype with the ESP32-C3 and motor-driver assembly; this photograph documents the hardware, not a powered flight test.*

## Project status

| Milestone | Status |
|---|---|
| Glove orientation sensing and calibration | Implemented |
| Wireless gesture transmission to a simulated drone | Demonstrated |
| ArduPilot SITL and Gazebo gesture-controlled flight | Demonstrated by the team |
| ESP-NOW communication between glove and physical drone | Demonstrated by the team |
| Four individual motors responding to motor-test firmware | Passed, as reported by the team |
| Integrated motor response to hand gestures | Passed, as reported by the team |
| Stable, sustained untethered flight of the physical quadcopter | Not yet documented |

The hardware prototype has progressed beyond a standalone motor test: all four motors have operated on the integrated drone, and the motor response changes with glove gestures. This validates the gesture-to-motor control chain on physical hardware. It does not establish altitude hold or stable free flight.

## System architecture

```mermaid
flowchart TD
    A[Hand motion] --> B[Glove MPU6050]
    B --> C[ESP32: calibration, complementary filter, gesture commands]
    C -->|Wi-Fi UDP| D[Laptop: Python / MAVLink]
    D --> E[ArduPilot SITL + Gazebo]
    C -->|ESP-NOW| F[Physical drone: ESP32-C3]
    G[Drone MPU6050] --> F
    F --> H[Attitude estimation + PD controller + motor mixer]
    H --> I[DRV8833 driver channels]
    I --> J[Four coreless motors]
```

### Simulation

The ESP32 estimates hand orientation from accelerometer and gyroscope measurements, applies calibration and filtering, and publishes pitch, roll and a button-press counter over UDP. The laptop-side Python/MAVLink bridge (`mavlink_controller.py`) listens on UDP port 3333, converts gesture commands into body-frame simulated velocity commands, and connects to ArduPilot SITL over local TCP. It handles button-triggered simulated takeoff/landing states, gesture scaling, and a communication timeout.

The team has tested simulated takeoff, hover and directional movement. A procedurally generated city world provides an environment for simulation. Both city worlds, the procedural city generator, the simulation parameter file, and the original laptop-side bridge are included.

![Quadcopter simulation in a procedurally generated Gazebo city world](docs/images/gazebo_city_simulation.png)

### Physical prototype

The glove sends its motion commands directly to an ESP32-C3 on the drone using ESP-NOW. The receiving firmware reads a second MPU6050, estimates attitude, computes pitch and roll corrections using a proportional-derivative controller, mixes four independent PWM motor outputs, and includes takeoff/landing state logic.

The physical controller implements communication-timeout and tilt-cutoff logic. These are intended safeguards, not certified or fully validated flight safety features. The hardware test demonstrated motor response, rather than independently verified flight stability.

![Annotated ESP32 and MPU6050 glove circuit](docs/images/glove_circuit_annotated.png)

[Wearable glove prototype](docs/images/wearable_glove_prototype.png) · [Drone side view](docs/images/drone_side_view.png) · [Drone top view](docs/images/drone_top_view.png)

## Hardware and software

| Component | Role |
|---|---|
| ESP32 Dev Module | Glove transmitter |
| ESP32-C3 SuperMini | Physical drone controller |
| MPU6050 IMUs | Glove orientation and drone attitude sensing |
| Push buttons | Calibration and takeoff/landing commands |
| DRV8833 motor drivers | Motor actuation |
| Four 8520 coreless motors | Quadcopter propulsion |
| 1S battery | Prototype power source |
| Arduino IDE / ESP32 Arduino core | Firmware development |
| Python, pymavlink | Laptop simulation interface |
| ArduPilot SITL, Gazebo | Software-in-the-loop validation |

For component models and quantities for both prototype modules, see the [Bill of Materials](docs/bill_of_materials.md).

## Test evidence

The glove prototype produced near-zero pitch and roll in its neutral position, positive and negative pitch during forward/backward tilts, and opposite-sign roll during side-to-side tilts. The team also reports successful four-motor bench testing and integrated motor response to hand gestures. See [test evidence and photographs](docs/test_evidence.md) and [watch the original motor-test video](docs/videos/motor_test.mp4) (approximately 15 seconds). Stable untethered physical flight is not claimed.

## Repository structure

```text
simulation/
  glove_firmware/glove_udp_transmitter/glove_udp_transmitter.ino
  bridge/mavlink_controller.py
  bridge/requirements.txt
  gazebo/city.sdf
  gazebo/city_fast6.sdf
  gazebo/sitl_parameters.parm
  gazebo/make_city.py
physical_drone/
  glove_espnow_transmitter/glove_espnow_transmitter.ino
  drone_flight_controller/drone_flight_controller.ino
testing/
  mac_address_reader/mac_address_reader.ino
  motor_test/motor_test.ino
docs/
  bill_of_materials.md
  test_evidence.md
  images/
  videos/motor_test.mp4
README.md
.gitignore
```

Each Arduino sketch is in its own directory with a matching name. Open sketches individually rather than combining them into one sketch.

## How to Run the Simulation

### Prerequisites

- Ubuntu or WSL2
- ArduPilot SITL
- Gazebo and the [ArduPilot Gazebo plugin](https://github.com/ArduPilot/ardupilot_gazebo), built in `~/ardupilot_gazebo`
- Python 3
- ESP32 glove controller

### 1. Set Up the Glove

| Connection | ESP32 Pin |
|---|---|
| MPU6050 SDA | GPIO 21 |
| MPU6050 SCL | GPIO 22 |
| Calibration button | GPIO 4 |
| Takeoff/landing button | GPIO 18 |

Both buttons connect to GND using internal pull-ups.

In `glove_udp_transmitter.ino`, configure your Wi-Fi name, password and laptop IP address locally, then upload the firmware. The glove and laptop must be on the same network. Communication uses UDP port 3333.

Do not upload your personal Wi-Fi credentials to GitHub.

**WSL2 with mirrored networking (Windows 11 22H2 or later):**

Add this to `%UserProfile%\.wslconfig`:

```ini
[wsl2]
networkingMode=mirrored
```

Restart WSL from PowerShell:

```powershell
wsl --shutdown
```

Use your Windows Wi-Fi IP address as the laptop IP. If inbound UDP traffic is blocked, the following optional firewall rule can be used in administrator PowerShell on a trusted network. Replace the placeholder with your ESP32's local IP address.

```powershell
New-NetFirewallHyperVRule -Name GloveUDP -DisplayName "Glove UDP" -Direction Inbound -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -Protocol UDP -LocalPorts 3333 -RemoteAddresses "YOUR_ESP32_IP" -Action Allow
```

### 2. Start Gazebo

From the repository folder:

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
export GZ_SIM_RESOURCE_PATH=$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds:$GZ_SIM_RESOURCE_PATH

gz sim -v4 -r simulation/gazebo/city_fast6.sdf
```

### 3. Start ArduPilot SITL

In a second terminal, from the repository folder:

```bash
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --add-param-file="$PWD/simulation/gazebo/sitl_parameters.parm"
```

### 4. Start the Python Controller

In a third terminal, from the repository folder:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r simulation/bridge/requirements.txt
python3 simulation/bridge/mavlink_controller.py
```

The controller connects to `tcp:127.0.0.1:5762`. Change `CONNECT` if your SITL uses a different endpoint.

### 5. Fly the Simulated Drone

- Keep the glove flat and still during startup calibration.
- Use the calibration button to recalibrate if needed.
- Wait for GPS and EKF initialization to complete.
- Press the takeoff button.
- Tilt the glove to move the simulated drone.
- Press the takeoff/landing button again to land.

### Important Notes

- These settings are for simulation only. Never load the SITL parameter file onto a physical drone.
- Model paths and network settings may differ between systems.
- These steps have not yet been independently tested from a fresh clone.
## Configuration and reproducibility

- In the simulation glove sketch, the Wi-Fi SSID, password and laptop IP are placeholders. Restore your own values locally, not in a public commit.
- In the ESP-NOW glove sender, the receiver MAC is a placeholder. The MAC identification sketch is included for local configuration.
- One physical controller is retained: the original receiver variant, renamed `drone_flight_controller.ino`. The redundant alternate controller was removed from this package; the source variants differed only in hover throttle (0.40 versus 0.55). The retained receiver configuration is unchanged apart from its requested motor-enable setting. It is not a certified flight-ready controller.
- The working motor-test sketch (`motor_test.ino`) retains the original automatic motor sequence and timing. Its configured test duty is 100%, not the 30% previously stated in a comment. An output-enable switch now supports a zero-PWM dry run. This automatically repeating test is not a flight controller; do not run powered tests with propellers fitted.
- The two supplied city worlds have neutral placeholder geographic coordinates and elevation for public sharing. The original simulator configuration remains on the team's local machine.
- The optimized world references the `iris_with_ardupilot` model; the original city world references `iris_with_gimbal`. The included generator expects the ArduPilot Gazebo repository in the user's home directory.
- The included `sitl_parameters.parm` is the project's original **SITL-only** parameter file. It disables battery failsafe actions and automatic disarming; never load this simulation configuration onto physical flight hardware.
- The original `mavlink_controller.py` bridge and a minimal dependency list are provided. Its UDP port, pitch/roll/counter message format, dead zone and maximum tilt match the simulation glove firmware. The Python bridge uses a local SITL connection and contains simulation-specific forced-disarm logic; it is for simulation only, not a physical-aircraft controller. The complete public configuration has not been independently run, and the exact installed pymavlink version was not supplied.
- The receiver firmware sketches were supplied by the project team. This publication package preserves their logic and has not been independently compiled, flown or safety-certified.

## Motor output and safe bench testing

**The drone flight controller has motor outputs disabled by default (`ENABLE_MOTORS false`) for safe dry-run testing.
The standalone motor-test firmware has motor outputs enabled by default (`ENABLE_MOTORS true`). Remove all propellers before running any powered motor test.

| Setting | Behavior |
|---|---|
| `true` | Enables physical PWM motor output. Remove all propellers before bench testing. |
| `false` | Dry run: motor output stays at zero while the program continues to report test or computed control values over serial. |

Before flashing or conducting a dry run with propellers fitted, set the flag to `false` **and disconnect motor power**. Prefer removing the propellers altogether. Never rely on a software flag alone to make propeller-on testing safe. The motor-test sketch starts running automatically after its startup delay when enabled. The project has not demonstrated independently verified stable free flight.

## Next steps

Document the physical tests with photographs/videos, verify controller behavior and safety under controlled test conditions, and validate the public simulation configuration. Record test results before claiming stable physical flight.

## Credits and dependencies

Developed as a team project at RV College of Engineering. Add teammate names with their consent. The simulation environment is based on the open-source [ArduPilot Gazebo integration](https://github.com/ArduPilot/ardupilot_gazebo), with a modified city world generated from its runway world. Review and preserve the applicable upstream license and attribution before public distribution. Third-party software and models retain their respective licenses.
