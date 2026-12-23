# Prototype and Test Evidence

The images below are the original team-provided photographs and presentation screenshots. They document stages of the project, not an independent certification or demonstration of stable free flight.

## Glove sensing

| Test | Observation from the supplied presentation | Evidence |
|---|---|---|
| Neutral position | Pitch and roll were reported as 0.0 in the displayed serial output. | [Neutral-position result](images/sensor_neutral_position.png) |
| Forward/backward tilt | Pitch changed sign; displayed examples are approximately +33° to +34° and −31°. | [Pitch-response result](images/sensor_pitch_response.png) |
| Side-to-side tilt | Roll changed sign; displayed examples are approximately −33° and +18°. | [Roll-response result](images/sensor_roll_response.png) |

These are representative displayed readings, not a controlled accuracy or repeatability assessment.

![Wearable glove with IMU, ESP32 and battery pack](images/wearable_glove_prototype.png)

## Simulation

The team reports simulated takeoff, hover and directional movement using ArduPilot SITL and Gazebo. The supplied screenshot documents an Iris simulation model, an urban environment and a camera display.

[Gazebo city simulation screenshot](images/gazebo_city_simulation.png)

## Physical drone

The team reports successful individual motor testing and a response of all four integrated motor outputs to glove movements. The photographs show the assembled quadcopter and electronics. They do not independently establish motor speed, control accuracy or stable flight.

![Drone side view](images/drone_side_view.png)

![Drone top view](images/drone_top_view.png)

[Main drone prototype photograph](images/drone_prototype.png)

[Watch the team-provided motor-test video](videos/motor_test.mp4) (approximately 15 seconds). It is included as supplied, without edits, as historical test documentation rather than an independently verified flight demonstration. Powered bench tests should be performed with propellers removed.
