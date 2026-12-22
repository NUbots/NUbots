# K1 forward fall recovery in NUSim

The `nusim/bracerecovery` role requests a continuous 0.35 m/s forward walk. Its walk policy controls the legs and arms through a stumble, fall and landing. Once the fallen robot settles face down, the Director gives the servos to the B-Human get-up. The same walk policy resumes after the robot stands. [Watch a 160 N walking push through recovery](doc/walking-push-getup.mp4)

## Run the role

Start NUSim with one K1 on the kidsize field. In the NUbots checkout, configure and run the role using the generic target and the simulator's DDS network.

```sh
./b configure --set_roles nusim-bracerecovery
./b build nusim-bracerecovery
./b run nusim/bracerecovery
```

## Control flow

The walk actor uses the original 75 observations and 22 actions. A learned correction responds to the IMU during a fall and slews the body targets toward a resting posture. The original walk backbone is frozen. The head follows its gaze target.

`FallRecovery` keeps `GetUpWhenFallen` active. In this role the planner requires torso tilt over 0.95 rad, angular speed below 1.6 rad/s and an accelerometer magnitude between 7 and 13 m/s² for 120 ms of sensor time. These are an IMU estimate of ground support. Floor contact measurements are used only for evaluation. A forward component of projected gravity over 0.44 selects the B-Human provider path. Other fallen orientations use the existing K1 get-up.

The B-Human adapter takes body-frame gyro and gravity, absolute joint positions, velocities and the previous clipped action in K1 serial joint order. It returns 22 absolute servo targets and 22 feedback values. The motor conversion accounts for the source and simulator PD gains. The get-up holds the last head target. The legs blend from the latest serial target over 160 ms. The arms hold that target for 198 ms before blending over 160 ms. Body targets can change by up to 16° per 20 ms tick. The get-up permits simulated hip pitch down to −3 rad.

After both knees extend below 0.9 rad, roll and pitch fall below 0.436 rad and angular speed falls below 2 rad/s for 200 ms, the walk restarts its observation history and blends from the recovery target over at least 240 ms. Measured joint positions provide the starting targets if the last serial command is over 120 ms old. Target-step limits alone do not establish a hardware acceleration envelope.

## Models

- `k1_walk_settle.onnx` (SHA-256 `75f527ca09c62e3187867bb82529c08e2363167ce141216edd2715a7df8f326c`) is the walk-and-brace export from booster_mjlab.
- `bhuman_forward.onnx` (SHA-256 `2cacf19e5fb96d6bdc68d775c436baa6a6bd909e414e7ff22975201b231baaff`) adapts B-Human's `K1_fast_standup.onnx` (source SHA-256 `7be4ba074a4d7ee55f6f1fa1b6457a0125f33e25f52acb00026baed56ec7d082`). The exporter checked its targets and feedback against the source in 128 cases. [B-Human source policy and motor parameters](https://github.com/bhuman/MachineLearning/tree/c3fed817e6e8fd06418bea824b1f1ab0157379d2/IsaacGymRL/pre-trained/GetUp/Additional%20Policies) · [Upstream notice](doc/B-Human-LICENSE.txt) · [Apache License 2.0](doc/Apache-2.0.txt)

## Walking push trials

A single K1 walked at 0.24–0.25 m/s before each push. An instrumented NUSim at `37f2b3f` applied a horizontal force along the heading at push onset, 0.16 m above the torso origin, for 200 ms. The push preserved the gait, pose and velocity. Each row is a fresh run. Times below are relative to push onset.

| Push | First hand touch | Sustained hand support | First head contact | B-Human starts | Walk blend ends | Final forward speed |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 40 N | — | — | — | — | — | 0.27 m/s |
| 160 N, filmed | 433 ms | 606 ms | 563 ms | 0.81 s | 2.66 s | 0.22 m/s |
| 160 N | 444 ms | 495 ms | 576 ms | 1.62 s | 3.58 s | 0.27 m/s |
| 160 N | 450 ms | 484 ms | 579 ms | 1.70 s | 3.67 s | 0.24 m/s |

The 40 N push stayed on the feet. Each 160 N push produced one face-down get-up and ended in upright walking. A touch means over 5 N of summed floor-normal force on the relevant body parts. Sustained support marks the end of 20 consecutive milliseconds of at least 40 N on the hands. All three falls involved head impact before the get-up. Peak simulated head force before takeover was 10.7–12.8 kN, compared with 2.1–2.4 kN after takeover. Physical acceleration and impact limits still need hardware validation.
