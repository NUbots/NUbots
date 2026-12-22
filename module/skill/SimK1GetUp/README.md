# K1 bracing and get-up

The K1 soccer player uses one walk policy for locomotion, the hand catch and the quiet ground posture. The Director hands the motors to a get-up policy once the IMU indicates that the fall has settled. The walk then resumes the current soccer command. The same providers run on the Booster SDK joint channel in the hardware and simulator roles.

## Competition roles

| Role | Motion and controls |
| --- | --- |
| `k1/robocup` | Hardware match player. Uses CUSTOM-mode walking, an in-walk kick and policy get-up. Starts in firmware PREP. Press the middle button to enable the player after the configured delay (5 s by default). The left button cancels a pending start or pauses an active player. |
| `nusim/robocup` | NUSim match player. The GameController, field player and goalie supply the commands. Walking and recovery use the same policies as the hardware player. Kicks use the simulator kick policy. |
| `robocup` | Hardware match player with the Booster firmware walk, visual kick and get-up. |
| `nusim/bracerecovery` | Measurement role with a continuous 0.35 m/s forward command. |

For the hardware match player, build the Orin target and install it using the repository's normal deployment procedure, including the role configurations and models. Launch `./k1/robocup` from the install root beside `config/`. On an existing installation, merge the new `SimK1GetUp.yaml` limits and gains, install the role-specific configurations and check the model hashes below. The installer’s default config mode skips existing files, including existing ONNX files. The middle-button start requires the walk, face-down and fallback get-up models to load. The operator can leave the player in PREP while the GameController is active.

```sh
./b target orinnx
./b configure --set_roles k1-robocup
./b build k1-robocup
```

For simulated soccer, start NUSim with a K1 on the kidsize field and a GameController on the simulator's DDS/network setup.

```sh
./b target generic
./b configure --set_roles nusim-robocup
./b build nusim-robocup
./b run nusim/robocup
```

## From a fall back to play

The walk runs at 50 Hz with the original 75 observations and 22 actions. Its frozen locomotion backbone supplies the gait. A learned IMU response blends in the arm and leg targets. Projecting body-frame gravity 260 ms forward while tipping brings the hands forward earlier. The catch uses the previous action to limit joint-target changes and blends into the learned floor posture as the torso approaches horizontal. Gaze controls the head.

The planner requires tilt over 0.95 rad, angular speed below 1.6 rad/s and accelerometer magnitude between 7 and 13 m/s² for 120 ms of continuous sensor time. This estimates support using onboard signals. A forward gravity component above 0.44 selects the B-Human face-down policy. Other orientations select the K1 fallback get-up.

The B-Human adapter consumes gyro, gravity, absolute joint positions, joint velocities and the previous policy action in K1 serial order. Its motor conversion accounts for the source and simulated PD gains. The get-up holds the last head target. The legs blend in over 160 ms. The arms hold for 198 ms and then blend over 160 ms. Body target changes are bounded to 16° per 20 ms tick. The simulated hip-pitch lower limit is −3 rad.

The face-down get-up ends after both knees extend below 0.9 rad, absolute roll and pitch fall below 0.436 rad, and angular speed stays below 2 rad/s for 200 ms. The controller resets localisation, clears walk history and blends back to the current walk command over at least 240 ms. It uses measured angles when the last driven position target is over 120 ms old. A timeout (12 s), invalid feedback or an inference failure during settled recovery switches the joints to damping. Operator cancellation or assistance back to quiet standing releases the task. A GameController brief stop suspends get-up until play resumes.

## NUSim measurements

The push fixture applied a horizontal force along the heading for 200 ms, 0.16 m above the torso origin. Each row is an independent run. Hand touch and head contact use a 5 N normal-force threshold. Hand support is the end of 20 consecutive milliseconds with at least 40 N total normal force on the hands. Times start at push onset.

| Walking trial | Hand touch | Hand support | First head contact | Get-up starts | Walk blend ends |
| --- | ---: | ---: | ---: | ---: | ---: |
| Straight, 40 N | — | — | — | — | Stayed upright |
| Straight, 160 N, filmed | 371 ms | 427 ms | 1.469 s | 1.168 s | 3.188 s |
| Straight, 160 N | 371 ms | 408 ms | 1.551 s | 1.236 s | 3.184 s |
| Straight, 160 N | 383 ms | 421 ms | 1.540 s | 1.226 s | 3.132 s |
| Match play, 160 N while turning | 378 ms | 419 ms | 631 ms | 1.280 s | 3.462 s |

All three straight falls recorded zero head force before get-up. Peak head force during those rises reached 3.65–4.79 kN. The previous brace recorded 10.68–12.81 kN before get-up in three straight falls. Measured body-joint acceleration in the catch dropped from 77–86 to 67–77 rad/s² RMS, but the eight arm joints had 15–16 velocity reversals versus 9–14 previously. Acceleration uses second differences of 50 Hz measured angles over the first second or until get-up, whichever comes first. Reversals require a sign change and a velocity change above 1 rad/s.

In the match trial the hands loaded first, but the head still reached **11.74 kN before get-up**. The player recovered and reached 0.33 m/s in the final second. A separate face-up test finished the fallback get-up and resumed walking. With Stop Play asserted, the player delayed its rise until the GameController cleared the stop. In a second Stop Play test the GameController interrupted an active B-Human rise. Walk took over with a zero command. After clearance, the specialist restarted, completed the rise and handed back to a nonzero game command. Match trials used simulated ball and field pose.

An installed-layout build of the hardware role also ran against NUSim over DDS. It stayed in PREP until the middle button, completed a face-down rise, resumed a game-issued command, then returned upright to PREP on the left button. A missing walk model prevented entry into CUSTOM. With a 120 ms test timeout, an active rise switched to damping once and stayed there until cancelled. The generic hardware-role check exercised motion and operator inputs without a physical camera or robot.

The frozen walk and the bracing walk both stayed upright in 224/224 undisturbed mjlab gait trials. Across 128 directional push trials the original walk finished walking in 108 cases and the bracing walk in 94. The earlier brace can cost a recovery step. Physical joint limits, impact loads and acceleration have not been validated on hardware.

[Watch the recoverable push](doc/small-push.mp4) · [Watch the straight walking push and get-up](doc/walking-push-getup.mp4) · [Watch the turning match player recover](doc/match-push-getup.mp4)

## Models

- `k1_walk_settle.onnx` (SHA-256 `a5b4663c7d5a36d1a164723729eb5ba1ecaf2d0d8182e0e5611f651990157453`) is the booster_mjlab walk and brace. Its packaged export matched the graph used in the walking trials on 512 sampled observations.
- `bhuman_forward.onnx` (SHA-256 `2cacf19e5fb96d6bdc68d775c436baa6a6bd909e414e7ff22975201b231baaff`) adapts B-Human's `K1_fast_standup.onnx` (source SHA-256 `7be4ba074a4d7ee55f6f1fa1b6457a0125f33e25f52acb00026baed56ec7d082`). The exporter checked its targets and feedback against the source in 128 cases. [B-Human source policy and motor parameters](https://github.com/bhuman/MachineLearning/tree/c3fed817e6e8fd06418bea824b1f1ab0157379d2/IsaacGymRL/pre-trained/GetUp/Additional%20Policies) · [Upstream notice](doc/B-Human-LICENSE.txt) · [Apache License 2.0](doc/Apache-2.0.txt)
