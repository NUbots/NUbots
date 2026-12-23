---
name: nubots-perception
description: Diagnose NUbots vision, localisation and tracking errors across camera, robot, world and field frames. Use for stale detections, projection, timing, ball search or NUSim ground-truth comparisons.
---

# Perception and localisation

Start with the consumer's decision. Pick one frame and trace the data back to acquisition. Record the role,
input source, units, coordinate frame, timestamp origin and invalid-data behaviour at each step.
See [NUbook mathematics](https://nubook.nubots.net/system/foundations/mathematics/) for notation.

## Worked trace for a delayed ball

1. [Image](../../../shared/message/input/Image.proto) carries a timestamp and camera transform.
   [NUSimCamera](../../../module/input/NUSimCamera/src/NUSimCamera.cpp) pairs the image with a nearby buffered
   sensor pose. Check [capture time and fallback](../../../module/input/NUSimCamera/tests/TestCaptureTime.cpp).
2. [Yolo](../../../module/vision/Yolo/src/Yolo.cpp) propagates the image timestamp and `Hcw` to
   [vision detections](../../../shared/message/vision/Ball.proto). Check projection at ball-centre height.
   Count frames, frames with detections and accepted updates separately.
3. [BallLocalisation](../../../module/localisation/BallLocalisation/src/BallLocalisation.cpp) transforms
   `rBCc` into world coordinates with `Hcw.inverse()`. Inspect how the winning observation is selected.
   The local update stores processing time in `last_time_update` and copies it to
   [Ball.time_of_measurement](../../../shared/message/localisation/Ball.proto). A teammate estimate can have
   a recent timestamp and zero confidence. Track source and age separately.
4. [StrategiseLook](../../../module/strategy/StrategiseLook/src/StrategiseLook.cpp) checks freshness when it
   runs. Trace task reissues and the next time it releases `Look`. Compare capture, detection, filter update,
   task decision and actuator times on a common clock before changing a timeout.

## Check geometry and isolate the fault

- `Hcw` maps world to camera. `Hfw * rBWw` gives the field position. For robot or torso coordinates,
  check `Hrw` and `Htw` in [Sensors](../../../shared/message/input/Sensors.proto). Use the full transform
  for a point and only its rotation for a direction in the same instant. Keep field and odometry origins distinct.
- Check a known centred target, then a lateral target and a rotating head. Compare range and bearing at the
  measurement time. Compare prediction error separately at the time of the decision.
- In [NUSim](../../../roles/nusim/robocup.role), verify which publishers are active and inspect
  [GroundTruthMode](../../../module/input/NUSimGroundTruth/src/NUSimGroundTruth.cpp). Keep scoring truth separate
  from estimator inputs. Replay the same timestamps with a detection gap and a reacquisition. Check both the
  estimate and the resulting action.
