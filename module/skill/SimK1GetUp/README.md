# K1 forward fall recovery in NUSim

The `nusim/bracerecovery` role runs the original K1 walk, a two-hand forward brace and B-Human's fast get-up. It continuously requests a 0.35 m/s forward walk and gives fall recovery higher priority. This is a simulator test role.

## Run the role

Start NUSim with one K1 on the kidsize field. In the NUbots checkout, configure and run the role using the generic target and the simulator's DDS network.

```sh
./b configure --set_roles nusim-bracerecovery
./b build nusim-bracerecovery
./b run nusim/bracerecovery
```

## Control flow

`FallRecovery` requests `GetUpWhenFallen`. In this role, `GetUpPlanner` can request a forward brace before reaching its usual 0.95 rad fall threshold. It checks the forward component of projected gravity and requires forward pitch rate or a deeply tilted torso. A backward fall takes the usual `SimK1GetUp` path. The hardware `GetUp` provider uses the Booster firmware's fall state and get-up request.

The Director gives the active skill ownership of the serial servo command. The brace starts from the most recent command and holds the head target. Both hands reach forward as the knees flex. The body targets can move by up to 18° per 20 ms during the brace. A tilted torso, angular speed below 1.6 rad/s and acceleration between 7 and 13 m/s² must coincide for 120 ms to enter the get-up. These signals estimate ground support from the IMU. A stumble that returns to stable upright posture can release the get-up task directly.

The B-Human adapter takes body-frame gyro and gravity, absolute joint positions, velocities and its previous clipped action in K1 serial joint order. It returns 22 absolute servo targets and 22 values for the next inference. Its torque conversion accounts for the B-Human motor gains and the walk PD gains. The legs blend over 160 ms. The arms hold their last brace target for 198 ms before blending over 160 ms. The get-up limits body target changes to 16° per 20 ms and allows simulated hip pitch down to −3 rad. After the upright, knee and angular-speed checks hold for 200 ms, Walk restarts its observation history and blends back over at least 240 ms. These target-step bounds do not bound physical acceleration.

The source policy is `K1_fast_standup.onnx` (SHA-256 `7be4ba074a4d7ee55f6f1fa1b6457a0125f33e25f52acb00026baed56ec7d082`). The packaged graph is `bhuman_forward.onnx` (SHA-256 `2cacf19e5fb96d6bdc68d775c436baa6a6bd909e414e7ff22975201b231baaff`). The exporter in booster_mjlab checks both outputs against the source graph and motor conversion. [B-Human fast get-up and motor parameters](https://github.com/bhuman/MachineLearning/tree/c3fed817e6e8fd06418bea824b1f1ab0157379d2/IsaacGymRL/pre-trained/GetUp/Additional%20Policies)

## Integration test

On NUSim revision `37f2b3f`, seven moving forward falls, one face-down placement and one backward fall ended in upright forward walking. One undisturbed walk ran without triggering recovery. Both hands combined exceeded 40 N for 20 ms before the head exceeded 5 N in every moving forward fall. All seven later touched the head. Six first touched during the get-up and one first touched during the brace. In the face-down placement the head touched first. Peak head loads in the seven moving falls ranged from 3.6 to 7.9 kN in this contact model. The measured body-joint acceleration and loaded hip travel still require hardware validation.
