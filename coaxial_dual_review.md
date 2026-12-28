# Coaxial helicopter with two swash plates: layout and review

Branch `ed/coax` adds `CA_AIRFRAME` 17, a coaxial helicopter with collective and cyclic pitch on both rotors.
This document describes the code, lists the review findings, and records what was checked.

The kinematics, the control signs, and the trim indexing are correct.
Findings 1, 2, 3, 4, 6, and 7 are fixed on this branch. Set a pitch curve for the vehicle (finding 11) before the first flight.

- Reviewed commit: `f2b9d17b8d`, compared with `main` at `fc6bdd504f`.
- The branch was then merged with `main` at `24e09cf8a2`. See [Merge with main](#merge-with-main).
- Size: 12 files and 1328 added lines, from `git diff --shortstat main...HEAD`.
- Line numbers refer to the branch with the merge and the fixes listed in [Changes](#changes).

## Layout

| File | Purpose |
| --- | --- |
| `SwashPlateKinematics.{hpp,cpp}` | Inverse kinematics of one servo leg. Converts plate tilt and height to a servo horn angle. |
| `ActuatorEffectivenessHelicopterCoaxialDual.{hpp,cpp}` | Converts torque and thrust setpoints to two motor and six servo outputs. Reports saturation. |
| `SwashPlateKinematicsTest.cpp` | 9 unit tests. |
| `ActuatorEffectivenessHelicopterCoaxialDualTest.cpp` | 15 functional tests that use the parameter system. |
| `VehicleActuatorEffectiveness/CMakeLists.txt` | Adds the sources and the tests. |
| `ControlAllocator.{hpp,cpp}` | Adds `HELICOPTER_COAXIAL_DUAL = 17` and creates the new class. |
| `module.yaml` | Adds the parameters and the QGroundControl actuator layout. |
| `airframes/16002_helicopter_coaxial_dual` | Airframe defaults. |
| `airframes/CMakeLists.txt` | Adds the airframe to the build. |
| `controlAllocatorCheck.{hpp,cpp}` | Prevents arming while the allocator reports an invalid configuration. |
| `controlAllocatorChecksTest.cpp` | 1 functional test of that check. |

The first four rows are in `src/modules/control_allocator/VehicleActuatorEffectiveness/`.
`ControlAllocator` and `module.yaml` are in `src/modules/control_allocator/`.
The airframe files are in `ROMFS/px4fmu_common/init.d/airframes/`.
The last two rows are in `src/modules/commander/HealthAndArmingChecks/`. The check itself is in the `checks/` folder.

### Allocation

`ControlAllocator` calls `updateSetpoint()` for every torque setpoint and then clips the result to the actuator limits.
The effectiveness matrix is zero because the allocation is not linear.

	thrust   = -THRUST_Z
	throttle = CA_HELI_THR_C(thrust) * spool-up progress, which is 0 while disarmed
	yaw      = yaw command, limited to ±CA_HELI_YAW_MAX * throttle
	motor 0  = throttle - yaw
	motor 1  = throttle + yaw
	height   = CA_HELI_PITCH_C(thrust) * CA_SP_IK_HMAX
	roll and pitch commands, scaled down together if their vector is longer than 1
	tilt     = (pitch * cos(servo angle) - roll * sin(servo angle)) * CA_SP_IK_TMAX
	servo    = servoAngle(tilt, height) / CA_SP_IK_SMAX + trim

Both plates get the same collective and cyclic command, and both use the same linkage lengths.

### Actuator order

Rotation directions are seen from above.

| Actuator | Output function | Parameters |
| --- | --- | --- |
| 0, clockwise rotor motor | 101 | |
| 1, counter-clockwise rotor motor | 102 | |
| 2 to 4, clockwise rotor servos | 201 to 203 | `CA_SP0_ANG0..2`, `CA_SV_CS0..2_TRIM` |
| 5 to 7, counter-clockwise rotor servos | 204 to 206 | `CA_SP1_ANG0..2`, `CA_SV_CS3..5_TRIM` |

### New parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `CA_SP1_ANG0..2` | 0, 120, 240 deg | Servo positions on the second plate, clockwise from the front |
| `CA_HELI_YAW_MAX` | 0.4 | Largest change of a motor output by yaw, as a fraction of the throttle |
| `CA_SP_IK_LA` | 20 mm | Mast axis to servo shaft |
| `CA_SP_IK_LB` | 30 mm | Plate centre to ball joint |
| `CA_SP_IK_LC` | 16 mm | Servo horn length |
| `CA_SP_IK_LD` | 33 mm | Push rod length |
| `CA_SP_IK_HMAX` | 6 mm | Plate travel for a collective command of 1 |
| `CA_SP_IK_TMAX` | 10 deg | Plate tilt for a cyclic command of 1, and the largest tilt in any direction |
| `CA_SP_IK_SMAX` | 60 deg | Servo horn rotation at a servo output of 1 |

A linkage is valid when all lengths are positive and `LD > |LA + LC - LB|`.

## Findings

The evidence column uses three words:

- Reproduced: a program that runs the compiled class shows the result.
- Traced: the code path was read from input to output.
- Predicted: the software behaviour is known, but the effect on a vehicle was not tested.

"New" means that this branch adds the problem.
"Copied" means that an existing helicopter class has the same code.

| No. | Severity | Finding | Origin | Evidence | Status |
| --- | --- | --- | --- | --- | --- |
| 1 | High | An invalid linkage does not block arming | New | Reproduced | Fixed |
| 2 | High | Yaw can command one rotor to zero speed | Copied | Reproduced, effect predicted | Fixed |
| 3 | High | The generic airframe contains a Pixhawk 6X output map | New | Traced | Fixed |
| 4 | Medium | Cyclic is not limited to `CA_SP_IK_TMAX` | New | Reproduced | Fixed |
| 5 | Medium | The configured travel is not checked against the linkage | New | Reproduced | Open |
| 6 | Medium | Yaw ignores the spool-up ramp | Copied | Reproduced | Fixed |
| 7 | Medium | The motor setpoint is 0.7 while disarmed | Copied | Reproduced, race predicted | Fixed |
| 8 | Medium | Saturation in both directions is reported as positive | Copied | Reproduced | Open |
| 9 | Medium | Spool-up restarts or changes in flight | Copied | Traced | Open |
| 10 | Medium | The motor engage switch has no effect | Copied | Traced | Open |
| 11 | Medium | The default pitch curve uses 45% of `CA_SP_IK_HMAX` | New | Reproduced | Open |
| 12 | Medium | The user docs and the airframe image are missing | New | Traced | Partly fixed |
| 13 | Medium | The tests missed 6 of 15 deliberate faults | New | Reproduced | Partly fixed |
| 14 to 25 | Low | See [low severity findings](#low-severity-findings) | Mixed | Mixed | Open |

### 1. An invalid linkage does not block arming

`ActuatorEffectivenessHelicopterCoaxialDual.cpp:101`

In the reviewed commit, `CA_SP_IK_LD` set to 5 at boot left all six servos at their trim for every command.
Both motors still ran at 0.7, so the vehicle had no collective and no cyclic control.
The only report was a `PX4_ERR` on the console.

The fault could stay hidden until a reboot.
If the lengths became invalid at runtime, the class kept the old linkage and a bench test still passed.
The next boot had no old linkage to keep.

Fixed:

- The class reports an invalid linkage through `configurationValid()`. `ControlAllocator` publishes it as `configuration_invalid` in `control_allocator_status`.
- `ControlAllocatorChecks` in Commander prevents arming in all modes while that field is set, and sends the event "Invalid actuator geometry configuration".
- If there has never been a valid linkage, the motor setpoints are NAN, which stops the motors. This also covers a forced arm, which skips the arming checks.

If a parameter change in flight makes the linkage invalid, the last valid one stays in use and the motors keep running.
`HMAX`, `TMAX`, and `SMAX` still apply immediately in that state.

### 2. Yaw can command one rotor to zero speed

`ActuatorEffectivenessHelicopterCoaxialDual.cpp:152`

In the reviewed commit, yaw was subtracted from one motor and added to the other without a limit.
The airframe throttle of 0.7 leaves 0.3 of headroom above and 0.7 below.
Above a yaw command of 0.3 the fast rotor clipped while the slow rotor continued to slow down.

The airframe also kept the multicopter yaw gains.
With `MC_YAWRATE_P` at 0.2, a full yaw stick step in Stabilized mode asks for 150 deg/s and produces a yaw command of 0.52.
The motor setpoints were then 0.18 and 1.22 before clipping and before the 2 Hz yaw filter.

Prediction: the slow rotor loses lift and cyclic authority while it still receives full blade pitch.
Its blades can cone or flap towards the other rotor.

Fixed:

- Yaw is limited to `CA_HELI_YAW_MAX` times the throttle, and the class reports yaw saturation at that limit. With the default of 0.4 and the airframe throttle of 0.7, the motor setpoints stay between 0.42 and 0.98.
- The airframe sets `MC_YAWRATE_P` to 0.1 and `MC_YAWRATE_I` to 0.05. The same stick step now produces a yaw command of 0.26, which is below the limit of 0.28.

The limit is a fraction of the throttle and not of the headroom above it.
A limit based on the headroom gives no yaw control at all when the throttle curve is 1, which is the parameter default.

The default of 0.4 and the two gains come from calculation. Check them on the vehicle.
`ActuatorEffectivenessHelicopterCoaxial` has the same unlimited yaw and was not changed.

### 3. The generic airframe contains a Pixhawk 6X output map

`16002_helicopter_coaxial_dual`

In the reviewed commit, this was the only airframe named "Generic" that set output functions and protocols.
The file excludes only `px4_fmu-v2` and `bitcraze_crazyflie`, so users could select it on boards with other timer groups.

| Board | Result |
| --- | --- |
| `px4_fmu-v6x` | The map is correct |
| `px4_fmu-v5` | The timer of AUX5 and AUX6 has no DMA, so neither motor gets a signal |
| `px4_fmu-v6xrt` | Each output has its own timer. Servo 2 gets DShot and the motors get PWM |
| `cubepilot_cubeorange` | AUX7 and AUX8 do not exist, so the second plate has one of its three servos |
| Boards without an IO processor | The outputs are named `PWM_MAIN`, so nothing is mapped |

More boards are affected. The table shows the ones that were checked twice, plus the group without IO.

A second risk applied to a vehicle that was already wired.
After the user selected this airframe, AUX1 to AUX4, AUX7, and AUX8 output 1520 us while disarmed.
A PWM ESC on one of those pins received about half throttle.

Fixed: the airframe no longer sets any `PWM_*` parameter, like `16001_helicopter`.
`docs/en/config_heli/index.md` describes the wiring, the timer group rule, and the servo centre, with the Pixhawk 6X map as an example.

**A vehicle that already uses this airframe loses its output assignment with this change.**
PX4 does not save parameters that are equal to an airframe default.
Assign the outputs again before you power the motors.

### 4. Cyclic is not limited to `CA_SP_IK_TMAX`

`ActuatorEffectivenessHelicopterCoaxialDual.cpp:179`

`MulticopterRateControl` does not limit torque setpoints to 1 unless `MC_BAT_SCALE_EN` is set.
In the other helicopter classes the servo limit of 1 also limits the plate.
Here a servo output of 1 is 60 degrees of horn rotation, which is far beyond the intended tilt.
The table shows the reviewed commit:

| Command | Plate tilt with `TMAX` = 10 deg | Largest servo output | Saturation reported |
| --- | --- | --- | --- |
| Pitch 1 | 10 deg | 0.38 | No |
| Roll 1 and pitch 1 | 14 deg | below 1 | No |
| Pitch 2 | 20 deg | 0.73 | No |
| Roll 2 and pitch 2 | 28 deg | 0.91 | No |

The initial airframe gains do not reach these commands. Tuned gains or offboard torque setpoints can.
Prediction: the plate binds on the mast, or the rate integrator winds up because no limit is reported.

Fixed: if the vector of the roll and pitch commands is longer than 1, both are scaled down together.
The tilt keeps its direction and stops at `CA_SP_IK_TMAX`, so every command in the table now gives 10 degrees.
The class reports saturation for each axis in the direction of its command. The rate controller then stops integrating in that direction.

The limit applies to the combined command and not to each axis.
Full roll together with full pitch gives 71% of each, where the reviewed commit gave 100% of each.
A limit per axis would still allow 14 degrees.

### 5. The configured travel is not checked against the linkage

`ActuatorEffectivenessHelicopterCoaxialDual.cpp:107`

`module.yaml` accepts `CA_SP_IK_HMAX` up to 1000 mm and `CA_SP_IK_TMAX` up to 45 degrees.
The class does not check that the linkage can reach those positions.
With `HMAX` at 100 and half thrust, all six servos are beyond their upper limit. After clipping, a pitch command has no effect.

The defaults are close to the limit.
With the default lengths, a `TMAX` of 10, and a pitch curve that spans -1 to 1, a servo passes 60 degrees at an `HMAX` of 6.25 mm.
The position becomes unreachable at 8.6 mm.

Fix: evaluate the limits of the command range in `updateParams()`. Report a failure through `configurationValid()`, which already prevents arming.

### 6. Yaw ignores the spool-up ramp

`ActuatorEffectivenessHelicopterCoaxialDual.cpp:152`

In the reviewed commit, spool-up scaled the throttle but not the yaw term.
Directly after arming, a yaw command of 0.1 gave motor setpoints of -0.1 and 0.1.
The worst case was Acro mode with the stick arming gesture, because the pilot holds full yaw while the vehicle arms.

Fixed by the yaw limit in finding 2. The limit scales with the throttle, so it follows the ramp from 0.

### 7. The motor setpoint is 0.7 while disarmed

`ActuatorEffectivenessHelicopterCoaxialDual.cpp:222`

In the reviewed commit, `throttleSpoolupProgress()` returned 1 while disarmed, so the published motor setpoint was the full throttle curve.
This had two effects at arming:

- With a motor slew rate set in `CA_R0_SLEW` or `CA_R1_SLEW`, the slew limit started from the disarmed setpoint. The motors started at about 0.7 and slowed down to the ramp, on every arming.
- `Commander` publishes `actuator_armed` before `vehicle_status`, and the output drivers use the last motor setpoint as soon as they are armed. One setpoint of 0.7 could reach the ESCs. DShot has no arming ramp in PX4. PWM outputs have a 500 ms ramp.

Fixed: the function returns 0 while disarmed, which is also where the ramp starts.
The swash plate servos still follow the commands while disarmed.
A combustion engine that was started with an AUX switch uses the setpoint of motor 0 as its throttle, also while disarmed. It now gets 0 there, before arming and after a disarm in flight.

Both versions were armed 10 times in the SIH simulator with a throttle curve of 0.7, with and without a slew rate of 2 s:

| Case | Setpoint before arming | First motor outputs after arming |
| --- | --- | --- |
| Reviewed behaviour, no slew rate | 0.70 to 0.88 | Below 0.01 |
| Reviewed behaviour, slew rate | 0.70 to 0.98 | 0.70 to 0.98, then slowly down |
| Fixed, no slew rate | 0 | Below 0.01 |
| Fixed, slew rate | 0 | Below 0.01 |

The single wrong setpoint without a slew rate did not reach an output in these 10 runs, so that effect remains a prediction.
The simulator models a quadrotor, which tips over with this allocation. A failsafe disarmed most runs within a few milliseconds, so the table covers the start of the ramp and not all of it.

Two cases can still give a motor setpoint above the ramp. Both come from code that all vehicle types share, which was not changed:

- With a motor slew rate, the setpoint needs time to fall to 0 after a disarm. A re-arm within 0.7 times the slew rate starts from the remaining value. `ControlAllocation.cpp:143`
- In offboard control with direct torque setpoints, no allocation runs if the torque setpoints stop at the disarm. The old setpoint stays in use until the first new torque setpoint. `ControlAllocator.cpp:416`

A fix for both is to skip the slew limit for motors while disarmed, and to allocate once when the arming state changes.

### 8. Saturation in both directions is reported as positive

`ActuatorEffectivenessHelicopterCoaxialDual.cpp:202`

Collective alone can saturate all servos. This sets both the positive and the negative flag for roll and for pitch.
`unallocated_torque` has one sign per axis, and `getUnallocatedControl()` tests the positive flag first.
The rate controller then stops only positive integration, so its integrators can drift negative.
In an open-loop test with zero-mean noise, both integrators reached their limit of -0.3 within 40 s.

The airframe defaults do not saturate the servos. A smaller `SMAX` or a larger pitch curve can.

Fix: limit collective so that cyclic always has servo travel left. The message cannot express both directions.

### 9. Spool-up restarts or changes in flight

`ActuatorEffectivenessHelicopterCoaxialDual.cpp:213`

- A disarm and re-arm in the air restarts the ramp from 0. The rotors need `COM_SPOOLUP_TIME` to recover, which the airframe sets to 10 s.
- An increase of `COM_SPOOLUP_TIME` in flight lowers the rotor speed. A change from 10 s to 30 s, 15 s after arming, halves both motor setpoints.
- A kill switch release before the automatic disarm does the opposite. The motors go from stopped to 0.7 without a ramp.

Commit `3160543cd1` fixed the second case for `mc_att_control` by latching the spool-up state until disarm.

Fix: latch the completed state here too. Decide separately what an in-air re-arm should do.

### 10. The motor engage switch has no effect

`RC_MAP_ENG_MOT` is described as the main motor switch for helicopters.
Only `ActuatorEffectivenessHelicopter` reads it. A pilot who uses it to hold the motors gets both rotors at arming.

Fix: support the switch, or state in the parameter description which types support it.

### 11. The default pitch curve uses 45% of `CA_SP_IK_HMAX`

`module.yaml:608`

`CA_HELI_PITCH_C0..4` runs from -0.05 to 0.45, which was chosen as a share of servo range.
It now multiplies `HMAX`. Full thrust moves the plate 2.7 mm, and the servo pulse changes from 1511 us to 1600 us.
The label "Swash plate travel at full collective pitch" suggests 6 mm.

Prediction: the vehicle does not lift off with the default values.

Fix: set a pitch curve in the airframe that matches the intended blade angles.

### 12. The user docs and the airframe image are missing

- `docs/en/frames_helicopter/index.md` says that PX4 does not support coaxial helicopters.
- `docs/en/config_heli/index.md` lists only single-rotor types and explains none of the linkage parameters.
- `docs/en/releases/main.md` has no entry.
- `Tools/px4airframes/srcparser.py` refers to `HelicopterCoaxial.svg`. That file is not in `docs/assets/airframes/types/`, so the generated airframe reference has a broken image.

Only the output wiring was added, in `docs/en/config_heli/index.md`. The four points above are still open.

### 13. The tests missed 6 of 15 deliberate faults

The functional tests were run against 15 modified copies of the class. In the reviewed commit, six faults passed all tests.
The new tests catch three of them. These three still pass all tests:

- The roll flags are swapped at the upper servo limit.
- The roll flags are swapped at the lower servo limit.
- Saturation is checked only on the first plate.

23 more faults in the code of the fixes and in the spool-up ramp, such as a missing yaw or tilt limit or motors that run without a linkage, are all caught.
No test uses a second valid linkage.

### Low severity findings

| No. | Location | Finding |
| --- | --- | --- |
| 14 | `SwashPlateKinematics.cpp:78` | The angle is not wrapped to ±180 degrees. With lengths 75.75, 71.9, 80.51, and 84.46, a tilt of -3.35 degrees gives -352.2 degrees and `reachable` is true. The default linkage is not affected. |
| 15 | `SwashPlateKinematics.cpp:75` | If `LA` is larger than `LB`, the servo moves back up when the command goes further below the reach limit. |
| 16 | `ActuatorEffectivenessHelicopterCoaxialDual.cpp:240` | The coefficient is compared with exactly 0. `sinf` of 180 degrees is -8.7e-8, so a servo at 180 degrees that saturates in pitch also reports roll. Phase lag can create such angles. |
| 17 | `ActuatorEffectivenessHelicopterCoaxialDual.hpp:170` | `_saturation_flags` has no initial value. The allocator can publish it before the first torque setpoint. |
| 18 | `ActuatorEffectivenessHelicopterCoaxialDual.cpp:285` | `thrust_pos` and `thrust_neg` are never set. Do not set them to report saturation. The hover thrust estimator subtracts the reported value as a real thrust. |
| 19 | `ActuatorEffectivenessHelicopterCoaxialDual.cpp:147` | A NAN thrust setpoint stops a multicopter. Here it becomes 0 and the motors stay at 0.7. |
| 20 | `module.yaml:468` | If the user sets `CA_AIRFRAME` to 17 without the airframe file, the first plate uses 0, 140, and 220 degrees and the second uses 0, 120, and 240. The throttle curve is 1, so yaw can only slow one rotor down. |
| 21 | `module.yaml:507` | The four lengths allow 0, which is always invalid. The servo angles do not allow negative values, so a negative phase lag must be entered as 360 minus the lag. |
| 22 | `module.yaml:1501` | The linkage parameters apply to both plates but appear under the counter-clockwise rotor. |
| 23 | `module.yaml:325` | The trim description recommends `PWM_*_CENT` for PWM servos. That setting gives each direction a different gain, which the kinematics does not model. Use `CA_SV_CS*_TRIM` for this type. |
| 24 | `ControlAllocator.cpp:281` | If `CA_AIRFRAME` has a value at boot that the board does not support, no allocator runs and no status is published. The arming check from finding 1 then sees nothing. The vehicle can arm, but no motor or servo moves. The only hint is an error on the console. After the merge, 16 is such a value on flight controllers. If the value changes while PX4 runs, the old allocator stays in use until the next boot, so a test directly after the change does not show the problem. |
| 25 | `RotorAngularMomentum.cpp:62` | The new gyroscopic compensation on `main` takes the direction of each rotor from `CA_ROTOR0_KM` and `CA_ROTOR1_KM`. The airframe does not set them, so both rotors count as counter-clockwise. This has no effect by default. Only the SITL board enables the feature, and `MC_PRECESS_GAIN` is 0. |

Two maintenance points have no runtime effect:

- About half of the new class is copied from `ActuatorEffectivenessHelicopterCoaxial`. The fixes for findings 7, 8, 9, 16, 17, and 18 apply to two or three classes. Finding 7 is fixed only in the new class. Shared code for spool-up and saturation would need one fix.
- The commit titles "Airframe", "Control allocator", and "Add SwashPlateKinematics" do not follow the `type(scope): description` format.

### Bugs in existing code

These bugs are not part of the branch.

- `ActuatorEffectivenessHelicopter.cpp:242` and `ActuatorEffectivenessHelicopterCoaxial.cpp:161` have the same problem as finding 7. In the single-rotor class the effect is larger. With `CA_R0_SLEW` set, the main rotor started at 0.57 to 1.00 in the simulator. The fix, the measurements, and a tested patch for `main` are in [`helicopter_disarmed_setpoint.md`](helicopter_disarmed_setpoint.md).
- `ActuatorEffectivenessHelicopterCoaxial.cpp:119` and `:122` report yaw saturation with the wrong sign. The yaw integrator can wind up and cannot unwind. The new class has the correct sign.
- `ActuatorEffectivenessHelicopter.cpp:140` and `ActuatorEffectivenessHelicopterCoaxial.cpp:98` index the trim by servo number. The allocator reads it by actuator number. This affects the published servo trim, not the flight outputs. The new class is correct.

## Checked and correct

- The kinematics matches an independent solver over the full command range with the default linkage. The largest difference is 6.5e-7 rad.
- With the default linkage, every command from -1 to 1 is reachable, gives a servo output within ±1, and has no jump.
- The planar leg model differs from a rigid tilted plate by at most 0.04 degrees and 0.015 mm at the default limits.
- Positive roll lowers the right side of the plate. Positive pitch raises the front.
- Positive yaw speeds up the counter-clockwise rotor. Its reaction torque turns the body clockwise.
- The yaw saturation signs, and the roll and pitch signs for one saturated servo, are correct up to the rate controller.
- The six reference values in `MatchesReference` are correct. Their source, `kinematics.rs`, is not in the repository.
- The parameter names, units, and types pass `validate_yaml.py`. The QGroundControl actuator order matches the C++ order.
- `COM_SPOOLUP_TIME` set to 0 and NAN torque setpoints are safe.

## Changes

### Fix for finding 1

- `msg/ControlAllocatorStatus.msg`: new field `configuration_invalid`.
- `ActuatorEffectiveness.hpp`: new virtual function `configurationValid()`, which returns true by default. Other vehicle types are not affected.
- `ControlAllocator.cpp`: publishes the result of `configurationValid()`.
- `controlAllocatorCheck.{hpp,cpp}`: new arming check, registered in `HealthAndArmingChecks.hpp` and `CMakeLists.txt`.
- `SwashPlateKinematics.{hpp,cpp}`: new function `hasGeometry()`.
- `ActuatorEffectivenessHelicopterCoaxialDual.{hpp,cpp}`: reports the invalid linkage, and stops the motors when no valid linkage exists.

### Fix for findings 2 and 6

- `ActuatorEffectivenessHelicopterCoaxialDual.cpp`: limits yaw and reports the saturation.
- `module.yaml`: new parameter `CA_HELI_YAW_MAX`, also shown in the QGroundControl actuator page.
- `16002_helicopter_coaxial_dual`: lower yaw rate gains.

### Fix for finding 3

- `16002_helicopter_coaxial_dual`: the `PWM_AUX_*` defaults are removed.
- `docs/en/config_heli/index.md`: new section "Coaxial Helicopter Outputs (Dual Swash Plate)".

### Fix for finding 4

- `ActuatorEffectivenessHelicopterCoaxialDual.cpp`: limits the combined roll and pitch command and reports the saturation.
- `module.yaml`: the description of `CA_SP_IK_TMAX` states the limit.

### Fix for finding 7

- `ActuatorEffectivenessHelicopterCoaxialDual.{hpp,cpp}`: the throttle is 0 while disarmed.

### Tests

- `ActuatorEffectivenessHelicopterCoaxialDualTest.cpp`: five new tests, for the yaw limit, the tilt limit, the spool-up ramp, the disarmed motor setpoint, and a linkage that becomes invalid at runtime. The other tests now use an armed vehicle, because the motor setpoint is 0 while disarmed. `InvalidLinkageStopsMotors` replaces `InvalidLinkageCentersServos`.
- `SwashPlateKinematicsTest.cpp`: `InvalidGeometry` also checks `hasGeometry()`.
- `controlAllocatorChecksTest.cpp`: new test for the arming check.

### Comments

- `ActuatorEffectivenessHelicopterCoaxialDual.hpp`: actuator order, allocation equations, units, and the contracts of the main functions.
- `ActuatorEffectivenessHelicopterCoaxialDual.cpp`: the reasons for the yaw signs and the saturation signs.
- `SwashPlateKinematics.hpp`: the model assumptions and the behaviour after a rejected geometry.

### Merge with main

Merge commit `d7d301e0f4` brings in the 766 commits up to `24e09cf8a2`.

- `main` now uses `CA_AIRFRAME` 16 for the thrust vectoring airframe. The coaxial helicopter with two swash plates moved to 17.
- Four files had conflicts in the merge, and two more when the fixes were applied on top of it. In each case the changes of both sides were kept.
- Three reviewers compared the branch with the changes on `main`. They found no change that alters the allocation or the rate control of this vehicle with its default parameters.
- The tilt check of the failure detector changed for all vehicles. It now compares the tilt with the attitude setpoint instead of with level. Its default trigger time `FD_TILT_ERROR_T` is 1 s, where the old checks used 0.3 s. If the vehicle tips over in the first 13 s after arming, it is disarmed about 0.7 s later than before. `FD_TILT_ERROR` replaces `FD_FAIL_R` and `FD_FAIL_P`, and limits set in the old parameters are not taken over, unless both were 0.

**Check `CA_AIRFRAME` on a vehicle that already ran this branch.**
PX4 does not save a value that is equal to the airframe default, so a vehicle with airframe 16002 normally gets the new value.
A vehicle keeps 16 if the value was saved while another airframe was active.
It also gets 16 again if you load an old full parameter file after the update.
In both cases, change the value to 17.
With 16, a flight controller runs no allocator (finding 24).

## Checks before the merge

These results are from the branch with the fixes, before the merge with `main`.

- The 15 allocation tests, the 9 kinematics tests, and the arming check test pass with AddressSanitizer.
- 229 of the 232 PX4 tests pass on macOS with AddressSanitizer. The three below do not pass. They cover code that this branch does not change. After the fixes for findings 4 and 7, the 229 tests were repeated and pass, and these three were not repeated.
	- `unit-test_EKF_withReplayData` aborts on a read past the end of the replay data in `sensor_simulator.cpp`, at line 245 after the merge. The test also overwrites the tracked file `iris_gps.csv`.
	- `functional-test_geofence_paths` does not compile with this Xcode version because of `-Wdouble-promotion`. Without that warning, 68 of its 69 cases pass.
	- `sitl-dataman` hangs until the timeout of 300 s.
- The `px4_fmu-v6x_default` firmware builds and uses 97.85% of the flash.
- The style check, the `module.yaml` schema check, and the event parser pass.

The arming block was also run in the SIH simulator, with the real Commander and allocator, and with `CA_AIRFRAME` set to 16, the number at that time, on a simulated quadrotor. These runs were made before the fixes for findings 4 and 7:

| Case | Arming | Motor setpoints |
| --- | --- | --- |
| Valid linkage | Allowed | Running |
| `CA_SP_IK_LD` set to 5 while disarmed | Denied | |
| Boot with `CA_SP_IK_LD` at 5 | Denied | |
| `CA_SP_IK_LD` set back to 33 | Allowed | Running |
| `CA_SP_IK_LD` set to 5 while armed | Stays armed | Running, same as without the change |
| Forced arm without a valid linkage | Armed | NAN, motors stopped |

At a throttle of 0.1, the motor setpoints reached 0.14 and 0.06 and no further. This is the limit of 40% from `CA_HELI_YAW_MAX`.

## Checks after the merge

- 271 of the 273 PX4 tests pass on macOS with AddressSanitizer, including all tests of this branch. The other two also fail on `main` without this branch:
	- `functional-test_geofence_paths`: 68 of its 69 cases pass, on the branch and on `main`.
	- `unit-test_EKF_withReplayData`: aborts on the same read past the end of the replay data. It was run only in a copy of `main`, because it overwrites a tracked file.
- `sitl-dataman`, which hung before the merge, passes.
- Four files of `main` do not compile on macOS with this Xcode version: `PTGL100.cpp`, `TimesyncTest.cpp`, `ImuErrorModelTest.cpp`, and `test_geofence_paths.cpp`. They fail in the same way without this branch. For the test run, their compiler flags were changed in a build folder outside the repository.
- The `px4_fmu-v6x_default` firmware builds and uses 98.57% of the flash, compared with 97.85% before the merge. About 27 KB are free.
- The format hooks of `make check_format` pass for all files that this branch changes.

These cases were run again in the SIH simulator with `CA_AIRFRAME` 17:

| Case | Result |
| --- | --- |
| Valid linkage | Arms |
| `CA_SP_IK_LD` set to 5 while disarmed | Arming denied |
| Boot with `CA_SP_IK_LD` at 5 | Arming denied |
| `CA_SP_IK_LD` set back to 33 | Arms |
| 10 arms with a slew rate of 2 s, a spool-up time of 2 s, and a throttle curve of 1 | Motor setpoint 0 before arming, motor output at most 0.05 in the first 100 ms. A failsafe ended 7 of the 10 arms after 12 ms. |

## Not checked

- No bench or flight test was run. PX4 has no simulation model for this vehicle type, so the simulator shows the arming logic but not the flight behaviour.
- The yaw limit, the tilt limit, and the yaw gains were not tested on a vehicle.
- The flash use was not compared with a build of the reviewed commit.
- Finding 3 comes from the timer configuration of each board. No board was connected.
- After the merge, these simulator runs were not repeated: a linkage change while armed, a forced arm without a valid linkage, the yaw limit at a throttle of 0.1, and arming without a slew rate.
