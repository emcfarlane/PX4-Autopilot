# Helicopter motor setpoint while disarmed: fix for upstream

`ActuatorEffectivenessHelicopter` and `ActuatorEffectivenessHelicopterCoaxial` publish a motor setpoint at full spool-up while the vehicle is disarmed.
With a motor slew rate, the main rotor of a single-rotor helicopter then starts near full throttle at arming.

The fix is in `helicopter_disarmed_setpoint.patch`, for a separate pull request against `main`.
The pull request is planned for after the first flight of the vehicle.
It is not applied on `ed/coax`. That branch has the same fix for its own class, `ActuatorEffectivenessHelicopterCoaxialDual`. See finding 7 in [the review](coaxial_dual_review.md#7-the-motor-setpoint-is-07-while-disarmed).

Line numbers refer to `main` at `24e09cf8a2`.
The single-rotor class has the bug in every release since v1.14.0, and the older coaxial class since v1.15.0.

## Cause

`throttleSpoolupProgress()` returns 1 while the vehicle is disarmed.
It is at `ActuatorEffectivenessHelicopter.cpp:226` and `ActuatorEffectivenessHelicopterCoaxial.cpp:145`.

| Class | `CA_AIRFRAME` | Motor setpoint while disarmed |
| --- | --- | --- |
| `ActuatorEffectivenessHelicopter` | 10 and 11 | The throttle curve `CA_HELI_THR_C`. Its default is 1 at every thrust. |
| `ActuatorEffectivenessHelicopterCoaxial` | 12 | The thrust setpoint. It is 0 unless something commands thrust while disarmed, for example an offboard setpoint. |

Electric motors do not turn while the vehicle is disarmed, because the output drivers ignore the motor setpoint.
For them, the setpoint matters at the moment of arming:

- With `CA_R0_SLEW` or `CA_R1_SLEW` set, the slew limit starts from the last disarmed setpoint. The motor starts there and slows down to the ramp. Both parameters are 0 by default.
- `Commander` publishes `actuator_armed` before `vehicle_status`. An output driver can therefore arm while the last setpoint is still the disarmed one.

A combustion engine can run while the vehicle is disarmed, so there the bug has a direct effect.
`internal_combustion_engine_control` uses `actuator_motors.control[0]` as the engine throttle and does not check the arming state.
Its outputs also work while the vehicle is prearmed, and `rc.heli_defaults` always enables that state with `COM_PREARM_MODE` 2.
If the engine is started with an AUX switch (`ICE_ON_SOURCE` 1 or 2), it gets the full throttle curve before arming.
This part comes from the code and was not run. Only the two `auterion` boards `fmu-v6s` and `fmu-v6x` include this module.

## Simulator result

The single-rotor class was armed 10 times for each case in the SIH simulator.
Both versions were built from the merged `ed/coax` branch, where the two older classes are identical to `main`.
In the table, "Current" is the class as it is on `main`, and "Fixed" is the patched class.
`CA_AIRFRAME` was 10, `COM_SPOOLUP_TIME` was 2 s, and the throttle curve was the default.
At a spool-up time of 2 s, the ramp reaches 0.05 after 100 ms.

| Code | `CA_R0_SLEW` | Setpoint before arming | Highest main motor output in the first 100 ms |
| --- | --- | --- | --- |
| Current | 2 s | 0.57 to 1.00 | 0.57 to 1.00 |
| Current | 0 | 1.00 | 0.05 |
| Fixed | 2 s | 0 | 0.05 |
| Fixed | 0 | 0 | 0.05 |

Without a slew rate, the current class still published a setpoint of 1.00 at the time of arming in 7 of 10 arms.
It did not reach an output in these runs, so the second effect is a prediction.

The older coaxial class does not show the bug in this simulation, because its thrust setpoint stays below 0.002 while disarmed.
Its unit test shows the bug with a thrust setpoint of 0.5.

## Fix

Both functions return 0 while disarmed, which is where the ramp starts:

```cpp
	if (!_armed) {
		// The outputs and the slew rate limit start from the last disarmed setpoint when arming
		return 0.f;
	}

	const float time_since_arming = (hrt_absolute_time() - _armed_time) / 1e6f;
	const float spoolup_progress = time_since_arming / _geometry.spoolup_time;

	if (spoolup_progress < 1.f) {
		return spoolup_progress;
	}

	return 1.f;
```

### Changes that a user can see

- The logged main motor setpoint is 0 while disarmed, or NAN if the engage switch is off. With a slew rate, it falls to 0 at that rate after a disarm.
- A combustion engine that was started with an AUX switch gets throttle 0 while disarmed, before arming and after a disarm in flight. On `main` it follows the throttle curve in both cases.
- If `CA_HELI_YAW_TH_S` is not 0, the tail output changes while disarmed. It no longer contains the compensation for full main rotor throttle. A tail servo therefore rests at another position before arming. It no longer jumps at arming, because the compensation starts from 0 together with the ramp. It now jumps at the disarm, because the compensation goes to 0 there.
- The swash plate servos still follow the commands while disarmed, so a preflight check works as before.
- The ramp after arming does not change. As on `main`, it restarts from 0 at a re-arm in flight. With `CA_R0_SLEW` set, `main` starts such a re-arm at the full throttle curve and slows down. The fixed class starts from the value that is left after the disarm, so the main rotor gets less throttle at first.

## Tests in the patch

- `ActuatorEffectivenessHelicopterTest.cpp`: new test `MainMotorIsZeroWhileDisarmed`, which also checks the tail and the swash plate servos.
- `ActuatorEffectivenessHelicopterCoaxialTest.cpp`: new file with the test `MotorsAreZeroWhileDisarmed`. This class had no test.
- `ThrottleCurve` now publishes an armed vehicle. It passed before only because a disarmed vehicle got the full throttle curve.

Both new tests fail with the current classes and pass with the fix.
The patch was built on `main` at `24e09cf8a2` with AddressSanitizer, and all three tests pass there.
The format hooks of `make check_format` pass for the changed files.

## Apply the patch

1. Create a branch from the latest `main`:

		git fetch origin
		git switch -c fix-helicopter-disarmed-setpoint origin/main

2. Apply the patch, which is stored on `ed/coax`. It is made for `main` and does not apply to `ed/coax` itself:

		git show ed/coax:helicopter_disarmed_setpoint.patch | git apply --index

3. Build and run the two test programs:

		cmake -S . -B build/heli_test -G Ninja -DCONFIG=px4_sitl_test
		ninja -C build/heli_test functional-ActuatorEffectivenessHelicopter functional-ActuatorEffectivenessHelicopterCoaxial
		build/heli_test/functional-ActuatorEffectivenessHelicopter
		build/heli_test/functional-ActuatorEffectivenessHelicopterCoaxial

	`make tests` builds every test. On macOS that fails on this `main`, because four unrelated files do not compile. See [the review](coaxial_dual_review.md#checks-after-the-merge).

4. Run the format checks. They need `prek`, which `pip install prek` installs:

		make check_format

Suggested title: `fix(control_allocator): keep helicopter spool-up at zero while disarmed`

## Not covered by this patch

Four related problems remain. Each one needs its own change.

- **Fast re-arm with a slew rate.** After a disarm, the slew limit lets the setpoint fall only slowly. A re-arm before it reaches 0 starts from the remaining value. This is shared code for all vehicle types, at `ControlAllocation.cpp:143`.
- **Offboard control with direct torque setpoints.** No allocation runs if the torque setpoints stop at the disarm, so the old motor setpoint stays in use. This is also shared code, at `ControlAllocator.cpp:412`.
- **Yaw command on the motors.** The ramp scales only the throttle. A yaw command can therefore still give a motor setpoint above 0 while disarmed and directly after arming. This applies to both motors of the older coaxial class, at `ActuatorEffectivenessHelicopterCoaxial.cpp:114`. It also applies to the tail motor with `CA_AIRFRAME` 10, at `ActuatorEffectivenessHelicopter.cpp:166`.
- **Rotor speed control is never used.** `ActuatorEffectivenessHelicopter.cpp:153` tests `CONTROL_ALLOCATOR_RPM_CONTROL`, but the build defines `CONFIG_CONTROL_ALLOCATOR_RPM_CONTROL`. The Kconfig option has no effect. This comes from the code and was not run.

A fix for the first two is to skip the motor slew limit while disarmed, and to allocate once when the arming state changes.
The review lists two more bugs in the older classes, in the yaw saturation signs and in the servo trim index.

## Not checked

- No bench or flight test was run.
- The combustion engine case was not run.
- Each simulated arm lasted at most 0.62 s, and some ended after 12 ms. The runs cover the start of the ramp and not all of it. The simulator models a quadrotor, which tips over with this allocation.
