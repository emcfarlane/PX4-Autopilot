/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file ActuatorEffectivenessHelicopterCoaxialDual.hpp
 *
 * Coaxial helicopter with collective and cyclic pitch on both rotors.
 * Each rotor has its own swash plate driven by three servos, yaw is controlled by differential motor speed.
 *
 * Actuator order, rotation directions are seen from above:
 *   0     motor of the clockwise rotor
 *   1     motor of the counter-clockwise rotor
 *   2..4  swash plate servos of the clockwise rotor, CA_SP0_ANG0..2 and CA_SV_CS0..2_TRIM
 *   5..7  swash plate servos of the counter-clockwise rotor, CA_SP1_ANG0..2 and CA_SV_CS3..5_TRIM
 *
 * Allocation with thrust = -THRUST_Z:
 *   throttle = throttle curve(thrust) * spool-up progress, which is 0 while disarmed
 *   yaw limited to +-CA_HELI_YAW_MAX * throttle such that the slower rotor keeps its speed
 *   motor 0 = throttle - yaw
 *   motor 1 = throttle + yaw
 *   height  = pitch curve(thrust) * CA_SP_IK_HMAX
 *   roll and pitch scaled down together if their vector is longer than 1, which is a tilt of CA_SP_IK_TMAX
 *   tilt    = (pitch * cos(servo angle) - roll * sin(servo angle)) * CA_SP_IK_TMAX
 *   servo   = SwashPlateKinematics::servoAngle(tilt, height) / CA_SP_IK_SMAX + trim
 *
 * Both swash plates get the same collective and cyclic command and share one linkage geometry.
 *
 * An invalid linkage prevents arming. If it was valid before, the last valid one stays in use such that a parameter
 * change in flight does not take away control. If it never was, the motors are stopped.
 */

#pragma once

#include "control_allocation/actuator_effectiveness/ActuatorEffectiveness.hpp"
#include "SwashPlateKinematics.hpp"

#include <px4_platform_common/module_params.h>

#include <uORB/Subscription.hpp>
#include <uORB/topics/vehicle_status.h>

class ActuatorEffectivenessHelicopterCoaxialDual : public ModuleParams, public ActuatorEffectiveness
{
public:

	static constexpr int NUM_SWASH_PLATES = 2;
	static constexpr int NUM_SWASH_PLATE_SERVOS = 3; // the swash plate is only supported by its servos, more would overconstrain it
	static constexpr int NUM_CURVE_POINTS = 5;

	struct SwashPlateGeometry {
		float angle; ///< position on the swash plate, clockwise seen from above with 0 pointing forward [rad]
		float trim; ///< offset added to the normalized servo output
	};

	struct Geometry {
		SwashPlateGeometry swash_plate_servos[NUM_SWASH_PLATES][NUM_SWASH_PLATE_SERVOS];
		float throttle_curve[NUM_CURVE_POINTS]; ///< motor output at equally spaced thrust setpoints from 0 to 1
		float pitch_curve[NUM_CURVE_POINTS]; ///< collective pitch as a fraction of max_height at the same thrust setpoints
		float max_yaw; ///< largest change of a motor output by yaw as a fraction of the throttle
		float max_height; ///< swash plate travel at full collective pitch, same unit as the linkage lengths
		float max_tilt; ///< swash plate tilt at full cyclic pitch, never exceeded in any direction [rad]
		float max_servo_angle; ///< servo horn rotation at full servo output [rad]
		float spoolup_time; ///< duration of the throttle ramp after arming [s]
	};

	ActuatorEffectivenessHelicopterCoaxialDual(ModuleParams *parent);
	virtual ~ActuatorEffectivenessHelicopterCoaxialDual() = default;

	bool getEffectivenessMatrix(Configuration &configuration, EffectivenessUpdateReason external_update) override;

	const char *name() const override { return "Helicopter Coaxial Dual"; }

	const Geometry &geometry() const { return _geometry; }

	bool configurationValid() const override { return _linkage_valid; }

	/**
	 * Calculates all actuator setpoints and the saturation flags.
	 * The setpoints can exceed actuator_min and actuator_max, ControlAllocator clips them afterwards.
	 */
	void updateSetpoint(const matrix::Vector<float, NUM_AXES> &control_sp, int matrix_index, ActuatorVector &actuator_sp,
			    const ActuatorVector &actuator_min, const ActuatorVector &actuator_max) override;

	/**
	 * Reports the saturation flags of the last updateSetpoint() as -1, 0 or 1 per torque axis.
	 * The sign is the direction in which the rate controller stops integrating.
	 */
	void getUnallocatedControl(int matrix_index, control_allocator_status_s &status) override;
private:
	/**
	 * @return factor for the throttle, 0 when disarmed and ramps from 0 to 1 within COM_SPOOLUP_TIME after arming
	 */
	float throttleSpoolupProgress();

	void updateParams() override;

	/** Directions in which a larger setpoint would push an actuator further into its limit */
	struct SaturationFlags {
		bool roll_pos;
		bool roll_neg;
		bool pitch_pos;
		bool pitch_neg;
		bool yaw_pos;
		bool yaw_neg;
		bool thrust_pos;
		bool thrust_neg;
	};
	/**
	 * @param coeff effect of the axis on the saturated actuator, only the sign is used
	 * @param positive_flag set if coeff is positive
	 * @param negative_flag set if coeff is negative
	 */
	static void setSaturationFlag(float coeff, bool &positive_flag, bool &negative_flag);

	struct ParamHandlesSwashPlate {
		param_t angle;
		param_t trim;
	};
	struct ParamHandles {
		ParamHandlesSwashPlate swash_plate_servos[NUM_SWASH_PLATES][NUM_SWASH_PLATE_SERVOS];
		param_t throttle_curve[NUM_CURVE_POINTS];
		param_t pitch_curve[NUM_CURVE_POINTS];
		param_t max_yaw;
		param_t linkage_a;
		param_t linkage_b;
		param_t linkage_c;
		param_t linkage_d;
		param_t max_height;
		param_t max_tilt;
		param_t max_servo_angle;
		param_t spoolup_time;
	};
	ParamHandles _param_handles{};

	Geometry _geometry{};
	SwashPlateKinematics _kinematics;
	bool _linkage_valid{false}; ///< the configured linkage, _kinematics can still have the last valid one

	int _first_swash_plate_servo_index{};
	SaturationFlags _saturation_flags;

	// Throttle spoolup state
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	bool _armed{false};
	uint64_t _armed_time{0};
};
