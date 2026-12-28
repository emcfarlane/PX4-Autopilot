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

#include "ActuatorEffectivenessHelicopterCoaxialDual.hpp"
#include <lib/mathlib/mathlib.h>

using namespace matrix;
using namespace time_literals;

ActuatorEffectivenessHelicopterCoaxialDual::ActuatorEffectivenessHelicopterCoaxialDual(ModuleParams *parent)
	: ModuleParams(parent)
{
	for (int plate = 0; plate < NUM_SWASH_PLATES; ++plate) {
		for (int i = 0; i < NUM_SWASH_PLATE_SERVOS; ++i) {
			char buffer[17];
			snprintf(buffer, sizeof(buffer), "CA_SP%u_ANG%u", plate, i);
			_param_handles.swash_plate_servos[plate][i].angle = param_find(buffer);
			snprintf(buffer, sizeof(buffer), "CA_SV_CS%u_TRIM", plate * NUM_SWASH_PLATE_SERVOS + i);
			_param_handles.swash_plate_servos[plate][i].trim = param_find(buffer);
		}
	}

	for (int i = 0; i < NUM_CURVE_POINTS; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "CA_HELI_THR_C%u", i);
		_param_handles.throttle_curve[i] = param_find(buffer);
		snprintf(buffer, sizeof(buffer), "CA_HELI_PITCH_C%u", i);
		_param_handles.pitch_curve[i] = param_find(buffer);
	}

	_param_handles.max_yaw = param_find("CA_HELI_YAW_MAX");
	_param_handles.linkage_a = param_find("CA_SP_IK_LA");
	_param_handles.linkage_b = param_find("CA_SP_IK_LB");
	_param_handles.linkage_c = param_find("CA_SP_IK_LC");
	_param_handles.linkage_d = param_find("CA_SP_IK_LD");
	_param_handles.max_height = param_find("CA_SP_IK_HMAX");
	_param_handles.max_tilt = param_find("CA_SP_IK_TMAX");
	_param_handles.max_servo_angle = param_find("CA_SP_IK_SMAX");
	_param_handles.spoolup_time = param_find("COM_SPOOLUP_TIME");

	updateParams();
}

void ActuatorEffectivenessHelicopterCoaxialDual::updateParams()
{
	ModuleParams::updateParams();

	for (int plate = 0; plate < NUM_SWASH_PLATES; ++plate) {
		for (int i = 0; i < NUM_SWASH_PLATE_SERVOS; ++i) {
			float angle_deg{};
			param_get(_param_handles.swash_plate_servos[plate][i].angle, &angle_deg);
			_geometry.swash_plate_servos[plate][i].angle = math::radians(angle_deg);
			param_get(_param_handles.swash_plate_servos[plate][i].trim, &_geometry.swash_plate_servos[plate][i].trim);
		}
	}

	for (int i = 0; i < NUM_CURVE_POINTS; ++i) {
		param_get(_param_handles.throttle_curve[i], &_geometry.throttle_curve[i]);
		param_get(_param_handles.pitch_curve[i], &_geometry.pitch_curve[i]);
	}

	param_get(_param_handles.max_yaw, &_geometry.max_yaw);
	_geometry.max_yaw = math::constrain(_geometry.max_yaw, 0.f, 1.f);

	SwashPlateKinematics::Geometry linkage{};
	param_get(_param_handles.linkage_a, &linkage.a);
	param_get(_param_handles.linkage_b, &linkage.b);
	param_get(_param_handles.linkage_c, &linkage.c);
	param_get(_param_handles.linkage_d, &linkage.d);

	_linkage_valid = _kinematics.setGeometry(linkage);

	if (!_linkage_valid) {
		PX4_ERR("invalid swash plate linkage CA_SP_IK_L*");
	}

	param_get(_param_handles.max_height, &_geometry.max_height);
	float max_tilt_deg{};
	param_get(_param_handles.max_tilt, &max_tilt_deg);
	_geometry.max_tilt = math::radians(max_tilt_deg);
	float max_servo_angle_deg{};
	param_get(_param_handles.max_servo_angle, &max_servo_angle_deg);
	_geometry.max_servo_angle = math::radians(math::max(max_servo_angle_deg, 1.f)); // it's a divisor
	param_get(_param_handles.spoolup_time, &_geometry.spoolup_time);
}

bool ActuatorEffectivenessHelicopterCoaxialDual::getEffectivenessMatrix(Configuration &configuration,
		EffectivenessUpdateReason external_update)
{
	if (external_update == EffectivenessUpdateReason::NO_EXTERNAL_UPDATE) {
		return false;
	}

	// As the allocation is non-linear, we use updateSetpoint() instead of the matrix
	configuration.addActuator(ActuatorType::MOTORS, Vector3f{}, Vector3f{}); // Clockwise rotor
	configuration.addActuator(ActuatorType::MOTORS, Vector3f{}, Vector3f{}); // Counter-clockwise rotor

	// Three servos for each of the two swash plates
	_first_swash_plate_servo_index = configuration.num_actuators_matrix[0];

	for (int plate = 0; plate < NUM_SWASH_PLATES; ++plate) {
		for (int i = 0; i < NUM_SWASH_PLATE_SERVOS; ++i) {
			const int actuator_idx = configuration.addActuator(ActuatorType::SERVOS, Vector3f{}, Vector3f{});
			configuration.trim[configuration.selected_matrix](actuator_idx) = _geometry.swash_plate_servos[plate][i].trim;
		}
	}

	return true;
}

void ActuatorEffectivenessHelicopterCoaxialDual::updateSetpoint(const matrix::Vector<float, NUM_AXES> &control_sp,
		int matrix_index, ActuatorVector &actuator_sp, const ActuatorVector &actuator_min, const ActuatorVector &actuator_max)
{
	_saturation_flags = {};

	// throttle/collective pitch curve
	const float throttle = math::interpolateN(-control_sp(ControlAxis::THRUST_Z), _geometry.throttle_curve)
			       * throttleSpoolupProgress();
	const float collective_pitch = math::interpolateN(-control_sp(ControlAxis::THRUST_Z), _geometry.pitch_curve);

	// Limit yaw such that it never slows a rotor down to where it loses its lift and cyclic authority
	const float max_yaw = _geometry.max_yaw * throttle;
	const float yaw = math::constrain(control_sp(ControlAxis::YAW), -max_yaw, max_yaw);

	// actuator mapping
	// Positive yaw turns the body clockwise, which is the reaction torque of the counter-clockwise rotor
	actuator_sp(0) = throttle - yaw; // Clockwise
	actuator_sp(1) = throttle + yaw; // Counter-clockwise

	// Saturation check for yaw
	if ((control_sp(ControlAxis::YAW) > max_yaw) || (actuator_sp(1) > actuator_max(1))) {
		setSaturationFlag(1.f, _saturation_flags.yaw_pos, _saturation_flags.yaw_neg);

	} else if ((control_sp(ControlAxis::YAW) < -max_yaw) || (actuator_sp(0) > actuator_max(0))) {
		setSaturationFlag(1.f, _saturation_flags.yaw_neg, _saturation_flags.yaw_pos);
	}

	if (!_kinematics.hasGeometry()) {
		// The swash plates cannot be controlled, NAN stops the motors
		actuator_sp(0) = NAN;
		actuator_sp(1) = NAN;
	}

	const float height = collective_pitch * _geometry.max_height;

	// Limit the swash plate tilt. The length of the vector is the tilt as a fraction of the maximum, no matter the direction.
	Vector2f cyclic(control_sp(ControlAxis::ROLL), control_sp(ControlAxis::PITCH));

	if (cyclic.longerThan(1.f)) {
		cyclic.normalize();
		setSaturationFlag(cyclic(0), _saturation_flags.roll_pos, _saturation_flags.roll_neg);
		setSaturationFlag(cyclic(1), _saturation_flags.pitch_pos, _saturation_flags.pitch_neg);
	}

	for (int plate = 0; plate < NUM_SWASH_PLATES; ++plate) {
		for (int i = 0; i < NUM_SWASH_PLATE_SERVOS; ++i) {
			const int actuator_idx = _first_swash_plate_servo_index + plate * NUM_SWASH_PLATE_SERVOS + i;
			const SwashPlateGeometry &servo = _geometry.swash_plate_servos[plate][i];

			// Swash plate tilt seen in the plane of this servo's linkage
			const float roll_coeff = sinf(servo.angle);
			const float pitch_coeff = cosf(servo.angle);
			const float tilt = (cyclic(1) * pitch_coeff - cyclic(0) * roll_coeff) * _geometry.max_tilt;

			float servo_angle;
			const bool reachable = _kinematics.servoAngle(tilt, height, servo_angle);
			actuator_sp(actuator_idx) = servo_angle / _geometry.max_servo_angle + servo.trim;

			// Saturation check for roll & pitch
			// At the lower limit more roll or less pitch pushes a servo with positive coefficients further down
			if (actuator_sp(actuator_idx) < actuator_min(actuator_idx) || (!reachable && servo_angle < 0.f)) {
				setSaturationFlag(roll_coeff, _saturation_flags.roll_pos, _saturation_flags.roll_neg);
				setSaturationFlag(pitch_coeff, _saturation_flags.pitch_neg, _saturation_flags.pitch_pos);

			} else if (actuator_sp(actuator_idx) > actuator_max(actuator_idx) || !reachable) {
				setSaturationFlag(roll_coeff, _saturation_flags.roll_neg, _saturation_flags.roll_pos);
				setSaturationFlag(pitch_coeff, _saturation_flags.pitch_pos, _saturation_flags.pitch_neg);
			}
		}
	}
}

float ActuatorEffectivenessHelicopterCoaxialDual::throttleSpoolupProgress()
{
	vehicle_status_s vehicle_status;

	if (_vehicle_status_sub.update(&vehicle_status)) {
		_armed = vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED;
		_armed_time = vehicle_status.armed_time;
	}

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
}

void ActuatorEffectivenessHelicopterCoaxialDual::setSaturationFlag(float coeff, bool &positive_flag,
		bool &negative_flag)
{
	if (coeff > 0.f) {
		// A positive change in given axis will increase saturation
		positive_flag = true;

	} else if (coeff < 0.f) {
		// A negative change in given axis will increase saturation
		negative_flag = true;
	}
}

void ActuatorEffectivenessHelicopterCoaxialDual::getUnallocatedControl(int matrix_index,
		control_allocator_status_s &status)
{
	// Note: the values '-1', '1' and '0' are just to indicate a negative,
	// positive or no saturation to the rate controller. The actual magnitude is not used.
	if (_saturation_flags.roll_pos) {
		status.unallocated_torque[0] = 1.f;

	} else if (_saturation_flags.roll_neg) {
		status.unallocated_torque[0] = -1.f;

	} else {
		status.unallocated_torque[0] = 0.f;
	}

	if (_saturation_flags.pitch_pos) {
		status.unallocated_torque[1] = 1.f;

	} else if (_saturation_flags.pitch_neg) {
		status.unallocated_torque[1] = -1.f;

	} else {
		status.unallocated_torque[1] = 0.f;
	}

	if (_saturation_flags.yaw_pos) {
		status.unallocated_torque[2] = 1.f;

	} else if (_saturation_flags.yaw_neg) {
		status.unallocated_torque[2] = -1.f;

	} else {
		status.unallocated_torque[2] = 0.f;
	}

	if (_saturation_flags.thrust_pos) {
		status.unallocated_thrust[2] = 1.f;

	} else if (_saturation_flags.thrust_neg) {
		status.unallocated_thrust[2] = -1.f;

	} else {
		status.unallocated_thrust[2] = 0.f;
	}
}
