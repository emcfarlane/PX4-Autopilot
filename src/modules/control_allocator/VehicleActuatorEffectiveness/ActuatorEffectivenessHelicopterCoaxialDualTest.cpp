/****************************************************************************
 *
 *   Copyright (C) 2026 PX4 Development Team. All rights reserved.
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

#include <gtest/gtest.h>
#include "ActuatorEffectivenessHelicopterCoaxialDual.hpp"

#include <lib/mathlib/mathlib.h>
#include <px4_platform_common/defines.h>

using namespace matrix;

static constexpr int NUM_SERVOS = 6;
static constexpr int FIRST_SERVO = 2; // after the two motors

class ActuatorEffectivenessHelicopterCoaxialDualTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		// Disable autosaving parameters to avoid busy loop in param_set()
		param_control_autosave(false);

		setIndexed("CA_SP0_ANG%u", {0.f, 120.f, 240.f});
		setIndexed("CA_SP1_ANG%u", {0.f, 120.f, 240.f});
		setIndexed("CA_SV_CS%u_TRIM", {0.f, 0.f, 0.f, 0.f, 0.f, 0.f});
		setIndexed("CA_HELI_THR_C%u", {.5f, .5f, .5f, .5f, .5f});
		setIndexed("CA_HELI_PITCH_C%u", {0.f, .25f, .5f, .75f, 1.f});
		set("CA_SP_IK_LA", 20.f);
		set("CA_SP_IK_LB", 30.f);
		set("CA_SP_IK_LC", 16.f);
		set("CA_SP_IK_LD", 33.f);
		set("CA_SP_IK_HMAX", 6.f);
		set("CA_SP_IK_TMAX", 10.f);
		set("CA_SP_IK_SMAX", 60.f);

		_kinematics.setGeometry({20.f, 30.f, 16.f, 33.f});
		_actuator_min.setAll(-1.f);
		_actuator_min(0) = _actuator_min(1) = 0.f;
		_actuator_max.setAll(1.f);
	}

	static void set(const char *name, float value)
	{
		const param_t param = param_find(name);
		ASSERT_NE(param, PARAM_INVALID) << name;
		param_set(param, &value);
	}

	static void setIndexed(const char *format, std::initializer_list<float> values)
	{
		int i = 0;

		for (const float value : values) {
			char buffer[17];
			snprintf(buffer, sizeof(buffer), format, i++);
			set(buffer, value);
		}
	}

	// Allocate with a newly constructed effectiveness such that it uses the currently set parameters
	ActuatorEffectiveness::ActuatorVector allocate(float roll, float pitch, float yaw, float thrust,
			control_allocator_status_s *status = nullptr)
	{
		ActuatorEffectivenessHelicopterCoaxialDual helicopter(nullptr);
		ActuatorEffectiveness::Configuration configuration{};
		helicopter.getEffectivenessMatrix(configuration, EffectivenessUpdateReason::CONFIGURATION_UPDATE);

		Vector<float, 6> control_sp{};
		control_sp(ActuatorEffectiveness::ControlAxis::ROLL) = roll;
		control_sp(ActuatorEffectiveness::ControlAxis::PITCH) = pitch;
		control_sp(ActuatorEffectiveness::ControlAxis::YAW) = yaw;
		control_sp(ActuatorEffectiveness::ControlAxis::THRUST_Z) = -thrust;

		ActuatorEffectiveness::ActuatorVector actuator_sp{};
		helicopter.updateSetpoint(control_sp, 0, actuator_sp, _actuator_min, _actuator_max);

		if (status) {
			helicopter.getUnallocatedControl(0, *status);
		}

		return actuator_sp;
	}

	float servoOutput(float tilt_deg, float height) const
	{
		float servo_angle = NAN;
		_kinematics.servoAngle(math::radians(tilt_deg), height, servo_angle);
		return servo_angle / math::radians(60.f);
	}

	SwashPlateKinematics _kinematics;
	ActuatorEffectiveness::ActuatorVector _actuator_min{};
	ActuatorEffectiveness::ActuatorVector _actuator_max{};
};

TEST_F(ActuatorEffectivenessHelicopterCoaxialDualTest, Actuators)
{
	set("CA_SV_CS0_TRIM", .1f);
	set("CA_SV_CS5_TRIM", -.2f);

	ActuatorEffectivenessHelicopterCoaxialDual helicopter(nullptr);
	ActuatorEffectiveness::Configuration configuration{};
	EXPECT_TRUE(helicopter.getEffectivenessMatrix(configuration, EffectivenessUpdateReason::CONFIGURATION_UPDATE));
	EXPECT_EQ(configuration.num_actuators[(int)ActuatorType::MOTORS], 2);
	EXPECT_EQ(configuration.num_actuators[(int)ActuatorType::SERVOS], NUM_SERVOS);

	// The trim is indexed by actuator, the servos come after the motors
	EXPECT_FLOAT_EQ(configuration.trim[0](0), 0.f);
	EXPECT_FLOAT_EQ(configuration.trim[0](FIRST_SERVO), .1f);
	EXPECT_FLOAT_EQ(configuration.trim[0](FIRST_SERVO + 5), -.2f);

	const ActuatorEffectiveness::ActuatorVector actuator_sp = allocate(0.f, 0.f, 0.f, 0.f);
	EXPECT_NEAR(actuator_sp(FIRST_SERVO), .1f, 1e-5f);
	EXPECT_NEAR(actuator_sp(FIRST_SERVO + 1), 0.f, 1e-5f);
	EXPECT_NEAR(actuator_sp(FIRST_SERVO + 5), -.2f, 1e-5f);
}

TEST_F(ActuatorEffectivenessHelicopterCoaxialDualTest, CollectiveMovesAllServosEqually)
{
	// Zero thrust is zero collective pitch which is the neutral swash plate height with centered servos
	ActuatorEffectiveness::ActuatorVector actuator_sp = allocate(0.f, 0.f, 0.f, 0.f);

	for (int i = 0; i < NUM_SERVOS; i++) {
		EXPECT_NEAR(actuator_sp(FIRST_SERVO + i), 0.f, 1e-5f) << "servo " << i;
	}

	// Half thrust is half collective pitch which lifts the swash plate by half of CA_SP_IK_HMAX
	actuator_sp = allocate(0.f, 0.f, 0.f, .5f);
	EXPECT_GT(actuator_sp(FIRST_SERVO), 0.f);

	for (int i = 0; i < NUM_SERVOS; i++) {
		EXPECT_FLOAT_EQ(actuator_sp(FIRST_SERVO + i), servoOutput(0.f, 3.f)) << "servo " << i;
	}
}

TEST_F(ActuatorEffectivenessHelicopterCoaxialDualTest, Pitch)
{
	const ActuatorEffectiveness::ActuatorVector actuator_sp = allocate(0.f, .5f, 0.f, .5f);

	for (int plate = 0; plate < 2; plate++) {
		const int first = FIRST_SERVO + 3 * plate;
		// The front servo lifts the swash plate by half of CA_SP_IK_TMAX, the two in the back lower it
		EXPECT_FLOAT_EQ(actuator_sp(first), servoOutput(5.f, 3.f)) << "plate " << plate;
		EXPECT_NEAR(actuator_sp(first + 1), servoOutput(-2.5f, 3.f), 1e-5f) << "plate " << plate;
		EXPECT_NEAR(actuator_sp(first + 2), servoOutput(-2.5f, 3.f), 1e-5f) << "plate " << plate;
		EXPECT_GT(actuator_sp(first), actuator_sp(first + 1));
	}
}

TEST_F(ActuatorEffectivenessHelicopterCoaxialDualTest, Roll)
{
	const ActuatorEffectiveness::ActuatorVector actuator_sp = allocate(.5f, 0.f, 0.f, .5f);
	const float tilt_deg = 5.f * sinf(math::radians(120.f));

	for (int plate = 0; plate < 2; plate++) {
		const int first = FIRST_SERVO + 3 * plate;
		// The front servo is on the roll axis, right goes down, left goes up
		EXPECT_NEAR(actuator_sp(first), servoOutput(0.f, 3.f), 1e-5f) << "plate " << plate;
		EXPECT_NEAR(actuator_sp(first + 1), servoOutput(-tilt_deg, 3.f), 1e-5f) << "plate " << plate;
		EXPECT_NEAR(actuator_sp(first + 2), servoOutput(tilt_deg, 3.f), 1e-5f) << "plate " << plate;
		EXPECT_GT(actuator_sp(first + 2), actuator_sp(first + 1));
	}
}

TEST_F(ActuatorEffectivenessHelicopterCoaxialDualTest, SwashPlatesHaveIndependentServoAngles)
{
	// Second swash plate rotated by 180 degrees
	setIndexed("CA_SP1_ANG%u", {180.f, 300.f, 60.f});
	const ActuatorEffectiveness::ActuatorVector actuator_sp = allocate(0.f, .5f, 0.f, .5f);
	EXPECT_FLOAT_EQ(actuator_sp(FIRST_SERVO), servoOutput(5.f, 3.f));
	EXPECT_NEAR(actuator_sp(FIRST_SERVO + 3), servoOutput(-5.f, 3.f), 1e-5f);
	EXPECT_NEAR(actuator_sp(FIRST_SERVO + 4), servoOutput(2.5f, 3.f), 1e-5f);
	EXPECT_NEAR(actuator_sp(FIRST_SERVO + 5), servoOutput(2.5f, 3.f), 1e-5f);
}

TEST_F(ActuatorEffectivenessHelicopterCoaxialDualTest, YawIsDifferentialThrottle)
{
	control_allocator_status_s status{};
	const ActuatorEffectiveness::ActuatorVector reference = allocate(0.f, 0.f, 0.f, .5f);
	EXPECT_FLOAT_EQ(reference(0), .5f);
	EXPECT_FLOAT_EQ(reference(1), .5f);

	// Positive yaw is clockwise seen from above, the reaction torque of the counter-clockwise rotor
	ActuatorEffectiveness::ActuatorVector actuator_sp = allocate(0.f, 0.f, .2f, .5f, &status);
	EXPECT_FLOAT_EQ(actuator_sp(0), .3f);
	EXPECT_FLOAT_EQ(actuator_sp(1), .7f);
	EXPECT_FLOAT_EQ(status.unallocated_torque[2], 0.f);

	for (int i = 0; i < NUM_SERVOS; i++) {
		EXPECT_FLOAT_EQ(actuator_sp(FIRST_SERVO + i), reference(FIRST_SERVO + i)) << "servo " << i;
	}

	// Saturation is reported in the direction that makes it worse
	allocate(0.f, 0.f, .8f, .5f, &status);
	EXPECT_FLOAT_EQ(status.unallocated_torque[2], 1.f);
	allocate(0.f, 0.f, -.8f, .5f, &status);
	EXPECT_FLOAT_EQ(status.unallocated_torque[2], -1.f);
}

TEST_F(ActuatorEffectivenessHelicopterCoaxialDualTest, ThrottleCurve)
{
	setIndexed("CA_HELI_THR_C%u", {0.f, .3f, .6f, .8f, 1.f});
	EXPECT_FLOAT_EQ(allocate(0.f, 0.f, 0.f, 0.f)(0), 0.f);
	EXPECT_FLOAT_EQ(allocate(0.f, 0.f, 0.f, .125f)(0), .15f);
	EXPECT_FLOAT_EQ(allocate(0.f, 0.f, 0.f, .5f)(1), .6f);
	EXPECT_FLOAT_EQ(allocate(0.f, 0.f, 0.f, 1.f)(1), 1.f);
}

TEST_F(ActuatorEffectivenessHelicopterCoaxialDualTest, ServoSaturation)
{
	control_allocator_status_s status{};

	// Small enough servo range to saturate the front servo with pitch
	set("CA_SP_IK_SMAX", 15.f);
	ActuatorEffectiveness::ActuatorVector actuator_sp = allocate(0.f, 1.f, 0.f, .5f, &status);
	EXPECT_GT(actuator_sp(FIRST_SERVO), 1.f);
	EXPECT_FLOAT_EQ(status.unallocated_torque[0], 0.f);
	EXPECT_FLOAT_EQ(status.unallocated_torque[1], 1.f);

	allocate(0.f, -1.f, 0.f, 0.f, &status);
	EXPECT_FLOAT_EQ(status.unallocated_torque[1], -1.f);

	// Right servo is pushed down by positive roll
	actuator_sp = allocate(1.f, 0.f, 0.f, 0.f, &status);
	EXPECT_LT(actuator_sp(FIRST_SERVO + 1), -1.f);
	EXPECT_FLOAT_EQ(status.unallocated_torque[0], 1.f);
}

TEST_F(ActuatorEffectivenessHelicopterCoaxialDualTest, OutOfReachIsSaturationNotNan)
{
	// A swash plate range the linkage cannot reach and a servo range that would not saturate on its own
	set("CA_SP_IK_HMAX", 12.f);
	set("CA_SP_IK_TMAX", 25.f);
	set("CA_SP_IK_SMAX", 90.f);

	control_allocator_status_s status{};
	allocate(0.f, 1.f, 0.f, 1.f, &status);
	EXPECT_FLOAT_EQ(status.unallocated_torque[1], 1.f);

	for (float roll = -1.f; roll <= 1.f; roll += .25f) {
		for (float pitch = -1.f; pitch <= 1.f; pitch += .25f) {
			for (float thrust = 0.f; thrust <= 1.f; thrust += .25f) {
				const ActuatorEffectiveness::ActuatorVector actuator_sp = allocate(roll, pitch, 1.f, thrust);

				for (int i = 0; i < FIRST_SERVO + NUM_SERVOS; i++) {
					EXPECT_TRUE(PX4_ISFINITE(actuator_sp(i))) << "actuator " << i << " roll " << roll << " pitch " << pitch;
				}
			}
		}
	}
}

TEST_F(ActuatorEffectivenessHelicopterCoaxialDualTest, InvalidLinkageCentersServos)
{
	set("CA_SP_IK_LD", 5.f); // push rod too short
	const ActuatorEffectiveness::ActuatorVector actuator_sp = allocate(.5f, .5f, 0.f, .5f);

	for (int i = 0; i < NUM_SERVOS; i++) {
		EXPECT_FLOAT_EQ(actuator_sp(FIRST_SERVO + i), 0.f) << "servo " << i;
	}
}
