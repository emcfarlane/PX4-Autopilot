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
#include "SwashPlateKinematics.hpp"

#include <lib/mathlib/mathlib.h>
#include <px4_platform_common/defines.h>

// Link lengths of the 2020 cardboard test rig [mm]
static constexpr SwashPlateKinematics::Geometry GEOMETRY{20.f, 30.f, 16.f, 33.f};

class SwashPlateKinematicsTest : public ::testing::Test
{
public:
	void SetUp() override { ASSERT_TRUE(_kinematics.setGeometry(GEOMETRY)); }

	// Forward kinematics: distance between hinge E and ball joint J, has to be the push rod length
	float pushRodLength(float tilt, float height, float servo_angle) const
	{
		const float hinge_x = GEOMETRY.a + GEOMETRY.c * cosf(servo_angle);
		const float hinge_z = GEOMETRY.c * sinf(servo_angle);
		const float joint_x = GEOMETRY.b * cosf(tilt);
		const float joint_z = _kinematics.neutralHeight() + height + GEOMETRY.b * sinf(tilt);
		return sqrtf(powf(joint_x - hinge_x, 2.f) + powf(joint_z - hinge_z, 2.f));
	}

	SwashPlateKinematics _kinematics;
};

TEST_F(SwashPlateKinematicsTest, NeutralIsHorizontalHorn)
{
	EXPECT_NEAR(_kinematics.neutralHeight(), 32.44996f, 1e-4f); // sqrt(33^2 - (20 + 16 - 30)^2)

	float servo_angle = NAN;
	EXPECT_TRUE(_kinematics.servoAngle(0.f, 0.f, servo_angle));
	EXPECT_NEAR(servo_angle, 0.f, 1e-5f);
}

TEST_F(SwashPlateKinematicsTest, InvalidGeometry)
{
	SwashPlateKinematics kinematics;
	float servo_angle = NAN;

	// Geometry never set
	EXPECT_FALSE(kinematics.hasGeometry());
	EXPECT_FALSE(kinematics.servoAngle(0.f, 0.f, servo_angle));
	EXPECT_FLOAT_EQ(servo_angle, 0.f);
	servo_angle = NAN;
	EXPECT_FALSE(kinematics.servoAngle(.1f, 3.f, servo_angle));
	EXPECT_FLOAT_EQ(servo_angle, 0.f);

	EXPECT_FALSE(kinematics.setGeometry({20.f, 30.f, 16.f, 0.f}));
	EXPECT_FALSE(kinematics.setGeometry({20.f, 30.f, 16.f, -33.f}));
	EXPECT_FALSE(kinematics.setGeometry({20.f, 30.f, 16.f, NAN}));
	// Push rod too short to span the horizontal distance from hinge to ball joint: 20 + 16 - 30 = 6
	EXPECT_FALSE(kinematics.setGeometry({20.f, 30.f, 16.f, 5.f}));

	EXPECT_FALSE(kinematics.hasGeometry());

	// A rejected geometry does not replace a valid one
	EXPECT_TRUE(kinematics.setGeometry(GEOMETRY));
	EXPECT_FALSE(kinematics.setGeometry({20.f, 30.f, 16.f, 5.f}));
	EXPECT_TRUE(kinematics.hasGeometry());
	EXPECT_TRUE(kinematics.servoAngle(0.f, 0.f, servo_angle));
	EXPECT_NEAR(servo_angle, 0.f, 1e-5f);
}

TEST_F(SwashPlateKinematicsTest, HeightAndTiltLiftTheHinge)
{
	float previous = -INFINITY;

	for (float height = -6.f; height <= 6.f; height += 1.f) {
		float servo_angle = NAN;
		EXPECT_TRUE(_kinematics.servoAngle(0.f, height, servo_angle));
		EXPECT_GT(servo_angle, previous) << "height " << height;
		previous = servo_angle;
	}

	previous = -INFINITY;

	for (float tilt_deg = -15.f; tilt_deg <= 15.f; tilt_deg += 2.5f) {
		float servo_angle = NAN;
		EXPECT_TRUE(_kinematics.servoAngle(math::radians(tilt_deg), 0.f, servo_angle));
		EXPECT_GT(servo_angle, previous) << "tilt " << tilt_deg;
		previous = servo_angle;
	}
}

TEST_F(SwashPlateKinematicsTest, PushRodLengthIsKept)
{
	for (float tilt_deg = -15.f; tilt_deg <= 15.f; tilt_deg += 2.5f) {
		for (float height = -6.f; height <= 6.f; height += 1.f) {
			const float tilt = math::radians(tilt_deg);
			float servo_angle = NAN;
			EXPECT_TRUE(_kinematics.servoAngle(tilt, height, servo_angle)) << "tilt " << tilt_deg << " height " << height;
			EXPECT_NEAR(pushRodLength(tilt, height, servo_angle), GEOMETRY.d, 1e-3f)
					<< "tilt " << tilt_deg << " height " << height;
		}
	}
}

TEST_F(SwashPlateKinematicsTest, MatchesReference)
{
	// Reference: calc() of the original double precision implementation kinematics.rs for its first servo.
	// It measures the height from the servo shaft with the neutral at the push rod length.
	struct Reference {
		float tilt;
		float height_from_push_rod_length;
		float servo_angle;
	};
	static constexpr Reference references[] = {
		{0.f, 0.f, 0.034275605f},
		{0.f, 6.6f, 0.445843562f},
		{0.f, -6.6f, -0.401992821f},
		{.2f, 0.f, 0.410392430f},
		{-.2f, 3.3f, -0.126562798f},
		{0.1963495408f, 0.f, 0.403340041f},
	};

	for (const Reference &reference : references) {
		const float height = GEOMETRY.d + reference.height_from_push_rod_length - _kinematics.neutralHeight();
		float servo_angle = NAN;
		EXPECT_TRUE(_kinematics.servoAngle(reference.tilt, height, servo_angle));
		EXPECT_NEAR(servo_angle, reference.servo_angle, 1e-5f)
				<< "tilt " << reference.tilt << " height " << reference.height_from_push_rod_length;
	}
}

TEST_F(SwashPlateKinematicsTest, OutOfReachTooFar)
{
	// Horn and push rod stretched out reach 16 + 33 = 49 from the servo shaft, this joint is further away
	const float tilt = math::radians(25.f);
	const float height = 8.f;
	float servo_angle = NAN;
	EXPECT_FALSE(_kinematics.servoAngle(tilt, height, servo_angle));

	// The horn points straight at the ball joint
	const float joint_x = GEOMETRY.b * cosf(tilt) - GEOMETRY.a;
	const float joint_z = _kinematics.neutralHeight() + height + GEOMETRY.b * sinf(tilt);
	EXPECT_GT(sqrtf(joint_x * joint_x + joint_z * joint_z), GEOMETRY.c + GEOMETRY.d);
	EXPECT_NEAR(servo_angle, atan2f(joint_z, joint_x), 1e-5f);
}

TEST_F(SwashPlateKinematicsTest, OutOfReachTooClose)
{
	// Horn folded back onto the push rod reaches 33 - 16 = 17 from the servo shaft, this joint is closer
	const float height = -20.f;
	float servo_angle = NAN;
	EXPECT_FALSE(_kinematics.servoAngle(0.f, height, servo_angle));

	// The horn points straight away from the ball joint
	const float joint_x = GEOMETRY.b - GEOMETRY.a;
	const float joint_z = _kinematics.neutralHeight() + height;
	EXPECT_LT(sqrtf(joint_x * joint_x + joint_z * joint_z), GEOMETRY.d - GEOMETRY.c);
	EXPECT_NEAR(servo_angle, atan2f(joint_z, joint_x) - M_PI_F, 1e-5f);
}

TEST_F(SwashPlateKinematicsTest, ContinuousIntoOutOfReach)
{
	// Raise the plate until out of reach, the servo angle must not jump when the limit is crossed
	float previous = NAN;
	bool was_reachable = true;
	bool limit_crossed = false;

	for (int i = 0; i <= 20000; i++) {
		const float height = i * .001f;
		float servo_angle = NAN;
		const bool reachable = _kinematics.servoAngle(0.f, height, servo_angle);
		ASSERT_TRUE(PX4_ISFINITE(servo_angle));

		if (PX4_ISFINITE(previous)) {
			EXPECT_NEAR(servo_angle, previous, math::radians(2.f)) << "height " << height;
		}

		EXPECT_TRUE(was_reachable || !reachable) << "reachable again at height " << height;
		limit_crossed |= was_reachable && !reachable;
		was_reachable = reachable;
		previous = servo_angle;
	}

	EXPECT_TRUE(limit_crossed);
}

TEST_F(SwashPlateKinematicsTest, NanInputGivesFiniteOutput)
{
	float servo_angle = NAN;
	EXPECT_FALSE(_kinematics.servoAngle(NAN, 0.f, servo_angle));
	EXPECT_FLOAT_EQ(servo_angle, 0.f);

	servo_angle = NAN;
	EXPECT_FALSE(_kinematics.servoAngle(0.f, NAN, servo_angle));
	EXPECT_FLOAT_EQ(servo_angle, 0.f);
}
