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

#include "SwashPlateKinematics.hpp"

#include <lib/mathlib/mathlib.h>
#include <px4_platform_common/defines.h>

bool SwashPlateKinematics::setGeometry(const Geometry &geometry)
{
	const bool lengths_valid = (geometry.a > 0.f) && (geometry.b > 0.f) && (geometry.c > 0.f) && (geometry.d > 0.f);

	// With a horizontal horn the hinge is at (a + c, 0) and the ball joint of the level plate at (b, neutral_height)
	const float hinge_to_joint_x = geometry.a + geometry.c - geometry.b;
	const float neutral_height_squared = geometry.d * geometry.d - hinge_to_joint_x * hinge_to_joint_x;

	// negated to also reject NAN
	if (!(lengths_valid && neutral_height_squared > 0.f)) {
		return false;
	}

	_geometry = geometry;
	_neutral_height = sqrtf(neutral_height_squared);
	return true;
}

bool SwashPlateKinematics::servoAngle(float tilt, float height, float &servo_angle) const
{
	if (!(_neutral_height > 0.f)) {
		// No valid geometry set
		servo_angle = 0.f;
		return false;
	}

	// Vector from the servo shaft S to the ball joint J
	const float x = _geometry.b * cosf(tilt) - _geometry.a;
	const float z = _neutral_height + height + _geometry.b * sinf(tilt);
	const float distance = sqrtf(x * x + z * z);

	// Law of cosines in the triangle S, E, J for the angle at S between horn and the line to the joint.
	// Corresponds to intersecting the circle of the horn around S with the one of the push rod around J.
	const float cos_horn_to_joint = (distance * distance + _geometry.c * _geometry.c - _geometry.d * _geometry.d)
					/ (2.f * _geometry.c * distance);

	// Out of reach the horn points straight at or away from the joint which is as close as it gets
	const float horn_to_joint = acosf(math::constrain(cos_horn_to_joint, -1.f, 1.f));

	// Of the two intersections take the one with the hinge below the line from S to J
	servo_angle = atan2f(z, x) - horn_to_joint;

	const bool reachable = fabsf(cos_horn_to_joint) <= 1.f;

	if (!PX4_ISFINITE(servo_angle)) {
		// Invalid input, a NAN servo setpoint would be interpreted as disarmed
		servo_angle = 0.f;
		return false;
	}

	return reachable;
}
