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
 * @file SwashPlateKinematics.hpp
 *
 * Inverse kinematics of one leg of a directly driven swash plate.
 *
 * The push rod is hinged to the servo horn and connects to the swash plate with a ball joint,
 * so every leg is a planar four-bar linkage in the vertical plane through the mast axis and the servo.
 * In that plane, x pointing radially outwards and z up:
 *
 *   z ^
 *     |<------- b ------->|
 *     P-------------------J           P  swash plate centre
 *     |                    \          J  ball joint on the swash plate
 *     |                     \ d       E  hinge between servo horn and push rod
 *     |                      \        S  servo shaft
 *     O------ a ------S---c---E  -> x O  origin on the mast axis at the height of the servo shaft
 *
 * Neutral is defined as the swash plate being level with the servo horn horizontal.
 *
 * Assumptions:
 * - The servo horn points away from the mast.
 * - The ball joint stays in the plane of its leg. The small sideways motion from tilting the swash plate
 *   around another axis is neglected.
 */

#pragma once

class SwashPlateKinematics
{
public:
	/** Link lengths, all in the same length unit */
	struct Geometry {
		float a; ///< mast axis to servo shaft
		float b; ///< swash plate centre to ball joint
		float c; ///< servo horn, servo shaft to hinge
		float d; ///< push rod, hinge to ball joint
	};

	/**
	 * @return false if the linkage cannot be assembled with a horizontal servo horn. The previous geometry then
	 *         stays in use. If there is none servoAngle() always returns 0 and not reachable.
	 */
	bool setGeometry(const Geometry &geometry);

	/** @return true if a valid geometry was set, without one servoAngle() cannot position the swash plate */
	bool hasGeometry() const { return _neutral_height > 0.f; }

	/** Height of the level swash plate above the servo shaft when the servo horn is horizontal */
	float neutralHeight() const { return _neutral_height; }

	/**
	 * @param tilt swash plate tilt seen in the plane of this leg [rad], positive lifts the ball joint
	 * @param height swash plate centre height relative to neutral, positive up, same unit as the geometry
	 * @param servo_angle output servo horn angle from horizontal [rad], positive lifts the hinge.
	 *        Always finite. If the position is out of reach it's the angle that gets closest.
	 * @return true if the swash plate position is reachable
	 */
	bool servoAngle(float tilt, float height, float &servo_angle) const;

private:
	Geometry _geometry{};
	float _neutral_height{0.f};
};
