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

#include <gtest/gtest.h>

#include "checks/controlAllocatorCheck.hpp"

#include <uORB/PublicationMulti.hpp>

// to run: make tests TESTFILTER=controlAllocatorChecks

/* EVENT
 * @skip-file
 */

class ControlAllocatorChecksTest : public ::testing::Test
{
public:
	void publish(bool configuration_invalid)
	{
		control_allocator_status_s status{};
		status.timestamp = hrt_absolute_time();
		status.configuration_invalid = configuration_invalid;
		_status_pub.publish(status);
	}

	NavModes canArm()
	{
		vehicle_status_s status{};
		failsafe_flags_s failsafe_flags{};
		Context context{status};
		Report reporter{failsafe_flags, 0};
		_check.checkAndReport(context, reporter);
		return reporter.armingCheckResults().can_arm;
	}

	uORB::PublicationMulti<control_allocator_status_s> _status_pub{ORB_ID(control_allocator_status)};
	ControlAllocatorChecks _check;
};

TEST_F(ControlAllocatorChecksTest, InvalidConfigurationPreventsArming)
{
	// Vehicles without control allocator don't publish the status
	EXPECT_EQ(canArm(), NavModes::All);

	publish(false);
	EXPECT_EQ(canArm(), NavModes::All);

	publish(true);
	EXPECT_EQ(canArm(), NavModes::None);

	// The status is not published again for every check
	EXPECT_EQ(canArm(), NavModes::None);

	publish(false);
	EXPECT_EQ(canArm(), NavModes::All);
}
