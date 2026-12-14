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
#include "recovery_altitude.hpp"

using striker::recovery_altitude;

TEST(RecoveryAltitudeTest, ClearsTheHigherOfHomeAndTarget)
{
	// home 500m, target on a hill at 2000m, 100m clearance, vehicle at 1200m
	EXPECT_FLOAT_EQ(recovery_altitude(1200.f, 500.f, 2000.f, 100.f), 2100.f);

	// target in a valley below home
	EXPECT_FLOAT_EQ(recovery_altitude(550.f, 500.f, 300.f, 100.f), 600.f);
}

TEST(RecoveryAltitudeTest, NeverDescends)
{
	// already above every floor: hold the current altitude
	EXPECT_FLOAT_EQ(recovery_altitude(900.f, 500.f, 450.f, 100.f), 900.f);
}

TEST(RecoveryAltitudeTest, IgnoresUnknownInputs)
{
	// no strike flown yet: home clearance only
	EXPECT_FLOAT_EQ(recovery_altitude(520.f, 500.f, NAN, 100.f), 600.f);

	// no home: target clearance still applies
	EXPECT_FLOAT_EQ(recovery_altitude(520.f, NAN, 700.f, 100.f), 800.f);

	// nothing known: NAN lets DO_REPOSITION keep the current altitude
	EXPECT_FALSE(PX4_ISFINITE(recovery_altitude(NAN, NAN, NAN, 100.f)));
}
