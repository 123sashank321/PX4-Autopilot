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
#include <parameters/param.h>

#include "ActuatorEffectivenessTailsitterVTOL.hpp"

namespace
{
void configureQuadTailsitterParams(int32_t fw_disabled_mask)
{
	// Disable autosaving parameters to avoid busy loop in param_set()
	param_control_autosave(false);

	int32_t rotor_count = 4;
	param_set(param_find("CA_ROTOR_COUNT"), &rotor_count);

	const float px[4] = {0.2f, -0.2f, 0.2f, -0.2f};
	const float py[4] = {0.2f, -0.2f, -0.2f, 0.2f};
	const float pz[4] = {0.f, 0.f, 0.f, 0.f};
	const float km[4] = {0.05f, 0.05f, -0.05f, -0.05f};
	const float ct = 1.0f;

	for (int i = 0; i < 4; ++i) {
		char name[20];
		snprintf(name, sizeof(name), "CA_ROTOR%d_PX", i);
		param_set(param_find(name), &px[i]);
		snprintf(name, sizeof(name), "CA_ROTOR%d_PY", i);
		param_set(param_find(name), &py[i]);
		snprintf(name, sizeof(name), "CA_ROTOR%d_PZ", i);
		param_set(param_find(name), &pz[i]);
		snprintf(name, sizeof(name), "CA_ROTOR%d_KM", i);
		param_set(param_find(name), &km[i]);
		snprintf(name, sizeof(name), "CA_ROTOR%d_CT", i);
		param_set(param_find(name), &ct);
	}

	param_set(param_find("CA_TS_FW_M_OFF"), &fw_disabled_mask);
}
} // namespace

TEST(ActuatorEffectivenessTailsitterVTOL, DisabledMotorsInForwardFlight)
{
	// Disable motors 2 and 4 (bits 1 and 3 -> 0b1010 = 10) in forward flight
	configureQuadTailsitterParams(0b1010);

	ActuatorEffectivenessTailsitterVTOL tailsitter(nullptr);
	ActuatorEffectiveness::Configuration config{};

	// Hover: all 4 motors active
	EXPECT_TRUE(tailsitter.getEffectivenessMatrix(config, EffectivenessUpdateReason::CONFIGURATION_UPDATE));
	EXPECT_EQ(tailsitter.getStoppedMotors(), 0u);

	for (int i = 0; i < 4; ++i) {
		EXPECT_FLOAT_EQ(config.effectiveness_matrices[0]((int)ActuatorEffectiveness::ControlAxis::THRUST_Z, i), -1.0f);
	}

	// No update needed when phase hasn't changed
	config = {};
	EXPECT_FALSE(tailsitter.getEffectivenessMatrix(config, EffectivenessUpdateReason::NO_EXTERNAL_UPDATE));

	// Front transition: all 4 motors still active
	tailsitter.setFlightPhase(ActuatorEffectiveness::FlightPhase::TRANSITION_HF_TO_FF);
	EXPECT_EQ(tailsitter.getStoppedMotors(), 0u);
	EXPECT_FALSE(tailsitter.getEffectivenessMatrix(config, EffectivenessUpdateReason::NO_EXTERNAL_UPDATE));

	// Forward flight: motors 2 and 4 stopped and zeroed in effectiveness matrix
	tailsitter.setFlightPhase(ActuatorEffectiveness::FlightPhase::FORWARD_FLIGHT);
	EXPECT_EQ(tailsitter.getStoppedMotors(), 0b1010u);

	config = {};
	EXPECT_TRUE(tailsitter.getEffectivenessMatrix(config, EffectivenessUpdateReason::NO_EXTERNAL_UPDATE));

	for (int axis = 0; axis < ActuatorEffectiveness::NUM_AXES; ++axis) {
		EXPECT_FLOAT_EQ(config.effectiveness_matrices[0](axis, 1), 0.0f);
		EXPECT_FLOAT_EQ(config.effectiveness_matrices[0](axis, 3), 0.0f);
	}

	EXPECT_FLOAT_EQ(config.effectiveness_matrices[0]((int)ActuatorEffectiveness::ControlAxis::THRUST_Z, 0), -1.0f);
	EXPECT_FLOAT_EQ(config.effectiveness_matrices[0]((int)ActuatorEffectiveness::ControlAxis::THRUST_Z, 2), -1.0f);

	// Back transition: all 4 motors restored
	tailsitter.setFlightPhase(ActuatorEffectiveness::FlightPhase::TRANSITION_FF_TO_HF);
	EXPECT_EQ(tailsitter.getStoppedMotors(), 0u);

	config = {};
	EXPECT_TRUE(tailsitter.getEffectivenessMatrix(config, EffectivenessUpdateReason::NO_EXTERNAL_UPDATE));

	for (int i = 0; i < 4; ++i) {
		EXPECT_FLOAT_EQ(config.effectiveness_matrices[0]((int)ActuatorEffectiveness::ControlAxis::THRUST_Z, i), -1.0f);
	}
}
