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
 * @file recovery_altitude.hpp
 *
 * Guided Abort recovery altitude.
 */

#pragma once

#include <px4_platform_common/defines.h>

namespace striker
{

/**
 * Altitude (AMSL) a Guided Abort repositions to.
 *
 * PX4 has no terrain map, so the only ground heights known here are home and
 * the target. STR_REC_ALT is a clearance above the higher of the two, and the
 * result never commands a descent: an abort only ever holds or climbs.
 * Terrain elsewhere on the recovery leg is not known and not accounted for.
 *
 * Unknown inputs are passed as NAN and ignored. Returns NAN only when all are
 * unknown, which DO_REPOSITION treats as "keep the current altitude".
 *
 * @param current_amsl vehicle altitude [m AMSL]
 * @param home_amsl    home altitude [m AMSL]
 * @param target_amsl  most recent strike target altitude [m AMSL]
 * @param clearance    STR_REC_ALT [m]
 */
static inline float recovery_altitude(float current_amsl, float home_amsl, float target_amsl, float clearance)
{
	const float candidates[] = {current_amsl, home_amsl + clearance, target_amsl + clearance};
	float alt = NAN;

	for (const float c : candidates) {
		if (PX4_ISFINITE(c) && (!PX4_ISFINITE(alt) || c > alt)) {
			alt = c;
		}
	}

	return alt;
}

} // namespace striker
