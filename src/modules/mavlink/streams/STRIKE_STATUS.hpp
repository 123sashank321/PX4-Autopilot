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


#ifndef STRIKE_STATUS_HPP
#define STRIKE_STATUS_HPP

#include <uORB/topics/strike_status.h>

// Sends strike guidance progress (phase, Initial Point, Attack Heading Point, IP orbit
// radius) as a group of NAMED_VALUE_INT messages. Lat/lon go out as degE7 so no precision
// is lost:
//   STR_PHASE   phase (strike_status_s::PHASE_*)
//   STR_IP_LAT  STR_IP_LON   Initial Point [degE7]
//   STR_AH_LAT  STR_AH_LON   Attack Heading Point [degE7]
//   STR_IP_RAD  IP holding-orbit radius [dm]
class MavlinkStreamStrikeStatus : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamStrikeStatus(mavlink); }

	static constexpr const char *get_name_static() { return "STRIKE_STATUS"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_NAMED_VALUE_INT; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _strike_status_sub.advertised() ? NUM_VALUES * (MAVLINK_MSG_ID_NAMED_VALUE_INT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES) : 0;
	}

private:
	explicit MavlinkStreamStrikeStatus(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	static constexpr unsigned NUM_VALUES = 6;

	uORB::Subscription _strike_status_sub{ORB_ID(strike_status)};

	void send_value(uint32_t time_boot_ms, const char *name, int32_t value)
	{
		mavlink_named_value_int_t msg{};
		msg.time_boot_ms = time_boot_ms;
		strncpy(msg.name, name, sizeof(msg.name)); // names are exactly 10 chars or shorter, no terminator required
		msg.value = value;
		mavlink_msg_named_value_int_send_struct(_mavlink->get_channel(), &msg);
	}

	bool send() override
	{
		strike_status_s status;

		// Only sent while fw_mode_manager is publishing, i.e. during a strike
		if (_strike_status_sub.update(&status)) {
			const uint32_t t = status.timestamp / 1000ULL;
			send_value(t, "STR_PHASE", status.phase);
			send_value(t, "STR_IP_LAT", static_cast<int32_t>(round(status.ip_lat * 1e7)));
			send_value(t, "STR_IP_LON", static_cast<int32_t>(round(status.ip_lon * 1e7)));
			send_value(t, "STR_AH_LAT", static_cast<int32_t>(round(status.ahp_lat * 1e7)));
			send_value(t, "STR_AH_LON", static_cast<int32_t>(round(status.ahp_lon * 1e7)));
			send_value(t, "STR_IP_RAD", static_cast<int32_t>(round(status.ip_orbit_radius_m * 10.f)));
			return true;
		}

		return false;
	}
};

#endif // STRIKE_STATUS_HPP
