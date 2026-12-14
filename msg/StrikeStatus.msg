# Strike guidance progress, published by fw_mode_manager while the vehicle is in STRIKE.
# Streamed to the GCS as NAMED_VALUE_INT (STRIKE_STATUS stream) so it can show the
# current phase and draw the two-point trajectory plus the IP holding orbit.

uint64 timestamp        # time since system start (microseconds)

uint8 phase             # current guidance phase (StrikeGuidance::State)
uint8 PHASE_INGRESS = 0     # flying to the Initial Point
uint8 PHASE_ALIGNMENT = 1   # flying IP -> AHP on the attack bearing
uint8 PHASE_TERMINAL = 2    # proportional-navigation dive
uint8 PHASE_RECOVERY = 3    # abort out of the dive

float64 ip_lat          # Initial Point latitude [deg]
float64 ip_lon          # Initial Point longitude [deg]
float64 ahp_lat         # Attack Heading Point latitude [deg]
float64 ahp_lon         # Attack Heading Point longitude [deg]

float32 ip_orbit_radius_m   # IP holding-orbit radius [m] (StrikeTarget.loiter_radius), 0 = not yet known
