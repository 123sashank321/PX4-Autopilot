uint64 timestamp        # time since system start (microseconds)

float32 x               # Target NED-x / North [m]
float32 y               # Target NED-y / East  [m]
float32 z               # Target NED-z / Down  [m]  (positive = below home)

float32 ip_x            # Initial Point NED-x [m]
float32 ip_y            # Initial Point NED-y [m]
float32 ip_z            # Initial Point NED-z [m]  (negative = above home)

float32 ahp_x           # Attack Heading Point NED-x [m]
float32 ahp_y           # Attack Heading Point NED-y [m]
float32 ahp_z           # Attack Heading Point NED-z [m]

float32 x_kinematic     # Horizontal reach of terminal dive [m] — TERMINAL transition threshold

# Flight-profile parameters, snapshotted from STR_* at designation time so the
# guidance flies the same numbers the IP/AHP geometry was computed with.
float32 cruise_speed    # [m/s] commanded EAS during INGRESS/ALIGNMENT (STR_CRUISE_SPD)
float32 loiter_radius   # [m] IP reference radius for GCS display (STR_LOITER_RAD)
float32 dive_vne        # [m/s] TERMINAL dive-only overspeed threshold, separate from cruise FW_AIRSPD_MAX (STR_DIVE_VNE)
float32 dive_pitch_lim  # [rad] TERMINAL dive-only nose-down pitch magnitude, separate from cruise FW_P_LIM_MIN (STR_DIVE_PITCH)
float32 dive_throttle   # [0..1] TERMINAL dive throttle setpoint (STR_DIVE_THR)
uint8 miss_action       # action when TERMINAL detects the dive has passed closest approach and is diverging (STR_MISS_ACT)

uint8 MISS_ACTION_DISABLED  = 0  # no automatic action (legacy: PN keeps running on a receding target)
uint8 MISS_ACTION_ABORT     = 1  # RECOVERY pitch ramp, then cancel the strike (same as a GCS Abort)
uint8 MISS_ACTION_TERMINATE = 2  # immediate MAV_CMD_DO_FLIGHTTERMINATION, no pitch ramp

# Increments only on a genuine new MAV_CMD_USER_1 STRIKE command. The 10 Hz
# heartbeat and EKF-reset re-projection republish the SAME value, so Commander
# can tell "still the strike already flown/departed from" apart from "a fresh
# designation" and avoid silently auto-resuming after a failsafe clears.
uint32 designation_id

bool active             # Guidance activation state
uint8 action_type       # 0=Strike, 1=Abort

uint8 ACTION_STRIKE = 0
uint8 ACTION_ABORT = 1
