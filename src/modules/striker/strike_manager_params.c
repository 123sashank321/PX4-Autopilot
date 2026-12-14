/**
 * @file strike_manager_params.c
 * Strike Manager parameters
 *
 * @author PX4 Development Team
 */

/**
 * Strike Recovery Clearance
 *
 * Height a Guided Abort climbs to above the higher of home and the most recent
 * strike target. An abort never descends: if the vehicle is already higher, it
 * holds its current altitude. PX4 has no terrain data, so terrain elsewhere on
 * the recovery leg is not accounted for.
 *
 * @unit m
 * @min 10
 * @max 500
 * @decimal 1
 * @increment 1
 * @group Striker
 */
PARAM_DEFINE_FLOAT(STR_REC_ALT, 100.0f);

/**
 * Strike Initial Point Altitude (AGL above home)
 *
 * Height above home the aircraft must reach before the ALIGNMENT phase.
 * Determines x_kinematic (horizontal dive reach): x_k = STR_IP_ALT / tan(STR_DIVE_ANG).
 *
 * @unit m
 * @min 20
 * @max 1000
 * @decimal 1
 * @increment 5
 * @group Striker
 */
PARAM_DEFINE_FLOAT(STR_IP_ALT, 100.0f);

/**
 * Strike Terminal Dive Angle
 *
 * Angle below horizontal at which the APN terminal dive is initiated.
 * Smaller angle = shallower dive, longer approach distance.
 *
 * @unit deg
 * @min 5
 * @max 80
 * @decimal 1
 * @increment 1
 * @group Striker
 */
PARAM_DEFINE_FLOAT(STR_DIVE_ANG, 20.0f);

/**
 * Strike Alignment Standoff Distance
 *
 * Extra distance placed between AHP and the Initial Point, beyond x_kinematic,
 * reserved for the ALIGNMENT leg to actually straighten onto the attack
 * bearing before TERMINAL may start (see STR_MISS_ACT / the ALIGNMENT-heading
 * check in StrikeGuidance). x_buffer = STR_ALIGN_DIST directly, in meters.
 *
 * Previously computed as STR_CRUISE_SPD * STR_SETTLE_T (a settle TIME
 * converted to distance via an assumed speed). That assumed speed is not
 * always what the aircraft actually flies — e.g. INGRESS's fast-descent
 * sub-phase bypasses TECS entirely and does not track STR_CRUISE_SPD at all
 * — so the resulting distance was only ever an approximation. Setting the
 * distance directly removes that indirection; STR_SETTLE_T is gone.
 *
 * @unit m
 * @min 15
 * @max 300
 * @decimal 0
 * @increment 5
 * @group Striker
 */
PARAM_DEFINE_FLOAT(STR_ALIGN_DIST, 80.0f);

/**
 * Strike Approach Cruise Speed
 *
 * Commanded equivalent airspeed during INGRESS (except its fast-descent
 * sub-phase, where pitch and throttle are both commanded directly and TECS
 * — and therefore this setpoint — is bypassed) and ALIGNMENT. TECS tracks
 * this as a real setpoint, it is not geometry-only.
 *
 * @unit m/s
 * @min 5
 * @max 50
 * @decimal 1
 * @increment 1
 * @group Striker
 */
PARAM_DEFINE_FLOAT(STR_CRUISE_SPD, 15.0f);

/**
 * Strike IP Reference Radius
 *
 * Reference radius sent to QGC for the IP map circle display. No longer
 * controls an orbit — INGRESS flies straight through the IP into ALIGNMENT.
 *
 * @unit m
 * @min 20
 * @max 500
 * @decimal 0
 * @increment 10
 * @group Striker
 */
PARAM_DEFINE_FLOAT(STR_LOITER_RAD, 80.0f);

/**
 * Strike Terminal Dive Never-Exceed Speed
 *
 * Airspeed ceiling used ONLY during the TERMINAL dive's overspeed protection
 * (shallows the dive to a fixed angle above this speed). Deliberately
 * separate from FW_AIRSPD_MAX: TERMINAL commands full throttle for a steep
 * powered dive, which is expected to exceed the normal cruise airspeed
 * ceiling almost immediately — reusing FW_AIRSPD_MAX here made the shallow-
 * dive protection active for the entire dive by default, not as a genuine
 * emergency fallback, and prevented the aircraft from ever reaching the
 * commanded dive angle.
 *
 * Set this to the airframe's actual structural never-exceed speed for a
 * dive, NOT simply raised to avoid the shallowing behavior — this is a
 * genuine airspeed limit, and setting it above what the airframe can safely
 * withstand risks structural failure during the dive.
 *
 * @unit m/s
 * @min 10
 * @max 100
 * @decimal 1
 * @increment 1
 * @group Striker
 */
PARAM_DEFINE_FLOAT(STR_DIVE_VNE, 35.0f);

/**
 * Strike Terminal Dive Steepest Nose-Down Pitch
 *
 * Magnitude of the steepest nose-down pitch angle the TERMINAL phase's
 * elevation-angle pursuit may command. Deliberately separate from
 * FW_P_LIM_MIN: that parameter governs the airframe's EVERYDAY flight
 * envelope (typically a shallow, conservative descent limit — e.g. -15 deg
 * on the stock advanced_plane airframes) and was never tuned with "also used
 * for an intentional full-power terminal dive" in mind. Reusing it here
 * capped every strike dive to the same shallow angle as a normal descent,
 * which is far too flat to close on the target accurately.
 *
 * This is NOT license to ignore the airframe's real capability the way the
 * old hardcoded +/-45 deg limit did (that was the actual bug it replaced) —
 * it is a separate, deliberately-configured limit specifically for the
 * strike dive, which the operator must set based on real bench/flight
 * testing of this specific airframe, not simply maximized.
 *
 * RECOVERY's nose-UP pull-out bound still uses FW_P_LIM_MAX unchanged —
 * over-rotating nose-up risks a stall/over-G in any mode, strike included,
 * so that limit is intentionally not overridden here.
 *
 * @unit deg
 * @min 15
 * @max 85
 * @decimal 1
 * @increment 1
 * @group Striker
 */
PARAM_DEFINE_FLOAT(STR_DIVE_PITCH, 60.0f);

/**
 * Strike Terminal Dive Throttle
 *
 * Throttle commanded during the TERMINAL APN dive.
 * For aircraft using differential thrust for pitch (e.g. quadtailsitter),
 * values below 1.0 (e.g. 0.7-0.8) are required to leave control authority
 * headroom for pitch control.
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.05
 * @group Striker
 */
PARAM_DEFINE_FLOAT(STR_DIVE_THR, 0.80f);

/**
 * Strike Terminal Miss Action
 *
 * What StrikeGuidance does on its own when it detects the TERMINAL dive has
 * passed its closest point and is now diverging (closing range growing
 * again instead of shrinking) — i.e. the aircraft has flown past the target
 * without reaching it. Without this, nothing in TERMINAL notices a miss: the
 * proportional-navigation law keeps commanding a bank/pitch correction
 * toward an ever-more-distant point indefinitely, with no automatic
 * recovery or abort.
 *
 * 0: Disabled — no automatic action (legacy behavior). TERMINAL keeps
 *    running PN guidance even after the closing range starts increasing.
 *    Only useful for analyzing the raw PN response; not recommended for
 *    normal operation.
 * 1: Abort — pitch/throttle ramp to level flight (same ramp as any other
 *    TERMINAL->RECOVERY transition), then cancel the strike exactly like a
 *    GCS-issued Abort. Commander restores the previously active mode
 *    (e.g. resumes the mission).
 * 2: Terminate — immediately commands MAV_CMD_DO_FLIGHTTERMINATION. No
 *    pitch-up ramp. Intended for deliberately ending the flight on a miss
 *    (e.g. scoring/grading a strike attempt in simulation); do not enable
 *    on hardware you do not intend to lose.
 *
 * @min 0
 * @max 2
 * @value 0 Disabled
 * @value 1 Abort
 * @value 2 Terminate
 * @group Striker
 */
PARAM_DEFINE_INT32(STR_MISS_ACT, 1);
