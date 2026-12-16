#include "mode.h"
#include "Plane.h"
#include "mode_kartal.h"

#include <AP_Math/AP_Math.h>
#include <cstdarg>
#include <cstdio>
#include <cmath>

// ====================== small utils ======================
static inline int32_t deg_to_cd(float deg) { return (int32_t)lroundf(deg * 100.0f); }
static inline float   cd_to_deg(int32_t cd) { return ((float)cd) * 0.01f; }
static inline float   rad_to_deg_f(float r) { return r * 57.29577951308232f; }
static inline float   deg_to_rad_f(float d) { return d * 0.017453292519943295f; }

// KARTAL MPC runs as a high-level guidance controller.  The ArduPlane attitude
// loops continue at their normal rate while this expensive search is limited
// to 10 Hz.  Hard bounds below protect the flight loop even if older saved
// parameters still contain a dense grid or a long horizon.
static constexpr uint32_t KARTAL_MPC_PERIOD_MS = 100U;
static constexpr int16_t  KARTAL_MPC_HORIZON_MAX = 10;
static constexpr float KARTAL_NAV_ROLL_STEP_MIN_DEG = 6.0f;
static constexpr float KARTAL_NAV_PITCH_STEP_MIN_DEG = 3.0f;
static constexpr float KARTAL_PRE_ROLL_STEP_MIN_DEG = 6.0f;
static constexpr float KARTAL_PRE_PITCH_STEP_MIN_DEG = 3.0f;
static constexpr float KARTAL_DIVE_ROLL_STEP_MIN_DEG = 6.0f;
static constexpr float KARTAL_DIVE_PITCH_STEP_MIN_DEG = 4.0f;

// ============================================================================
// Parameter definitions
// Final names assume ModeKartal is registered with the prefix "KRTL_".
// ============================================================================

const AP_Param::GroupInfo ModeKartal::MissionParams::var_info[] = {
    // @Param: LAT
    // @DisplayName: KARTAL target latitude E7
    // @Description: Target latitude multiplied by 1e7. Example -35.3632647 becomes -353632647.
    // AP_Param stores static defaults in a float slot. The explicit float cast
    // prevents C++ narrowing errors. The parameter itself remains AP_Int32, so
    // values written later through MAVLink/MAVROS retain E7 integer format.
    AP_GROUPINFO("LAT",       1, ModeKartal::MissionParams, target_lat_e7, float(-353632647)),

    // @Param: LON
    // @DisplayName: KARTAL target longitude E7
    // @Description: Target longitude multiplied by 1e7. Example 149.1650723 becomes 1491650723.
    AP_GROUPINFO("LON",       2, ModeKartal::MissionParams, target_lon_e7, float(1491650723)),

    // @Param: CMD
    // @DisplayName: KARTAL runtime command
    // @Description: One-shot command. It is automatically reset to zero after handling.
    // @Values: 0:None,1:Controlled recover,2:Immediate FBWA,3:Immediate AUTO,4:Restart NAV phase
    AP_GROUPINFO("CMD",       3, ModeKartal::MissionParams, command, 0),

    // @Param: TRIG
    // @DisplayName: KARTAL trigger distance
    // @Units: m
    // @Range: 20 5000
    AP_GROUPINFO("TRIG",      4, ModeKartal::MissionParams, trigger_dist_m, 210.0f),

    // @Param: ALT_MIN
    // @DisplayName: Minimum relative altitude for KARTAL trigger
    // @Units: m
    // @Range: 0 10000
    AP_GROUPINFO("ALT_MIN",   5, ModeKartal::MissionParams, start_alt_min_m, 110.0f),

    // @Param: FLOOR
    // @DisplayName: KARTAL recovery floor altitude
    // @Description: Home-relative altitude used with FLOOR_MRG to start recovery.
    // @Units: m
    // @Range: 0 10000
    AP_GROUPINFO("FLOOR",     6, ModeKartal::MissionParams, floor_alt_m, 35.0f),

    // @Param: FLOOR_MRG
    // @DisplayName: KARTAL floor margin
    // @Units: m
    // @Range: 0 200
    AP_GROUPINFO("FLOOR_MRG", 7, ModeKartal::MissionParams, floor_margin_m, 4.0f),

    // @Param: SKIP_PRE
    // @DisplayName: Skip PRE_ALIGN after trigger
    // @Values: 0:Use PRE_ALIGN,1:Enter KARTAL directly
    AP_GROUPINFO("SKIP_PRE",  8, ModeKartal::MissionParams, skip_prealign, 0),

    // @Param: PIT_CMD
    // @DisplayName: Baseline KARTAL pitch
    // @Units: deg
    // @Range: -89 -5
    AP_GROUPINFO("PIT_CMD",   9, ModeKartal::MissionParams, dive_pitch_deg, -45.0f),

    // @Param: THR
    // @DisplayName: KARTAL throttle
    // @Range: 0 1
    AP_GROUPINFO("THR",      10, ModeKartal::MissionParams, dive_throttle, 0.90f),

    // @Param: TIME_EN
    // @DisplayName: Enable KARTAL time limit
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("TIME_EN",  11, ModeKartal::MissionParams, dive_time_enable, 0),

    // @Param: TIME_MAX
    // @DisplayName: Maximum KARTAL duration
    // @Units: s
    // @Range: 0.2 120
    AP_GROUPINFO("TIME_MAX", 12, ModeKartal::MissionParams, dive_time_max_s, 12.0f),

    // @Param: REC_PIT
    // @DisplayName: Recovery pitch
    // @Units: deg
    // @Range: -10 45
    AP_GROUPINFO("REC_PIT",  13, ModeKartal::MissionParams, recover_pitch_deg, 22.0f),

    // @Param: REC_THR
    // @DisplayName: Recovery throttle
    // @Range: 0 1
    AP_GROUPINFO("REC_THR",  14, ModeKartal::MissionParams, recover_throttle, 0.85f),

    // @Param: REC_TIME
    // @DisplayName: Recovery duration
    // @Units: s
    // @Range: 0 60
    AP_GROUPINFO("REC_TIME", 15, ModeKartal::MissionParams, recover_time_s, 4.5f),

    // @Param: LIM_RLL
    // @DisplayName: KARTAL hard roll output limit
    // @Units: deg
    // @Range: 5 80
    AP_GROUPINFO("LIM_RLL",  16, ModeKartal::MissionParams, limit_roll_deg, 45.0f),

    // @Param: LIM_PUP
    // @DisplayName: KARTAL hard pitch-up output limit
    // @Units: deg
    // @Range: 0 60
    AP_GROUPINFO("LIM_PUP",  17, ModeKartal::MissionParams, limit_pitch_up_deg, 30.0f),

    // @Param: LIM_PDN
    // @DisplayName: KARTAL hard pitch-down output limit
    // @Units: deg
    // @Range: 0 89
    AP_GROUPINFO("LIM_PDN",  18, ModeKartal::MissionParams, limit_pitch_down_deg, 60.0f),

    AP_GROUPEND
};

const AP_Param::GroupInfo ModeKartal::NavParams::var_info[] = {
    // @Param: MPC_EN
    // @DisplayName: Use FBWA MPC navigation before trigger
    // @Values: 0:L1 fallback,1:MPC
    AP_GROUPINFO("MPC_EN",   1, ModeKartal::NavParams, mpc_enable, 0),

    // @Param: THR
    // @DisplayName: NAV throttle
    // @Range: 0 1
    AP_GROUPINFO("THR",      2, ModeKartal::NavParams, throttle, 0.66f),

    // @Param: ALT_HLD
    // @DisplayName: Enable NAV altitude hold pitch reference
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("ALT_HLD",  3, ModeKartal::NavParams, alt_hold_enable, 1),

    // @Param: ALT_TGT
    // @DisplayName: NAV relative altitude target
    // @Description: Negative value locks the current relative altitude when KARTAL mode is entered.
    // @Units: m
    AP_GROUPINFO("ALT_TGT",  4, ModeKartal::NavParams, alt_target_m, -1.0f),

    // @Param: ALT_KP
    // @DisplayName: NAV altitude-to-pitch gain
    AP_GROUPINFO("ALT_KP",   5, ModeKartal::NavParams, alt_kp_pitch, 0.22f),

    // @Param: PIT_REF
    // @DisplayName: NAV fixed pitch reference
    // @Units: deg
    AP_GROUPINFO("PIT_REF",  6, ModeKartal::NavParams, pitch_ref_deg, 0.0f),

    // @Param: PIT_MIN
    // @DisplayName: NAV minimum pitch command
    // @Units: deg
    AP_GROUPINFO("PIT_MIN",  7, ModeKartal::NavParams, pitch_min_deg, -7.0f),

    // @Param: PIT_MAX
    // @DisplayName: NAV maximum pitch command
    // @Units: deg
    AP_GROUPINFO("PIT_MAX",  8, ModeKartal::NavParams, pitch_max_deg, 8.0f),

    // @Param: RLL_MAX
    // @DisplayName: NAV MPC maximum roll command
    // @Units: deg
    AP_GROUPINFO("RLL_MAX",  9, ModeKartal::NavParams, roll_max_deg, 20.0f),

    // @Param: RGRID
    // @DisplayName: NAV MPC roll grid
    // @Units: deg
    AP_GROUPINFO("RGRID",  10, ModeKartal::NavParams, roll_grid_deg, 6.0f),

    // @Param: PGRID
    // @DisplayName: NAV MPC pitch grid
    // @Units: deg
    AP_GROUPINFO("PGRID",  11, ModeKartal::NavParams, pitch_grid_deg, 3.0f),

    // @Param: L1_EN
    // @DisplayName: Enable L1 fallback navigation
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("L1_EN",   12, ModeKartal::NavParams, l1_enable, 1),

    // @Param: ASST_EN
    // @DisplayName: Enable heading assist over L1
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("ASST_EN", 13, ModeKartal::NavParams, assist_enable, 0),

    // @Param: ASST_KP
    // @DisplayName: L1 heading assist roll gain
    AP_GROUPINFO("ASST_KP", 14, ModeKartal::NavParams, assist_kp_roll, 0.10f),

    // @Param: A_MAX
    // @DisplayName: L1 heading assist maximum roll
    // @Units: deg
    AP_GROUPINFO("A_MAX",   15, ModeKartal::NavParams, assist_roll_max_deg, 12.0f),

    // @Param: A_BLD
    // @DisplayName: L1 heading assist blend
    // @Range: 0 1
    AP_GROUPINFO("A_BLD",   16, ModeKartal::NavParams, assist_blend, 0.15f),

    // @Param: FB_THR
    // @DisplayName: NAV fallback throttle
    // @Range: 0 1
    AP_GROUPINFO("FB_THR",  17, ModeKartal::NavParams, fallback_throttle, 0.55f),

    AP_GROUPEND
};

const AP_Param::GroupInfo ModeKartal::PreAlignParams::var_info[] = {
    // @Param: MPC_EN
    // @DisplayName: Use MPC during PRE_ALIGN
    // @Values: 0:Legacy roll controller,1:MPC
    AP_GROUPINFO("MPC_EN",   1, ModeKartal::PreAlignParams, mpc_enable, 0),

    // @Param: TOL
    // @DisplayName: PRE_ALIGN heading tolerance
    // @Units: deg
    AP_GROUPINFO("TOL",      2, ModeKartal::PreAlignParams, heading_tolerance_deg, 4.0f),

    // @Param: TIME
    // @DisplayName: PRE_ALIGN timeout
    // @Units: s
    AP_GROUPINFO("TIME",     3, ModeKartal::PreAlignParams, timeout_s, 5.0f),

    // @Param: LEG_KP
    // @DisplayName: Legacy PRE_ALIGN roll gain
    AP_GROUPINFO("LEG_KP",   4, ModeKartal::PreAlignParams, legacy_kp_roll, 0.30f),

    // @Param: LEG_MAX
    // @DisplayName: Legacy PRE_ALIGN roll limit
    // @Units: deg
    AP_GROUPINFO("LEG_MAX",  5, ModeKartal::PreAlignParams, legacy_roll_max_deg, 12.0f),

    // @Param: THR
    // @DisplayName: PRE_ALIGN throttle
    // @Range: 0 1
    AP_GROUPINFO("THR",      6, ModeKartal::PreAlignParams, throttle, 0.65f),

    // @Param: PIT_REF
    // @DisplayName: PRE_ALIGN pitch reference
    // @Units: deg
    AP_GROUPINFO("PIT_REF",  7, ModeKartal::PreAlignParams, pitch_ref_deg, 0.0f),

    // @Param: PIT_MIN
    // @DisplayName: PRE_ALIGN minimum pitch
    // @Units: deg
    AP_GROUPINFO("PIT_MIN",  8, ModeKartal::PreAlignParams, pitch_min_deg, -6.0f),

    // @Param: PIT_MAX
    // @DisplayName: PRE_ALIGN maximum pitch
    // @Units: deg
    AP_GROUPINFO("PIT_MAX",  9, ModeKartal::PreAlignParams, pitch_max_deg, 6.0f),

    // @Param: RLL_MAX
    // @DisplayName: PRE_ALIGN MPC maximum roll
    // @Units: deg
    AP_GROUPINFO("RLL_MAX", 10, ModeKartal::PreAlignParams, roll_max_deg, 20.0f),

    // @Param: RGRID
    // @DisplayName: PRE_ALIGN MPC roll grid
    // @Units: deg
    AP_GROUPINFO("RGRID",  11, ModeKartal::PreAlignParams, roll_grid_deg, 6.0f),

    // @Param: PGRID
    // @DisplayName: PRE_ALIGN MPC pitch grid
    // @Units: deg
    AP_GROUPINFO("PGRID",  12, ModeKartal::PreAlignParams, pitch_grid_deg, 3.0f),

    AP_GROUPEND
};

const AP_Param::GroupInfo ModeKartal::LosParams::var_info[] = {
    // @Param: EN
    // @DisplayName: Enable LOS pitch reference
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("EN",      1, ModeKartal::LosParams, enable, 1),

    // @Param: TGT_ALT
    // @DisplayName: LOS target relative altitude
    // @Units: m
    AP_GROUPINFO("TGT_ALT", 2, ModeKartal::LosParams, target_alt_m, 0.0f),

    // @Param: PIT_MIN
    // @DisplayName: Minimum nose-down pitch magnitude
    // @Units: deg
    AP_GROUPINFO("PIT_MIN", 3, ModeKartal::LosParams, pitch_min_down_deg, 12.0f),

    // @Param: PIT_MAX
    // @DisplayName: Maximum nose-down pitch magnitude
    // @Units: deg
    AP_GROUPINFO("PIT_MAX", 4, ModeKartal::LosParams, pitch_max_down_deg, 58.0f),

    // @Param: BLEND
    // @DisplayName: LOS versus baseline pitch blend
    // @Range: 0 1
    AP_GROUPINFO("BLEND",   5, ModeKartal::LosParams, blend, 0.85f),

    // @Param: FILT
    // @DisplayName: LOS pitch reference filter alpha
    // @Range: 0 1
    AP_GROUPINFO("FILT",    6, ModeKartal::LosParams, filter_alpha, 0.18f),

    AP_GROUPEND
};

const AP_Param::GroupInfo ModeKartal::EstimatorParams::var_info[] = {
    // @Param: SPD_DEF
    // @DisplayName: Default prediction ground speed
    // @Units: m/s
    AP_GROUPINFO("SPD_DEF", 1, ModeKartal::EstimatorParams, default_speed_mps, 19.0f),

    // @Param: SPD_MIN
    // @DisplayName: Minimum prediction ground speed
    // @Units: m/s
    AP_GROUPINFO("SPD_MIN", 2, ModeKartal::EstimatorParams, min_speed_mps, 9.0f),

    // @Param: SPD_MAX
    // @DisplayName: Maximum prediction ground speed
    // @Units: m/s
    AP_GROUPINFO("SPD_MAX", 3, ModeKartal::EstimatorParams, max_speed_mps, 38.0f),

    // @Param: FILT
    // @DisplayName: Speed estimator filter alpha
    // @Range: 0 1
    AP_GROUPINFO("FILT",    4, ModeKartal::EstimatorParams, filter_alpha, 0.20f),

    AP_GROUPEND
};

const AP_Param::GroupInfo ModeKartal::MpcParams::var_info[] = {
    // @Param: VEC_EN
    // @DisplayName: Enable target-bearing vector filter
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("VEC_EN",  1, ModeKartal::MpcParams, vector_filter_enable, 1),

    // @Param: VEC_A
    // @DisplayName: Target-bearing filter alpha
    // @Range: 0 1
    AP_GROUPINFO("VEC_A",   2, ModeKartal::MpcParams, vector_filter_alpha, 0.18f),

    // @Param: N
    // @DisplayName: MPC prediction horizon steps
    // @Range: 1 10
    AP_GROUPINFO("N",       3, ModeKartal::MpcParams, horizon_steps, 8),

    // @Param: DT
    // @DisplayName: MPC prediction time step
    // @Units: s
    // @Range: 0.01 0.5
    AP_GROUPINFO("DT",      4, ModeKartal::MpcParams, dt_s, 0.08f),

    // @Param: QVEC
    AP_GROUPINFO("QVEC",    5, ModeKartal::MpcParams, q_vector, 3.5f),
    // @Param: QCROSS
    AP_GROUPINFO("QCROSS",  6, ModeKartal::MpcParams, q_cross_track, 0.060f),
    // @Param: QPIT
    AP_GROUPINFO("QPIT",    7, ModeKartal::MpcParams, q_pitch, 8.0f),
    // @Param: QTERM
    AP_GROUPINFO("QTERM",   8, ModeKartal::MpcParams, q_terminal, 0.30f),
    // @Param: QFLOOR
    AP_GROUPINFO("QFLOOR",  9, ModeKartal::MpcParams, q_floor, 6000.0f),

    // @Param: RROLL
    AP_GROUPINFO("RROLL",  10, ModeKartal::MpcParams, r_roll, 0.20f),
    // @Param: RPIT
    AP_GROUPINFO("RPIT",   11, ModeKartal::MpcParams, r_pitch, 0.060f),
    // @Param: RDROLL
    AP_GROUPINFO("RDROLL", 12, ModeKartal::MpcParams, r_delta_roll, 5.00f),
    // @Param: RDPIT
    AP_GROUPINFO("RDPIT",  13, ModeKartal::MpcParams, r_delta_pitch, 2.40f),
    // @Param: RPREF
    AP_GROUPINFO("RPREF",  14, ModeKartal::MpcParams, r_pitch_reference, 1.10f),

    // @Param: KR
    AP_GROUPINFO("KR",     15, ModeKartal::MpcParams, model_kr, 2.8f),
    // @Param: KP
    AP_GROUPINFO("KP",     16, ModeKartal::MpcParams, model_kp, 2.0f),

    // @Param: RLL_MAX
    // @Units: deg
    AP_GROUPINFO("RLL_MAX",17, ModeKartal::MpcParams, roll_command_max_deg, 14.0f),
    // @Param: RGRID
    // @Units: deg
    AP_GROUPINFO("RGRID",  18, ModeKartal::MpcParams, roll_grid_deg, 6.0f),
    // @Param: PGRID
    // @Units: deg
    AP_GROUPINFO("PGRID",  19, ModeKartal::MpcParams, pitch_grid_deg, 4.0f),
    // @Param: PIT_MIN
    // @Units: deg
    AP_GROUPINFO("PIT_MIN",20, ModeKartal::MpcParams, pitch_min_down_deg, 12.0f),
    // @Param: PIT_MAX
    // @Units: deg
    AP_GROUPINFO("PIT_MAX",21, ModeKartal::MpcParams, pitch_max_down_deg, 58.0f),

    // @Param: RSLEW
    // @Units: deg/s
    AP_GROUPINFO("RSLEW",  22, ModeKartal::MpcParams, roll_slew_deg_s, 18.0f),
    // @Param: PSLEW
    // @Units: deg/s
    AP_GROUPINFO("PSLEW",  23, ModeKartal::MpcParams, pitch_slew_deg_s, 25.0f),
    // @Param: CFILT
    // @Range: 0 1
    AP_GROUPINFO("CFILT",  24, ModeKartal::MpcParams, command_filter_alpha, 0.30f),
    // @Param: RLL_DB
    // @Units: deg
    AP_GROUPINFO("RLL_DB", 25, ModeKartal::MpcParams, roll_deadband_deg, 2.5f),
    // @Param: PIT_DB
    // @Units: deg
    AP_GROUPINFO("PIT_DB", 26, ModeKartal::MpcParams, pitch_deadband_deg, 0.8f),

    AP_GROUPEND
};

const AP_Param::GroupInfo ModeKartal::var_info[] = {
    AP_SUBGROUPINFO(mission,   "",     1, ModeKartal, ModeKartal::MissionParams),
    AP_SUBGROUPINFO(nav,       "NAV_", 2, ModeKartal, ModeKartal::NavParams),
    AP_SUBGROUPINFO(pre,       "PRE_", 3, ModeKartal, ModeKartal::PreAlignParams),
    AP_SUBGROUPINFO(los,       "LOS_", 4, ModeKartal, ModeKartal::LosParams),
    AP_SUBGROUPINFO(estimator, "EST_", 5, ModeKartal, ModeKartal::EstimatorParams),
    AP_SUBGROUPINFO(mpc,       "MPC_", 6, ModeKartal, ModeKartal::MpcParams),
    AP_GROUPEND
};

ModeKartal::MissionParams::MissionParams()
{
    AP_Param::setup_object_defaults(this, var_info);
}

ModeKartal::NavParams::NavParams()
{
    AP_Param::setup_object_defaults(this, var_info);
}

ModeKartal::PreAlignParams::PreAlignParams()
{
    AP_Param::setup_object_defaults(this, var_info);
}

ModeKartal::LosParams::LosParams()
{
    AP_Param::setup_object_defaults(this, var_info);
}

ModeKartal::EstimatorParams::EstimatorParams()
{
    AP_Param::setup_object_defaults(this, var_info);
}

ModeKartal::MpcParams::MpcParams()
{
    AP_Param::setup_object_defaults(this, var_info);
}

ModeKartal::ModeKartal()
{
    AP_Param::setup_object_defaults(this, var_info);
}

// ============================================================================
// Mode lifecycle
// ============================================================================

bool ModeKartal::_enter()
{
    if (!refresh_target_from_parameters(true)) {
        plane.gcs().send_text(MAV_SEVERITY_ERROR, "KARTAL: invalid target parameters");
        return false;
    }

    // Remove a stale one-shot command that may have survived a previous run.
    if (mission.command.get() != 0) {
        mission.command.set_and_save(0);
    }

    init_runtime_state();
    enter_phase(Phase::NAVIGATE);

    plane.gcs().send_text(MAV_SEVERITY_INFO, "KARTAL: enter L1 lateral + MPC pitch");
    plane.gcs().send_text(MAV_SEVERITY_INFO, "KARTAL: smooth guidance 10Hz N<=10");
    plane.gcs().send_text(MAV_SEVERITY_INFO,
                          "KARTAL: target %.7f %.7f",
                          (double)cached_target_lat_e7_ * 1.0e-7,
                          (double)cached_target_lon_e7_ * 1.0e-7);
    return true;
}

void ModeKartal::_exit()
{
    mission.command.set(0);
    plane.gcs().send_text(MAV_SEVERITY_INFO, "KARTAL: exit");
}

void ModeKartal::update()
{
    // Coordinates can be changed while the mode is running. The new target is
    // used on the next control cycle without restarting ArduPilot.
    refresh_target_from_parameters(false);

    if (handle_runtime_command()) {
        return;
    }

    update_estimates();

    switch (phase_) {
    case Phase::NAVIGATE:
        handle_navigate();
        break;

    case Phase::PRE_ALIGN:
        handle_pre_align();
        break;

    case Phase::DIVE:
        handle_dive();
        break;

    case Phase::RECOVER:
        handle_recover();
        break;

    case Phase::DONE:
    default:
        set_nav_roll_deg(0.0f);
        set_nav_pitch_deg(0.0f);
        set_throttle_01(0.0f);
        break;
    }
}

// ============================================================================
// Runtime parameter handling
// ============================================================================

bool ModeKartal::valid_target_e7(int32_t lat_e7, int32_t lon_e7) const
{
    return lat_e7 >= -900000000 && lat_e7 <= 900000000 &&
           lon_e7 >= -1800000000 && lon_e7 <= 1800000000 &&
           !(lat_e7 == 0 && lon_e7 == 0);
}

bool ModeKartal::refresh_target_from_parameters(bool force)
{
    const int32_t lat_e7 = mission.target_lat_e7.get();
    const int32_t lon_e7 = mission.target_lon_e7.get();

    if (!valid_target_e7(lat_e7, lon_e7)) {
        target_valid_ = false;
        const uint32_t now = AP_HAL::millis();
        if (force || now - last_target_notice_ms_ >= 2000U) {
            last_target_notice_ms_ = now;
            plane.gcs().send_text(MAV_SEVERITY_ERROR,
                                  "KARTAL: bad target LAT=%ld LON=%ld",
                                  (long)lat_e7, (long)lon_e7);
        }
        return false;
    }

    if (!force && target_valid_ &&
        lat_e7 == cached_target_lat_e7_ &&
        lon_e7 == cached_target_lon_e7_) {
        return true;
    }

    cached_target_lat_e7_ = lat_e7;
    cached_target_lon_e7_ = lon_e7;
    target_valid_ = true;

    target_loc_ = plane.current_loc;
    target_loc_.lat = lat_e7;
    target_loc_.lng = lon_e7;
    // Altitude is controlled by the pitch logic, not waypoint altitude.
    target_loc_.alt = plane.current_loc.alt;

    // Reset the angle filter so an abrupt target relocation does not leave the
    // bearing filter pointing toward the previous target.
    vec_init_ = false;

    plane.gcs().send_text(MAV_SEVERITY_INFO,
                          "KARTAL: target updated %.7f %.7f",
                          (double)lat_e7 * 1.0e-7,
                          (double)lon_e7 * 1.0e-7);
    return true;
}

void ModeKartal::latch_active_dive_config()
{
    active.floor_alt_m = MAX(0.0f, mission.floor_alt_m.get());
    active.floor_margin_m = MAX(0.0f, mission.floor_margin_m.get());
    active.dive_pitch_deg = constrain_float(mission.dive_pitch_deg.get(), -89.0f, -1.0f);
    active.dive_throttle = constrain_float(mission.dive_throttle.get(), 0.0f, 1.0f);
    active.time_limit_enable = mission.dive_time_enable.get() != 0;
    active.max_time_ms = (uint32_t)lroundf(constrain_float(mission.dive_time_max_s.get(), 0.2f, 120.0f) * 1000.0f);
    active.recover_pitch_deg = constrain_float(mission.recover_pitch_deg.get(), -10.0f, 60.0f);
    active.recover_throttle = constrain_float(mission.recover_throttle.get(), 0.0f, 1.0f);
    active.recover_time_ms = (uint32_t)lroundf(constrain_float(mission.recover_time_s.get(), 0.0f, 60.0f) * 1000.0f);
}

bool ModeKartal::handle_runtime_command()
{
    const int8_t cmd = mission.command.get();
    if (cmd == 0) {
        return false;
    }

    // A MAVLink PARAM_SET may save CMD. Clear and save immediately so the
    // command can never execute again after a reboot.
    mission.command.set_and_save(0);

    switch (cmd) {
    case 1: // controlled recover
        latch_active_dive_config();
        plane.gcs().send_text(MAV_SEVERITY_WARNING, "KARTAL CMD: RECOVER");
        enter_phase(Phase::RECOVER);
        return true;

    case 2: // immediate FBWA
        plane.gcs().send_text(MAV_SEVERITY_WARNING, "KARTAL CMD: FBWA");
        plane.set_mode(plane.mode_fbwa, ModeReason::RC_COMMAND);
        return true;

    case 3: // immediate AUTO
        plane.gcs().send_text(MAV_SEVERITY_WARNING, "KARTAL CMD: AUTO");
        plane.set_mode(plane.mode_auto, ModeReason::RC_COMMAND);
        return true;

    case 4: // restart internal NAV phase
        if (!refresh_target_from_parameters(true)) {
            return true;
        }
        init_runtime_state();
        enter_phase(Phase::NAVIGATE);
        plane.gcs().send_text(MAV_SEVERITY_INFO, "KARTAL CMD: RESTART NAV");
        return true;

    default:
        plane.gcs().send_text(MAV_SEVERITY_WARNING, "KARTAL CMD: unknown %d", (int)cmd);
        return true;
    }
}

// ============================================================================
// Init / transitions
// ============================================================================

void ModeKartal::init_runtime_state()
{
    const uint32_t now = AP_HAL::millis();

    phase_start_ms_   = now;
    dive_start_ms_    = 0;
    recover_start_ms_ = 0;
    last_ctrl_ms_     = now;
    last_log_ms_      = 0;

    vec_init_ = false;
    brg_f_deg_ = bearing_to_target_deg();

    const float initial_pitch = constrain_float(mission.dive_pitch_deg.get(), -89.0f, -1.0f);
    pitch_ref_init_ = false;
    pitch_ref_f_deg_ = initial_pitch;

    prev_roll_cmd_deg_ = 0.0f;
    prev_pitch_cmd_deg_ = initial_pitch;

    nav_alt_lock_m_ = (nav.alt_target_m.get() >= 0.0f) ? nav.alt_target_m.get() : rel_alt_home_m();

    estimator_init_ = true;
    prev_est_loc_ = plane.current_loc;
    prev_est_ms_ = now;
    ground_speed_mps_ = MAX(0.0f, estimator.default_speed_mps.get());
    vertical_speed_mps_ = 0.0f;
    ground_speed_ready_ = false;
    vertical_speed_ready_ = false;
}

void ModeKartal::enter_phase(Phase p)
{
    phase_ = p;
    phase_start_ms_ = AP_HAL::millis();

    switch (p) {
    case Phase::NAVIGATE:
        reset_control_memory(nav_pitch_ref_deg());
        plane.gcs().send_text(MAV_SEVERITY_INFO,
                              nav.mpc_enable.get() != 0 ? "KARTAL: NAV FBWA-MPC" : "KARTAL: NAV L1 fallback");
        break;

    case Phase::PRE_ALIGN:
        brg_f_deg_ = bearing_to_target_deg();
        vec_init_ = true;
        reset_control_memory(pre.pitch_ref_deg.get());
        plane.gcs().send_text(MAV_SEVERITY_INFO,
                              pre.mpc_enable.get() != 0 ? "KARTAL: PRE_ALIGN FBWA-MPC" : "KARTAL: PRE_ALIGN legacy");
        break;

    case Phase::DIVE: {
        latch_active_dive_config();
        dive_start_ms_ = AP_HAL::millis();
        last_ctrl_ms_ = dive_start_ms_;

        brg_f_deg_ = bearing_to_target_deg();
        vec_init_ = true;

        const float dist_h = distance_to_target_m();
        const float pitch_ref0 = (los.enable.get() != 0) ? compute_los_pitch_ref(dist_h) : active.dive_pitch_deg;
        reset_control_memory(pitch_ref0);

        plane.gcs().send_text(MAV_SEVERITY_WARNING,
                              "KARTAL: START alt=%.1f dist=%.1f pitch=%.1f floor=%.1f",
                              rel_alt_home_m(), dist_h, pitch_ref0,
                              active.floor_alt_m + active.floor_margin_m);
        break;
    }

    case Phase::RECOVER:
        // If RECOVER was requested before DIVE, make sure recovery values are current.
        if (dive_start_ms_ == 0) {
            latch_active_dive_config();
        }
        recover_start_ms_ = AP_HAL::millis();
        plane.gcs().send_text(MAV_SEVERITY_WARNING, "KARTAL: RECOVER");
        break;

    case Phase::DONE:
    default:
        plane.gcs().send_text(MAV_SEVERITY_INFO, "KARTAL: DONE");
        break;
    }
}

void ModeKartal::reset_control_memory(float pitch_ref_deg)
{
    last_ctrl_ms_ = AP_HAL::millis();
    prev_roll_cmd_deg_ = 0.0f;
    prev_pitch_cmd_deg_ = pitch_ref_deg;
    pitch_ref_f_deg_ = pitch_ref_deg;
    pitch_ref_init_ = true;
}

// ============================================================================
// NAVIGATE
// ============================================================================

void ModeKartal::handle_navigate()
{
    if (!target_valid_) {
        set_nav_roll_deg(0.0f);
        set_nav_pitch_deg(0.0f);
        set_throttle_01(0.0f);
        return;
    }

    const float dist_h = distance_to_target_m();
    const float relh = rel_alt_home_m();

    if (nav.mpc_enable.get() != 0) {
        handle_nav_mpc(dist_h);
    } else {
        handle_nav_l1_fallback(dist_h);
    }

    const float min_alt = MAX(0.0f, mission.start_alt_min_m.get());
    const float trigger = MAX(1.0f, mission.trigger_dist_m.get());

    if (relh >= min_alt && dist_h <= trigger) {
        plane.gcs().send_text(MAV_SEVERITY_INFO,
                              "KARTAL: trigger alt=%.1f dist=%.1f", relh, dist_h);
        if (mission.skip_prealign.get() != 0) {
            enter_phase(Phase::DIVE);
        } else {
            enter_phase(Phase::PRE_ALIGN);
        }
        return;
    }

    send_log_throttled("KARTAL NAV: alt=%.1f need>=%.1f dist=%.1f trig=%.1f gs=%.1f",
                       relh, min_alt, dist_h, trigger, estimated_ground_speed_mps());
}

void ModeKartal::handle_nav_mpc(float dist_h_m)
{
    const uint32_t now = AP_HAL::millis();

    // Do not run the brute-force prediction search on every ArduPlane loop.
    // Hold the previous high-level command between 10 Hz MPC updates.
    if (last_ctrl_ms_ != 0 && (now - last_ctrl_ms_) < KARTAL_MPC_PERIOD_MS) {
        set_nav_roll_deg(prev_roll_cmd_deg_);
        set_nav_pitch_deg(prev_pitch_cmd_deg_);
        set_throttle_01(nav.throttle.get());
        return;
    }

    const float brg_raw = bearing_to_target_deg();
    if (!vec_init_) {
        brg_f_deg_ = brg_raw;
        vec_init_ = true;
    } else {
        brg_f_deg_ = (mpc.vector_filter_enable.get() != 0)
                   ? lpf_angle_deg(brg_f_deg_, brg_raw, mpc.vector_filter_alpha.get())
                   : brg_raw;
    }

    float dt_s = 0.0f;
    if (last_ctrl_ms_ != 0 && now > last_ctrl_ms_) {
        dt_s = constrain_float((now - last_ctrl_ms_) * 0.001f, 0.0f, 0.20f);
    }
    last_ctrl_ms_ = now;

    const float pitch_ref = nav_pitch_ref_deg();
    const Cmd2D cmd = compute_nav_mpc_cmd(dt_s, pitch_ref);

    set_nav_roll_deg(cmd.roll_deg);
    set_nav_pitch_deg(cmd.pitch_deg);
    set_throttle_01(nav.throttle.get());

    send_log_throttled("KARTAL NAV-MPC: hdg=%.1f brg=%.1f err=%.1f dist=%.1f alt=%.1f lock=%.1f r=%.1f p=%.1f t=%.2f",
                       heading_deg(), brg_raw, wrap180(brg_f_deg_ - heading_deg()),
                       dist_h_m, rel_alt_home_m(), nav_alt_lock_m_,
                       cmd.roll_deg, cmd.pitch_deg, nav.throttle.get());
}

void ModeKartal::handle_nav_l1_fallback(float dist_h_m)
{
    (void)dist_h_m;

    if (nav.l1_enable.get() != 0) {
        plane.nav_controller->update_waypoint(plane.current_loc, target_loc_);
        const float l1_roll_deg = cd_to_deg(plane.nav_controller->nav_roll_cd());
        float final_roll_deg = l1_roll_deg;

        if (nav.assist_enable.get() != 0) {
            const float err = wrap180(bearing_to_target_deg() - heading_deg());
            const float assist_max = MAX(0.0f, nav.assist_roll_max_deg.get());
            const float p_roll_deg = constrain_float(nav.assist_kp_roll.get() * err,
                                                     -assist_max,
                                                     +assist_max);
            final_roll_deg = l1_roll_deg + constrain_float(nav.assist_blend.get(), 0.0f, 1.0f) * p_roll_deg;
        }

        set_nav_roll_deg(final_roll_deg);
    } else {
        set_nav_roll_deg(0.0f);
    }

    set_nav_pitch_deg(nav_pitch_ref_deg());
    set_throttle_01(nav.fallback_throttle.get());
}

// ============================================================================
// PRE_ALIGN
// ============================================================================

void ModeKartal::handle_pre_align()
{
    if (pre.mpc_enable.get() != 0) {
        handle_pre_align_mpc();
    } else {
        handle_pre_align_legacy();
    }
}

void ModeKartal::handle_pre_align_mpc()
{
    const uint32_t now = AP_HAL::millis();

    if (last_ctrl_ms_ != 0 && (now - last_ctrl_ms_) < KARTAL_MPC_PERIOD_MS) {
        set_nav_roll_deg(prev_roll_cmd_deg_);
        set_nav_pitch_deg(prev_pitch_cmd_deg_);
        set_throttle_01(pre.throttle.get());
        return;
    }

    const float brg_raw = bearing_to_target_deg();
    if (!vec_init_) {
        brg_f_deg_ = brg_raw;
        vec_init_ = true;
    } else {
        brg_f_deg_ = (mpc.vector_filter_enable.get() != 0)
                   ? lpf_angle_deg(brg_f_deg_, brg_raw, mpc.vector_filter_alpha.get())
                   : brg_raw;
    }

    float dt_s = 0.0f;
    if (last_ctrl_ms_ != 0 && now > last_ctrl_ms_) {
        dt_s = constrain_float((now - last_ctrl_ms_) * 0.001f, 0.0f, 0.20f);
    }
    last_ctrl_ms_ = now;

    const Cmd2D cmd = compute_pre_align_mpc_cmd(dt_s);
    set_nav_roll_deg(cmd.roll_deg);
    set_nav_pitch_deg(cmd.pitch_deg);
    set_throttle_01(pre.throttle.get());

    const float err_f = wrap180(brg_f_deg_ - heading_deg());
    const float tolerance = MAX(0.0f, pre.heading_tolerance_deg.get());

    send_log_throttled("KARTAL PRE-MPC: hdg=%.1f brg=%.1f err=%.1f alt=%.1f r=%.1f p=%.1f t=%.2f",
                       heading_deg(), brg_raw, err_f, rel_alt_home_m(),
                       cmd.roll_deg, cmd.pitch_deg, pre.throttle.get());

    if (fabsf(err_f) <= tolerance) {
        plane.gcs().send_text(MAV_SEVERITY_INFO,
                              "KARTAL: PRE OK err=%.1f <= %.1f", err_f, tolerance);
        enter_phase(Phase::DIVE);
        return;
    }

    const uint32_t timeout_ms = (uint32_t)lroundf(MAX(0.0f, pre.timeout_s.get()) * 1000.0f);
    if ((now - phase_start_ms_) >= timeout_ms) {
        plane.gcs().send_text(MAV_SEVERITY_WARNING,
                              "KARTAL: PRE TIMEOUT err=%.1f -> AUTO (no dive)",
                              err_f);
        plane.set_mode(plane.mode_auto, ModeReason::RC_COMMAND);
        return;
    }
}

void ModeKartal::handle_pre_align_legacy()
{
    const float brg = bearing_to_target_deg();
    const float err = wrap180(brg - heading_deg());
    const float roll_max = MAX(0.0f, pre.legacy_roll_max_deg.get());

    float roll_cmd = pre.legacy_kp_roll.get() * err;
    roll_cmd = constrain_float(roll_cmd, -roll_max, +roll_max);

    set_nav_roll_deg(roll_cmd);
    set_nav_pitch_deg(pre.pitch_ref_deg.get());
    set_throttle_01(pre.throttle.get());

    if (fabsf(err) <= MAX(0.0f, pre.heading_tolerance_deg.get())) {
        enter_phase(Phase::DIVE);
        return;
    }

    const uint32_t now = AP_HAL::millis();
    const uint32_t timeout_ms = (uint32_t)lroundf(MAX(0.0f, pre.timeout_s.get()) * 1000.0f);
    if ((now - phase_start_ms_) >= timeout_ms) {
        plane.gcs().send_text(MAV_SEVERITY_WARNING,
                              "KARTAL: ALIGN TIMEOUT err=%.1f -> AUTO (no dive)",
                              err);
        plane.set_mode(plane.mode_auto, ModeReason::RC_COMMAND);
        return;
    }
}

// ============================================================================
// KARTAL / RECOVER
// ============================================================================

void ModeKartal::handle_dive()
{
    const uint32_t now = AP_HAL::millis();

    // Floor/time safety checks still run every flight loop.  Only the costly
    // MPC search is rate-limited; held commands are re-applied in between.
    const bool mpc_due = (last_ctrl_ms_ == 0) ||
                         ((now - last_ctrl_ms_) >= KARTAL_MPC_PERIOD_MS);

    const float brg_raw = bearing_to_target_deg();
    if (!vec_init_) {
        brg_f_deg_ = brg_raw;
        vec_init_ = true;
    } else {
        brg_f_deg_ = (mpc.vector_filter_enable.get() != 0)
                   ? lpf_angle_deg(brg_f_deg_, brg_raw, mpc.vector_filter_alpha.get())
                   : brg_raw;
    }

    float dt_s = 0.0f;
    Cmd2D cmd{prev_roll_cmd_deg_, prev_pitch_cmd_deg_};

    if (mpc_due) {
        if (last_ctrl_ms_ != 0 && now > last_ctrl_ms_) {
            dt_s = constrain_float((now - last_ctrl_ms_) * 0.001f, 0.0f, 0.20f);
        }
        last_ctrl_ms_ = now;

        const float dist_h_for_mpc = distance_to_target_m();
        cmd = compute_dive_mpc_cmd(dt_s, dist_h_for_mpc);
    }

    const float dist_h = distance_to_target_m();
    set_nav_roll_deg(cmd.roll_deg);
    set_nav_pitch_deg(cmd.pitch_deg);
    set_throttle_01(active.dive_throttle);

    const bool floor_hit = floor_hit_relalt();
    const bool time_out = active.time_limit_enable && ((now - dive_start_ms_) >= active.max_time_ms);

    send_log_throttled("KARTAL L1+MPC: hdg=%.1f brg=%.1f err=%.1f dist=%.1f alt=%.1f floor=%.1f gs=%.1f vz=%.1f r=%.1f p=%.1f t=%.2f",
                       heading_deg(), brg_raw, wrap180(brg_f_deg_ - heading_deg()),
                       dist_h, rel_alt_home_m(), active.floor_alt_m + active.floor_margin_m,
                       estimated_ground_speed_mps(), vertical_speed_mps_,
                       cmd.roll_deg, cmd.pitch_deg, active.dive_throttle);

    if (floor_hit || time_out) {
        plane.gcs().send_text(MAV_SEVERITY_WARNING,
                              floor_hit ? "KARTAL: END FLOOR alt=%.1f" : "KARTAL: END TIME alt=%.1f",
                              rel_alt_home_m());
        enter_phase(Phase::RECOVER);
        return;
    }
}

void ModeKartal::handle_recover()
{
    const uint32_t now = AP_HAL::millis();

    set_nav_roll_deg(0.0f);
    set_nav_pitch_deg(active.recover_pitch_deg);
    set_throttle_01(active.recover_throttle);

    if ((now - recover_start_ms_) >= active.recover_time_ms) {
        phase_ = Phase::DONE;
        plane.gcs().send_text(MAV_SEVERITY_INFO, "KARTAL: RECOVER DONE -> AUTO");
        plane.set_mode(plane.mode_auto, ModeReason::RC_COMMAND);
        return;
    }
}

// ============================================================================
// Estimators
// ============================================================================

void ModeKartal::update_estimates()
{
    const uint32_t now = AP_HAL::millis();

    if (!estimator_init_) {
        estimator_init_ = true;
        prev_est_loc_ = plane.current_loc;
        prev_est_ms_ = now;
        return;
    }

    if (now <= prev_est_ms_) {
        return;
    }

    const float dt_s = (now - prev_est_ms_) * 0.001f;
    if (dt_s < 0.04f || dt_s > 2.0f) {
        prev_est_loc_ = plane.current_loc;
        prev_est_ms_ = now;
        return;
    }

    const float alpha = constrain_float(estimator.filter_alpha.get(), 0.0f, 1.0f);
    const float d_m = (float)prev_est_loc_.get_distance(plane.current_loc);
    const float v = d_m / dt_s;
    if (std::isfinite(v) && v >= 0.0f && v < 100.0f) {
        if (!ground_speed_ready_) {
            ground_speed_mps_ = v;
            ground_speed_ready_ = true;
        } else {
            ground_speed_mps_ = lpf(ground_speed_mps_, v, alpha);
        }
    }

    const float dz_m = (plane.current_loc.alt - prev_est_loc_.alt) * 0.01f;
    const float vz = dz_m / dt_s;
    if (std::isfinite(vz) && fabsf(vz) < 50.0f) {
        if (!vertical_speed_ready_) {
            vertical_speed_mps_ = vz;
            vertical_speed_ready_ = true;
        } else {
            vertical_speed_mps_ = lpf(vertical_speed_mps_, vz, alpha);
        }
    }

    prev_est_loc_ = plane.current_loc;
    prev_est_ms_ = now;
}

float ModeKartal::estimated_ground_speed_mps() const
{
    const float fallback = MAX(0.1f, estimator.default_speed_mps.get());
    const float v = ground_speed_ready_ ? ground_speed_mps_ : fallback;
    const float lo = MAX(0.1f, MIN(estimator.min_speed_mps.get(), estimator.max_speed_mps.get()));
    const float hi = MAX(lo, MAX(estimator.min_speed_mps.get(), estimator.max_speed_mps.get()));
    return constrain_float(v, lo, hi);
}

float ModeKartal::nav_pitch_ref_deg() const
{
    const float pitch_lo = MIN(nav.pitch_min_deg.get(), nav.pitch_max_deg.get());
    const float pitch_hi = MAX(nav.pitch_min_deg.get(), nav.pitch_max_deg.get());

    if (nav.alt_hold_enable.get() == 0) {
        return constrain_float(nav.pitch_ref_deg.get(), pitch_lo, pitch_hi);
    }

    const float alt_err = nav_alt_lock_m_ - rel_alt_home_m();
    const float cmd = nav.alt_kp_pitch.get() * alt_err;
    return constrain_float(cmd, pitch_lo, pitch_hi);
}

// ============================================================================
// LOS pitch reference
// ============================================================================

float ModeKartal::compute_los_pitch_ref_at(float rel_alt_m, float dist_h_m) const
{
    const float min_down = MAX(0.1f, MIN(los.pitch_min_down_deg.get(), los.pitch_max_down_deg.get()));
    const float max_down = MAX(min_down, MAX(los.pitch_min_down_deg.get(), los.pitch_max_down_deg.get()));
    const float alt_err = rel_alt_m - los.target_alt_m.get();
    const float gamma_des = -rad_to_deg_f(atan2f(MAX(0.0f, alt_err), MAX(1.0f, dist_h_m)));

    float cmd = constrain_float(gamma_des, -max_down, -min_down);
    const float baseline = (phase_ == Phase::DIVE || phase_ == Phase::RECOVER)
                         ? active.dive_pitch_deg
                         : constrain_float(mission.dive_pitch_deg.get(), -89.0f, -1.0f);
    const float blend = constrain_float(los.blend.get(), 0.0f, 1.0f);
    cmd = blend * cmd + (1.0f - blend) * baseline;
    return constrain_float(cmd, -max_down, -min_down);
}

float ModeKartal::compute_los_pitch_ref(float dist_h_m) const
{
    return compute_los_pitch_ref_at(rel_alt_home_m(), dist_h_m);
}

// ============================================================================
// MPC command selection
// ============================================================================

ModeKartal::Cmd2D ModeKartal::compute_nav_mpc_cmd(float dt_s, float pitch_ref_deg)
{
    const float roll_max = MAX(1.0f, fabsf(nav.roll_max_deg.get()));
    const CmdLimits lim{
        -roll_max,
        +roll_max,
        MAX(KARTAL_NAV_ROLL_STEP_MIN_DEG, fabsf(nav.roll_grid_deg.get())),
        MIN(nav.pitch_min_deg.get(), nav.pitch_max_deg.get()),
        MAX(nav.pitch_min_deg.get(), nav.pitch_max_deg.get()),
        MAX(KARTAL_NAV_PITCH_STEP_MIN_DEG, fabsf(nav.pitch_grid_deg.get()))
    };

    pitch_ref_deg = constrain_float(pitch_ref_deg, lim.pitch_lo_deg, lim.pitch_hi_deg);

    float best_cost = 1.0e30f;
    Cmd2D best{0.0f, pitch_ref_deg};

    for (float u_roll = lim.roll_lo_deg; u_roll <= lim.roll_hi_deg + 1.0e-4f; u_roll += lim.roll_step_deg) {
        for (float u_pitch = lim.pitch_lo_deg; u_pitch <= lim.pitch_hi_deg + 1.0e-4f; u_pitch += lim.pitch_step_deg) {
            const float cost = simulate_cost(u_roll, u_pitch, pitch_ref_deg, false);
            if (cost < best_cost) {
                best_cost = cost;
                best.roll_deg = u_roll;
                best.pitch_deg = u_pitch;
            }
        }
    }

    return condition_cmd(best, dt_s, pitch_ref_deg, lim, false);
}

ModeKartal::Cmd2D ModeKartal::compute_pre_align_mpc_cmd(float dt_s)
{
    const float roll_max = MAX(1.0f, fabsf(pre.roll_max_deg.get()));
    const CmdLimits lim{
        -roll_max,
        +roll_max,
        MAX(KARTAL_PRE_ROLL_STEP_MIN_DEG, fabsf(pre.roll_grid_deg.get())),
        MIN(pre.pitch_min_deg.get(), pre.pitch_max_deg.get()),
        MAX(pre.pitch_min_deg.get(), pre.pitch_max_deg.get()),
        MAX(KARTAL_PRE_PITCH_STEP_MIN_DEG, fabsf(pre.pitch_grid_deg.get()))
    };

    const float pitch_ref = constrain_float(pre.pitch_ref_deg.get(), lim.pitch_lo_deg, lim.pitch_hi_deg);

    float best_cost = 1.0e30f;
    Cmd2D best{0.0f, pitch_ref};

    for (float u_roll = lim.roll_lo_deg; u_roll <= lim.roll_hi_deg + 1.0e-4f; u_roll += lim.roll_step_deg) {
        for (float u_pitch = lim.pitch_lo_deg; u_pitch <= lim.pitch_hi_deg + 1.0e-4f; u_pitch += lim.pitch_step_deg) {
            const float cost = simulate_cost(u_roll, u_pitch, pitch_ref, false);
            if (cost < best_cost) {
                best_cost = cost;
                best.roll_deg = u_roll;
                best.pitch_deg = u_pitch;
            }
        }
    }

    return condition_cmd(best, dt_s, pitch_ref, lim, false);
}

ModeKartal::Cmd2D ModeKartal::compute_dive_mpc_cmd(float dt_s, float dist_h_m)
{
    const float pitch_ref_raw = (los.enable.get() != 0)
                              ? compute_los_pitch_ref(dist_h_m)
                              : active.dive_pitch_deg;

    if (!pitch_ref_init_) {
        pitch_ref_f_deg_ = pitch_ref_raw;
        pitch_ref_init_ = true;
    } else {
        pitch_ref_f_deg_ = lpf(pitch_ref_f_deg_, pitch_ref_raw,
                               constrain_float(los.filter_alpha.get(), 0.0f, 1.0f));
    }

    const float pitch_ref = pitch_ref_f_deg_;
    const float roll_max = MAX(1.0f, fabsf(mpc.roll_command_max_deg.get()));
    const float min_down = MAX(0.1f, MIN(mpc.pitch_min_down_deg.get(), mpc.pitch_max_down_deg.get()));
    const float max_down = MAX(min_down, MAX(mpc.pitch_min_down_deg.get(), mpc.pitch_max_down_deg.get()));

    const CmdLimits lim{
        -roll_max,
        +roll_max,
        MAX(KARTAL_DIVE_ROLL_STEP_MIN_DEG, fabsf(mpc.roll_grid_deg.get())),
        -max_down,
        -min_down,
        MAX(KARTAL_DIVE_PITCH_STEP_MIN_DEG, fabsf(mpc.pitch_grid_deg.get()))
    };

    // L1 is ArduPlane's proven lateral waypoint controller. Using it for the
    // roll target removes the slow left-right hunting that occurred when the
    // coarse brute-force MPC selected both roll and pitch. The lightweight MPC
    // remains active for the LOS/dive pitch trajectory.
    plane.nav_controller->update_waypoint(plane.current_loc, target_loc_);
    const float l1_roll_deg = constrain_float(
        cd_to_deg(plane.nav_controller->nav_roll_cd()),
        lim.roll_lo_deg,
        lim.roll_hi_deg);

    float best_cost = 1.0e30f;
    Cmd2D best{l1_roll_deg, constrain_float(pitch_ref, lim.pitch_lo_deg, lim.pitch_hi_deg)};

    // Pitch-only search: materially lighter and prevents the prediction grid
    // from reversing the lateral command every few updates.
    for (float u_pitch = lim.pitch_lo_deg;
         u_pitch <= lim.pitch_hi_deg + 1.0e-4f;
         u_pitch += lim.pitch_step_deg) {
        const float cost = simulate_cost(l1_roll_deg, u_pitch, pitch_ref, true);
        if (cost < best_cost) {
            best_cost = cost;
            best.roll_deg = l1_roll_deg;
            best.pitch_deg = u_pitch;
        }
    }

    return condition_cmd(best, dt_s, pitch_ref, lim, true);
}

ModeKartal::Cmd2D ModeKartal::condition_cmd(Cmd2D best,
                                        float dt_s,
                                        float pitch_ref_deg,
                                        const CmdLimits &lim,
                                        bool down_only_pitch)
{
    const float vec_err_now = wrap180(brg_f_deg_ - heading_deg());
    if (fabsf(vec_err_now) < MAX(0.0f, mpc.roll_deadband_deg.get())) {
        best.roll_deg = 0.0f;
    }

    if (fabsf(pitch_ref_deg - pitch_deg_current()) < MAX(0.0f, mpc.pitch_deadband_deg.get())) {
        best.pitch_deg = pitch_ref_deg;
    }

    const float max_roll_step = MAX(0.0f, mpc.roll_slew_deg_s.get()) * MAX(0.0f, dt_s);
    const float max_pitch_step = MAX(0.0f, mpc.pitch_slew_deg_s.get()) * MAX(0.0f, dt_s);

    best.roll_deg = constrain_float(best.roll_deg,
                                    prev_roll_cmd_deg_ - max_roll_step,
                                    prev_roll_cmd_deg_ + max_roll_step);

    best.pitch_deg = constrain_float(best.pitch_deg,
                                     prev_pitch_cmd_deg_ - max_pitch_step,
                                     prev_pitch_cmd_deg_ + max_pitch_step);

    const float a = constrain_float(mpc.command_filter_alpha.get(), 0.0f, 1.0f);
    best.roll_deg = lpf(prev_roll_cmd_deg_, best.roll_deg, a);
    best.pitch_deg = lpf(prev_pitch_cmd_deg_, best.pitch_deg, a);

    best.roll_deg = constrain_float(best.roll_deg, lim.roll_lo_deg, lim.roll_hi_deg);
    best.pitch_deg = constrain_float(best.pitch_deg, lim.pitch_lo_deg, lim.pitch_hi_deg);

    if (down_only_pitch) {
        best.pitch_deg = constrain_float(best.pitch_deg, lim.pitch_lo_deg, lim.pitch_hi_deg);
    }

    prev_roll_cmd_deg_ = best.roll_deg;
    prev_pitch_cmd_deg_ = best.pitch_deg;
    return best;
}

int ModeKartal::mpc_horizon_steps() const
{
    return constrain_int16(mpc.horizon_steps.get(), 1, KARTAL_MPC_HORIZON_MAX);
}

float ModeKartal::mpc_dt_seconds() const
{
    return constrain_float(mpc.dt_s.get(), 0.01f, 0.50f);
}

// ============================================================================
// Predictive cost model
// ============================================================================

float ModeKartal::simulate_cost(float u_roll_deg,
                              float u_pitch_deg,
                              float pitch_ref_current_deg,
                              bool use_los_pitch_prediction) const
{
    const float V = estimated_ground_speed_mps();
    const float g = 9.80665f;
    const float dt = mpc_dt_seconds();
    const int horizon = mpc_horizon_steps();

    const float dist0 = MAX(0.5f, distance_to_target_m());
    const float brg0 = brg_f_deg_;
    float n = dist0 * cosf(deg_to_rad_f(brg0));
    float e = dist0 * sinf(deg_to_rad_f(brg0));

    float hdg_sim = heading_deg();
    float roll_sim = roll_deg_current();
    float pitch_sim = pitch_deg_current();
    float alt_sim = rel_alt_home_m();
    float cost = 0.0f;

    const float droll = u_roll_deg - prev_roll_cmd_deg_;
    const float dpitch = u_pitch_deg - prev_pitch_cmd_deg_;
    cost += MAX(0.0f, mpc.r_delta_roll.get()) * droll * droll;
    cost += MAX(0.0f, mpc.r_delta_pitch.get()) * dpitch * dpitch;
    cost += MAX(0.0f, mpc.r_pitch_reference.get()) *
            (u_pitch_deg - pitch_ref_current_deg) * (u_pitch_deg - pitch_ref_current_deg);

    float terminal_vec_err = 0.0f;
    float terminal_pitch_err = 0.0f;

    const float kr = MAX(0.0f, mpc.model_kr.get());
    const float kp = MAX(0.0f, mpc.model_kp.get());

    for (int k = 0; k < horizon; k++) {
        roll_sim  += kr * (u_roll_deg  - roll_sim)  * dt;
        pitch_sim += kp * (u_pitch_deg - pitch_sim) * dt;

        const float roll_for_turn = constrain_float(roll_sim, -60.0f, +60.0f);
        const float yaw_rate_deg_s = rad_to_deg_f(g * tanf(deg_to_rad_f(roll_for_turn)) / MAX(7.0f, V));
        hdg_sim = wrap360(hdg_sim + yaw_rate_deg_s * dt);

        const float gamma = deg_to_rad_f(constrain_float(pitch_sim, -80.0f, +45.0f));
        const float vh = V * MAX(0.15f, cosf(gamma));
        const float hdg_r = deg_to_rad_f(hdg_sim);

        n -= vh * cosf(hdg_r) * dt;
        e -= vh * sinf(hdg_r) * dt;
        alt_sim += V * sinf(gamma) * dt;

        const float dist_sim = MAX(0.5f, sqrtf(n*n + e*e));
        const float brg_sim = wrap360(rad_to_deg_f(atan2f(e, n)));
        const float err_vec = wrap180(brg_sim - hdg_sim);

        float cross_track = dist_sim * sinf(deg_to_rad_f(err_vec));
        cross_track = constrain_float(cross_track, -60.0f, +60.0f);

        const float pitch_ref_pred = use_los_pitch_prediction
                                   ? compute_los_pitch_ref_at(alt_sim, dist_sim)
                                   : pitch_ref_current_deg;
        const float err_pitch = pitch_ref_pred - pitch_sim;

        terminal_vec_err = err_vec;
        terminal_pitch_err = err_pitch;

        cost += MAX(0.0f, mpc.q_vector.get()) * err_vec * err_vec
              + MAX(0.0f, mpc.q_cross_track.get()) * cross_track * cross_track
              + MAX(0.0f, mpc.q_pitch.get()) * err_pitch * err_pitch
              + MAX(0.0f, mpc.r_roll.get()) * u_roll_deg * u_roll_deg
              + MAX(0.0f, mpc.r_pitch.get()) * u_pitch_deg * u_pitch_deg;

        const float floor_limit = (phase_ == Phase::DIVE || phase_ == Phase::RECOVER)
                                ? active.floor_alt_m + active.floor_margin_m
                                : MAX(0.0f, mission.floor_alt_m.get()) + MAX(0.0f, mission.floor_margin_m.get());
        if (alt_sim < floor_limit) {
            const float below = floor_limit - alt_sim;
            cost += MAX(0.0f, mpc.q_floor.get()) * below * below;
        }
    }

    cost += MAX(0.0f, mpc.q_terminal.get()) *
            (terminal_vec_err * terminal_vec_err + terminal_pitch_err * terminal_pitch_err);
    return cost;
}

// ============================================================================
// Target and vehicle state
// ============================================================================

float ModeKartal::distance_to_target_m() const
{
    return target_valid_ ? (float)plane.current_loc.get_distance(target_loc_) : 1.0e6f;
}

float ModeKartal::bearing_to_target_deg() const
{
    if (!target_valid_) {
        return heading_deg();
    }
    const int32_t brg_cd = plane.current_loc.get_bearing_to(target_loc_);
    return wrap360(cd_to_deg(brg_cd));
}

float ModeKartal::heading_deg() const
{
    return wrap360(cd_to_deg(plane.ahrs.yaw_sensor));
}

float ModeKartal::roll_deg_current() const
{
    return cd_to_deg(plane.ahrs.roll_sensor);
}

float ModeKartal::pitch_deg_current() const
{
    return cd_to_deg(plane.ahrs.pitch_sensor);
}

float ModeKartal::rel_alt_home_m() const
{
    return (float)(plane.current_loc.alt - plane.home.alt) * 0.01f;
}

bool ModeKartal::floor_hit_relalt() const
{
    return rel_alt_home_m() <= (active.floor_alt_m + active.floor_margin_m);
}

// ============================================================================
// Math helpers
// ============================================================================

float ModeKartal::wrap180(float a_deg) const
{
    float x = fmodf(a_deg + 180.0f, 360.0f);
    if (x < 0.0f) {
        x += 360.0f;
    }
    return x - 180.0f;
}

float ModeKartal::wrap360(float a_deg) const
{
    float x = fmodf(a_deg, 360.0f);
    if (x < 0.0f) {
        x += 360.0f;
    }
    return x;
}

float ModeKartal::lpf(float y_prev, float x, float alpha) const
{
    const float a = constrain_float(alpha, 0.0f, 1.0f);
    return y_prev + a * (x - y_prev);
}

float ModeKartal::lpf_angle_deg(float y_prev_deg, float x_deg, float alpha) const
{
    const float e = wrap180(x_deg - y_prev_deg);
    return wrap360(y_prev_deg + constrain_float(alpha, 0.0f, 1.0f) * e);
}

// ============================================================================
// Outputs
// ============================================================================

void ModeKartal::set_nav_roll_deg(float roll_deg)
{
    const float lim = constrain_float(fabsf(mission.limit_roll_deg.get()), 1.0f, 89.0f);
    plane.nav_roll_cd = deg_to_cd(constrain_float(roll_deg, -lim, +lim));
}

void ModeKartal::set_nav_pitch_deg(float pitch_deg)
{
    const float up = constrain_float(fabsf(mission.limit_pitch_up_deg.get()), 0.0f, 89.0f);
    const float down = constrain_float(fabsf(mission.limit_pitch_down_deg.get()), 0.0f, 89.0f);
    plane.nav_pitch_cd = deg_to_cd(constrain_float(pitch_deg, -down, +up));
}

void ModeKartal::set_throttle_01(float thr01)
{
    const float x = constrain_float(thr01, 0.0f, 1.0f);
    const float scaled_percent = x * 100.0f;
    SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, scaled_percent);
}

void ModeKartal::send_log_throttled(const char *fmt, ...)
{
    const uint32_t now = AP_HAL::millis();
    if (now - last_log_ms_ < 500U) {
        return;
    }
    last_log_ms_ = now;

    char text[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);

    plane.gcs().send_text(MAV_SEVERITY_INFO, "%s", text);
}
