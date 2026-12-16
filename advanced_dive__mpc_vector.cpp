// file: advanced_fbwa_dive_node_full_fbwa_mpc_nav.cpp
// Upgraded from simple_fbwa_dive_node_mpc_align.cpp
// Goal: smoother and stronger FBWA dive guidance using predictive kinematic MPC.
// 2026-08 strong-vector upgrade: true local N/E target vector, real ground-velocity vector,
// LOS-rate + predicted closest-approach miss cost, sensor freshness guards, and GPS fallback.
// Added: optional FBWA+MPC PRE-ALIGN/PRE-GAIN stage instead of waiting in GUIDED.
// Added: altitude-floor-only DIVE end by default; time limit is optional.
// Added: GUIDED navigation before trigger is optional and disabled by default to avoid unwanted climb.
// Added: optional FULL FBWA+MPC NAV before trigger: FBWA+MPC NAV -> PRE_ALIGN -> DIVE -> RECOVER.
// Modified: continuous PRE-GAIN NAV from node start until dive trigger; PRE_ALIGN after trigger can be skipped.
// Safety note: intended for TEKNOFEST-style simulated/QR target dive with safe recovery/pass-through, not physical impact.

#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/TwistStamped.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_msgs/Empty.h>

#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandInt.h>
#include <mavros_msgs/OverrideRCIn.h>

#include <cmath>
#include <limits>
#include <string>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <algorithm>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

class AdvancedDiveMPC
{
    struct MpcProfile
    {
        int N{1};
        double dt{0.1};

        double q_vec{0.0};
        double q_cross{0.0};
        double q_pitch{0.0};
        double q_terminal{0.0};
        double q_floor{0.0};
        double q_los_rate{0.0};
        double q_terminal_miss{0.0};
        double q_bad_closing{0.0};
        double terminal_lookahead_s{0.0};

        double r_roll{0.0};
        double r_pitch{0.0};
        double r_droll{0.0};
        double r_dpitch{0.0};
        double r_pitch_ref{0.0};

        double model_kr{0.0};
        double model_kp{0.0};

        double roll_slew_deg_s{0.0};
        double pitch_slew_deg_s{0.0};
        double cmd_filter_alpha{1.0};
        double roll_deadband_deg{0.0};
        double pitch_deadband_deg{0.0};
    };

public:
    AdvancedDiveMPC() : nh_("~")
    {
        // ==========================
        //       Params (mission)
        // ==========================
        // Base QR coordinates copied from GPS.
        nh_.param("target_lat",             target_base_lat_,      -35.3632647);
        nh_.param("target_lon",             target_base_lon_,        149.1650723);

        // Manual correction for a repeatable GPS/QR position bias.
        // Positive North moves the target up/north; positive East moves it right/east.
        // South and West are represented with negative values.
        nh_.param("target_offset_north_m",  target_offset_north_m_,    0.0);
        nh_.param("target_offset_east_m",   target_offset_east_m_,     0.0);
        offsetLatLonMeters(target_base_lat_, target_base_lon_,
                           target_offset_north_m_, target_offset_east_m_,
                           target_lat_, target_lon_);

        nh_.param("trigger_dist_m",         trigger_dist_m_,        210.0);
        nh_.param("reposition_period_s",    reposition_period_s_,    1.0);

        // TEKNOFEST kamikaze task requires dive start >= 100 m relative to runway.
        // Keep default above 100 m and tune on SITL/field according to official limits.
        nh_.param("dive_start_alt_min_m",   dive_start_alt_min_m_,  110.0);
        nh_.param("dive_floor_alt_m",       dive_floor_alt_m_,       35.0);
        nh_.param("dive_floor_margin_m",    dive_floor_margin_m_,     4.0);

        nh_.param("dive_pitch_deg",         dive_pitch_deg_,        -45.0); // baseline reference, not a hard command
        nh_.param("dive_throttle",          dive_throttle_,          0.90);

        // By default DIVE does NOT end by time anymore; it ends by altitude floor or abort.
        // Keep max_dive_time_s only as an optional emergency guard if you enable it manually.
        nh_.param("enable_dive_time_limit", enable_dive_time_limit_, false);
        nh_.param("use_dive_time_limit",    enable_dive_time_limit_, enable_dive_time_limit_); // alias
        nh_.param("max_dive_time_s",        max_dive_time_s_,        12.0);

        nh_.param("recover_pitch_deg",      recover_pitch_deg_,      22.0);
        nh_.param("recover_throttle",       recover_throttle_,       0.85);
        nh_.param("recover_time_s",         recover_time_s_,          4.5);

        nh_.param<std::string>("guided_mode", guided_mode_, std::string("GUIDED"));
        nh_.param<std::string>("fbw_mode",    fbw_mode_,    std::string("FBWA"));
        nh_.param<std::string>("auto_mode",   auto_mode_,   std::string("AUTO"));

        nh_.param("loop_hz",                loop_hz_,                100.0);

        // ==========================
        //   NAV behavior before trigger
        // ==========================
        // IMPORTANT for real flights:
        // false = do NOT switch to GUIDED at node start and do NOT send reposition.
        // This prevents the unwanted 15-20 m climb you saw when GUIDED takes an altitude target.
        // Fly your normal AUTO/FBWA path; this node only monitors distance until trigger.
        nh_.param("use_guided_nav_before_trigger", use_guided_nav_before_trigger_, false);
        nh_.param("use_guided_before_dive",        use_guided_nav_before_trigger_, use_guided_nav_before_trigger_); // alias
        nh_.param("send_reposition_in_nav",        send_reposition_in_nav_,        use_guided_nav_before_trigger_);
        nh_.param("auto_arm_on_start",             auto_arm_on_start_,             false);
        nh_.param("nav_mode_retry_s",              nav_mode_retry_s_,              0.50);

        // Full FBWA+MPC navigation before trigger.
        // true  = node switches to FBWA immediately and steers to QR with MPC; no GUIDED/reposition needed.
        // false = legacy/passive behavior above.
        nh_.param("use_fbwa_mpc_nav",              use_fbwa_mpc_nav_,              true);
        nh_.param("use_fbwa_mpc_nav_before_trigger", use_fbwa_mpc_nav_,            use_fbwa_mpc_nav_); // alias
        nh_.param("nav_throttle",                  nav_throttle_,                  0.66);
        nh_.param("nav_alt_hold_enabled",          nav_alt_hold_enabled_,          true);
        // nav_alt_target_m < 0 means: lock current relative altitude at node start; no unwanted climb.
        nh_.param("nav_alt_target_m",              nav_alt_target_m_,             -1.0);
        nh_.param("nav_alt_kp_pitch",              nav_alt_kp_pitch_,              0.22);
        nh_.param("nav_mpc_pitch_deg",             nav_mpc_pitch_deg_,             0.0);
        nh_.param("nav_mpc_pitch_min_deg",         nav_mpc_pitch_min_deg_,        -7.0);
        nh_.param("nav_mpc_pitch_max_deg",         nav_mpc_pitch_max_deg_,         8.0);
        nh_.param("nav_mpc_roll_cmd_max_deg",      nav_mpc_roll_cmd_max_deg_,     25.0);
        nh_.param("nav_mpc_roll_grid_deg",         nav_mpc_roll_grid_deg_,         2.0);
        nh_.param("nav_mpc_pitch_grid_deg",        nav_mpc_pitch_grid_deg_,        1.0);

        // ==========================
        //   PRE-GAIN MPC profile
        // ==========================
        // This profile is completely independent from the DIVE mpc_* profile below.
        // Changing a pregain_* parameter affects NAV/PRE-GAIN (and optional PRE_ALIGN)
        // only; it cannot change DIVE tuning.
        nh_.param("pregain_use_vec_filter",          pregain_use_vec_filter_,                true);
        nh_.param("pregain_vec_filter_alpha",        pregain_vec_filter_alpha_,              0.16);

        nh_.param("pregain_mpc_N",                   pregain_mpc_.N,                         16);
        nh_.param("pregain_mpc_dt",                  pregain_mpc_.dt,                        0.14);

        nh_.param("pregain_mpc_q_vec",               pregain_mpc_.q_vec,                     8.0);
        nh_.param("pregain_mpc_q_cross",             pregain_mpc_.q_cross,                   0.030);
        nh_.param("pregain_mpc_q_pitch",             pregain_mpc_.q_pitch,                   7.5);
        nh_.param("pregain_mpc_q_terminal",          pregain_mpc_.q_terminal,                0.50);
        nh_.param("pregain_mpc_q_floor",             pregain_mpc_.q_floor,                5500.0);
        nh_.param("pregain_mpc_q_los_rate",          pregain_mpc_.q_los_rate,                1.20);
        nh_.param("pregain_mpc_q_terminal_miss",     pregain_mpc_.q_terminal_miss,           0.90);
        nh_.param("pregain_mpc_q_bad_closing",       pregain_mpc_.q_bad_closing,             0.35);
        nh_.param("pregain_mpc_terminal_lookahead_s",pregain_mpc_.terminal_lookahead_s,     12.0);

        nh_.param("pregain_mpc_r_roll",              pregain_mpc_.r_roll,                    0.040);
        nh_.param("pregain_mpc_r_pitch",             pregain_mpc_.r_pitch,                   0.060);
        nh_.param("pregain_mpc_r_droll",             pregain_mpc_.r_droll,                   0.22);
        nh_.param("pregain_mpc_r_dpitch",            pregain_mpc_.r_dpitch,                  0.35);
        nh_.param("pregain_mpc_r_pitch_ref",         pregain_mpc_.r_pitch_ref,               1.80);

        nh_.param("pregain_mpc_model_kr",            pregain_mpc_.model_kr,                  2.8);
        nh_.param("pregain_mpc_model_kp",            pregain_mpc_.model_kp,                  2.0);

        nh_.param("pregain_roll_slew_deg_s",         pregain_mpc_.roll_slew_deg_s,          45.0);
        nh_.param("pregain_pitch_slew_deg_s",        pregain_mpc_.pitch_slew_deg_s,         38.0);
        nh_.param("pregain_cmd_filter_alpha",        pregain_mpc_.cmd_filter_alpha,          0.55);
        nh_.param("pregain_roll_deadband_deg",       pregain_mpc_.roll_deadband_deg,         0.8);
        nh_.param("pregain_pitch_deadband_deg",      pregain_mpc_.pitch_deadband_deg,        0.5);

        // Continuous PRE-GAIN behavior:
        // true = NAV FBWA+MPC is treated as the pre-gain stage from node start,
        //        and when altitude+distance trigger is met we enter DIVE directly.
        // false = old sequence: NAV -> short PRE_ALIGN -> DIVE.
        nh_.param("pregain_from_start_until_trigger", pregain_from_start_until_trigger_, true);
        nh_.param("skip_prealign_after_trigger",      skip_prealign_after_trigger_,      pregain_from_start_until_trigger_);

        // ==========================
        //   LOS pitch reference setup
        // ==========================
        nh_.param("use_los_pitch_ref",      use_los_pitch_ref_,      true);

        // QR is on ground in relative-alt frame by default.
        nh_.param("pitch_target_alt_m",     pitch_target_alt_m_,      0.0);

        // Down-only pitch command range.
        nh_.param("pitch_min_down_deg",     pitch_min_down_deg_,     12.0);
        nh_.param("pitch_max_down_deg",     pitch_max_down_deg_,     58.0);
        nh_.param("pitch_blend",            pitch_blend_,             0.85);

        // LPF for pitch reference. Higher = faster response, lower = smoother.
        nh_.param("pitch_ref_filter_alpha", pitch_ref_filter_alpha_,  0.18);

        // ==========================
        //       RC mapping
        // ==========================
        nh_.param("rc_ch_roll",             rc_ch_roll_,             1);
        nh_.param("rc_ch_pitch",            rc_ch_pitch_,            2);
        nh_.param("rc_ch_throttle",         rc_ch_throttle_,         3);
        nh_.param("rc_ch_yaw",              rc_ch_yaw_,              4);

        nh_.param("stick_center_pwm",       stick_center_pwm_,       1500);
        nh_.param("stick_half_range_pwm",   stick_half_range_pwm_,   400);
        nh_.param("thr_min_pwm",            thr_min_pwm_,            1100);
        nh_.param("thr_max_pwm",            thr_max_pwm_,            1900);

        nh_.param("lim_roll_max_deg",       lim_roll_max_deg_,       45.0);
        nh_.param("lim_pitch_up_deg",       lim_pitch_up_deg_,       25.0);
        nh_.param("lim_pitch_down_deg",     lim_pitch_down_deg_,     60.0);

        nh_.param("invert_pitch_sign",      invert_pitch_sign_,      false);
        nh_.param("imu_pitch_sign",         imu_pitch_sign_,         -1.0);
        nh_.param("imu_roll_sign",          imu_roll_sign_,           1.0);

        // ==========================
        //       PRE-ALIGN / PRE-GAIN params
        // ==========================
        // Old behavior: stay in GUIDED and wait for heading alignment/timeout.
        // New behavior: switch to FBWA and use the same predictive MPC idea before DIVE.
        // You can disable it from the rosrun command with:
        //   _use_fbwa_mpc_prealign:=false
        nh_.param("use_fbwa_mpc_prealign", use_fbwa_mpc_prealign_, true);
        // Alias, because we often call this stage "pre-gain" in field notes.
        nh_.param("use_fbwa_mpc_pregain",  use_fbwa_mpc_prealign_, use_fbwa_mpc_prealign_);

        nh_.param("align_hdg_tol_deg",      align_hdg_tol_deg_,       6.0);
        nh_.param("align_kp_roll",          align_kp_roll_,           0.28);
        nh_.param("align_roll_max_deg",     align_roll_max_deg_,      7.0);
        nh_.param("align_time_max_s",       align_time_max_s_,        1.2);

        // FBWA+MPC pre-align command limits. Keep pitch mild here; real dive starts in DIVE.
        nh_.param("pre_align_throttle",          pre_align_throttle_,          0.65);
        nh_.param("pre_align_mpc_pitch_deg",     pre_align_mpc_pitch_deg_,     0.0);
        nh_.param("pre_align_mpc_pitch_min_deg", pre_align_mpc_pitch_min_deg_, -6.0);
        nh_.param("pre_align_mpc_pitch_max_deg", pre_align_mpc_pitch_max_deg_,  6.0);
        nh_.param("pre_align_mpc_roll_cmd_max_deg", pre_align_mpc_roll_cmd_max_deg_, 20.0);
        nh_.param("pre_align_mpc_roll_grid_deg",    pre_align_mpc_roll_grid_deg_,     2.0);
        nh_.param("pre_align_mpc_pitch_grid_deg",   pre_align_mpc_pitch_grid_deg_,    1.0);
        nh_.param("pre_align_mode_retry_s",         pre_align_mode_retry_s_,          0.50);

        // ==========================
        //       Estimator params
        // ==========================
        nh_.param("default_ground_speed_mps", default_ground_speed_mps_, 19.0);
        nh_.param("min_ground_speed_mps",     min_ground_speed_mps_,      9.0);
        nh_.param("max_ground_speed_mps",     max_ground_speed_mps_,     38.0);
        nh_.param("speed_filter_alpha",       speed_filter_alpha_,        0.20);

        // Strong-vector estimator. MAVROS velocity_local is ROS ENU:
        // x=East, y=North, z=Up. We convert it internally to N/E/U.
        nh_.param<std::string>("velocity_topic", velocity_topic_,
                               std::string("/mavros/local_position/velocity_local"));
        nh_.param("use_velocity_topic",       use_velocity_topic_,       true);
        nh_.param("velocity_timeout_s",       velocity_timeout_s_,       0.45);
        nh_.param("gps_stale_abort_s",        gps_stale_abort_s_,        0.80);
        nh_.param("imu_stale_abort_s",        imu_stale_abort_s_,        0.60);
        nh_.param("rel_alt_stale_abort_s",    rel_alt_stale_abort_s_,    0.60);
        nh_.param("sensor_guard_enabled",     sensor_guard_enabled_,     true);
        nh_.param("min_track_speed_mps",      min_track_speed_mps_,      3.0);
        nh_.param("flight_path_offset_limit_deg", flight_path_offset_limit_deg_, 18.0);

        // ==========================
        //         DIVE MPC params
        // ==========================
        // IMPORTANT: plain mpc_* and smoothing names below are DIVE-only.
        nh_.param("use_vec_filter",         use_vec_filter_,          true);
        nh_.param("vec_filter_alpha",       vec_filter_alpha_,        0.16);

        nh_.param("mpc_N",                  dive_mpc_.N,                   28);
        nh_.param("mpc_dt",                 dive_mpc_.dt,                  0.08);

        // tracking weights
        nh_.param("mpc_q_vec",              dive_mpc_.q_vec,               7.5);  // heading-to-target angle
        nh_.param("mpc_q_cross",            dive_mpc_.q_cross,             0.020); // predicted lateral miss distance
        nh_.param("mpc_q_pitch",            dive_mpc_.q_pitch,             8.0);  // pitch tracking
        nh_.param("mpc_q_terminal",         dive_mpc_.q_terminal,          0.50); // terminal alignment bonus
        nh_.param("mpc_q_floor",            dive_mpc_.q_floor,          6000.0);  // predicted floor violation penalty

        // Strong pass-through/intercept terms. These act on the real motion vector,
        // not only on compass heading. Keep defaults moderate; tune from logs.
        nh_.param("mpc_q_los_rate",         dive_mpc_.q_los_rate,          1.20); // (deg/s)^2
        nh_.param("mpc_q_terminal_miss",    dive_mpc_.q_terminal_miss,     0.90); // horizontal closest approach m^2
        nh_.param("mpc_q_bad_closing",      dive_mpc_.q_bad_closing,       0.35); // penalize moving away from target
        nh_.param("mpc_terminal_lookahead_s", dive_mpc_.terminal_lookahead_s, 12.0);

        // effort weights
        nh_.param("mpc_r_roll",             dive_mpc_.r_roll,              0.055);
        nh_.param("mpc_r_pitch",            dive_mpc_.r_pitch,             0.060);

        // smoothness penalties: the main anti-oscillation terms.
        nh_.param("mpc_r_droll",            dive_mpc_.r_droll,             1.60);
        nh_.param("mpc_r_dpitch",           dive_mpc_.r_dpitch,            2.40);
        nh_.param("mpc_r_pitch_ref",        dive_mpc_.r_pitch_ref,         1.10);

        // First-order attitude response models.
        // These are not physical constants; tune them from logs.
        nh_.param("mpc_model_kr",           dive_mpc_.model_kr,            2.8); // roll response speed 1/s
        nh_.param("mpc_model_kp",           dive_mpc_.model_kp,            2.0); // pitch response speed 1/s

        // Command grids. Finer grid = better but heavier CPU.
        nh_.param("mpc_roll_cmd_max_deg",   mpc_roll_cmd_max_deg_,    28.0);
        nh_.param("mpc_roll_grid_deg",      mpc_roll_grid_deg_,        2.0);

        nh_.param("mpc_pitch_grid_deg",     mpc_pitch_grid_deg_,       1.5);
        nh_.param("mpc_pitch_cmd_min_down_deg", mpc_pitch_cmd_min_down_deg_, 12.0);
        nh_.param("mpc_pitch_cmd_max_down_deg", mpc_pitch_cmd_max_down_deg_, 58.0);

        // Slew limits. These remove fast stick jumps after MPC selection.
        nh_.param("roll_slew_deg_s",        dive_mpc_.roll_slew_deg_s,         28.0);
        nh_.param("pitch_slew_deg_s",       dive_mpc_.pitch_slew_deg_s,        25.0);

        // Final command LPF. Use with slew; do not set too low or response becomes late.
        nh_.param("cmd_filter_alpha",       dive_mpc_.cmd_filter_alpha,         0.55);

        // Deadbands stop ±one-grid-cell dithering near target line.
        nh_.param("roll_deadband_deg",      dive_mpc_.roll_deadband_deg,        1.2);
        nh_.param("pitch_deadband_deg",     dive_mpc_.pitch_deadband_deg,       0.8);

        // Reject invalid runtime tuning before any control loop starts.  This also
        // prevents a zero/negative horizon or NaN gain from contaminating either
        // profile while keeping valid zero weights available for deliberate tuning.
        sanitizeMpcProfile(pregain_mpc_, "PRE-GAIN");
        sanitizeMpcProfile(dive_mpc_,    "DIVE");
        sanitizeFilterAlpha(pregain_vec_filter_alpha_, 0.16, "pregain_vec_filter_alpha");
        sanitizeFilterAlpha(vec_filter_alpha_,         0.16, "vec_filter_alpha");

        // ==========================
        //        ROS I/O
        // ==========================
        state_sub_   = nh_.subscribe("/mavros/state", 10, &AdvancedDiveMPC::stateCb, this);
        gps_sub_     = nh_.subscribe("/mavros/global_position/global", 10, &AdvancedDiveMPC::gpsCb, this);
        rel_alt_sub_ = nh_.subscribe("/mavros/global_position/rel_alt", 10, &AdvancedDiveMPC::relAltCb, this);
        hdg_sub_     = nh_.subscribe("/mavros/global_position/compass_hdg", 10, &AdvancedDiveMPC::hdgCb, this);
        imu_sub_     = nh_.subscribe("/mavros/imu/data", 10, &AdvancedDiveMPC::imuCb, this);
        velocity_sub_= nh_.subscribe(velocity_topic_, 20, &AdvancedDiveMPC::velocityCb, this);

        abort_sub_   = nh_.subscribe("/dive/abort", 1, &AdvancedDiveMPC::abortCb, this);
        auto_sub_    = nh_.subscribe("/mission/auto", 1, &AdvancedDiveMPC::autoCb, this);
        target_offset_sub_ = nh_.subscribe("/dive/target_offset_ne", 1, &AdvancedDiveMPC::targetOffsetCb, this);

        rc_pub_      = nh_.advertise<mavros_msgs::OverrideRCIn>("/mavros/rc/override", 10);

        arm_cli_     = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
        mode_cli_    = nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
        cmdint_cli_  = nh_.serviceClient<mavros_msgs::CommandInt>("/mavros/cmd/command_int");

        ROS_INFO("advanced_fbwa_dive_node_mpc ready. base_target=(%.7f, %.7f) offset_NE=(%+.2f, %+.2f)m effective_target=(%.7f, %.7f), trig=%.1fm",
                 target_base_lat_, target_base_lon_,
                 target_offset_north_m_, target_offset_east_m_,
                 target_lat_, target_lon_, trigger_dist_m_);
        ROS_INFO("DIVE MPC: N=%d dt=%.2f horizon=%.2fs | rollMax=%.1f grid=%.1f | pitchDown[%.1f..%.1f] grid=%.1f",
                 dive_mpc_.N, dive_mpc_.dt, dive_mpc_.N * dive_mpc_.dt, mpc_roll_cmd_max_deg_, mpc_roll_grid_deg_,
                 mpc_pitch_cmd_min_down_deg_, mpc_pitch_cmd_max_down_deg_, mpc_pitch_grid_deg_);
        ROS_INFO("DIVE weights: q_vec=%.2f q_cross=%.4f q_pitch=%.2f q_floor=%.1f losRate=%.2f termMiss=%.2f badClosing=%.2f | r_droll=%.2f r_dpitch=%.2f r_pitch_ref=%.2f",
                 dive_mpc_.q_vec, dive_mpc_.q_cross, dive_mpc_.q_pitch, dive_mpc_.q_floor,
                 dive_mpc_.q_los_rate, dive_mpc_.q_terminal_miss, dive_mpc_.q_bad_closing,
                 dive_mpc_.r_droll, dive_mpc_.r_dpitch, dive_mpc_.r_pitch_ref);
        ROS_INFO("PRE-GAIN MPC: N=%d dt=%.2f horizon=%.2fs | q_vec=%.2f q_cross=%.4f losRate=%.2f termMiss=%.2f | r_roll=%.3f r_droll=%.2f | slew=%.1f alpha=%.2f deadband=%.1f",
                 pregain_mpc_.N, pregain_mpc_.dt, pregain_mpc_.N * pregain_mpc_.dt,
                 pregain_mpc_.q_vec, pregain_mpc_.q_cross, pregain_mpc_.q_los_rate,
                 pregain_mpc_.q_terminal_miss, pregain_mpc_.r_roll, pregain_mpc_.r_droll,
                 pregain_mpc_.roll_slew_deg_s, pregain_mpc_.cmd_filter_alpha,
                 pregain_mpc_.roll_deadband_deg);
        ROS_INFO("VECTOR V2: velocity_topic=%s use=%s timeout=%.2fs | stale guards GPS/IMU/ALT %.2f/%.2f/%.2fs | target vector LPF is component-wise N/E",
                 velocity_topic_.c_str(), use_velocity_topic_ ? "YES" : "NO", velocity_timeout_s_,
                 gps_stale_abort_s_, imu_stale_abort_s_, rel_alt_stale_abort_s_);
        ROS_INFO("NAV/PRE-GAIN: %s | throttle=%.2f alt_hold=%s alt_target_param=%.1f pitch_lim[%.1f..%.1f] rollMax=%.1f | skip_prealign_after_trigger=%s",
                 use_fbwa_mpc_nav_ ? "FBWA+MPC" : (use_guided_nav_before_trigger_ ? "GUIDED" : "PASSIVE"),
                 nav_throttle_, nav_alt_hold_enabled_ ? "ON" : "OFF", nav_alt_target_m_,
                 nav_mpc_pitch_min_deg_, nav_mpc_pitch_max_deg_, nav_mpc_roll_cmd_max_deg_,
                 skip_prealign_after_trigger_ ? "YES" : "NO");
        ROS_INFO("PRE-ALIGN: %s | tol=%.1fdeg timeout=%.2fs throttle=%.2f pitch_ref=%.1f pitch_lim[%.1f..%.1f] rollMax=%.1f",
                 use_fbwa_mpc_prealign_ ? "FBWA+MPC" : "LEGACY GUIDED/ROLL",
                 align_hdg_tol_deg_, align_time_max_s_, pre_align_throttle_,
                 pre_align_mpc_pitch_deg_, pre_align_mpc_pitch_min_deg_,
                 pre_align_mpc_pitch_max_deg_, pre_align_mpc_roll_cmd_max_deg_);
    }

    void run()
    {
        ros::Rate rate(loop_hz_);

        waitForConnection();
        waitForGPS();
        waitForRelAlt();

        lockAltitudeAMSL();
        lockNavAltitude();

        if (auto_arm_on_start_) {
            armIfNeeded();
        } else {
            ROS_INFO("AUTO ARM disabled: node will not arm the aircraft on start.");
        }

        if (use_fbwa_mpc_nav_) {
            // New full-control path: FBWA+MPC from the beginning.
            // No GUIDED and no reposition altitude target, so the 15-20 m GUIDED climb is avoided.
            setModeIfNeeded(fbw_mode_);
            last_nav_mode_req_ = ros::Time::now();
            resetControlMemory(navPitchRef());
            ROS_WARN("CONTINUOUS PRE-GAIN NAV enabled: node steers to QR in FBWA from start until DIVE trigger. GUIDED/reposition are disabled unless you set _use_fbwa_mpc_nav:=false.");
        } else if (use_guided_nav_before_trigger_) {
            setModeIfNeeded(guided_mode_);
            last_nav_mode_req_ = ros::Time::now();

            if (send_reposition_in_nav_) {
                sendReposition(target_lat_, target_lon_);
                last_repo_ = ros::Time::now();
            }
        } else {
            // Passive path: do not enter GUIDED at startup.
            // The plane keeps its current AUTO/FBWA/manual flight path until trigger distance.
            ROS_WARN("GUIDED NAV disabled: preserving current mode=%s. No reposition/altitude target will be sent before trigger.",
                     current_mode_.c_str());
        }

        state_ = NAVIGATE;

        while (ros::ok())
        {
            ros::spinOnce();

            if (state_ == DONE) { rate.sleep(); continue; }

            double dist_target = haversine(cur_lat_, cur_lon_, target_lat_, target_lon_);

            switch (state_)
            {
                case NAVIGATE:
                {
                    const ros::Time now = ros::Time::now();

                    if (use_fbwa_mpc_nav_) {
                        handleNavMpc(dist_target);
                    } else {
                        if (use_guided_nav_before_trigger_) {
                            if (current_mode_ != guided_mode_ &&
                                (last_nav_mode_req_.isZero() || (now - last_nav_mode_req_).toSec() >= nav_mode_retry_s_)) {
                                setModeIfNeeded(guided_mode_);
                                last_nav_mode_req_ = now;
                            }

                            if (send_reposition_in_nav_ &&
                                (last_repo_.isZero() || (now - last_repo_).toSec() >= reposition_period_s_)) {
                                sendReposition(target_lat_, target_lon_);
                                last_repo_ = now;
                            }
                        }

                        ROS_INFO_THROTTLE(1.5,
                            "[NAV] nav=%s mode=%s armed=%s rel_alt=%.1f dist=%.1f gs=%.1f",
                            use_guided_nav_before_trigger_ ? "GUIDED" : "PASSIVE",
                            current_mode_.c_str(), armed_ ? "YES":"NO",
                            rel_alt_m_, dist_target, estimatedGroundSpeed());
                    }

                    if (rel_alt_m_ >= dive_start_alt_min_m_ &&
                        dist_target <= trigger_dist_m_) {
                        if (skip_prealign_after_trigger_) {
                            ROS_WARN("TRIGGER HIT: continuous PRE-GAIN/NAV already active -> entering DIVE directly. rel_alt=%.1f dist=%.1f",
                                     rel_alt_m_, dist_target);
                            enterDive();
                        } else {
                            enterPreAlign();
                        }
                    }
                } break;

                case PRE_ALIGN: handlePreAlign(); break;
                case DIVE:      handleDive();     break;
                case RECOVER:   handleRecover();  break;
                case DONE:
                default: break;
            }

            rate.sleep();
        }
    }

private:
    enum State { NAVIGATE, PRE_ALIGN, DIVE, RECOVER, DONE };

    // ==========================
    // ROS members
    // ==========================
    ros::NodeHandle nh_;
    ros::Subscriber state_sub_, gps_sub_, rel_alt_sub_;
    ros::Subscriber hdg_sub_, imu_sub_, velocity_sub_;
    ros::Subscriber abort_sub_, auto_sub_;
    ros::Subscriber target_offset_sub_;
    ros::Publisher  rc_pub_;
    ros::ServiceClient arm_cli_, mode_cli_, cmdint_cli_;

    // ==========================
    // Params
    // ==========================
    // target_base_* are the raw GPS coordinates entered by the operator.
    // target_* are the effective coordinates after applying the manual N/E correction.
    double target_base_lat_{}, target_base_lon_{};
    double target_offset_north_m_{0.0}, target_offset_east_m_{0.0};
    double target_lat_{}, target_lon_{};
    double trigger_dist_m_{}, reposition_period_s_{};
    double dive_start_alt_min_m_{}, dive_floor_alt_m_{}, dive_floor_margin_m_{};
    double dive_pitch_deg_{}, dive_throttle_{};
    bool   enable_dive_time_limit_{false};
    double max_dive_time_s_{}, recover_pitch_deg_{}, recover_throttle_{}, recover_time_s_{};
    std::string guided_mode_{"GUIDED"}, fbw_mode_{"FBWA"}, auto_mode_{"AUTO"};
    double loop_hz_{100.0};

    // NAV before trigger
    bool   use_guided_nav_before_trigger_{false};
    bool   send_reposition_in_nav_{false};
    bool   auto_arm_on_start_{false};
    double nav_mode_retry_s_{0.50};

    // Full FBWA+MPC NAV
    bool   use_fbwa_mpc_nav_{true};
    double nav_throttle_{0.66};
    bool   nav_alt_hold_enabled_{true};
    double nav_alt_target_m_{-1.0};
    double nav_alt_lock_m_{0.0};
    double nav_alt_kp_pitch_{0.22};
    double nav_mpc_pitch_deg_{0.0};
    double nav_mpc_pitch_min_deg_{-7.0};
    double nav_mpc_pitch_max_deg_{8.0};
    double nav_mpc_roll_cmd_max_deg_{25.0};
    double nav_mpc_roll_grid_deg_{2.0};
    double nav_mpc_pitch_grid_deg_{1.0};
    bool   pregain_use_vec_filter_{true};
    double pregain_vec_filter_alpha_{0.16};
    MpcProfile pregain_mpc_{};
    bool   pregain_from_start_until_trigger_{true};
    bool   skip_prealign_after_trigger_{true};

    // LOS pitch ref
    bool   use_los_pitch_ref_{true};
    double pitch_target_alt_m_{0.0};
    double pitch_min_down_deg_{12.0};
    double pitch_max_down_deg_{58.0};
    double pitch_blend_{0.85};
    double pitch_ref_filter_alpha_{0.18};

    // RC
    int rc_ch_roll_{1}, rc_ch_pitch_{2}, rc_ch_throttle_{3}, rc_ch_yaw_{4};
    int stick_center_pwm_{1500}, stick_half_range_pwm_{400};
    int thr_min_pwm_{1100}, thr_max_pwm_{1900};
    double lim_roll_max_deg_{45.0}, lim_pitch_up_deg_{25.0}, lim_pitch_down_deg_{60.0};
    bool invert_pitch_sign_{false};
    double imu_pitch_sign_{-1.0};
    double imu_roll_sign_{1.0};

    // PRE-ALIGN / PRE-GAIN
    bool   use_fbwa_mpc_prealign_{true};
    double align_hdg_tol_deg_{6.0};
    double align_kp_roll_{0.28};
    double align_roll_max_deg_{7.0};
    double align_time_max_s_{1.2};

    double pre_align_throttle_{0.65};
    double pre_align_mpc_pitch_deg_{0.0};
    double pre_align_mpc_pitch_min_deg_{-6.0};
    double pre_align_mpc_pitch_max_deg_{6.0};
    double pre_align_mpc_roll_cmd_max_deg_{20.0};
    double pre_align_mpc_roll_grid_deg_{2.0};
    double pre_align_mpc_pitch_grid_deg_{1.0};
    double pre_align_mode_retry_s_{0.50};

    // Estimator
    double default_ground_speed_mps_{19.0};
    double min_ground_speed_mps_{9.0};
    double max_ground_speed_mps_{38.0};
    double speed_filter_alpha_{0.20};

    std::string velocity_topic_{"/mavros/local_position/velocity_local"};
    bool   use_velocity_topic_{true};
    double velocity_timeout_s_{0.45};
    double gps_stale_abort_s_{0.80};
    double imu_stale_abort_s_{0.60};
    double rel_alt_stale_abort_s_{0.60};
    bool   sensor_guard_enabled_{true};
    double min_track_speed_mps_{3.0};
    double flight_path_offset_limit_deg_{18.0};

    // DIVE MPC. PRE-GAIN has its own independent profile above.
    bool   use_vec_filter_{true};
    double vec_filter_alpha_{0.16};
    MpcProfile dive_mpc_{};

    double mpc_roll_cmd_max_deg_{28.0};
    double mpc_roll_grid_deg_{2.0};

    double mpc_pitch_grid_deg_{1.5};
    double mpc_pitch_cmd_min_down_deg_{12.0};
    double mpc_pitch_cmd_max_down_deg_{58.0};

    // ==========================
    // State vars
    // ==========================
    State state_{DONE};

    std::string current_mode_{"?"};
    bool connected_{false}, armed_{false};

    bool gps_ready_{false};
    double cur_lat_{0.0}, cur_lon_{0.0};
    double amsl_alt_locked_{0.0};
    double rel_alt_m_{0.0};
    bool rel_alt_ready_{false};
    ros::Time last_gps_stamp_;
    ros::Time last_gps_rx_time_;
    ros::Time last_rel_alt_rx_time_;
    ros::Time last_repo_;
    ros::Time last_nav_mode_req_;

    bool hdg_ready_{false};
    double hdg_deg_{0.0};
    ros::Time last_hdg_rx_time_;

    bool pitch_ready_{false};
    double pitch_deg_current_{0.0};
    double roll_deg_current_{0.0};
    ros::Time last_imu_rx_time_;

    bool abort_flag_{false};
    ros::Time dive_start_, recover_start_, pre_align_start_, last_pre_align_mode_req_;

    bool   dive_vec_initialized_{false};
    double dive_brg_filtered_deg_{0.0};
    double target_n_filtered_m_{0.0};
    double target_e_filtered_m_{0.0};

    bool   pitch_ref_initialized_{false};
    double pitch_ref_filtered_deg_{-35.0};

    // previous cmds for slew, smoothness penalty and final LPF
    double prev_roll_cmd_deg_{0.0};
    double prev_pitch_cmd_deg_{0.0};
    ros::Time last_ctrl_time_;

    // speed estimation from GPS/relative altitude
    bool prev_gps_for_speed_{false};
    ros::Time prev_gps_time_;
    double prev_gps_lat_{0.0}, prev_gps_lon_{0.0};
    bool ground_speed_ready_{false};
    double ground_speed_mps_{19.0};

    // GPS-derived horizontal velocity fallback (N/E).
    bool gps_velocity_ready_{false};
    double gps_vn_mps_{0.0};
    double gps_ve_mps_{0.0};
    ros::Time last_gps_velocity_time_;

    // Preferred MAVROS local velocity, converted ENU -> N/E/U.
    bool local_velocity_ready_{false};
    double local_vn_mps_{0.0};
    double local_ve_mps_{0.0};
    double local_vu_mps_{0.0};
    ros::Time last_velocity_rx_time_;

    bool prev_alt_for_speed_{false};
    ros::Time prev_alt_time_;
    double prev_rel_alt_m_{0.0};
    bool vertical_speed_ready_{false};
    double vertical_speed_mps_{0.0};

    // ==========================
    // Utils
    // ==========================
    static double deg2rad(double d){ return d*M_PI/180.0; }
    static double rad2deg(double r){ return r*180.0/M_PI; }

    static double wrap180(double a)
    {
        a = std::fmod(a+180.0, 360.0);
        if (a < 0) a += 360.0;
        return a - 180.0;
    }

    static double wrap360(double a)
    {
        a = std::fmod(a, 360.0);
        if (a < 0) a += 360.0;
        return a;
    }

    // Apply a local North/East offset to latitude/longitude using a spherical Earth model.
    // This is accurate well beyond the few-metre corrections used by the GUI.
    static void offsetLatLonMeters(double base_lat_deg, double base_lon_deg,
                                   double north_m, double east_m,
                                   double &out_lat_deg, double &out_lon_deg)
    {
        const double R = 6371000.0;
        const double distance_m = std::hypot(north_m, east_m);

        if (distance_m <= 1.0e-9) {
            out_lat_deg = base_lat_deg;
            out_lon_deg = base_lon_deg;
            return;
        }

        const double angular_distance = distance_m / R;
        const double bearing_rad = std::atan2(east_m, north_m); // 0=N, +90deg=E
        const double lat1 = deg2rad(base_lat_deg);
        const double lon1 = deg2rad(base_lon_deg);

        const double sin_lat2 = std::sin(lat1) * std::cos(angular_distance)
                              + std::cos(lat1) * std::sin(angular_distance) * std::cos(bearing_rad);
        const double lat2 = std::asin(clamp(sin_lat2, -1.0, 1.0));
        const double lon2 = lon1 + std::atan2(
            std::sin(bearing_rad) * std::sin(angular_distance) * std::cos(lat1),
            std::cos(angular_distance) - std::sin(lat1) * std::sin(lat2));

        out_lat_deg = rad2deg(lat2);
        out_lon_deg = wrap180(rad2deg(lon2));
    }

    static double haversine(double lat1,double lon1,double lat2,double lon2)
    {
        const double R=6371000.0;
        double dLat=deg2rad(lat2-lat1);
        double dLon=deg2rad(lon2-lon1);
        double a= std::sin(dLat/2)*std::sin(dLat/2)
                + std::cos(deg2rad(lat1))*std::cos(deg2rad(lat2))
                * std::sin(dLon/2)*std::sin(dLon/2);
        double c=2*std::atan2(std::sqrt(a), std::sqrt(std::max(0.0, 1-a)));
        return R*c;
    }

    static double bearing_deg(double lat1,double lon1,double lat2,double lon2)
    {
        double L1 = deg2rad(lat1), L2 = deg2rad(lat2);
        double dLon = deg2rad(lon2-lon1);
        double y = std::sin(dLon) * std::cos(L2);
        double x = std::cos(L1)*std::sin(L2) - std::sin(L1)*std::cos(L2)*std::cos(dLon);
        double br = rad2deg(std::atan2(y, x));
        return wrap360(br);
    }

    static std::string stampStr(const ros::Time& t)
    {
        time_t sec = t.sec;
        struct tm tm_info;
        localtime_r(&sec, &tm_info);
        char buf[32];
        strftime(buf, sizeof(buf), "%H:%M:%S", &tm_info);
        int msec = static_cast<int>(t.nsec / 1000000);
        std::ostringstream oss;
        oss << buf << '.' << std::setw(3) << std::setfill('0') << msec;
        return oss.str();
    }

    static std::string nowStr(){ return stampStr(ros::Time::now()); }

    static double clamp(double x, double lo, double hi)
    {
        return std::min(hi, std::max(lo, x));
    }

    static double lpf(double y_prev, double x, double alpha)
    {
        alpha = clamp(alpha, 0.0, 1.0);
        return y_prev + alpha * (x - y_prev);
    }

    static void sanitizeFilterAlpha(double &alpha, double fallback, const char *name)
    {
        const double original = alpha;
        if (!std::isfinite(alpha)) alpha = fallback;
        alpha = clamp(alpha, 0.0, 1.0);
        if (!std::isfinite(original) || alpha != original) {
            ROS_WARN("Invalid %s corrected to %.3f", name, alpha);
        }
    }

    static void sanitizeMpcProfile(MpcProfile &p, const char *name)
    {
        bool corrected = false;

        if (p.N < 1)   { p.N = 1;   corrected = true; }
        if (p.N > 200) { p.N = 200; corrected = true; }

        if (!std::isfinite(p.dt) || p.dt <= 0.0) {
            p.dt = 0.1;
            corrected = true;
        }
        const double dt_clamped = clamp(p.dt, 0.001, 1.0);
        if (dt_clamped != p.dt) {
            p.dt = dt_clamped;
            corrected = true;
        }

        auto nonnegative = [&corrected](double &value) {
            if (!std::isfinite(value) || value < 0.0) {
                value = 0.0;
                corrected = true;
            }
        };

        nonnegative(p.q_vec);
        nonnegative(p.q_cross);
        nonnegative(p.q_pitch);
        nonnegative(p.q_terminal);
        nonnegative(p.q_floor);
        nonnegative(p.q_los_rate);
        nonnegative(p.q_terminal_miss);
        nonnegative(p.q_bad_closing);
        nonnegative(p.terminal_lookahead_s);
        nonnegative(p.r_roll);
        nonnegative(p.r_pitch);
        nonnegative(p.r_droll);
        nonnegative(p.r_dpitch);
        nonnegative(p.r_pitch_ref);
        nonnegative(p.model_kr);
        nonnegative(p.model_kp);
        nonnegative(p.roll_slew_deg_s);
        nonnegative(p.pitch_slew_deg_s);
        nonnegative(p.roll_deadband_deg);
        nonnegative(p.pitch_deadband_deg);

        if (!std::isfinite(p.cmd_filter_alpha)) {
            p.cmd_filter_alpha = 0.55;
            corrected = true;
        }
        const double alpha_clamped = clamp(p.cmd_filter_alpha, 0.0, 1.0);
        if (alpha_clamped != p.cmd_filter_alpha) {
            p.cmd_filter_alpha = alpha_clamped;
            corrected = true;
        }

        if (corrected) {
            ROS_WARN("%s MPC profile contained invalid values; safe bounds were applied.", name);
        }
    }

    // angle-aware LPF: y = y + alpha*wrap180(x - y)
    static double lpf_angle_deg(double y_prev, double x, double alpha)
    {
        double e = wrap180(x - y_prev);
        return wrap360(y_prev + clamp(alpha, 0.0, 1.0) * e);
    }

    // Local small-area target vector. For the competition-scale distances this avoids
    // reconstructing N/E from a filtered bearing and a new distance (the old hybrid-vector issue).
    static void deltaNorthEastMeters(double lat_from_deg, double lon_from_deg,
                                     double lat_to_deg, double lon_to_deg,
                                     double &north_m, double &east_m)
    {
        const double R = 6371000.0;
        const double lat1 = deg2rad(lat_from_deg);
        const double lat2 = deg2rad(lat_to_deg);
        const double dlat = lat2 - lat1;
        const double dlon = deg2rad(wrap180(lon_to_deg - lon_from_deg));
        const double latm = 0.5 * (lat1 + lat2);
        north_m = R * dlat;
        east_m  = R * dlon * std::cos(latm);
    }

    void rawTargetVectorNE(double &north_m, double &east_m) const
    {
        deltaNorthEastMeters(cur_lat_, cur_lon_, target_lat_, target_lon_, north_m, east_m);
    }

    // Filter the vector components, not the angle. This keeps distance and bearing
    // geometrically consistent during fast turns and near the target.
    void updateTargetVectorFilter()
    {
        double n_raw = 0.0, e_raw = 0.0;
        rawTargetVectorNE(n_raw, e_raw);

        // PRE-GAIN/PRE_ALIGN and DIVE have independent vector-filter tuning.
        const bool use_pregain_profile = (state_ == NAVIGATE || state_ == PRE_ALIGN);
        const bool filter_enabled = use_pregain_profile ? pregain_use_vec_filter_ : use_vec_filter_;
        const double filter_alpha = use_pregain_profile
                                      ? pregain_vec_filter_alpha_
                                      : vec_filter_alpha_;

        if (!dive_vec_initialized_) {
            target_n_filtered_m_ = n_raw;
            target_e_filtered_m_ = e_raw;
            dive_vec_initialized_ = true;
        } else if (filter_enabled) {
            target_n_filtered_m_ = lpf(target_n_filtered_m_, n_raw, filter_alpha);
            target_e_filtered_m_ = lpf(target_e_filtered_m_, e_raw, filter_alpha);
        } else {
            target_n_filtered_m_ = n_raw;
            target_e_filtered_m_ = e_raw;
        }

        dive_brg_filtered_deg_ = wrap360(rad2deg(std::atan2(target_e_filtered_m_, target_n_filtered_m_)));
    }

    double estimatedGroundSpeed() const
    {
        double v = ground_speed_ready_ ? ground_speed_mps_ : default_ground_speed_mps_;
        return clamp(v, min_ground_speed_mps_, max_ground_speed_mps_);
    }

    bool velocityTopicFresh() const
    {
        return use_velocity_topic_ && local_velocity_ready_ && !last_velocity_rx_time_.isZero() &&
               (ros::Time::now() - last_velocity_rx_time_).toSec() <= velocity_timeout_s_;
    }

    // Return N/E/U velocity in m/s. Priority: MAVROS velocity_local -> GPS derivative
    // + rel-alt derivative -> heading + scalar speed fallback.
    void getVelocityNEU(double &vn, double &ve, double &vu, std::string *source=nullptr) const
    {
        if (velocityTopicFresh()) {
            vn = local_vn_mps_;
            ve = local_ve_mps_;
            vu = local_vu_mps_;
            if (source) *source = "VEL_LOCAL";
            return;
        }

        if (gps_velocity_ready_ && !last_gps_velocity_time_.isZero() &&
            (ros::Time::now() - last_gps_velocity_time_).toSec() <= std::max(0.6, gps_stale_abort_s_)) {
            vn = gps_vn_mps_;
            ve = gps_ve_mps_;
            vu = vertical_speed_ready_ ? vertical_speed_mps_ : 0.0;
            if (source) *source = "GPS_DERIV";
            return;
        }

        const double v = estimatedGroundSpeed();
        const double psi = deg2rad(hdg_ready_ ? hdg_deg_ : 0.0);
        vn = v * std::cos(psi);
        ve = v * std::sin(psi);
        vu = vertical_speed_ready_ ? vertical_speed_mps_ : 0.0;
        if (source) *source = "HDG_FALLBACK";
    }

    double currentTrackDeg() const
    {
        double vn=0.0, ve=0.0, vu=0.0;
        getVelocityNEU(vn, ve, vu, nullptr);
        const double vh = std::hypot(vn, ve);
        if (vh >= min_track_speed_mps_) {
            return wrap360(rad2deg(std::atan2(ve, vn)));
        }
        return hdg_ready_ ? hdg_deg_ : dive_brg_filtered_deg_;
    }

    double currentLosRateDegS() const
    {
        double vn=0.0, ve=0.0, vu=0.0;
        getVelocityNEU(vn, ve, vu, nullptr);
        const double r2 = target_n_filtered_m_*target_n_filtered_m_ +
                          target_e_filtered_m_*target_e_filtered_m_;
        if (r2 < 4.0) return 0.0;
        const double lambda_dot = (target_e_filtered_m_ * vn - target_n_filtered_m_ * ve) / r2;
        return rad2deg(lambda_dot);
    }

    double currentProjectedMissM(double *t_ca_out=nullptr) const
    {
        double vn=0.0, ve=0.0, vu=0.0;
        getVelocityNEU(vn, ve, vu, nullptr);
        const double v2 = vn*vn + ve*ve;
        double t_ca = 0.0;
        if (v2 > 1.0) {
            t_ca = (target_n_filtered_m_*vn + target_e_filtered_m_*ve) / v2;
            t_ca = clamp(t_ca, 0.0, std::max(0.0, dive_mpc_.terminal_lookahead_s));
        }
        if (t_ca_out) *t_ca_out = t_ca;
        const double mn = target_n_filtered_m_ - vn*t_ca;
        const double me = target_e_filtered_m_ - ve*t_ca;
        return std::hypot(mn, me);
    }

    bool criticalSensorsFresh(std::string *reason=nullptr) const
    {
        if (!sensor_guard_enabled_) return true;
        const ros::Time now = ros::Time::now();
        if (last_gps_rx_time_.isZero() || (now-last_gps_rx_time_).toSec() > gps_stale_abort_s_) {
            if (reason) *reason = "GPS_STALE";
            return false;
        }
        if (last_imu_rx_time_.isZero() || (now-last_imu_rx_time_).toSec() > imu_stale_abort_s_) {
            if (reason) *reason = "IMU_STALE";
            return false;
        }
        if (last_rel_alt_rx_time_.isZero() || (now-last_rel_alt_rx_time_).toSec() > rel_alt_stale_abort_s_) {
            if (reason) *reason = "REL_ALT_STALE";
            return false;
        }
        return true;
    }

    // ==========================
    // Callbacks
    // ==========================
    void stateCb(const mavros_msgs::State::ConstPtr& msg)
    {
        connected_    = msg->connected;
        armed_        = msg->armed;
        current_mode_ = msg->mode;
    }

    void gpsCb(const sensor_msgs::NavSatFix::ConstPtr& msg)
    {
        if (msg->status.status >= 0) {
            ros::Time t = msg->header.stamp;
            if (t.isZero()) t = ros::Time::now();

            if (prev_gps_for_speed_) {
                double dt = (t - prev_gps_time_).toSec();
                if (dt > 0.05 && dt < 2.0) {
                    double dn = 0.0, de = 0.0;
                    deltaNorthEastMeters(prev_gps_lat_, prev_gps_lon_, msg->latitude, msg->longitude, dn, de);
                    double vn = dn / dt;
                    double ve = de / dt;
                    double v = std::hypot(vn, ve);
                    if (std::isfinite(vn) && std::isfinite(ve) && v >= 0.0 && v < 80.0) {
                        if (!gps_velocity_ready_) {
                            gps_vn_mps_ = vn;
                            gps_ve_mps_ = ve;
                            gps_velocity_ready_ = true;
                        } else {
                            gps_vn_mps_ = lpf(gps_vn_mps_, vn, speed_filter_alpha_);
                            gps_ve_mps_ = lpf(gps_ve_mps_, ve, speed_filter_alpha_);
                        }
                        last_gps_velocity_time_ = ros::Time::now();

                        const double vf = std::hypot(gps_vn_mps_, gps_ve_mps_);
                        if (!ground_speed_ready_) {
                            ground_speed_mps_ = vf;
                            ground_speed_ready_ = true;
                        } else {
                            ground_speed_mps_ = lpf(ground_speed_mps_, vf, speed_filter_alpha_);
                        }
                    }
                }
            }

            prev_gps_for_speed_ = true;
            prev_gps_time_ = t;
            prev_gps_lat_ = msg->latitude;
            prev_gps_lon_ = msg->longitude;

            cur_lat_ = msg->latitude;
            cur_lon_ = msg->longitude;
            last_gps_stamp_ = t;
            last_gps_rx_time_ = ros::Time::now();
            if (!gps_ready_) {
                amsl_alt_locked_ = msg->altitude;
                gps_ready_ = true;
                ROS_INFO("GPS fix: lat=%.7f lon=%.7f (gps_time=%s)",
                         cur_lat_, cur_lon_, stampStr(last_gps_stamp_).c_str());
            }
        }
    }

    void relAltCb(const std_msgs::Float64::ConstPtr& msg)
    {
        ros::Time t = ros::Time::now();
        double alt = msg->data;

        if (prev_alt_for_speed_) {
            double dt = (t - prev_alt_time_).toSec();
            if (dt > 0.02 && dt < 1.0) {
                double vz = (alt - prev_rel_alt_m_) / dt; // + up, - down
                if (std::isfinite(vz) && std::fabs(vz) < 50.0) {
                    if (!vertical_speed_ready_) {
                        vertical_speed_mps_ = vz;
                        vertical_speed_ready_ = true;
                    } else {
                        vertical_speed_mps_ = lpf(vertical_speed_mps_, vz, speed_filter_alpha_);
                    }
                }
            }
        }

        prev_alt_for_speed_ = true;
        prev_alt_time_ = t;
        prev_rel_alt_m_ = alt;
        rel_alt_m_ = alt;
        rel_alt_ready_ = true;
        last_rel_alt_rx_time_ = t;
    }

    void hdgCb(const std_msgs::Float64::ConstPtr& msg)
    {
        hdg_deg_ = wrap360(msg->data);
        hdg_ready_ = true;
        last_hdg_rx_time_ = ros::Time::now();
    }

    void imuCb(const sensor_msgs::Imu::ConstPtr& msg)
    {
        tf2::Quaternion q(msg->orientation.x,
                          msg->orientation.y,
                          msg->orientation.z,
                          msg->orientation.w);
        double roll, pitch, yaw;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        roll_deg_current_  = imu_roll_sign_  * rad2deg(roll);
        pitch_deg_current_ = imu_pitch_sign_ * rad2deg(pitch);
        pitch_ready_ = true;
        last_imu_rx_time_ = ros::Time::now();
    }

    void velocityCb(const geometry_msgs::TwistStamped::ConstPtr& msg)
    {
        // MAVROS local_position/velocity_local follows ROS ENU convention.
        const double ve = msg->twist.linear.x;
        const double vn = msg->twist.linear.y;
        const double vu = msg->twist.linear.z;
        if (!std::isfinite(vn) || !std::isfinite(ve) || !std::isfinite(vu)) return;
        if (std::hypot(vn, ve) > 100.0 || std::fabs(vu) > 80.0) return;

        if (!local_velocity_ready_) {
            local_vn_mps_ = vn;
            local_ve_mps_ = ve;
            local_vu_mps_ = vu;
            local_velocity_ready_ = true;
        } else {
            local_vn_mps_ = lpf(local_vn_mps_, vn, speed_filter_alpha_);
            local_ve_mps_ = lpf(local_ve_mps_, ve, speed_filter_alpha_);
            local_vu_mps_ = lpf(local_vu_mps_, vu, speed_filter_alpha_);
        }
        last_velocity_rx_time_ = ros::Time::now();

        const double v = std::hypot(local_vn_mps_, local_ve_mps_);
        if (v > 0.2) {
            ground_speed_mps_ = v;
            ground_speed_ready_ = true;
        }
    }

    void abortCb(const std_msgs::Empty::ConstPtr&) { abort_flag_ = true; }

    void autoCb(const std_msgs::Empty::ConstPtr&)
    {
        abort_flag_ = true;
        stopRCOverride();
        setModeIfNeeded(auto_mode_);
        state_ = DONE;
        ROS_WARN("[AUTO] Forced exit to %s", auto_mode_.c_str());
    }

    void targetOffsetCb(const std_msgs::Float64MultiArray::ConstPtr& msg)
    {
        if (msg->data.size() < 2) {
            ROS_WARN("[TARGET UPDATE] expected [north_m, east_m], received %zu values", msg->data.size());
            return;
        }

        const double north_m = msg->data[0];
        const double east_m  = msg->data[1];
        if (!std::isfinite(north_m) || !std::isfinite(east_m)) {
            ROS_WARN("[TARGET UPDATE] rejected non-finite offset");
            return;
        }

        target_offset_north_m_ = north_m;
        target_offset_east_m_  = east_m;
        offsetLatLonMeters(target_base_lat_, target_base_lon_,
                           target_offset_north_m_, target_offset_east_m_,
                           target_lat_, target_lon_);

        // Force the heading-vector filter to start from the new target bearing.
        // Command slew and LPF memories are intentionally preserved so PRE-GAIN
        // and DIVE react to the new target without a violent RC jump.
        dive_vec_initialized_ = false;

        const double dist = gps_ready_
            ? haversine(cur_lat_, cur_lon_, target_lat_, target_lon_)
            : -1.0;
        ROS_WARN("[TARGET UPDATE] state=%d offset_NE=(%+.2f,%+.2f)m target=(%.7f,%.7f) dist=%.1f. Applied to PRE-GAIN/PRE-ALIGN/DIVE; DIVE LOS pitch will use the new distance.",
                 static_cast<int>(state_), target_offset_north_m_, target_offset_east_m_,
                 target_lat_, target_lon_, dist);
    }

    // ==========================
    // Boot helpers
    // ==========================
    void waitForConnection()
    {
        ROS_INFO("Waiting FCU connection...");
        ros::Rate r(20);
        while (ros::ok() && !connected_) { ros::spinOnce(); r.sleep(); }
        ROS_INFO("FCU connected.");
    }

    void waitForGPS()
    {
        ROS_INFO("Waiting GPS...");
        ros::Rate r(20);
        while (ros::ok() && !gps_ready_) { ros::spinOnce(); r.sleep(); }
    }

    void waitForRelAlt()
    {
        ROS_INFO("Waiting relative altitude...");
        ros::Rate r(20);
        while (ros::ok() && !rel_alt_ready_) { ros::spinOnce(); r.sleep(); }
    }

    void lockAltitudeAMSL() { ROS_INFO("ALT LOCK (AMSL)=%.2f", amsl_alt_locked_); }

    void lockNavAltitude()
    {
        nav_alt_lock_m_ = (nav_alt_target_m_ >= 0.0) ? nav_alt_target_m_ : rel_alt_m_;
        ROS_INFO("NAV ALT LOCK (REL)=%.1f m (%s)",
                 nav_alt_lock_m_, (nav_alt_target_m_ >= 0.0 ? "param" : "current"));
    }

    double navPitchRef() const
    {
        if (!nav_alt_hold_enabled_) {
            return clamp(nav_mpc_pitch_deg_, nav_mpc_pitch_min_deg_, nav_mpc_pitch_max_deg_);
        }

        // Positive error means target altitude is above current altitude -> small pitch up.
        // Default target is the altitude at node start, so it does NOT command the 20 m GUIDED climb.
        const double alt_err = nav_alt_lock_m_ - rel_alt_m_;
        const double cmd = nav_alt_kp_pitch_ * alt_err;
        return clamp(cmd, nav_mpc_pitch_min_deg_, nav_mpc_pitch_max_deg_);
    }

    void resetControlMemory(double pitch_ref)
    {
        pitch_ref_filtered_deg_ = pitch_ref;
        pitch_ref_initialized_  = true;
        prev_roll_cmd_deg_     = 0.0;
        prev_pitch_cmd_deg_    = pitch_ref;
        last_ctrl_time_        = ros::Time::now();
        dive_vec_initialized_  = false;
    }

    bool setModeIfNeeded(const std::string& mode)
    {
        if (current_mode_ == mode) return true;
        mavros_msgs::SetMode m;
        m.request.custom_mode = mode;
        bool ok = mode_cli_.call(m) && m.response.mode_sent;
        ROS_INFO("%s mode -> %s", ok ? "OK:" : "FAIL:", mode.c_str());
        return ok;
    }

    void armIfNeeded()
    {
        if (!armed_) {
            mavros_msgs::CommandBool a;
            a.request.value = true;
            if (arm_cli_.call(a) && a.response.success) ROS_INFO("Armed.");
            else ROS_WARN("Arming failed.");
        }
    }

    bool sendReposition(double lat, double lon)
    {
        mavros_msgs::CommandInt s;
        s.request.command = 192; // MAV_CMD_DO_REPOSITION
        s.request.frame   = 0;   // MAV_FRAME_GLOBAL
        s.request.current = 0;
        s.request.autocontinue = 0;
        s.request.x = static_cast<int32_t>(lat*1e7);
        s.request.y = static_cast<int32_t>(lon*1e7);
        s.request.z = static_cast<float>(amsl_alt_locked_);
        s.request.param1 = 0.0f;
        s.request.param2 = 0.0f;
        s.request.param3 = std::numeric_limits<float>::quiet_NaN();
        s.request.param4 = 0.0f;
        bool ok = cmdint_cli_.call(s) && s.response.success;
        ROS_INFO(ok ? "REPO -> %.7f, %.7f (Z=%.1f)" : "REPO failed", lat, lon, amsl_alt_locked_);
        return ok;
    }

    // ==========================
    // RC helpers
    // ==========================
    int pwmFromStick(double s)
    {
        s = clamp(s, -1.0, 1.0);
        int pwm = stick_center_pwm_ + static_cast<int>(s * stick_half_range_pwm_);
        return std::min(2000, std::max(1000, pwm));
    }

    double stickFromRollDeg(double roll_deg)
    {
        double s = roll_deg / std::max(1e-6, lim_roll_max_deg_);
        return clamp(s, -1.0, 1.0);
    }

    double stickFromPitchDeg(double pitch_deg)
    {
        double s = 0.0;
        if (pitch_deg >= 0.0) s = pitch_deg / std::max(1e-6, +lim_pitch_up_deg_);
        else                  s = pitch_deg / std::max(1e-6, lim_pitch_down_deg_);
        s = clamp(s, -1.0, 1.0);
        if (invert_pitch_sign_) s = -s;
        return s;
    }

    int pwmFromThrottle(double thr01)
    {
        double x = clamp(thr01, 0.0, 1.0);
        int pwm = thr_min_pwm_ + static_cast<int>(x * (thr_max_pwm_ - thr_min_pwm_));
        return std::min(2000, std::max(1000, pwm));
    }

    void publishRC(double roll_deg, double pitch_deg, double thr01)
    {
        mavros_msgs::OverrideRCIn rc;
        for (int i=0;i<8;i++) rc.channels[i] = 0;
        rc.channels[rc_ch_roll_     -1] = pwmFromStick(stickFromRollDeg(roll_deg));
        rc.channels[rc_ch_pitch_    -1] = pwmFromStick(stickFromPitchDeg(pitch_deg));
        rc.channels[rc_ch_throttle_ -1] = pwmFromThrottle(thr01);
        rc_pub_.publish(rc);
    }

    void publishRC_rollOnly(double roll_deg, double thr01)
    {
        mavros_msgs::OverrideRCIn rc;
        for (int i=0;i<8;i++) rc.channels[i] = 0;
        rc.channels[rc_ch_roll_     -1] = pwmFromStick(stickFromRollDeg(roll_deg));
        rc.channels[rc_ch_throttle_ -1] = pwmFromThrottle(thr01);
        rc_pub_.publish(rc);
    }

    void stopRCOverride()
    {
        mavros_msgs::OverrideRCIn rc;
        for (int i=0;i<8;i++) rc.channels[i] = 0;
        for (int k=0;k<5;k++) { rc_pub_.publish(rc); ros::Duration(0.02).sleep(); }
    }

    // ==========================
    // State transitions
    // ==========================
    void enterPreAlign()
    {
        state_ = PRE_ALIGN;
        pre_align_start_ = ros::Time::now();
        last_pre_align_mode_req_ = ros::Time(0);

        double brg = bearing_deg(cur_lat_, cur_lon_, target_lat_, target_lon_);
        dive_vec_initialized_ = false;
        updateTargetVectorFilter();
        brg = dive_brg_filtered_deg_;

        pitch_ref_filtered_deg_ = pre_align_mpc_pitch_deg_;
        pitch_ref_initialized_  = true;

        // Preserve the PRE-GAIN command memory across the optional PRE_ALIGN
        // boundary.  Resetting roll to zero here creates an avoidable stick step.
        const double pre_roll_max = std::max(1.0, std::fabs(pre_align_mpc_roll_cmd_max_deg_));
        const double pre_pitch_lo = std::min(pre_align_mpc_pitch_min_deg_, pre_align_mpc_pitch_max_deg_);
        const double pre_pitch_hi = std::max(pre_align_mpc_pitch_min_deg_, pre_align_mpc_pitch_max_deg_);
        prev_roll_cmd_deg_  = clamp(prev_roll_cmd_deg_, -pre_roll_max, pre_roll_max);
        prev_pitch_cmd_deg_ = clamp(prev_pitch_cmd_deg_, pre_pitch_lo, pre_pitch_hi);
        last_ctrl_time_     = ros::Time::now();

        if (use_fbwa_mpc_prealign_) {
            setModeIfNeeded(fbw_mode_);
            last_pre_align_mode_req_ = ros::Time::now();
        }

        ROS_INFO("=== PRE ALIGN START === mode=%s rel_alt=%.1f dist≈%.1f brg=%.1f",
                 use_fbwa_mpc_prealign_ ? "FBWA+MPC" : "LEGACY",
                 rel_alt_m_, haversine(cur_lat_, cur_lon_, target_lat_, target_lon_), brg);
    }

    void enterDive()
    {
        // Select the DIVE profile before refreshing the vector state.
        state_ = DIVE;
        dive_vec_initialized_ = false;
        updateTargetVectorFilter();
        const double dist_h = std::hypot(target_n_filtered_m_, target_e_filtered_m_);
        const double pitch_ref0 = use_los_pitch_ref_ ? computeLosPitchRef(dist_h) : dive_pitch_deg_;

        ROS_INFO("=== DIVE START === @ %s (gps=%s) rel_alt=%.1f dist=%.1f pitch_ref0=%.1f gs=%.1f",
                 nowStr().c_str(), stampStr(last_gps_stamp_).c_str(), rel_alt_m_, dist_h, pitch_ref0, estimatedGroundSpeed());

        abort_flag_ = false;
        setModeIfNeeded(fbw_mode_);

        pitch_ref_filtered_deg_ = pitch_ref0;
        pitch_ref_initialized_ = true;

        // Keep command memory continuous at PRE-GAIN -> DIVE.  The DIVE-specific
        // slew and LPF now control the hand-over instead of an instantaneous reset.
        const double dive_roll_max = std::max(1.0, std::fabs(mpc_roll_cmd_max_deg_));
        const double dive_pitch_lo = -std::max(mpc_pitch_cmd_min_down_deg_, mpc_pitch_cmd_max_down_deg_);
        const double dive_pitch_hi = -std::min(mpc_pitch_cmd_min_down_deg_, mpc_pitch_cmd_max_down_deg_);
        prev_roll_cmd_deg_  = clamp(prev_roll_cmd_deg_, -dive_roll_max, dive_roll_max);
        prev_pitch_cmd_deg_ = clamp(prev_pitch_cmd_deg_, dive_pitch_lo, dive_pitch_hi);

        dive_start_     = ros::Time::now();
        last_ctrl_time_ = ros::Time::now();
    }

    void enterRecover()
    {
        recover_start_ = ros::Time::now();
        state_ = RECOVER;
    }

    // ==========================
    // FBWA+MPC NAV logic
    // ==========================
    void handleNavMpc(double dist_h)
    {
        if (!gps_ready_ || !pitch_ready_) {
            ROS_WARN_THROTTLE(1.0, "[PREGain NAV] waiting gps/imu...");
            return;
        }

        const ros::Time now = ros::Time::now();
        if (current_mode_ != fbw_mode_ &&
            (last_nav_mode_req_.isZero() || (now - last_nav_mode_req_).toSec() >= nav_mode_retry_s_)) {
            setModeIfNeeded(fbw_mode_);
            last_nav_mode_req_ = now;
        }

        const double brg_raw = bearing_deg(cur_lat_, cur_lon_, target_lat_, target_lon_);
        updateTargetVectorFilter();

        double dt_ctrl = (last_ctrl_time_.isZero() ? 0.0 : (now - last_ctrl_time_).toSec());
        if (dt_ctrl > 0.20) dt_ctrl = 0.20;
        last_ctrl_time_ = now;

        const double pitch_ref = navPitchRef();
        Cmd2D cmd = computeNavMpcCmd(dt_ctrl, pitch_ref);
        publishRC(cmd.roll_deg, cmd.pitch_deg, nav_throttle_);

        const double track = currentTrackDeg();
        const double err_raw = wrap180(brg_raw - track);
        const double err_f   = wrap180(dive_brg_filtered_deg_ - track);

        ROS_INFO_THROTTLE(0.5,
            "[PREGain NAV] mode=%s hdg=%.1f track=%.1f brg=%.1f brg_f=%.1f err=%.1f/%.1f dist=%.1f trig=%.1f alt=%.1f nav_alt=%.1f pitch_ref=%.1f roll=%.1f pitch=%.1f thr=%.2f",
            current_mode_.c_str(), hdg_deg_, track, brg_raw, dive_brg_filtered_deg_, err_raw, err_f,
            dist_h, trigger_dist_m_, rel_alt_m_, nav_alt_lock_m_, pitch_ref,
            cmd.roll_deg, cmd.pitch_deg, nav_throttle_);
    }

    // ==========================
    // PRE ALIGN logic
    // ==========================
    void handlePreAlign()
    {
        if (use_fbwa_mpc_prealign_) {
            handlePreAlignMpc();
            return;
        }

        // Legacy path: old simple heading correction. Kept for A/B testing from rosrun.
        if (!gps_ready_ || !hdg_ready_) {
            ROS_WARN_THROTTLE(1.0, "[ALIGN-LEGACY] waiting gps/hdg...");
            return;
        }

        double brg = bearing_deg(cur_lat_, cur_lon_, target_lat_, target_lon_);
        double err = wrap180(brg - hdg_deg_);

        double roll_cmd = align_kp_roll_ * err;
        roll_cmd = clamp(roll_cmd, -align_roll_max_deg_, align_roll_max_deg_);

        publishRC_rollOnly(roll_cmd, 0.62);

        ROS_INFO_THROTTLE(0.5, "[ALIGN-LEGACY] hdg=%.1f brg=%.1f err=%.1f roll_cmd=%.1f",
                          hdg_deg_, brg, err, roll_cmd);

        if (std::fabs(err) <= align_hdg_tol_deg_) {
            ROS_INFO("ALIGN OK (|err|=%.1f <= %.1f) -> entering DIVE", err, align_hdg_tol_deg_);
            enterDive();
            return;
        }

        double dt = (ros::Time::now() - pre_align_start_).toSec();
        if (dt > align_time_max_s_) {
            ROS_WARN("ALIGN TIMEOUT (%.2fs) -> forcing DIVE", dt);
            enterDive();
            return;
        }
    }

    void handlePreAlignMpc()
    {
        if (!gps_ready_ || !pitch_ready_) {
            ROS_WARN_THROTTLE(1.0, "[ALIGN FBWA-MPC] waiting gps/imu...");
            return;
        }

        ros::Time now = ros::Time::now();
        if (current_mode_ != fbw_mode_ &&
            (last_pre_align_mode_req_.isZero() || (now - last_pre_align_mode_req_).toSec() >= pre_align_mode_retry_s_)) {
            setModeIfNeeded(fbw_mode_);
            last_pre_align_mode_req_ = now;
        }

        double brg_raw = bearing_deg(cur_lat_, cur_lon_, target_lat_, target_lon_);
        updateTargetVectorFilter();

        double dt_ctrl = (last_ctrl_time_.isZero() ? 0.0 : (now - last_ctrl_time_).toSec());
        if (dt_ctrl > 0.20) dt_ctrl = 0.20;
        last_ctrl_time_ = now;

        double dist_h = haversine(cur_lat_, cur_lon_, target_lat_, target_lon_);
        Cmd2D cmd = computePreAlignMpcCmd(dt_ctrl, dist_h, brg_raw);
        publishRC(cmd.roll_deg, cmd.pitch_deg, pre_align_throttle_);

        const double track = currentTrackDeg();
        double err_raw = wrap180(brg_raw - track);
        double err_f   = wrap180(dive_brg_filtered_deg_ - track);

        ROS_INFO_THROTTLE(0.5,
            "[ALIGN FBWA-MPC] mode=%s hdg=%.1f track=%.1f brg=%.1f brg_f=%.1f err=%.1f/%.1f dist=%.1f alt=%.1f roll=%.1f pitch=%.1f thr=%.2f",
            current_mode_.c_str(), hdg_deg_, track, brg_raw, dive_brg_filtered_deg_, err_raw, err_f,
            dist_h, rel_alt_m_, cmd.roll_deg, cmd.pitch_deg, pre_align_throttle_);

        if (std::fabs(err_f) <= align_hdg_tol_deg_) {
            ROS_INFO("ALIGN FBWA-MPC OK (|err_f|=%.1f <= %.1f) -> entering DIVE", err_f, align_hdg_tol_deg_);
            enterDive();
            return;
        }

        double dt_align = (now - pre_align_start_).toSec();
        if (dt_align > align_time_max_s_) {
            ROS_WARN("ALIGN FBWA-MPC TIMEOUT (%.2fs) -> forcing DIVE", dt_align);
            enterDive();
            return;
        }
    }

    // ==========================
    // LOS pitch reference
    // ==========================
    double computeLosPitchRefAt(double rel_alt_m, double dist_h_m) const
    {
        const double target_alt = pitch_target_alt_m_;
        const double alt_err = rel_alt_m - target_alt;

        // gamma_des is negative for descent.
        const double gamma_des = -rad2deg(std::atan2(std::max(0.0, alt_err),
                                                    std::max(1.0, dist_h_m)));

        double cmd = clamp(gamma_des, -pitch_max_down_deg_, -pitch_min_down_deg_);
        cmd = pitch_blend_ * cmd + (1.0 - pitch_blend_) * dive_pitch_deg_;
        cmd = clamp(cmd, -pitch_max_down_deg_, -pitch_min_down_deg_);
        return cmd;
    }

    double computeLosPitchRef(double dist_h_m) const
    {
        return computeLosPitchRefAt(rel_alt_m_, dist_h_m);
    }

    // ==========================
    // MPC selection
    // ==========================
    struct Cmd2D { double roll_deg; double pitch_deg; };

    Cmd2D computeNavMpcCmd(double dt_real, double pitch_ref)
    {
        const double roll_max  = std::max(1.0, nav_mpc_roll_cmd_max_deg_);
        const double roll_step = std::max(0.25, std::fabs(nav_mpc_roll_grid_deg_));
        const double pitch_step = std::max(0.25, std::fabs(nav_mpc_pitch_grid_deg_));

        const double pitch_lo = std::min(nav_mpc_pitch_min_deg_, nav_mpc_pitch_max_deg_);
        const double pitch_hi = std::max(nav_mpc_pitch_min_deg_, nav_mpc_pitch_max_deg_);
        pitch_ref = clamp(pitch_ref, pitch_lo, pitch_hi);

        double best_cost = std::numeric_limits<double>::infinity();
        Cmd2D best{0.0, pitch_ref};

        for (double u_roll = -roll_max; u_roll <= roll_max + 1e-9; u_roll += roll_step)
        {
            for (double u_pitch = pitch_lo; u_pitch <= pitch_hi + 1e-9; u_pitch += pitch_step)
            {
                // NAV predicts heading-to-target while maintaining a mild/locked-altitude pitch.
                // It does not use LOS dive pitch; real descent begins in DIVE.
                double cost = simulateCost(u_roll, u_pitch, pitch_ref, pregain_mpc_, false);
                if (cost < best_cost) {
                    best_cost = cost;
                    best.roll_deg  = u_roll;
                    best.pitch_deg = u_pitch;
                }
            }
        }

        const double vec_err_now = wrap180(dive_brg_filtered_deg_ - currentTrackDeg());
        if (std::fabs(vec_err_now) < pregain_mpc_.roll_deadband_deg) {
            best.roll_deg = 0.0;
        }
        if (std::fabs(pitch_ref - pitch_deg_current_) < pregain_mpc_.pitch_deadband_deg) {
            best.pitch_deg = pitch_ref;
        }

        const double max_roll_step  = pregain_mpc_.roll_slew_deg_s  * std::max(0.0, dt_real);
        const double max_pitch_step = pregain_mpc_.pitch_slew_deg_s * std::max(0.0, dt_real);

        best.roll_deg  = clamp(best.roll_deg,
                               prev_roll_cmd_deg_ - max_roll_step,
                               prev_roll_cmd_deg_ + max_roll_step);

        best.pitch_deg = clamp(best.pitch_deg,
                               prev_pitch_cmd_deg_ - max_pitch_step,
                               prev_pitch_cmd_deg_ + max_pitch_step);

        const double a = clamp(pregain_mpc_.cmd_filter_alpha, 0.0, 1.0);
        best.roll_deg  = lpf(prev_roll_cmd_deg_,  best.roll_deg,  a);
        best.pitch_deg = lpf(prev_pitch_cmd_deg_, best.pitch_deg, a);

        best.roll_deg  = clamp(best.roll_deg, -roll_max, roll_max);
        best.pitch_deg = clamp(best.pitch_deg, pitch_lo, pitch_hi);

        prev_roll_cmd_deg_  = best.roll_deg;
        prev_pitch_cmd_deg_ = best.pitch_deg;

        ROS_INFO_THROTTLE(0.5,
            "[PREGain-MPC] gs=%.1f vec_err=%.1f pitch_ref=%.1f pitch_cmd=%.1f pitch_meas=%.1f cost=%.1f",
            estimatedGroundSpeed(), vec_err_now, pitch_ref, best.pitch_deg, pitch_deg_current_, best_cost);

        return best;
    }

    Cmd2D computePreAlignMpcCmd(double dt_real, double dist_h_m, double brg_raw_deg)
    {
        (void)dist_h_m;
        (void)brg_raw_deg;

        const double roll_max = std::max(1.0, pre_align_mpc_roll_cmd_max_deg_);
        const double roll_step = std::max(0.25, std::fabs(pre_align_mpc_roll_grid_deg_));
        const double pitch_step = std::max(0.25, std::fabs(pre_align_mpc_pitch_grid_deg_));

        const double pitch_lo = std::min(pre_align_mpc_pitch_min_deg_, pre_align_mpc_pitch_max_deg_);
        const double pitch_hi = std::max(pre_align_mpc_pitch_min_deg_, pre_align_mpc_pitch_max_deg_);
        const double pitch_ref = clamp(pre_align_mpc_pitch_deg_, pitch_lo, pitch_hi);

        double best_cost = std::numeric_limits<double>::infinity();
        Cmd2D best{0.0, pitch_ref};

        for (double u_roll = -roll_max; u_roll <= roll_max + 1e-9; u_roll += roll_step)
        {
            for (double u_pitch = pitch_lo; u_pitch <= pitch_hi + 1e-9; u_pitch += pitch_step)
            {
                // false = pre-align does not use LOS dive pitch prediction.
                // It only points the nose toward the target while keeping a mild pitch.
                double cost = simulateCost(u_roll, u_pitch, pitch_ref, pregain_mpc_, false);
                if (cost < best_cost) {
                    best_cost = cost;
                    best.roll_deg  = u_roll;
                    best.pitch_deg = u_pitch;
                }
            }
        }

        double vec_err_now = wrap180(dive_brg_filtered_deg_ - currentTrackDeg());
        if (std::fabs(vec_err_now) < pregain_mpc_.roll_deadband_deg) {
            best.roll_deg = 0.0;
        }
        if (std::fabs(pitch_ref - pitch_deg_current_) < pregain_mpc_.pitch_deadband_deg) {
            best.pitch_deg = pitch_ref;
        }

        double max_roll_step  = pregain_mpc_.roll_slew_deg_s  * std::max(0.0, dt_real);
        double max_pitch_step = pregain_mpc_.pitch_slew_deg_s * std::max(0.0, dt_real);

        best.roll_deg  = clamp(best.roll_deg,
                               prev_roll_cmd_deg_ - max_roll_step,
                               prev_roll_cmd_deg_ + max_roll_step);

        best.pitch_deg = clamp(best.pitch_deg,
                               prev_pitch_cmd_deg_ - max_pitch_step,
                               prev_pitch_cmd_deg_ + max_pitch_step);

        const double a = clamp(pregain_mpc_.cmd_filter_alpha, 0.0, 1.0);
        best.roll_deg  = lpf(prev_roll_cmd_deg_,  best.roll_deg,  a);
        best.pitch_deg = lpf(prev_pitch_cmd_deg_, best.pitch_deg, a);

        best.roll_deg  = clamp(best.roll_deg, -roll_max, roll_max);
        best.pitch_deg = clamp(best.pitch_deg, pitch_lo, pitch_hi);

        prev_roll_cmd_deg_  = best.roll_deg;
        prev_pitch_cmd_deg_ = best.pitch_deg;

        ROS_INFO_THROTTLE(0.5,
            "[PRE-MPC] gs=%.1f vec_err=%.1f pitch_ref=%.1f pitch_cmd=%.1f pitch_meas=%.1f cost=%.1f",
            estimatedGroundSpeed(), vec_err_now, pitch_ref, best.pitch_deg, pitch_deg_current_, best_cost);

        return best;
    }

    Cmd2D computeMpcCmd(double dt_real, double dist_h_m, double brg_raw_deg)
    {
        (void)brg_raw_deg;

        double pitch_ref_raw = use_los_pitch_ref_ ? computeLosPitchRef(dist_h_m) : dive_pitch_deg_;
        if (!pitch_ref_initialized_) {
            pitch_ref_filtered_deg_ = pitch_ref_raw;
            pitch_ref_initialized_ = true;
        } else {
            pitch_ref_filtered_deg_ = lpf(pitch_ref_filtered_deg_, pitch_ref_raw, pitch_ref_filter_alpha_);
        }
        double pitch_ref = pitch_ref_filtered_deg_;

        double best_cost = std::numeric_limits<double>::infinity();
        Cmd2D best{0.0, pitch_ref};

        const double roll_max  = std::max(1.0, std::fabs(mpc_roll_cmd_max_deg_));
        const double roll_step = std::max(0.25, std::fabs(mpc_roll_grid_deg_));
        const double pitch_step = std::max(0.25, std::fabs(mpc_pitch_grid_deg_));
        const double pitch_down_min = std::max(0.0, std::min(mpc_pitch_cmd_min_down_deg_,
                                                            mpc_pitch_cmd_max_down_deg_));
        const double pitch_down_max = std::max(pitch_down_min,
                                               std::max(mpc_pitch_cmd_min_down_deg_,
                                                        mpc_pitch_cmd_max_down_deg_));

        const double roll_lo  = -roll_max;
        const double roll_hi  =  roll_max;
        const double pitch_lo = -pitch_down_max; // more negative
        const double pitch_hi = -pitch_down_min; // less negative

        for (double u_roll = roll_lo; u_roll <= roll_hi + 1e-9; u_roll += roll_step)
        {
            for (double u_pitch = pitch_lo; u_pitch <= pitch_hi + 1e-9; u_pitch += pitch_step)
            {
                double cost = simulateCost(u_roll, u_pitch, pitch_ref, dive_mpc_, true);

                if (cost < best_cost) {
                    best_cost = cost;
                    best.roll_deg  = u_roll;
                    best.pitch_deg = u_pitch;
                }
            }
        }

        // Deadband before slew: removes one-grid-cell oscillation near perfect alignment.
        double vec_err_now = wrap180(dive_brg_filtered_deg_ - currentTrackDeg());
        if (std::fabs(vec_err_now) < dive_mpc_.roll_deadband_deg) {
            best.roll_deg = 0.0;
        }
        if (std::fabs(pitch_ref - pitch_deg_current_) < dive_mpc_.pitch_deadband_deg) {
            best.pitch_deg = pitch_ref;
        }

        // Slew limits.
        double max_roll_step  = dive_mpc_.roll_slew_deg_s  * std::max(0.0, dt_real);
        double max_pitch_step = dive_mpc_.pitch_slew_deg_s * std::max(0.0, dt_real);

        best.roll_deg  = clamp(best.roll_deg,
                               prev_roll_cmd_deg_ - max_roll_step,
                               prev_roll_cmd_deg_ + max_roll_step);

        best.pitch_deg = clamp(best.pitch_deg,
                               prev_pitch_cmd_deg_ - max_pitch_step,
                               prev_pitch_cmd_deg_ + max_pitch_step);

        // Final command LPF. Important: use after slew, then clamp.
        const double a = clamp(dive_mpc_.cmd_filter_alpha, 0.0, 1.0);
        best.roll_deg  = lpf(prev_roll_cmd_deg_,  best.roll_deg,  a);
        best.pitch_deg = lpf(prev_pitch_cmd_deg_, best.pitch_deg, a);

        best.roll_deg  = clamp(best.roll_deg, roll_lo, roll_hi);
        best.pitch_deg = clamp(best.pitch_deg, pitch_lo, pitch_hi);

        double droll  = best.roll_deg  - prev_roll_cmd_deg_;
        double dpitch = best.pitch_deg - prev_pitch_cmd_deg_;
        double pen_smooth = dive_mpc_.r_droll*droll*droll + dive_mpc_.r_dpitch*dpitch*dpitch;
        double pen_ref    = dive_mpc_.r_pitch_ref*(best.pitch_deg - pitch_ref)*(best.pitch_deg - pitch_ref);

        prev_roll_cmd_deg_  = best.roll_deg;
        prev_pitch_cmd_deg_ = best.pitch_deg;

        double pit_err = best.pitch_deg - pitch_deg_current_;

        double vn_log=0.0, ve_log=0.0, vu_log=0.0;
        std::string vel_src;
        getVelocityNEU(vn_log, ve_log, vu_log, &vel_src);
        const double los_rate_now = currentLosRateDegS();
        double tca_now = 0.0;
        const double miss_now = currentProjectedMissM(&tca_now);
        ROS_INFO_THROTTLE(0.5,
            "[MPC-V2] vel=%s vn=%.1f ve=%.1f vu=%.1f track=%.1f brg_f=%.1f vecErr=%.1f LOSrate=%.2f miss=%.1fm@%.1fs rNE=[%.1f,%.1f] | pitchRef=%.1f cmd=%.1f meas=%.1f err=%.1f | dpen=%.2f rpen=%.2f cost=%.1f",
            vel_src.c_str(), vn_log, ve_log, vu_log, currentTrackDeg(), dive_brg_filtered_deg_, vec_err_now, los_rate_now,
            miss_now, tca_now, target_n_filtered_m_, target_e_filtered_m_,
            pitch_ref, best.pitch_deg, pitch_deg_current_, pit_err,
            pen_smooth, pen_ref, best_cost);

        return best;
    }

    // ==========================
    // Predictive cost simulation
    // ==========================
    double simulateCost(double u_roll, double u_pitch, double pitch_ref_current,
                        const MpcProfile& profile, bool use_los_pitch_prediction)
    {
        const double g = 9.80665;

        // IMPORTANT: use the filtered N/E vector components directly. Do not rebuild a
        // vector from "new distance + old filtered bearing".
        double n = target_n_filtered_m_;
        double e = target_e_filtered_m_;

        double vn0=0.0, ve0=0.0, vu0=0.0;
        getVelocityNEU(vn0, ve0, vu0, nullptr);
        double vh0 = std::hypot(vn0, ve0);
        if (vh0 < min_track_speed_mps_) {
            // Last-resort model only; normal flight should use VEL_LOCAL or GPS_DERIV.
            vh0 = estimatedGroundSpeed();
            const double psi = deg2rad(hdg_ready_ ? hdg_deg_ : dive_brg_filtered_deg_);
            vn0 = vh0 * std::cos(psi);
            ve0 = vh0 * std::sin(psi);
        }

        // Ground-track direction, not compass nose heading, is the state that determines
        // where the aircraft will actually pass.
        double course_sim = wrap360(rad2deg(std::atan2(ve0, vn0)));
        double roll_sim   = roll_deg_current_;
        double pitch_sim  = pitch_deg_current_;
        double alt_sim    = rel_alt_m_;
        double cost       = 0.0;

        // Estimate the current flight-path/pitch offset from measured vertical motion.
        // This captures AoA + wind/energy effects better than assuming gamma == pitch.
        const double speed3_0 = std::max(3.0, std::sqrt(vh0*vh0 + vu0*vu0));
        const double gamma0_deg = rad2deg(std::atan2(vu0, std::max(0.5, vh0)));
        const double flight_path_offset_deg = clamp(pitch_deg_current_ - gamma0_deg,
                                                     -flight_path_offset_limit_deg_,
                                                     +flight_path_offset_limit_deg_);

        // One-shot command-change and pitch-reference penalties.
        const double droll  = u_roll  - prev_roll_cmd_deg_;
        const double dpitch = u_pitch - prev_pitch_cmd_deg_;
        cost += profile.r_droll  * droll  * droll;
        cost += profile.r_dpitch * dpitch * dpitch;
        cost += profile.r_pitch_ref * (u_pitch - pitch_ref_current) * (u_pitch - pitch_ref_current);

        double terminal_vec_err = 0.0;
        double terminal_pitch_err = 0.0;
        double terminal_vn = vn0;
        double terminal_ve = ve0;

        const int horizon_steps = std::max(1, profile.N);
        const double model_dt = std::max(0.001, profile.dt);
        for (int k=0; k<horizon_steps; ++k)
        {
            // First-order attitude response model.
            roll_sim  += profile.model_kr * (u_roll  - roll_sim)  * model_dt;
            pitch_sim += profile.model_kp * (u_pitch - pitch_sim) * model_dt;

            // Coordinated-turn approximation rotates the GROUND-TRACK prediction. Initial
            // course comes from real Vn/Ve, so crosswind/sideslip bias is preserved instead
            // of forcing Course == Compass Heading.
            const double roll_for_turn = clamp(roll_sim, -60.0, 60.0);
            const double yaw_rate_deg_s = rad2deg(g * std::tan(deg2rad(roll_for_turn)) /
                                                  std::max(7.0, vh0));
            course_sim = wrap360(course_sim + yaw_rate_deg_s * model_dt);

            // Convert predicted pitch to flight-path angle using the measured present offset.
            const double gamma_deg = clamp(pitch_sim - flight_path_offset_deg, -80.0, 45.0);
            const double gamma = deg2rad(gamma_deg);
            const double vh = speed3_0 * std::max(0.12, std::cos(gamma));
            const double vu = speed3_0 * std::sin(gamma);
            const double cr = deg2rad(course_sim);
            const double vn = vh * std::cos(cr);
            const double ve = vh * std::sin(cr);

            // Relative target vector evolves from the real/predicted velocity vector.
            n -= vn * model_dt;
            e -= ve * model_dt;
            alt_sim += vu * model_dt;

            const double dist2 = std::max(0.25, n*n + e*e);
            const double dist_sim = std::sqrt(dist2);
            const double brg_sim = wrap360(rad2deg(std::atan2(e, n)));
            const double err_vec = wrap180(brg_sim - course_sim);

            // Signed lateral displacement relative to current ground-track.
            double cross_track = dist_sim * std::sin(deg2rad(err_vec));
            cross_track = clamp(cross_track, -80.0, 80.0);

            // LOS angular rate. Intercept/pass-through becomes stable when lambda_dot -> 0
            // while range is closing.
            const double los_rate_deg_s = clamp(rad2deg((e*vn - n*ve) / dist2), -45.0, 45.0);

            // Positive closing_speed means motion toward target in horizontal plane.
            const double closing_speed = (n*vn + e*ve) / std::max(0.5, dist_sim);
            const double bad_closing = std::max(0.0, -closing_speed);

            const double pitch_ref_pred = use_los_pitch_prediction
                                           ? computeLosPitchRefAt(alt_sim, dist_sim)
                                           : pitch_ref_current;
            const double err_pitch = pitch_ref_pred - pitch_sim;

            terminal_vec_err = err_vec;
            terminal_pitch_err = err_pitch;
            terminal_vn = vn;
            terminal_ve = ve;

            cost += profile.q_vec      * err_vec * err_vec
                  + profile.q_cross    * cross_track * cross_track
                  + profile.q_pitch    * err_pitch * err_pitch
                  + profile.q_los_rate * los_rate_deg_s * los_rate_deg_s
                  + profile.q_bad_closing * bad_closing * bad_closing
                  + profile.r_roll     * u_roll * u_roll
                  + profile.r_pitch    * u_pitch * u_pitch;

            // Strongly discourage predicted floor violation before recovery trigger.
            const double floor_limit = dive_floor_alt_m_ + dive_floor_margin_m_;
            if (alt_sim < floor_limit) {
                const double below = floor_limit - alt_sim;
                cost += profile.q_floor * below * below;
            }
        }

        // Terminal closest-approach miss. This is the key pass-through term: project the
        // terminal relative vector forward along the predicted velocity and penalize the
        // horizontal distance at closest approach, not merely nose-heading error.
        const double v2 = terminal_vn*terminal_vn + terminal_ve*terminal_ve;
        double t_ca = 0.0;
        if (v2 > 1.0) {
            t_ca = (n*terminal_vn + e*terminal_ve) / v2;
            t_ca = clamp(t_ca, 0.0, std::max(0.0, profile.terminal_lookahead_s));
        }
        const double miss_n = n - terminal_vn * t_ca;
        const double miss_e = e - terminal_ve * t_ca;
        const double miss_h = std::hypot(miss_n, miss_e);

        cost += profile.q_terminal * (terminal_vec_err * terminal_vec_err +
                                      terminal_pitch_err * terminal_pitch_err)
              + profile.q_terminal_miss * miss_h * miss_h;
        return cost;
    }

    // ==========================
    // DIVE logic
    // ==========================
    void handleDive()
    {
        if (!gps_ready_ || !pitch_ready_) {
            ROS_WARN_THROTTLE(1.0, "[DIVE] waiting gps/imu...");
            return;
        }

        std::string stale_reason;
        if (!criticalSensorsFresh(&stale_reason)) {
            ROS_ERROR("[DIVE] critical sensor stale (%s) -> RECOVER", stale_reason.c_str());
            enterRecover();
            return;
        }

        double brg_raw = bearing_deg(cur_lat_, cur_lon_, target_lat_, target_lon_);
        updateTargetVectorFilter();

        ros::Time now = ros::Time::now();
        double dt = (last_ctrl_time_.isZero() ? 0.0 : (now - last_ctrl_time_).toSec());
        if (dt > 0.20) dt = 0.20; // avoid one large command jump after scheduler hiccup
        last_ctrl_time_ = now;

        const double dist_h = std::hypot(target_n_filtered_m_, target_e_filtered_m_);

        Cmd2D cmd = computeMpcCmd(dt, dist_h, brg_raw);
        publishRC(cmd.roll_deg, cmd.pitch_deg, dive_throttle_);

        // Safety floor: stop dive by altitude. Time limit is disabled by default.
        const double elapsed_s = (ros::Time::now() - dive_start_).toSec();
        bool floor_hit = (rel_alt_m_ <= (dive_floor_alt_m_ + dive_floor_margin_m_));
        bool time_out  = enable_dive_time_limit_ && (elapsed_s >= max_dive_time_s_);

        const std::string time_limit_label = enable_dive_time_limit_ ? std::to_string(max_dive_time_s_) : std::string("OFF");

        double vn=0.0, ve=0.0, vu=0.0;
        std::string vel_src;
        getVelocityNEU(vn, ve, vu, &vel_src);
        double tca_now = 0.0;
        const double miss_now = currentProjectedMissM(&tca_now);
        ROS_INFO_THROTTLE(0.5,
            "[DIVE-V2] hdg=%.1f track=%.1f brg=%.1f brg_f=%.1f LOSrate=%.2f miss=%.1fm@%.1fs dist=%.1f alt=%.1f floor=%.1f t=%.1f/%s vel=%s[%.1f,%.1f,%.1f] roll=%.1f pitch=%.1f thr=%.2f",
            hdg_deg_, currentTrackDeg(), brg_raw, dive_brg_filtered_deg_, currentLosRateDegS(), miss_now, tca_now,
            dist_h, rel_alt_m_, dive_floor_alt_m_ + dive_floor_margin_m_, elapsed_s, time_limit_label.c_str(),
            vel_src.c_str(), vn, ve, vu, cmd.roll_deg, cmd.pitch_deg, dive_throttle_);

        if (floor_hit || time_out || abort_flag_) {
            std::string reason = floor_hit ? "FLOOR" : (time_out ? "TIME_LIMIT" : "ABORT");
            ROS_WARN("=== DIVE END (%s) === @ %s (gps=%s) rel_alt=%.1f elapsed=%.2fs",
                     reason.c_str(), nowStr().c_str(),
                     stampStr(last_gps_stamp_).c_str(), rel_alt_m_, elapsed_s);
            enterRecover();
        }
    }

    // ==========================
    // RECOVER logic
    // ==========================
    void handleRecover()
    {
        publishRC(0.0, recover_pitch_deg_, recover_throttle_);

        if ((ros::Time::now() - recover_start_).toSec() >= recover_time_s_) {
            stopRCOverride();
            setModeIfNeeded(auto_mode_);
            state_ = DONE;
            ROS_INFO("Switched -> %s. DONE.", auto_mode_.c_str());
        }
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "advanced_fbwa_dive_node_full_fbwa_mpc_nav");
    AdvancedDiveMPC node;
    node.run();
    return 0;
}
