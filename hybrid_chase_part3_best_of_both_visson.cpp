// file: hybrid_chase_part3_best_of_both.cpp
// Smart-lock + vision-assist revision of Part 3 Energy Backend.
// Keeps the proven FBWA attitude MPC, then adds:
// - geometric camera boresight lock on the REAL target
// - confidence/latency/ID-gated visual angular correction from /target_data
// - seamless GPS-only fallback; vision never commands RC or throttle directly
// - predictive closing-speed governor / early braking before formation capture
// - strict HOLD capture conditions (distance + closing speed + camera alignment)
// - dynamic-cap anti-windup, asymmetric throttle slew and slowly adaptive trim
// - speed/closing-aware pitch protection and camera-error roll-authority recovery
//
// Follow TARGET directly with MPC on FBWA:
// - Starts immediately in FBWA_MPC (no GUIDED/DO_REPOSITION staging)
// - RC override uses trajectory MPC. MPC can optimize roll/pitch/throttle together
// - Anti-chatter deadband on bearing error
// - Near-distance roll scaling (optional)
// - Roll soft scheduling (reduce roll authority gradually before reaching target)
//
// NEW:
// - LEAD PURSUIT (predict target position ahead by T seconds)
// - GPS COURSE option: use ground track (course over ground) instead of compass heading
//   for vec error + MPC model state (fixes "parallel chase" under crosswind / crab).
// - ADVANCED THROTTLE: target speed feedforward + closing-speed PI + distance schedule
//   + pitch compensation + overshoot protection + slew limiting.
// - FULL 3D MPC THROTTLE: optional grid-search MPC over roll + pitch + throttle,
//   with speed dynamics, closing-speed cost, speed safety costs and throttle slew penalties.
// - FBWA RC SCALING FIX:
//   MPC command limits are kept separate from FBWA full-stick attitude limits.
//   Example: if FBWA full-stick pitch is 55 deg and MPC asks 15 deg,
//   the RC stick becomes 15/55 instead of 15/25, preventing unintended 30+ deg pitch.
//
// Build: catkin build  (or catkin_make)
// Run : rosrun test_pkg hybrid_chase_part3_best_of_both _hunter_ns:=/hunter _target_ns:=/target

#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>

#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/OverrideRCIn.h>
#include <mavros_msgs/VFR_HUD.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <cmath>
#include <limits>
#include <string>
#include <algorithm>
#include <vector>
#include <sstream>
#include <cctype>
#include <cstdlib>

class HybridChasePart3
{
public:
    HybridChasePart3() : nh_("~")
    {
        // ==========================
        // Namespaces
        // ==========================
        nh_.param<std::string>("target_ns", target_ns_, std::string("/target"));
        nh_.param<std::string>("hunter_ns", hunter_ns_, std::string("/hunter"));

        // ==========================
        // Modes
        // ==========================
        nh_.param<std::string>("fbw_mode",    fbw_mode_,    std::string("FBWA"));
        nh_.param<std::string>("auto_mode",   auto_mode_,   std::string("AUTO"));

        // ==========================
        // Direct FBWA chase behavior
        // ==========================
        nh_.param("stop_dist_m",         stop_dist_m_,         3.0);   // if very close to TARGET, hold
        nh_.param("min_gps_age_s",       min_gps_age_s_,       1.0);
        nh_.param("chase_alt_offset_m",  chase_alt_offset_m_,  0.0);   // hunter above target

        // ==========================
        // FBWA (RC override)
        // ==========================
        nh_.param("loop_hz",          loop_hz_,          50.0);
        nh_.param("cruise_throttle",  cruise_throttle_,  0.70);

        // altitude -> pitch_ref
        nh_.param("k_alt_to_pitch",     k_alt_to_pitch_,     0.6);   // deg per meter
        nh_.param("pitch_up_max_deg",   pitch_up_max_deg_,   15.0);
        nh_.param("pitch_down_max_deg", pitch_down_max_deg_, 15.0);

        // ==========================
        // Throttle speed match
        // ==========================
        nh_.param("use_thr_match",         use_thr_match_,         true);
        nh_.param("thr_base",              thr_base_,              0.70);
        nh_.param("thr_k_speed",           thr_k_speed_,           0.03);  // thr += k*(t_speed - h_speed)
        nh_.param("thr_min",               thr_min_,               0.45);
        nh_.param("thr_max",               thr_max_,               0.95);
        nh_.param("thr_slew_per_s",        thr_slew_per_s_,        0.60);  // max throttle change per second

        // ==========================
        // Advanced throttle controller
        // ==========================
        nh_.param("use_thr_advanced",          use_thr_advanced_,          true);
        nh_.param("use_thr_target_speed_ff",   use_thr_target_speed_ff_,   true);
        nh_.param("thr_speed_filter_alpha",    thr_speed_filter_alpha_,    0.20);

        // Feedforward: map target speed to approximate throttle.
        nh_.param("thr_ff_speed_min_mps",      thr_ff_speed_min_mps_,      10.0);
        nh_.param("thr_ff_speed_max_mps",      thr_ff_speed_max_mps_,      28.0);
        nh_.param("thr_ff_min",                thr_ff_min_,                0.52);
        nh_.param("thr_ff_max",                thr_ff_max_,                0.88);

        // Distance -> desired closing speed schedule.
        nh_.param("thr_dist_far_m",            thr_dist_far_m_,            140.0);
        nh_.param("thr_dist_near_m",           thr_dist_near_m_,           25.0);
        nh_.param("thr_des_closing_far_mps",   thr_des_closing_far_mps_,   8.0);
        nh_.param("thr_des_closing_near_mps",  thr_des_closing_near_mps_,  0.8);
        nh_.param("thr_des_closing_min_mps",   thr_des_closing_min_mps_,   0.0);
        nh_.param("thr_des_closing_max_mps",   thr_des_closing_max_mps_,   10.0);

        // PI correction on closing-speed error.
        nh_.param("thr_k_closing_p",           thr_k_closing_p_,           0.045);
        nh_.param("thr_k_closing_i",           thr_k_closing_i_,           0.010);
        nh_.param("thr_integrator_max",        thr_integrator_max_,        0.15);

        // Extra throttle when climbing.
        nh_.param("thr_k_pitch",               thr_k_pitch_,               0.006);
        nh_.param("thr_pitch_deadband_deg",    thr_pitch_deadband_deg_,    2.0);
        nh_.param("thr_pitch_comp_max",        thr_pitch_comp_max_,        0.12);

        // Overshoot / close-range protection.
        nh_.param("thr_close_dist_m",          thr_close_dist_m_,          35.0);
        nh_.param("thr_close_max",             thr_close_max_,             0.68);
        nh_.param("thr_very_close_dist_m",     thr_very_close_dist_m_,     18.0);
        nh_.param("thr_very_close_max",        thr_very_close_max_,        0.58);
        nh_.param("thr_overshoot_margin_mps",  thr_overshoot_margin_mps_,  1.2);
        nh_.param("thr_overshoot_k",           thr_overshoot_k_,           0.055);
        nh_.param("thr_overshoot_penalty_max", thr_overshoot_penalty_max_, 0.18);

        // Safety fallback if target speed estimate is bad.
        nh_.param("thr_invalid_speed_fallback", thr_invalid_speed_fallback_, cruise_throttle_);

        // ==========================
        // Energy / formation throttle (Part 3 Energy Backend)
        // ==========================
        nh_.param("energy_throttle_enabled",       energy_throttle_enabled_,       true);
        nh_.param("formation_dist_min_m",          formation_dist_min_m_,          40.0);
        nh_.param("formation_dist_ref_m",          formation_dist_ref_m_,          45.0);
        nh_.param("formation_dist_max_m",          formation_dist_max_m_,          50.0);
        nh_.param("formation_far_dist_m",          formation_far_dist_m_,          120.0);
        nh_.param("formation_close_retreat_mps",   formation_close_retreat_mps_,   2.0);
        nh_.param("formation_far_closing_mps",     formation_far_closing_mps_,     5.0);
        nh_.param("formation_max_closing_mps",     formation_max_closing_mps_,     6.0);

        // Capture/hold mode: once the hunter reaches the moving follow point, stop
        // treating it like a waypoint.  Instead match the target velocity and use a
        // bounded position-error velocity correction.  This removes the orbit/arc
        // behaviour that appears when a fast fixed-wing repeatedly crosses a nearby
        // follow point.
        nh_.param("formation_hold_enabled",          formation_hold_enabled_,          true);
        nh_.param("formation_hold_enter_dist_m",     formation_hold_enter_dist_m_,     12.0);
        nh_.param("formation_hold_exit_dist_m",      formation_hold_exit_dist_m_,      22.0);
        nh_.param("formation_hold_sep_margin_m",     formation_hold_sep_margin_m_,     8.0);
        nh_.param("formation_hold_min_target_mps",   formation_hold_min_target_mps_,   3.0);
        nh_.param("formation_hold_k_long_s",         formation_hold_k_long_s_,         0.10);
        nh_.param("formation_hold_k_lat_s",          formation_hold_k_lat_s_,          0.16);
        nh_.param("formation_hold_corr_vel_max_mps", formation_hold_corr_vel_max_mps_, 1.8);
        nh_.param("formation_hold_long_vel_max_mps", formation_hold_long_vel_max_mps_, 1.5);
        nh_.param("formation_hold_turn_ff_gain",      formation_hold_turn_ff_gain_,      0.30);
        nh_.param("formation_hold_turn_ff_max_mps",   formation_hold_turn_ff_max_mps_,   2.0);
        nh_.param("formation_hold_roll_max_deg",     formation_hold_roll_max_deg_,     24.0);
        nh_.param("formation_hold_roll_turn_max_deg",formation_hold_roll_turn_max_deg_,45.0);
        nh_.param("formation_hold_align_full_deg",   formation_hold_align_full_deg_,   35.0);
        nh_.param("formation_hold_align_zero_deg",   formation_hold_align_zero_deg_,   100.0);
        nh_.param("formation_ref_slew_mps",          formation_ref_slew_mps_,          1.0);
        nh_.param("formation_hold_enter_closing_max_mps", formation_hold_enter_closing_max_mps_, 0.8);
        nh_.param("formation_hold_exit_closing_max_mps",  formation_hold_exit_closing_max_mps_,  3.0);
        nh_.param("formation_hold_enter_camera_err_deg",  formation_hold_enter_camera_err_deg_,  25.0);
        nh_.param("formation_hold_exit_camera_err_deg",   formation_hold_exit_camera_err_deg_,   55.0);
        nh_.param("formation_hold_sep_exit_margin_m",     formation_hold_sep_exit_margin_m_,     4.0);
        nh_.param("formation_hold_lookahead_time_s",      formation_hold_lookahead_time_s_,      1.0);
        nh_.param("formation_hold_lookahead_min_m",       formation_hold_lookahead_min_m_,       12.0);
        nh_.param("formation_hold_lookahead_max_m",       formation_hold_lookahead_max_m_,       30.0);

        // Predictive capture governor.  The allowed closing speed falls with the
        // square-root of the remaining distance, so braking starts before overshoot.
        nh_.param("formation_brake_decel_mps2",       formation_brake_decel_mps2_,       0.80);
        nh_.param("formation_brake_reaction_s",       formation_brake_reaction_s_,       0.75);
        nh_.param("formation_brake_buffer_m",         formation_brake_buffer_m_,         3.0);
        nh_.param("formation_speed_deadband_m",       formation_speed_deadband_m_,       1.5);
        nh_.param("formation_capture_closing_cap_mps",formation_capture_closing_cap_mps_,1.2);

        // Throttle calibration from the current airframe: ~0.524..0.530 is the
        // efficient level-flight region, ~0.50 gives a small descent and 0.60 is
        // already very aggressive.  These are soft scheduling values; thr_min/max
        // remain the absolute user-configurable limits.
        nh_.param("energy_use_trim_ff",              energy_use_trim_ff_,              true);
        nh_.param("energy_thr_trim",                 energy_thr_trim_,                 0.526);
        // 0.526 was measured around the useful 19 m/s region on this aircraft.
        // Keeping the trim point near the real operating speed prevents feed-forward
        // from living permanently on the normal throttle cap.
        nh_.param("energy_trim_speed_mps",           energy_trim_speed_mps_,           19.0);
        nh_.param("energy_thr_speed_ff_gain",        energy_thr_speed_ff_gain_,        0.0030);
        nh_.param("energy_thr_normal_cap",           energy_thr_normal_cap_,           0.545);
        nh_.param("energy_thr_turn_cap",             energy_thr_turn_cap_,             0.558);
        nh_.param("energy_thr_far_cap",              energy_thr_far_cap_,              0.575);
        nh_.param("energy_thr_stall_cap",            energy_thr_stall_cap_,            0.590);
        nh_.param("energy_turn_comp_hard_max",       energy_turn_comp_hard_max_,       0.040);
        nh_.param("energy_thr_slew_per_s",           energy_thr_slew_per_s_,           0.12);
        nh_.param("energy_stall_slew_per_s",         energy_stall_slew_per_s_,         0.30);
        nh_.param("energy_thr_slew_up_per_s",        energy_thr_slew_up_per_s_,        0.10);
        nh_.param("energy_thr_slew_down_per_s",      energy_thr_slew_down_per_s_,      0.35);
        nh_.param("energy_antiwindup_backcalc_gain", energy_antiwindup_backcalc_gain_, 2.0);

        // Slow online trim adaptation is deliberately restricted to calm, aligned
        // flight. It learns battery/weight changes without chasing every maneuver.
        nh_.param("energy_adaptive_trim_enabled",      energy_adaptive_trim_enabled_,      true);
        nh_.param("energy_adaptive_trim_gain",         energy_adaptive_trim_gain_,         0.0008);
        nh_.param("energy_adaptive_trim_rate_max_per_s",energy_adaptive_trim_rate_max_per_s_,0.0020);
        nh_.param("energy_adaptive_trim_min",          energy_adaptive_trim_min_,          0.480);
        nh_.param("energy_adaptive_trim_max",          energy_adaptive_trim_max_,          0.560);
        nh_.param("energy_adaptive_trim_bank_max_deg", energy_adaptive_trim_bank_max_deg_, 12.0);
        nh_.param("energy_adaptive_trim_pitch_max_deg",energy_adaptive_trim_pitch_max_deg_,5.0);
        nh_.param("energy_adaptive_trim_closing_max_mps",energy_adaptive_trim_closing_max_mps_,1.0);

        nh_.param("dynamic_follow_enabled",        dynamic_follow_enabled_,        true);
        nh_.param("dynamic_follow_bank_start_deg", dynamic_follow_bank_start_deg_, 15.0);
        nh_.param("dynamic_follow_bank_full_deg",  dynamic_follow_bank_full_deg_,  45.0);
        nh_.param("dynamic_follow_turn_full_dps",  dynamic_follow_turn_full_dps_,  22.0);
        nh_.param("dynamic_follow_extra_m",        dynamic_follow_extra_m_,        4.0);

        nh_.param("thr_use_airspeed",              thr_use_airspeed_,              true);
        nh_.param("thr_airspeed_timeout_s",        thr_airspeed_timeout_s_,        0.8);
        nh_.param("thr_k_airspeed_p",              thr_k_airspeed_p_,              0.022);
        nh_.param("thr_k_airspeed_i",              thr_k_airspeed_i_,              0.004);
        nh_.param("thr_airspeed_i_max",            thr_airspeed_i_max_,            0.10);
        nh_.param("thr_airspeed_closing_gain",     thr_airspeed_closing_gain_,     0.45);
        nh_.param("thr_airspeed_closing_add_max_mps",thr_airspeed_closing_add_max_mps_,1.5);
        nh_.param("thr_airspeed_retreat_sub_max_mps",thr_airspeed_retreat_sub_max_mps_,1.0);
        nh_.param("energy_use_wind_estimate",      energy_use_wind_estimate_,      true);
        nh_.param("energy_max_wind_estimate_mps",  energy_max_wind_estimate_mps_,  18.0);

        nh_.param("stall_speed_level_mps",         stall_speed_level_mps_,         12.0);
        nh_.param("stall_speed_margin",            stall_speed_margin_,            1.22);
        nh_.param("stall_warn_margin_mps",         stall_warn_margin_mps_,         2.0);
        nh_.param("stall_thr_boost_k",             stall_thr_boost_k_,             0.060);
        nh_.param("stall_thr_boost_max",           stall_thr_boost_max_,           0.24);
        nh_.param("stall_thr_floor",               stall_thr_floor_,               0.72);
        nh_.param("stall_roll_min_scale",          stall_roll_min_scale_,          0.55);
        nh_.param("stall_pitch_up_min_scale",      stall_pitch_up_min_scale_,      0.35);

        nh_.param("thr_turn_comp_gain",            thr_turn_comp_gain_,            0.060);
        nh_.param("thr_turn_comp_max",             thr_turn_comp_max_,             0.040);
        nh_.param("thr_alt_energy_gain",           thr_alt_energy_gain_,           0.004);
        nh_.param("thr_alt_energy_max",            thr_alt_energy_max_,            0.10);
        nh_.param("maneuver_roll_restore_gain",    maneuver_roll_restore_gain_,    0.75);

        // Total-energy coordination: when already too fast or closing too quickly,
        // prevent a strong dive command from converting altitude into still more speed.
        nh_.param("energy_pitch_protect_enabled",       energy_pitch_protect_enabled_,       true);
        nh_.param("energy_pitch_overspeed_start_mps",   energy_pitch_overspeed_start_mps_,   0.6);
        nh_.param("energy_pitch_overspeed_full_mps",    energy_pitch_overspeed_full_mps_,    2.5);
        nh_.param("energy_pitch_closing_start_mps",     energy_pitch_closing_start_mps_,     0.8);
        nh_.param("energy_pitch_closing_full_mps",      energy_pitch_closing_full_mps_,      3.5);
        nh_.param("energy_pitch_down_min_scale",        energy_pitch_down_min_scale_,        0.20);

        // ==========================
        // Geometric camera lock (fixed forward camera)
        // ==========================
        nh_.param("camera_lock_enabled",              camera_lock_enabled_,              true);
        nh_.param("camera_yaw_offset_deg",            camera_yaw_offset_deg_,            0.0);
        nh_.param("camera_center_deadband_deg",        camera_center_deadband_deg_,        3.0);
        nh_.param("camera_lock_near_dist_m",          camera_lock_near_dist_m_,          80.0);
        nh_.param("camera_lock_far_dist_m",           camera_lock_far_dist_m_,           180.0);
        nh_.param("camera_lock_min_blend",            camera_lock_min_blend_,            0.12);
        nh_.param("camera_lock_near_blend",           camera_lock_near_blend_,           0.58);
        nh_.param("camera_lock_hold_blend",           camera_lock_hold_blend_,           0.72);
        nh_.param("camera_soft_fov_half_deg",         camera_soft_fov_half_deg_,         30.0);
        nh_.param("camera_recover_enter_deg",         camera_recover_enter_deg_,         48.0);
        nh_.param("camera_recover_exit_deg",          camera_recover_exit_deg_,          22.0);
        nh_.param("camera_roll_restore_start_deg",    camera_roll_restore_start_deg_,    22.0);
        nh_.param("camera_roll_restore_full_deg",     camera_roll_restore_full_deg_,     65.0);
        nh_.param("mpc_q_camera",                     mpc_q_camera_,                     4.0);
        nh_.param("mpc_q_camera_fov",                 mpc_q_camera_fov_,                 16.0);

        // ==========================
        // Vision-assisted camera guidance
        // ==========================
        // The vision node keeps its existing std_msgs/String JSON interface.
        // This backend consumes only measurements; it never asks vision to
        // command roll, pitch, throttle or PWM directly.
        nh_.param("vision_assist_enabled",             vision_assist_enabled_,             true);
        nh_.param("vision_shadow_mode",                vision_shadow_mode_,                false);
        nh_.param<std::string>("vision_topic",         vision_topic_,                      std::string("/target_data"));
        nh_.param("vision_require_target_id",          vision_require_target_id_,          true);
        nh_.param("vision_acquire_frames",             vision_acquire_frames_,             3);
        nh_.param("vision_min_confidence",             vision_min_confidence_,             0.40);
        nh_.param("vision_full_confidence",            vision_full_confidence_,            0.75);
        nh_.param("vision_timeout_s",                  vision_timeout_s_,                  0.30);
        nh_.param("vision_full_quality_age_s",         vision_full_quality_age_s_,         0.08);
        nh_.param("vision_max_frame_age_ms",           vision_max_frame_age_ms_,           220.0);
        nh_.param("vision_image_width_px",             vision_image_width_px_,             1280.0);
        nh_.param("vision_image_height_px",            vision_image_height_px_,            720.0);
        nh_.param("vision_center_x_px",                vision_center_x_px_,                -1.0);
        nh_.param("vision_center_y_px",                vision_center_y_px_,                -1.0);
        nh_.param("vision_hfov_deg",                   vision_hfov_deg_,                   60.0);
        nh_.param("vision_vfov_deg",                   vision_vfov_deg_,                   36.0);
        nh_.param("vision_error_x_sign",               vision_error_x_sign_,               1.0);
        nh_.param("vision_error_y_sign",               vision_error_y_sign_,              -1.0);
        nh_.param("vision_error_filter_alpha",         vision_error_filter_alpha_,         0.35);
        nh_.param("vision_rate_filter_alpha",          vision_rate_filter_alpha_,          0.25);
        nh_.param("vision_source_fps",                 vision_source_fps_,                 30.0);
        nh_.param("vision_rate_max_norm_s",            vision_rate_max_norm_s_,            3.0);
        nh_.param("vision_prediction_max_s",           vision_prediction_max_s_,           0.15);
        nh_.param("vision_center_deadband_x_norm",     vision_center_deadband_x_norm_,     0.06);
        nh_.param("vision_center_deadband_y_norm",     vision_center_deadband_y_norm_,     0.08);
        nh_.param("vision_yellow_half_width_norm",     vision_yellow_half_width_norm_,     0.50);
        nh_.param("vision_yellow_half_height_norm",    vision_yellow_half_height_norm_,    0.80);
        nh_.param("vision_recover_enter_norm",         vision_recover_enter_norm_,         0.52);
        nh_.param("vision_recover_exit_norm",          vision_recover_exit_norm_,          0.38);
        nh_.param("vision_normal_blend_max",           vision_normal_blend_max_,           0.45);
        nh_.param("vision_recover_blend_max",          vision_recover_blend_max_,          0.75);
        nh_.param("vision_blend_rise_per_s",           vision_blend_rise_per_s_,           2.0);
        nh_.param("vision_blend_fall_per_s",           vision_blend_fall_per_s_,           6.0);
        nh_.param("vision_innovation_soft_deg",        vision_innovation_soft_deg_,        12.0);
        nh_.param("vision_innovation_max_deg",         vision_innovation_max_deg_,         45.0);
        nh_.param("vision_correction_max_deg",         vision_correction_max_deg_,         18.0);
        nh_.param("vision_mpc_correction_scale",       vision_mpc_correction_scale_,       0.80);
        nh_.param("vision_pitch_enabled",              vision_pitch_enabled_,              false);
        nh_.param("vision_pitch_gain",                 vision_pitch_gain_,                 0.55);
        nh_.param("vision_pitch_max_deg",              vision_pitch_max_deg_,              3.0);
        nh_.param("vision_pitch_bank_fade_start_deg",  vision_pitch_bank_fade_start_deg_,  18.0);
        nh_.param("vision_pitch_bank_fade_full_deg",   vision_pitch_bank_fade_full_deg_,   35.0);

        vision_acquire_frames_ = std::max(1, vision_acquire_frames_);
        vision_image_width_px_ = std::max(2.0, vision_image_width_px_);
        vision_image_height_px_ = std::max(2.0, vision_image_height_px_);
        vision_source_fps_ = std::max(1.0, vision_source_fps_);

        // ==========================
        // Anti-chatter
        // ==========================
        nh_.param("vec_deadband_deg", vec_deadband_deg_, 3.0);         // if |vec_err| < deadband => freeze brg_ref to hdg/course
        nh_.param("near_roll_scale_m", near_roll_scale_m_, 25.0);      // below this distance reduce roll authority (optional)
        nh_.param("near_roll_scale",   near_roll_scale_,   0.45);      // 0..1

        // ==========================
        // Roll soft scheduling
        // ==========================
        nh_.param("use_roll_soft_schedule", use_roll_soft_schedule_, true);
        nh_.param("roll_soft_start_m",      roll_soft_start_m_,      80.0); // start reducing roll here
        nh_.param("roll_soft_end_m",        roll_soft_end_m_,        20.0); // reach min scale here
        nh_.param("roll_soft_min_scale",    roll_soft_min_scale_,    0.30); // min roll scale near target

        // ==========================
        // NEW: Lead pursuit (predict target)
        // ==========================
        nh_.param("use_lead_pursuit",   use_lead_pursuit_,   true);
        nh_.param("lead_time_gain",     lead_time_gain_,     0.8);   // scales time with dist/speed
        nh_.param("lead_time_min_s",    lead_time_min_s_,    0.4);
        nh_.param("lead_time_max_s",    lead_time_max_s_,    4.0);
        nh_.param("lead_vmin_mps",      lead_vmin_mps_,      8.0);   // avoid huge T when hunter speed low/unknown
        nh_.param("lead_vt_min_mps",    lead_vt_min_mps_,    0.8);   // if target speed < this -> fallback to direct
        nh_.param("lead_vel_alpha",     lead_vel_alpha_,     0.20);  // LPF for target velocity

        // ==========================
        // Professional target prediction
        // ==========================
        nh_.param("use_target_prediction",          use_target_prediction_,          true);
        nh_.param<std::string>("pred_model",        pred_model_,                     std::string("AUTO")); // AUTO, CV, CA, CT
        nh_.param("pred_vel_alpha",                 pred_vel_alpha_,                 0.25);
        nh_.param("pred_acc_alpha",                 pred_acc_alpha_,                 0.12);
        nh_.param("pred_turn_alpha",                pred_turn_alpha_,                0.20);
        nh_.param("pred_use_accel",                 pred_use_accel_,                 true);
        nh_.param("pred_use_turn",                  pred_use_turn_,                  true);
        nh_.param("pred_max_acc_mps2",              pred_max_acc_mps2_,              5.0);
        nh_.param("pred_max_turn_rate_deg_s",       pred_max_turn_rate_deg_s_,       45.0);
        nh_.param("pred_turn_rate_threshold_deg_s", pred_turn_rate_threshold_deg_s_, 5.0);
        nh_.param("pred_acc_threshold_mps2",        pred_acc_threshold_mps2_,        1.2);
        nh_.param("pred_min_speed_for_turn_mps",    pred_min_speed_for_turn_mps_,    6.0);
        nh_.param("pred_min_confidence",            pred_min_confidence_,            0.35);
        nh_.param("pred_follow_point",              pred_follow_point_,              true);
        nh_.param("pred_follow_dist_m",             pred_follow_dist_m_,             40.0);
        nh_.param("pred_use_alt_velocity",          pred_use_alt_velocity_,          true);
        nh_.param("pred_max_alt_rate_mps",          pred_max_alt_rate_mps_,          8.0);
        nh_.param("pred_use_target_attitude",       pred_use_target_attitude_,       true);
        nh_.param("pred_attitude_timeout_s",        pred_attitude_timeout_s_,        0.6);
        nh_.param("pred_bank_turn_blend",           pred_bank_turn_blend_,           0.70);
        nh_.param("pred_pitch_climb_blend",         pred_pitch_climb_blend_,         0.65);
        nh_.param("pred_attitude_alpha",             pred_attitude_alpha_,             0.30);
        nh_.param("target_imu_roll_sign",           target_imu_roll_sign_,           1.0);
        nh_.param("target_imu_pitch_sign",          target_imu_pitch_sign_,          -1.0);

        // ==========================
        // NEW: Use GPS course (ground track) instead of compass heading
        // ==========================
        nh_.param("use_gps_course",         use_gps_course_,         true);
        nh_.param("course_min_speed_mps",   course_min_speed_mps_,   2.0);   // if hunter speed < this, fallback to compass heading

        // ==========================
        // RC mapping
        // ==========================
        nh_.param("rc_ch_roll",             rc_ch_roll_,             1);
        nh_.param("rc_ch_pitch",            rc_ch_pitch_,            2);
        nh_.param("rc_ch_throttle",         rc_ch_throttle_,         3);
        nh_.param("rc_ch_yaw",              rc_ch_yaw_,              4);

        nh_.param("rc_roll_min_pwm",        rc_roll_min_pwm_,        1100);
        nh_.param("rc_roll_trim_pwm",       rc_roll_trim_pwm_,       1500);
        nh_.param("rc_roll_max_pwm",        rc_roll_max_pwm_,        1900);
        nh_.param("rc_pitch_min_pwm",       rc_pitch_min_pwm_,       1100);
        nh_.param("rc_pitch_trim_pwm",      rc_pitch_trim_pwm_,      1500);
        nh_.param("rc_pitch_max_pwm",       rc_pitch_max_pwm_,       1900);
        nh_.param("rc_roll_reversed",       rc_roll_reversed_,       false);
        nh_.param("rc_pitch_reversed",      rc_pitch_reversed_,      false);
        nh_.param("rc_stick_deadzone",      rc_stick_deadzone_,      0.0);
        nh_.param("thr_min_pwm",            thr_min_pwm_,            1100);
        nh_.param("thr_max_pwm",            thr_max_pwm_,            1900);

        // Legacy command-limit parameters kept for compatibility/logging.
        // IMPORTANT: RC stick scaling is handled by fbwa_*_full_stick_deg below.
        nh_.param("lim_roll_max_deg",       lim_roll_max_deg_,       45.0);
        nh_.param("lim_pitch_up_deg",       lim_pitch_up_deg_,       25.0);
        nh_.param("lim_pitch_down_deg",     lim_pitch_down_deg_,     25.0);

        // FBWA attitude scaling.
        // These values should match the attitude reached by ArduPlane FBWA at full stick.
        // If your sim/vehicle reaches about 55 deg at full pitch stick, keep these at 55.
        nh_.param("fbwa_roll_full_stick_deg",       fbwa_roll_full_stick_deg_,       55.0);
        nh_.param("fbwa_pitch_up_full_stick_deg",   fbwa_pitch_up_full_stick_deg_,   55.0);
        nh_.param("fbwa_pitch_down_full_stick_deg", fbwa_pitch_down_full_stick_deg_, 55.0);

        fbwa_roll_full_stick_deg_       = std::max(1.0, std::fabs(fbwa_roll_full_stick_deg_));
        fbwa_pitch_up_full_stick_deg_   = std::max(1.0, std::fabs(fbwa_pitch_up_full_stick_deg_));
        fbwa_pitch_down_full_stick_deg_ = std::max(1.0, std::fabs(fbwa_pitch_down_full_stick_deg_));

        nh_.param("invert_pitch_sign",      invert_pitch_sign_,      false);
        nh_.param("imu_pitch_sign",         imu_pitch_sign_,         -1.0);

        // ==========================
        // MPC params
        // ==========================
        nh_.param("use_vec_filter",       use_vec_filter_,       true);
        nh_.param("vec_filter_alpha",     vec_filter_alpha_,     0.10);

        nh_.param("mpc_N",                mpc_N_,                20);
        nh_.param("mpc_dt",               mpc_dt_,               0.10);

        nh_.param("mpc_q_vec",            mpc_q_vec_,            6.0);
        nh_.param("mpc_q_pitch",          mpc_q_pitch_,          4.0);

        nh_.param("mpc_r_roll",           mpc_r_roll_,           0.05);
        nh_.param("mpc_r_pitch",          mpc_r_pitch_,          0.08);

        nh_.param("mpc_r_droll",          mpc_r_droll_,          0.80);
        nh_.param("mpc_r_dpitch",         mpc_r_dpitch_,         1.20);

        nh_.param("mpc_r_pitch_ref",      mpc_r_pitch_ref_,      0.80);

        nh_.param("mpc_model_kh",         mpc_model_kh_,         0.06);
        nh_.param("mpc_model_kp",         mpc_model_kp_,         1.8);

        nh_.param("mpc_roll_cmd_max_deg", mpc_roll_cmd_max_deg_, 45.0);
        nh_.param("mpc_roll_grid_deg",    mpc_roll_grid_deg_,    2.5);

        nh_.param("mpc_pitch_grid_deg",   mpc_pitch_grid_deg_,   1.0);

        nh_.param("roll_slew_deg_s",      roll_slew_deg_s_,      80.0);
        nh_.param("pitch_slew_deg_s",     pitch_slew_deg_s_,     60.0);

        // ==========================
        // Professional trajectory MPC options
        // ==========================
        nh_.param("mpc_use_target_trajectory", mpc_use_target_trajectory_, true);
        nh_.param("mpc_use_throttle",          mpc_use_throttle_,          false); // Part 3: old fast attitude MPC + separate energy throttle

        nh_.param("mpc_q_los",          mpc_q_los_,          mpc_q_vec_);
        nh_.param("mpc_q_track_pos",    mpc_q_track_pos_,    0.035);
        nh_.param("mpc_q_alt_traj",     mpc_q_alt_traj_,     2.0);
        nh_.param("mpc_q_closing",      mpc_q_closing_,      0.35);
        nh_.param("mpc_q_terminal_pos", mpc_q_terminal_pos_, 0.12);
        nh_.param("mpc_q_terminal_los", mpc_q_terminal_los_, 8.0);

        nh_.param("mpc_min_safe_speed_mps", mpc_min_safe_speed_mps_, 12.0);
        nh_.param("mpc_cruise_speed_mps",   mpc_cruise_speed_mps_,   18.0);
        nh_.param("mpc_max_safe_speed_mps", mpc_max_safe_speed_mps_, 30.0);
        nh_.param("mpc_turn_model_scale",   mpc_turn_model_scale_,   1.0);
        nh_.param("mpc_alt_rate_scale",     mpc_alt_rate_scale_,     0.55);

        // ==========================
        // Full throttle-in-MPC options
        // ==========================
        nh_.param("mpc_thr_grid",             mpc_thr_grid_,             0.05);
        nh_.param("mpc_thr_grid_adaptive",    mpc_thr_grid_adaptive_,    true);
        nh_.param("mpc_thr_local_span",       mpc_thr_local_span_,       0.22);
        nh_.param("mpc_thr_trim",             mpc_thr_trim_,             cruise_throttle_);
        nh_.param("mpc_q_speed",              mpc_q_speed_,              0.65);
        nh_.param("mpc_q_speed_terminal",     mpc_q_speed_terminal_,     1.25);
        nh_.param("mpc_q_speed_safety",       mpc_q_speed_safety_,       18.0);
        nh_.param("mpc_q_overshoot",          mpc_q_overshoot_,          5.0);
        nh_.param("mpc_q_thr_ref",            mpc_q_thr_ref_,            0.20);
        nh_.param("mpc_r_thr",                mpc_r_thr_,                0.12);
        nh_.param("mpc_r_dthr",               mpc_r_dthr_,               2.00);
        nh_.param("mpc_model_kv_thr",         mpc_model_kv_thr_,         7.0);
        nh_.param("mpc_model_kv_drag",        mpc_model_kv_drag_,        0.16);
        nh_.param("mpc_model_kv_pitch",       mpc_model_kv_pitch_,       4.0);
        nh_.param("mpc_speed_ref_mode",       mpc_speed_ref_mode_,       std::string("CLOSING")); // CLOSING or TARGET
        nh_.param("mpc_speed_ref_margin_mps", mpc_speed_ref_margin_mps_, 1.5);
        nh_.param("mpc_thr_debug",            mpc_thr_debug_,            true);

        // Reject an impossible feed-forward calibration (for example the old GUI
        // value 9 m/s while level-flight stall-safe speed is already ~14.6 m/s).
        // This keeps an older GUI from silently forcing the new backend onto its cap.
        const double min_physical_trim_speed = stall_speed_level_mps_ *
                                               std::max(1.0, stall_speed_margin_);
        if (energy_trim_speed_mps_ <= min_physical_trim_speed) {
            const double corrected = std::max(mpc_cruise_speed_mps_, min_physical_trim_speed + 1.0);
            ROS_WARN("energy_trim_speed_mps=%.1f is below stall-safe %.1f; corrected to %.1f m/s",
                     energy_trim_speed_mps_, min_physical_trim_speed, corrected);
            energy_trim_speed_mps_ = corrected;
        }

        // ==========================
        // ROS I/O (hunter)
        // ==========================
        state_sub_ = nh_.subscribe(hunter_ns_ + "/mavros/state", 10, &HybridChasePart3::stateCb, this);

        h_gps_sub_  = nh_.subscribe(hunter_ns_ + "/mavros/global_position/global", 10, &HybridChasePart3::hunterGpsCb, this);
        h_rel_sub_  = nh_.subscribe(hunter_ns_ + "/mavros/global_position/rel_alt", 10, &HybridChasePart3::hunterRelCb, this);
        h_hdg_sub_  = nh_.subscribe(hunter_ns_ + "/mavros/global_position/compass_hdg", 10, &HybridChasePart3::hunterHdgCb, this);
        h_imu_sub_  = nh_.subscribe(hunter_ns_ + "/mavros/imu/data", 20, &HybridChasePart3::hunterImuCb, this);
        h_vfr_sub_  = nh_.subscribe(hunter_ns_ + "/mavros/vfr_hud", 20, &HybridChasePart3::hunterVfrCb, this);

        // ==========================
        // ROS I/O (target)
        // ==========================
        t_gps_sub_  = nh_.subscribe(target_ns_ + "/mavros/global_position/global", 10, &HybridChasePart3::targetGpsCb, this);
        t_rel_sub_  = nh_.subscribe(target_ns_ + "/mavros/global_position/rel_alt", 10, &HybridChasePart3::targetRelCb, this);
        t_imu_sub_  = nh_.subscribe(target_ns_ + "/mavros/imu/data", 30, &HybridChasePart3::targetImuCb, this);
        t_vfr_sub_  = nh_.subscribe(target_ns_ + "/mavros/vfr_hud", 20, &HybridChasePart3::targetVfrCb, this);

        // Queue size 1 is intentional: the detector may process every frame,
        // but flight control must always consume the newest available result.
        vision_sub_ = nh_.subscribe(vision_topic_, 1, &HybridChasePart3::visionTargetCb, this);

        // ==========================
        // Control outputs
        // ==========================
        rc_pub_ = nh_.advertise<mavros_msgs::OverrideRCIn>(hunter_ns_ + "/mavros/rc/override", 10);

        arm_cli_    = nh_.serviceClient<mavros_msgs::CommandBool>(hunter_ns_ + "/mavros/cmd/arming");
        mode_cli_   = nh_.serviceClient<mavros_msgs::SetMode>(hunter_ns_ + "/mavros/set_mode");

        abort_sub_ = nh_.subscribe("chase/abort", 1, &HybridChasePart3::abortCb, this);
        auto_sub_  = nh_.subscribe("chase/auto",  1, &HybridChasePart3::autoCb,  this);

        ROS_INFO("Hybrid Chase Part 3 ready: legacy fast attitude MPC + separate energy throttle + attitude-aware prediction.");
        ROS_INFO("Energy backend: formation %.1f..%.1fm ref=%.1fm | HOLD enter/exit=%.1f/%.1fm | trim=%.3f caps N/T/F/S=%.3f/%.3f/%.3f/%.3f | airspeed=%d stallV=%.1f",
                 formation_dist_min_m_, formation_dist_max_m_, formation_dist_ref_m_,
                 formation_hold_enter_dist_m_, formation_hold_exit_dist_m_,
                 energy_thr_trim_, energy_thr_normal_cap_, energy_thr_turn_cap_, energy_thr_far_cap_, energy_thr_stall_cap_,
                 thr_use_airspeed_?1:0, stall_speed_level_mps_);
        ROS_INFO("Smart capture: brake a=%.2fm/s2 reaction=%.2fs buffer=%.1fm | HOLD close<=%.1fm/s cam<=%.1fdeg exitMargin=%.1fm",
                 formation_brake_decel_mps2_, formation_brake_reaction_s_, formation_brake_buffer_m_,
                 formation_hold_enter_closing_max_mps_, formation_hold_enter_camera_err_deg_,
                 formation_hold_sep_exit_margin_m_);
        ROS_INFO("Camera lock: use=%d yawOffset=%+.1fdeg blend far/near/hold=%.2f/%.2f/%.2f FOVsoft=%.1fdeg recover=%.1f/%.1fdeg qCam=%.1f",
                 camera_lock_enabled_?1:0, camera_yaw_offset_deg_, camera_lock_min_blend_,
                 camera_lock_near_blend_, camera_lock_hold_blend_, camera_soft_fov_half_deg_,
                 camera_recover_enter_deg_, camera_recover_exit_deg_, mpc_q_camera_);
        ROS_INFO("Vision assist: use=%d shadow=%d topic=%s conf=%.2f age<=%.2fs frameAge<=%.0fms acquire=%d | FOV=%.1fx%.1f blend=%.2f/%.2f corr<=%.1fdeg pitch=%d",
                 vision_assist_enabled_?1:0, vision_shadow_mode_?1:0,
                 vision_topic_.c_str(), vision_min_confidence_,
                 vision_timeout_s_, vision_max_frame_age_ms_, vision_acquire_frames_,
                 vision_hfov_deg_, vision_vfov_deg_, vision_normal_blend_max_,
                 vision_recover_blend_max_, vision_correction_max_deg_,
                 vision_pitch_enabled_?1:0);
        ROS_INFO("Dynamic throttle: trimSpeed=%.1fm/s adapt=%d [%.3f..%.3f] slewUp/Down=%.2f/%.2f/s antiwindup=%.1f",
                 energy_trim_speed_mps_, energy_adaptive_trim_enabled_?1:0,
                 energy_adaptive_trim_min_, energy_adaptive_trim_max_,
                 energy_thr_slew_up_per_s_, energy_thr_slew_down_per_s_, energy_antiwindup_backcalc_gain_);
        ROS_INFO("RC calibrated: roll=%d/%d/%d rev=%d pitch=%d/%d/%d rev=%d throttle=%d..%d",
                 rc_roll_min_pwm_, rc_roll_trim_pwm_, rc_roll_max_pwm_, rc_roll_reversed_?1:0,
                 rc_pitch_min_pwm_, rc_pitch_trim_pwm_, rc_pitch_max_pwm_, rc_pitch_reversed_?1:0,
                 thr_min_pwm_, thr_max_pwm_);
        ROS_INFO(" target_ns=%s hunter_ns=%s", target_ns_.c_str(), hunter_ns_.c_str());
        ROS_INFO(" direct_fbwa=1 stop_dist=%.1f loop_hz=%.1f alt_offset=%.1f",
                 stop_dist_m_, loop_hz_, chase_alt_offset_m_);
        ROS_INFO(" roll_soft: use=%d start=%.1f end=%.1f minScale=%.2f | near_roll: m=%.1f scale=%.2f",
                 use_roll_soft_schedule_?1:0, roll_soft_start_m_, roll_soft_end_m_, roll_soft_min_scale_,
                 near_roll_scale_m_, near_roll_scale_);
        ROS_INFO(" lead: use=%d gain=%.2f Tmin=%.2f Tmax=%.2f vmin=%.1f vt_min=%.2f vel_alpha=%.2f",
                 use_lead_pursuit_?1:0, lead_time_gain_, lead_time_min_s_, lead_time_max_s_,
                 lead_vmin_mps_, lead_vt_min_mps_, lead_vel_alpha_);
        ROS_INFO(" course: use=%d minSpeed=%.1f", use_gps_course_?1:0, course_min_speed_mps_);
        ROS_INFO(" throttle advanced: use=%d ff=%d distNear=%.1f distFar=%.1f desCloseNear=%.1f desCloseFar=%.1f P=%.3f I=%.3f",
                 use_thr_advanced_?1:0, use_thr_target_speed_ff_?1:0,
                 thr_dist_near_m_, thr_dist_far_m_,
                 thr_des_closing_near_mps_, thr_des_closing_far_mps_,
                 thr_k_closing_p_, thr_k_closing_i_);
        ROS_INFO(" prediction: use=%d model=%s follow=%d followDist=%.1f velA=%.2f accA=%.2f turnA=%.2f maxAcc=%.1f maxTurn=%.1f",
                 use_target_prediction_?1:0, pred_model_.c_str(), pred_follow_point_?1:0, pred_follow_dist_m_,
                 pred_vel_alpha_, pred_acc_alpha_, pred_turn_alpha_, pred_max_acc_mps2_, pred_max_turn_rate_deg_s_);
        ROS_INFO(" traj_mpc: use=%d throttleInMpc=%d qLos=%.2f qPos=%.3f qAlt=%.2f qClose=%.2f V[min/cruise/max]=%.1f/%.1f/%.1f",
                 mpc_use_target_trajectory_?1:0, mpc_use_throttle_?1:0,
                 mpc_q_los_, mpc_q_track_pos_, mpc_q_alt_traj_, mpc_q_closing_,
                 mpc_min_safe_speed_mps_, mpc_cruise_speed_mps_, mpc_max_safe_speed_mps_);
        ROS_INFO(" mpc_throttle: grid=%.3f adaptive=%d span=%.2f trim=%.2f qSpeed=%.2f qSafety=%.1f qOvershoot=%.1f rThr=%.2f rDThr=%.2f dyn[kThr/kDrag/kPitch]=%.2f/%.2f/%.2f",
                 mpc_thr_grid_, mpc_thr_grid_adaptive_?1:0, mpc_thr_local_span_, mpc_thr_trim_,
                 mpc_q_speed_, mpc_q_speed_safety_, mpc_q_overshoot_, mpc_r_thr_, mpc_r_dthr_,
                 mpc_model_kv_thr_, mpc_model_kv_drag_, mpc_model_kv_pitch_);
        ROS_INFO(" fbwa_rc_scale: fullStick roll=%.1f pitchUp=%.1f pitchDown=%.1f | MPC/command limits rollMax=%.1f pitchUp=%.1f pitchDown=%.1f",
                 fbwa_roll_full_stick_deg_, fbwa_pitch_up_full_stick_deg_, fbwa_pitch_down_full_stick_deg_,
                 mpc_roll_cmd_max_deg_, pitch_up_max_deg_, pitch_down_max_deg_);
    }

    void run()
    {
        ros::Rate rate(loop_hz_);
        waitForConnection();
        waitForSensors();

        // Start the chase controller immediately in FBWA.
        // We intentionally skip the old GUIDED/DO_REPOSITION staging phase so the
        // original MPC + energy controller becomes active as soon as sensors are ready.
        setModeIfNeeded(fbw_mode_);
        armIfNeeded();

        vec_initialized_ = false;
        prev_roll_cmd_deg_  = 0.0;
        prev_pitch_cmd_deg_ = 0.0;
        last_ctrl_time_ = ros::Time::now();
        last_thr_cmd_ = energy_throttle_enabled_ ? clamp(energy_thr_trim_, thr_min_, thr_max_) : cruise_throttle_;
        formation_ref_f_ = clamp(formation_dist_ref_m_,
                                 std::min(formation_dist_min_m_, formation_dist_max_m_),
                                 std::max(formation_dist_min_m_, formation_dist_max_m_));
        formation_ref_ready_ = true;
        formation_hold_active_ = false;
        camera_recover_active_ = false;
        camera_dbg_ = CameraGuide();
        vision_dbg_ = VisionDebug();
        vision_weight_f_ = 0.0;
        vision_recover_active_ = false;
        energy_thr_trim_adaptive_ = clamp(energy_thr_trim_,
                                            std::min(energy_adaptive_trim_min_, energy_adaptive_trim_max_),
                                            std::max(energy_adaptive_trim_min_, energy_adaptive_trim_max_));
        thr_int_ = 0.0;
        thr_airspeed_int_ = 0.0;
        state_ = FBWA_MPC;

        ROS_WARN("=== DIRECT START: FBWA_MPC active (GUIDED staging disabled) ===");

        while (ros::ok())
        {
            ros::spinOnce();

            if (state_ == DONE) { rate.sleep(); continue; }

            if (abort_flag_) {
                ROS_WARN("ABORT -> stop override + AUTO");
                stopRCOverride();
                setModeIfNeeded(auto_mode_);
                state_ = DONE;
                rate.sleep();
                continue;
            }

            double age_h = (ros::Time::now() - h_gps_stamp_).toSec();
            double age_t = (ros::Time::now() - t_gps_stamp_).toSec();
            if (age_h > min_gps_age_s_ || age_t > min_gps_age_s_) {
                ROS_WARN_THROTTLE(1.0, "GPS stale: age_h=%.2f age_t=%.2f", age_h, age_t);
                rate.sleep();
                continue;
            }

            const double dist_to_target = haversine(h_lat_, h_lon_, t_lat_, t_lon_);

            if (state_ == FBWA_MPC)
            {
                if (dist_to_target <= stop_dist_m_) {
                    // Do not zero the roll command here: flying straight at very close
                    // range is exactly the wrong recovery for a fixed-wing aircraft.
                    // Keep the smart controller alive; its retreat reference, minimum
                    // throttle and camera RECOVER logic remain active.
                    ROS_WARN_THROTTLE(0.5, "[FBWA] CRITICAL CLOSE distT=%.1f -> smart recovery remains active",
                                      dist_to_target);
                }

                // --------------------------------------------
                // Choose "psi" used for error/MPC:
                // - GPS course (ground track) if enabled & speed sufficient
                // - otherwise compass heading
                // --------------------------------------------
                double psi_deg = hdg_deg_;
                if (use_gps_course_ && h_course_ready_ && h_vel_ready_ && (h_speed_mps_ >= course_min_speed_mps_)) {
                    psi_deg = h_course_deg_;
                }
                psi_deg_used_ = psi_deg;
                psi_ready_ = true;

                // Controller dt is needed by the formation-reference slew limiter.
                ros::Time now = ros::Time::now();
                double dt = (now - last_ctrl_time_).toSec();
                last_ctrl_time_ = now;
                if (!finite(dt) || dt <= 0.0 || dt > 0.5) dt = 1.0 / std::max(1.0, loop_hz_);

                // ============================================
                // Professional target trajectory prediction + formation capture/hold.
                // ============================================
                double dN, dE;
                dNE_m(h_lat_, h_lon_, t_lat_, t_lon_, dN, dE);
                const double closing_real = realClosingSpeed(dN, dE);
                camera_dbg_ = computeCameraGeometry(dN, dE);
                updateVisionGuidance(dt, camera_dbg_);

                // Altitude owns the energy reference.  A separately bounded visual
                // pitch bias may assist attitude MPC, but is never passed into the
                // throttle controller.
                const double desired_rel_alt = t_rel_alt_ + chase_alt_offset_m_;
                const double alt_err = desired_rel_alt - h_rel_alt_;
                double pitch_ref_energy = k_alt_to_pitch_ * alt_err;
                pitch_ref_energy = clamp(pitch_ref_energy,
                                         -pitch_down_max_deg_, +pitch_up_max_deg_);
                double pitch_ref = pitch_ref_energy;
                if (!(mpc_use_throttle_ && !energy_throttle_enabled_)) {
                    pitch_ref = clamp(pitch_ref + vision_dbg_.pitchBiasDeg,
                                      -pitch_down_max_deg_, +pitch_up_max_deg_);
                }

                updateFormationReference(dt);
                std::vector<MpcStep> target_traj = buildTargetTrajectory(dN, dE, desired_rel_alt);

                // Determine whether we have captured the moving follow point.  In HOLD,
                // replace the point-chasing trajectory by a velocity-matched virtual path.
                formation_hold_dbg_ = computeFormationHoldGuide(
                    dN, dE, dist_to_target, closing_real,
                    camera_dbg_.valid ? camera_dbg_.yawErrorDeg : 0.0,
                    camera_dbg_.valid);
                if (formation_hold_dbg_.active) {
                    target_traj = buildFormationHoldTrajectory(formation_hold_dbg_, target_traj, desired_rel_alt);
                }

                double ctrlN = dN;
                double ctrlE = dE;
                double dist_to_ctrl = dist_to_target;
                if (formation_hold_dbg_.valid) {
                    ctrlN = formation_hold_dbg_.followN;
                    ctrlE = formation_hold_dbg_.followE;
                    dist_to_ctrl = formation_hold_dbg_.follow_dist;
                } else if (!target_traj.empty()) {
                    ctrlN = target_traj.front().relN;
                    ctrlE = target_traj.front().relE;
                    dist_to_ctrl = std::hypot(ctrlN, ctrlE);
                }

                double brg_raw = formation_hold_dbg_.active
                               ? formation_hold_dbg_.cmdCourseDeg
                               : wrap360(rad2deg(std::atan2(ctrlE, ctrlN)));

                // Legacy single-point lead pursuit remains as fallback when trajectory MPC is disabled.
                if (!formation_hold_dbg_.active && !mpc_use_target_trajectory_ && use_lead_pursuit_ && t_vel_f_ready_) {
                    double vt = std::hypot(t_vn_f_, t_ve_f_);

                    if (vt >= lead_vt_min_mps_) {
                        double hunter_speed = (h_vel_ready_ ? h_speed_mps_ : lead_vmin_mps_);
                        double denom = std::max(lead_vmin_mps_, hunter_speed);

                        double T = lead_time_gain_ * (dist_to_target / denom);
                        T = clamp(T, lead_time_min_s_, lead_time_max_s_);

                        double dN_pred = dN + t_vn_f_ * T;
                        double dE_pred = dE + t_ve_f_ * T;

                        brg_raw = wrap360(rad2deg(std::atan2(dE_pred, dN_pred)));
                    }
                }

                // The navigation solution keeps the aircraft on the moving follow
                // geometry; camera lock then blends it toward the REAL target LOS.
                const double nav_brg_raw = brg_raw;
                brg_raw = applyCameraGuidance(nav_brg_raw, dist_to_target,
                                              formation_hold_dbg_.active);

                // bearing filtering
                if (!vec_initialized_) {
                    brg_f_deg_ = brg_raw;
                    vec_initialized_ = true;
                } else {
                    double brg_alpha = vec_filter_alpha_;
                    if (camera_dbg_.recover) brg_alpha = std::max(brg_alpha, 0.35);
                    brg_f_deg_ = use_vec_filter_ ? lpf_angle_deg(brg_f_deg_, brg_raw, brg_alpha) : brg_raw;
                }

                // deadband (use psi, not compass heading)
                double vec_err_now = wrap180(brg_f_deg_ - psi_deg);
                if (std::fabs(vec_err_now) < vec_deadband_deg_) {
                    brg_f_deg_ = psi_deg;
                    vec_err_now = 0.0;
                }

                // ==========================
                // Roll authority scheduling (soft + near)
                // ==========================
                double softScale = rollScaleByDistance(dist_to_target); // 1..minScale
                double nearScale = 1.0;

                if (dist_to_target < near_roll_scale_m_) {
                    double s = clamp(dist_to_target / std::max(1e-6, near_roll_scale_m_), 0.0, 1.0);
                    nearScale = near_roll_scale_ + (1.0 - near_roll_scale_) * s;
                }

                // During a real target maneuver, restore part of the roll authority that the
                // near-distance soft schedule would otherwise remove. This prevents losing a turning target.
                const double maneuver01 = targetManeuver01();
                const double maneuver_restore = clamp(maneuver_roll_restore_gain_ * maneuver01, 0.0, 1.0);
                const double camera_restore = cameraRollRestore01();
                const double restore = std::max(maneuver_restore, camera_restore);
                const double scheduled_scale = lerp(softScale * nearScale, 1.0, restore);

                double roll_cmd_max_eff = mpc_roll_cmd_max_deg_ * scheduled_scale;
                roll_cmd_max_eff = clamp(roll_cmd_max_eff, 5.0, mpc_roll_cmd_max_deg_);

                // Once captured, use a calm roll envelope in straight formation, but
                // restore full authority smoothly when the target actually maneuvers.
                if (formation_hold_dbg_.active) {
                    const double hold_cap = lerp(formation_hold_roll_max_deg_,
                                                 formation_hold_roll_turn_max_deg_,
                                                 std::max(maneuver01, camera_restore));
                    roll_cmd_max_eff = std::min(roll_cmd_max_eff, hold_cap);
                    roll_cmd_max_eff = clamp(roll_cmd_max_eff, 5.0, mpc_roll_cmd_max_deg_);
                }

                // Stall-aware attitude envelope. We never use ground speed for this check.
                double stall_att_scale = 1.0;
                if (hunterAirspeedFresh()) {
                    const double safeV = stallSafeAirspeed();
                    const double margin = h_airspeed_f_ - safeV;
                    stall_att_scale = smoothstep01((margin + 0.5) / std::max(0.5, stall_warn_margin_mps_ + 0.5));
                    const double roll_scale = lerp(stall_roll_min_scale_, 1.0, stall_att_scale);
                    roll_cmd_max_eff *= roll_scale;
                    roll_cmd_max_eff = clamp(roll_cmd_max_eff, 5.0, mpc_roll_cmd_max_deg_);
                }

                Cmd2D cmd;
                ThrDebug thr_dbg;
                double thr_cmd = last_thr_cmd_;
                // The learned/predictive energy controller owns throttle whenever it
                // is enabled. Full 3D throttle MPC remains available only as an A/B
                // fallback after explicitly disabling energy_throttle_enabled.
                // Full 3D MPC couples attitude and throttle.  Keep it disabled while
                // visual assistance is enabled so image error cannot alter throttle.
                const bool use_full_mpc_throttle = mpc_use_throttle_ &&
                                                   !energy_throttle_enabled_ &&
                                                   !vision_assist_enabled_;

                if (use_full_mpc_throttle) {
                    Cmd3D cmd3 = computeMpcCmd3D(dt, target_traj, brg_f_deg_, pitch_ref, roll_cmd_max_eff, std::max(0.1, dist_to_ctrl));
                    cmd.roll_deg = cmd3.roll_deg;
                    cmd.pitch_deg = cmd3.pitch_deg;
                    thr_cmd = cmd3.thr;

                    // Fill debug with measured/estimated values for common log format.
                    thr_dbg = makeThrottleDebugNoMemory(std::max(0.1, dist_to_ctrl), ctrlN, ctrlE,
                                                        pitch_ref_energy, thr_cmd);
                    thr_dbg.ff = cmd3.thr_ref;
                    thr_dbg.p_term = cmd3.cost;
                    thr_dbg.i_term = cmd3.speed_ref;
                    thr_dbg.pitch_comp = cmd3.final_speed;
                    thr_dbg.overshoot_penalty = cmd3.final_closing;
                    thr_dbg.thr_max_eff = throttleMaxByDistance(std::max(0.1, dist_to_ctrl));
                } else {
                    cmd = computeMpcCmd(dt, target_traj, brg_f_deg_, pitch_ref, roll_cmd_max_eff);
                    // Energy throttle uses REAL target separation/LOS; MPC still uses the predicted follow point.
                    thr_dbg = computeThrottleCommand(dt, std::max(0.1, dist_to_target), dN, dE,
                                                     pitch_ref_energy, alt_err);
                    thr_cmd = thr_dbg.cmd;
                }

                // If airspeed margin is low, prioritize energy: keep nose-up demand from consuming
                // the remaining airspeed. Nose-down commands are left untouched for recovery.
                if (hunterAirspeedFresh() && cmd.pitch_deg > 0.0) {
                    const double safeV = stallSafeAirspeed();
                    const double margin = h_airspeed_f_ - safeV;
                    const double s = smoothstep01((margin + 0.5) / std::max(0.5, stall_warn_margin_mps_ + 0.5));
                    const double pitch_scale = lerp(stall_pitch_up_min_scale_, 1.0, s);
                    cmd.pitch_deg *= pitch_scale;
                }

                // Overspeed/fast-closing protection.  A large nose-down command can
                // accelerate a fixed-wing even with throttle already at minimum.
                // Stall recovery always has priority and bypasses this limiter.
                if (energy_pitch_protect_enabled_ && cmd.pitch_deg < 0.0 && !thr_dbg.stall_active) {
                    double speed_protect = 0.0;
                    if (hunterAirspeedFresh() && thr_dbg.airspeed_ref > 0.1) {
                        const double excess = h_airspeed_f_ - thr_dbg.airspeed_ref;
                        const double den = std::max(0.1, energy_pitch_overspeed_full_mps_
                                                        - energy_pitch_overspeed_start_mps_);
                        speed_protect = smoothstep01((excess - energy_pitch_overspeed_start_mps_) / den);
                    }
                    const double close_excess = thr_dbg.closing_speed - thr_dbg.desired_closing;
                    const double close_den = std::max(0.1, energy_pitch_closing_full_mps_
                                                           - energy_pitch_closing_start_mps_);
                    const double close_protect = smoothstep01(
                        (close_excess - energy_pitch_closing_start_mps_) / close_den);
                    thr_dbg.pitch_protect01 = std::max(speed_protect, close_protect);
                    const double pitch_scale = lerp(1.0,
                        clamp(energy_pitch_down_min_scale_, 0.05, 1.0),
                        thr_dbg.pitch_protect01);
                    cmd.pitch_deg *= pitch_scale;
                }

                publishRC(cmd.roll_deg, cmd.pitch_deg, thr_cmd);

                if (formation_hold_dbg_.valid) {
                    ROS_INFO_THROTTLE(0.5,
                        "[FORMATION] mode=%s ref=%.1f followErr=%.1f eLong=%.1f eLat=%.1f | "
                        "vFollow=%.1f vCmd=%.1f cmdCrs=%.1f align=%.2f close=%.2f camErr=%.1f",
                        formation_hold_dbg_.active ? "HOLD" : "PURS",
                        formation_hold_dbg_.ref_dist, formation_hold_dbg_.follow_dist,
                        formation_hold_dbg_.e_long, formation_hold_dbg_.e_lat,
                        std::hypot(formation_hold_dbg_.followVn, formation_hold_dbg_.followVe),
                        formation_hold_dbg_.cmdSpeed, formation_hold_dbg_.cmdCourseDeg, formation_hold_dbg_.align01,
                        closing_real, camera_dbg_.valid ? camera_dbg_.yawErrorDeg : 0.0);
                }


                ROS_INFO_THROTTLE(0.5,
                    "[CAMERA] phase=%s targetBrg=%.1f bore=%.1f err=%+.1f gpsErr=%+.1f visErr=%+.1f visW=%.2f navBrg=%.1f camCrs=%.1f blend=%.2f recover=%d",
                    controlPhaseName(thr_dbg.brake_active),
                    camera_dbg_.targetBearingDeg, camera_dbg_.boresightDeg, camera_dbg_.yawErrorDeg,
                    camera_dbg_.gpsYawErrorDeg, camera_dbg_.visionYawErrorDeg,
                    camera_dbg_.visionWeight01, nav_brg_raw, camera_dbg_.courseRefDeg, camera_dbg_.blend01,
                    camera_dbg_.recover?1:0);

                ROS_INFO_THROTTLE(0.5,
                    "[VISION] state=%s id=%d valid=%d confirmed=%d conf=%.2f age=%.3f frameAge=%.0fms | "
                    "ex=%.3f predX=%.3f vx=%.3f ey=%.3f predY=%.3f vy=%.3f | "
                    "yaw=%+.1f pitch=%+.1f innov=%+.1f q=%.2f w=%.2f pitchBias=%+.2f inZone=%d size=%d",
                    visionStateName(), vision_dbg_.targetId,
                    vision_meas_.targetValid?1:0, vision_dbg_.confirmed?1:0,
                    vision_dbg_.confidence, vision_dbg_.totalAgeS, vision_meas_.frameAgeMs,
                    vision_dbg_.errorXNorm, vision_dbg_.predictedXNorm, vision_dbg_.rateXNormS,
                    vision_dbg_.errorYNorm, vision_dbg_.predictedYNorm, vision_dbg_.rateYNormS,
                    vision_dbg_.yawErrorDeg, vision_dbg_.pitchErrorDeg,
                    vision_dbg_.gpsInnovationDeg, vision_dbg_.quality01,
                    vision_dbg_.weight01, vision_dbg_.pitchBiasDeg,
                    vision_meas_.centerInHitArea?1:0, vision_meas_.sizeOk?1:0);

                ROS_INFO_THROTTLE(0.5,
                    "[FBWA] form=%s distT=%.1f distP=%.1f pred=%s conf=%.2f | brg=%.1f brg_f=%.1f psi=%.1f (hdg=%.1f crs=%.1f) vecErr=%.1f | "
                    "soft=%.2f near=%.2f rollMaxEff=%.1f | "
                    "alt(h=%.1f t=%.1f des=%.1f err=%.1f) | "
                    "tSpd=%.1f hSpd=%.1f close=%.1f desClose=%.1f thr(ff/ref=%.2f p/cost=%.2f i/vref=%.2f pc/Vfinal=%.2f ov/closeF=%.2f cap=%.2f cmd=%.2f) | "
                    "roll=%.1f pitch=%.1f mpcThr=%d",
                    controlPhaseName(thr_dbg.brake_active),
                    dist_to_target, dist_to_ctrl, pred_dbg_.model.c_str(), pred_dbg_.confidence,
                    brg_raw, brg_f_deg_, psi_deg, hdg_deg_, h_course_deg_, vec_err_now,
                    softScale, nearScale, roll_cmd_max_eff,
                    h_rel_alt_, t_rel_alt_, desired_rel_alt, alt_err,
                    thr_dbg.t_speed_f, thr_dbg.h_speed_f, thr_dbg.closing_speed, thr_dbg.desired_closing,
                    thr_dbg.ff, thr_dbg.p_term, thr_dbg.i_term, thr_dbg.pitch_comp,
                    thr_dbg.overshoot_penalty, thr_dbg.thr_max_eff, thr_cmd,
                    cmd.roll_deg, cmd.pitch_deg, use_full_mpc_throttle?1:0);

                ROS_INFO_THROTTLE(0.5,
                    "[ENERGY] sep=%.1f ref=%.1f close=%.2f/%.2f | AS h/t/ref=%.1f/%.1f/%.1f safe=%.1f margin=%.1f stall=%d | "
                    "thr ff=%.2f trim=%.3f closeP=%.2f closeI=%.2f air=%.2f turn=%.2f alt=%.2f stallB=%.2f ov=%.2f "
                    "brake=%d Dstop=%.1f pitchProt=%.2f -> %.2f",
                    dist_to_target, desiredFormationDistance(), thr_dbg.closing_speed, thr_dbg.desired_closing,
                    thr_dbg.h_airspeed, thr_dbg.t_airspeed, thr_dbg.airspeed_ref, thr_dbg.stall_safe_speed,
                    thr_dbg.stall_margin, thr_dbg.stall_active?1:0,
                    thr_dbg.ff, thr_dbg.adaptive_trim, thr_dbg.p_term, thr_dbg.i_term,
                    thr_dbg.airspeed_term, thr_dbg.turn_comp,
                    thr_dbg.alt_energy, thr_dbg.stall_boost, thr_dbg.overshoot_penalty,
                    thr_dbg.brake_active?1:0, thr_dbg.brake_distance, thr_dbg.pitch_protect01, thr_cmd);
            }

            rate.sleep();
        }
    }

private:
    enum State { FBWA_MPC, DONE };
    struct Cmd2D { double roll_deg; double pitch_deg; };
    struct Cmd3D {
        double roll_deg{0.0};
        double pitch_deg{0.0};
        double thr{0.70};
        double cost{0.0};
        double thr_ref{0.70};
        double speed_ref{0.0};
        double final_speed{0.0};
        double final_dist{0.0};
        double final_closing{0.0};
    };
    struct ThrDebug {
        double cmd{0.0};
        double ff{0.0};
        double p_term{0.0};
        double i_term{0.0};
        double pitch_comp{0.0};
        double overshoot_penalty{0.0};
        double thr_max_eff{0.0};
        double closing_speed{0.0};
        double desired_closing{0.0};
        double h_speed_f{0.0};
        double t_speed_f{0.0};
        double h_airspeed{0.0};
        double t_airspeed{0.0};
        double airspeed_ref{0.0};
        double airspeed_term{0.0};
        double turn_comp{0.0};
        double alt_energy{0.0};
        double stall_safe_speed{0.0};
        double stall_margin{99.0};
        double stall_boost{0.0};
        double brake_distance{0.0};
        double distance_error{0.0};
        double adaptive_trim{0.0};
        double pitch_protect01{0.0};
        bool brake_active{false};
        bool stall_active{false};
    };

    struct MpcStep {
        double relN{0.0};     // desired pursuit point relative to current hunter position
        double relE{0.0};
        double relAlt{0.0};   // desired relative altitude at this prediction step
        double tarN{0.0};     // predicted target aircraft position relative to current hunter
        double tarE{0.0};
        double tarVn{0.0};
        double tarVe{0.0};
        double tarCourseDeg{0.0};
        double tarSpeed{0.0};
    };

    struct PredDebug {
        std::string model{"DIRECT"};
        double confidence{0.0};
        double turn_rate_deg_s{0.0};
        double acc_mps2{0.0};
        double follow_dist_m{0.0};
        double first_bearing_deg{0.0};
        double first_dist_m{0.0};
    };

    struct FormationHoldGuide {
        bool valid{false};
        bool active{false};
        double ref_dist{0.0};
        double followN{0.0};
        double followE{0.0};
        double follow_dist{0.0};
        double dirN{1.0};
        double dirE{0.0};
        double latN{0.0};
        double latE{1.0};
        double e_long{0.0};
        double e_lat{0.0};
        double followVn{0.0};
        double followVe{0.0};
        double cmdVn{0.0};
        double cmdVe{0.0};
        double cmdSpeed{0.0};
        double cmdCourseDeg{0.0};
        double align01{1.0};
    };

    struct CameraGuide {
        bool valid{false};
        bool recover{false};
        bool gpsRecover{false};
        bool visionUsable{false};
        bool visionRecover{false};
        double targetBearingDeg{0.0};
        double boresightDeg{0.0};
        double yawErrorDeg{0.0};
        double gpsYawErrorDeg{0.0};
        double visionYawErrorDeg{0.0};
        double visionPitchErrorDeg{0.0};
        double visionWeight01{0.0};
        double bearingCorrectionDeg{0.0};
        double courseRefDeg{0.0};
        double blend01{0.0};
    };

    struct VisionMeasurement {
        bool packetValid{false};
        bool targetValid{false};
        bool centerInHitArea{false};
        bool sizeOk{false};
        int targetId{-1};
        long long sourceSequence{-1};
        double confidence{0.0};
        double centerXpx{0.0};
        double centerYpx{0.0};
        double reportedErrorX{0.0};
        double reportedErrorY{0.0};
        double reportedRateX{0.0};
        double reportedRateY{0.0};
        double bboxAreaRatio{0.0};
        double frameAgeMs{0.0};
        double queueWaitMs{0.0};
        ros::Time receiveStamp;
    };

    struct VisionDebug {
        bool usable{false};
        bool confirmed{false};
        bool coast{false};
        bool recover{false};
        int targetId{-1};
        double receiveAgeS{999.0};
        double totalAgeS{999.0};
        double confidence{0.0};
        double errorXNorm{0.0};
        double errorYNorm{0.0};
        double rateXNormS{0.0};
        double rateYNormS{0.0};
        double predictedXNorm{0.0};
        double predictedYNorm{0.0};
        double yawErrorDeg{0.0};
        double pitchErrorDeg{0.0};
        double gpsInnovationDeg{0.0};
        double quality01{0.0};
        double weight01{0.0};
        double pitchBiasDeg{0.0};
    };

    // ROS
    ros::NodeHandle nh_;
    ros::Subscriber state_sub_;
    ros::Subscriber h_gps_sub_, h_rel_sub_, h_hdg_sub_, h_imu_sub_, h_vfr_sub_;
    ros::Subscriber t_gps_sub_, t_rel_sub_, t_imu_sub_, t_vfr_sub_;
    ros::Subscriber vision_sub_;
    ros::Subscriber abort_sub_, auto_sub_;

    ros::Publisher rc_pub_;
    ros::ServiceClient arm_cli_, mode_cli_;

    // Namespaces
    std::string target_ns_{"/target"};
    std::string hunter_ns_{"/hunter"};

    // Modes
    std::string fbw_mode_{"FBWA"}, auto_mode_{"AUTO"};

    // Params
    double stop_dist_m_{3.0};
    double min_gps_age_s_{1.0};
    double chase_alt_offset_m_{0};

    double loop_hz_{50.0};
    double cruise_throttle_{0.70};

    double k_alt_to_pitch_{0.6};
    double pitch_up_max_deg_{15.0};
    double pitch_down_max_deg_{15.0};

    // Throttle speed match / legacy fallback
    bool   use_thr_match_{true};
    double thr_base_{0.70};
    double thr_k_speed_{0.03};
    double thr_min_{0.45}, thr_max_{0.95};
    double thr_slew_per_s_{0.60};

    // Advanced throttle controller
    bool   use_thr_advanced_{true};
    bool   use_thr_target_speed_ff_{true};
    double thr_speed_filter_alpha_{0.20};

    double thr_ff_speed_min_mps_{10.0};
    double thr_ff_speed_max_mps_{28.0};
    double thr_ff_min_{0.52};
    double thr_ff_max_{0.88};

    double thr_dist_far_m_{140.0};
    double thr_dist_near_m_{25.0};
    double thr_des_closing_far_mps_{8.0};
    double thr_des_closing_near_mps_{0.8};
    double thr_des_closing_min_mps_{0.0};
    double thr_des_closing_max_mps_{10.0};

    double thr_k_closing_p_{0.045};
    double thr_k_closing_i_{0.010};
    double thr_integrator_max_{0.15};

    double thr_k_pitch_{0.006};
    double thr_pitch_deadband_deg_{2.0};
    double thr_pitch_comp_max_{0.12};

    double thr_close_dist_m_{35.0};
    double thr_close_max_{0.68};
    double thr_very_close_dist_m_{18.0};
    double thr_very_close_max_{0.58};
    double thr_overshoot_margin_mps_{1.2};
    double thr_overshoot_k_{0.055};
    double thr_overshoot_penalty_max_{0.18};
    double thr_invalid_speed_fallback_{0.70};
    double thr_int_{0.0};

    // Energy / formation throttle
    bool   energy_throttle_enabled_{true};
    double formation_dist_min_m_{40.0};
    double formation_dist_ref_m_{45.0};
    double formation_dist_max_m_{50.0};
    double formation_far_dist_m_{120.0};
    double formation_close_retreat_mps_{2.0};
    double formation_far_closing_mps_{5.0};
    double formation_max_closing_mps_{6.0};

    bool   formation_hold_enabled_{true};
    double formation_hold_enter_dist_m_{12.0};
    double formation_hold_exit_dist_m_{22.0};
    double formation_hold_sep_margin_m_{8.0};
    double formation_hold_min_target_mps_{3.0};
    double formation_hold_k_long_s_{0.10};
    double formation_hold_k_lat_s_{0.16};
    double formation_hold_corr_vel_max_mps_{1.8};
    double formation_hold_long_vel_max_mps_{1.5};
    double formation_hold_turn_ff_gain_{0.30};
    double formation_hold_turn_ff_max_mps_{2.0};
    double formation_hold_roll_max_deg_{24.0};
    double formation_hold_roll_turn_max_deg_{45.0};
    double formation_hold_align_full_deg_{35.0};
    double formation_hold_align_zero_deg_{100.0};
    double formation_ref_slew_mps_{1.0};
    double formation_hold_enter_closing_max_mps_{0.8};
    double formation_hold_exit_closing_max_mps_{3.0};
    double formation_hold_enter_camera_err_deg_{25.0};
    double formation_hold_exit_camera_err_deg_{55.0};
    double formation_hold_sep_exit_margin_m_{4.0};
    double formation_hold_lookahead_time_s_{1.0};
    double formation_hold_lookahead_min_m_{12.0};
    double formation_hold_lookahead_max_m_{30.0};
    double formation_brake_decel_mps2_{0.80};
    double formation_brake_reaction_s_{0.75};
    double formation_brake_buffer_m_{3.0};
    double formation_speed_deadband_m_{1.5};
    double formation_capture_closing_cap_mps_{1.2};
    bool   formation_hold_active_{false};
    bool   formation_ref_ready_{false};
    double formation_ref_f_{45.0};
    FormationHoldGuide formation_hold_dbg_;

    bool   energy_use_trim_ff_{true};
    double energy_thr_trim_{0.526};
    double energy_trim_speed_mps_{19.0};
    double energy_thr_speed_ff_gain_{0.0030};
    double energy_thr_normal_cap_{0.545};
    double energy_thr_turn_cap_{0.558};
    double energy_thr_far_cap_{0.575};
    double energy_thr_stall_cap_{0.590};
    double energy_turn_comp_hard_max_{0.040};
    double energy_thr_slew_per_s_{0.12};
    double energy_stall_slew_per_s_{0.30};
    double energy_thr_slew_up_per_s_{0.10};
    double energy_thr_slew_down_per_s_{0.35};
    double energy_antiwindup_backcalc_gain_{2.0};
    bool   energy_adaptive_trim_enabled_{true};
    double energy_adaptive_trim_gain_{0.0008};
    double energy_adaptive_trim_rate_max_per_s_{0.0020};
    double energy_adaptive_trim_min_{0.480};
    double energy_adaptive_trim_max_{0.560};
    double energy_adaptive_trim_bank_max_deg_{12.0};
    double energy_adaptive_trim_pitch_max_deg_{5.0};
    double energy_adaptive_trim_closing_max_mps_{1.0};
    double energy_thr_trim_adaptive_{0.526};

    bool   dynamic_follow_enabled_{true};
    double dynamic_follow_bank_start_deg_{15.0};
    double dynamic_follow_bank_full_deg_{45.0};
    double dynamic_follow_turn_full_dps_{22.0};
    double dynamic_follow_extra_m_{4.0};

    bool   thr_use_airspeed_{true};
    double thr_airspeed_timeout_s_{0.8};
    double thr_k_airspeed_p_{0.022};
    double thr_k_airspeed_i_{0.004};
    double thr_airspeed_i_max_{0.10};
    double thr_airspeed_closing_gain_{0.45};
    double thr_airspeed_closing_add_max_mps_{1.5};
    double thr_airspeed_retreat_sub_max_mps_{1.0};
    double thr_airspeed_int_{0.0};
    bool   energy_use_wind_estimate_{true};
    double energy_max_wind_estimate_mps_{18.0};

    double stall_speed_level_mps_{12.0};
    double stall_speed_margin_{1.22};
    double stall_warn_margin_mps_{2.0};
    double stall_thr_boost_k_{0.060};
    double stall_thr_boost_max_{0.24};
    double stall_thr_floor_{0.72};
    double stall_roll_min_scale_{0.55};
    double stall_pitch_up_min_scale_{0.35};

    double thr_turn_comp_gain_{0.18};
    double thr_turn_comp_max_{0.16};
    double thr_alt_energy_gain_{0.004};
    double thr_alt_energy_max_{0.10};
    double maneuver_roll_restore_gain_{0.75};

    bool   energy_pitch_protect_enabled_{true};
    double energy_pitch_overspeed_start_mps_{0.6};
    double energy_pitch_overspeed_full_mps_{2.5};
    double energy_pitch_closing_start_mps_{0.8};
    double energy_pitch_closing_full_mps_{3.5};
    double energy_pitch_down_min_scale_{0.20};

    // Geometric camera boresight lock
    bool   camera_lock_enabled_{true};
    double camera_yaw_offset_deg_{0.0};
    double camera_center_deadband_deg_{3.0};
    double camera_lock_near_dist_m_{80.0};
    double camera_lock_far_dist_m_{180.0};
    double camera_lock_min_blend_{0.12};
    double camera_lock_near_blend_{0.58};
    double camera_lock_hold_blend_{0.72};
    double camera_soft_fov_half_deg_{30.0};
    double camera_recover_enter_deg_{48.0};
    double camera_recover_exit_deg_{22.0};
    double camera_roll_restore_start_deg_{22.0};
    double camera_roll_restore_full_deg_{65.0};
    double mpc_q_camera_{4.0};
    double mpc_q_camera_fov_{16.0};
    bool   camera_recover_active_{false};
    CameraGuide camera_dbg_;

    // Vision-assisted camera guidance.  Defaults are deliberately bounded;
    // absent/stale/rejected vision produces the original GPS-only behavior.
    bool   vision_assist_enabled_{true};
    bool   vision_shadow_mode_{false};
    std::string vision_topic_{"/target_data"};
    bool   vision_require_target_id_{true};
    int    vision_acquire_frames_{3};
    double vision_min_confidence_{0.40};
    double vision_full_confidence_{0.75};
    double vision_timeout_s_{0.30};
    double vision_full_quality_age_s_{0.08};
    double vision_max_frame_age_ms_{220.0};
    double vision_image_width_px_{1280.0};
    double vision_image_height_px_{720.0};
    double vision_center_x_px_{-1.0};
    double vision_center_y_px_{-1.0};
    double vision_hfov_deg_{60.0};
    double vision_vfov_deg_{36.0};
    double vision_error_x_sign_{1.0};
    double vision_error_y_sign_{-1.0};
    double vision_error_filter_alpha_{0.35};
    double vision_rate_filter_alpha_{0.25};
    double vision_source_fps_{30.0};
    double vision_rate_max_norm_s_{3.0};
    double vision_prediction_max_s_{0.15};
    double vision_center_deadband_x_norm_{0.06};
    double vision_center_deadband_y_norm_{0.08};
    double vision_yellow_half_width_norm_{0.50};
    double vision_yellow_half_height_norm_{0.80};
    double vision_recover_enter_norm_{0.52};
    double vision_recover_exit_norm_{0.38};
    double vision_normal_blend_max_{0.45};
    double vision_recover_blend_max_{0.75};
    double vision_blend_rise_per_s_{2.0};
    double vision_blend_fall_per_s_{6.0};
    double vision_innovation_soft_deg_{12.0};
    double vision_innovation_max_deg_{45.0};
    double vision_correction_max_deg_{18.0};
    double vision_mpc_correction_scale_{0.80};
    bool   vision_pitch_enabled_{false};
    double vision_pitch_gain_{0.55};
    double vision_pitch_max_deg_{3.0};
    double vision_pitch_bank_fade_start_deg_{18.0};
    double vision_pitch_bank_fade_full_deg_{35.0};

    VisionMeasurement vision_meas_;
    VisionDebug vision_dbg_;
    int vision_candidate_id_{-999999};
    int vision_active_id_{-999999};
    int vision_candidate_frames_{0};
    bool vision_id_confirmed_{false};
    bool vision_filter_ready_{false};
    bool vision_recover_active_{false};
    long long vision_last_sequence_{-1};
    double vision_error_x_f_{0.0};
    double vision_error_y_f_{0.0};
    double vision_rate_x_f_{0.0};
    double vision_rate_y_f_{0.0};
    double vision_prev_error_x_{0.0};
    double vision_prev_error_y_{0.0};
    double vision_weight_f_{0.0};
    ros::Time vision_prev_receive_stamp_;

    // Anti-chatter
    double vec_deadband_deg_{3.0};
    double near_roll_scale_m_{25.0};
    double near_roll_scale_{0.45};

    // Roll soft schedule
    bool   use_roll_soft_schedule_{true};
    double roll_soft_start_m_{80.0};
    double roll_soft_end_m_{20.0};
    double roll_soft_min_scale_{0.30};

    // NEW: Lead pursuit
    bool   use_lead_pursuit_{true};
    double lead_time_gain_{0.8};
    double lead_time_min_s_{0.4};
    double lead_time_max_s_{4.0};
    double lead_vmin_mps_{8.0};
    double lead_vt_min_mps_{0.8};
    double lead_vel_alpha_{0.20};

    // Professional target prediction
    bool   use_target_prediction_{true};
    std::string pred_model_{"AUTO"};
    double pred_vel_alpha_{0.25};
    double pred_acc_alpha_{0.12};
    double pred_turn_alpha_{0.20};
    bool   pred_use_accel_{true};
    bool   pred_use_turn_{true};
    double pred_max_acc_mps2_{5.0};
    double pred_max_turn_rate_deg_s_{45.0};
    double pred_turn_rate_threshold_deg_s_{5.0};
    double pred_acc_threshold_mps2_{1.2};
    double pred_min_speed_for_turn_mps_{6.0};
    double pred_min_confidence_{0.35};
    bool   pred_follow_point_{true};
    double pred_follow_dist_m_{40.0};
    bool   pred_use_alt_velocity_{true};
    double pred_max_alt_rate_mps_{8.0};
    bool pred_use_target_attitude_{true};
    double pred_attitude_timeout_s_{0.6};
    double pred_bank_turn_blend_{0.70};
    double pred_pitch_climb_blend_{0.65};
    double pred_attitude_alpha_{0.30};
    double target_imu_roll_sign_{1.0}, target_imu_pitch_sign_{-1.0};
    bool t_att_ready_{false};
    double t_roll_deg_{0.0}, t_pitch_deg_{0.0};
    ros::Time t_att_stamp_;

    // NEW: GPS course usage
    bool   use_gps_course_{true};
    double course_min_speed_mps_{2.0};

    // filtered velocities for lead pursuit and throttle control
    bool   t_vel_f_ready_{false};
    double t_vn_f_{0.0}, t_ve_f_{0.0};

    bool   h_vel_f_ready_{false};
    double h_vn_f_{0.0}, h_ve_f_{0.0};

    // Filtered target acceleration / turn / vertical speed for prediction
    bool   t_acc_f_ready_{false};
    double t_an_f_{0.0}, t_ae_f_{0.0};

    bool   t_course_f_ready_{false};
    double t_course_f_deg_{0.0};
    double t_turn_rate_radps_f_{0.0};

    bool   t_vz_f_ready_{false};
    double t_vz_f_{0.0};
    bool   t_rel_prev_ok_{false};
    double t_rel_prev_{0.0};
    ros::Time t_rel_stamp_prev_;

    PredDebug pred_dbg_;

    // RC mapping
    int rc_ch_roll_{1}, rc_ch_pitch_{2}, rc_ch_throttle_{3}, rc_ch_yaw_{4};
    int rc_roll_min_pwm_{1100}, rc_roll_trim_pwm_{1500}, rc_roll_max_pwm_{1900};
    int rc_pitch_min_pwm_{1100}, rc_pitch_trim_pwm_{1500}, rc_pitch_max_pwm_{1900};
    bool rc_roll_reversed_{false}, rc_pitch_reversed_{false};
    double rc_stick_deadzone_{0.0};
    int thr_min_pwm_{1100}, thr_max_pwm_{1900};
    double lim_roll_max_deg_{45.0}, lim_pitch_up_deg_{25.0}, lim_pitch_down_deg_{25.0};

    // FBWA full-stick attitude scale used only for RC PWM conversion.
    // Keep this separate from MPC command limits.
    double fbwa_roll_full_stick_deg_{55.0};
    double fbwa_pitch_up_full_stick_deg_{55.0};
    double fbwa_pitch_down_full_stick_deg_{55.0};

    bool invert_pitch_sign_{false};
    double imu_pitch_sign_{-1.0};

    // MPC
    bool   use_vec_filter_{true};
    double vec_filter_alpha_{0.10};

    int    mpc_N_{20};
    double mpc_dt_{0.10};

    double mpc_q_vec_{6.0};
    double mpc_q_pitch_{4.0};

    double mpc_r_roll_{0.05};
    double mpc_r_pitch_{0.08};

    double mpc_r_droll_{0.80};
    double mpc_r_dpitch_{1.20};
    double mpc_r_pitch_ref_{0.80};

    double mpc_model_kh_{0.06};
    double mpc_model_kp_{1.8};

    double mpc_roll_cmd_max_deg_{45.0};
    double mpc_roll_grid_deg_{2.5};
    double mpc_pitch_grid_deg_{1.0};

    double roll_slew_deg_s_{80.0};
    double pitch_slew_deg_s_{60.0};

    // Professional trajectory MPC
    bool   mpc_use_target_trajectory_{true};
    bool   mpc_use_throttle_{false};
    double mpc_q_los_{6.0};
    double mpc_q_track_pos_{0.035};
    double mpc_q_alt_traj_{2.0};
    double mpc_q_closing_{0.35};
    double mpc_q_terminal_pos_{0.12};
    double mpc_q_terminal_los_{8.0};
    double mpc_min_safe_speed_mps_{12.0};
    double mpc_cruise_speed_mps_{18.0};
    double mpc_max_safe_speed_mps_{30.0};
    double mpc_turn_model_scale_{1.0};
    double mpc_alt_rate_scale_{0.55};

    // Full throttle-in-MPC parameters
    double mpc_thr_grid_{0.05};
    bool   mpc_thr_grid_adaptive_{true};
    double mpc_thr_local_span_{0.22};
    double mpc_thr_trim_{0.70};
    double mpc_q_speed_{0.65};
    double mpc_q_speed_terminal_{1.25};
    double mpc_q_speed_safety_{18.0};
    double mpc_q_overshoot_{5.0};
    double mpc_q_thr_ref_{0.20};
    double mpc_r_thr_{0.12};
    double mpc_r_dthr_{2.00};
    double mpc_model_kv_thr_{7.0};
    double mpc_model_kv_drag_{0.16};
    double mpc_model_kv_pitch_{4.0};
    std::string mpc_speed_ref_mode_{"CLOSING"};
    double mpc_speed_ref_margin_mps_{1.5};
    bool   mpc_thr_debug_{true};

    // State vars
    State state_{DONE};

    std::string current_mode_{"?"};
    bool connected_{false}, armed_{false};
    bool abort_flag_{false};

    // hunter
    bool h_gps_ready_{false};
    double h_lat_{0.0}, h_lon_{0.0};
    ros::Time h_gps_stamp_;

    bool h_rel_ok_{false};
    double h_rel_alt_{0.0};

    bool hdg_ready_{false};
    double hdg_deg_{0.0};

    bool pitch_ready_{false};
    double pitch_deg_current_{0.0};
    bool roll_ready_{false};
    double roll_deg_current_{0.0};

    // hunter course
    bool   h_course_ready_{false};
    double h_course_deg_{0.0};

    // "psi" used in MPC/error each loop (course or heading)
    bool   psi_ready_{false};
    double psi_deg_used_{0.0};

    // VFR HUD / airspeed
    bool h_airspeed_ready_{false}, t_airspeed_ready_{false};
    double h_airspeed_mps_{0.0}, t_airspeed_mps_{0.0};
    double h_airspeed_f_{0.0}, t_airspeed_f_{0.0};
    ros::Time h_airspeed_stamp_, t_airspeed_stamp_;

    // target
    bool t_gps_ready_{false};
    double t_lat_{0.0}, t_lon_{0.0};
    ros::Time t_gps_stamp_;

    bool t_rel_ok_{false};
    double t_rel_alt_{0.0};

    // bearing filter
    bool vec_initialized_{false};
    double brg_f_deg_{0.0};

    // prev cmds
    double prev_roll_cmd_deg_{0.0};
    double prev_pitch_cmd_deg_{0.0};

    // throttle memory
    double last_thr_cmd_{0.70};

    ros::Time last_ctrl_time_;

    // Velocity estimate from GPS (used for throttle matching)
    bool h_vel_ready_{false};
    bool t_vel_ready_{false};

    bool h_prev_ok_{false};
    double h_lat_prev_{0.0}, h_lon_prev_{0.0};
    ros::Time h_stamp_prev_;

    bool t_prev_ok_{false};
    double t_lat_prev_{0.0}, t_lon_prev_{0.0};
    ros::Time t_stamp_prev_;

    double h_vn_mps_{0.0}, h_ve_mps_{0.0}, h_speed_mps_{0.0};
    double t_vn_mps_{0.0}, t_ve_mps_{0.0}, t_speed_mps_{0.0};

    // Utils
    static double deg2rad(double d){ return d*M_PI/180.0; }
    static double rad2deg(double r){ return r*180.0/M_PI; }

    static double wrap180(double a)
    {
        a = std::fmod(a + 180.0, 360.0);
        if (a < 0) a += 360.0;
        return a - 180.0;
    }

    static double wrap360(double a)
    {
        a = std::fmod(a, 360.0);
        if (a < 0) a += 360.0;
        return a;
    }

    static double clamp(double x, double lo, double hi)
    {
        return std::min(hi, std::max(lo, x));
    }

    static double smoothstep01(double x)
    {
        x = clamp(x, 0.0, 1.0);
        return x * x * (3.0 - 2.0 * x);
    }

    static double lerp(double a, double b, double u)
    {
        return a + (b - a) * u;
    }

    static double lerpAngleDeg(double from_deg, double to_deg, double u)
    {
        return wrap360(from_deg + clamp(u, 0.0, 1.0) * wrap180(to_deg - from_deg));
    }

    static bool finite(double x)
    {
        return std::isfinite(x);
    }

    static bool jsonValueStart(const std::string& json,
                               const std::string& key,
                               std::size_t& value_pos)
    {
        const std::string needle = std::string("\"") + key + "\"";
        const std::size_t key_pos = json.find(needle);
        if (key_pos == std::string::npos) return false;
        const std::size_t colon = json.find(':', key_pos + needle.size());
        if (colon == std::string::npos) return false;
        value_pos = colon + 1;
        while (value_pos < json.size() &&
               std::isspace(static_cast<unsigned char>(json[value_pos]))) {
            ++value_pos;
        }
        return value_pos < json.size();
    }

    static bool jsonReadDouble(const std::string& json,
                               const std::string& key,
                               double& value)
    {
        std::size_t pos = 0;
        if (!jsonValueStart(json, key, pos)) return false;
        const char* begin = json.c_str() + pos;
        char* end = nullptr;
        const double parsed = std::strtod(begin, &end);
        if (end == begin || !finite(parsed)) return false;
        value = parsed;
        return true;
    }

    static bool jsonReadLongLong(const std::string& json,
                                 const std::string& key,
                                 long long& value)
    {
        std::size_t pos = 0;
        if (!jsonValueStart(json, key, pos)) return false;
        const char* begin = json.c_str() + pos;
        char* end = nullptr;
        const long long parsed = std::strtoll(begin, &end, 10);
        if (end == begin) return false;
        value = parsed;
        return true;
    }

    static bool jsonReadBool(const std::string& json,
                             const std::string& key,
                             bool& value)
    {
        std::size_t pos = 0;
        if (!jsonValueStart(json, key, pos)) return false;
        if (json.compare(pos, 4, "true") == 0 ||
            json.compare(pos, 1, "1") == 0) {
            value = true;
            return true;
        }
        if (json.compare(pos, 5, "false") == 0 ||
            json.compare(pos, 1, "0") == 0) {
            value = false;
            return true;
        }
        return false;
    }

    static double signedDeadband(double value, double deadband)
    {
        const double db = clamp(std::fabs(deadband), 0.0, 0.95);
        const double mag = std::fabs(value);
        if (mag <= db) return 0.0;
        const double scaled = (mag - db) / std::max(1e-6, 1.0 - db);
        return std::copysign(scaled, value);
    }

    static double slewValue(double current, double target,
                            double rise_per_s, double fall_per_s,
                            double dt)
    {
        const double rate = target > current
                          ? std::max(0.0, rise_per_s)
                          : std::max(0.0, fall_per_s);
        const double max_step = rate * std::max(0.0, dt);
        return current + clamp(target - current, -max_step, max_step);
    }

    static double haversine(double lat1,double lon1,double lat2,double lon2)
    {
        const double R=6371000.0;
        double dLat=deg2rad(lat2-lat1);
        double dLon=deg2rad(lon2-lon1);
        double a= std::sin(dLat/2)*std::sin(dLat/2)
                + std::cos(deg2rad(lat1))*std::cos(deg2rad(lat2))
                * std::sin(dLon/2)*std::sin(dLon/2);
        double c=2*std::atan2(std::sqrt(a), std::sqrt(1-a));
        return R*c;
    }

    static double lpf_angle_deg(double y_prev, double x, double alpha)
    {
        double e = wrap180(x - y_prev);
        return wrap360(y_prev + alpha * e);
    }

    // For small distances: convert lat/lon diff to local N/E meters
    static void dNE_m(double lat_deg, double lon_deg,
                      double lat2_deg, double lon2_deg,
                      double &dN, double &dE)
    {
        const double R = 6371000.0;
        double lat = deg2rad(lat_deg);
        double dlat = deg2rad(lat2_deg - lat_deg);
        double dlon = deg2rad(lon2_deg - lon_deg);
        dN = dlat * R;
        dE = dlon * R * std::cos(lat);
    }

    static ros::Time stampOrNow(const ros::Time& stamp)
    {
        if (stamp.isZero()) return ros::Time::now();
        return stamp;
    }

    double realClosingSpeed(double dN, double dE) const
    {
        const double d = std::hypot(dN, dE);
        if (d < 1e-3 || !(h_vel_ready_ && t_vel_ready_)) return 0.0;
        const double uN = dN / d;
        const double uE = dE / d;
        const double hvn = h_vel_f_ready_ ? h_vn_f_ : h_vn_mps_;
        const double hve = h_vel_f_ready_ ? h_ve_f_ : h_ve_mps_;
        const double tvn = t_vel_f_ready_ ? t_vn_f_ : t_vn_mps_;
        const double tve = t_vel_f_ready_ ? t_ve_f_ : t_ve_mps_;
        return (hvn - tvn) * uN + (hve - tve) * uE;
    }

    double predictiveBrakeDistance(double closing_mps) const
    {
        const double v = std::max(0.0, closing_mps);
        const double a = std::max(0.10, formation_brake_decel_mps2_);
        return v * std::max(0.0, formation_brake_reaction_s_)
             + (v * v) / (2.0 * a)
             + std::max(0.0, formation_brake_buffer_m_);
    }

    bool predictiveBrakeActive(double separation_m, double closing_mps) const
    {
        if (closing_mps <= 0.05) return false;
        const double available = std::max(0.0, separation_m - desiredFormationDistance()
                                                - std::max(0.0, formation_speed_deadband_m_));
        return predictiveBrakeDistance(closing_mps) >= available;
    }

    CameraGuide computeCameraGeometry(double dN, double dE)
    {
        CameraGuide g;
        const double dist = std::hypot(dN, dE);
        if (!camera_lock_enabled_ || !hdg_ready_ || dist < 1e-3) {
            camera_recover_active_ = false;
            return g;
        }

        g.valid = true;
        g.targetBearingDeg = wrap360(rad2deg(std::atan2(dE, dN)));
        g.boresightDeg = wrap360(hdg_deg_ + camera_yaw_offset_deg_);
        g.yawErrorDeg = wrap180(g.targetBearingDeg - g.boresightDeg);
        g.gpsYawErrorDeg = g.yawErrorDeg;

        const double abs_err = std::fabs(g.yawErrorDeg);
        const double recover_enter = std::max(camera_recover_exit_deg_ + 1.0, camera_recover_enter_deg_);
        const double recover_exit = std::max(0.0, std::min(camera_recover_exit_deg_, recover_enter - 1.0));
        if (!camera_recover_active_ && abs_err >= recover_enter) camera_recover_active_ = true;
        else if (camera_recover_active_ && abs_err <= recover_exit) camera_recover_active_ = false;
        g.recover = camera_recover_active_;
        g.gpsRecover = camera_recover_active_;

        // Convert body-camera error into a ground-course reference while preserving
        // the measured heading/course (crab) difference caused by crosswind.
        double effective_err = g.yawErrorDeg;
        if (abs_err <= std::max(0.0, camera_center_deadband_deg_)) effective_err = 0.0;
        const double psi = psi_ready_ ? psi_deg_used_ : hdg_deg_;
        g.courseRefDeg = wrap360(psi + effective_err);
        return g;
    }

    void updateVisionGuidance(double dt, CameraGuide& g)
    {
        VisionDebug d;
        d.targetId = vision_meas_.targetId;
        d.confidence = vision_meas_.confidence;
        d.confirmed = vision_id_confirmed_;

        const ros::Time now = ros::Time::now();
        if (!vision_meas_.receiveStamp.isZero()) {
            d.receiveAgeS = std::max(0.0, (now - vision_meas_.receiveStamp).toSec());
            d.totalAgeS = d.receiveAgeS + 0.001 * std::max(0.0, vision_meas_.frameAgeMs);
        }

        const bool same_id = !vision_require_target_id_ ||
                             (vision_meas_.targetId >= 0 &&
                              vision_meas_.targetId == vision_active_id_);
        const bool center_sane = vision_meas_.centerXpx >= 0.0 &&
                                 vision_meas_.centerXpx <= vision_image_width_px_ &&
                                 vision_meas_.centerYpx >= 0.0 &&
                                 vision_meas_.centerYpx <= vision_image_height_px_;
        const bool fresh = d.totalAgeS <= std::max(0.02, vision_timeout_s_) &&
                           vision_meas_.frameAgeMs <= std::max(1.0, vision_max_frame_age_ms_);
        const bool base_usable = vision_assist_enabled_ && camera_lock_enabled_ && g.valid &&
                                 vision_meas_.packetValid && vision_meas_.targetValid &&
                                 vision_filter_ready_ && vision_id_confirmed_ && same_id &&
                                 center_sane && fresh &&
                                 vision_meas_.confidence >= vision_min_confidence_;

        d.errorXNorm = vision_error_x_f_;
        d.errorYNorm = vision_error_y_f_;
        d.rateXNormS = vision_rate_x_f_;
        d.rateYNormS = vision_rate_y_f_;

        const double prediction_time = clamp(d.totalAgeS, 0.0,
                                              std::max(0.0, vision_prediction_max_s_));
        d.predictedXNorm = clamp(vision_error_x_f_ + vision_rate_x_f_ * prediction_time,
                                 -1.25, 1.25);
        d.predictedYNorm = clamp(vision_error_y_f_ + vision_rate_y_f_ * prediction_time,
                                 -1.25, 1.25);
        d.coast = base_usable &&
                  d.receiveAgeS > 1.5 / std::max(1.0, vision_source_fps_);

        const double x_eff = signedDeadband(d.predictedXNorm,
                                             vision_center_deadband_x_norm_);
        const double y_eff = signedDeadband(d.predictedYNorm,
                                             vision_center_deadband_y_norm_);
        const double hfov = clamp(std::fabs(vision_hfov_deg_), 5.0, 170.0);
        const double vfov = clamp(std::fabs(vision_vfov_deg_), 5.0, 140.0);
        d.yawErrorDeg = rad2deg(std::atan(std::tan(deg2rad(0.5 * hfov)) * x_eff));
        d.pitchErrorDeg = rad2deg(std::atan(std::tan(deg2rad(0.5 * vfov)) * y_eff));
        d.gpsInnovationDeg = wrap180(d.yawErrorDeg - g.gpsYawErrorDeg);

        double confidence_q = 0.0;
        if (vision_meas_.confidence >= vision_min_confidence_) {
            const double conf_full = std::max(vision_min_confidence_ + 0.01,
                                              vision_full_confidence_);
            const double u = smoothstep01((vision_meas_.confidence - vision_min_confidence_) /
                                          (conf_full - vision_min_confidence_));
            confidence_q = lerp(0.25, 1.0, u);
        }

        const double age_full = clamp(vision_full_quality_age_s_, 0.0,
                                      std::max(0.0, vision_timeout_s_ - 0.01));
        const double age_span = std::max(0.01, vision_timeout_s_ - age_full);
        const double age_q = d.totalAgeS <= age_full
                           ? 1.0
                           : 1.0 - smoothstep01((d.totalAgeS - age_full) / age_span);

        const double innovation_soft = std::max(0.0, vision_innovation_soft_deg_);
        const double innovation_max = std::max(innovation_soft + 1.0,
                                               vision_innovation_max_deg_);
        const double abs_innovation = std::fabs(d.gpsInnovationDeg);
        double consistency_q = 1.0;
        if (abs_innovation > innovation_soft) {
            consistency_q = 1.0 - smoothstep01(
                (abs_innovation - innovation_soft) /
                (innovation_max - innovation_soft));
        }
        if (abs_innovation >= innovation_max) consistency_q = 0.0;

        d.quality01 = base_usable
                    ? clamp(confidence_q * age_q * consistency_q, 0.0, 1.0)
                    : 0.0;
        d.usable = base_usable && consistency_q > 0.0;

        const double recover_enter = std::max(0.05, vision_recover_enter_norm_);
        const double recover_exit = clamp(vision_recover_exit_norm_, 0.0,
                                          std::max(0.0, recover_enter - 0.01));
        const double abs_x = std::fabs(d.predictedXNorm);
        if (d.usable) {
            if (!vision_recover_active_ && abs_x >= recover_enter) {
                vision_recover_active_ = true;
            } else if (vision_recover_active_ && abs_x <= recover_exit) {
                vision_recover_active_ = false;
            }
        } else {
            vision_recover_active_ = false;
        }
        d.recover = vision_recover_active_;

        const double yellow_x = std::max(vision_center_deadband_x_norm_ + 0.02,
                                         vision_yellow_half_width_norm_);
        const double yellow_y = std::max(vision_center_deadband_y_norm_ + 0.02,
                                         vision_yellow_half_height_norm_);
        const double zone_x_u = smoothstep01(
            (abs_x - std::max(0.0, vision_center_deadband_x_norm_)) /
            std::max(0.02, yellow_x - vision_center_deadband_x_norm_));
        const double zone_y_u = smoothstep01(
            (std::fabs(d.predictedYNorm) - std::max(0.0, vision_center_deadband_y_norm_)) /
            std::max(0.02, yellow_y - vision_center_deadband_y_norm_));
        const double zone_u = vision_pitch_enabled_
                            ? std::max(zone_x_u, zone_y_u)
                            : zone_x_u;
        double max_weight = lerp(clamp(vision_normal_blend_max_, 0.0, 1.0),
                                 clamp(vision_recover_blend_max_, 0.0, 1.0),
                                 zone_u);
        if (d.recover) max_weight = std::max(max_weight,
                                             clamp(vision_recover_blend_max_, 0.0, 1.0));
        const double target_weight = d.usable && !vision_shadow_mode_
                                   ? max_weight * d.quality01
                                   : 0.0;
        vision_weight_f_ = slewValue(vision_weight_f_, target_weight,
                                     vision_blend_rise_per_s_,
                                     vision_blend_fall_per_s_, dt);
        vision_weight_f_ = clamp(vision_weight_f_, 0.0, 1.0);
        d.weight01 = vision_weight_f_;

        const double bounded_innovation = clamp(d.gpsInnovationDeg,
            -std::max(0.0, vision_correction_max_deg_),
            +std::max(0.0, vision_correction_max_deg_));
        const double correction = vision_weight_f_ * bounded_innovation;

        g.visionUsable = d.usable;
        g.visionRecover = !vision_shadow_mode_ && d.recover && vision_weight_f_ > 0.05;
        g.visionYawErrorDeg = d.yawErrorDeg;
        g.visionPitchErrorDeg = d.pitchErrorDeg;
        g.visionWeight01 = vision_weight_f_;
        g.bearingCorrectionDeg = correction;
        g.yawErrorDeg = wrap180(g.gpsYawErrorDeg + correction);
        g.recover = g.gpsRecover || g.visionRecover;

        double effective_err = g.yawErrorDeg;
        if (std::fabs(effective_err) <= std::max(0.0, camera_center_deadband_deg_)) {
            effective_err = 0.0;
        }
        const double psi = psi_ready_ ? psi_deg_used_ : hdg_deg_;
        g.courseRefDeg = wrap360(psi + effective_err);

        double bank_scale = 1.0;
        if (roll_ready_) {
            const double bank_start = std::max(0.0, vision_pitch_bank_fade_start_deg_);
            const double bank_full = std::max(bank_start + 1.0,
                                              vision_pitch_bank_fade_full_deg_);
            bank_scale = 1.0 - smoothstep01(
                (std::fabs(roll_deg_current_) - bank_start) /
                (bank_full - bank_start));
        }
        if (vision_pitch_enabled_ && d.usable && !vision_shadow_mode_) {
            d.pitchBiasDeg = clamp(vision_pitch_gain_ * d.pitchErrorDeg *
                                   vision_weight_f_ * bank_scale,
                                   -std::max(0.0, vision_pitch_max_deg_),
                                   +std::max(0.0, vision_pitch_max_deg_));
        }

        vision_dbg_ = d;
    }

    double applyCameraGuidance(double nav_bearing_deg, double separation_m, bool hold_active)
    {
        if (!camera_dbg_.valid) return nav_bearing_deg;

        const double near_d = std::max(1.0, camera_lock_near_dist_m_);
        const double far_d = std::max(near_d + 1.0, camera_lock_far_dist_m_);
        const double range_u = smoothstep01((separation_m - near_d) / (far_d - near_d));
        double blend = lerp(clamp(camera_lock_near_blend_, 0.0, 1.0),
                            clamp(camera_lock_min_blend_, 0.0, 1.0), range_u);
        if (hold_active) blend = std::max(blend, clamp(camera_lock_hold_blend_, 0.0, 1.0));

        const double dead = std::max(0.0, camera_center_deadband_deg_);
        const double fov = std::max(dead + 1.0, camera_soft_fov_half_deg_);
        const double err_u = smoothstep01((std::fabs(camera_dbg_.yawErrorDeg) - dead) / (fov - dead));
        blend = std::max(blend, err_u);
        if (camera_dbg_.recover) blend = 1.0;

        camera_dbg_.blend01 = clamp(blend, 0.0, 1.0);
        return lerpAngleDeg(nav_bearing_deg, camera_dbg_.courseRefDeg, camera_dbg_.blend01);
    }

    double cameraRollRestore01() const
    {
        if (!camera_dbg_.valid) return 0.0;
        const double start = std::max(0.0, camera_roll_restore_start_deg_);
        const double full = std::max(start + 1.0, camera_roll_restore_full_deg_);
        double u = smoothstep01((std::fabs(camera_dbg_.yawErrorDeg) - start) / (full - start));
        if (camera_dbg_.recover) u = 1.0;
        return u;
    }

    double cameraYawCost(const MpcStep& ref,
                         double hunter_n, double hunter_e,
                         double simulated_course_deg) const
    {
        if (!camera_lock_enabled_ || !hdg_ready_) return 0.0;
        const double camN = ref.tarN - hunter_n;
        const double camE = ref.tarE - hunter_e;
        if (std::hypot(camN, camE) < 1.0) return 0.0;

        // Assume the currently measured crab angle remains approximately constant
        // across the short MPC horizon. Camera direction follows body heading, while
        // the kinematic MPC propagates ground course.
        const double psi_now = psi_ready_ ? psi_deg_used_ : hdg_deg_;
        const double crab_deg = wrap180(hdg_deg_ - psi_now);
        const double body_heading = wrap360(simulated_course_deg + crab_deg);
        const double boresight = wrap360(body_heading + camera_yaw_offset_deg_);
        // Carry the bounded, quality-weighted visual bearing innovation through
        // the short MPC horizon.  GPS still supplies position/range/trajectory.
        const double target_bearing = wrap360(
            rad2deg(std::atan2(camE, camN)) +
            clamp(vision_mpc_correction_scale_, 0.0, 1.0) *
            camera_dbg_.bearingCorrectionDeg);
        const double abs_err = std::fabs(wrap180(target_bearing - boresight));

        const double center_excess = std::max(0.0, abs_err -
                                                    std::max(0.0, camera_center_deadband_deg_));
        const double fov_excess = std::max(0.0, abs_err -
                                                 std::max(camera_center_deadband_deg_ + 1.0,
                                                          camera_soft_fov_half_deg_));
        return std::max(0.0, mpc_q_camera_) * center_excess * center_excess
             + std::max(0.0, mpc_q_camera_fov_) * fov_excess * fov_excess;
    }

    const char* controlPhaseName(bool brake_active) const
    {
        if (camera_dbg_.recover) return "RECOVER";
        if (formation_hold_dbg_.active) return "HOLD";
        if (brake_active) return "CAPTURE";
        return "PURSUIT";
    }

    const char* visionStateName() const
    {
        if (!vision_assist_enabled_) return "OFF";
        if (vision_shadow_mode_ && vision_dbg_.usable) return "SHADOW";
        if (vision_dbg_.usable) {
            if (vision_dbg_.recover) return "RECOVER";
            if (vision_dbg_.coast) return "COAST";
            return "ASSIST";
        }
        if (!vision_meas_.packetValid) return "WAIT";
        if (vision_dbg_.totalAgeS > vision_timeout_s_ ||
            vision_meas_.frameAgeMs > vision_max_frame_age_ms_) return "STALE";
        if (!vision_dbg_.confirmed) return "ACQUIRE";
        return "REJECT";
    }

    // Roll soft scaling function
    double rollScaleByDistance(double dist_m) const
    {
        if (!use_roll_soft_schedule_) return 1.0;

        double start = std::max(roll_soft_start_m_, roll_soft_end_m_ + 1e-3);
        double end   = roll_soft_end_m_;
        double minS  = clamp(roll_soft_min_scale_, 0.05, 1.0);

        if (dist_m >= start) return 1.0;
        if (dist_m <= end)   return minS;

        double u = (dist_m - end) / (start - end); // 0..1
        return minS + (1.0 - minS) * u;
    }

    bool hunterAirspeedFresh() const
    {
        return thr_use_airspeed_ && h_airspeed_ready_ &&
               std::fabs((ros::Time::now() - h_airspeed_stamp_).toSec()) <= thr_airspeed_timeout_s_;
    }

    bool targetAirspeedFresh() const
    {
        return thr_use_airspeed_ && t_airspeed_ready_ &&
               std::fabs((ros::Time::now() - t_airspeed_stamp_).toSec()) <= thr_airspeed_timeout_s_;
    }

    double targetManeuver01() const
    {
        double bank01 = 0.0;
        if (t_att_ready_) {
            const double den = std::max(1.0, dynamic_follow_bank_full_deg_ - dynamic_follow_bank_start_deg_);
            bank01 = smoothstep01((std::fabs(t_roll_deg_) - dynamic_follow_bank_start_deg_) / den);
        }
        const double turn01 = smoothstep01(std::fabs(pred_dbg_.turn_rate_deg_s) /
                                           std::max(1.0, dynamic_follow_turn_full_dps_));
        return clamp(std::max(bank01, turn01), 0.0, 1.0);
    }

    double desiredFormationDistanceRaw() const
    {
        const double lo = std::min(formation_dist_min_m_, formation_dist_max_m_);
        const double hi = std::max(formation_dist_min_m_, formation_dist_max_m_);
        double ref = clamp(formation_dist_ref_m_, lo, hi);
        if (dynamic_follow_enabled_) {
            ref += dynamic_follow_extra_m_ * targetManeuver01();
        }
        return clamp(ref, lo, hi);
    }

    void updateFormationReference(double dt)
    {
        const double raw = desiredFormationDistanceRaw();
        if (!formation_ref_ready_ || !finite(formation_ref_f_)) {
            formation_ref_f_ = raw;
            formation_ref_ready_ = true;
            return;
        }
        const double step = std::max(0.0, formation_ref_slew_mps_) * std::max(0.0, dt);
        formation_ref_f_ = clamp(raw, formation_ref_f_ - step, formation_ref_f_ + step);
    }

    double desiredFormationDistance() const
    {
        return formation_ref_ready_ ? formation_ref_f_ : desiredFormationDistanceRaw();
    }

    double alignment01(double err_deg) const
    {
        const double a = std::fabs(err_deg);
        const double full = std::max(0.0, formation_hold_align_full_deg_);
        const double zero = std::max(full + 1.0, formation_hold_align_zero_deg_);
        if (a <= full) return 1.0;
        if (a >= zero) return 0.0;
        return 1.0 - smoothstep01((a - full) / (zero - full));
    }

    FormationHoldGuide computeFormationHoldGuide(double dN, double dE,
                                                  double separation_m,
                                                  double real_closing_mps,
                                                  double camera_err_deg,
                                                  bool camera_valid)
    {
        FormationHoldGuide g;
        g.ref_dist = desiredFormationDistance();

        const double tvn = t_vel_f_ready_ ? t_vn_f_ : t_vn_mps_;
        const double tve = t_vel_f_ready_ ? t_ve_f_ : t_ve_mps_;
        const double tv = std::hypot(tvn, tve);
        if (!formation_hold_enabled_ || !t_vel_ready_ || tv < formation_hold_min_target_mps_) {
            formation_hold_active_ = false;
            return g;
        }

        g.valid = true;
        g.dirN = tvn / std::max(1e-6, tv);
        g.dirE = tve / std::max(1e-6, tv);
        // +lat is the direction of increasing NED course angle.
        g.latN = -g.dirE;
        g.latE =  g.dirN;

        g.followN = dN - g.ref_dist * g.dirN;
        g.followE = dE - g.ref_dist * g.dirE;
        g.follow_dist = std::hypot(g.followN, g.followE);
        g.e_long = g.followN * g.dirN + g.followE * g.dirE;
        g.e_lat  = g.followN * g.latN + g.followE * g.latE;

        const double lo = std::min(formation_dist_min_m_, formation_dist_max_m_);
        const double hi = std::max(formation_dist_min_m_, formation_dist_max_m_);
        const bool sep_ok_enter = separation_m >= (lo - formation_hold_sep_margin_m_) &&
                                  separation_m <= (hi + formation_hold_sep_margin_m_);
        const double exit_margin = std::max(0.0, formation_hold_sep_exit_margin_m_);
        const bool sep_ok_hold  = separation_m >= (lo - exit_margin) &&
                                  separation_m <= (hi + exit_margin);
        const bool closing_ok_enter = std::fabs(real_closing_mps) <=
                                      std::max(0.05, formation_hold_enter_closing_max_mps_);
        const bool camera_ok_enter = !camera_lock_enabled_ || !camera_valid ||
                                     std::fabs(camera_err_deg) <=
                                     std::max(1.0, formation_hold_enter_camera_err_deg_);
        const bool closing_bad_hold = std::fabs(real_closing_mps) >=
                                      std::max(formation_hold_enter_closing_max_mps_ + 0.1,
                                               formation_hold_exit_closing_max_mps_);
        const bool camera_bad_hold = camera_lock_enabled_ && camera_valid &&
                                     std::fabs(camera_err_deg) >=
                                     std::max(formation_hold_enter_camera_err_deg_ + 1.0,
                                              formation_hold_exit_camera_err_deg_);

        if (!formation_hold_active_) {
            if (sep_ok_enter && g.follow_dist <= formation_hold_enter_dist_m_ &&
                closing_ok_enter && camera_ok_enter && !camera_recover_active_) {
                formation_hold_active_ = true;
                // Do not carry pursuit-mode integrator bias into formation hold.
                thr_int_ *= 0.35;
                thr_airspeed_int_ *= 0.35;
                ROS_INFO("[FORMATION] CAPTURE -> HOLD: sep=%.1f followErr=%.1f ref=%.1f close=%.2f camErr=%.1f",
                         separation_m, g.follow_dist, g.ref_dist,
                         real_closing_mps, camera_valid ? camera_err_deg : 0.0);
            }
        } else if (!sep_ok_hold || g.follow_dist >= formation_hold_exit_dist_m_ ||
                   closing_bad_hold || camera_bad_hold || camera_recover_active_) {
            formation_hold_active_ = false;
            // Remove stored positive thrust bias when capture has been lost.
            if (real_closing_mps > 0.0) {
                thr_int_ = std::min(0.0, thr_int_);
                thr_airspeed_int_ = std::min(0.0, thr_airspeed_int_);
            }
            ROS_INFO("[FORMATION] HOLD -> PURSUIT/RECOVER: sep=%.1f followErr=%.1f ref=%.1f close=%.2f camErr=%.1f",
                     separation_m, g.follow_dist, g.ref_dist,
                     real_closing_mps, camera_valid ? camera_err_deg : 0.0);
        }

        g.active = formation_hold_active_;

        // Feed-forward velocity of the moving follow point.  When the target turns,
        // the point behind it has a lateral velocity D*omega in addition to target V.
        const double omega = deg2rad(clamp(pred_dbg_.turn_rate_deg_s,
                                           -pred_max_turn_rate_deg_s_,
                                           +pred_max_turn_rate_deg_s_));
        const double rot_v = clamp(g.ref_dist * omega * formation_hold_turn_ff_gain_,
                                   -formation_hold_turn_ff_max_mps_,
                                   +formation_hold_turn_ff_max_mps_);
        g.followVn = tvn - rot_v * g.latN;
        g.followVe = tve - rot_v * g.latE;

        // Outer-loop formation controller: velocity matching + bounded position correction.
        double corrLong = clamp(formation_hold_k_long_s_ * g.e_long,
                                -formation_hold_long_vel_max_mps_,
                                +formation_hold_long_vel_max_mps_);
        double corrLat = formation_hold_k_lat_s_ * g.e_lat;
        double corrN = corrLong * g.dirN + corrLat * g.latN;
        double corrE = corrLong * g.dirE + corrLat * g.latE;
        clampVec2Magnitude(corrN, corrE, std::max(0.1, formation_hold_corr_vel_max_mps_));

        g.cmdVn = g.followVn + corrN;
        g.cmdVe = g.followVe + corrE;
        g.cmdSpeed = std::hypot(g.cmdVn, g.cmdVe);
        if (g.cmdSpeed > 0.2) g.cmdCourseDeg = wrap360(rad2deg(std::atan2(g.cmdVe, g.cmdVn)));
        else                  g.cmdCourseDeg = wrap360(rad2deg(std::atan2(g.dirE, g.dirN)));

        const double hunter_course = psi_ready_ ? psi_deg_used_ : hdg_deg_;
        g.align01 = alignment01(wrap180(g.cmdCourseDeg - hunter_course));
        return g;
    }

    std::vector<MpcStep> buildFormationHoldTrajectory(const FormationHoldGuide& g,
                                                       const std::vector<MpcStep>& target_traj,
                                                       double desired_rel_alt) const
    {
        if (!g.active) return target_traj;
        std::vector<MpcStep> out;
        const int N = std::max(1, mpc_N_);
        out.reserve(N);
        const double dt = std::max(0.01, mpc_dt_);
        double pathN = g.dirN;
        double pathE = g.dirE;
        if (g.cmdSpeed > 0.2) {
            pathN = g.cmdVn / g.cmdSpeed;
            pathE = g.cmdVe / g.cmdSpeed;
        }
        const double lookahead = clamp(g.cmdSpeed * std::max(0.0, formation_hold_lookahead_time_s_),
                                       std::max(1.0, formation_hold_lookahead_min_m_),
                                       std::max(formation_hold_lookahead_min_m_ + 1.0,
                                                formation_hold_lookahead_max_m_));

        for (int k=0; k<N; ++k) {
            const double t = (k+1) * dt;
            MpcStep m;
            // A moving carrot point stays ahead of the hunter. Starting the virtual
            // path at zero made the LOS vector flip 180 deg whenever the hunter was
            // momentarily faster than the target, producing alternating roll commands.
            m.relN = pathN * lookahead + g.cmdVn * t;
            m.relE = pathE * lookahead + g.cmdVe * t;
            if (k < static_cast<int>(target_traj.size())) {
                m.relAlt = target_traj[k].relAlt;
            } else {
                m.relAlt = desired_rel_alt;
            }
            // Preserve the REAL target trajectory separately. Camera-lock cost must
            // never look at the virtual formation carrot as if it were the aircraft.
            if (k < static_cast<int>(target_traj.size())) {
                m.tarN = target_traj[k].tarN;
                m.tarE = target_traj[k].tarE;
                m.tarVn = target_traj[k].tarVn;
                m.tarVe = target_traj[k].tarVe;
                m.tarCourseDeg = target_traj[k].tarCourseDeg;
                m.tarSpeed = target_traj[k].tarSpeed;
            } else {
                m.tarN = g.ref_dist * g.dirN + g.cmdVn * t;
                m.tarE = g.ref_dist * g.dirE + g.cmdVe * t;
                m.tarVn = g.followVn;
                m.tarVe = g.followVe;
                m.tarCourseDeg = wrap360(rad2deg(std::atan2(g.dirE, g.dirN)));
                m.tarSpeed = std::hypot(g.followVn, g.followVe);
            }
            out.push_back(m);
        }
        return out;
    }

    // Desired relative closing speed based on REAL aircraft separation.
    // Positive: hunter closes on target. Negative: allow target to open the gap.
    double desiredFormationClosing(double separation_m, double actual_closing_mps = 0.0) const
    {
        const double hi = std::max(formation_dist_min_m_, formation_dist_max_m_);
        const double ref = desiredFormationDistance();
        const double farD = std::max(hi + 1.0, formation_far_dist_m_);
        const double dead = std::max(0.0, formation_speed_deadband_m_);
        const double err = separation_m - ref;
        if (std::fabs(err) <= dead) return 0.0;

        const double a = std::max(0.10, formation_brake_decel_mps2_);
        if (err > dead) {
            // Reference governor: v^2 <= 2*a*distance.  Reaction distance is removed
            // from what is available, so the command begins falling before the old
            // distance-only controller would react.
            double available = err - dead;
            available -= std::max(0.0, actual_closing_mps) *
                         std::max(0.0, formation_brake_reaction_s_);
            available -= std::max(0.0, formation_brake_buffer_m_);
            available = std::max(0.0, available);
            const double v_brake = std::sqrt(2.0 * a * available);

            const double u_far = smoothstep01((separation_m - hi) / (farD - hi));
            const double distance_cap = lerp(std::max(0.1, formation_capture_closing_cap_mps_),
                                             formation_far_closing_mps_, u_far);
            return clamp(std::min(v_brake, distance_cap), 0.0, formation_max_closing_mps_);
        }

        // Too close: command a smooth opening rate. A fixed-wing cannot reverse,
        // therefore this becomes a strong throttle reduction rather than reverse thrust.
        const double open_dist = std::max(0.0, -err - dead);
        const double opening_ref = std::sqrt(2.0 * a * open_dist);
        return -clamp(opening_ref, 0.0, formation_close_retreat_mps_);
    }

    double stallSafeAirspeed() const
    {
        const double bank = roll_ready_ ? clamp(std::fabs(roll_deg_current_), 0.0, 70.0) : 0.0;
        const double c = std::max(0.35, std::cos(deg2rad(bank)));
        const double n = 1.0 / c;
        return stall_speed_level_mps_ * std::sqrt(n) * std::max(1.0, stall_speed_margin_);
    }

    double dynamicFollowDistanceForTrajectory() const
    {
        if (!energy_throttle_enabled_) {
            return pred_follow_point_ ? std::max(0.0, pred_follow_dist_m_) : 0.0;
        }
        return pred_follow_point_ ? desiredFormationDistance() : 0.0;
    }

    double desiredClosingByDistance(double dist_m) const
    {
        double nearD = std::max(1.0, thr_dist_near_m_);
        double farD  = std::max(nearD + 1.0, thr_dist_far_m_);

        double des = thr_des_closing_far_mps_;
        if (dist_m <= nearD) {
            des = thr_des_closing_near_mps_;
        } else if (dist_m < farD) {
            double u = smoothstep01((dist_m - nearD) / (farD - nearD));
            des = lerp(thr_des_closing_near_mps_, thr_des_closing_far_mps_, u);
        }

        return clamp(des, thr_des_closing_min_mps_, thr_des_closing_max_mps_);
    }

    double throttleFeedForwardFromTargetSpeed(double target_speed_mps) const
    {
        if (!use_thr_target_speed_ff_ || !finite(target_speed_mps)) {
            return thr_base_;
        }

        double v0 = thr_ff_speed_min_mps_;
        double v1 = std::max(v0 + 0.1, thr_ff_speed_max_mps_);
        double u = smoothstep01((target_speed_mps - v0) / (v1 - v0));
        return clamp(lerp(thr_ff_min_, thr_ff_max_, u), thr_min_, thr_max_);
    }

    double energyThrottleFeedForward(double target_speed_mps) const
    {
        if (!energy_use_trim_ff_ || !finite(target_speed_mps)) {
            return throttleFeedForwardFromTargetSpeed(target_speed_mps);
        }
        const double trim = energy_adaptive_trim_enabled_ ? energy_thr_trim_adaptive_ : energy_thr_trim_;
        const double ff = trim + energy_thr_speed_ff_gain_ * (target_speed_mps - energy_trim_speed_mps_);
        return clamp(ff, thr_min_, thr_max_);
    }

    double energyThrottleCap(double separation_m, bool stall_active) const
    {
        const double maneuver = targetManeuver01();
        double cap = lerp(energy_thr_normal_cap_, energy_thr_turn_cap_, maneuver);

        const double hi = std::max(formation_dist_min_m_, formation_dist_max_m_);
        const double far = std::max(hi + 1.0, formation_far_dist_m_);
        if (separation_m > hi) {
            const double u = smoothstep01((separation_m - hi) / (far - hi));
            cap = lerp(cap, energy_thr_far_cap_, u);
        }
        if (stall_active) cap = std::max(cap, energy_thr_stall_cap_);
        return clamp(cap, thr_min_, thr_max_);
    }

    double throttleMaxByDistance(double dist_m) const
    {
        double closeD = std::max(1.0, thr_close_dist_m_);
        double veryD  = std::max(1.0, std::min(thr_very_close_dist_m_, closeD));

        double maxClose = clamp(thr_close_max_, thr_min_, thr_max_);
        double maxVery  = clamp(thr_very_close_max_, thr_min_, maxClose);

        if (dist_m <= veryD) return maxVery;
        if (dist_m <= closeD) {
            double u = smoothstep01((dist_m - veryD) / (closeD - veryD));
            return lerp(maxVery, maxClose, u);
        }

        double farD = std::max(closeD + 1.0, thr_dist_far_m_);
        if (dist_m < farD) {
            double u = smoothstep01((dist_m - closeD) / (farD - closeD));
            return lerp(maxClose, thr_max_, u);
        }
        return thr_max_;
    }

    static std::string upperCopy(std::string s)
    {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c){ return static_cast<char>(std::toupper(c)); });
        return s;
    }

    static void clampVec2Magnitude(double &x, double &y, double max_mag)
    {
        const double m = std::hypot(x, y);
        if (m > max_mag && m > 1e-9) {
            const double sc = max_mag / m;
            x *= sc;
            y *= sc;
        }
    }

    double predictionConfidence(double speed_mps, double acc_mps2, double turn_rate_deg_s) const
    {
        if (!t_vel_f_ready_) return 0.10;

        double conf = 1.0;

        // Very low target speed gives weak course/turn information.
        if (speed_mps < lead_vt_min_mps_) conf *= 0.35;
        else if (speed_mps < pred_min_speed_for_turn_mps_) conf *= 0.70;

        // If estimated acceleration/turn are beyond physical limits, reduce trust.
        const double acc_limit = std::max(0.1, pred_max_acc_mps2_);
        if (acc_mps2 > acc_limit) conf *= clamp(acc_limit / acc_mps2, 0.25, 1.0);

        const double turn_limit = std::max(1.0, pred_max_turn_rate_deg_s_);
        const double abs_turn = std::fabs(turn_rate_deg_s);
        if (abs_turn > turn_limit) conf *= clamp(turn_limit / abs_turn, 0.25, 1.0);

        return clamp(conf, 0.0, 1.0);
    }

    std::vector<MpcStep> buildTargetTrajectory(double dN0, double dE0, double desired_rel_alt)
    {
        std::vector<MpcStep> traj;
        traj.reserve(std::max(1, mpc_N_));

        const double vn0 = t_vel_f_ready_ ? t_vn_f_ : (t_vel_ready_ ? t_vn_mps_ : 0.0);
        const double ve0 = t_vel_f_ready_ ? t_ve_f_ : (t_vel_ready_ ? t_ve_mps_ : 0.0);
        const double speed0 = std::hypot(vn0, ve0);

        double course0_deg = 0.0;
        if (speed0 > 0.3) course0_deg = wrap360(rad2deg(std::atan2(ve0, vn0)));
        else if (t_course_f_ready_) course0_deg = t_course_f_deg_;

        double an = t_acc_f_ready_ ? t_an_f_ : 0.0;
        double ae = t_acc_f_ready_ ? t_ae_f_ : 0.0;
        clampVec2Magnitude(an, ae, std::max(0.1, pred_max_acc_mps2_));
        const double acc_mag = std::hypot(an, ae);

        double turn_rate_radps = t_turn_rate_radps_f_;
        const bool attitude_fresh = pred_use_target_attitude_ && t_att_ready_ &&
            std::fabs((ros::Time::now() - t_att_stamp_).toSec()) <= pred_attitude_timeout_s_;
        if (attitude_fresh && speed0 >= pred_min_speed_for_turn_mps_) {
            // Coordinated-turn physics: bank predicts yaw rate before GPS course visibly changes.
            const double bank_rate = 9.80665 * std::tan(deg2rad(clamp(t_roll_deg_, -70.0, 70.0))) /
                                     std::max(speed0, pred_min_speed_for_turn_mps_);
            const double b = clamp(pred_bank_turn_blend_, 0.0, 1.0);
            turn_rate_radps = (1.0-b)*turn_rate_radps + b*bank_rate;
        }
        const double max_turn_radps = deg2rad(std::max(1.0, pred_max_turn_rate_deg_s_));
        turn_rate_radps = clamp(turn_rate_radps, -max_turn_radps, max_turn_radps);
        const double turn_rate_deg_s = rad2deg(turn_rate_radps);

        double conf = use_target_prediction_ ? predictionConfidence(speed0, acc_mag, turn_rate_deg_s) : 0.0;

        std::string model = upperCopy(pred_model_);
        if (!use_target_prediction_) model = "DIRECT";
        else if (model != "CV" && model != "CA" && model != "CT" && model != "AUTO") model = "AUTO";

        if (model == "AUTO") {
            if (pred_use_turn_ && speed0 >= pred_min_speed_for_turn_mps_ &&
                std::fabs(turn_rate_deg_s) >= pred_turn_rate_threshold_deg_s_ &&
                conf >= pred_min_confidence_) {
                model = "CT";
            } else if (pred_use_accel_ && acc_mag >= pred_acc_threshold_mps2_ &&
                       conf >= pred_min_confidence_) {
                model = "CA";
            } else {
                model = "CV";
            }
        }

        if (conf < pred_min_confidence_ && model != "DIRECT") {
            // Keep a safe constant-velocity prediction when the estimator is weak.
            model = "CV";
        }

        pred_dbg_.model = model;
        pred_dbg_.confidence = conf;
        pred_dbg_.turn_rate_deg_s = turn_rate_deg_s;
        pred_dbg_.acc_mps2 = acc_mag;
        pred_dbg_.follow_dist_m = dynamicFollowDistanceForTrajectory();

        double ctN = dN0;
        double ctE = dE0;
        double ctCourse = deg2rad(course0_deg);
        double ctSpeed = speed0;

        for (int k = 0; k < std::max(1, mpc_N_); ++k) {
            const double tk = (k + 1) * mpc_dt_;
            double tarN = dN0;
            double tarE = dE0;
            double tarVn = vn0;
            double tarVe = ve0;
            double tarCourseDeg = course0_deg;
            double tarSpeed = speed0;

            if (model == "DIRECT") {
                // no prediction
            } else if (model == "CA") {
                tarN = dN0 + vn0 * tk + 0.5 * an * tk * tk;
                tarE = dE0 + ve0 * tk + 0.5 * ae * tk * tk;
                tarVn = vn0 + an * tk;
                tarVe = ve0 + ae * tk;
                clampVec2Magnitude(tarVn, tarVe, mpc_max_safe_speed_mps_ * 1.4);
                tarSpeed = std::hypot(tarVn, tarVe);
                if (tarSpeed > 0.3) tarCourseDeg = wrap360(rad2deg(std::atan2(tarVe, tarVn)));
            } else if (model == "CT") {
                // Sequential coordinated-turn prediction. This assumes approximately constant
                // speed and turn rate over the short MPC horizon.
                if (k == 0) {
                    ctN = dN0;
                    ctE = dE0;
                    ctCourse = deg2rad(course0_deg);
                    ctSpeed = speed0;
                }
                ctCourse += turn_rate_radps * mpc_dt_;
                ctN += ctSpeed * std::cos(ctCourse) * mpc_dt_;
                ctE += ctSpeed * std::sin(ctCourse) * mpc_dt_;
                tarN = ctN;
                tarE = ctE;
                tarCourseDeg = wrap360(rad2deg(ctCourse));
                tarVn = ctSpeed * std::cos(ctCourse);
                tarVe = ctSpeed * std::sin(ctCourse);
                tarSpeed = ctSpeed;
            } else { // CV
                tarN = dN0 + vn0 * tk;
                tarE = dE0 + ve0 * tk;
            }

            double dirN = 1.0;
            double dirE = 0.0;
            if (tarSpeed > 0.3) {
                dirN = tarVn / tarSpeed;
                dirE = tarVe / tarSpeed;
            } else if (t_course_f_ready_) {
                dirN = std::cos(deg2rad(t_course_f_deg_));
                dirE = std::sin(deg2rad(t_course_f_deg_));
            }

            const double follow_dist = dynamicFollowDistanceForTrajectory();
            const double relN = tarN - follow_dist * dirN;
            const double relE = tarE - follow_dist * dirE;

            double relAlt = desired_rel_alt;
            if (pred_use_alt_velocity_ && (t_vz_f_ready_ || attitude_fresh)) {
                double vz = t_vz_f_ready_ ? t_vz_f_ : 0.0;
                if (attitude_fresh) {
                    const double pitch_vz = speed0 * std::sin(deg2rad(t_pitch_deg_));
                    const double b = clamp(pred_pitch_climb_blend_, 0.0, 1.0);
                    vz = t_vz_f_ready_ ? (1.0-b)*vz + b*pitch_vz : pitch_vz;
                }
                relAlt += clamp(vz, -pred_max_alt_rate_mps_, pred_max_alt_rate_mps_) * tk;
            }

            MpcStep st;
            st.relN = relN;
            st.relE = relE;
            st.relAlt = relAlt;
            st.tarN = tarN;
            st.tarE = tarE;
            st.tarVn = tarVn;
            st.tarVe = tarVe;
            st.tarCourseDeg = tarCourseDeg;
            st.tarSpeed = tarSpeed;
            traj.push_back(st);
        }

        if (!traj.empty()) {
            pred_dbg_.first_bearing_deg = wrap360(rad2deg(std::atan2(traj.front().relE, traj.front().relN)));
            pred_dbg_.first_dist_m = std::hypot(traj.front().relN, traj.front().relE);
        }

        return traj;
    }

    ThrDebug computeThrottleCommand(double dt,
                                    double separation_m,
                                    double dN_target,
                                    double dE_target,
                                    double pitch_ref_deg,
                                    double alt_err_m)
    {
        ThrDebug out;

        // Keep the legacy controller available for A/B testing.
        if (!energy_throttle_enabled_) {
            const double d = std::max(0.1, separation_m);
            const double invD = 1.0 / std::max(1e-3, std::hypot(dN_target, dE_target));
            const double uN = dN_target * invD;
            const double uE = dE_target * invD;
            const double h_vn = h_vel_f_ready_ ? h_vn_f_ : h_vn_mps_;
            const double h_ve = h_vel_f_ready_ ? h_ve_f_ : h_ve_mps_;
            const double t_vn = t_vel_f_ready_ ? t_vn_f_ : t_vn_mps_;
            const double t_ve = t_vel_f_ready_ ? t_ve_f_ : t_ve_mps_;
            const double closing = (h_vn-t_vn)*uN + (h_ve-t_ve)*uE;
            const double desired = desiredClosingByDistance(d);
            const double err = desired - closing;
            const double ff = throttleFeedForwardFromTargetSpeed(std::hypot(t_vn,t_ve));
            const double p = thr_k_closing_p_ * err;
            if (finite(dt) && dt > 0.0) {
                thr_int_ = clamp(thr_int_ + thr_k_closing_i_*err*dt, -thr_integrator_max_, thr_integrator_max_);
            }
            double cmd = clamp(ff + p + thr_int_, thr_min_, throttleMaxByDistance(d));
            const double step = thr_slew_per_s_ * std::max(0.0, dt);
            cmd = clamp(cmd, last_thr_cmd_-step, last_thr_cmd_+step);
            last_thr_cmd_ = cmd;
            out.cmd=cmd; out.ff=ff; out.p_term=p; out.i_term=thr_int_;
            out.closing_speed=closing; out.desired_closing=desired;
            out.h_speed_f=std::hypot(h_vn,h_ve); out.t_speed_f=std::hypot(t_vn,t_ve);
            out.thr_max_eff=throttleMaxByDistance(d);
            return out;
        }

        if (!(h_vel_ready_ && t_vel_ready_) || separation_m < 1e-3 || !finite(dt)) {
            // Missing velocity data must never send this strong propulsion system to
            // the old 0.70 fallback.  Stay near the calibrated trim and respect the
            // same energy cap used during normal formation flight.
            const double cap = energyThrottleCap(std::max(0.1, separation_m), false);
            const double fallback_trim = energy_adaptive_trim_enabled_
                                       ? energy_thr_trim_adaptive_ : energy_thr_trim_;
            double cmd = clamp(energy_use_trim_ff_ ? fallback_trim : thr_invalid_speed_fallback_,
                               thr_min_, cap);
            const double dt_pos = finite(dt) ? std::max(0.0, dt) : 0.0;
            const double slew_up = std::min(thr_slew_per_s_, std::max(0.01, energy_thr_slew_up_per_s_));
            const double slew_down = std::min(thr_slew_per_s_, std::max(0.01, energy_thr_slew_down_per_s_));
            cmd = clamp(cmd, last_thr_cmd_-slew_down*dt_pos, last_thr_cmd_+slew_up*dt_pos);
            cmd = clamp(cmd, thr_min_, cap);
            last_thr_cmd_ = cmd;
            out.cmd = cmd;
            out.ff = cmd;
            out.thr_max_eff = cap;
            out.adaptive_trim = fallback_trim;
            return out;
        }

        const double invD = 1.0 / std::max(1e-3, std::hypot(dN_target, dE_target));
        const double uN = dN_target * invD;
        const double uE = dE_target * invD;

        const double h_vn = h_vel_f_ready_ ? h_vn_f_ : h_vn_mps_;
        const double h_ve = h_vel_f_ready_ ? h_ve_f_ : h_ve_mps_;
        const double t_vn = t_vel_f_ready_ ? t_vn_f_ : t_vn_mps_;
        const double t_ve = t_vel_f_ready_ ? t_ve_f_ : t_ve_mps_;
        const double h_gs = std::hypot(h_vn, h_ve);
        const double t_gs = std::hypot(t_vn, t_ve);

        const bool h_as_ok = hunterAirspeedFresh();
        const bool t_as_ok = targetAirspeedFresh();

        // Closing-speed control changes meaning after capture.
        // PURSUIT: use real LOS closing.
        // HOLD: use relative velocity along the target path and the signed longitudinal
        //        follow-point error.  This prevents a large throttle increase merely
        //        because the hunter is temporarily moving away while turning.
        double closing = (h_vn - t_vn)*uN + (h_ve - t_ve)*uE;
        const double real_los_closing = closing;
        double desired_closing = desiredFormationClosing(separation_m, closing);
        double align01 = 1.0;
        if (formation_hold_dbg_.active && formation_hold_dbg_.valid) {
            closing = (h_vn - formation_hold_dbg_.followVn) * formation_hold_dbg_.dirN
                    + (h_ve - formation_hold_dbg_.followVe) * formation_hold_dbg_.dirE;
            desired_closing = clamp(formation_hold_k_long_s_ * formation_hold_dbg_.e_long,
                                    -formation_hold_long_vel_max_mps_,
                                    +formation_hold_long_vel_max_mps_);
            align01 = formation_hold_dbg_.align01;
        } else {
            const double psi = psi_ready_ ? psi_deg_used_ : hdg_deg_;
            const double los_brg = wrap360(rad2deg(std::atan2(dE_target, dN_target)));
            align01 = alignment01(wrap180(los_brg - psi));
        }
        const double closing_err = desired_closing - closing;

        // If the opponent does not publish pitot airspeed, estimate the common wind
        // from our own pitot + heading + GPS velocity, then remove it from target GS.
        // This avoids directly comparing target ground speed with hunter airspeed.
        double target_air_est = t_gs;
        if (!t_as_ok && energy_use_wind_estimate_ && h_as_ok && hdg_ready_) {
            const double hdg_rad = deg2rad(hdg_deg_);
            double wind_n = h_vn - h_airspeed_f_ * std::cos(hdg_rad);
            double wind_e = h_ve - h_airspeed_f_ * std::sin(hdg_rad);
            clampVec2Magnitude(wind_n, wind_e, std::max(1.0, energy_max_wind_estimate_mps_));
            const double est = std::hypot(t_vn - wind_n, t_ve - wind_e);
            if (finite(est) && est > 1.0) target_air_est = est;
        }

        // Calibrated feed-forward is centered around the measured efficient throttle
        // of this airframe; target airspeed only nudges it.
        const double target_speed_for_ff = t_as_ok ? t_airspeed_f_ : target_air_est;
        const double ff = energyThrottleFeedForward(target_speed_for_ff);

        // Never turn a geometrical "moving away while misaligned" event into a large
        // acceleration command.  Deceleration remains fully active.
        const double accel_gate = (closing_err > 0.0) ? (0.15 + 0.85*align01) : 1.0;
        const double p_term = thr_k_closing_p_ * closing_err * accel_gate;
        const bool freeze_for_alignment = (closing_err > 0.0 && align01 < 0.35);

        // Airspeed target follows the opponent.  The stall envelope is the only lower
        // floor; mpc_min_safe_speed_mps is intentionally NOT used here.
        double airspeed_ref = t_as_ok ? t_airspeed_f_ : std::max(target_air_est, stallSafeAirspeed()+0.5);
        airspeed_ref += clamp(thr_airspeed_closing_gain_ * desired_closing,
                              -std::max(0.0, thr_airspeed_retreat_sub_max_mps_),
                              +std::max(0.0, thr_airspeed_closing_add_max_mps_));
        const double safe_speed = stallSafeAirspeed();
        airspeed_ref = std::max(airspeed_ref, safe_speed + 0.35);
        airspeed_ref = std::min(airspeed_ref, mpc_max_safe_speed_mps_);

        double as_err = 0.0;
        double p_as = 0.0;
        if (h_as_ok) {
            as_err = airspeed_ref - h_airspeed_f_;
            p_as = thr_k_airspeed_p_ * as_err;
        } else {
            // No pitot data: do not pretend ground speed is stall-safe airspeed.
            thr_airspeed_int_ *= 0.995;
        }

        // ArduPlane/TECS-inspired bank drag feed-forward: proportional to sec(bank)-1.
        const double bank = roll_ready_ ? clamp(std::fabs(roll_deg_current_), 0.0, 70.0) : 0.0;
        const double sec_minus_one = 1.0/std::max(0.35, std::cos(deg2rad(bank))) - 1.0;
        const double turn_comp = clamp(thr_turn_comp_gain_ * sec_minus_one, 0.0,
                                       std::min(thr_turn_comp_max_, energy_turn_comp_hard_max_));

        // Positive altitude/pitch demand consumes total energy, so add a bounded feed-forward term.
        double pitch_comp = 0.0;
        if (pitch_ref_deg > thr_pitch_deadband_deg_) {
            pitch_comp = clamp(thr_k_pitch_*(pitch_ref_deg-thr_pitch_deadband_deg_), 0.0, thr_pitch_comp_max_);
        }
        const double alt_energy = clamp(thr_alt_energy_gain_ * std::max(0.0, alt_err_m), 0.0, thr_alt_energy_max_);

        // Overshoot damping uses REAL separation/closing, not distance to the predicted follow point.
        double overshoot_penalty = 0.0;
        const double overshoot = closing - desired_closing - thr_overshoot_margin_mps_;
        if (overshoot > 0.0) {
            overshoot_penalty = clamp(thr_overshoot_k_*overshoot, 0.0, thr_overshoot_penalty_max_);
        }

        // Stall governor. Bank raises required stall speed by sqrt(load factor).
        double stall_margin = 99.0;
        double stall_boost = 0.0;
        bool stall_active = false;
        if (h_as_ok) {
            stall_margin = h_airspeed_f_ - safe_speed;
            if (stall_margin < stall_warn_margin_mps_) {
                stall_active = true;
                stall_boost = clamp(stall_thr_boost_k_*(stall_warn_margin_mps_-stall_margin),
                                    0.0, stall_thr_boost_max_);
            }
        }

        // No hard-coded 0.78 authority jump.  The powerful propulsion system is kept
        // inside a calibrated formation envelope; target maneuver and distance open
        // the cap only by a small, explicit amount.
        double thr_max_eff = energyThrottleCap(separation_m, stall_active);

        // Integrate only against the REAL dynamic output envelope.  The previous
        // controller tested against thr_max (0.95), although its active cap was often
        // near 0.535; that allowed both integrators to wind up behind the cap.
        const double dt_pos = std::max(0.0, dt);
        const double close_i_old = thr_int_;
        const double air_i_old = thr_airspeed_int_;

        if (!freeze_for_alignment && !stall_active) {
            thr_int_ = clamp(thr_int_ + thr_k_closing_i_ * closing_err * accel_gate * dt_pos,
                             -thr_integrator_max_, thr_integrator_max_);
        } else if (freeze_for_alignment) {
            thr_int_ *= std::max(0.0, 1.0 - 0.10 * dt_pos);
        }
        if (h_as_ok && !stall_active) {
            thr_airspeed_int_ = clamp(thr_airspeed_int_ + thr_k_airspeed_i_ * as_err * dt_pos,
                                      -thr_airspeed_i_max_, thr_airspeed_i_max_);
        }

        const double base_no_i = ff + p_term + p_as + turn_comp + pitch_comp + alt_energy
                               + stall_boost - overshoot_penalty;
        double candidate_raw = base_no_i + thr_int_ + thr_airspeed_int_;

        // Reject only the new integral motion that pushes farther into saturation.
        if (candidate_raw > thr_max_eff &&
            (thr_int_ - close_i_old) + (thr_airspeed_int_ - air_i_old) > 0.0) {
            if (thr_int_ > close_i_old) thr_int_ = close_i_old;
            if (thr_airspeed_int_ > air_i_old) thr_airspeed_int_ = air_i_old;
        } else if (candidate_raw < thr_min_ &&
                   (thr_int_ - close_i_old) + (thr_airspeed_int_ - air_i_old) < 0.0) {
            if (thr_int_ < close_i_old) thr_int_ = close_i_old;
            if (thr_airspeed_int_ < air_i_old) thr_airspeed_int_ = air_i_old;
        }

        double raw = base_no_i + thr_int_ + thr_airspeed_int_;
        const double saturated_raw = clamp(raw, thr_min_, thr_max_eff);
        if (!stall_active && std::fabs(raw - saturated_raw) > 1e-6) {
            // Back-calculation drains old bias already stored before saturation.
            const double correction = clamp(energy_antiwindup_backcalc_gain_, 0.0, 20.0)
                                    * (saturated_raw - raw) * dt_pos;
            thr_int_ = clamp(thr_int_ + 0.5 * correction,
                             -thr_integrator_max_, thr_integrator_max_);
            thr_airspeed_int_ = clamp(thr_airspeed_int_ + 0.5 * correction,
                                      -thr_airspeed_i_max_, thr_airspeed_i_max_);
            raw = base_no_i + thr_int_ + thr_airspeed_int_;
        }

        // Learn only during calm, aligned flight and only when both pitot airspeeds
        // are available. Ground speed is intentionally excluded from trim learning
        // because wind makes target GS and hunter AS incomparable.
        const bool calm_for_trim = energy_adaptive_trim_enabled_ && h_as_ok && t_as_ok &&
            !stall_active && std::fabs(roll_deg_current_) <= energy_adaptive_trim_bank_max_deg_ &&
            std::fabs(pitch_deg_current_) <= energy_adaptive_trim_pitch_max_deg_ &&
            std::fabs(real_los_closing) <= energy_adaptive_trim_closing_max_mps_ &&
            std::fabs(alt_err_m) <= 5.0 && align01 >= 0.80;
        if (calm_for_trim) {
            const double rate = clamp(energy_adaptive_trim_gain_ * as_err,
                                      -std::max(0.0, energy_adaptive_trim_rate_max_per_s_),
                                      +std::max(0.0, energy_adaptive_trim_rate_max_per_s_));
            const double trim_lo = std::min(energy_adaptive_trim_min_, energy_adaptive_trim_max_);
            const double trim_hi = std::max(energy_adaptive_trim_min_, energy_adaptive_trim_max_);
            energy_thr_trim_adaptive_ = clamp(energy_thr_trim_adaptive_ + rate * dt_pos,
                                               trim_lo, trim_hi);
        }

        double cmd = clamp(raw, thr_min_, thr_max_eff);
        if (stall_active) {
            cmd = std::max(cmd, clamp(stall_thr_floor_, thr_min_, thr_max_eff));
        }

        // Asymmetric slew: a strong motor must be allowed to reduce thrust much
        // faster than it increases it. Stall recovery is the only fast-up exception.
        double slew_up = std::min(thr_slew_per_s_, std::max(0.01, energy_thr_slew_up_per_s_));
        const double slew_down = std::min(thr_slew_per_s_, std::max(0.01, energy_thr_slew_down_per_s_));
        if (stall_active && cmd > last_thr_cmd_) slew_up = std::max(slew_up, energy_stall_slew_per_s_);
        cmd = clamp(cmd,
                    last_thr_cmd_ - slew_down * dt_pos,
                    last_thr_cmd_ + slew_up * dt_pos);
        cmd = clamp(cmd, thr_min_, thr_max_eff);
        last_thr_cmd_ = cmd;

        const double airspeed_term = p_as + thr_airspeed_int_;
        const bool brake_active = !formation_hold_dbg_.active &&
                                  predictiveBrakeActive(separation_m, real_los_closing);

        out.cmd = cmd;
        out.ff = ff;
        out.p_term = p_term;
        out.i_term = thr_int_;
        out.pitch_comp = pitch_comp;
        out.overshoot_penalty = overshoot_penalty;
        out.thr_max_eff = thr_max_eff;
        out.closing_speed = closing;
        out.desired_closing = desired_closing;
        out.h_speed_f = h_gs;
        out.t_speed_f = t_gs;
        out.h_airspeed = h_as_ok ? h_airspeed_f_ : 0.0;
        out.t_airspeed = target_speed_for_ff;
        out.airspeed_ref = airspeed_ref;
        out.airspeed_term = airspeed_term;
        out.turn_comp = turn_comp;
        out.alt_energy = alt_energy;
        out.stall_safe_speed = safe_speed;
        out.stall_margin = stall_margin;
        out.stall_boost = stall_boost;
        out.brake_distance = predictiveBrakeDistance(real_los_closing);
        out.distance_error = separation_m - desiredFormationDistance();
        out.adaptive_trim = energy_thr_trim_adaptive_;
        out.brake_active = brake_active;
        out.stall_active = stall_active;
        return out;
    }

    ThrDebug makeThrottleDebugNoMemory(double dist_m, double dN, double dE, double pitch_ref_deg, double cmd_thr) const
    {
        ThrDebug out;
        const double invD = 1.0 / std::max(1e-3, std::hypot(dN, dE));
        const double uN = dN * invD;
        const double uE = dE * invD;

        const double h_vn = h_vel_f_ready_ ? h_vn_f_ : h_vn_mps_;
        const double h_ve = h_vel_f_ready_ ? h_ve_f_ : h_ve_mps_;
        const double t_vn = t_vel_f_ready_ ? t_vn_f_ : t_vn_mps_;
        const double t_ve = t_vel_f_ready_ ? t_ve_f_ : t_ve_mps_;

        out.h_speed_f = std::hypot(h_vn, h_ve);
        out.t_speed_f = std::hypot(t_vn, t_ve);
        out.closing_speed = (h_vn - t_vn) * uN + (h_ve - t_ve) * uE;
        out.desired_closing = desiredClosingByDistance(dist_m);
        out.cmd = cmd_thr;
        out.ff = throttleFeedForwardFromTargetSpeed(out.t_speed_f);
        out.thr_max_eff = throttleMaxByDistance(dist_m);
        if (pitch_ref_deg > thr_pitch_deadband_deg_) {
            out.pitch_comp = clamp(thr_k_pitch_ * (pitch_ref_deg - thr_pitch_deadband_deg_), 0.0, thr_pitch_comp_max_);
        }
        const double overshoot = out.closing_speed - out.desired_closing - thr_overshoot_margin_mps_;
        if (overshoot > 0.0) {
            out.overshoot_penalty = clamp(thr_overshoot_k_ * overshoot, 0.0, thr_overshoot_penalty_max_);
        }
        return out;
    }

    double throttleReferenceForMpc(double dist_m, double pitch_ref_deg) const
    {
        double target_speed = 0.0;
        if (t_vel_f_ready_) target_speed = std::hypot(t_vn_f_, t_ve_f_);
        else if (t_vel_ready_) target_speed = t_speed_mps_;
        else target_speed = mpc_cruise_speed_mps_;

        double thr_ref = throttleFeedForwardFromTargetSpeed(target_speed);
        if (pitch_ref_deg > thr_pitch_deadband_deg_) {
            thr_ref += clamp(thr_k_pitch_ * (pitch_ref_deg - thr_pitch_deadband_deg_), 0.0, thr_pitch_comp_max_);
        }
        thr_ref = clamp(thr_ref, thr_min_, throttleMaxByDistance(dist_m));
        return thr_ref;
    }

    double speedReferenceForMpc(double dist_m) const
    {
        double target_speed = 0.0;
        if (t_vel_f_ready_) target_speed = std::hypot(t_vn_f_, t_ve_f_);
        else if (t_vel_ready_) target_speed = t_speed_mps_;
        else target_speed = mpc_cruise_speed_mps_;

        std::string mode = upperCopy(mpc_speed_ref_mode_);
        double vref = mpc_cruise_speed_mps_;
        if (mode == "TARGET") {
            vref = target_speed + mpc_speed_ref_margin_mps_;
        } else {
            vref = target_speed + desiredClosingByDistance(dist_m);
        }
        return clamp(vref, mpc_min_safe_speed_mps_, mpc_max_safe_speed_mps_);
    }

    // Callbacks
    void stateCb(const mavros_msgs::State::ConstPtr& msg)
    {
        connected_    = msg->connected;
        armed_        = msg->armed;
        current_mode_ = msg->mode;
    }

    void visionTargetCb(const std_msgs::String::ConstPtr& msg)
    {
        const ros::Time now = ros::Time::now();
        VisionMeasurement m;
        m.receiveStamp = now;

        if (!jsonReadBool(msg->data, "target_valid", m.targetValid)) {
            ROS_WARN_THROTTLE(1.0, "[VISION] rejected JSON: target_valid missing/invalid");
            return;
        }

        long long id_ll = -1;
        if (jsonReadLongLong(msg->data, "target_id", id_ll) &&
            id_ll >= static_cast<long long>(std::numeric_limits<int>::min()) &&
            id_ll <= static_cast<long long>(std::numeric_limits<int>::max())) {
            m.targetId = static_cast<int>(id_ll);
        }
        jsonReadLongLong(msg->data, "source_sequence", m.sourceSequence);
        jsonReadDouble(msg->data, "confidence", m.confidence);
        const bool center_x_ok = jsonReadDouble(msg->data, "center_x", m.centerXpx);
        const bool center_y_ok = jsonReadDouble(msg->data, "center_y", m.centerYpx);
        jsonReadDouble(msg->data, "normalized_error_x", m.reportedErrorX);
        jsonReadDouble(msg->data, "normalized_error_y", m.reportedErrorY);
        jsonReadDouble(msg->data, "target_velocity_x", m.reportedRateX);
        jsonReadDouble(msg->data, "target_velocity_y", m.reportedRateY);
        jsonReadDouble(msg->data, "bbox_area_ratio", m.bboxAreaRatio);
        jsonReadDouble(msg->data, "frame_age_ms", m.frameAgeMs);
        jsonReadDouble(msg->data, "queue_wait_ms", m.queueWaitMs);
        jsonReadBool(msg->data, "center_in_hit_area", m.centerInHitArea);
        jsonReadBool(msg->data, "size_ok", m.sizeOk);

        m.confidence = clamp(m.confidence, 0.0, 1.0);
        m.frameAgeMs = std::max(0.0, m.frameAgeMs);
        m.queueWaitMs = std::max(0.0, m.queueWaitMs);

        if (m.targetValid && (!center_x_ok || !center_y_ok ||
            !finite(m.centerXpx) || !finite(m.centerYpx))) {
            ROS_WARN_THROTTLE(1.0, "[VISION] rejected JSON: valid target without center_x/center_y");
            return;
        }

        // Reject duplicate/out-of-order packets.  A sequence restart is accepted
        // only after the old visual stream has already gone stale.
        const long long previous_sequence = vision_last_sequence_;
        if (m.sourceSequence >= 0 && vision_last_sequence_ >= 0 &&
            m.sourceSequence <= vision_last_sequence_) {
            const double previous_age = vision_meas_.receiveStamp.isZero()
                                      ? 999.0
                                      : (now - vision_meas_.receiveStamp).toSec();
            if (previous_age <= std::max(1.0, 2.0 * vision_timeout_s_)) {
                ROS_WARN_THROTTLE(1.0,
                    "[VISION] duplicate/out-of-order seq=%lld last=%lld rejected",
                    m.sourceSequence, vision_last_sequence_);
                return;
            }
            vision_last_sequence_ = -1;
            vision_filter_ready_ = false;
        }

        if (m.sourceSequence >= 0) vision_last_sequence_ = m.sourceSequence;
        m.packetValid = true;
        vision_meas_ = m;

        const bool id_ok = !vision_require_target_id_ || m.targetId >= 0;
        const bool sample_ok = m.targetValid && id_ok &&
                               m.confidence >= vision_min_confidence_;
        if (!sample_ok) {
            vision_candidate_frames_ = 0;
            return;
        }

        const int id_key = m.targetId >= 0 ? m.targetId : 0;
        const bool same_candidate = id_key == vision_candidate_id_;
        if (!same_candidate) {
            vision_candidate_id_ = id_key;
            vision_candidate_frames_ = 1;
            vision_filter_ready_ = false;
            if (id_key != vision_active_id_) vision_id_confirmed_ = false;
        } else {
            vision_candidate_frames_ = std::min(1000000, vision_candidate_frames_ + 1);
        }

        if (id_key == vision_active_id_) {
            vision_id_confirmed_ = true;
        } else if (vision_candidate_frames_ >= vision_acquire_frames_) {
            vision_active_id_ = id_key;
            vision_id_confirmed_ = true;
        }

        const double cx = vision_center_x_px_ >= 0.0
                        ? vision_center_x_px_
                        : 0.5 * vision_image_width_px_;
        const double cy = vision_center_y_px_ >= 0.0
                        ? vision_center_y_px_
                        : 0.5 * vision_image_height_px_;
        const double raw_x = clamp(vision_error_x_sign_ *
            (m.centerXpx - cx) / std::max(1.0, 0.5 * vision_image_width_px_),
            -1.5, 1.5);
        const double raw_y = clamp(vision_error_y_sign_ *
            (m.centerYpx - cy) / std::max(1.0, 0.5 * vision_image_height_px_),
            -1.5, 1.5);

        double sample_dt = 0.0;
        if (m.sourceSequence >= 0 && previous_sequence >= 0 &&
            m.sourceSequence > previous_sequence) {
            sample_dt = static_cast<double>(m.sourceSequence - previous_sequence) /
                        std::max(1.0, vision_source_fps_);
        } else if (!vision_prev_receive_stamp_.isZero()) {
            sample_dt = (now - vision_prev_receive_stamp_).toSec();
        }
        if (!finite(sample_dt) || sample_dt <= 1e-4 || sample_dt > 0.75) {
            sample_dt = 1.0 / std::max(1.0, vision_source_fps_);
        }

        if (!vision_filter_ready_) {
            vision_error_x_f_ = raw_x;
            vision_error_y_f_ = raw_y;
            vision_rate_x_f_ = 0.0;
            vision_rate_y_f_ = 0.0;
            vision_filter_ready_ = true;
        } else {
            const double rate_limit = std::max(0.1, vision_rate_max_norm_s_);
            const double raw_rate_x = clamp((raw_x - vision_prev_error_x_) / sample_dt,
                                            -rate_limit, rate_limit);
            const double raw_rate_y = clamp((raw_y - vision_prev_error_y_) / sample_dt,
                                            -rate_limit, rate_limit);
            const double ea = clamp(vision_error_filter_alpha_, 0.0, 1.0);
            const double ra = clamp(vision_rate_filter_alpha_, 0.0, 1.0);
            vision_error_x_f_ = lerp(vision_error_x_f_, raw_x, ea);
            vision_error_y_f_ = lerp(vision_error_y_f_, raw_y, ea);
            vision_rate_x_f_ = lerp(vision_rate_x_f_, raw_rate_x, ra);
            vision_rate_y_f_ = lerp(vision_rate_y_f_, raw_rate_y, ra);
        }
        vision_prev_error_x_ = raw_x;
        vision_prev_error_y_ = raw_y;
        vision_prev_receive_stamp_ = now;
    }

    void hunterGpsCb(const sensor_msgs::NavSatFix::ConstPtr& msg)
    {
        if (msg->status.status >= 0) {
            h_lat_ = msg->latitude;
            h_lon_ = msg->longitude;
            h_gps_stamp_ = stampOrNow(msg->header.stamp);
            h_gps_ready_ = true;

            if (h_prev_ok_) {
                double dN, dE;
                dNE_m(h_lat_prev_, h_lon_prev_, h_lat_, h_lon_, dN, dE);
                double dt = (h_gps_stamp_ - h_stamp_prev_).toSec();
                if (dt > 0.02 && std::isfinite(dt)) {
                    h_vn_mps_ = dN / dt;
                    h_ve_mps_ = dE / dt;
                    h_speed_mps_ = std::hypot(h_vn_mps_, h_ve_mps_);
                    h_vel_ready_ = true;

                    if (!h_vel_f_ready_) {
                        h_vn_f_ = h_vn_mps_;
                        h_ve_f_ = h_ve_mps_;
                        h_vel_f_ready_ = true;
                    } else {
                        const double a = clamp(thr_speed_filter_alpha_, 0.01, 1.0);
                        h_vn_f_ = (1.0 - a) * h_vn_f_ + a * h_vn_mps_;
                        h_ve_f_ = (1.0 - a) * h_ve_f_ + a * h_ve_mps_;
                    }

                    // GPS course (ground track) in degrees
                    h_course_deg_ = wrap360(rad2deg(std::atan2(h_ve_mps_, h_vn_mps_)));
                    h_course_ready_ = true;
                }
            }
            h_lat_prev_ = h_lat_;
            h_lon_prev_ = h_lon_;
            h_stamp_prev_ = h_gps_stamp_;
            h_prev_ok_ = true;
        }
    }

    void hunterRelCb(const std_msgs::Float64::ConstPtr& msg)
    {
        h_rel_alt_ = msg->data;
        h_rel_ok_ = true;
    }

    void hunterHdgCb(const std_msgs::Float64::ConstPtr& msg)
    {
        hdg_deg_ = wrap360(msg->data);
        hdg_ready_ = true;
    }

    void hunterImuCb(const sensor_msgs::Imu::ConstPtr& msg)
    {
        tf2::Quaternion q(msg->orientation.x,
                          msg->orientation.y,
                          msg->orientation.z,
                          msg->orientation.w);
        double roll, pitch, yaw;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        roll_deg_current_ = rad2deg(roll);
        pitch_deg_current_ = imu_pitch_sign_ * rad2deg(pitch);
        roll_ready_ = true;
        pitch_ready_ = true;
    }

    void hunterVfrCb(const mavros_msgs::VFR_HUD::ConstPtr& msg)
    {
        if (!finite(msg->airspeed) || msg->airspeed <= 0.1) return;
        const double a = clamp(thr_speed_filter_alpha_, 0.02, 1.0);
        h_airspeed_mps_ = msg->airspeed;
        h_airspeed_f_ = h_airspeed_ready_ ? (1.0-a)*h_airspeed_f_ + a*h_airspeed_mps_ : h_airspeed_mps_;
        h_airspeed_stamp_ = ros::Time::now();
        h_airspeed_ready_ = true;
    }

    void targetVfrCb(const mavros_msgs::VFR_HUD::ConstPtr& msg)
    {
        if (!finite(msg->airspeed) || msg->airspeed <= 0.1) return;
        const double a = clamp(thr_speed_filter_alpha_, 0.02, 1.0);
        t_airspeed_mps_ = msg->airspeed;
        t_airspeed_f_ = t_airspeed_ready_ ? (1.0-a)*t_airspeed_f_ + a*t_airspeed_mps_ : t_airspeed_mps_;
        t_airspeed_stamp_ = ros::Time::now();
        t_airspeed_ready_ = true;
    }

    void targetImuCb(const sensor_msgs::Imu::ConstPtr& msg)
    {
        tf2::Quaternion q(msg->orientation.x, msg->orientation.y,
                          msg->orientation.z, msg->orientation.w);
        if (q.length2() < 1e-9) return;
        q.normalize();
        double roll, pitch, yaw;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        const double roll_raw = target_imu_roll_sign_ * rad2deg(roll);
        const double pitch_raw = target_imu_pitch_sign_ * rad2deg(pitch);
        const double a = clamp(pred_attitude_alpha_, 0.01, 1.0);
        if (!t_att_ready_) {
            t_roll_deg_ = roll_raw;
            t_pitch_deg_ = pitch_raw;
        } else {
            t_roll_deg_ = (1.0-a)*t_roll_deg_ + a*roll_raw;
            t_pitch_deg_ = (1.0-a)*t_pitch_deg_ + a*pitch_raw;
        }
        t_att_stamp_ = stampOrNow(msg->header.stamp);
        t_att_ready_ = std::isfinite(t_roll_deg_) && std::isfinite(t_pitch_deg_);
    }

    void targetGpsCb(const sensor_msgs::NavSatFix::ConstPtr& msg)
    {
        if (msg->status.status >= 0) {
            t_lat_ = msg->latitude;
            t_lon_ = msg->longitude;
            t_gps_stamp_ = stampOrNow(msg->header.stamp);
            t_gps_ready_ = true;

            if (t_prev_ok_) {
                double dN, dE;
                dNE_m(t_lat_prev_, t_lon_prev_, t_lat_, t_lon_, dN, dE);
                double dt = (t_gps_stamp_ - t_stamp_prev_).toSec();
                if (dt > 0.02 && std::isfinite(dt)) {
                    t_vn_mps_ = dN / dt;
                    t_ve_mps_ = dE / dt;
                    t_speed_mps_ = std::hypot(t_vn_mps_, t_ve_mps_);
                    t_vel_ready_ = true;

                    const double old_vn_f = t_vn_f_;
                    const double old_ve_f = t_ve_f_;
                    const bool had_vel_f = t_vel_f_ready_;

                    // LPF target velocity. This filtered value is used by prediction, lead pursuit, and throttle.
                    if (!t_vel_f_ready_) {
                        t_vn_f_ = t_vn_mps_;
                        t_ve_f_ = t_ve_mps_;
                        t_vel_f_ready_ = true;
                    } else {
                        const double a = clamp(pred_vel_alpha_, 0.01, 1.0);
                        t_vn_f_ = (1.0 - a) * t_vn_f_ + a * t_vn_mps_;
                        t_ve_f_ = (1.0 - a) * t_ve_f_ + a * t_ve_mps_;
                    }

                    // Filtered acceleration from filtered velocity derivative.
                    if (had_vel_f) {
                        double an_raw = (t_vn_f_ - old_vn_f) / dt;
                        double ae_raw = (t_ve_f_ - old_ve_f) / dt;
                        clampVec2Magnitude(an_raw, ae_raw, std::max(0.1, pred_max_acc_mps2_));

                        if (!t_acc_f_ready_) {
                            t_an_f_ = an_raw;
                            t_ae_f_ = ae_raw;
                            t_acc_f_ready_ = true;
                        } else {
                            const double aa = clamp(pred_acc_alpha_, 0.01, 1.0);
                            t_an_f_ = (1.0 - aa) * t_an_f_ + aa * an_raw;
                            t_ae_f_ = (1.0 - aa) * t_ae_f_ + aa * ae_raw;
                            clampVec2Magnitude(t_an_f_, t_ae_f_, std::max(0.1, pred_max_acc_mps2_));
                        }
                    }

                    // Filtered course and turn rate for coordinated-turn target prediction.
                    const double spd_f = std::hypot(t_vn_f_, t_ve_f_);
                    if (spd_f > 0.3) {
                        const double course_raw = wrap360(rad2deg(std::atan2(t_ve_f_, t_vn_f_)));
                        if (!t_course_f_ready_) {
                            t_course_f_deg_ = course_raw;
                            t_turn_rate_radps_f_ = 0.0;
                            t_course_f_ready_ = true;
                        } else {
                            const double prev_course = t_course_f_deg_;
                            const double ca = clamp(pred_turn_alpha_, 0.01, 1.0);
                            t_course_f_deg_ = lpf_angle_deg(t_course_f_deg_, course_raw, ca);

                            double turn_raw_deg_s = wrap180(t_course_f_deg_ - prev_course) / dt;
                            turn_raw_deg_s = clamp(turn_raw_deg_s, -pred_max_turn_rate_deg_s_, pred_max_turn_rate_deg_s_);
                            const double turn_raw_rad_s = deg2rad(turn_raw_deg_s);
                            t_turn_rate_radps_f_ = (1.0 - ca) * t_turn_rate_radps_f_ + ca * turn_raw_rad_s;
                        }
                    }
                }
            }

            t_lat_prev_ = t_lat_;
            t_lon_prev_ = t_lon_;
            t_stamp_prev_ = t_gps_stamp_;
            t_prev_ok_ = true;
        }
    }

    void targetRelCb(const std_msgs::Float64::ConstPtr& msg)
    {
        const ros::Time st = ros::Time::now();
        const double new_alt = msg->data;

        if (t_rel_prev_ok_) {
            const double dt = (st - t_rel_stamp_prev_).toSec();
            if (dt > 0.02 && std::isfinite(dt)) {
                double vz_raw = (new_alt - t_rel_prev_) / dt;
                vz_raw = clamp(vz_raw, -pred_max_alt_rate_mps_, pred_max_alt_rate_mps_);

                if (!t_vz_f_ready_) {
                    t_vz_f_ = vz_raw;
                    t_vz_f_ready_ = true;
                } else {
                    const double a = clamp(pred_acc_alpha_, 0.01, 1.0);
                    t_vz_f_ = (1.0 - a) * t_vz_f_ + a * vz_raw;
                    t_vz_f_ = clamp(t_vz_f_, -pred_max_alt_rate_mps_, pred_max_alt_rate_mps_);
                }
            }
        }

        t_rel_alt_ = new_alt;
        t_rel_ok_ = true;
        t_rel_prev_ = new_alt;
        t_rel_stamp_prev_ = st;
        t_rel_prev_ok_ = true;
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

    // Boot helpers
    void waitForConnection()
    {
        ROS_INFO("Waiting FCU connection...");
        ros::Rate r(20);
        while (ros::ok() && !connected_) { ros::spinOnce(); r.sleep(); }
        ROS_INFO("FCU connected.");
    }

    void waitForSensors()
    {
        ROS_INFO("Waiting sensors (GPS/HDG/IMU + target GPS)...");
        ros::Rate r(30);
        while (ros::ok() && (!h_gps_ready_ || !t_gps_ready_ || !hdg_ready_ || !pitch_ready_)) {
            ros::spinOnce(); r.sleep();
        }
        ROS_INFO("Sensors ready.");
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

    // RC helpers
    int pwmFromCalibratedStick(double s, int pwm_min, int pwm_trim, int pwm_max, bool reversed)
    {
        s = clamp(s, -1.0, 1.0);
        if (std::fabs(s) < clamp(rc_stick_deadzone_, 0.0, 0.25)) s = 0.0;
        if (reversed) s = -s;
        const double pwm_d = s >= 0.0
            ? pwm_trim + s * std::max(1, pwm_max - pwm_trim)
            : pwm_trim + s * std::max(1, pwm_trim - pwm_min);
        int pwm = static_cast<int>(std::lround(pwm_d));
        return std::min(2000, std::max(1000, pwm));
    }

    double stickFromRollDeg(double roll_deg)
    {
        // MPC roll command is in degrees, but FBWA receives normalized stick.
        // If FBWA full-stick roll is 55 deg, a 45 deg MPC command becomes 45/55 = 0.82 stick.
        // This prevents over-commanding when ArduPlane FBWA has larger attitude limits.
        const double full = std::max(1e-6, std::fabs(fbwa_roll_full_stick_deg_));
        return clamp(roll_deg / full, -1.0, 1.0);
    }

    double stickFromPitchDeg(double pitch_deg)
    {
        // MPC pitch command limit and FBWA full-stick pitch are intentionally separate.
        // Example: pitch_up_max_deg=15 and fbwa_pitch_up_full_stick_deg=55
        // sends only 15/55 = 0.27 stick, instead of accidentally requesting ~30+ deg.
        const double full_up   = std::max(1e-6, std::fabs(fbwa_pitch_up_full_stick_deg_));
        const double full_down = std::max(1e-6, std::fabs(fbwa_pitch_down_full_stick_deg_));

        double s = 0.0;
        if (pitch_deg >= 0.0) s = pitch_deg / full_up;
        else                  s = pitch_deg / full_down; // pitch_deg is negative, full_down is positive

        s = clamp(s, -1.0, 1.0);
        if (invert_pitch_sign_) s = -s;
        return s;
    }

    int pwmFromThrottle(double thr01)
    {
        double x = std::max(0.0, std::min(1.0, thr01));
        int pwm = thr_min_pwm_ + static_cast<int>(x * (thr_max_pwm_ - thr_min_pwm_));
        return std::min(2000, std::max(1000, pwm));
    }

    void publishRC(double roll_deg, double pitch_deg, double thr01)
    {
        mavros_msgs::OverrideRCIn rc;
        for (int i=0;i<8;i++) rc.channels[i] = 0;

        const double roll_stick = stickFromRollDeg(roll_deg);
        const double pitch_stick = stickFromPitchDeg(pitch_deg);
        const int roll_pwm = pwmFromCalibratedStick(roll_stick, rc_roll_min_pwm_, rc_roll_trim_pwm_, rc_roll_max_pwm_, rc_roll_reversed_);
        const int pitch_pwm = pwmFromCalibratedStick(pitch_stick, rc_pitch_min_pwm_, rc_pitch_trim_pwm_, rc_pitch_max_pwm_, rc_pitch_reversed_);
        const int throttle_pwm = pwmFromThrottle(thr01);
        rc.channels[rc_ch_roll_     -1] = roll_pwm;
        rc.channels[rc_ch_pitch_    -1] = pitch_pwm;
        rc.channels[rc_ch_throttle_ -1] = throttle_pwm;

        rc_pub_.publish(rc);
        ROS_INFO_THROTTLE(0.5, "[RCMAP] roll=%.1fdeg stick=%+.3f pwm=%d | pitch=%.1fdeg stick=%+.3f pwm=%d | thr=%.3f pwm=%d",
                          roll_deg, roll_stick, roll_pwm, pitch_deg, pitch_stick, pitch_pwm, thr01, throttle_pwm);
    }

    void stopRCOverride()
    {
        mavros_msgs::OverrideRCIn rc;
        for (int i=0;i<8;i++) rc.channels[i] = 0;
        for (int k=0;k<5;k++) { rc_pub_.publish(rc); ros::Duration(0.02).sleep(); }
    }


    // ==========================
    // Full roll + pitch + throttle MPC
    // ==========================
    Cmd3D computeMpcCmd3D(double dt_real,
                          const std::vector<MpcStep>& target_traj,
                          double brg_ref_deg,
                          double pitch_ref_deg,
                          double roll_cmd_max_eff,
                          double dist_to_ctrl)
    {
        double best_cost = std::numeric_limits<double>::infinity();
        Cmd3D best;
        best.roll_deg = prev_roll_cmd_deg_;
        best.pitch_deg = prev_pitch_cmd_deg_;
        best.thr = last_thr_cmd_;
        best.cost = best_cost;

        const double pitch_lo = -pitch_down_max_deg_;
        const double pitch_hi = +pitch_up_max_deg_;
        const double thr_cap = throttleMaxByDistance(dist_to_ctrl);
        const double thr_lo = clamp(thr_min_, 0.0, 1.0);
        const double thr_hi = clamp(std::min(thr_max_, thr_cap), thr_lo, 1.0);
        const double thr_ref = throttleReferenceForMpc(dist_to_ctrl, pitch_ref_deg);
        const double speed_ref = speedReferenceForMpc(dist_to_ctrl);

        const double thr_grid = std::max(0.01, mpc_thr_grid_);
        double local_lo = thr_lo;
        double local_hi = thr_hi;
        if (mpc_thr_grid_adaptive_) {
            const double span = std::max(thr_grid, mpc_thr_local_span_);
            local_lo = clamp(std::min(thr_ref, last_thr_cmd_) - span, thr_lo, thr_hi);
            local_hi = clamp(std::max(thr_ref, last_thr_cmd_) + span, thr_lo, thr_hi);
        }

        // Make sure the search always includes the previous throttle and the reference throttle.
        auto eval_candidate = [&](double u_roll, double u_pitch, double u_thr)
        {
            u_thr = clamp(u_thr, thr_lo, thr_hi);
            Cmd3D dbg;
            const double cost = mpc_use_target_trajectory_
                              ? simulateTrajectoryCost3D(u_roll, u_pitch, u_thr, target_traj, brg_ref_deg, pitch_ref_deg,
                                                         speed_ref, thr_ref, dbg)
                              : simulateLegacyCost3D(u_roll, u_pitch, u_thr, brg_ref_deg, pitch_ref_deg,
                                                     speed_ref, thr_ref, dbg);
            if (cost < best_cost) {
                best_cost = cost;
                best.roll_deg = u_roll;
                best.pitch_deg = u_pitch;
                best.thr = u_thr;
                best.cost = cost;
                best.thr_ref = thr_ref;
                best.speed_ref = speed_ref;
                best.final_speed = dbg.final_speed;
                best.final_dist = dbg.final_dist;
                best.final_closing = dbg.final_closing;
            }
        };

        for (double u_roll = -roll_cmd_max_eff; u_roll <= roll_cmd_max_eff + 1e-9; u_roll += std::max(0.1, mpc_roll_grid_deg_))
        {
            for (double u_pitch = pitch_lo; u_pitch <= pitch_hi + 1e-9; u_pitch += std::max(0.1, mpc_pitch_grid_deg_))
            {
                for (double u_thr = local_lo; u_thr <= local_hi + 1e-9; u_thr += thr_grid)
                {
                    eval_candidate(u_roll, u_pitch, u_thr);
                }
                eval_candidate(u_roll, u_pitch, thr_ref);
                eval_candidate(u_roll, u_pitch, last_thr_cmd_);
            }
        }

        double max_roll_step  = roll_slew_deg_s_  * std::max(0.0, dt_real);
        double max_pitch_step = pitch_slew_deg_s_ * std::max(0.0, dt_real);
        double max_thr_step   = thr_slew_per_s_   * std::max(0.0, dt_real);

        best.roll_deg = clamp(best.roll_deg,
                              prev_roll_cmd_deg_ - max_roll_step,
                              prev_roll_cmd_deg_ + max_roll_step);
        best.pitch_deg = clamp(best.pitch_deg,
                               prev_pitch_cmd_deg_ - max_pitch_step,
                               prev_pitch_cmd_deg_ + max_pitch_step);
        best.pitch_deg = clamp(best.pitch_deg, -pitch_down_max_deg_, +pitch_up_max_deg_);
        best.thr = clamp(best.thr, last_thr_cmd_ - max_thr_step, last_thr_cmd_ + max_thr_step);
        best.thr = clamp(best.thr, thr_lo, thr_hi);

        prev_roll_cmd_deg_ = best.roll_deg;
        prev_pitch_cmd_deg_ = best.pitch_deg;
        last_thr_cmd_ = best.thr;

        if (mpc_thr_debug_) {
            const double psi = psi_ready_ ? psi_deg_used_ : hdg_deg_;
            const double vec_err = wrap180(brg_ref_deg - psi);
            ROS_INFO_THROTTLE(0.5,
                "[MPC3D] mode=%s pred=%s conf=%.2f vecErr=%.1f | roll=%.1f pitch=%.1f thr=%.2f refThr=%.2f Vref=%.1f Vf=%.1f distF=%.1f closeF=%.1f cost=%.1f thrRange=%.2f..%.2f",
                mpc_use_target_trajectory_ ? "TRAJ" : "LEGACY",
                pred_dbg_.model.c_str(), pred_dbg_.confidence, vec_err,
                best.roll_deg, best.pitch_deg, best.thr, best.thr_ref, best.speed_ref,
                best.final_speed, best.final_dist, best.final_closing, best.cost,
                local_lo, local_hi);
        }

        return best;
    }

    // MPC
    Cmd2D computeMpcCmd(double dt_real,
                        const std::vector<MpcStep>& target_traj,
                        double brg_ref_deg,
                        double pitch_ref_deg,
                        double roll_cmd_max_eff)
    {
        double best_cost = std::numeric_limits<double>::infinity();
        Cmd2D best{0.0, pitch_ref_deg};

        const double pitch_lo = -pitch_down_max_deg_;
        const double pitch_hi = +pitch_up_max_deg_;

        for (double u_roll = -roll_cmd_max_eff; u_roll <= roll_cmd_max_eff + 1e-9; u_roll += std::max(0.1, mpc_roll_grid_deg_))
        {
            for (double u_pitch = pitch_lo; u_pitch <= pitch_hi + 1e-9; u_pitch += std::max(0.1, mpc_pitch_grid_deg_))
            {
                double cost = mpc_use_target_trajectory_
                            ? simulateTrajectoryCost(u_roll, u_pitch, target_traj, brg_ref_deg, pitch_ref_deg)
                            : simulateLegacyCost(u_roll, u_pitch, brg_ref_deg, pitch_ref_deg);
                if (cost < best_cost) {
                    best_cost = cost;
                    best.roll_deg  = u_roll;
                    best.pitch_deg = u_pitch;
                }
            }
        }

        double max_roll_step  = roll_slew_deg_s_  * std::max(0.0, dt_real);
        double max_pitch_step = pitch_slew_deg_s_ * std::max(0.0, dt_real);

        best.roll_deg  = clamp(best.roll_deg,
                               prev_roll_cmd_deg_ - max_roll_step,
                               prev_roll_cmd_deg_ + max_roll_step);

        best.pitch_deg = clamp(best.pitch_deg,
                               prev_pitch_cmd_deg_ - max_pitch_step,
                               prev_pitch_cmd_deg_ + max_pitch_step);

        best.pitch_deg = clamp(best.pitch_deg, -pitch_down_max_deg_, +pitch_up_max_deg_);

        prev_roll_cmd_deg_  = best.roll_deg;
        prev_pitch_cmd_deg_ = best.pitch_deg;

        double psi = psi_ready_ ? psi_deg_used_ : hdg_deg_;
        double vec_err = wrap180(brg_ref_deg - psi);

        ROS_INFO_THROTTLE(0.5,
            "[MPC] mode=%s pred=%s conf=%.2f turn=%.1fdeg/s acc=%.2f | vec_err=%.1f brg=%.1f psi=%.1f | pitch_ref=%.1f pitch_cmd=%.1f pitch_meas=%.1f cost=%.2f",
            mpc_use_target_trajectory_ ? "TRAJ" : "LEGACY",
            pred_dbg_.model.c_str(), pred_dbg_.confidence, pred_dbg_.turn_rate_deg_s, pred_dbg_.acc_mps2,
            vec_err, brg_ref_deg, psi,
            pitch_ref_deg, best.pitch_deg, pitch_deg_current_, best_cost);

        return best;
    }

    double getHunterSpeedForMpc() const
    {
        // Use the measured current speed.  The previous 12 m/s floor made the MPC
        // believe the hunter was faster than it really was and encouraged crossing
        // /orbiting the follow point.  Stall protection is handled separately.
        double v = mpc_cruise_speed_mps_;
        if (h_vel_f_ready_) v = std::hypot(h_vn_f_, h_ve_f_);
        else if (h_vel_ready_) v = h_speed_mps_;
        const double vmax = std::max(3.0, 1.20 * mpc_max_safe_speed_mps_);
        return clamp(v, 2.0, vmax);
    }


    double simulateTrajectoryCost3D(double u_roll,
                                    double u_pitch,
                                    double u_thr,
                                    const std::vector<MpcStep>& target_traj,
                                    double brg_ref,
                                    double pitch_ref,
                                    double speed_ref,
                                    double thr_ref,
                                    Cmd3D& dbg)
    {
        if (target_traj.empty()) {
            return simulateLegacyCost3D(u_roll, u_pitch, u_thr, brg_ref, pitch_ref, speed_ref, thr_ref, dbg);
        }

        const double g = 9.80665;
        double V = getHunterSpeedForMpc();
        const double dt = std::max(0.01, mpc_dt_);
        const int N = std::min<int>(std::max(1, mpc_N_), static_cast<int>(target_traj.size()));

        double course_rad = deg2rad(psi_ready_ ? psi_deg_used_ : hdg_deg_);
        double pitch_sim = pitch_deg_current_;
        double hN = 0.0;
        double hE = 0.0;
        double hAlt = h_rel_alt_;
        double cost = 0.0;

        const double droll  = u_roll  - prev_roll_cmd_deg_;
        const double dpitch = u_pitch - prev_pitch_cmd_deg_;
        const double dthr   = u_thr   - last_thr_cmd_;

        cost += mpc_r_droll_  * droll  * droll;
        cost += mpc_r_dpitch_ * dpitch * dpitch;
        cost += mpc_r_dthr_   * dthr   * dthr;
        cost += mpc_r_pitch_ref_ * (u_pitch - pitch_ref) * (u_pitch - pitch_ref);
        cost += mpc_q_thr_ref_   * (u_thr - thr_ref) * (u_thr - thr_ref);
        cost += mpc_r_roll_  * u_roll  * u_roll;
        cost += mpc_r_pitch_ * u_pitch * u_pitch;
        cost += mpc_r_thr_   * (u_thr - mpc_thr_trim_) * (u_thr - mpc_thr_trim_);

        for (int k = 0; k < N; ++k)
        {
            const double roll_rad = deg2rad(clamp(u_roll, -75.0, 75.0));
            const double turn_rate_rad_s = mpc_turn_model_scale_ * (g * std::tan(roll_rad) / std::max(1.0, V));
            course_rad += turn_rate_rad_s * dt;
            const double course_deg = wrap360(rad2deg(course_rad));

            pitch_sim += mpc_model_kp_ * (u_pitch - pitch_sim) * dt;
            pitch_sim = clamp(pitch_sim, -pitch_down_max_deg_, +pitch_up_max_deg_);

            // Airspeed/groundspeed surrogate model. This is intentionally simple and robust:
            // throttle accelerates, drag pulls speed toward cruise, and climb consumes speed.
            const double climb_load = std::max(0.0, std::sin(deg2rad(pitch_sim)));
            const double vdot = mpc_model_kv_thr_  * (u_thr - mpc_thr_trim_)
                              - mpc_model_kv_drag_ * (V - mpc_cruise_speed_mps_)
                              - mpc_model_kv_pitch_ * climb_load;
            V += vdot * dt;
            V = clamp(V, 0.5 * mpc_min_safe_speed_mps_, 1.20 * mpc_max_safe_speed_mps_);

            const double hVn = V * std::cos(course_rad);
            const double hVe = V * std::sin(course_rad);
            hN += hVn * dt;
            hE += hVe * dt;
            hAlt += mpc_alt_rate_scale_ * V * std::sin(deg2rad(pitch_sim)) * dt;

            const MpcStep& ref = target_traj[k];
            const double eN = ref.relN - hN;
            const double eE = ref.relE - hE;
            const double dist = std::hypot(eN, eE);
            const double desired_brg = wrap360(rad2deg(std::atan2(eE, eN)));
            const double err_los = wrap180(desired_brg - course_deg);
            const double err_alt = ref.relAlt - hAlt;

            double closing = 0.0;
            if (dist > 1e-3) {
                const double uN = eN / dist;
                const double uE = eE / dist;
                closing = (hVn - ref.tarVn) * uN + (hVe - ref.tarVe) * uE;
            }
            const double desired_closing = formation_hold_active_ ? 0.0 : desiredClosingByDistance(dist);
            const double err_closing = desired_closing - closing;
            const double err_speed = speed_ref - V;

            const double min_margin = std::max(0.0, mpc_min_safe_speed_mps_ - V);
            const double max_margin = std::max(0.0, V - mpc_max_safe_speed_mps_);
            const double overshoot = std::max(0.0, closing - desired_closing - thr_overshoot_margin_mps_);

            cost += mpc_q_los_       * err_los * err_los
                  + mpc_q_track_pos_ * dist * dist
                  + mpc_q_alt_traj_  * err_alt * err_alt
                  + mpc_q_closing_   * err_closing * err_closing
                  + mpc_q_speed_     * err_speed * err_speed
                  + mpc_q_speed_safety_ * (min_margin * min_margin + max_margin * max_margin)
                  + mpc_q_overshoot_ * overshoot * overshoot
                  + cameraYawCost(ref, hN, hE, course_deg);

            if (k == N - 1) {
                cost += mpc_q_terminal_pos_   * dist * dist
                      + mpc_q_terminal_los_   * err_los * err_los
                      + mpc_q_speed_terminal_ * err_speed * err_speed;
                dbg.final_speed = V;
                dbg.final_dist = dist;
                dbg.final_closing = closing;
            }
        }

        return cost;
    }

    double simulateLegacyCost3D(double u_roll,
                                double u_pitch,
                                double u_thr,
                                double brg_ref,
                                double pitch_ref,
                                double speed_ref,
                                double thr_ref,
                                Cmd3D& dbg)
    {
        double psi = psi_ready_ ? psi_deg_used_ : hdg_deg_;
        double hdg_sim = psi;
        double pitch_sim = pitch_deg_current_;
        double V = getHunterSpeedForMpc();
        double cost = 0.0;

        const double droll  = u_roll  - prev_roll_cmd_deg_;
        const double dpitch = u_pitch - prev_pitch_cmd_deg_;
        const double dthr   = u_thr   - last_thr_cmd_;

        cost += mpc_r_droll_  * droll  * droll;
        cost += mpc_r_dpitch_ * dpitch * dpitch;
        cost += mpc_r_dthr_   * dthr   * dthr;
        cost += mpc_r_pitch_ref_ * (u_pitch - pitch_ref) * (u_pitch - pitch_ref);
        cost += mpc_q_thr_ref_   * (u_thr - thr_ref) * (u_thr - thr_ref);
        cost += mpc_r_roll_  * u_roll  * u_roll;
        cost += mpc_r_pitch_ * u_pitch * u_pitch;
        cost += mpc_r_thr_   * (u_thr - mpc_thr_trim_) * (u_thr - mpc_thr_trim_);

        const double dt = std::max(0.01, mpc_dt_);
        for (int k = 0; k < std::max(1, mpc_N_); ++k)
        {
            const double roll_rad = deg2rad(clamp(u_roll, -75.0, 75.0));
            const double turn_rate_deg_s = rad2deg(mpc_turn_model_scale_ * (9.80665 * std::tan(roll_rad) / std::max(1.0, V)));
            hdg_sim = wrap360(hdg_sim + turn_rate_deg_s * dt);
            pitch_sim += mpc_model_kp_ * (u_pitch - pitch_sim) * dt;
            pitch_sim = clamp(pitch_sim, -pitch_down_max_deg_, +pitch_up_max_deg_);

            const double climb_load = std::max(0.0, std::sin(deg2rad(pitch_sim)));
            const double vdot = mpc_model_kv_thr_  * (u_thr - mpc_thr_trim_)
                              - mpc_model_kv_drag_ * (V - mpc_cruise_speed_mps_)
                              - mpc_model_kv_pitch_ * climb_load;
            V += vdot * dt;
            V = clamp(V, 0.5 * mpc_min_safe_speed_mps_, 1.20 * mpc_max_safe_speed_mps_);

            const double err_vec   = wrap180(brg_ref - hdg_sim);
            const double err_pitch = pitch_ref - pitch_sim;
            const double err_speed = speed_ref - V;
            const double min_margin = std::max(0.0, mpc_min_safe_speed_mps_ - V);
            const double max_margin = std::max(0.0, V - mpc_max_safe_speed_mps_);

            cost += mpc_q_vec_   * err_vec   * err_vec
                  + mpc_q_pitch_ * err_pitch * err_pitch
                  + mpc_q_speed_ * err_speed * err_speed
                  + mpc_q_speed_safety_ * (min_margin * min_margin + max_margin * max_margin);

            if (k == std::max(1, mpc_N_) - 1) {
                dbg.final_speed = V;
                dbg.final_dist = 0.0;
                dbg.final_closing = 0.0;
            }
        }
        return cost;
    }

    double simulateTrajectoryCost(double u_roll,
                                  double u_pitch,
                                  const std::vector<MpcStep>& target_traj,
                                  double brg_ref,
                                  double pitch_ref)
    {
        if (target_traj.empty()) {
            return simulateLegacyCost(u_roll, u_pitch, brg_ref, pitch_ref);
        }

        const double g = 9.80665;
        const double V = getHunterSpeedForMpc();
        const double dt = std::max(0.01, mpc_dt_);
        const int N = std::min<int>(std::max(1, mpc_N_), static_cast<int>(target_traj.size()));

        double course_rad = deg2rad(psi_ready_ ? psi_deg_used_ : hdg_deg_);
        double pitch_sim = pitch_deg_current_;
        double hN = 0.0;
        double hE = 0.0;
        double hAlt = h_rel_alt_;
        double cost = 0.0;

        const double droll  = u_roll  - prev_roll_cmd_deg_;
        const double dpitch = u_pitch - prev_pitch_cmd_deg_;
        cost += mpc_r_droll_  * droll  * droll;
        cost += mpc_r_dpitch_ * dpitch * dpitch;
        cost += mpc_r_pitch_ref_ * (u_pitch - pitch_ref) * (u_pitch - pitch_ref);

        // Keep commands physically reasonable.
        cost += mpc_r_roll_  * u_roll  * u_roll;
        cost += mpc_r_pitch_ * u_pitch * u_pitch;

        const double roll_rad = deg2rad(clamp(u_roll, -75.0, 75.0));
        const double turn_rate_rad_s = mpc_turn_model_scale_ * (g * std::tan(roll_rad) / std::max(1.0, V));

        for (int k = 0; k < N; ++k)
        {
            course_rad += turn_rate_rad_s * dt;
            const double course_deg = wrap360(rad2deg(course_rad));

            pitch_sim += mpc_model_kp_ * (u_pitch - pitch_sim) * dt;
            pitch_sim = clamp(pitch_sim, -pitch_down_max_deg_, +pitch_up_max_deg_);

            const double hVn = V * std::cos(course_rad);
            const double hVe = V * std::sin(course_rad);
            hN += hVn * dt;
            hE += hVe * dt;

            // Pitch angle is not exactly flight-path angle, so scale the altitude model.
            hAlt += mpc_alt_rate_scale_ * V * std::sin(deg2rad(pitch_sim)) * dt;

            const MpcStep& ref = target_traj[k];
            const double eN = ref.relN - hN;
            const double eE = ref.relE - hE;
            const double dist = std::hypot(eN, eE);

            const double desired_brg = wrap360(rad2deg(std::atan2(eE, eN)));
            const double err_los = wrap180(desired_brg - course_deg);
            const double err_alt = ref.relAlt - hAlt;

            double closing = 0.0;
            if (dist > 1e-3) {
                const double uN = eN / dist;
                const double uE = eE / dist;
                closing = (hVn - ref.tarVn) * uN + (hVe - ref.tarVe) * uE;
            }
            const double desired_closing = formation_hold_active_ ? 0.0 : desiredClosingByDistance(dist);
            const double err_closing = desired_closing - closing;

            cost += mpc_q_los_       * err_los * err_los
                  + mpc_q_track_pos_ * dist * dist
                  + mpc_q_alt_traj_  * err_alt * err_alt
                  + mpc_q_closing_   * err_closing * err_closing
                  + cameraYawCost(ref, hN, hE, course_deg);

            if (k == N - 1) {
                cost += mpc_q_terminal_pos_ * dist * dist
                      + mpc_q_terminal_los_ * err_los * err_los;
            }
        }

        return cost;
    }

    double simulateLegacyCost(double u_roll, double u_pitch, double brg_ref, double pitch_ref)
    {
        double psi = psi_ready_ ? psi_deg_used_ : hdg_deg_;

        double hdg_sim   = psi;
        double pitch_sim = pitch_deg_current_;
        double cost      = 0.0;

        double droll  = u_roll  - prev_roll_cmd_deg_;
        double dpitch = u_pitch - prev_pitch_cmd_deg_;
        cost += mpc_r_droll_  * droll  * droll;
        cost += mpc_r_dpitch_ * dpitch * dpitch;

        cost += mpc_r_pitch_ref_ * (u_pitch - pitch_ref) * (u_pitch - pitch_ref);

        for (int k=0; k<mpc_N_; ++k)
        {
            hdg_sim   = wrap360(hdg_sim + mpc_model_kh_ * u_roll * mpc_dt_);
            pitch_sim += mpc_model_kp_ * (u_pitch - pitch_sim) * mpc_dt_;

            double err_vec   = wrap180(brg_ref - hdg_sim);
            double err_pitch = pitch_ref - pitch_sim;

            cost += mpc_q_vec_   * err_vec   * err_vec
                  + mpc_q_pitch_ * err_pitch * err_pitch
                  + mpc_r_roll_  * u_roll    * u_roll
                  + mpc_r_pitch_ * u_pitch   * u_pitch;
        }
        return cost;
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "hybrid_chase_part3_best_of_both_visson");
    HybridChasePart3 node;
    node.run();
    return 0;
}
