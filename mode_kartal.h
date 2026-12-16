#pragma once

#include "mode.h"

#include <AP_Common/Location.h>
#include <AP_Param/AP_Param.h>
#include <stdint.h>

// Runtime-configurable KARTAL mode.
//
// The guidance/controller runs inside ArduPlane and writes directly to
// nav_roll_cd, nav_pitch_cd and the throttle output. ROS RC override is not used.
// Smooth-precision build: L1 supplies lateral guidance while the lightweight
// 10 Hz MPC controls the LOS/dive pitch trajectory.
//
// IMPORTANT:
//   Register ModeKartal::var_info in Plane's parameter table with prefix "KRTL_"
//   so these values are visible through MAVLink/MAVROS and Mission Planner.
//
// Intended for a safe QR/pass-through demonstration with controlled recovery;
// not for physical impact.
class ModeKartal : public Mode {
public:
    ModeKartal();

    Number mode_number() const override { return Number::KARTAL; }
    const char *name()  const override { return "KARTAL"; }
    const char *name4() const override { return "KRTL"; }

    void update() override;

    // This is a fully autonomous navigation/throttle mode. These flags make
    // ArduPlane apply the normal automatic-throttle safety and slew paths.
    bool does_auto_navigation() const override { return true; }
    bool does_auto_throttle() const override { return true; }

    // Register this table as a Plane subgroup using the prefix KRTL_.
    static const AP_Param::GroupInfo var_info[];

    // Parameters with no extra subgroup prefix: KRTL_LAT, KRTL_LON, ...
    class MissionParams {
    public:
        MissionParams();
        static const AP_Param::GroupInfo var_info[];

        AP_Int32 target_lat_e7;       // latitude * 1e7
        AP_Int32 target_lon_e7;       // longitude * 1e7
        AP_Int8  command;             // 0:none, 1:recover, 2:FBWA, 3:AUTO, 4:restart NAV
        AP_Float trigger_dist_m;
        AP_Float start_alt_min_m;
        AP_Float floor_alt_m;
        AP_Float floor_margin_m;
        AP_Int8  skip_prealign;

        AP_Float dive_pitch_deg;
        AP_Float dive_throttle;
        AP_Int8  dive_time_enable;
        AP_Float dive_time_max_s;

        AP_Float recover_pitch_deg;
        AP_Float recover_throttle;
        AP_Float recover_time_s;

        AP_Float limit_roll_deg;
        AP_Float limit_pitch_up_deg;
        AP_Float limit_pitch_down_deg;
    } mission;

    // KRTL_NAV_* parameters.
    class NavParams {
    public:
        NavParams();
        static const AP_Param::GroupInfo var_info[];

        AP_Int8  mpc_enable;
        AP_Float throttle;
        AP_Int8  alt_hold_enable;
        AP_Float alt_target_m;       // <0: lock current relative altitude on mode entry
        AP_Float alt_kp_pitch;
        AP_Float pitch_ref_deg;
        AP_Float pitch_min_deg;
        AP_Float pitch_max_deg;
        AP_Float roll_max_deg;
        AP_Float roll_grid_deg;
        AP_Float pitch_grid_deg;

        // Legacy L1 fallback settings when mpc_enable == 0.
        AP_Int8  l1_enable;
        AP_Int8  assist_enable;
        AP_Float assist_kp_roll;
        AP_Float assist_roll_max_deg;
        AP_Float assist_blend;
        AP_Float fallback_throttle;
    } nav;

    // KRTL_PRE_* parameters.
    class PreAlignParams {
    public:
        PreAlignParams();
        static const AP_Param::GroupInfo var_info[];

        AP_Int8  mpc_enable;
        AP_Float heading_tolerance_deg;
        AP_Float timeout_s;

        // Legacy fallback values.
        AP_Float legacy_kp_roll;
        AP_Float legacy_roll_max_deg;

        AP_Float throttle;
        AP_Float pitch_ref_deg;
        AP_Float pitch_min_deg;
        AP_Float pitch_max_deg;
        AP_Float roll_max_deg;
        AP_Float roll_grid_deg;
        AP_Float pitch_grid_deg;
    } pre;

    // KRTL_LOS_* parameters.
    class LosParams {
    public:
        LosParams();
        static const AP_Param::GroupInfo var_info[];

        AP_Int8  enable;
        AP_Float target_alt_m;
        AP_Float pitch_min_down_deg;
        AP_Float pitch_max_down_deg;
        AP_Float blend;
        AP_Float filter_alpha;
    } los;

    // KRTL_EST_* parameters.
    class EstimatorParams {
    public:
        EstimatorParams();
        static const AP_Param::GroupInfo var_info[];

        AP_Float default_speed_mps;
        AP_Float min_speed_mps;
        AP_Float max_speed_mps;
        AP_Float filter_alpha;
    } estimator;

    // KRTL_MPC_* parameters.
    class MpcParams {
    public:
        MpcParams();
        static const AP_Param::GroupInfo var_info[];

        AP_Int8  vector_filter_enable;
        AP_Float vector_filter_alpha;

        AP_Int16 horizon_steps;
        AP_Float dt_s;

        AP_Float q_vector;
        AP_Float q_cross_track;
        AP_Float q_pitch;
        AP_Float q_terminal;
        AP_Float q_floor;

        AP_Float r_roll;
        AP_Float r_pitch;
        AP_Float r_delta_roll;
        AP_Float r_delta_pitch;
        AP_Float r_pitch_reference;

        AP_Float model_kr;
        AP_Float model_kp;

        AP_Float roll_command_max_deg;
        AP_Float roll_grid_deg;
        AP_Float pitch_grid_deg;
        AP_Float pitch_min_down_deg;
        AP_Float pitch_max_down_deg;

        AP_Float roll_slew_deg_s;
        AP_Float pitch_slew_deg_s;
        AP_Float command_filter_alpha;
        AP_Float roll_deadband_deg;
        AP_Float pitch_deadband_deg;
    } mpc;

protected:
    bool _enter() override;
    void _exit() override;

private:
    enum class Phase : uint8_t {
        NAVIGATE = 0,
        PRE_ALIGN,
        DIVE,
        RECOVER,
        DONE
    };

    struct Cmd2D {
        float roll_deg;
        float pitch_deg;
    };

    struct CmdLimits {
        float roll_lo_deg;
        float roll_hi_deg;
        float roll_step_deg;
        float pitch_lo_deg;
        float pitch_hi_deg;
        float pitch_step_deg;
    };

    // Safety-critical values are copied at KARTAL entry. GUI changes made during
    // KARTAL are therefore applied on the next run, not halfway through recovery.
    struct ActiveDiveConfig {
        float floor_alt_m{35.0f};
        float floor_margin_m{4.0f};
        float dive_pitch_deg{-45.0f};
        float dive_throttle{0.90f};
        bool  time_limit_enable{false};
        uint32_t max_time_ms{12000U};
        float recover_pitch_deg{22.0f};
        float recover_throttle{0.85f};
        uint32_t recover_time_ms{4500U};
    } active;

    Phase phase_{Phase::DONE};

    uint32_t phase_start_ms_{0};
    uint32_t dive_start_ms_{0};
    uint32_t recover_start_ms_{0};
    uint32_t last_ctrl_ms_{0};
    uint32_t last_log_ms_{0};
    uint32_t last_target_notice_ms_{0};

    Location target_loc_{};
    int32_t cached_target_lat_e7_{0};
    int32_t cached_target_lon_e7_{0};
    bool target_valid_{false};

    bool  vec_init_{false};
    float brg_f_deg_{0.0f};

    bool  pitch_ref_init_{false};
    float pitch_ref_f_deg_{-45.0f};

    float prev_roll_cmd_deg_{0.0f};
    float prev_pitch_cmd_deg_{-45.0f};

    float nav_alt_lock_m_{0.0f};

    // Speed estimator state.
    bool     estimator_init_{false};
    Location prev_est_loc_{};
    uint32_t prev_est_ms_{0};
    float    ground_speed_mps_{19.0f};
    float    vertical_speed_mps_{0.0f};
    bool     ground_speed_ready_{false};
    bool     vertical_speed_ready_{false};

    // Parameter/runtime helpers.
    bool refresh_target_from_parameters(bool force);
    bool valid_target_e7(int32_t lat_e7, int32_t lon_e7) const;
    void latch_active_dive_config();
    bool handle_runtime_command();

    void init_runtime_state();
    void enter_phase(Phase p);
    void reset_control_memory(float pitch_ref_deg);

    void handle_navigate();
    void handle_nav_mpc(float dist_h_m);
    void handle_nav_l1_fallback(float dist_h_m);
    void handle_pre_align();
    void handle_pre_align_mpc();
    void handle_pre_align_legacy();
    void handle_dive();
    void handle_recover();

    void update_estimates();
    float estimated_ground_speed_mps() const;
    float nav_pitch_ref_deg() const;

    float compute_los_pitch_ref_at(float rel_alt_m, float dist_h_m) const;
    float compute_los_pitch_ref(float dist_h_m) const;

    Cmd2D compute_nav_mpc_cmd(float dt_s, float pitch_ref_deg);
    Cmd2D compute_pre_align_mpc_cmd(float dt_s);
    Cmd2D compute_dive_mpc_cmd(float dt_s, float dist_h_m);
    Cmd2D condition_cmd(Cmd2D best,
                        float dt_s,
                        float pitch_ref_deg,
                        const CmdLimits &lim,
                        bool down_only_pitch);

    float simulate_cost(float u_roll_deg,
                        float u_pitch_deg,
                        float pitch_ref_current_deg,
                        bool use_los_pitch_prediction) const;

    int mpc_horizon_steps() const;
    float mpc_dt_seconds() const;

    float distance_to_target_m() const;
    float bearing_to_target_deg() const;
    float heading_deg() const;
    float roll_deg_current() const;
    float pitch_deg_current() const;
    float rel_alt_home_m() const;
    bool  floor_hit_relalt() const;

    float wrap180(float a_deg) const;
    float wrap360(float a_deg) const;
    float lpf(float y_prev, float x, float alpha) const;
    float lpf_angle_deg(float y_prev_deg, float x_deg, float alpha) const;

    void set_nav_roll_deg(float roll_deg);
    void set_nav_pitch_deg(float pitch_deg);
    void set_throttle_01(float thr01);
    void send_log_throttled(const char *fmt, ...);
};
