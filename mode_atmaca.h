#pragma once

#include "mode.h"
#include <GCS_MAVLink/GCS_MAVLink.h>

class ModeAtmaca : public Mode
{
public:
    ModeAtmaca();

    Number mode_number() const override { return Number::ATMACA; }
    const char *name() const override { return "ATMACA"; }
    const char *name4() const override { return "ATMC"; }

    void update() override;
    void run() override;

    // Throttle is generated directly inside this mode.
    // Keeping this false prevents auto-throttle suppression on mode entry.
    bool does_auto_throttle() const override { return false; }
    bool does_auto_navigation() const override { return false; }

    void handle_follow_target(const mavlink_message_t &msg);

    static const AP_Param::GroupInfo var_info[];

protected:
    bool _enter() override;
    void _exit() override;
    bool _pre_arm_checks(size_t, char *) const override { return true; }

private:
    struct TargetData {
        bool valid = false;
        uint32_t last_rx_ms = 0;

        int32_t lat_e7 = 0;
        int32_t lon_e7 = 0;
        float alt_msl_m = 0.0f;

        bool velocity_valid = false;
        float vel_n_mps = 0.0f;
        float vel_e_mps = 0.0f;
        float vel_d_mps = 0.0f;

        bool acceleration_valid = false;
        float acc_n_mps2 = 0.0f;
        float acc_e_mps2 = 0.0f;
        float acc_d_mps2 = 0.0f;

        bool relative_alt_valid = false;
        float relative_alt_m = 0.0f;
    };

    // Parameters: ATM_*
    AP_Float control_rate_hz;
    AP_Float target_timeout_s;

    AP_Float altitude_offset_m;
    AP_Float follow_distance_m;
    AP_Float stop_distance_m;

    AP_Float roll_gain;
    AP_Float altitude_pitch_gain;
    AP_Float bearing_deadband_deg;

    AP_Float roll_max_deg;
    AP_Float pitch_up_max_deg;
    AP_Float pitch_down_max_deg;

    AP_Float roll_slew_deg_s;
    AP_Float pitch_slew_deg_s;

    AP_Float throttle_min;
    AP_Float throttle_max;
    AP_Float throttle_cruise;
    AP_Float throttle_slew_s;

    AP_Float desired_closing_far_mps;
    AP_Float desired_closing_near_mps;
    AP_Float closing_far_distance_m;
    AP_Float closing_near_distance_m;

    AP_Float lead_gain;
    AP_Float lead_min_s;
    AP_Float lead_max_s;

    AP_Int8 debug_enable;

    TargetData target;

    bool bearing_filter_valid = false;
    float bearing_filtered_deg = 0.0f;

    float roll_cmd_deg = 0.0f;
    float pitch_cmd_deg = 0.0f;
    float throttle_cmd = 0.65f;

    uint32_t last_control_ms = 0;
    uint32_t last_debug_ms = 0;
    uint32_t last_stale_ms = 0;

    static float clampf(float value, float low, float high);
    static float deg_to_rad(float degree);
    static float rad_to_deg(float radian);
    static float wrap_180(float degree);
    static float wrap_360(float degree);
    static float angle_lpf(float previous, float input, float alpha);
    static float smoothstep01(float value);
    static float lerpf(float a, float b, float ratio);

    static void delta_ne_m(
        int32_t lat1_e7,
        int32_t lon1_e7,
        int32_t lat2_e7,
        int32_t lon2_e7,
        float &north_m,
        float &east_m);

    bool target_fresh(uint32_t now_ms) const;
    float desired_closing_speed(float distance_m) const;
    float throttle_cap(float distance_m) const;

    void apply_command(float roll_deg, float pitch_deg, float throttle);
    void safe_hold(uint32_t now_ms, const char *reason);
};
