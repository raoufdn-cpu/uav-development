#include "Plane.h"
#include "mode_atmaca.h"

#include <cmath>
#include <cstring>

static constexpr uint8_t ATMACA_CAP_POSITION = 1U << 0;
static constexpr uint8_t ATMACA_CAP_VELOCITY = 1U << 1;
static constexpr uint8_t ATMACA_CAP_ACCEL    = 1U << 2;

static constexpr uint32_t ATMACA_CUSTOM_MAGIC = 0x41544D43U; // "ATMC"
static constexpr float ATMACA_PI = 3.14159265358979323846f;
static constexpr float ATMACA_EARTH_RADIUS_M = 6371000.0f;

const AP_Param::GroupInfo ModeAtmaca::var_info[] = {
    AP_GROUPINFO("RATE",     1,  ModeAtmaca, control_rate_hz,            20.0f),
    AP_GROUPINFO("TMO",      2,  ModeAtmaca, target_timeout_s,            1.0f),

    AP_GROUPINFO("ALT_OFF",  3,  ModeAtmaca, altitude_offset_m,           0.0f),
    AP_GROUPINFO("FOLLOW",   4,  ModeAtmaca, follow_distance_m,          35.0f),
    AP_GROUPINFO("STOP",     5,  ModeAtmaca, stop_distance_m,             6.0f),

    AP_GROUPINFO("KROLL",    6,  ModeAtmaca, roll_gain,                   1.15f),
    AP_GROUPINFO("KALT",     7,  ModeAtmaca, altitude_pitch_gain,         0.60f),
    AP_GROUPINFO("DEAD",     8,  ModeAtmaca, bearing_deadband_deg,        3.0f),

    AP_GROUPINFO("RMAX",     9,  ModeAtmaca, roll_max_deg,                42.0f),
    AP_GROUPINFO("PUP",      10, ModeAtmaca, pitch_up_max_deg,            15.0f),
    AP_GROUPINFO("PDN",      11, ModeAtmaca, pitch_down_max_deg,          15.0f),

    AP_GROUPINFO("RSLW",     12, ModeAtmaca, roll_slew_deg_s,             90.0f),
    AP_GROUPINFO("PSLW",     13, ModeAtmaca, pitch_slew_deg_s,            55.0f),

    AP_GROUPINFO("TMIN",     14, ModeAtmaca, throttle_min,                 0.45f),
    AP_GROUPINFO("TMAX",     15, ModeAtmaca, throttle_max,                 0.92f),
    AP_GROUPINFO("TCRUISE",  16, ModeAtmaca, throttle_cruise,              0.68f),
    AP_GROUPINFO("TSLW",     17, ModeAtmaca, throttle_slew_s,              0.55f),

    AP_GROUPINFO("CLS_FAR",  18, ModeAtmaca, desired_closing_far_mps,      8.0f),
    AP_GROUPINFO("CLS_NEAR", 19, ModeAtmaca, desired_closing_near_mps,     0.8f),
    AP_GROUPINFO("DIST_FAR", 20, ModeAtmaca, closing_far_distance_m,      140.0f),
    AP_GROUPINFO("DIST_NEAR",21, ModeAtmaca, closing_near_distance_m,      25.0f),

    AP_GROUPINFO("LEAD_GAIN",22, ModeAtmaca, lead_gain,                     0.8f),
    AP_GROUPINFO("LEAD_MIN", 23, ModeAtmaca, lead_min_s,                    0.4f),
    AP_GROUPINFO("LEAD_MAX", 24, ModeAtmaca, lead_max_s,                    4.0f),

    AP_GROUPINFO("DBG",      25, ModeAtmaca, debug_enable,                  1),

    AP_GROUPEND
};

ModeAtmaca::ModeAtmaca() :
    Mode()
{
    AP_Param::setup_object_defaults(this, var_info);
}

float ModeAtmaca::clampf(float value, float low, float high)
{
    return MIN(high, MAX(low, value));
}

float ModeAtmaca::deg_to_rad(float degree)
{
    return degree * ATMACA_PI / 180.0f;
}

float ModeAtmaca::rad_to_deg(float radian)
{
    return radian * 180.0f / ATMACA_PI;
}

float ModeAtmaca::wrap_180(float degree)
{
    degree = fmodf(degree + 180.0f, 360.0f);
    if (degree < 0.0f) {
        degree += 360.0f;
    }
    return degree - 180.0f;
}

float ModeAtmaca::wrap_360(float degree)
{
    degree = fmodf(degree, 360.0f);
    if (degree < 0.0f) {
        degree += 360.0f;
    }
    return degree;
}

float ModeAtmaca::angle_lpf(float previous, float input, float alpha)
{
    return wrap_360(previous + clampf(alpha, 0.0f, 1.0f) *
                    wrap_180(input - previous));
}

float ModeAtmaca::smoothstep01(float value)
{
    const float x = clampf(value, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}

float ModeAtmaca::lerpf(float a, float b, float ratio)
{
    return a + (b - a) * ratio;
}

void ModeAtmaca::delta_ne_m(
    int32_t lat1_e7,
    int32_t lon1_e7,
    int32_t lat2_e7,
    int32_t lon2_e7,
    float &north_m,
    float &east_m)
{
    const float lat1_deg = static_cast<float>(lat1_e7) * 1.0e-7f;
    const float lat2_deg = static_cast<float>(lat2_e7) * 1.0e-7f;
    const float lon1_deg = static_cast<float>(lon1_e7) * 1.0e-7f;
    const float lon2_deg = static_cast<float>(lon2_e7) * 1.0e-7f;

    const float lat1_rad = deg_to_rad(lat1_deg);
    const float dlat_rad = deg_to_rad(lat2_deg - lat1_deg);
    const float dlon_rad = deg_to_rad(lon2_deg - lon1_deg);

    north_m = dlat_rad * ATMACA_EARTH_RADIUS_M;
    east_m = dlon_rad * ATMACA_EARTH_RADIUS_M * cosf(lat1_rad);
}

bool ModeAtmaca::_enter()
{
    bearing_filter_valid = false;
    roll_cmd_deg = 0.0f;
    pitch_cmd_deg = 0.0f;
    throttle_cmd = clampf(
        throttle_cruise.get(),
        throttle_min.get(),
        throttle_max.get());

    last_control_ms = 0;
    last_debug_ms = 0;
    last_stale_ms = 0;

    plane.nav_roll_cd = 0;
    plane.nav_pitch_cd = 0;

    plane.gcs().send_text(
        MAV_SEVERITY_INFO,
        "ATMACA V2 ACTIVE");

    return true;
}

void ModeAtmaca::_exit()
{
    plane.gcs().send_text(
        MAV_SEVERITY_INFO,
        "ATMACA V2 EXIT");
}

void ModeAtmaca::run()
{
    // Feed ArduPlane's internal fixed-wing attitude controllers.
    plane.stabilize_roll();
    plane.stabilize_pitch();
    plane.stabilize_yaw();

    // Direct normalized throttle command: 0..100 percent.
    SRV_Channels::set_output_scaled(
        SRV_Channel::k_throttle,
        clampf(throttle_cmd, 0.0f, 1.0f) * 100.0f);
}

void ModeAtmaca::handle_follow_target(const mavlink_message_t &msg)
{
    mavlink_follow_target_t packet {};
    mavlink_msg_follow_target_decode(&msg, &packet);

    if ((packet.est_capabilities & ATMACA_CAP_POSITION) == 0U) {
        return;
    }

    if (packet.lat < -900000000 ||
        packet.lat >  900000000 ||
        packet.lon < -1800000000 ||
        packet.lon >  1800000000 ||
        !std::isfinite(packet.alt)) {
        return;
    }

    target.valid = true;
    target.last_rx_ms = AP_HAL::millis();

    target.lat_e7 = packet.lat;
    target.lon_e7 = packet.lon;
    target.alt_msl_m = packet.alt;

    target.velocity_valid =
        (packet.est_capabilities & ATMACA_CAP_VELOCITY) != 0U &&
        std::isfinite(packet.vel[0]) &&
        std::isfinite(packet.vel[1]) &&
        std::isfinite(packet.vel[2]);

    if (target.velocity_valid) {
        target.vel_n_mps = packet.vel[0];
        target.vel_e_mps = packet.vel[1];
        target.vel_d_mps = packet.vel[2];
    } else {
        target.vel_n_mps = 0.0f;
        target.vel_e_mps = 0.0f;
        target.vel_d_mps = 0.0f;
    }

    target.acceleration_valid =
        (packet.est_capabilities & ATMACA_CAP_ACCEL) != 0U &&
        std::isfinite(packet.acc[0]) &&
        std::isfinite(packet.acc[1]) &&
        std::isfinite(packet.acc[2]);

    if (target.acceleration_valid) {
        target.acc_n_mps2 = clampf(packet.acc[0], -8.0f, 8.0f);
        target.acc_e_mps2 = clampf(packet.acc[1], -8.0f, 8.0f);
        target.acc_d_mps2 = clampf(packet.acc[2], -8.0f, 8.0f);
    } else {
        target.acc_n_mps2 = 0.0f;
        target.acc_e_mps2 = 0.0f;
        target.acc_d_mps2 = 0.0f;
    }

    const uint32_t magic =
        static_cast<uint32_t>(packet.custom_state >> 32);

    if (magic == ATMACA_CUSTOM_MAGIC) {
        const uint32_t altitude_bits =
            static_cast<uint32_t>(
                packet.custom_state & 0xFFFFFFFFULL);

        int32_t altitude_cm = 0;
        std::memcpy(
            &altitude_cm,
            &altitude_bits,
            sizeof(altitude_cm));

        target.relative_alt_m =
            static_cast<float>(altitude_cm) * 0.01f;

        target.relative_alt_valid = true;
    } else {
        target.relative_alt_valid = false;
        target.relative_alt_m = 0.0f;
    }
}

bool ModeAtmaca::target_fresh(uint32_t now_ms) const
{
    if (!target.valid) {
        return false;
    }

    const uint32_t timeout_ms =
        static_cast<uint32_t>(
            MAX(0.1f, target_timeout_s.get()) * 1000.0f);

    return (now_ms - target.last_rx_ms) <= timeout_ms;
}

float ModeAtmaca::desired_closing_speed(float distance_m) const
{
    const float near_distance =
        MAX(1.0f, closing_near_distance_m.get());

    const float far_distance =
        MAX(near_distance + 1.0f,
            closing_far_distance_m.get());

    if (distance_m <= near_distance) {
        return MAX(0.0f, desired_closing_near_mps.get());
    }

    if (distance_m >= far_distance) {
        return MAX(0.0f, desired_closing_far_mps.get());
    }

    const float ratio = smoothstep01(
        (distance_m - near_distance) /
        (far_distance - near_distance));

    return lerpf(
        MAX(0.0f, desired_closing_near_mps.get()),
        MAX(0.0f, desired_closing_far_mps.get()),
        ratio);
}

float ModeAtmaca::throttle_cap(float distance_m) const
{
    const float minimum =
        clampf(throttle_min.get(), 0.0f, 1.0f);

    const float maximum =
        clampf(throttle_max.get(), minimum, 1.0f);

    if (distance_m <= MAX(1.0f, stop_distance_m.get())) {
        return minimum;
    }

    const float near_distance =
        MAX(5.0f, closing_near_distance_m.get());

    if (distance_m <= near_distance) {
        return MIN(maximum, 0.58f);
    }

    const float close_distance =
        MAX(near_distance + 1.0f, 35.0f);

    if (distance_m <= close_distance) {
        const float ratio = smoothstep01(
            (distance_m - near_distance) /
            (close_distance - near_distance));

        return lerpf(
            MIN(maximum, 0.58f),
            MIN(maximum, 0.68f),
            ratio);
    }

    const float far_distance =
        MAX(close_distance + 1.0f,
            closing_far_distance_m.get());

    if (distance_m < far_distance) {
        const float ratio = smoothstep01(
            (distance_m - close_distance) /
            (far_distance - close_distance));

        return lerpf(
            MIN(maximum, 0.68f),
            maximum,
            ratio);
    }

    return maximum;
}

void ModeAtmaca::apply_command(
    float requested_roll_deg,
    float requested_pitch_deg,
    float requested_throttle)
{
    const float aircraft_roll_limit_deg =
        MAX(1.0f,
            static_cast<float>(plane.roll_limit_cd) * 0.01f);

    const float roll_limit =
        MIN(
            MAX(5.0f, roll_max_deg.get()),
            aircraft_roll_limit_deg);

    const float pitch_up_limit =
        MIN(
            MAX(2.0f, pitch_up_max_deg.get()),
            MAX(2.0f,
                static_cast<float>(
                    plane.aparm.pitch_limit_max.get())));

    const float pitch_down_limit =
        MIN(
            MAX(2.0f, pitch_down_max_deg.get()),
            MAX(2.0f,
                -static_cast<float>(
                    plane.pitch_limit_min)));

    roll_cmd_deg =
        clampf(requested_roll_deg,
               -roll_limit,
               roll_limit);

    pitch_cmd_deg =
        clampf(requested_pitch_deg,
               -pitch_down_limit,
               pitch_up_limit);

    throttle_cmd =
        clampf(requested_throttle,
               clampf(throttle_min.get(), 0.0f, 1.0f),
               clampf(throttle_max.get(), 0.0f, 1.0f));

    plane.nav_roll_cd =
        constrain_int32(
            static_cast<int32_t>(
                lroundf(roll_cmd_deg * 100.0f)),
            -plane.roll_limit_cd,
            plane.roll_limit_cd);

    plane.update_load_factor();

    plane.nav_pitch_cd =
        constrain_int32(
            static_cast<int32_t>(
                lroundf(pitch_cmd_deg * 100.0f)),
            static_cast<int32_t>(
                plane.pitch_limit_min * 100),
            static_cast<int32_t>(
                plane.aparm.pitch_limit_max.get() * 100));
}

void ModeAtmaca::safe_hold(
    uint32_t now_ms,
    const char *reason)
{
    apply_command(
        0.0f,
        0.0f,
        clampf(
            throttle_cruise.get(),
            throttle_min.get(),
            throttle_max.get()));

    if (now_ms - last_stale_ms >= 1000U) {
        last_stale_ms = now_ms;
        plane.gcs().send_text(
            MAV_SEVERITY_WARNING,
            "ATMACA HOLD %s",
            reason);
    }
}

void ModeAtmaca::update()
{
    const uint32_t now_ms = AP_HAL::millis();

    const float rate_hz =
        clampf(control_rate_hz.get(), 5.0f, 40.0f);

    const uint32_t period_ms =
        static_cast<uint32_t>(
            MAX(1.0f, 1000.0f / rate_hz));

    if (last_control_ms != 0U &&
        now_ms - last_control_ms < period_ms) {
        return;
    }

    float dt_s = 1.0f / rate_hz;

    if (last_control_ms != 0U) {
        dt_s = clampf(
            static_cast<float>(
                now_ms - last_control_ms) * 0.001f,
            0.01f,
            0.25f);
    }

    last_control_ms = now_ms;

    if (!target_fresh(now_ms)) {
        safe_hold(now_ms, "TARGET");
        return;
    }

    if (!plane.current_loc.initialised()) {
        safe_hold(now_ms, "POSITION");
        return;
    }

    const Vector2f hunter_velocity =
        ahrs.groundspeed_vector();

    const float hunter_vn =
        hunter_velocity.x;

    const float hunter_ve =
        hunter_velocity.y;

    const float hunter_speed =
        hunter_velocity.length();

    float hunter_course_deg =
        wrap_360(
            static_cast<float>(
                ahrs.yaw_sensor) * 0.01f);

    if (hunter_speed >= 2.0f) {
        hunter_course_deg =
            wrap_360(
                rad_to_deg(
                    atan2f(hunter_ve, hunter_vn)));
    }

    float target_n = 0.0f;
    float target_e = 0.0f;

    delta_ne_m(
        plane.current_loc.lat,
        plane.current_loc.lng,
        target.lat_e7,
        target.lon_e7,
        target_n,
        target_e);

    const float target_distance =
        hypotf(target_n, target_e);

    if (!std::isfinite(target_distance) ||
        target_distance > 20000.0f) {
        safe_hold(now_ms, "GEOMETRY");
        return;
    }

    // Predict target position using current velocity and acceleration.
    const float lead_time =
        clampf(
            lead_gain.get() *
                target_distance /
                MAX(8.0f, hunter_speed),
            MAX(0.0f, lead_min_s.get()),
            MAX(lead_min_s.get(),
                lead_max_s.get()));

    float predicted_n =
        target_n +
        target.vel_n_mps * lead_time +
        0.5f * target.acc_n_mps2 *
            lead_time * lead_time;

    float predicted_e =
        target_e +
        target.vel_e_mps * lead_time +
        0.5f * target.acc_e_mps2 *
            lead_time * lead_time;

    const float target_speed =
        hypotf(
            target.vel_n_mps,
            target.vel_e_mps);

    // Aim behind the target flight vector instead of directly at its center.
    if (target.velocity_valid &&
        target_speed > 0.8f &&
        follow_distance_m.get() > 0.0f) {

        predicted_n -=
            follow_distance_m.get() *
            target.vel_n_mps / target_speed;

        predicted_e -=
            follow_distance_m.get() *
            target.vel_e_mps / target_speed;
    }

    const float control_distance =
        hypotf(predicted_n, predicted_e);

    const float raw_bearing_deg =
        wrap_360(
            rad_to_deg(
                atan2f(predicted_e, predicted_n)));

    if (!bearing_filter_valid) {
        bearing_filtered_deg = raw_bearing_deg;
        bearing_filter_valid = true;
    } else {
        bearing_filtered_deg =
            angle_lpf(
                bearing_filtered_deg,
                raw_bearing_deg,
                0.15f);
    }

    float bearing_error_deg =
        wrap_180(
            bearing_filtered_deg -
            hunter_course_deg);

    if (fabsf(bearing_error_deg) <
        MAX(0.0f, bearing_deadband_deg.get())) {
        bearing_error_deg = 0.0f;
    }

    // Roll command: strong proportional pursuit.
    float desired_roll_deg =
        roll_gain.get() *
        bearing_error_deg;

    // Gradually reduce roll authority near the target.
    float roll_scale = 1.0f;

    if (target_distance < 80.0f) {
        const float ratio =
            clampf(
                (target_distance - 20.0f) /
                60.0f,
                0.0f,
                1.0f);

        roll_scale =
            0.35f + 0.65f * ratio;
    }

    desired_roll_deg *= roll_scale;

    desired_roll_deg =
        clampf(
            desired_roll_deg,
            -MAX(5.0f, roll_max_deg.get()),
            MAX(5.0f, roll_max_deg.get()));

    // Altitude control. Prefer relative altitude because sender provides it.
    float altitude_error_m = 0.0f;
    bool altitude_valid = false;

    if (target.relative_alt_valid) {
        int32_t hunter_relative_cm = 0;

        if (plane.current_loc.get_alt_cm(
                Location::AltFrame::ABOVE_HOME,
                hunter_relative_cm)) {

            const float hunter_relative_m =
                static_cast<float>(
                    hunter_relative_cm) * 0.01f;

            altitude_error_m =
                target.relative_alt_m +
                altitude_offset_m.get() -
                hunter_relative_m;

            altitude_valid = true;
        }
    }

    if (!altitude_valid) {
        int32_t hunter_absolute_cm = 0;

        if (plane.current_loc.get_alt_cm(
                Location::AltFrame::ABSOLUTE,
                hunter_absolute_cm)) {

            const float hunter_absolute_m =
                static_cast<float>(
                    hunter_absolute_cm) * 0.01f;

            altitude_error_m =
                target.alt_msl_m +
                altitude_offset_m.get() -
                hunter_absolute_m;

            altitude_valid = true;
        }
    }

    float desired_pitch_deg = 0.0f;

    if (altitude_valid) {
        desired_pitch_deg =
            altitude_pitch_gain.get() *
            altitude_error_m;

        desired_pitch_deg =
            clampf(
                desired_pitch_deg,
                -MAX(2.0f, pitch_down_max_deg.get()),
                MAX(2.0f, pitch_up_max_deg.get()));
    }

    // Advanced throttle copied from the original chase logic:
    // target-speed feed-forward + closing-speed correction + pitch compensation.
    float unit_n = 1.0f;
    float unit_e = 0.0f;

    if (target_distance > 0.1f) {
        unit_n = target_n / target_distance;
        unit_e = target_e / target_distance;
    }

    const float closing_speed =
        (hunter_vn - target.vel_n_mps) * unit_n +
        (hunter_ve - target.vel_e_mps) * unit_e;

    const float desired_closing =
        desired_closing_speed(target_distance);

    const float closing_error =
        desired_closing - closing_speed;

    float target_speed_ff =
        throttle_cruise.get() +
        0.020f *
        (target_speed - 18.0f);

    target_speed_ff =
        clampf(
            target_speed_ff,
            throttle_min.get(),
            throttle_max.get());

    float desired_throttle =
        target_speed_ff +
        0.045f * closing_error;

    if (desired_pitch_deg > 2.0f) {
        desired_throttle +=
            MIN(
                0.12f,
                0.006f *
                (desired_pitch_deg - 2.0f));
    }

    const float overshoot =
        closing_speed -
        desired_closing -
        1.2f;

    if (overshoot > 0.0f) {
        desired_throttle -=
            MIN(0.18f, 0.055f * overshoot);
    }

    desired_throttle =
        clampf(
            desired_throttle,
            throttle_min.get(),
            throttle_cap(target_distance));

    if (target_distance <=
        MAX(1.0f, stop_distance_m.get())) {
        desired_roll_deg *= 0.30f;
        desired_pitch_deg *= 0.50f;
        desired_throttle =
            clampf(
                throttle_min.get(),
                0.0f,
                1.0f);
    }

    // Slew limits.
    const float roll_step =
        MAX(0.0f, roll_slew_deg_s.get()) *
        dt_s;

    const float pitch_step =
        MAX(0.0f, pitch_slew_deg_s.get()) *
        dt_s;

    const float throttle_step =
        MAX(0.0f, throttle_slew_s.get()) *
        dt_s;

    desired_roll_deg =
        clampf(
            desired_roll_deg,
            roll_cmd_deg - roll_step,
            roll_cmd_deg + roll_step);

    desired_pitch_deg =
        clampf(
            desired_pitch_deg,
            pitch_cmd_deg - pitch_step,
            pitch_cmd_deg + pitch_step);

    desired_throttle =
        clampf(
            desired_throttle,
            throttle_cmd - throttle_step,
            throttle_cmd + throttle_step);

    apply_command(
        desired_roll_deg,
        desired_pitch_deg,
        desired_throttle);

    if (debug_enable.get() != 0 &&
        now_ms - last_debug_ms >= 500U) {

        last_debug_ms = now_ms;

        plane.gcs().send_text(
            MAV_SEVERITY_INFO,
            "ATM CTRL D%.0f P%.0f E%.1f R%.1f",
            (double)target_distance,
            (double)control_distance,
            (double)bearing_error_deg,
            (double)roll_cmd_deg);

        plane.gcs().send_text(
            MAV_SEVERITY_INFO,
            "ATM ALT %.1f P%.1f T%.2f C%.1f",
            (double)altitude_error_m,
            (double)pitch_cmd_deg,
            (double)throttle_cmd,
            (double)closing_speed);
    }
}
