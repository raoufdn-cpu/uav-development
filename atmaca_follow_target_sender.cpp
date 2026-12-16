// file: atmaca_follow_target_sender.cpp
//
// ROS 1 / MAVROS C++ node for ATMACA mode.
//
// Purpose:
//   1) Read the TARGET aircraft data with the same approach used by
//      hybrid_guided_to_fbwa_chase_mpc.cpp.
//   2) Estimate filtered horizontal velocity, horizontal acceleration,
//      vertical velocity and vertical acceleration.
//   3) Send the result to the HUNTER aircraft as MAVLink FOLLOW_TARGET.
//
// Standard FOLLOW_TARGET fields:
//   alt    : GPS altitude above mean sea level (MSL), metres.
//   vel[0] : North velocity, m/s.
//   vel[1] : East velocity, m/s.
//   vel[2] : Down velocity, m/s.
//   acc[0] : North acceleration, m/s^2.
//   acc[1] : East acceleration, m/s^2.
//   acc[2] : Down acceleration, m/s^2.
//
// ATMACA custom_state extension:
//   Upper 32 bits: ASCII magic "ATMC" = 0x41544D43.
//   Lower 32 bits: signed target relative altitude in centimetres.
//
// The standard MSL altitude remains in FOLLOW_TARGET.alt. Relative altitude is
// carried separately in custom_state so we do not misuse the MAVLink standard.
//
// Build:
//   Add the executable to CMakeLists.txt, then:
//     cd ~/test_ws
//     catkin build test_pkg
//
// Typical run:
//   rosrun test_pkg atmaca_follow_target_sender \
//     _hunter_ns:=/hunter \
//     _target_ns:=/target \
//     _send_hz:=20.0

#include <ros/ros.h>

#include <sensor_msgs/NavSatFix.h>
#include <std_msgs/Float64.h>
#include <mavros_msgs/Mavlink.h>

// MAVLink C headers exported by the ROS "mavlink" package.
#include <mavlink/v2.0/ardupilotmega/mavlink.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

class AtmacaFollowTargetSender
{
public:
    AtmacaFollowTargetSender()
        : nh_()
        , pnh_("~")
    {
        // ----------------------------------------------------------
        // Namespaces and topics
        // ----------------------------------------------------------
        pnh_.param<std::string>("hunter_ns", hunter_ns_, std::string("/hunter"));
        pnh_.param<std::string>("target_ns", target_ns_, std::string("/target"));

        pnh_.param<std::string>(
            "target_gps_topic",
            target_gps_topic_,
            target_ns_ + "/mavros/global_position/global");

        pnh_.param<std::string>(
            "target_rel_alt_topic",
            target_rel_alt_topic_,
            target_ns_ + "/mavros/global_position/rel_alt");

        pnh_.param<std::string>(
            "mavlink_out_topic",
            mavlink_out_topic_,
            hunter_ns_ + "/mavros/mavlink/to");

        // ----------------------------------------------------------
        // Send and freshness settings
        // ----------------------------------------------------------
        pnh_.param("send_hz", send_hz_, 20.0);
        pnh_.param("max_gps_age_s", max_gps_age_s_, 1.0);
        pnh_.param("max_rel_alt_age_s", max_rel_alt_age_s_, 1.0);
        pnh_.param("max_sample_dt_s", max_sample_dt_s_, 2.0);

        send_hz_ = std::max(1.0, send_hz_);
        max_gps_age_s_ = std::max(0.1, max_gps_age_s_);
        max_rel_alt_age_s_ = std::max(0.1, max_rel_alt_age_s_);
        max_sample_dt_s_ = std::max(0.1, max_sample_dt_s_);

        // ----------------------------------------------------------
        // Same main filters/limits as the original chase code
        // ----------------------------------------------------------
        pnh_.param("pred_vel_alpha", pred_vel_alpha_, 0.25);
        pnh_.param("pred_acc_alpha", pred_acc_alpha_, 0.12);
        pnh_.param("pred_turn_alpha", pred_turn_alpha_, 0.20);
        pnh_.param("pred_max_acc_mps2", pred_max_acc_mps2_, 5.0);
        pnh_.param("pred_max_turn_rate_deg_s", pred_max_turn_rate_deg_s_, 45.0);
        pnh_.param("pred_max_alt_rate_mps", pred_max_alt_rate_mps_, 8.0);
        pnh_.param("pred_max_alt_acc_mps2", pred_max_alt_acc_mps2_, 5.0);

        pred_vel_alpha_ = clamp(pred_vel_alpha_, 0.01, 1.0);
        pred_acc_alpha_ = clamp(pred_acc_alpha_, 0.01, 1.0);
        pred_turn_alpha_ = clamp(pred_turn_alpha_, 0.01, 1.0);
        pred_max_acc_mps2_ = std::max(0.1, pred_max_acc_mps2_);
        pred_max_turn_rate_deg_s_ = std::max(1.0, pred_max_turn_rate_deg_s_);
        pred_max_alt_rate_mps_ = std::max(0.1, pred_max_alt_rate_mps_);
        pred_max_alt_acc_mps2_ = std::max(0.1, pred_max_alt_acc_mps2_);

        // Optional physical sanity limit for raw horizontal GPS speed.
        pnh_.param("max_target_speed_mps", max_target_speed_mps_, 80.0);
        max_target_speed_mps_ = std::max(1.0, max_target_speed_mps_);

        // MAVLink sender identity. It should not be the hunter FCU sysid.
        pnh_.param("source_system_id", source_system_id_, 240);
        pnh_.param("source_component_id", source_component_id_, 191);

        source_system_id_ =
            std::max(1, std::min(255, source_system_id_));
        source_component_id_ =
            std::max(1, std::min(255, source_component_id_));

        // ----------------------------------------------------------
        // ROS I/O
        // ----------------------------------------------------------
        gps_sub_ = nh_.subscribe(
            target_gps_topic_,
            20,
            &AtmacaFollowTargetSender::targetGpsCb,
            this);

        rel_alt_sub_ = nh_.subscribe(
            target_rel_alt_topic_,
            20,
            &AtmacaFollowTargetSender::targetRelAltCb,
            this);

        mavlink_pub_ = nh_.advertise<mavros_msgs::Mavlink>(
            mavlink_out_topic_,
            20);

        start_time_ = ros::Time::now();

        send_timer_ = nh_.createTimer(
            ros::Duration(1.0 / send_hz_),
            &AtmacaFollowTargetSender::sendTimerCb,
            this);

        ROS_INFO("ATMACA FOLLOW_TARGET C++ sender ready");
        ROS_INFO(" target GPS     : %s", target_gps_topic_.c_str());
        ROS_INFO(" target rel alt : %s", target_rel_alt_topic_.c_str());
        ROS_INFO(" MAVLink output : %s", mavlink_out_topic_.c_str());
        ROS_INFO(
            " rate=%.1fHz src=%d/%d velA=%.2f accA=%.2f maxAcc=%.1f maxVz=%.1f",
            send_hz_,
            source_system_id_,
            source_component_id_,
            pred_vel_alpha_,
            pred_acc_alpha_,
            pred_max_acc_mps2_,
            pred_max_alt_rate_mps_);
    }

private:
    // ASCII "ATMC".
    static constexpr uint32_t ATMACA_CUSTOM_MAGIC = 0x41544D43U;

    static constexpr uint8_t CAP_POSITION = (1U << 0);
    static constexpr uint8_t CAP_VELOCITY = (1U << 1);
    static constexpr uint8_t CAP_ACCEL = (1U << 2);

    static constexpr double EARTH_RADIUS_M = 6371000.0;

    // --------------------------------------------------------------
    // Utility functions
    // --------------------------------------------------------------
    static double clamp(double value, double low, double high)
    {
        return std::min(high, std::max(low, value));
    }

    static double deg2rad(double degree)
    {
        return degree * M_PI / 180.0;
    }

    static double rad2deg(double radian)
    {
        return radian * 180.0 / M_PI;
    }

    static double wrap180(double angle_deg)
    {
        angle_deg = std::fmod(angle_deg + 180.0, 360.0);
        if (angle_deg < 0.0) {
            angle_deg += 360.0;
        }
        return angle_deg - 180.0;
    }

    static double wrap360(double angle_deg)
    {
        angle_deg = std::fmod(angle_deg, 360.0);
        if (angle_deg < 0.0) {
            angle_deg += 360.0;
        }
        return angle_deg;
    }

    static double lpfAngleDeg(
        double previous_deg,
        double input_deg,
        double alpha)
    {
        const double error_deg = wrap180(input_deg - previous_deg);
        return wrap360(previous_deg + alpha * error_deg);
    }

    static bool finite3(double a, double b, double c)
    {
        return std::isfinite(a) &&
               std::isfinite(b) &&
               std::isfinite(c);
    }

    static ros::Time stampOrNow(const ros::Time &stamp)
    {
        return stamp.isZero() ? ros::Time::now() : stamp;
    }

    static void clampVec2Magnitude(
        double &x,
        double &y,
        double max_magnitude)
    {
        const double magnitude = std::hypot(x, y);

        if (magnitude > max_magnitude && magnitude > 1.0e-9) {
            const double scale = max_magnitude / magnitude;
            x *= scale;
            y *= scale;
        }
    }

    // Same small-distance N/E conversion used by the original code.
    static void deltaNorthEastMetres(
        double lat1_deg,
        double lon1_deg,
        double lat2_deg,
        double lon2_deg,
        double &north_m,
        double &east_m)
    {
        const double lat1_rad = deg2rad(lat1_deg);
        const double dlat_rad = deg2rad(lat2_deg - lat1_deg);
        const double dlon_rad = deg2rad(lon2_deg - lon1_deg);

        north_m = dlat_rad * EARTH_RADIUS_M;
        east_m = dlon_rad * EARTH_RADIUS_M * std::cos(lat1_rad);
    }

    static uint64_t encodeRelativeAltitude(double relative_alt_m)
    {
        const double cm_double = std::round(relative_alt_m * 100.0);

        const double min_i32 =
            static_cast<double>(std::numeric_limits<int32_t>::min());
        const double max_i32 =
            static_cast<double>(std::numeric_limits<int32_t>::max());

        const int32_t relative_alt_cm = static_cast<int32_t>(
            clamp(cm_double, min_i32, max_i32));

        const uint64_t high =
            static_cast<uint64_t>(ATMACA_CUSTOM_MAGIC) << 32;

        const uint64_t low =
            static_cast<uint64_t>(
                static_cast<uint32_t>(relative_alt_cm));

        return high | low;
    }

    // Convert mavlink_message_t to the ROS 1 mavros_msgs/Mavlink format.
    static mavros_msgs::Mavlink toRosMavlink(
        const mavlink_message_t &mav_message)
    {
        mavros_msgs::Mavlink ros_message;

        ros_message.header.stamp = ros::Time::now();
        ros_message.framing_status =
            mavros_msgs::Mavlink::FRAMING_OK;

        ros_message.magic = mav_message.magic;
        ros_message.len = mav_message.len;
        ros_message.incompat_flags = mav_message.incompat_flags;
        ros_message.compat_flags = mav_message.compat_flags;
        ros_message.seq = mav_message.seq;
        ros_message.sysid = mav_message.sysid;
        ros_message.compid = mav_message.compid;
        ros_message.msgid = mav_message.msgid;
        ros_message.checksum = mav_message.checksum;

        const std::size_t payload64_length =
            (static_cast<std::size_t>(mav_message.len) + 7U) / 8U;

        ros_message.payload64.assign(
            mav_message.payload64,
            mav_message.payload64 + payload64_length);

        ros_message.signature.clear();

        return ros_message;
    }

    // --------------------------------------------------------------
    // Target GPS callback
    //
    // Matches the original code:
    // - latitude / longitude from NavSatFix
    // - horizontal velocity from GPS position derivative
    // - LPF on velocity
    // - acceleration from filtered velocity derivative
    // - filtered target course and turn rate
    // --------------------------------------------------------------
    void targetGpsCb(const sensor_msgs::NavSatFix::ConstPtr &msg)
    {
        if (msg->status.status < 0) {
            gps_ready_ = false;
            ROS_WARN_THROTTLE(
                2.0,
                "ATMACA sender: target GPS has no valid fix");
            return;
        }

        const double new_lat_deg = msg->latitude;
        const double new_lon_deg = msg->longitude;
        const double new_alt_msl_m = msg->altitude;

        if (!finite3(new_lat_deg, new_lon_deg, new_alt_msl_m) ||
            new_lat_deg < -90.0 ||
            new_lat_deg > 90.0 ||
            new_lon_deg < -180.0 ||
            new_lon_deg > 180.0) {
            gps_ready_ = false;
            ROS_WARN_THROTTLE(
                2.0,
                "ATMACA sender: invalid target GPS data");
            return;
        }

        const ros::Time new_stamp =
            stampOrNow(msg->header.stamp);

        lat_deg_ = new_lat_deg;
        lon_deg_ = new_lon_deg;
        alt_msl_m_ = new_alt_msl_m;
        gps_stamp_ = new_stamp;
        gps_ready_ = true;

        if (gps_previous_ready_) {
            double delta_north_m = 0.0;
            double delta_east_m = 0.0;

            deltaNorthEastMetres(
                previous_lat_deg_,
                previous_lon_deg_,
                lat_deg_,
                lon_deg_,
                delta_north_m,
                delta_east_m);

            const double dt =
                (gps_stamp_ - previous_gps_stamp_).toSec();

            if (dt > 0.02 &&
                dt <= max_sample_dt_s_ &&
                std::isfinite(dt)) {
                double raw_vn_mps = delta_north_m / dt;
                double raw_ve_mps = delta_east_m / dt;

                // Protect the estimator from impossible GPS jumps.
                clampVec2Magnitude(
                    raw_vn_mps,
                    raw_ve_mps,
                    max_target_speed_mps_);

                raw_horizontal_speed_mps_ =
                    std::hypot(raw_vn_mps, raw_ve_mps);

                const double old_filtered_vn_mps =
                    filtered_vn_mps_;
                const double old_filtered_ve_mps =
                    filtered_ve_mps_;
                const bool had_filtered_velocity =
                    horizontal_velocity_ready_;

                if (!horizontal_velocity_ready_) {
                    filtered_vn_mps_ = raw_vn_mps;
                    filtered_ve_mps_ = raw_ve_mps;
                    horizontal_velocity_ready_ = true;
                } else {
                    filtered_vn_mps_ =
                        (1.0 - pred_vel_alpha_) *
                            filtered_vn_mps_ +
                        pred_vel_alpha_ * raw_vn_mps;

                    filtered_ve_mps_ =
                        (1.0 - pred_vel_alpha_) *
                            filtered_ve_mps_ +
                        pred_vel_alpha_ * raw_ve_mps;
                }

                // Same acceleration method as the original code:
                // derivative of filtered velocity, then LPF.
                if (had_filtered_velocity) {
                    double raw_an_mps2 =
                        (filtered_vn_mps_ -
                         old_filtered_vn_mps) / dt;

                    double raw_ae_mps2 =
                        (filtered_ve_mps_ -
                         old_filtered_ve_mps) / dt;

                    clampVec2Magnitude(
                        raw_an_mps2,
                        raw_ae_mps2,
                        pred_max_acc_mps2_);

                    if (!horizontal_acceleration_ready_) {
                        filtered_an_mps2_ = raw_an_mps2;
                        filtered_ae_mps2_ = raw_ae_mps2;
                        horizontal_acceleration_ready_ = true;
                    } else {
                        filtered_an_mps2_ =
                            (1.0 - pred_acc_alpha_) *
                                filtered_an_mps2_ +
                            pred_acc_alpha_ * raw_an_mps2;

                        filtered_ae_mps2_ =
                            (1.0 - pred_acc_alpha_) *
                                filtered_ae_mps2_ +
                            pred_acc_alpha_ * raw_ae_mps2;

                        clampVec2Magnitude(
                            filtered_an_mps2_,
                            filtered_ae_mps2_,
                            pred_max_acc_mps2_);
                    }
                }

                // Course/turn estimator retained for diagnostics.
                const double filtered_speed_mps =
                    std::hypot(
                        filtered_vn_mps_,
                        filtered_ve_mps_);

                if (filtered_speed_mps > 0.3) {
                    const double raw_course_deg =
                        wrap360(
                            rad2deg(
                                std::atan2(
                                    filtered_ve_mps_,
                                    filtered_vn_mps_)));

                    if (!course_ready_) {
                        filtered_course_deg_ = raw_course_deg;
                        filtered_turn_rate_radps_ = 0.0;
                        course_ready_ = true;
                    } else {
                        const double previous_course_deg =
                            filtered_course_deg_;

                        filtered_course_deg_ =
                            lpfAngleDeg(
                                filtered_course_deg_,
                                raw_course_deg,
                                pred_turn_alpha_);

                        double raw_turn_rate_deg_s =
                            wrap180(
                                filtered_course_deg_ -
                                previous_course_deg) / dt;

                        raw_turn_rate_deg_s =
                            clamp(
                                raw_turn_rate_deg_s,
                                -pred_max_turn_rate_deg_s_,
                                pred_max_turn_rate_deg_s_);

                        const double raw_turn_rate_rad_s =
                            deg2rad(raw_turn_rate_deg_s);

                        filtered_turn_rate_radps_ =
                            (1.0 - pred_turn_alpha_) *
                                filtered_turn_rate_radps_ +
                            pred_turn_alpha_ *
                                raw_turn_rate_rad_s;
                    }
                }
            } else if (dt > max_sample_dt_s_) {
                // Long gap: keep position, but restart derivatives.
                horizontal_velocity_ready_ = false;
                horizontal_acceleration_ready_ = false;
                course_ready_ = false;
            }
        }

        previous_lat_deg_ = lat_deg_;
        previous_lon_deg_ = lon_deg_;
        previous_gps_stamp_ = gps_stamp_;
        gps_previous_ready_ = true;

        if (!first_gps_reported_) {
            first_gps_reported_ = true;
            ROS_INFO(
                "ATMACA sender: first target GPS "
                "lat=%.7f lon=%.7f altMSL=%.1f",
                lat_deg_,
                lon_deg_,
                alt_msl_m_);
        }
    }

    // --------------------------------------------------------------
    // Target relative-altitude callback
    //
    // Matches the original code:
    // - relative altitude from /global_position/rel_alt
    // - vertical UP velocity from altitude derivative
    // - limit + low-pass filter
    //
    // Enhancement:
    // - also estimates filtered vertical acceleration.
    // --------------------------------------------------------------
    void targetRelAltCb(const std_msgs::Float64::ConstPtr &msg)
    {
        const double new_relative_alt_m = msg->data;
        const ros::Time new_stamp = ros::Time::now();

        if (!std::isfinite(new_relative_alt_m)) {
            rel_alt_ready_ = false;
            ROS_WARN_THROTTLE(
                2.0,
                "ATMACA sender: invalid target relative altitude");
            return;
        }

        if (rel_alt_previous_ready_) {
            const double dt =
                (new_stamp - previous_rel_alt_stamp_).toSec();

            if (dt > 0.02 &&
                dt <= max_sample_dt_s_ &&
                std::isfinite(dt)) {
                double raw_vertical_up_mps =
                    (new_relative_alt_m -
                     previous_relative_alt_m_) / dt;

                raw_vertical_up_mps =
                    clamp(
                        raw_vertical_up_mps,
                        -pred_max_alt_rate_mps_,
                        pred_max_alt_rate_mps_);

                const double old_filtered_vertical_up_mps =
                    filtered_vertical_up_mps_;

                const bool had_vertical_velocity =
                    vertical_velocity_ready_;

                if (!vertical_velocity_ready_) {
                    filtered_vertical_up_mps_ =
                        raw_vertical_up_mps;
                    vertical_velocity_ready_ = true;
                } else {
                    filtered_vertical_up_mps_ =
                        (1.0 - pred_acc_alpha_) *
                            filtered_vertical_up_mps_ +
                        pred_acc_alpha_ *
                            raw_vertical_up_mps;

                    filtered_vertical_up_mps_ =
                        clamp(
                            filtered_vertical_up_mps_,
                            -pred_max_alt_rate_mps_,
                            pred_max_alt_rate_mps_);
                }

                if (had_vertical_velocity) {
                    double raw_vertical_up_acc_mps2 =
                        (filtered_vertical_up_mps_ -
                         old_filtered_vertical_up_mps) / dt;

                    raw_vertical_up_acc_mps2 =
                        clamp(
                            raw_vertical_up_acc_mps2,
                            -pred_max_alt_acc_mps2_,
                            pred_max_alt_acc_mps2_);

                    if (!vertical_acceleration_ready_) {
                        filtered_vertical_up_acc_mps2_ =
                            raw_vertical_up_acc_mps2;
                        vertical_acceleration_ready_ = true;
                    } else {
                        filtered_vertical_up_acc_mps2_ =
                            (1.0 - pred_acc_alpha_) *
                                filtered_vertical_up_acc_mps2_ +
                            pred_acc_alpha_ *
                                raw_vertical_up_acc_mps2;

                        filtered_vertical_up_acc_mps2_ =
                            clamp(
                                filtered_vertical_up_acc_mps2_,
                                -pred_max_alt_acc_mps2_,
                                pred_max_alt_acc_mps2_);
                    }
                }
            } else if (dt > max_sample_dt_s_) {
                vertical_velocity_ready_ = false;
                vertical_acceleration_ready_ = false;
            }
        }

        relative_alt_m_ = new_relative_alt_m;
        rel_alt_stamp_ = new_stamp;
        rel_alt_ready_ = true;

        previous_relative_alt_m_ = new_relative_alt_m;
        previous_rel_alt_stamp_ = new_stamp;
        rel_alt_previous_ready_ = true;

        if (!first_rel_alt_reported_) {
            first_rel_alt_reported_ = true;
            ROS_INFO(
                "ATMACA sender: first target relative altitude %.1fm",
                relative_alt_m_);
        }
    }

    // --------------------------------------------------------------
    // Pack and publish FOLLOW_TARGET
    // --------------------------------------------------------------
    void sendTimerCb(const ros::TimerEvent &)
    {
        const ros::Time now = ros::Time::now();

        if (!gps_ready_) {
            ROS_WARN_THROTTLE(
                2.0,
                "ATMACA sender: waiting target GPS");
            return;
        }

        const double gps_age_s =
            (now - gps_stamp_).toSec();

        if (!std::isfinite(gps_age_s) ||
            gps_age_s < 0.0 ||
            gps_age_s > max_gps_age_s_) {
            ROS_WARN_THROTTLE(
                1.0,
                "ATMACA sender: target GPS stale age=%.2fs",
                gps_age_s);
            return;
        }

        const bool relative_altitude_fresh =
            rel_alt_ready_ &&
            std::isfinite((now - rel_alt_stamp_).toSec()) &&
            (now - rel_alt_stamp_).toSec() >= 0.0 &&
            (now - rel_alt_stamp_).toSec() <=
                max_rel_alt_age_s_;

        uint8_t capabilities = CAP_POSITION;

        float velocity_ned[3] = {
            0.0F,
            0.0F,
            0.0F
        };

        float acceleration_ned[3] = {
            0.0F,
            0.0F,
            0.0F
        };

        if (horizontal_velocity_ready_ ||
            (relative_altitude_fresh &&
             vertical_velocity_ready_)) {
            capabilities |= CAP_VELOCITY;

            velocity_ned[0] =
                static_cast<float>(
                    horizontal_velocity_ready_ ?
                    filtered_vn_mps_ : 0.0);

            velocity_ned[1] =
                static_cast<float>(
                    horizontal_velocity_ready_ ?
                    filtered_ve_mps_ : 0.0);

            // Original altitude estimator gives UP velocity.
            // FOLLOW_TARGET requires NED, so Down = -Up.
            velocity_ned[2] =
                static_cast<float>(
                    (relative_altitude_fresh &&
                     vertical_velocity_ready_) ?
                    -filtered_vertical_up_mps_ : 0.0);
        }

        if (horizontal_acceleration_ready_ ||
            (relative_altitude_fresh &&
             vertical_acceleration_ready_)) {
            capabilities |= CAP_ACCEL;

            acceleration_ned[0] =
                static_cast<float>(
                    horizontal_acceleration_ready_ ?
                    filtered_an_mps2_ : 0.0);

            acceleration_ned[1] =
                static_cast<float>(
                    horizontal_acceleration_ready_ ?
                    filtered_ae_mps2_ : 0.0);

            acceleration_ned[2] =
                static_cast<float>(
                    (relative_altitude_fresh &&
                     vertical_acceleration_ready_) ?
                    -filtered_vertical_up_acc_mps2_ : 0.0);
        }

        const float attitude_q[4] = {
            0.0F,
            0.0F,
            0.0F,
            0.0F
        };

        const float angular_rates[3] = {
            0.0F,
            0.0F,
            0.0F
        };

        const float position_covariance[3] = {
            0.0F,
            0.0F,
            0.0F
        };

        uint64_t custom_state = 0U;

        if (relative_altitude_fresh) {
            custom_state =
                encodeRelativeAltitude(relative_alt_m_);
        }

        const uint64_t timestamp_ms =
            static_cast<uint64_t>(
                std::max(
                    0.0,
                    (now - start_time_).toSec()) *
                1000.0);

        const int32_t latitude_e7 =
            static_cast<int32_t>(
                std::llround(lat_deg_ * 1.0e7));

        const int32_t longitude_e7 =
            static_cast<int32_t>(
                std::llround(lon_deg_ * 1.0e7));

        mavlink_message_t mav_message {};

        mavlink_msg_follow_target_pack(
            static_cast<uint8_t>(source_system_id_),
            static_cast<uint8_t>(source_component_id_),
            &mav_message,
            timestamp_ms,
            capabilities,
            latitude_e7,
            longitude_e7,
            static_cast<float>(alt_msl_m_),
            velocity_ned,
            acceleration_ned,
            attitude_q,
            angular_rates,
            position_covariance,
            custom_state);

        mavlink_pub_.publish(
            toRosMavlink(mav_message));

        sent_count_++;

        const double filtered_speed_mps =
            std::hypot(
                filtered_vn_mps_,
                filtered_ve_mps_);

        ROS_INFO_THROTTLE(
            1.0,
            "ATMACA TX #%llu cap=0x%02X "
            "GPS(%.7f %.7f MSL=%.1f) "
            "REL=%s%.1f "
            "Vned=[%.1f %.1f %.1f] "
            "Aned=[%.1f %.1f %.1f] "
            "spd=%.1f course=%.1f turn=%.1fdeg/s",
            static_cast<unsigned long long>(sent_count_),
            static_cast<unsigned>(capabilities),
            lat_deg_,
            lon_deg_,
            alt_msl_m_,
            relative_altitude_fresh ? "" : "STALE:",
            relative_alt_m_,
            static_cast<double>(velocity_ned[0]),
            static_cast<double>(velocity_ned[1]),
            static_cast<double>(velocity_ned[2]),
            static_cast<double>(acceleration_ned[0]),
            static_cast<double>(acceleration_ned[1]),
            static_cast<double>(acceleration_ned[2]),
            filtered_speed_mps,
            filtered_course_deg_,
            rad2deg(filtered_turn_rate_radps_));
    }

    // --------------------------------------------------------------
    // ROS
    // --------------------------------------------------------------
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;

    ros::Subscriber gps_sub_;
    ros::Subscriber rel_alt_sub_;
    ros::Publisher mavlink_pub_;
    ros::Timer send_timer_;

    // --------------------------------------------------------------
    // Parameters
    // --------------------------------------------------------------
    std::string hunter_ns_;
    std::string target_ns_;

    std::string target_gps_topic_;
    std::string target_rel_alt_topic_;
    std::string mavlink_out_topic_;

    double send_hz_ = 20.0;
    double max_gps_age_s_ = 1.0;
    double max_rel_alt_age_s_ = 1.0;
    double max_sample_dt_s_ = 2.0;

    double pred_vel_alpha_ = 0.25;
    double pred_acc_alpha_ = 0.12;
    double pred_turn_alpha_ = 0.20;

    double pred_max_acc_mps2_ = 5.0;
    double pred_max_turn_rate_deg_s_ = 45.0;
    double pred_max_alt_rate_mps_ = 8.0;
    double pred_max_alt_acc_mps2_ = 5.0;
    double max_target_speed_mps_ = 80.0;

    int source_system_id_ = 240;
    int source_component_id_ = 191;

    // --------------------------------------------------------------
    // Target position
    // --------------------------------------------------------------
    bool gps_ready_ = false;
    bool first_gps_reported_ = false;

    double lat_deg_ = 0.0;
    double lon_deg_ = 0.0;
    double alt_msl_m_ = 0.0;
    ros::Time gps_stamp_;

    bool gps_previous_ready_ = false;
    double previous_lat_deg_ = 0.0;
    double previous_lon_deg_ = 0.0;
    ros::Time previous_gps_stamp_;

    // --------------------------------------------------------------
    // Horizontal target estimator
    // --------------------------------------------------------------
    bool horizontal_velocity_ready_ = false;
    bool horizontal_acceleration_ready_ = false;

    double raw_horizontal_speed_mps_ = 0.0;

    double filtered_vn_mps_ = 0.0;
    double filtered_ve_mps_ = 0.0;

    double filtered_an_mps2_ = 0.0;
    double filtered_ae_mps2_ = 0.0;

    bool course_ready_ = false;
    double filtered_course_deg_ = 0.0;
    double filtered_turn_rate_radps_ = 0.0;

    // --------------------------------------------------------------
    // Relative altitude and vertical estimator
    // --------------------------------------------------------------
    bool rel_alt_ready_ = false;
    bool first_rel_alt_reported_ = false;

    double relative_alt_m_ = 0.0;
    ros::Time rel_alt_stamp_;

    bool rel_alt_previous_ready_ = false;
    double previous_relative_alt_m_ = 0.0;
    ros::Time previous_rel_alt_stamp_;

    bool vertical_velocity_ready_ = false;
    bool vertical_acceleration_ready_ = false;

    double filtered_vertical_up_mps_ = 0.0;
    double filtered_vertical_up_acc_mps2_ = 0.0;

    // --------------------------------------------------------------
    // Sender state
    // --------------------------------------------------------------
    ros::Time start_time_;
    uint64_t sent_count_ = 0U;
};

int main(int argc, char **argv)
{
    ros::init(
        argc,
        argv,
        "atmaca_follow_target_sender");

    AtmacaFollowTargetSender node;
    ros::spin();

    return 0;
}
