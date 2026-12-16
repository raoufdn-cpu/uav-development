// TUNGA HyperChase Part 3 - GPS + Vision Fusion Control GUI
// Direct-FBWA control station for the vision-assisted
// hybrid_chase_part3_best_of_both backend.
// Exposes all 306 backend parameters and monitors both the raw /target_data
// stream and the backend's bounded [VISION] fusion telemetry.
// Save as: ~/test_ws/src/mc_gui/src/hybrid_chase_part3_vision_gui.cpp

#include <ros/ros.h>
#include <ros/param.h>
#include <rosgraph_msgs/Log.h>

#include <geometry_msgs/TwistStamped.h>
#include <sensor_msgs/NavSatFix.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include <mavros_msgs/OverrideRCIn.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/VFR_HUD.h>

#include <QAbstractSpinBox>
#include <QApplication>
#include <QCheckBox>
#include <QDateTime>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMap>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QScreen>
#include <QSettings>
#include <QSpinBox>
#include <QStyle>
#include <QSplitter>
#include <QTabWidget>
#include <QTextStream>
#include <QTimer>
#include <QVariant>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

namespace {
constexpr double kEarthRadiusM = 6371000.0;
constexpr double kFreshStateS = 2.0;
constexpr double kFreshDataS = 2.0;

double deg2rad(double value) { return value * M_PI / 180.0; }
double rad2deg(double value) { return value * 180.0 / M_PI; }

double wrap360(double value) {
    while (value < 0.0) value += 360.0;
    while (value >= 360.0) value -= 360.0;
    return value;
}

double wrap180(double value) {
    while (value > 180.0) value -= 360.0;
    while (value < -180.0) value += 360.0;
    return value;
}

double haversineM(double lat1, double lon1, double lat2, double lon2) {
    const double p1 = deg2rad(lat1);
    const double p2 = deg2rad(lat2);
    const double dp = deg2rad(lat2 - lat1);
    const double dl = deg2rad(lon2 - lon1);
    const double a = std::sin(dp / 2.0) * std::sin(dp / 2.0) +
                     std::cos(p1) * std::cos(p2) *
                     std::sin(dl / 2.0) * std::sin(dl / 2.0);
    return 2.0 * kEarthRadiusM *
           std::atan2(std::sqrt(a), std::sqrt(std::max(0.0, 1.0 - a)));
}

double bearingDeg(double lat1, double lon1, double lat2, double lon2) {
    const double p1 = deg2rad(lat1);
    const double p2 = deg2rad(lat2);
    const double dl = deg2rad(lon2 - lon1);
    const double y = std::sin(dl) * std::cos(p2);
    const double x = std::cos(p1) * std::sin(p2) -
                     std::sin(p1) * std::cos(p2) * std::cos(dl);
    return wrap360(rad2deg(std::atan2(y, x)));
}

QString cleanAnsi(QString text) {
    static const QRegularExpression ansi(
        QStringLiteral("\\x1B(?:[@-Z\\\\-_]|\\[[0-?]*[ -/]*[@-~])"));
    text.remove(ansi);
    return text;
}

bool jsonNumber(
    const QString& json,
    const QString& key,
    double& value) {
    const QString number =
        QStringLiteral("([+-]?(?:\\d+(?:\\.\\d*)?|\\.\\d+)(?:[eE][+-]?\\d+)?)");
    const QRegularExpression expression(
        QStringLiteral("\\\"") + QRegularExpression::escape(key) +
        QStringLiteral("\\\"\\s*:\\s*") + number);
    const QRegularExpressionMatch match = expression.match(json);
    if (!match.hasMatch()) {
        return false;
    }

    bool ok = false;
    const double parsed = match.captured(1).toDouble(&ok);
    if (!ok || !std::isfinite(parsed)) {
        return false;
    }
    value = parsed;
    return true;
}

bool jsonInteger(
    const QString& json,
    const QString& key,
    long long& value) {
    const QRegularExpression expression(
        QStringLiteral("\\\"") + QRegularExpression::escape(key) +
        QStringLiteral("\\\"\\s*:\\s*([+-]?\\d+)"));
    const QRegularExpressionMatch match = expression.match(json);
    if (!match.hasMatch()) {
        return false;
    }

    bool ok = false;
    const qlonglong parsed = match.captured(1).toLongLong(&ok);
    if (!ok) {
        return false;
    }
    value = static_cast<long long>(parsed);
    return true;
}

bool jsonBoolean(
    const QString& json,
    const QString& key,
    bool& value) {
    const QRegularExpression expression(
        QStringLiteral("\\\"") + QRegularExpression::escape(key) +
        QStringLiteral("\\\"\\s*:\\s*(true|false|1|0)"),
        QRegularExpression::CaseInsensitiveOption);
    const QRegularExpressionMatch match = expression.match(json);
    if (!match.hasMatch()) {
        return false;
    }

    const QString parsed = match.captured(1).toLower();
    value = parsed == "true" || parsed == "1";
    return true;
}

bool telemetryText(
    const QString& line,
    const QString& key,
    QString& value) {
    const QRegularExpression expression(
        QStringLiteral("(?:^|[\\s|])") +
        QRegularExpression::escape(key) +
        QStringLiteral("=([^\\s|]+)"));
    const QRegularExpressionMatch match = expression.match(line);
    if (!match.hasMatch()) {
        return false;
    }
    value = match.captured(1);
    return true;
}

bool telemetryNumber(
    const QString& line,
    const QString& key,
    double& value) {
    const QRegularExpression expression(
        QStringLiteral("(?:^|[\\s|])") +
        QRegularExpression::escape(key) +
        QStringLiteral("=([+-]?(?:\\d+(?:\\.\\d*)?|\\.\\d+)(?:[eE][+-]?\\d+)?)"));
    const QRegularExpressionMatch match = expression.match(line);
    if (!match.hasMatch()) {
        return false;
    }
    bool ok = false;
    const double parsed = match.captured(1).toDouble(&ok);
    if (!ok || !std::isfinite(parsed)) {
        return false;
    }
    value = parsed;
    return true;
}
}

class TypingOnlyDoubleSpinBox final : public QDoubleSpinBox {
public:
    explicit TypingOnlyDoubleSpinBox(QWidget* parent = nullptr)
        : QDoubleSpinBox(parent) {
        setFocusPolicy(Qt::StrongFocus);
        setButtonSymbols(QAbstractSpinBox::NoButtons);
        setKeyboardTracking(false);
    }

protected:
    void wheelEvent(QWheelEvent* event) override { event->ignore(); }

    void keyPressEvent(QKeyEvent* event) override {
        const int key = event->key();
        if (key == Qt::Key_Up || key == Qt::Key_Down ||
            key == Qt::Key_PageUp || key == Qt::Key_PageDown) {
            event->ignore();
            return;
        }
        QDoubleSpinBox::keyPressEvent(event);
    }
};

class TypingOnlySpinBox final : public QSpinBox {
public:
    explicit TypingOnlySpinBox(QWidget* parent = nullptr)
        : QSpinBox(parent) {
        setFocusPolicy(Qt::StrongFocus);
        setButtonSymbols(QAbstractSpinBox::NoButtons);
        setKeyboardTracking(false);
    }

protected:
    void wheelEvent(QWheelEvent* event) override { event->ignore(); }

    void keyPressEvent(QKeyEvent* event) override {
        const int key = event->key();
        if (key == Qt::Key_Up || key == Qt::Key_Down ||
            key == Qt::Key_PageUp || key == Qt::Key_PageDown) {
            event->ignore();
            return;
        }
        QSpinBox::keyPressEvent(event);
    }
};

class HybridChasePart3Gui final : public QMainWindow {
public:
    HybridChasePart3Gui()
        : nh_(), private_nh_("~") {
        private_nh_.param<std::string>(
            "controller_package", controller_package_, "test_pkg");
        private_nh_.param<std::string>(
            "controller_executable",
            controller_executable_,
            "hybrid_chase_part3_best_of_both_visson");
        private_nh_.param<std::string>(
            "controller_ns",
            controller_ns_,
            "/hybrid_chase_part3_best_of_both_visson");

        buildUi();
        createParameterDefinitions();
        rebuildParameterTabs();
        applyDefaults(false);
        setupControllerProcess();
        reconnectRos();

        ros_timer_ = new QTimer(this);
        connect(ros_timer_, &QTimer::timeout, this, [this] {
            if (!ros::ok()) {
                close();
                return;
            }
            ros::spinOnce();
            updateUi();
        });
        ros_timer_->start(50);

        appendLocalLog(
            QString("GPS + Vision Fusion GUI ready with %1 backend-matched parameters.")
                .arg(params_.size()));
    }

    ~HybridChasePart3Gui() override {
        if (controller_process_ &&
            controller_process_->state() != QProcess::NotRunning) {
            controller_process_->kill();
            controller_process_->waitForFinished(500);
        }
    }

private:
    struct ParamDef {
        enum Type { Double, Int, Bool, String };

        QString tab;
        QString name;
        Type type;
        QVariant default_value;
        double min_value = 0.0;
        double max_value = 0.0;
        double step = 0.1;
        int decimals = 4;
        QWidget* editor = nullptr;
    };

    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;

    std::string controller_package_;
    std::string controller_executable_;
    std::string controller_ns_;

    ros::Subscriber hunter_state_sub_;
    ros::Subscriber target_state_sub_;
    ros::Subscriber hunter_gps_sub_;
    ros::Subscriber target_gps_sub_;
    ros::Subscriber hunter_alt_sub_;
    ros::Subscriber target_alt_sub_;
    ros::Subscriber hunter_vel_sub_;
    ros::Subscriber target_vel_sub_;
    ros::Subscriber hunter_vfr_sub_;
    ros::Subscriber target_vfr_sub_;
    ros::Subscriber vision_input_sub_;
    ros::Subscriber rosout_sub_;

    ros::Publisher abort_pub_;
    ros::Publisher rc_override_pub_;
    ros::ServiceClient set_mode_client_;

    QTimer* ros_timer_ = nullptr;
    QProcess* controller_process_ = nullptr;
    bool stop_requested_ = false;
    QString control_phase_ = "PURSUIT";
    double controller_camera_error_deg_ = 0.0;
    double controller_camera_blend_ = 0.0;
    double controller_desired_closing_mps_ = 0.0;
    double controller_throttle_ = 0.0;
    double controller_adaptive_trim_ = 0.0;
    double controller_stopping_distance_m_ = 0.0;
    bool controller_camera_recover_ = false;
    bool controller_braking_ = false;
    bool camera_log_valid_ = false;
    bool energy_log_valid_ = false;
    bool vision_log_valid_ = false;

    QString controller_vision_state_ = "WAIT";
    int controller_vision_target_id_ = -1;
    bool controller_vision_target_valid_ = false;
    bool controller_vision_confirmed_ = false;
    bool controller_vision_in_zone_ = false;
    bool controller_vision_size_ok_ = false;
    double controller_vision_confidence_ = 0.0;
    double controller_vision_age_s_ = 0.0;
    double controller_vision_frame_age_ms_ = 0.0;
    double controller_vision_error_x_ = 0.0;
    double controller_vision_error_y_ = 0.0;
    double controller_vision_pred_x_ = 0.0;
    double controller_vision_pred_y_ = 0.0;
    double controller_vision_rate_x_ = 0.0;
    double controller_vision_rate_y_ = 0.0;
    double controller_vision_yaw_deg_ = 0.0;
    double controller_vision_pitch_deg_ = 0.0;
    double controller_vision_innovation_deg_ = 0.0;
    double controller_vision_quality_ = 0.0;
    double controller_vision_weight_ = 0.0;
    double controller_vision_pitch_bias_deg_ = 0.0;

    QTabWidget* parameter_tabs_ = nullptr;
    QPlainTextEdit* log_view_ = nullptr;
    QLabel* top_status_ = nullptr;
    QLabel* phase_banner_ = nullptr;

    QLabel* hunter_link_ = nullptr;
    QLabel* target_link_ = nullptr;
    QLabel* hunter_data_ = nullptr;
    QLabel* target_data_ = nullptr;
    QLabel* hunter_gps_status_ = nullptr;
    QLabel* target_gps_status_ = nullptr;
    QLabel* armed_status_ = nullptr;
    QLabel* mode_status_ = nullptr;
    QLabel* controller_status_ = nullptr;
    QLabel* vision_topic_status_ = nullptr;

    QLabel* hunter_position_ = nullptr;
    QLabel* target_position_ = nullptr;
    QLabel* hunter_altitude_ = nullptr;
    QLabel* target_altitude_ = nullptr;
    QLabel* hunter_speed_ = nullptr;
    QLabel* target_speed_ = nullptr;
    QLabel* hunter_airspeed_ = nullptr;
    QLabel* target_airspeed_ = nullptr;
    QLabel* hunter_course_ = nullptr;
    QLabel* target_bearing_ = nullptr;
    QLabel* distance_ = nullptr;
    QLabel* closing_speed_ = nullptr;
    QLabel* vector_error_ = nullptr;
    QLabel* camera_error_ = nullptr;
    QLabel* camera_blend_ = nullptr;
    QLabel* desired_closing_ = nullptr;
    QLabel* throttle_command_ = nullptr;
    QLabel* adaptive_trim_ = nullptr;
    QLabel* brake_status_ = nullptr;

    QLabel* vision_mode_ = nullptr;
    QLabel* vision_state_ = nullptr;
    QLabel* vision_target_id_ = nullptr;
    QLabel* vision_confidence_ = nullptr;
    QLabel* vision_age_ = nullptr;
    QLabel* vision_center_ = nullptr;
    QLabel* vision_error_xy_ = nullptr;
    QLabel* vision_prediction_xy_ = nullptr;
    QLabel* vision_rate_xy_ = nullptr;
    QLabel* vision_angles_ = nullptr;
    QLabel* vision_innovation_ = nullptr;
    QLabel* vision_quality_ = nullptr;
    QLabel* vision_weight_ = nullptr;
    QLabel* vision_pitch_bias_ = nullptr;
    QLabel* vision_zone_ = nullptr;

    std::vector<ParamDef> params_;
    std::map<QString, QFormLayout*> forms_;
    QMap<QWidget*, QVariant> confirmed_values_;
    bool suppress_confirmation_ = false;

    mavros_msgs::State hunter_state_;
    mavros_msgs::State target_state_;
    sensor_msgs::NavSatFix hunter_gps_;
    sensor_msgs::NavSatFix target_gps_;
    geometry_msgs::TwistStamped hunter_velocity_;
    geometry_msgs::TwistStamped target_velocity_;
    mavros_msgs::VFR_HUD hunter_vfr_;
    mavros_msgs::VFR_HUD target_vfr_;

    double hunter_rel_alt_ = 0.0;
    double target_rel_alt_ = 0.0;
    bool hunter_gps_valid_ = false;
    bool target_gps_valid_ = false;

    ros::Time hunter_state_stamp_;
    ros::Time target_state_stamp_;
    ros::Time hunter_gps_stamp_;
    ros::Time target_gps_stamp_;
    ros::Time hunter_alt_stamp_;
    ros::Time target_alt_stamp_;
    ros::Time hunter_vel_stamp_;
    ros::Time target_vel_stamp_;
    ros::Time hunter_vfr_stamp_;
    ros::Time target_vfr_stamp_;
    ros::Time vision_input_stamp_;
    ros::Time vision_log_stamp_;

    bool vision_input_packet_valid_ = false;
    bool vision_input_target_valid_ = false;
    bool vision_input_in_zone_ = false;
    bool vision_input_size_ok_ = false;
    long long vision_input_target_id_ = -1;
    double vision_input_confidence_ = 0.0;
    double vision_input_center_x_px_ = 0.0;
    double vision_input_center_y_px_ = 0.0;
    double vision_input_frame_age_ms_ = 0.0;

    void buildUi() {
        setWindowTitle("TUNGA | HyperChase GPS + Vision Fusion Control");

        // Start at a comfortable size relative to the current screen.
        // The user can freely enlarge or shrink the window afterward.
        const QRect available =
            QApplication::primaryScreen()->availableGeometry();
        const int initial_width =
            qBound(760, static_cast<int>(available.width() * 0.86),
                   available.width());
        const int initial_height =
            qBound(560, static_cast<int>(available.height() * 0.86),
                   available.height());

        resize(initial_width, initial_height);
        setMinimumSize(720, 520);

        auto* central = new QWidget(this);
        auto* root = new QVBoxLayout(central);
        root->setContentsMargins(12, 10, 12, 10);
        root->setSpacing(8);

        auto* title_row = new QHBoxLayout;
        auto* title = new QLabel("HYPERCHASE GPS + VISION FUSION CONTROL");
        title->setObjectName("title");
        title_row->addWidget(title);
        title_row->addStretch();

        auto* clock = new QLabel;
        clock->setObjectName("clock");
        title_row->addWidget(clock);
        root->addLayout(title_row);

        auto* clock_timer = new QTimer(this);
        connect(clock_timer, &QTimer::timeout, this, [clock] {
            clock->setText(
                QDateTime::currentDateTime().toString("dd.MM.yyyy  hh:mm:ss"));
        });
        clock_timer->start(1000);

        auto* control_bar = new QFrame;
        control_bar->setObjectName("controlBar");
        auto* controls = new QGridLayout(control_bar);
        controls->setContentsMargins(10, 8, 10, 8);
        controls->setHorizontalSpacing(7);
        controls->setVerticalSpacing(6);

        auto* start_node = makeButton("▶  START NODE", "startButton");
        auto* stop_node = makeButton("■  STOP NODE", "stopButton");
        auto* emergency =
            makeButton("⚠  EMERGENCY: AUTO + STOP", "emergencyButton");
        auto* release_rc =
            makeButton("↺  RESET RC OVERRIDE", "resetButton");
        auto* save = makeButton("SAVE PARAMETERS", "normalButton");
        auto* load = makeButton("LOAD PARAMETERS", "normalButton");
        auto* defaults = makeButton("RESET DEFAULTS", "normalButton");
        auto* reconnect = makeButton("RECONNECT LINKS", "normalButton");

        const QList<QPushButton*> control_buttons = {
            start_node, stop_node, emergency, release_rc,
            save, load, defaults, reconnect
        };
        for (QPushButton* button : control_buttons) {
            button->setSizePolicy(
                QSizePolicy::Expanding, QSizePolicy::Fixed);
        }

        controls->addWidget(start_node, 0, 0);
        controls->addWidget(stop_node, 0, 1);
        controls->addWidget(emergency, 0, 2);
        controls->addWidget(release_rc, 0, 3);

        controls->addWidget(save, 1, 0);
        controls->addWidget(load, 1, 1);
        controls->addWidget(defaults, 1, 2);
        controls->addWidget(reconnect, 1, 3);

        top_status_ = new QLabel("SAFE DEFAULTS LOADED");
        top_status_->setObjectName("topStatus");
        top_status_->setAlignment(Qt::AlignCenter);
        top_status_->setWordWrap(true);
        controls->addWidget(top_status_, 0, 4, 2, 1);

        controls->setColumnStretch(0, 1);
        controls->setColumnStretch(1, 1);
        controls->setColumnStretch(2, 2);
        controls->setColumnStretch(3, 1);
        controls->setColumnStretch(4, 1);

        root->addWidget(control_bar);

        connect(start_node, &QPushButton::clicked,
                this, [this] { startNode(); });
        connect(stop_node, &QPushButton::clicked,
                this, [this] { stopNode(); });
        connect(emergency, &QPushButton::clicked,
                this, [this] { emergencyAutoStop(); });
        connect(release_rc, &QPushButton::clicked,
                this, [this] { releaseRcOverride(); });
        connect(save, &QPushButton::clicked,
                this, [this] { saveParameters(); });
        connect(load, &QPushButton::clicked,
                this, [this] { loadParameters(); });
        connect(defaults, &QPushButton::clicked,
                this, [this] { resetDefaultsWithConfirmation(); });
        connect(reconnect, &QPushButton::clicked,
                this, [this] { reconnectRos(); });

        phase_banner_ = new QLabel("PHASE: NODE STOPPED");
        phase_banner_->setAlignment(Qt::AlignCenter);
        phase_banner_->setObjectName("phaseWaiting");
        root->addWidget(phase_banner_);

        auto* upper = new QSplitter(Qt::Horizontal);
        upper->addWidget(buildConnectionPanel());
        upper->addWidget(buildLivePanel());
        upper->addWidget(buildVisionPanel());
        upper->setStretchFactor(0, 1);
        upper->setStretchFactor(1, 2);
        upper->setStretchFactor(2, 2);
        upper->setChildrenCollapsible(true);
        upper->setHandleWidth(5);
        root->addWidget(upper);

        auto* vertical = new QSplitter(Qt::Vertical);

        parameter_tabs_ = new QTabWidget;
        parameter_tabs_->setUsesScrollButtons(true);
        parameter_tabs_->setElideMode(Qt::ElideNone);
        parameter_tabs_->setDocumentMode(true);
        vertical->addWidget(parameter_tabs_);

        log_view_ = new QPlainTextEdit;
        log_view_->setReadOnly(true);
        log_view_->setMaximumBlockCount(1800);
        log_view_->setPlaceholderText("ROS and controller logs appear here...");

        auto* log_group = new QGroupBox("ROS / CONTROLLER LOGS");
        auto* log_layout = new QVBoxLayout(log_group);
        log_layout->addWidget(log_view_);
        vertical->addWidget(log_group);
        vertical->setStretchFactor(0, 4);
        vertical->setStretchFactor(1, 2);

        root->addWidget(vertical, 1);
        setCentralWidget(central);
        applyTheme();
    }

    QPushButton* makeButton(
        const QString& text,
        const QString& object_name) {
        auto* button = new QPushButton(text);
        button->setObjectName(object_name);
        button->setMinimumHeight(38);
        return button;
    }

    QWidget* buildConnectionPanel() {
        auto* group = new QGroupBox("CONNECTION & DATA STATUS");
        auto* grid = new QGridLayout(group);

        hunter_link_ = statusLabel("Hunter FCU: NO LINK");
        target_link_ = statusLabel("Target FCU: NO LINK");
        hunter_data_ = statusLabel("Hunter Data: NO DATA");
        target_data_ = statusLabel("Target Flight Data: NO DATA");
        hunter_gps_status_ = statusLabel("Hunter GPS: NO DATA");
        target_gps_status_ = statusLabel("Target GPS: NO DATA");
        vision_topic_status_ = statusLabel("Vision Topic: NO DATA");
        controller_status_ = statusLabel("Controller: STOPPED");

        armed_status_ = valueLabel("NO");
        mode_status_ = valueLabel("?");

        grid->addWidget(hunter_link_, 0, 0);
        grid->addWidget(target_link_, 0, 1);
        grid->addWidget(hunter_data_, 1, 0);
        grid->addWidget(target_data_, 1, 1);
        grid->addWidget(hunter_gps_status_, 2, 0);
        grid->addWidget(target_gps_status_, 2, 1);
        grid->addWidget(vision_topic_status_, 3, 0, 1, 2);
        grid->addWidget(controller_status_, 4, 0, 1, 2);

        grid->addWidget(new QLabel("Hunter Armed"), 5, 0);
        grid->addWidget(armed_status_, 5, 1);
        grid->addWidget(new QLabel("Hunter Mode"), 6, 0);
        grid->addWidget(mode_status_, 6, 1);
        return group;
    }

    QWidget* buildLivePanel() {
        auto* group = new QGroupBox("LIVE HUNTER / TARGET DATA");
        auto* grid = new QGridLayout(group);

        hunter_position_ = valueLabel("--");
        target_position_ = valueLabel("--");
        hunter_altitude_ = valueLabel("--");
        target_altitude_ = valueLabel("--");
        hunter_speed_ = valueLabel("--");
        target_speed_ = valueLabel("--");
        hunter_airspeed_ = valueLabel("--");
        target_airspeed_ = valueLabel("--");
        hunter_course_ = valueLabel("--");
        target_bearing_ = valueLabel("--");
        distance_ = valueLabel("--");
        closing_speed_ = valueLabel("--");
        vector_error_ = valueLabel("--");
        camera_error_ = valueLabel("--");
        camera_blend_ = valueLabel("--");
        desired_closing_ = valueLabel("--");
        throttle_command_ = valueLabel("--");
        adaptive_trim_ = valueLabel("--");
        brake_status_ = valueLabel("--");

        addMetric(grid, 0, 0, "Hunter GPS", hunter_position_);
        addMetric(grid, 0, 2, "Target GPS", target_position_);
        addMetric(grid, 1, 0, "Hunter Rel Alt", hunter_altitude_);
        addMetric(grid, 1, 2, "Target Rel Alt", target_altitude_);
        addMetric(grid, 2, 0, "Hunter Ground Speed", hunter_speed_);
        addMetric(grid, 2, 2, "Target Ground Speed", target_speed_);
        addMetric(grid, 3, 0, "Hunter Airspeed", hunter_airspeed_);
        addMetric(grid, 3, 2, "Target Airspeed", target_airspeed_);
        addMetric(grid, 4, 0, "Hunter Course", hunter_course_);
        addMetric(grid, 4, 2, "Distance", distance_);
        addMetric(grid, 5, 0, "Target Bearing", target_bearing_);
        addMetric(grid, 5, 2, "Closing Speed", closing_speed_);
        addMetric(grid, 6, 0, "Vector Error", vector_error_);
        addMetric(grid, 6, 2, "Camera Error", camera_error_);
        addMetric(grid, 7, 0, "Camera Lock Blend", camera_blend_);
        addMetric(grid, 7, 2, "Desired Closing", desired_closing_);
        addMetric(grid, 8, 0, "Throttle Command", throttle_command_);
        addMetric(grid, 8, 2, "Adaptive Trim", adaptive_trim_);
        addMetric(grid, 9, 0, "Capture Brake", brake_status_);
        return group;
    }

    QWidget* buildVisionPanel() {
        auto* group = new QGroupBox("LIVE VISION FUSION");
        auto* grid = new QGridLayout(group);

        vision_mode_ = valueLabel("--");
        vision_state_ = valueLabel("WAIT");
        vision_target_id_ = valueLabel("--");
        vision_confidence_ = valueLabel("--");
        vision_age_ = valueLabel("--");
        vision_center_ = valueLabel("--");
        vision_error_xy_ = valueLabel("--");
        vision_prediction_xy_ = valueLabel("--");
        vision_rate_xy_ = valueLabel("--");
        vision_angles_ = valueLabel("--");
        vision_innovation_ = valueLabel("--");
        vision_quality_ = valueLabel("--");
        vision_weight_ = valueLabel("--");
        vision_pitch_bias_ = valueLabel("--");
        vision_zone_ = valueLabel("--");

        addMetric(grid, 0, 0, "Config", vision_mode_);
        addMetric(grid, 0, 2, "Fusion State", vision_state_);
        addMetric(grid, 1, 0, "Target ID", vision_target_id_);
        addMetric(grid, 1, 2, "Confidence", vision_confidence_);
        addMetric(grid, 2, 0, "Age / Frame", vision_age_);
        addMetric(grid, 2, 2, "Center px", vision_center_);
        addMetric(grid, 3, 0, "Filtered Error X/Y", vision_error_xy_);
        addMetric(grid, 3, 2, "Predicted X/Y", vision_prediction_xy_);
        addMetric(grid, 4, 0, "Rate X/Y", vision_rate_xy_);
        addMetric(grid, 4, 2, "Yaw / Pitch", vision_angles_);
        addMetric(grid, 5, 0, "GPS Innovation", vision_innovation_);
        addMetric(grid, 5, 2, "Quality", vision_quality_);
        addMetric(grid, 6, 0, "Control Weight", vision_weight_);
        addMetric(grid, 6, 2, "Pitch Bias", vision_pitch_bias_);
        addMetric(grid, 7, 0, "Yellow Zone / Size", vision_zone_);
        return group;
    }

    static void addMetric(
        QGridLayout* grid,
        int row,
        int column,
        const QString& name,
        QLabel* value) {
        auto* label = new QLabel(name);
        label->setObjectName("metricName");
        grid->addWidget(label, row, column);
        grid->addWidget(value, row, column + 1);
    }

    QLabel* statusLabel(const QString& text) {
        auto* label = new QLabel("●  " + text);
        setIndicator(label, false);
        return label;
    }

    QLabel* valueLabel(const QString& text) {
        auto* label = new QLabel(text);
        label->setObjectName("valueLabel");
        return label;
    }

    void setIndicator(
        QLabel* label,
        bool ok,
        bool warning = false) {
        const char* color =
            warning ? "#f6c344" : (ok ? "#38d996" : "#ef5b67");
        label->setStyleSheet(
            QString("font-weight:700;color:%1;").arg(color));
    }

    void setStatusLine(
        QLabel* label,
        const QString& title,
        bool ok,
        const QString& detail,
        bool warning = false) {
        label->setText(
            QString("●  %1: %2").arg(title, detail));
        setIndicator(label, ok, warning);
    }

    void setupControllerProcess() {
        controller_process_ = new QProcess(this);
        controller_process_->setProcessChannelMode(QProcess::MergedChannels);

        connect(
            controller_process_,
            &QProcess::readyReadStandardOutput,
            this,
            [this] {
                QString output = QString::fromLocal8Bit(
                    controller_process_->readAllStandardOutput());
                output = cleanAnsi(output);

                const QStringList lines =
                    output.split('\n', QString::SkipEmptyParts);
                for (const QString& line : lines) {
                    parseControllerTelemetry(line);
                    log_view_->appendPlainText(
                        QDateTime::currentDateTime()
                            .toString("hh:mm:ss.zzz") +
                        "  [CONTROLLER] " + line);
                }
            });

        connect(
            controller_process_,
            QOverload<int, QProcess::ExitStatus>::of(
                &QProcess::finished),
            this,
            [this](int exit_code, QProcess::ExitStatus status) {
                const QString reason =
                    stop_requested_
                        ? "stopped by GUI"
                        : (status == QProcess::NormalExit
                               ? "normal exit"
                               : "unexpected exit");

                appendLocalLog(
                    QString("Controller %1, code=%2")
                        .arg(reason)
                        .arg(exit_code));

                stop_requested_ = false;
                top_status_->setText("NODE STOPPED");
                updatePhase();
            });

        connect(
            controller_process_,
            &QProcess::errorOccurred,
            this,
            [this](QProcess::ProcessError error) {
                appendLocalLog(
                    QString("Controller process error: %1")
                        .arg(static_cast<int>(error)));
                top_status_->setText("NODE PROCESS ERROR");
            });
    }

    void addDouble(
        const QString& tab,
        const QString& name,
        double default_value,
        double min_value,
        double max_value,
        double step,
        int decimals) {
        params_.push_back(
            {tab,
             name,
             ParamDef::Double,
             default_value,
             min_value,
             max_value,
             step,
             decimals,
             nullptr});
    }

    void addInt(
        const QString& tab,
        const QString& name,
        int default_value,
        int min_value,
        int max_value,
        int step) {
        params_.push_back(
            {tab,
             name,
             ParamDef::Int,
             default_value,
             static_cast<double>(min_value),
             static_cast<double>(max_value),
             static_cast<double>(step),
             0,
             nullptr});
    }

    void addBool(
        const QString& tab,
        const QString& name,
        bool default_value) {
        params_.push_back(
            {tab,
             name,
             ParamDef::Bool,
             default_value,
             0.0,
             1.0,
             1.0,
             0,
             nullptr});
    }

    void addString(
        const QString& tab,
        const QString& name,
        const QString& default_value) {
        params_.push_back(
            {tab,
             name,
             ParamDef::String,
             default_value,
             0.0,
             0.0,
             0.0,
             0,
             nullptr});
    }

    void createParameterDefinitions() {
        // General / direct FBWA backend
        addString("General", "target_ns", QString("/target"));
        addString("General", "hunter_ns", QString("/hunter"));
        addString("General", "fbw_mode", QString("FBWA"));
        addString("General", "auto_mode", QString("AUTO"));
        addDouble("General", "stop_dist_m", 3.0, 0.1, 1000, 0.1, 4);
        addDouble("General", "min_gps_age_s", 1.0, 0.01, 10, 0.05, 4);
        addDouble("General", "chase_alt_offset_m", 0.0, -200, 200, 0.5, 4);
        addDouble("General", "loop_hz", 50.0, 1, 200, 1, 4);
        addDouble("General", "cruise_throttle", 0.70, 0, 1, 0.01, 4);
        addDouble("General", "k_alt_to_pitch", 0.60, 0, 5, 0.01, 4);
        addDouble("General", "pitch_up_max_deg", 15.0, 0, 60, 0.5, 4);
        addDouble("General", "pitch_down_max_deg", 15.0, 0, 60, 0.5, 4);
        addBool("General", "use_gps_course", true);
        addDouble("General", "course_min_speed_mps", 2.0, 0, 100, 0.1, 4);

        // Formation-distance controller: true aircraft-to-aircraft distance.
        addBool("Formation", "energy_throttle_enabled", true);
        addDouble("Formation", "formation_dist_min_m", 40.0, 5, 500, 1, 3);
        addDouble("Formation", "formation_dist_ref_m", 45.0, 5, 500, 1, 3);
        addDouble("Formation", "formation_dist_max_m", 50.0, 5, 500, 1, 3);
        addDouble("Formation", "formation_far_dist_m", 120.0, 10, 2000, 5, 3);
        addDouble("Formation", "formation_close_retreat_mps", 2.0, 0, 20, 0.1, 3);
        addDouble("Formation", "formation_far_closing_mps", 5.0, 0, 30, 0.1, 3);
        addDouble("Formation", "formation_max_closing_mps", 6.0, 0, 40, 0.1, 3);

        // Formation capture/hold: once the hunter reaches the moving follow point,
        // stop chasing it as a waypoint and match the target motion smoothly.
        addBool("Formation Hold", "formation_hold_enabled", true);
        addDouble("Formation Hold", "formation_hold_enter_dist_m", 12.0, 1, 100, 0.5, 3);
        addDouble("Formation Hold", "formation_hold_exit_dist_m", 22.0, 1, 150, 0.5, 3);
        addDouble("Formation Hold", "formation_hold_sep_margin_m", 8.0, 0, 100, 0.5, 3);
        addDouble("Formation Hold", "formation_hold_min_target_mps", 3.0, 0, 50, 0.1, 3);
        addDouble("Formation Hold", "formation_hold_k_long_s", 0.10, 0, 2, 0.01, 3);
        addDouble("Formation Hold", "formation_hold_k_lat_s", 0.16, 0, 2, 0.01, 3);
        addDouble("Formation Hold", "formation_hold_corr_vel_max_mps", 1.8, 0.1, 20, 0.1, 3);
        addDouble("Formation Hold", "formation_hold_long_vel_max_mps", 1.5, 0.1, 20, 0.1, 3);
        addDouble("Formation Hold", "formation_hold_turn_ff_gain", 0.30, 0, 2, 0.01, 3);
        addDouble("Formation Hold", "formation_hold_turn_ff_max_mps", 2.0, 0, 20, 0.1, 3);
        addDouble("Formation Hold", "formation_hold_roll_max_deg", 24.0, 0, 80, 0.5, 3);
        addDouble("Formation Hold", "formation_hold_roll_turn_max_deg", 45.0, 0, 80, 0.5, 3);
        addDouble("Formation Hold", "formation_hold_align_full_deg", 35.0, 0, 179, 1, 3);
        addDouble("Formation Hold", "formation_hold_align_zero_deg", 100.0, 1, 180, 1, 3);
        addDouble("Formation Hold", "formation_ref_slew_mps", 1.0, 0.05, 20, 0.05, 3);

        // Smart capture gate and predictive braking. HOLD is entered only after
        // distance, closing speed and camera alignment are all under control.
        addDouble("Capture & Brake", "formation_hold_enter_closing_max_mps", 0.8, 0, 20, 0.1, 3);
        addDouble("Capture & Brake", "formation_hold_exit_closing_max_mps", 3.0, 0, 30, 0.1, 3);
        addDouble("Capture & Brake", "formation_hold_enter_camera_err_deg", 25.0, 0, 180, 1, 3);
        addDouble("Capture & Brake", "formation_hold_exit_camera_err_deg", 55.0, 0, 180, 1, 3);
        addDouble("Capture & Brake", "formation_hold_sep_exit_margin_m", 4.0, 0, 100, 0.5, 3);
        addDouble("Capture & Brake", "formation_hold_lookahead_time_s", 1.0, 0, 10, 0.1, 3);
        addDouble("Capture & Brake", "formation_hold_lookahead_min_m", 12.0, 0, 200, 0.5, 3);
        addDouble("Capture & Brake", "formation_hold_lookahead_max_m", 30.0, 0, 500, 0.5, 3);
        addDouble("Capture & Brake", "formation_brake_decel_mps2", 0.80, 0.05, 20, 0.05, 3);
        addDouble("Capture & Brake", "formation_brake_reaction_s", 0.75, 0, 10, 0.05, 3);
        addDouble("Capture & Brake", "formation_brake_buffer_m", 3.0, 0, 100, 0.5, 3);
        addDouble("Capture & Brake", "formation_speed_deadband_m", 1.5, 0, 50, 0.1, 3);
        addDouble("Capture & Brake", "formation_capture_closing_cap_mps", 1.2, 0, 20, 0.1, 3);

        // Dynamic follow-point spacing used by the trajectory MPC.
        addBool("Formation", "dynamic_follow_enabled", true);
        addDouble("Formation", "dynamic_follow_bank_start_deg", 15.0, 0, 80, 1, 3);
        addDouble("Formation", "dynamic_follow_bank_full_deg", 45.0, 1, 89, 1, 3);
        addDouble("Formation", "dynamic_follow_turn_full_dps", 22.0, 1, 180, 1, 3);
        addDouble("Formation", "dynamic_follow_extra_m", 4.0, 0, 50, 0.5, 3);

        // Calibrated throttle envelope for the strong propulsion system.
        // Trim is the efficient level-flight region; caps open only as needed.
        addBool("Energy Throttle", "energy_use_trim_ff", true);
        addDouble("Energy Throttle", "energy_thr_trim", 0.526, 0, 1, 0.001, 4);
        addDouble("Energy Throttle", "energy_trim_speed_mps", 19.0, 0, 60, 0.1, 3);
        addDouble("Energy Throttle", "energy_thr_speed_ff_gain", 0.0030, -0.1, 0.1, 0.0005, 4);
        addDouble("Energy Throttle", "energy_thr_normal_cap", 0.545, 0, 1, 0.001, 4);
        addDouble("Energy Throttle", "energy_thr_turn_cap", 0.558, 0, 1, 0.001, 4);
        addDouble("Energy Throttle", "energy_thr_far_cap", 0.575, 0, 1, 0.001, 4);
        addDouble("Energy Throttle", "energy_thr_stall_cap", 0.590, 0, 1, 0.001, 4);
        addDouble("Energy Throttle", "energy_turn_comp_hard_max", 0.040, 0, 0.5, 0.005, 4);
        addDouble("Energy Throttle", "energy_thr_slew_per_s", 0.12, 0.01, 2, 0.01, 3);
        addDouble("Energy Throttle", "energy_stall_slew_per_s", 0.30, 0.01, 3, 0.01, 3);

        // Adaptive trim learns the level-flight throttle of each aircraft while
        // separate up/down slew rates let the controller brake faster than it accelerates.
        addDouble("Adaptive Energy", "energy_thr_slew_up_per_s", 0.10, 0.001, 3, 0.01, 3);
        addDouble("Adaptive Energy", "energy_thr_slew_down_per_s", 0.35, 0.001, 3, 0.01, 3);
        addDouble("Adaptive Energy", "energy_antiwindup_backcalc_gain", 2.0, 0, 20, 0.1, 3);
        addBool("Adaptive Energy", "energy_adaptive_trim_enabled", true);
        addDouble("Adaptive Energy", "energy_adaptive_trim_gain", 0.0008, 0, 0.1, 0.0001, 5);
        addDouble("Adaptive Energy", "energy_adaptive_trim_rate_max_per_s", 0.0020, 0, 0.1, 0.0005, 5);
        addDouble("Adaptive Energy", "energy_adaptive_trim_min", 0.480, 0, 1, 0.001, 4);
        addDouble("Adaptive Energy", "energy_adaptive_trim_max", 0.560, 0, 1, 0.001, 4);
        addDouble("Adaptive Energy", "energy_adaptive_trim_bank_max_deg", 12.0, 0, 90, 0.5, 3);
        addDouble("Adaptive Energy", "energy_adaptive_trim_pitch_max_deg", 5.0, 0, 45, 0.5, 3);
        addDouble("Adaptive Energy", "energy_adaptive_trim_closing_max_mps", 1.0, 0, 20, 0.1, 3);
        addBool("Adaptive Energy", "energy_use_wind_estimate", true);
        addDouble("Adaptive Energy", "energy_max_wind_estimate_mps", 18.0, 0, 60, 0.5, 3);

        // Airspeed / energy feedback and stall protection.
        addBool("Airspeed & Stall", "thr_use_airspeed", true);
        addDouble("Airspeed & Stall", "thr_airspeed_timeout_s", 0.8, 0.05, 5, 0.05, 3);
        addDouble("Airspeed & Stall", "thr_k_airspeed_p", 0.022, 0, 1, 0.001, 4);
        addDouble("Airspeed & Stall", "thr_k_airspeed_i", 0.004, 0, 1, 0.001, 4);
        addDouble("Airspeed & Stall", "thr_airspeed_i_max", 0.10, 0, 1, 0.01, 3);
        addDouble("Airspeed & Stall", "thr_airspeed_closing_gain", 0.45, 0, 2, 0.01, 3);
        addDouble("Airspeed & Stall", "thr_airspeed_closing_add_max_mps", 1.5, 0, 20, 0.1, 3);
        addDouble("Airspeed & Stall", "thr_airspeed_retreat_sub_max_mps", 1.0, 0, 20, 0.1, 3);
        addDouble("Airspeed & Stall", "stall_speed_level_mps", 12.0, 3, 50, 0.5, 3);
        addDouble("Airspeed & Stall", "stall_speed_margin", 1.22, 1.0, 2.0, 0.01, 3);
        addDouble("Airspeed & Stall", "stall_warn_margin_mps", 2.0, 0, 15, 0.1, 3);
        addDouble("Airspeed & Stall", "stall_thr_boost_k", 0.060, 0, 1, 0.005, 4);
        addDouble("Airspeed & Stall", "stall_thr_boost_max", 0.24, 0, 1, 0.01, 3);
        addDouble("Airspeed & Stall", "stall_thr_floor", 0.72, 0, 1, 0.01, 3);
        addDouble("Airspeed & Stall", "stall_roll_min_scale", 0.55, 0.1, 1, 0.01, 3);
        addDouble("Airspeed & Stall", "stall_pitch_up_min_scale", 0.35, 0.1, 1, 0.01, 3);

        // Turn/altitude feed-forward and maneuver authority restoration.
        addDouble("Pitch Energy", "thr_turn_comp_gain", 0.060, 0, 1, 0.005, 4);
        addDouble("Pitch Energy", "thr_turn_comp_max", 0.040, 0, 1, 0.005, 4);
        addDouble("Pitch Energy", "thr_alt_energy_gain", 0.004, 0, 0.1, 0.001, 4);
        addDouble("Pitch Energy", "thr_alt_energy_max", 0.10, 0, 1, 0.01, 3);
        addDouble("Pitch Energy", "maneuver_roll_restore_gain", 0.75, 0, 1, 0.01, 3);
        addBool("Pitch Energy", "energy_pitch_protect_enabled", true);
        addDouble("Pitch Energy", "energy_pitch_overspeed_start_mps", 0.6, 0, 20, 0.1, 3);
        addDouble("Pitch Energy", "energy_pitch_overspeed_full_mps", 2.5, 0, 30, 0.1, 3);
        addDouble("Pitch Energy", "energy_pitch_closing_start_mps", 0.8, 0, 20, 0.1, 3);
        addDouble("Pitch Energy", "energy_pitch_closing_full_mps", 3.5, 0, 30, 0.1, 3);
        addDouble("Pitch Energy", "energy_pitch_down_min_scale", 0.20, 0, 1, 0.01, 3);

        // Geometric camera boresight lock. The target bearing is blended into
        // navigation and the MPC penalizes leaving the useful camera field of view.
        addBool("Camera Lock", "camera_lock_enabled", true);
        addDouble("Camera Lock", "camera_yaw_offset_deg", 0.0, -180, 180, 0.5, 3);
        addDouble("Camera Lock", "camera_center_deadband_deg", 3.0, 0, 90, 0.5, 3);
        addDouble("Camera Lock", "camera_lock_near_dist_m", 80.0, 0, 2000, 5, 3);
        addDouble("Camera Lock", "camera_lock_far_dist_m", 180.0, 0, 5000, 5, 3);
        addDouble("Camera Lock", "camera_lock_min_blend", 0.12, 0, 1, 0.01, 3);
        addDouble("Camera Lock", "camera_lock_near_blend", 0.58, 0, 1, 0.01, 3);
        addDouble("Camera Lock", "camera_lock_hold_blend", 0.72, 0, 1, 0.01, 3);
        addDouble("Camera Lock", "camera_soft_fov_half_deg", 30.0, 1, 179, 1, 3);
        addDouble("Camera Lock", "camera_recover_enter_deg", 48.0, 1, 180, 1, 3);
        addDouble("Camera Lock", "camera_recover_exit_deg", 22.0, 0, 180, 1, 3);
        addDouble("Camera Lock", "camera_roll_restore_start_deg", 22.0, 0, 180, 1, 3);
        addDouble("Camera Lock", "camera_roll_restore_full_deg", 65.0, 1, 180, 1, 3);
        addDouble("Camera Lock", "mpc_q_camera", 4.0, 0, 200, 0.1, 3);
        addDouble("Camera Lock", "mpc_q_camera_fov", 16.0, 0, 500, 0.5, 3);

        // Vision input and acquisition.  The GUI monitors the same String topic
        // independently, while the backend remains the only flight controller.
        addBool("Vision Input", "vision_assist_enabled", true);
        addBool("Vision Input", "vision_shadow_mode", false);
        addString("Vision Input", "vision_topic", QString("/target_data"));
        addBool("Vision Input", "vision_require_target_id", true);
        addInt("Vision Input", "vision_acquire_frames", 3, 1, 30, 1);
        addDouble("Vision Input", "vision_min_confidence", 0.40, 0, 1, 0.01, 3);
        addDouble("Vision Input", "vision_full_confidence", 0.75, 0, 1, 0.01, 3);
        addDouble("Vision Input", "vision_timeout_s", 0.30, 0.02, 5, 0.01, 3);
        addDouble("Vision Input", "vision_full_quality_age_s", 0.08, 0, 5, 0.01, 3);
        addDouble("Vision Input", "vision_max_frame_age_ms", 220.0, 1, 5000, 10, 1);
        addDouble("Vision Input", "vision_image_width_px", 1280.0, 2, 8192, 1, 0);
        addDouble("Vision Input", "vision_image_height_px", 720.0, 2, 8192, 1, 0);
        addDouble("Vision Input", "vision_center_x_px", -1.0, -1, 8192, 1, 1);
        addDouble("Vision Input", "vision_center_y_px", -1.0, -1, 8192, 1, 1);
        addDouble("Vision Input", "vision_hfov_deg", 60.0, 5, 170, 0.5, 2);
        addDouble("Vision Input", "vision_vfov_deg", 36.0, 5, 140, 0.5, 2);
        addDouble("Vision Input", "vision_error_x_sign", 1.0, -1, 1, 1, 1);
        addDouble("Vision Input", "vision_error_y_sign", -1.0, -1, 1, 1, 1);

        // Vision filtering, latency prediction and yellow-zone hysteresis.
        addDouble("Vision Filter", "vision_error_filter_alpha", 0.35, 0, 1, 0.01, 3);
        addDouble("Vision Filter", "vision_rate_filter_alpha", 0.25, 0, 1, 0.01, 3);
        addDouble("Vision Filter", "vision_source_fps", 30.0, 1, 240, 1, 2);
        addDouble("Vision Filter", "vision_rate_max_norm_s", 3.0, 0.1, 20, 0.1, 3);
        addDouble("Vision Filter", "vision_prediction_max_s", 0.15, 0, 1, 0.01, 3);
        addDouble("Vision Filter", "vision_center_deadband_x_norm", 0.06, 0, 1.5, 0.01, 3);
        addDouble("Vision Filter", "vision_center_deadband_y_norm", 0.08, 0, 1.5, 0.01, 3);
        addDouble("Vision Filter", "vision_yellow_half_width_norm", 0.50, 0.02, 1.5, 0.01, 3);
        addDouble("Vision Filter", "vision_yellow_half_height_norm", 0.80, 0.02, 1.5, 0.01, 3);
        addDouble("Vision Filter", "vision_recover_enter_norm", 0.52, 0.05, 1.5, 0.01, 3);
        addDouble("Vision Filter", "vision_recover_exit_norm", 0.38, 0, 1.5, 0.01, 3);

        // GPS/vision fusion authority.  These values only steer the attitude
        // reference; the vision path never writes throttle or PWM directly.
        addDouble("Vision Fusion", "vision_normal_blend_max", 0.45, 0, 1, 0.01, 3);
        addDouble("Vision Fusion", "vision_recover_blend_max", 0.75, 0, 1, 0.01, 3);
        addDouble("Vision Fusion", "vision_blend_rise_per_s", 2.0, 0, 50, 0.1, 3);
        addDouble("Vision Fusion", "vision_blend_fall_per_s", 6.0, 0, 50, 0.1, 3);
        addDouble("Vision Fusion", "vision_innovation_soft_deg", 12.0, 0, 180, 0.5, 2);
        addDouble("Vision Fusion", "vision_innovation_max_deg", 45.0, 0.1, 180, 0.5, 2);
        addDouble("Vision Fusion", "vision_correction_max_deg", 18.0, 0, 90, 0.5, 2);
        addDouble("Vision Fusion", "vision_mpc_correction_scale", 0.80, 0, 1, 0.01, 3);

        // Vertical image correction is deliberately disabled by default until
        // the camera's up/down sign is verified in shadow mode.
        addBool("Vision Pitch", "vision_pitch_enabled", false);
        addDouble("Vision Pitch", "vision_pitch_gain", 0.55, 0, 2, 0.01, 3);
        addDouble("Vision Pitch", "vision_pitch_max_deg", 3.0, 0, 20, 0.25, 2);
        addDouble("Vision Pitch", "vision_pitch_bank_fade_start_deg", 18.0, 0, 90, 0.5, 2);
        addDouble("Vision Pitch", "vision_pitch_bank_fade_full_deg", 35.0, 0.1, 90, 0.5, 2);

        // RC / FBWA mapping
        addInt("RC & FBWA", "rc_ch_roll", 1, 1, 18, 1);
        addInt("RC & FBWA", "rc_ch_pitch", 2, 1, 18, 1);
        addInt("RC & FBWA", "rc_ch_throttle", 3, 1, 18, 1);
        addInt("RC & FBWA", "rc_ch_yaw", 4, 1, 18, 1);
        addInt("RC & FBWA", "rc_roll_min_pwm", 1100, 800, 2200, 1);
        addInt("RC & FBWA", "rc_roll_trim_pwm", 1500, 800, 2200, 1);
        addInt("RC & FBWA", "rc_roll_max_pwm", 1900, 800, 2200, 1);
        addInt("RC & FBWA", "rc_pitch_min_pwm", 1100, 800, 2200, 1);
        addInt("RC & FBWA", "rc_pitch_trim_pwm", 1500, 800, 2200, 1);
        addInt("RC & FBWA", "rc_pitch_max_pwm", 1900, 800, 2200, 1);
        addBool("RC & FBWA", "rc_roll_reversed", false);
        addBool("RC & FBWA", "rc_pitch_reversed", false);
        addDouble("RC & FBWA", "rc_stick_deadzone", 0.0, 0, 0.25, 0.005, 4);
        addInt("RC & FBWA", "thr_min_pwm", 1100, 800, 2200, 1);
        addInt("RC & FBWA", "thr_max_pwm", 1900, 800, 2200, 1);
        addDouble("RC & FBWA", "lim_roll_max_deg", 45.0, 0, 90, 0.5, 3);
        addDouble("RC & FBWA", "lim_pitch_up_deg", 25.0, 0, 90, 0.5, 3);
        addDouble("RC & FBWA", "lim_pitch_down_deg", 25.0, 0, 90, 0.5, 3);
        addDouble("RC & FBWA", "fbwa_roll_full_stick_deg", 55.0, 10, 90, 1, 3);
        addDouble("RC & FBWA", "fbwa_pitch_up_full_stick_deg", 55.0, 10, 90, 1, 3);
        addDouble("RC & FBWA", "fbwa_pitch_down_full_stick_deg", 55.0, 10, 90, 1, 3);
        addBool("RC & FBWA", "invert_pitch_sign", false);
        addDouble("RC & FBWA", "imu_pitch_sign", -1.0, -2, 2, 0.1, 3);

        // Prediction / lead pursuit
        addBool("Prediction", "use_lead_pursuit", true);
        addDouble("Prediction", "lead_time_gain", 0.8, 0, 10, 0.01, 3);
        addDouble("Prediction", "lead_time_min_s", 0.4, 0, 20, 0.05, 3);
        addDouble("Prediction", "lead_time_max_s", 4.0, 0, 20, 0.05, 3);
        addDouble("Prediction", "lead_vmin_mps", 8.0, 0, 100, 0.1, 3);
        addDouble("Prediction", "lead_vt_min_mps", 0.8, 0, 100, 0.1, 3);
        addDouble("Prediction", "lead_vel_alpha", 0.20, 0, 1, 0.01, 3);
        addBool("Prediction", "use_target_prediction", true);
        addString("Prediction", "pred_model", QString("AUTO"));
        addDouble("Prediction", "pred_vel_alpha", 0.25, 0, 1, 0.01, 3);
        addDouble("Prediction", "pred_acc_alpha", 0.12, 0, 1, 0.01, 3);
        addDouble("Prediction", "pred_turn_alpha", 0.20, 0, 1, 0.01, 3);
        addBool("Prediction", "pred_use_accel", true);
        addBool("Prediction", "pred_use_turn", true);
        addDouble("Prediction", "pred_max_acc_mps2", 5.0, 0, 100, 0.1, 3);
        addDouble("Prediction", "pred_max_turn_rate_deg_s", 45.0, 0, 360, 1, 3);
        addDouble("Prediction", "pred_turn_rate_threshold_deg_s", 5.0, 0, 360, 0.5, 3);
        addDouble("Prediction", "pred_acc_threshold_mps2", 1.2, 0, 100, 0.1, 3);
        addDouble("Prediction", "pred_min_speed_for_turn_mps", 6.0, 0, 100, 0.1, 3);
        addDouble("Prediction", "pred_min_confidence", 0.35, 0, 1, 0.01, 3);
        addBool("Prediction", "pred_follow_point", true);
        addDouble("Prediction", "pred_follow_dist_m", 40.0, 0, 500, 1, 3);
        addBool("Prediction", "pred_use_alt_velocity", true);
        addDouble("Prediction", "pred_max_alt_rate_mps", 8.0, 0, 100, 0.1, 3);
        addBool("Prediction", "pred_use_target_attitude", true);
        addDouble("Prediction", "pred_attitude_timeout_s", 0.6, 0.05, 5, 0.05, 3);
        addDouble("Prediction", "pred_bank_turn_blend", 0.70, 0, 1, 0.01, 3);
        addDouble("Prediction", "pred_pitch_climb_blend", 0.65, 0, 1, 0.01, 3);
        addDouble("Prediction", "pred_attitude_alpha", 0.30, 0.01, 1, 0.01, 3);
        addDouble("Prediction", "target_imu_roll_sign", 1.0, -1, 1, 1, 1);
        addDouble("Prediction", "target_imu_pitch_sign", -1.0, -1, 1, 1, 1);

        // Roll shaping / vector filtering
        addDouble("Roll & Vector", "vec_deadband_deg", 3.0, 0, 90, 0.1, 3);
        addDouble("Roll & Vector", "near_roll_scale_m", 25.0, 0, 500, 1, 3);
        addDouble("Roll & Vector", "near_roll_scale", 0.45, 0, 1, 0.01, 3);
        addBool("Roll & Vector", "use_roll_soft_schedule", true);
        addDouble("Roll & Vector", "roll_soft_start_m", 80.0, 0, 500, 1, 3);
        addDouble("Roll & Vector", "roll_soft_end_m", 20.0, 0, 500, 1, 3);
        addDouble("Roll & Vector", "roll_soft_min_scale", 0.30, 0, 1, 0.01, 3);
        addBool("Roll & Vector", "use_vec_filter", true);
        addDouble("Roll & Vector", "vec_filter_alpha", 0.10, 0, 1, 0.01, 3);

        // Legacy throttle feed-forward and final limits. Kept because the Energy backend uses them.
        addBool("Throttle Base", "use_thr_match", true);
        addDouble("Throttle Base", "thr_base", 0.70, 0, 1, 0.01, 3);
        addDouble("Throttle Base", "thr_k_speed", 0.03, 0, 1, 0.001, 4);
        addDouble("Throttle Base", "thr_min", 0.45, 0, 1, 0.01, 3);
        addDouble("Throttle Base", "thr_max", 0.95, 0, 1, 0.01, 3);
        addDouble("Throttle Base", "thr_slew_per_s", 0.60, 0, 5, 0.01, 3);
        addBool("Throttle Base", "use_thr_advanced", true);
        addBool("Throttle Base", "use_thr_target_speed_ff", true);
        addDouble("Throttle Base", "thr_speed_filter_alpha", 0.20, 0, 1, 0.01, 3);
        addDouble("Throttle Base", "thr_ff_speed_min_mps", 10.0, 0, 100, 0.5, 3);
        addDouble("Throttle Base", "thr_ff_speed_max_mps", 28.0, 0, 100, 0.5, 3);
        addDouble("Throttle Base", "thr_ff_min", 0.52, 0, 1, 0.01, 3);
        addDouble("Throttle Base", "thr_ff_max", 0.88, 0, 1, 0.01, 3);
        addDouble("Throttle Base", "thr_invalid_speed_fallback", 0.70, 0, 1, 0.01, 3);

        // Legacy closing PI / pitch compensation. Energy controller composes with these terms.
        addDouble("Throttle PI", "thr_dist_far_m", 140.0, 0, 5000, 1, 3);
        addDouble("Throttle PI", "thr_dist_near_m", 25.0, 0, 5000, 1, 3);
        addDouble("Throttle PI", "thr_des_closing_far_mps", 8.0, -50, 50, 0.1, 3);
        addDouble("Throttle PI", "thr_des_closing_near_mps", 0.8, -50, 50, 0.1, 3);
        addDouble("Throttle PI", "thr_des_closing_min_mps", 0.0, -50, 50, 0.1, 3);
        addDouble("Throttle PI", "thr_des_closing_max_mps", 10.0, -50, 50, 0.1, 3);
        addDouble("Throttle PI", "thr_k_closing_p", 0.045, 0, 5, 0.001, 4);
        addDouble("Throttle PI", "thr_k_closing_i", 0.010, 0, 5, 0.001, 4);
        addDouble("Throttle PI", "thr_integrator_max", 0.15, 0, 1, 0.01, 3);
        addDouble("Throttle PI", "thr_k_pitch", 0.006, 0, 1, 0.001, 4);
        addDouble("Throttle PI", "thr_pitch_deadband_deg", 2.0, 0, 90, 0.1, 3);
        addDouble("Throttle PI", "thr_pitch_comp_max", 0.12, 0, 1, 0.01, 3);
        addDouble("Throttle PI", "thr_close_dist_m", 35.0, 0, 5000, 1, 3);
        addDouble("Throttle PI", "thr_close_max", 0.68, 0, 1, 0.01, 3);
        addDouble("Throttle PI", "thr_very_close_dist_m", 18.0, 0, 5000, 1, 3);
        addDouble("Throttle PI", "thr_very_close_max", 0.58, 0, 1, 0.01, 3);
        addDouble("Throttle PI", "thr_overshoot_margin_mps", 1.2, 0, 50, 0.1, 3);
        addDouble("Throttle PI", "thr_overshoot_k", 0.055, 0, 5, 0.001, 4);
        addDouble("Throttle PI", "thr_overshoot_penalty_max", 0.18, 0, 1, 0.01, 3);

        // MPC attitude core
        addInt("MPC Core", "mpc_N", 20, 1, 100, 1);
        addDouble("MPC Core", "mpc_dt", 0.10, 0.01, 1, 0.01, 3);
        addDouble("MPC Core", "mpc_q_vec", 6.0, 0, 100, 0.1, 3);
        addDouble("MPC Core", "mpc_q_pitch", 4.0, 0, 100, 0.1, 3);
        addDouble("MPC Core", "mpc_r_roll", 0.05, 0, 100, 0.01, 3);
        addDouble("MPC Core", "mpc_r_pitch", 0.08, 0, 100, 0.01, 3);
        addDouble("MPC Core", "mpc_r_droll", 0.80, 0, 100, 0.05, 3);
        addDouble("MPC Core", "mpc_r_dpitch", 1.20, 0, 100, 0.05, 3);
        addDouble("MPC Core", "mpc_r_pitch_ref", 0.80, 0, 100, 0.05, 3);
        addDouble("MPC Core", "mpc_model_kh", 0.06, 0, 10, 0.01, 3);
        addDouble("MPC Core", "mpc_model_kp", 1.8, 0, 20, 0.1, 3);
        addDouble("MPC Core", "mpc_roll_cmd_max_deg", 45.0, 0, 80, 0.5, 3);
        addDouble("MPC Core", "mpc_roll_grid_deg", 2.5, 0.1, 20, 0.1, 3);
        addDouble("MPC Core", "mpc_pitch_grid_deg", 1.0, 0.1, 20, 0.1, 3);
        addDouble("MPC Core", "roll_slew_deg_s", 80.0, 0, 1000, 1, 3);
        addDouble("MPC Core", "pitch_slew_deg_s", 60.0, 0, 1000, 1, 3);

        // Trajectory MPC
        addBool("MPC Trajectory", "mpc_use_target_trajectory", true);
        addBool("MPC Trajectory", "mpc_use_throttle", false);
        addDouble("MPC Trajectory", "mpc_q_los", 6.0, 0, 100, 0.1, 3);
        addDouble("MPC Trajectory", "mpc_q_track_pos", 0.035, 0, 100, 0.001, 4);
        addDouble("MPC Trajectory", "mpc_q_alt_traj", 2.0, 0, 100, 0.01, 3);
        addDouble("MPC Trajectory", "mpc_q_closing", 0.35, 0, 100, 0.01, 3);
        addDouble("MPC Trajectory", "mpc_q_terminal_pos", 0.12, 0, 100, 0.01, 3);
        addDouble("MPC Trajectory", "mpc_q_terminal_los", 8.0, 0, 100, 0.1, 3);
        addDouble("MPC Trajectory", "mpc_min_safe_speed_mps", 12.0, 0, 100, 0.5, 3);
        addDouble("MPC Trajectory", "mpc_cruise_speed_mps", 18.0, 0, 100, 0.5, 3);
        addDouble("MPC Trajectory", "mpc_max_safe_speed_mps", 30.0, 0, 100, 0.5, 3);
        addDouble("MPC Trajectory", "mpc_turn_model_scale", 1.0, 0, 10, 0.05, 3);
        addDouble("MPC Trajectory", "mpc_alt_rate_scale", 0.55, 0, 10, 0.05, 3);

        // Full throttle-MPC model is intentionally OFF by default; kept for future identification/tuning.
        addDouble("MPC Throttle (OFF)", "mpc_thr_grid", 0.05, 0.001, 1, 0.01, 3);
        addBool("MPC Throttle (OFF)", "mpc_thr_grid_adaptive", true);
        addDouble("MPC Throttle (OFF)", "mpc_thr_local_span", 0.22, 0, 1, 0.01, 3);
        addDouble("MPC Throttle (OFF)", "mpc_thr_trim", 0.70, 0, 1, 0.01, 3);
        addDouble("MPC Throttle (OFF)", "mpc_q_speed", 0.65, 0, 100, 0.01, 3);
        addDouble("MPC Throttle (OFF)", "mpc_q_speed_terminal", 1.25, 0, 100, 0.05, 3);
        addDouble("MPC Throttle (OFF)", "mpc_q_speed_safety", 18.0, 0, 1000, 0.5, 3);
        addDouble("MPC Throttle (OFF)", "mpc_q_overshoot", 5.0, 0, 100, 0.1, 3);
        addDouble("MPC Throttle (OFF)", "mpc_q_thr_ref", 0.20, 0, 100, 0.01, 3);
        addDouble("MPC Throttle (OFF)", "mpc_r_thr", 0.12, 0, 100, 0.01, 3);
        addDouble("MPC Throttle (OFF)", "mpc_r_dthr", 2.00, 0, 100, 0.05, 3);
        addDouble("MPC Throttle (OFF)", "mpc_model_kv_thr", 7.0, 0, 100, 0.1, 3);
        addDouble("MPC Throttle (OFF)", "mpc_model_kv_drag", 0.16, 0, 10, 0.01, 3);
        addDouble("MPC Throttle (OFF)", "mpc_model_kv_pitch", 4.0, 0, 20, 0.1, 3);
        addString("MPC Throttle (OFF)", "mpc_speed_ref_mode", QString("CLOSING"));
        addDouble("MPC Throttle (OFF)", "mpc_speed_ref_margin_mps", 1.5, 0, 30, 0.1, 3);
        addBool("MPC Throttle (OFF)", "mpc_thr_debug", true);
    }

    void rebuildParameterTabs() {
        const QStringList tab_order = {
            "General", "Formation", "Formation Hold", "Capture & Brake",
            "Camera Lock", "Vision Input", "Vision Filter", "Vision Fusion",
            "Vision Pitch", "Energy Throttle", "Adaptive Energy",
            "Airspeed & Stall", "Pitch Energy", "RC & FBWA",
            "Prediction", "Roll & Vector", "Throttle Base", "Throttle PI",
            "MPC Core", "MPC Trajectory", "MPC Throttle (OFF)"};

        for (const QString& tab : tab_order) {
            auto* content = new QWidget;
            auto* form = new QFormLayout(content);
            form->setFieldGrowthPolicy(
                QFormLayout::AllNonFixedFieldsGrow);
            form->setLabelAlignment(
                Qt::AlignLeft | Qt::AlignVCenter);
            forms_[tab] = form;

            auto* scroll = new QScrollArea;
            scroll->setWidgetResizable(true);
            scroll->setWidget(content);
            parameter_tabs_->addTab(scroll, tab);
        }

        for (ParamDef& parameter : params_) {
            QWidget* editor = nullptr;

            if (parameter.type == ParamDef::Double) {
                auto* spin = new TypingOnlyDoubleSpinBox;
                spin->setDecimals(parameter.decimals);
                spin->setRange(
                    parameter.min_value,
                    parameter.max_value);
                spin->setSingleStep(parameter.step);
                editor = spin;
            } else if (parameter.type == ParamDef::Int) {
                auto* spin = new TypingOnlySpinBox;
                spin->setRange(
                    static_cast<int>(parameter.min_value),
                    static_cast<int>(parameter.max_value));
                spin->setSingleStep(
                    static_cast<int>(parameter.step));
                editor = spin;
            } else if (parameter.type == ParamDef::Bool) {
                editor = new QCheckBox;
            } else {
                editor = new QLineEdit;
            }

            parameter.editor = editor;

            auto* field_container = new QWidget;
            auto* field_layout = new QHBoxLayout(field_container);
            field_layout->setContentsMargins(0, 0, 0, 0);
            field_layout->setSpacing(8);
            field_layout->addWidget(editor, 1);

            auto* default_label = new QLabel(
                "Default: " +
                valueToText(parameter.default_value));
            default_label->setObjectName("defaultValue");
            default_label->setMinimumWidth(135);
            field_layout->addWidget(default_label);

            forms_.at(parameter.tab)
                ->addRow(parameter.name, field_container);

            confirmed_values_[editor] =
                parameter.default_value;

            if (auto* spin =
                    qobject_cast<QDoubleSpinBox*>(editor)) {
                connect(
                    spin,
                    &QAbstractSpinBox::editingFinished,
                    this,
                    [this, editor] {
                        confirmEditorChange(editor);
                    });
            } else if (auto* spin =
                           qobject_cast<QSpinBox*>(editor)) {
                connect(
                    spin,
                    &QAbstractSpinBox::editingFinished,
                    this,
                    [this, editor] {
                        confirmEditorChange(editor);
                    });
            } else if (auto* line =
                           qobject_cast<QLineEdit*>(editor)) {
                connect(
                    line,
                    &QLineEdit::editingFinished,
                    this,
                    [this, editor] {
                        confirmEditorChange(editor);
                    });
            } else if (auto* check =
                           qobject_cast<QCheckBox*>(editor)) {
                connect(
                    check,
                    &QCheckBox::toggled,
                    this,
                    [this, editor](bool) {
                        if (!suppress_confirmation_) {
                            QTimer::singleShot(
                                0,
                                this,
                                [this, editor] {
                                    confirmEditorChange(editor);
                                });
                        }
                    });
            }
        }
    }

    QVariant editorValue(QWidget* editor) const {
        if (auto* spin =
                qobject_cast<QDoubleSpinBox*>(editor)) {
            return spin->value();
        }
        if (auto* spin = qobject_cast<QSpinBox*>(editor)) {
            return spin->value();
        }
        if (auto* check =
                qobject_cast<QCheckBox*>(editor)) {
            return check->isChecked();
        }
        if (auto* line = qobject_cast<QLineEdit*>(editor)) {
            return line->text().trimmed();
        }
        return {};
    }

    void setEditorValue(
        QWidget* editor,
        const QVariant& value) {
        const bool previous = suppress_confirmation_;
        suppress_confirmation_ = true;

        if (auto* spin =
                qobject_cast<QDoubleSpinBox*>(editor)) {
            spin->setValue(value.toDouble());
        } else if (auto* spin =
                       qobject_cast<QSpinBox*>(editor)) {
            spin->setValue(value.toInt());
        } else if (auto* check =
                       qobject_cast<QCheckBox*>(editor)) {
            check->setChecked(value.toBool());
        } else if (auto* line =
                       qobject_cast<QLineEdit*>(editor)) {
            line->setText(value.toString());
        }

        suppress_confirmation_ = previous;
    }

    QString parameterName(QWidget* editor) const {
        for (const ParamDef& parameter : params_) {
            if (parameter.editor == editor) {
                return parameter.name;
            }
        }
        return "unknown";
    }

    ParamDef* findParameter(const QString& name) {
        for (ParamDef& parameter : params_) {
            if (parameter.name == name) {
                return &parameter;
            }
        }
        return nullptr;
    }

    const ParamDef* findParameter(
        const QString& name) const {
        for (const ParamDef& parameter : params_) {
            if (parameter.name == name) {
                return &parameter;
            }
        }
        return nullptr;
    }

    QVariant value(const QString& name) const {
        const ParamDef* parameter = findParameter(name);
        return parameter ? editorValue(parameter->editor)
                         : QVariant();
    }

    QString valueToText(const QVariant& value) const {
        switch (value.type()) {
        case QVariant::Bool:
            return value.toBool() ? "true" : "false";
        case QVariant::Double:
            return QString::number(
                value.toDouble(), 'g', 12);
        case QVariant::Int:
            return QString::number(value.toInt());
        default:
            return value.toString();
        }
    }

    bool variantsEqual(
        const QVariant& left,
        const QVariant& right) const {
        if (left.type() == QVariant::Double ||
            right.type() == QVariant::Double) {
            return std::fabs(
                       left.toDouble() - right.toDouble()) <
                   1.0e-10;
        }
        return left == right;
    }

    bool confirmEditorChange(QWidget* editor) {
        if (!editor || suppress_confirmation_) {
            return true;
        }

        const QVariant old_value =
            confirmed_values_.value(
                editor, editorValue(editor));
        const QVariant new_value = editorValue(editor);

        if (variantsEqual(old_value, new_value)) {
            return true;
        }

        const QString name = parameterName(editor);
        const auto answer = QMessageBox::warning(
            this,
            "Parameter Change Warning",
            QString(
                "You changed a flight-control parameter.\n\n"
                "Parameter: %1\n"
                "Old value: %2\n"
                "New value: %3\n\n"
                "Apply this change?")
                .arg(
                    name,
                    valueToText(old_value),
                    valueToText(new_value)),
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No);

        if (answer == QMessageBox::Yes) {
            confirmed_values_[editor] = new_value;
            appendLocalLog(
                QString("Parameter accepted: %1 %2 -> %3")
                    .arg(
                        name,
                        valueToText(old_value),
                        valueToText(new_value)));

            if (name == "hunter_ns" ||
                name == "target_ns" ||
                name == "vision_topic") {
                reconnectRos();
            }
            return true;
        }

        setEditorValue(editor, old_value);
        appendLocalLog(
            QString("Parameter rejected and restored: %1")
                .arg(name));
        return false;
    }

    void applyDefaults(bool show_message) {
        suppress_confirmation_ = true;
        for (ParamDef& parameter : params_) {
            setEditorValue(
                parameter.editor,
                parameter.default_value);
            confirmed_values_[parameter.editor] =
                parameter.default_value;
        }
        suppress_confirmation_ = false;

        top_status_->setText(
            QString("DEFAULTS: %1/%1 LOADED")
                .arg(params_.size()));
        appendLocalLog(
            QString("Loaded %1 exact safe defaults.")
                .arg(params_.size()));

        if (show_message) {
            QMessageBox::information(
                this,
                "Defaults Restored",
                QString(
                    "All %1 parameters were restored to "
                    "the corrected default values.")
                    .arg(params_.size()));
        }

        reconnectRos();
    }

    void resetDefaultsWithConfirmation() {
        const auto answer = QMessageBox::question(
            this,
            "Reset Defaults",
            "Restore all parameters to the corrected "
            "safe defaults?",
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No);

        if (answer == QMessageBox::Yes) {
            applyDefaults(true);
        }
    }

    QString settingsPath() const {
        return QDir::homePath() +
               "/.ros/hybrid_chase_part3_smart_gui_params.ini";
    }

    QString yamlPath() const {
        return QDir::homePath() +
               "/.ros/hybrid_chase_part3_smart_gui_params.yaml";
    }

    std::string fullRosParameter(
        const QString& name) const {
        std::string ns = controller_ns_;
        if (!ns.empty() && ns.back() == '/') {
            ns.pop_back();
        }
        return ns + "/" + name.toStdString();
    }

    void writeValuesToRosParameterServer() {
        for (const ParamDef& parameter : params_) {
            const std::string key =
                fullRosParameter(parameter.name);
            const QVariant current =
                editorValue(parameter.editor);

            if (parameter.type == ParamDef::Double) {
                ros::param::set(key, current.toDouble());
            } else if (parameter.type == ParamDef::Int) {
                ros::param::set(key, current.toInt());
            } else if (parameter.type == ParamDef::Bool) {
                ros::param::set(key, current.toBool());
            } else {
                ros::param::set(
                    key,
                    current.toString().toStdString());
            }
        }
    }

    void saveParameters() {
        QString error;
        if (!validateParameters(error)) {
            QMessageBox::critical(
                this, "Invalid Parameters", error);
            return;
        }

        QDir().mkpath(QDir::homePath() + "/.ros");
        QSettings settings(
            settingsPath(), QSettings::IniFormat);
        settings.clear();

        for (ParamDef& parameter : params_) {
            const QVariant current =
                editorValue(parameter.editor);
            settings.setValue(parameter.name, current);
            confirmed_values_[parameter.editor] = current;
        }
        settings.sync();

        QFile yaml(yamlPath());
        if (yaml.open(
                QIODevice::WriteOnly |
                QIODevice::Truncate |
                QIODevice::Text)) {
            QTextStream stream(&yaml);
            stream << "hybrid_chase_part3_best_of_both_visson:\n";
            for (const ParamDef& parameter : params_) {
                const QVariant current =
                    editorValue(parameter.editor);
                stream << "  " << parameter.name << ": ";

                if (parameter.type == ParamDef::String) {
                    QString escaped = current.toString();
                    escaped.replace("\\", "\\\\");
                    escaped.replace("\"", "\\\"");
                    stream << "\"" << escaped << "\"";
                } else {
                    stream << valueToText(current);
                }
                stream << "\n";
            }
            yaml.close();
        }

        writeValuesToRosParameterServer();
        top_status_->setText(
            QString("%1 PARAMETERS SAVED")
                .arg(params_.size()));
        appendLocalLog(
            QString(
                "Saved %1 parameters to INI, YAML and ROS.")
                .arg(params_.size()));

        QMessageBox::information(
            this,
            "Parameters Saved",
            QString(
                "Saved %1 parameters.\n\nINI:\n%2\n\n"
                "YAML:\n%3\n\n"
                "START NODE will still pass every value "
                "directly to rosrun.")
                .arg(params_.size())
                .arg(settingsPath())
                .arg(yamlPath()));
    }

    void loadParameters() {
        if (!QFile::exists(settingsPath())) {
            QMessageBox::information(
                this,
                "No Saved Parameters",
                "No saved parameter file exists yet.\n"
                "The corrected defaults remain active.");
            return;
        }

        QSettings settings(
            settingsPath(), QSettings::IniFormat);
        int loaded = 0;

        suppress_confirmation_ = true;
        for (ParamDef& parameter : params_) {
            if (!settings.contains(parameter.name)) {
                continue;
            }

            const QVariant stored =
                settings.value(parameter.name);
            setEditorValue(parameter.editor, stored);
            confirmed_values_[parameter.editor] =
                editorValue(parameter.editor);
            ++loaded;
        }
        suppress_confirmation_ = false;

        reconnectRos();
        top_status_->setText(
            QString("SAVED CONFIG: %1/%2 LOADED")
                .arg(loaded)
                .arg(params_.size()));
        appendLocalLog(
            QString("Loaded %1/%2 parameters from %3")
                .arg(loaded)
                .arg(params_.size())
                .arg(settingsPath()));

        QMessageBox::information(
            this,
            "Parameters Loaded",
            QString("Loaded %1 of %2 saved parameters.")
                .arg(loaded)
                .arg(params_.size()));
    }

    QString changedFromDefaultsSummary() const {
        QString text;
        QTextStream stream(&text);
        int changed = 0;

        for (const ParamDef& parameter : params_) {
            const QVariant current =
                editorValue(parameter.editor);
            if (variantsEqual(
                    current,
                    parameter.default_value)) {
                continue;
            }

            stream << "• " << parameter.name
                   << ": "
                   << valueToText(
                          parameter.default_value)
                   << "  ->  "
                   << valueToText(current)
                   << "\n";
            ++changed;
        }

        if (changed == 0) {
            return "No values changed from the corrected defaults.";
        }

        return QString("Changed parameters (%1):\n\n%2")
            .arg(changed)
            .arg(text);
    }

    bool validateParameters(QString& error) const {
        auto d = [this](const QString& name) {
            return value(name).toDouble();
        };

        if (!(d("formation_dist_min_m") < d("formation_dist_ref_m") &&
              d("formation_dist_ref_m") < d("formation_dist_max_m"))) {
            error = "Formation distances must satisfy:\nmin < ref < max.";
            return false;
        }
        if (d("formation_far_dist_m") <= d("formation_dist_max_m")) {
            error = "formation_far_dist_m must be greater than formation_dist_max_m.";
            return false;
        }
        if (d("formation_hold_enter_dist_m") >= d("formation_hold_exit_dist_m")) {
            error = "Formation Hold requires enter_dist < exit_dist.";
            return false;
        }
        if (d("formation_hold_align_full_deg") >= d("formation_hold_align_zero_deg")) {
            error = "Formation Hold alignment requires align_full < align_zero.";
            return false;
        }
        if (d("formation_hold_roll_max_deg") > d("formation_hold_roll_turn_max_deg")) {
            error = "formation_hold_roll_max_deg cannot exceed formation_hold_roll_turn_max_deg.";
            return false;
        }
        if (d("formation_hold_enter_closing_max_mps") >
            d("formation_hold_exit_closing_max_mps")) {
            error = "Capture gate requires enter_closing_max <= exit_closing_max.";
            return false;
        }
        if (d("formation_hold_enter_camera_err_deg") >=
            d("formation_hold_exit_camera_err_deg")) {
            error = "Capture gate requires enter_camera_error < exit_camera_error.";
            return false;
        }
        if (d("formation_hold_lookahead_min_m") >
            d("formation_hold_lookahead_max_m")) {
            error = "Formation lookahead requires min <= max.";
            return false;
        }
        if (!(d("energy_thr_normal_cap") <= d("energy_thr_turn_cap") &&
              d("energy_thr_turn_cap") <= d("energy_thr_far_cap") &&
              d("energy_thr_far_cap") <= d("energy_thr_stall_cap"))) {
            error = "Energy throttle caps must satisfy:\nnormal <= turn <= far <= stall.";
            return false;
        }
        if (d("energy_thr_trim") < d("thr_min") || d("energy_thr_trim") > d("thr_max")) {
            error = "energy_thr_trim must stay inside thr_min..thr_max.";
            return false;
        }
        if (d("energy_thr_normal_cap") < d("energy_thr_trim")) {
            error = "energy_thr_normal_cap should not be below energy_thr_trim.";
            return false;
        }
        if (d("energy_adaptive_trim_min") > d("energy_adaptive_trim_max")) {
            error = "Adaptive trim requires min <= max.";
            return false;
        }
        if (d("energy_thr_trim") < d("energy_adaptive_trim_min") ||
            d("energy_thr_trim") > d("energy_adaptive_trim_max")) {
            error = "energy_thr_trim must stay inside the adaptive trim range.";
            return false;
        }
        if (d("camera_lock_near_dist_m") >= d("camera_lock_far_dist_m")) {
            error = "Camera lock requires near_dist < far_dist.";
            return false;
        }
        if (d("camera_recover_exit_deg") >= d("camera_recover_enter_deg")) {
            error = "Camera recovery requires exit_error < enter_error.";
            return false;
        }
        if (d("camera_roll_restore_start_deg") >=
            d("camera_roll_restore_full_deg")) {
            error = "Camera roll restoration requires start_error < full_error.";
            return false;
        }
        if (value("vision_topic").toString().trimmed().isEmpty()) {
            error = "vision_topic cannot be empty.";
            return false;
        }
        if (d("vision_min_confidence") > d("vision_full_confidence")) {
            error = "Vision confidence requires min_confidence <= full_confidence.";
            return false;
        }
        if (d("vision_full_quality_age_s") >= d("vision_timeout_s")) {
            error = "Vision age gates require full_quality_age < timeout.";
            return false;
        }
        if (std::fabs(std::fabs(d("vision_error_x_sign")) - 1.0) > 0.01 ||
            std::fabs(std::fabs(d("vision_error_y_sign")) - 1.0) > 0.01) {
            error = "Vision X/Y signs must be either +1 or -1, not zero.";
            return false;
        }
        if (d("vision_center_x_px") >= 0.0 &&
            d("vision_center_x_px") > d("vision_image_width_px")) {
            error = "vision_center_x_px must be -1 (automatic) or inside image width.";
            return false;
        }
        if (d("vision_center_y_px") >= 0.0 &&
            d("vision_center_y_px") > d("vision_image_height_px")) {
            error = "vision_center_y_px must be -1 (automatic) or inside image height.";
            return false;
        }
        if (d("vision_center_deadband_x_norm") >=
            d("vision_yellow_half_width_norm") ||
            d("vision_center_deadband_y_norm") >=
            d("vision_yellow_half_height_norm")) {
            error = "Vision yellow-zone limits must be larger than the center deadbands.";
            return false;
        }
        if (d("vision_recover_exit_norm") >=
            d("vision_recover_enter_norm")) {
            error = "Vision recovery hysteresis requires recover_exit < recover_enter.";
            return false;
        }
        if (d("vision_normal_blend_max") >
            d("vision_recover_blend_max")) {
            error = "Vision fusion requires normal_blend_max <= recover_blend_max.";
            return false;
        }
        if (d("vision_innovation_soft_deg") >=
            d("vision_innovation_max_deg")) {
            error = "Vision innovation gate requires soft_deg < max_deg.";
            return false;
        }
        if (d("vision_pitch_bank_fade_start_deg") >=
            d("vision_pitch_bank_fade_full_deg")) {
            error = "Vision pitch bank fade requires start_deg < full_deg.";
            return false;
        }
        if (d("energy_pitch_overspeed_start_mps") >=
            d("energy_pitch_overspeed_full_mps")) {
            error = "Pitch protection requires overspeed_start < overspeed_full.";
            return false;
        }
        if (d("energy_pitch_closing_start_mps") >=
            d("energy_pitch_closing_full_mps")) {
            error = "Pitch protection requires closing_start < closing_full.";
            return false;
        }
        if (d("stall_speed_margin") < 1.0) {
            error = "stall_speed_margin must be >= 1.0.";
            return false;
        }
        if (d("dynamic_follow_bank_start_deg") >= d("dynamic_follow_bank_full_deg")) {
            error = "dynamic_follow_bank_start_deg must be lower than dynamic_follow_bank_full_deg.";
            return false;
        }
        if (d("thr_min") > d("thr_max")) {
            error = "thr_min cannot be greater than thr_max.";
            return false;
        }
        if (d("lead_time_min_s") >
            d("lead_time_max_s")) {
            error =
                "lead_time_min_s cannot be greater than "
                "lead_time_max_s.";
            return false;
        }
        if (d("roll_soft_end_m") >
            d("roll_soft_start_m")) {
            error =
                "roll_soft_end_m cannot be greater than "
                "roll_soft_start_m.";
            return false;
        }
        if (!(d("mpc_min_safe_speed_mps") <=
                  d("mpc_cruise_speed_mps") &&
              d("mpc_cruise_speed_mps") <=
                  d("mpc_max_safe_speed_mps"))) {
            error =
                "MPC speeds must satisfy:\n"
                "min_safe <= cruise <= max_safe.";
            return false;
        }

        const QStringList full_stick = {
            "fbwa_roll_full_stick_deg",
            "fbwa_pitch_up_full_stick_deg",
            "fbwa_pitch_down_full_stick_deg"};

        for (const QString& name : full_stick) {
            if (d(name) < 10.0) {
                error =
                    QString(
                        "%1 is dangerously low (%2°).\n\n"
                        "It must not be near 1°. "
                        "The corrected value is 55°.")
                        .arg(name)
                        .arg(d(name));
                return false;
            }
        }

        return true;
    }

    bool stampFresh(
        const ros::Time& stamp,
        double max_age) const {
        return !stamp.isZero() &&
               (ros::Time::now() - stamp).toSec() <
                   max_age;
    }

    QString ageText(const ros::Time& stamp) const {
        if (stamp.isZero()) {
            return "NO DATA";
        }

        const double age =
            (ros::Time::now() - stamp).toSec();
        return QString("%1 s").arg(age, 0, 'f', 2);
    }

    QString hunterNamespace() const {
        const ParamDef* parameter =
            findParameter("hunter_ns");
        return parameter
                   ? editorValue(parameter->editor)
                         .toString()
                         .trimmed()
                   : "/hunter";
    }

    QString targetNamespace() const {
        const ParamDef* parameter =
            findParameter("target_ns");
        return parameter
                   ? editorValue(parameter->editor)
                         .toString()
                         .trimmed()
                   : "/target";
    }

    QString visionTopic() const {
        const ParamDef* parameter =
            findParameter("vision_topic");
        const QString topic = parameter
                                  ? editorValue(parameter->editor)
                                        .toString()
                                        .trimmed()
                                  : "/target_data";
        return topic.isEmpty() ? "/target_data" : topic;
    }

    void reconnectRos() {
        if (params_.empty()) {
            return;
        }

        const QString hunter_ns = hunterNamespace();
        const QString target_ns = targetNamespace();
        const QString vision_topic = visionTopic();

        hunter_state_sub_.shutdown();
        target_state_sub_.shutdown();
        hunter_gps_sub_.shutdown();
        target_gps_sub_.shutdown();
        hunter_alt_sub_.shutdown();
        target_alt_sub_.shutdown();
        hunter_vel_sub_.shutdown();
        target_vel_sub_.shutdown();
        hunter_vfr_sub_.shutdown();
        target_vfr_sub_.shutdown();
        vision_input_sub_.shutdown();
        rosout_sub_.shutdown();

        hunter_state_sub_ = nh_.subscribe(
            (hunter_ns + "/mavros/state").toStdString(),
            10,
            &HybridChasePart3Gui::hunterStateCallback,
            this);
        target_state_sub_ = nh_.subscribe(
            (target_ns + "/mavros/state").toStdString(),
            10,
            &HybridChasePart3Gui::targetStateCallback,
            this);
        hunter_gps_sub_ = nh_.subscribe(
            (hunter_ns +
             "/mavros/global_position/global")
                .toStdString(),
            10,
            &HybridChasePart3Gui::hunterGpsCallback,
            this);
        target_gps_sub_ = nh_.subscribe(
            (target_ns +
             "/mavros/global_position/global")
                .toStdString(),
            10,
            &HybridChasePart3Gui::targetGpsCallback,
            this);
        hunter_alt_sub_ = nh_.subscribe(
            (hunter_ns +
             "/mavros/global_position/rel_alt")
                .toStdString(),
            10,
            &HybridChasePart3Gui::hunterAltCallback,
            this);
        target_alt_sub_ = nh_.subscribe(
            (target_ns +
             "/mavros/global_position/rel_alt")
                .toStdString(),
            10,
            &HybridChasePart3Gui::targetAltCallback,
            this);
        hunter_vel_sub_ = nh_.subscribe(
            (hunter_ns +
             "/mavros/local_position/velocity_local")
                .toStdString(),
            10,
            &HybridChasePart3Gui::hunterVelCallback,
            this);
        target_vel_sub_ = nh_.subscribe(
            (target_ns +
             "/mavros/local_position/velocity_local")
                .toStdString(),
            10,
            &HybridChasePart3Gui::targetVelCallback,
            this);
        hunter_vfr_sub_ = nh_.subscribe(
            (hunter_ns + "/mavros/vfr_hud").toStdString(),
            10,
            &HybridChasePart3Gui::hunterVfrCallback,
            this);
        target_vfr_sub_ = nh_.subscribe(
            (target_ns + "/mavros/vfr_hud").toStdString(),
            10,
            &HybridChasePart3Gui::targetVfrCallback,
            this);

        vision_input_sub_ = nh_.subscribe(
            vision_topic.toStdString(),
            1,
            &HybridChasePart3Gui::visionInputCallback,
            this);
        vision_topic_status_->setToolTip(
            "Subscribed to " + vision_topic);

        rosout_sub_ = nh_.subscribe(
            "/rosout_agg",
            100,
            &HybridChasePart3Gui::rosoutCallback,
            this);

        abort_pub_ = nh_.advertise<std_msgs::Empty>(
            controller_ns_ + "/chase/abort", 1);

        rc_override_pub_ =
            nh_.advertise<mavros_msgs::OverrideRCIn>(
                (hunter_ns + "/mavros/rc/override")
                    .toStdString(),
                1);

        set_mode_client_ =
            nh_.serviceClient<mavros_msgs::SetMode>(
                (hunter_ns + "/mavros/set_mode")
                    .toStdString());

        hunter_state_stamp_ = ros::Time();
        target_state_stamp_ = ros::Time();
        hunter_gps_stamp_ = ros::Time();
        target_gps_stamp_ = ros::Time();
        hunter_alt_stamp_ = ros::Time();
        target_alt_stamp_ = ros::Time();
        hunter_vel_stamp_ = ros::Time();
        target_vel_stamp_ = ros::Time();
        hunter_vfr_stamp_ = ros::Time();
        target_vfr_stamp_ = ros::Time();
        vision_input_stamp_ = ros::Time();
        vision_log_stamp_ = ros::Time();
        vision_input_packet_valid_ = false;
        vision_log_valid_ = false;

        appendLocalLog(
            QString(
                "ROS links reconnected: hunter=%1 target=%2 vision=%3")
                .arg(hunter_ns, target_ns, vision_topic));
    }

    bool essentialDataReady() const {
        const bool hunter_link =
            stampFresh(hunter_state_stamp_, kFreshStateS) &&
            hunter_state_.connected;
        const bool hunter_gps =
            hunter_gps_valid_ &&
            stampFresh(hunter_gps_stamp_, kFreshDataS);
        const bool target_gps =
            target_gps_valid_ &&
            stampFresh(target_gps_stamp_, kFreshDataS);

        return hunter_link && hunter_gps && target_gps;
    }

    QString connectionSummary() const {
        const bool hunter_link =
            stampFresh(hunter_state_stamp_, kFreshStateS) &&
            hunter_state_.connected;
        const bool target_link =
            stampFresh(target_state_stamp_, kFreshStateS) &&
            target_state_.connected;
        const bool hunter_gps =
            hunter_gps_valid_ &&
            stampFresh(hunter_gps_stamp_, kFreshDataS);
        const bool target_gps =
            target_gps_valid_ &&
            stampFresh(target_gps_stamp_, kFreshDataS);
        const bool vision_live =
            vision_input_packet_valid_ &&
            stampFresh(
                vision_input_stamp_,
                std::max(
                    0.50,
                    2.0 * value("vision_timeout_s").toDouble()));

        return QString(
                   "Hunter FCU: %1\n"
                   "Target FCU: %2\n"
                   "Hunter GPS: %3\n"
                   "Target GPS: %4\n"
                   "Vision topic (optional): %5")
            .arg(hunter_link ? "CONNECTED"
                             : "DISCONNECTED")
            .arg(target_link ? "CONNECTED"
                             : "DISCONNECTED")
            .arg(hunter_gps ? "LIVE" : "NO / STALE")
            .arg(target_gps ? "LIVE" : "NO / STALE")
            .arg(vision_live ? "LIVE" : "NO / GPS FALLBACK");
    }

    QString launchValue(
        const ParamDef& parameter) const {
        const QVariant current =
            editorValue(parameter.editor);

        if (parameter.type == ParamDef::Bool) {
            return current.toBool() ? "true" : "false";
        }
        if (parameter.type == ParamDef::Int) {
            return QString::number(current.toInt());
        }
        if (parameter.type == ParamDef::Double) {
            return QString::number(
                current.toDouble(), 'g', 15);
        }
        return current.toString().trimmed();
    }

    void startNode() {
        if (controller_process_->state() !=
            QProcess::NotRunning) {
            QMessageBox::information(
                this,
                "START NODE",
                "The chase node is already running.");
            return;
        }

        if (QWidget* focused =
                QApplication::focusWidget()) {
            for (const ParamDef& parameter : params_) {
                if (parameter.editor == focused &&
                    !confirmEditorChange(focused)) {
                    return;
                }
            }
        }

        QString validation_error;
        if (!validateParameters(validation_error)) {
            QMessageBox::critical(
                this,
                "Unsafe / Invalid Parameters",
                validation_error);
            return;
        }

        if (!essentialDataReady()) {
            QMessageBox::critical(
                this,
                "Cannot Start Safely",
                "START NODE was blocked because essential "
                "data is missing or stale.\n\n" +
                    connectionSummary() +
                    "\n\nRequired before start:\n"
                    "• Hunter FCU connected\n"
                    "• Hunter GPS live\n"
                    "• Target GPS live");
            appendLocalLog(
                "START NODE blocked: essential data not ready.");
            return;
        }

        const QString confirmation_text =
            connectionSummary() +
            "\n\n" +
            changedFromDefaultsSummary() +
            "\n\nThe GUI will pass all " +
            QString::number(params_.size()) +
            " values directly to rosrun.\n\n"
            "Start the chase node?";

        const auto answer = QMessageBox::question(
            this,
            "Confirm START NODE",
            confirmation_text,
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No);

        if (answer != QMessageBox::Yes) {
            appendLocalLog("START NODE cancelled.");
            return;
        }

        writeValuesToRosParameterServer();

        QStringList arguments;
        arguments
            << QString::fromStdString(controller_package_)
            << QString::fromStdString(
                   controller_executable_)
            << "__name:=hybrid_chase_part3_best_of_both";

        QString command_for_log =
            "rosrun " +
            QString::fromStdString(controller_package_) +
            " " +
            QString::fromStdString(
                controller_executable_);

        for (ParamDef& parameter : params_) {
            const QString assignment =
                "_" + parameter.name + ":=" +
                launchValue(parameter);
            arguments << assignment;
            command_for_log += " \\\n  " + assignment;
            confirmed_values_[parameter.editor] =
                editorValue(parameter.editor);
        }

        stop_requested_ = false;
        control_phase_ = "PURSUIT";
        camera_log_valid_ = false;
        energy_log_valid_ = false;
        vision_log_valid_ = false;
        vision_log_stamp_ = ros::Time();
        top_status_->setText("STARTING NODE...");
        appendLocalLog(
            "Starting controller with exact command:\n" +
            command_for_log);

        controller_process_->start("rosrun", arguments);

        if (!controller_process_->waitForStarted(3000)) {
            top_status_->setText("NODE START FAILED");
            appendLocalLog(
                "Failed to start controller process.");
            QMessageBox::critical(
                this,
                "START NODE Failed",
                "Could not start the chase node.\n\n"
                "Check that test_pkg is built and that "
                "the workspace is sourced.");
            return;
        }

        top_status_->setText("NODE RUNNING");
        appendLocalLog(
            "Controller started. No chase/auto message "
            "was published.");
        updatePhase();
    }

    void terminateControllerProcess() {
        if (controller_process_->state() ==
            QProcess::NotRunning) {
            appendLocalLog("Controller is already stopped.");
            return;
        }

        stop_requested_ = true;
        controller_process_->terminate();

        if (!controller_process_->waitForFinished(1800)) {
            appendLocalLog(
                "Controller did not terminate; killing it.");
            controller_process_->kill();
            controller_process_->waitForFinished(1000);
        }
    }

    void stopNode() {
        std_msgs::Empty empty;
        abort_pub_.publish(empty);
        releaseRcOverride();
        terminateControllerProcess();
        top_status_->setText("NODE STOPPED");
        appendLocalLog(
            "STOP NODE completed: abort sent, RC released, "
            "process stopped.");
        updatePhase();
    }

    void releaseRcOverride() {
        mavros_msgs::OverrideRCIn message;
        for (std::size_t index = 0;
             index < message.channels.size();
             ++index) {
            message.channels[index] =
                mavros_msgs::OverrideRCIn::CHAN_RELEASE;
        }

        for (int repeat = 0; repeat < 3; ++repeat) {
            rc_override_pub_.publish(message);
            ros::spinOnce();
            QCoreApplication::processEvents();
        }

        appendLocalLog(
            "All Hunter RC override channels released.");
    }

    bool callSetMode(const QString& mode) {
        if (!set_mode_client_.exists()) {
            appendLocalLog(
                "SetMode service is not available.");
            return false;
        }

        mavros_msgs::SetMode service;
        service.request.custom_mode =
            mode.toStdString();

        const bool ok =
            set_mode_client_.call(service) &&
            service.response.mode_sent;

        appendLocalLog(
            QString("SetMode('%1') => %2")
                .arg(mode, ok ? "true" : "false"));
        return ok;
    }

    void emergencyAutoStop() {
        appendLocalLog(
            "EMERGENCY AUTO + STOP activated.");

        std_msgs::Empty empty;
        abort_pub_.publish(empty);
        terminateControllerProcess();
        releaseRcOverride();

        QString auto_mode = value("auto_mode")
                                .toString()
                                .trimmed();
        if (auto_mode.isEmpty()) {
            auto_mode = "AUTO";
        }

        bool mode_ok = false;
        for (int attempt = 0;
             attempt < 3 && !mode_ok;
             ++attempt) {
            mode_ok = callSetMode(auto_mode);
            if (!mode_ok && auto_mode != "AUTO") {
                mode_ok = callSetMode("AUTO");
            }
            if (!mode_ok) {
                ros::Duration(0.15).sleep();
            }
        }

        top_status_->setText(
            mode_ok
                ? "EMERGENCY: AUTO REQUESTED"
                : "EMERGENCY: AUTO FAILED");
        appendLocalLog(
            mode_ok
                ? "Emergency completed: node stopped, "
                  "RC released, AUTO requested."
                : "Emergency warning: node stopped and "
                  "RC released, but AUTO request failed.");
        updatePhase();
    }

    void updateUi() {
        const bool hunter_link =
            stampFresh(hunter_state_stamp_, kFreshStateS) &&
            hunter_state_.connected;
        const bool target_link =
            stampFresh(target_state_stamp_, kFreshStateS) &&
            target_state_.connected;

        const bool hunter_gps_fresh =
            hunter_gps_valid_ &&
            stampFresh(hunter_gps_stamp_, kFreshDataS);
        const bool target_gps_fresh =
            target_gps_valid_ &&
            stampFresh(target_gps_stamp_, kFreshDataS);

        const bool hunter_alt_fresh =
            stampFresh(hunter_alt_stamp_, kFreshDataS);
        const bool target_alt_fresh =
            stampFresh(target_alt_stamp_, kFreshDataS);
        const bool hunter_vel_fresh =
            stampFresh(hunter_vel_stamp_, kFreshDataS);
        const bool target_vel_fresh =
            stampFresh(target_vel_stamp_, kFreshDataS);

        const bool hunter_data =
            hunter_gps_fresh &&
            hunter_alt_fresh &&
            hunter_vel_fresh;
        const bool target_data =
            target_gps_fresh &&
            target_alt_fresh &&
            target_vel_fresh;

        const double vision_timeout = std::max(
            0.10,
            value("vision_timeout_s").toDouble());
        const bool vision_topic_fresh =
            stampFresh(
                vision_input_stamp_,
                std::max(0.50, 2.0 * vision_timeout));

        setStatusLine(
            hunter_link_,
            "Hunter FCU",
            hunter_link,
            hunter_link ? "CONNECTED" : "NO LINK");
        setStatusLine(
            target_link_,
            "Target FCU",
            target_link,
            target_link ? "CONNECTED" : "NO LINK");
        setStatusLine(
            hunter_data_,
            "Hunter Data",
            hunter_data,
            hunter_data ? "LIVE" : "MISSING / STALE",
            hunter_gps_fresh && !hunter_data);
        setStatusLine(
            target_data_,
            "Target Data",
            target_data,
            target_data ? "LIVE" : "MISSING / STALE",
            target_gps_fresh && !target_data);
        setStatusLine(
            hunter_gps_status_,
            "Hunter GPS",
            hunter_gps_fresh,
            hunter_gps_fresh
                ? "LIVE, age " +
                      ageText(hunter_gps_stamp_)
                : "NO / STALE");
        setStatusLine(
            target_gps_status_,
            "Target GPS",
            target_gps_fresh,
            target_gps_fresh
                ? "LIVE, age " +
                      ageText(target_gps_stamp_)
                : "NO / STALE");
        setStatusLine(
            vision_topic_status_,
            "Vision Topic",
            vision_topic_fresh && vision_input_packet_valid_,
            vision_topic_fresh
                ? (vision_input_packet_valid_
                       ? QString("LIVE, age %1")
                             .arg(ageText(vision_input_stamp_))
                       : "INVALID JSON")
                : "NO / STALE",
            vision_topic_fresh &&
                (!vision_input_packet_valid_ ||
                 !vision_input_target_valid_));

        const bool process_running =
            controller_process_ &&
            controller_process_->state() !=
                QProcess::NotRunning;
        setStatusLine(
            controller_status_,
            "Controller",
            process_running,
            process_running ? "RUNNING" : "STOPPED");

        armed_status_->setText(
            hunter_state_.armed ? "YES" : "NO");
        armed_status_->setStyleSheet(
            hunter_state_.armed
                ? "color:#38d996;font-weight:700;"
                : "color:#ef5b67;font-weight:700;");
        mode_status_->setText(
            hunter_state_.mode.empty()
                ? "?"
                : QString::fromStdString(
                      hunter_state_.mode));

        hunter_position_->setText(
            hunter_gps_fresh
                ? QString("%1, %2")
                      .arg(hunter_gps_.latitude, 0, 'f', 7)
                      .arg(hunter_gps_.longitude, 0, 'f', 7)
                : "--");
        target_position_->setText(
            target_gps_fresh
                ? QString("%1, %2")
                      .arg(target_gps_.latitude, 0, 'f', 7)
                      .arg(target_gps_.longitude, 0, 'f', 7)
                : "--");

        hunter_altitude_->setText(
            hunter_alt_fresh
                ? QString("%1 m")
                      .arg(hunter_rel_alt_, 0, 'f', 1)
                : "--");
        target_altitude_->setText(
            target_alt_fresh
                ? QString("%1 m")
                      .arg(target_rel_alt_, 0, 'f', 1)
                : "--");

        const double hunter_speed =
            std::hypot(
                hunter_velocity_.twist.linear.x,
                hunter_velocity_.twist.linear.y);
        const double target_speed =
            std::hypot(
                target_velocity_.twist.linear.x,
                target_velocity_.twist.linear.y);

        hunter_speed_->setText(
            hunter_vel_fresh
                ? QString("%1 m/s")
                      .arg(hunter_speed, 0, 'f', 1)
                : "--");
        target_speed_->setText(
            target_vel_fresh
                ? QString("%1 m/s")
                      .arg(target_speed, 0, 'f', 1)
                : "--");

        const bool hunter_vfr_fresh = stampFresh(hunter_vfr_stamp_, kFreshDataS);
        const bool target_vfr_fresh = stampFresh(target_vfr_stamp_, kFreshDataS);
        hunter_airspeed_->setText(
            hunter_vfr_fresh && std::isfinite(hunter_vfr_.airspeed) && hunter_vfr_.airspeed > 0.1f
                ? QString("%1 m/s").arg(hunter_vfr_.airspeed, 0, 'f', 1)
                : "--");
        target_airspeed_->setText(
            target_vfr_fresh && std::isfinite(target_vfr_.airspeed) && target_vfr_.airspeed > 0.1f
                ? QString("%1 m/s").arg(target_vfr_.airspeed, 0, 'f', 1)
                : "--");

        const double course =
            hunter_vel_fresh && hunter_speed > 0.2
                ? wrap360(rad2deg(std::atan2(
                      hunter_velocity_.twist.linear.y,
                      hunter_velocity_.twist.linear.x)))
                : 0.0;

        hunter_course_->setText(
            hunter_vel_fresh
                ? QString("%1°").arg(course, 0, 'f', 1)
                : "--");

        if (hunter_gps_fresh && target_gps_fresh) {
            const double distance = haversineM(
                hunter_gps_.latitude,
                hunter_gps_.longitude,
                target_gps_.latitude,
                target_gps_.longitude);
            const double bearing = bearingDeg(
                hunter_gps_.latitude,
                hunter_gps_.longitude,
                target_gps_.latitude,
                target_gps_.longitude);

            distance_->setText(
                QString("%1 m").arg(distance, 0, 'f', 1));
            target_bearing_->setText(
                QString("%1°").arg(bearing, 0, 'f', 1));
            vector_error_->setText(
                hunter_vel_fresh
                    ? QString("%1°")
                          .arg(
                              wrap180(bearing - course),
                              0,
                              'f',
                              1)
                    : "--");

            if (hunter_vel_fresh &&
                target_vel_fresh &&
                distance > 0.5) {
                const double mean_lat = deg2rad(
                    (hunter_gps_.latitude +
                     target_gps_.latitude) /
                    2.0);
                const double north =
                    deg2rad(
                        target_gps_.latitude -
                        hunter_gps_.latitude) *
                    kEarthRadiusM;
                const double east =
                    deg2rad(
                        target_gps_.longitude -
                        hunter_gps_.longitude) *
                    kEarthRadiusM * std::cos(mean_lat);
                const double unit_north =
                    north / distance;
                const double unit_east =
                    east / distance;

                const double closing =
                    (hunter_velocity_.twist.linear.x -
                     target_velocity_.twist.linear.x) *
                        unit_north +
                    (hunter_velocity_.twist.linear.y -
                     target_velocity_.twist.linear.y) *
                        unit_east;

                closing_speed_->setText(
                    QString("%1 m/s")
                        .arg(closing, 0, 'f', 1));
            } else {
                closing_speed_->setText("--");
            }
        } else {
            distance_->setText("--");
            target_bearing_->setText("--");
            vector_error_->setText("--");
            closing_speed_->setText("--");
        }

        if (process_running && camera_log_valid_) {
            camera_error_->setText(
                QString("%1°%2")
                    .arg(controller_camera_error_deg_, 0, 'f', 1)
                    .arg(controller_camera_recover_ ? "  RECOVER" : ""));
            camera_error_->setStyleSheet(
                controller_camera_recover_
                    ? "color:#ef5b67;font-weight:800;"
                    : "color:#6ee7b7;font-weight:700;");
            camera_blend_->setText(
                QString("%1 %").arg(controller_camera_blend_ * 100.0, 0, 'f', 0));
        } else {
            camera_error_->setText("--");
            camera_error_->setStyleSheet("");
            camera_blend_->setText("--");
        }

        if (process_running && energy_log_valid_) {
            desired_closing_->setText(
                QString("%1 m/s").arg(controller_desired_closing_mps_, 0, 'f', 2));
            throttle_command_->setText(
                QString("%1 %").arg(controller_throttle_ * 100.0, 0, 'f', 1));
            adaptive_trim_->setText(
                QString("%1 %").arg(controller_adaptive_trim_ * 100.0, 0, 'f', 1));
            brake_status_->setText(
                QString("%1  |  Dstop %2 m")
                    .arg(controller_braking_ ? "ACTIVE" : "CLEAR")
                    .arg(controller_stopping_distance_m_, 0, 'f', 1));
            brake_status_->setStyleSheet(
                controller_braking_
                    ? "color:#f6c344;font-weight:800;"
                    : "color:#6ee7b7;font-weight:700;");
        } else {
            desired_closing_->setText("--");
            throttle_command_->setText("--");
            adaptive_trim_->setText("--");
            brake_status_->setText("--");
            brake_status_->setStyleSheet("");
        }

        const bool vision_enabled =
            value("vision_assist_enabled").toBool();
        const bool vision_shadow =
            value("vision_shadow_mode").toBool();
        const bool vision_pitch =
            value("vision_pitch_enabled").toBool();
        vision_mode_->setText(
            QString("%1 | %2 | PITCH %3")
                .arg(vision_enabled ? "ASSIST ON" : "ASSIST OFF")
                .arg(vision_shadow ? "SHADOW" : "ACTIVE")
                .arg(vision_pitch ? "ON" : "OFF"));

        const bool vision_backend_fresh =
            process_running &&
            vision_log_valid_ &&
            stampFresh(vision_log_stamp_, 2.0);

        QString shown_state = "WAIT";
        if (!vision_enabled) {
            shown_state = "OFF";
        } else if (vision_backend_fresh) {
            shown_state = controller_vision_state_;
        } else if (vision_topic_fresh) {
            shown_state = "INPUT ONLY";
        } else if (process_running) {
            shown_state = "STALE";
        }
        vision_state_->setText(shown_state);

        QString state_color = "#ef5b67";
        if (shown_state == "ASSIST") {
            state_color = "#38d996";
        } else if (shown_state == "SHADOW") {
            state_color = "#75c8ff";
        } else if (shown_state == "COAST" ||
                   shown_state == "ACQUIRE" ||
                   shown_state == "INPUT ONLY") {
            state_color = "#f6c344";
        } else if (shown_state == "RECOVER") {
            state_color = "#ff8290";
        } else if (shown_state == "OFF") {
            state_color = "#8fa6bb";
        }
        vision_state_->setStyleSheet(
            QString("color:%1;font-weight:900;")
                .arg(state_color));

        if (vision_backend_fresh) {
            vision_target_id_->setText(
                QString("%1 | valid=%2 confirmed=%3")
                    .arg(controller_vision_target_id_)
                    .arg(controller_vision_target_valid_ ? "YES" : "NO")
                    .arg(controller_vision_confirmed_ ? "YES" : "NO"));
            vision_confidence_->setText(
                QString("%1 %")
                    .arg(controller_vision_confidence_ * 100.0, 0, 'f', 1));
            vision_age_->setText(
                QString("%1 s / %2 ms")
                    .arg(controller_vision_age_s_, 0, 'f', 3)
                    .arg(controller_vision_frame_age_ms_, 0, 'f', 0));
            vision_error_xy_->setText(
                QString("%1 / %2")
                    .arg(controller_vision_error_x_, 0, 'f', 3)
                    .arg(controller_vision_error_y_, 0, 'f', 3));
            vision_prediction_xy_->setText(
                QString("%1 / %2")
                    .arg(controller_vision_pred_x_, 0, 'f', 3)
                    .arg(controller_vision_pred_y_, 0, 'f', 3));
            vision_rate_xy_->setText(
                QString("%1 / %2 norm/s")
                    .arg(controller_vision_rate_x_, 0, 'f', 3)
                    .arg(controller_vision_rate_y_, 0, 'f', 3));
            vision_angles_->setText(
                QString("%1° / %2°")
                    .arg(controller_vision_yaw_deg_, 0, 'f', 1)
                    .arg(controller_vision_pitch_deg_, 0, 'f', 1));
            vision_innovation_->setText(
                QString("%1°")
                    .arg(controller_vision_innovation_deg_, 0, 'f', 1));
            vision_quality_->setText(
                QString("%1 %")
                    .arg(controller_vision_quality_ * 100.0, 0, 'f', 0));
            vision_weight_->setText(
                QString("%1 %")
                    .arg(controller_vision_weight_ * 100.0, 0, 'f', 0));
            vision_pitch_bias_->setText(
                QString("%1°")
                    .arg(controller_vision_pitch_bias_deg_, 0, 'f', 2));
            vision_zone_->setText(
                QString("ZONE %1 | SIZE %2")
                    .arg(controller_vision_in_zone_ ? "OK" : "OUT")
                    .arg(controller_vision_size_ok_ ? "OK" : "NO"));
            vision_zone_->setStyleSheet(
                controller_vision_in_zone_ &&
                        controller_vision_size_ok_
                    ? "color:#38d996;font-weight:800;"
                    : "color:#f6c344;font-weight:800;");
        } else {
            vision_target_id_->setText(
                vision_topic_fresh
                    ? QString("%1 | raw input")
                          .arg(vision_input_target_id_)
                    : "--");
            vision_confidence_->setText(
                vision_topic_fresh
                    ? QString("%1 %")
                          .arg(vision_input_confidence_ * 100.0, 0, 'f', 1)
                    : "--");
            vision_age_->setText(
                vision_topic_fresh
                    ? QString("%1 / %2 ms")
                          .arg(ageText(vision_input_stamp_))
                          .arg(vision_input_frame_age_ms_, 0, 'f', 0)
                    : "--");
            vision_error_xy_->setText("--");
            vision_prediction_xy_->setText("--");
            vision_rate_xy_->setText("--");
            vision_angles_->setText("--");
            vision_innovation_->setText("--");
            vision_quality_->setText("--");
            vision_weight_->setText("--");
            vision_pitch_bias_->setText("--");
            vision_zone_->setText(
                vision_topic_fresh
                    ? QString("ZONE %1 | SIZE %2")
                          .arg(vision_input_in_zone_ ? "OK" : "OUT")
                          .arg(vision_input_size_ok_ ? "OK" : "NO")
                    : "--");
            vision_zone_->setStyleSheet("");
        }

        vision_center_->setText(
            vision_topic_fresh
                ? QString("%1, %2")
                      .arg(vision_input_center_x_px_, 0, 'f', 1)
                      .arg(vision_input_center_y_px_, 0, 'f', 1)
                : "--");

        updatePhase();
    }

    void updatePhase() {
        QString text = "PHASE: NODE STOPPED";
        QString object = "phaseWaiting";

        const bool process_running =
            controller_process_ &&
            controller_process_->state() !=
                QProcess::NotRunning;

        if (hunter_state_.mode == "AUTO" &&
            !process_running) {
            text = "PHASE: AUTO / SAFE EXIT";
            object = "phaseDone";
        } else if (hunter_state_.mode == "FBWA" &&
                   process_running) {
            if (control_phase_ == "HOLD") {
                text = "PHASE: FBWA CAMERA-LOCK HOLD";
                object = "phaseHold";
            } else if (control_phase_ == "CAPTURE") {
                text = "PHASE: FBWA PREDICTIVE CAPTURE / BRAKE";
                object = "phaseCapture";
            } else if (control_phase_ == "RECOVER") {
                text = "PHASE: FBWA CAMERA RECOVERY";
                object = "phaseRecover";
            } else {
                text = "PHASE: FBWA MPC PURSUIT";
                object = "phaseFbwa";
            }
        } else if (process_running) {
            text = "PHASE: WAITING FOR FBWA / DATA";
            object = "phaseGuided";
        }

        if (phase_banner_->text() != text ||
            phase_banner_->objectName() != object) {
            phase_banner_->setText(text);
            phase_banner_->setObjectName(object);
            phase_banner_->style()->unpolish(
                phase_banner_);
            phase_banner_->style()->polish(
                phase_banner_);
        }
    }

    void appendLocalLog(const QString& text) {
        log_view_->appendPlainText(
            QDateTime::currentDateTime()
                    .toString("hh:mm:ss.zzz") +
            "  [GUI] " + text);
    }

    void hunterStateCallback(
        const mavros_msgs::State::ConstPtr& message) {
        hunter_state_ = *message;
        hunter_state_stamp_ = ros::Time::now();
    }

    void targetStateCallback(
        const mavros_msgs::State::ConstPtr& message) {
        target_state_ = *message;
        target_state_stamp_ = ros::Time::now();
    }

    void hunterGpsCallback(
        const sensor_msgs::NavSatFix::ConstPtr& message) {
        hunter_gps_ = *message;
        hunter_gps_valid_ =
            message->status.status >= 0 &&
            std::isfinite(message->latitude) &&
            std::isfinite(message->longitude);
        hunter_gps_stamp_ = ros::Time::now();
    }

    void targetGpsCallback(
        const sensor_msgs::NavSatFix::ConstPtr& message) {
        target_gps_ = *message;
        target_gps_valid_ =
            message->status.status >= 0 &&
            std::isfinite(message->latitude) &&
            std::isfinite(message->longitude);
        target_gps_stamp_ = ros::Time::now();
    }

    void hunterAltCallback(
        const std_msgs::Float64::ConstPtr& message) {
        hunter_rel_alt_ = message->data;
        hunter_alt_stamp_ = ros::Time::now();
    }

    void targetAltCallback(
        const std_msgs::Float64::ConstPtr& message) {
        target_rel_alt_ = message->data;
        target_alt_stamp_ = ros::Time::now();
    }

    void hunterVelCallback(
        const geometry_msgs::TwistStamped::ConstPtr& message) {
        hunter_velocity_ = *message;
        hunter_vel_stamp_ = ros::Time::now();
    }

    void targetVelCallback(
        const geometry_msgs::TwistStamped::ConstPtr& message) {
        target_velocity_ = *message;
        target_vel_stamp_ = ros::Time::now();
    }

    void hunterVfrCallback(
        const mavros_msgs::VFR_HUD::ConstPtr& message) {
        hunter_vfr_ = *message;
        hunter_vfr_stamp_ = ros::Time::now();
    }

    void targetVfrCallback(
        const mavros_msgs::VFR_HUD::ConstPtr& message) {
        target_vfr_ = *message;
        target_vfr_stamp_ = ros::Time::now();
    }

    void visionInputCallback(
        const std_msgs::String::ConstPtr& message) {
        const QString json =
            QString::fromStdString(message->data);

        bool target_valid = false;
        vision_input_stamp_ = ros::Time::now();
        vision_input_packet_valid_ =
            jsonBoolean(json, "target_valid", target_valid);
        if (!vision_input_packet_valid_) {
            return;
        }

        vision_input_target_valid_ = target_valid;
        jsonBoolean(
            json,
            "center_in_hit_area",
            vision_input_in_zone_);
        jsonBoolean(
            json,
            "size_ok",
            vision_input_size_ok_);
        jsonInteger(
            json,
            "target_id",
            vision_input_target_id_);
        jsonNumber(
            json,
            "confidence",
            vision_input_confidence_);
        jsonNumber(
            json,
            "center_x",
            vision_input_center_x_px_);
        jsonNumber(
            json,
            "center_y",
            vision_input_center_y_px_);
        jsonNumber(
            json,
            "frame_age_ms",
            vision_input_frame_age_ms_);
    }

    void parseControllerTelemetry(const QString& clean_message) {
        static const QString number =
            QStringLiteral("([+-]?(?:\\d+(?:\\.\\d*)?|\\.\\d+))");
        static const QRegularExpression camera_expression(
            QStringLiteral("\\[CAMERA\\]\\s+phase=([A-Z]+).*?err=") + number +
            QStringLiteral(".*?blend=") + number +
            QStringLiteral(".*?recover=(\\d+)"));
        static const QRegularExpression energy_expression(
            QStringLiteral("\\[ENERGY\\].*?close=") + number +
            QStringLiteral("/") + number +
            QStringLiteral(".*?trim=") + number +
            QStringLiteral(".*?brake=(\\d+).*?Dstop=") + number +
            QStringLiteral(".*?->\\s*") + number);

        const QRegularExpressionMatch camera_match =
            camera_expression.match(clean_message);
        if (camera_match.hasMatch()) {
            control_phase_ = camera_match.captured(1);
            controller_camera_error_deg_ = camera_match.captured(2).toDouble();
            controller_camera_blend_ = camera_match.captured(3).toDouble();
            controller_camera_recover_ = camera_match.captured(4).toInt() != 0;
            camera_log_valid_ = true;
        }

        const QRegularExpressionMatch energy_match =
            energy_expression.match(clean_message);
        if (energy_match.hasMatch()) {
            controller_desired_closing_mps_ = energy_match.captured(2).toDouble();
            controller_adaptive_trim_ = energy_match.captured(3).toDouble();
            controller_braking_ = energy_match.captured(4).toInt() != 0;
            controller_stopping_distance_m_ = energy_match.captured(5).toDouble();
            controller_throttle_ = energy_match.captured(6).toDouble();
            energy_log_valid_ = true;
        }

        if (clean_message.contains("[VISION]")) {
            QString state;
            double parsed = 0.0;
            if (telemetryText(clean_message, "state", state)) {
                controller_vision_state_ = state;
                vision_log_valid_ = true;
                vision_log_stamp_ = ros::Time::now();
            }
            if (telemetryNumber(clean_message, "id", parsed)) {
                controller_vision_target_id_ =
                    static_cast<int>(std::lround(parsed));
            }
            if (telemetryNumber(clean_message, "valid", parsed)) {
                controller_vision_target_valid_ = parsed > 0.5;
            }
            if (telemetryNumber(clean_message, "confirmed", parsed)) {
                controller_vision_confirmed_ = parsed > 0.5;
            }
            telemetryNumber(clean_message, "conf", controller_vision_confidence_);
            telemetryNumber(clean_message, "age", controller_vision_age_s_);
            telemetryNumber(clean_message, "frameAge", controller_vision_frame_age_ms_);
            telemetryNumber(clean_message, "ex", controller_vision_error_x_);
            telemetryNumber(clean_message, "ey", controller_vision_error_y_);
            telemetryNumber(clean_message, "predX", controller_vision_pred_x_);
            telemetryNumber(clean_message, "predY", controller_vision_pred_y_);
            telemetryNumber(clean_message, "vx", controller_vision_rate_x_);
            telemetryNumber(clean_message, "vy", controller_vision_rate_y_);
            telemetryNumber(clean_message, "yaw", controller_vision_yaw_deg_);
            telemetryNumber(clean_message, "pitch", controller_vision_pitch_deg_);
            telemetryNumber(clean_message, "innov", controller_vision_innovation_deg_);
            telemetryNumber(clean_message, "q", controller_vision_quality_);
            telemetryNumber(clean_message, "w", controller_vision_weight_);
            telemetryNumber(clean_message, "pitchBias", controller_vision_pitch_bias_deg_);
            if (telemetryNumber(clean_message, "inZone", parsed)) {
                controller_vision_in_zone_ = parsed > 0.5;
            }
            if (telemetryNumber(clean_message, "size", parsed)) {
                controller_vision_size_ok_ = parsed > 0.5;
            }
        }

        if (clean_message.contains("CAPTURE -> HOLD")) {
            control_phase_ = "HOLD";
        } else if (clean_message.contains("HOLD -> PURSUIT/RECOVER")) {
            control_phase_ = "PURSUIT";
        }
    }

    void rosoutCallback(
        const rosgraph_msgs::Log::ConstPtr& message) {
        if (message->name.find(
                "hybrid_chase_part3_best_of_both_visson") ==
            std::string::npos) {
            return;
        }

        QString level = "INFO";
        if (message->level >= rosgraph_msgs::Log::ERROR) {
            level = "ERROR";
        } else if (
            message->level >= rosgraph_msgs::Log::WARN) {
            level = "WARN";
        }

        const QString clean_message = cleanAnsi(QString::fromStdString(message->msg));

        parseControllerTelemetry(clean_message);

        log_view_->appendPlainText(
            QDateTime::currentDateTime()
                    .toString("hh:mm:ss.zzz") +
            "  [" + level + "] " + clean_message);
    }

    void applyTheme() {
        setStyleSheet(R"(
            QWidget {
                background:#10151d;
                color:#d7e1ec;
                font-family:"DejaVu Sans";
                font-size:12px;
            }
            QMainWindow { background:#0b1017; }
            QLabel#title {
                font-size:22px;
                font-weight:800;
                color:#e9f1f8;
                letter-spacing:1px;
            }
            QLabel#clock {
                color:#8fa6bb;
                font-weight:600;
            }
            QFrame#controlBar {
                background:#182231;
                border:1px solid #2e4054;
                border-radius:7px;
            }
            QPushButton {
                border:1px solid #3a4e64;
                border-radius:5px;
                padding:7px 10px;
                background:#243246;
                font-weight:700;
            }
            QPushButton:hover { background:#30435d; }
            QPushButton#startButton {
                background:#14865f;
                border-color:#27ba88;
                color:white;
            }
            QPushButton#startButton:hover {
                background:#19a874;
            }
            QPushButton#stopButton {
                background:#825b1e;
                border-color:#d39a3b;
                color:white;
            }
            QPushButton#emergencyButton {
                background:#a3222e;
                border-color:#ef5b67;
                color:white;
            }
            QPushButton#emergencyButton:hover {
                background:#c42e3d;
            }
            QPushButton#resetButton {
                background:#5c466f;
                border-color:#9a75bd;
                color:white;
            }
            QLabel#topStatus {
                color:#8fc5f4;
                font-weight:800;
            }
            QLabel#phaseWaiting,
            QLabel#phaseGuided,
            QLabel#phaseFbwa,
            QLabel#phaseDone {
                padding:8px;
                border-radius:5px;
                font-size:14px;
                font-weight:800;
            }
            QLabel#phaseWaiting {
                background:#293342;
                color:#b8c7d6;
            }
            QLabel#phaseGuided {
                background:#173c60;
                color:#75c8ff;
            }
            QLabel#phaseFbwa {
                background:#4a2f72;
                color:#cba5ff;
            }
            QLabel#phaseCapture {
                background:#624615;
                color:#ffd978;
            }
            QLabel#phaseHold {
                background:#174e3b;
                color:#6ee7b7;
            }
            QLabel#phaseRecover {
                background:#642d38;
                color:#ff9aaa;
            }
            QLabel#phaseDone {
                background:#174e3b;
                color:#6ee7b7;
            }
            QGroupBox {
                border:1px solid #2b3b4d;
                border-radius:6px;
                margin-top:12px;
                padding-top:10px;
                font-weight:800;
                color:#8fc5f4;
            }
            QGroupBox::title {
                subcontrol-origin:margin;
                left:10px;
                padding:0 5px;
            }
            QLabel#valueLabel {
                color:#e9f1f8;
                font-weight:700;
            }
            QLabel#metricName { color:#8fa6bb; }
            QLabel#defaultValue {
                color:#73889c;
                font-size:10px;
            }
            QTabWidget::pane {
                border:1px solid #2b3b4d;
            }
            QTabBar::tab {
                background:#172130;
                padding:9px 12px;
                border:1px solid #2b3b4d;
                font-size:11px;
                font-weight:700;
            }
            QTabBar::tab:selected {
                background:#28415e;
                color:#9dd4ff;
            }
            QDoubleSpinBox,
            QSpinBox,
            QLineEdit {
                background:#0d141d;
                border:1px solid #35485e;
                border-radius:4px;
                padding:5px;
                min-height:22px;
            }
            QDoubleSpinBox:focus,
            QSpinBox:focus,
            QLineEdit:focus {
                border:1px solid #75c8ff;
            }
            QCheckBox { spacing:8px; }
            QPlainTextEdit {
                background:#080d12;
                border:1px solid #2b3b4d;
                color:#b9cfdf;
                font-family:"DejaVu Sans Mono";
                font-size:11px;
            }
            QScrollArea { border:none; }
            QSplitter::handle { background:#263648; }
        )");
    }
};

int main(int argc, char** argv) {
    ros::init(
        argc,
        argv,
        "hybrid_chase_part3_vision_gui",
        ros::init_options::NoSigintHandler);

    QApplication application(argc, argv);
    HybridChasePart3Gui window;
    window.show();
    return application.exec();
}
