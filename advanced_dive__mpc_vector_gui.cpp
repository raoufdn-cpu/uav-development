// TUNGA Kamikaze GPS Vector MPC GUI
// Backend executable default: advanced_dive__mpc_vector
// Design language adapted from the HyperChase Part 3 control station.
// Flow: FBWA+MPC PRE-GAIN/NAV -> DIVE -> RECOVER -> AUTO
// PRE-GAIN and DIVE expose independent MPC/filter/smoothing profiles.

#include <ros/ros.h>
#include <ros/param.h>

#include <geometry_msgs/TwistStamped.h>
#include <sensor_msgs/NavSatFix.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>

#include <mavros_msgs/OverrideRCIn.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>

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
#include <QTabBar>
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
#include <utility>
#include <vector>

namespace {
constexpr double kEarthRadiusM = 6371000.0;
constexpr double kFreshStateS = 2.0;
constexpr double kFreshDataS  = 1.5;

double deg2rad(double v) { return v * M_PI / 180.0; }
double rad2deg(double v) { return v * 180.0 / M_PI; }

double wrap360(double v) {
    while (v < 0.0) v += 360.0;
    while (v >= 360.0) v -= 360.0;
    return v;
}

double wrap180(double v) {
    while (v > 180.0) v -= 360.0;
    while (v < -180.0) v += 360.0;
    return v;
}

double haversineM(double lat1, double lon1, double lat2, double lon2) {
    const double p1 = deg2rad(lat1);
    const double p2 = deg2rad(lat2);
    const double dp = deg2rad(lat2-lat1);
    const double dl = deg2rad(lon2-lon1);
    const double a = std::sin(dp/2.0)*std::sin(dp/2.0) +
                     std::cos(p1)*std::cos(p2)*std::sin(dl/2.0)*std::sin(dl/2.0);
    return 2.0*kEarthRadiusM*std::atan2(std::sqrt(a), std::sqrt(std::max(0.0, 1.0-a)));
}

double bearingDeg(double lat1, double lon1, double lat2, double lon2) {
    const double p1 = deg2rad(lat1);
    const double p2 = deg2rad(lat2);
    const double dl = deg2rad(lon2-lon1);
    const double y = std::sin(dl)*std::cos(p2);
    const double x = std::cos(p1)*std::sin(p2) -
                     std::sin(p1)*std::cos(p2)*std::cos(dl);
    return wrap360(rad2deg(std::atan2(y, x)));
}

void deltaNorthEast(double lat1, double lon1, double lat2, double lon2,
                    double& north, double& east) {
    const double latm = deg2rad(0.5*(lat1+lat2));
    north = kEarthRadiusM * deg2rad(lat2-lat1);
    east  = kEarthRadiusM * deg2rad(lon2-lon1) * std::cos(latm);
}

void offsetLatLonMeters(double base_lat, double base_lon,
                        double north_m, double east_m,
                        double& out_lat, double& out_lon) {
    const double distance = std::hypot(north_m, east_m);
    if (distance < 1.0e-9) {
        out_lat = base_lat;
        out_lon = base_lon;
        return;
    }

    const double ad = distance / kEarthRadiusM;
    const double br = std::atan2(east_m, north_m);
    const double lat1 = deg2rad(base_lat);
    const double lon1 = deg2rad(base_lon);

    double s2 = std::sin(lat1)*std::cos(ad) +
                std::cos(lat1)*std::sin(ad)*std::cos(br);
    s2 = std::max(-1.0, std::min(1.0, s2));
    const double lat2 = std::asin(s2);
    const double lon2 = lon1 + std::atan2(
        std::sin(br)*std::sin(ad)*std::cos(lat1),
        std::cos(ad)-std::sin(lat1)*std::sin(lat2));

    out_lat = rad2deg(lat2);
    out_lon = wrap180(rad2deg(lon2));
}

QString cleanAnsi(QString text) {
    static const QRegularExpression ansi(
        QStringLiteral("\\x1B(?:[@-Z\\\\-_]|\\[[0-?]*[ -/]*[@-~])"));
    text.remove(ansi);
    return text;
}
}

class FullWidthTabWidget final : public QTabWidget {
public:
    explicit FullWidthTabWidget(QWidget* parent = nullptr)
        : QTabWidget(parent) {
        tabBar()->setExpanding(true);
        tabBar()->setElideMode(Qt::ElideNone);
    }
};

class TypingOnlyDoubleSpinBox final : public QDoubleSpinBox {
public:
    explicit TypingOnlyDoubleSpinBox(QWidget* parent=nullptr) : QDoubleSpinBox(parent) {
        setFocusPolicy(Qt::StrongFocus);
        setButtonSymbols(QAbstractSpinBox::NoButtons);
        setKeyboardTracking(false);
    }
protected:
    void wheelEvent(QWheelEvent* event) override { event->ignore(); }
    void keyPressEvent(QKeyEvent* event) override {
        const int k = event->key();
        if (k==Qt::Key_Up || k==Qt::Key_Down || k==Qt::Key_PageUp || k==Qt::Key_PageDown) {
            event->ignore(); return;
        }
        QDoubleSpinBox::keyPressEvent(event);
    }
};

class TypingOnlySpinBox final : public QSpinBox {
public:
    explicit TypingOnlySpinBox(QWidget* parent=nullptr) : QSpinBox(parent) {
        setFocusPolicy(Qt::StrongFocus);
        setButtonSymbols(QAbstractSpinBox::NoButtons);
        setKeyboardTracking(false);
    }
protected:
    void wheelEvent(QWheelEvent* event) override { event->ignore(); }
    void keyPressEvent(QKeyEvent* event) override {
        const int k = event->key();
        if (k==Qt::Key_Up || k==Qt::Key_Down || k==Qt::Key_PageUp || k==Qt::Key_PageDown) {
            event->ignore(); return;
        }
        QSpinBox::keyPressEvent(event);
    }
};

class KamikazeVectorGui final : public QMainWindow {
public:
    KamikazeVectorGui() : nh_(), private_nh_("~") {
        private_nh_.param<std::string>("controller_package", controller_package_, "test_pkg");
        private_nh_.param<std::string>("controller_executable", controller_executable_, "advanced_dive__mpc_vector");
        private_nh_.param<std::string>("controller_name", controller_name_, "advanced_dive__mpc_vector");

        buildUi();
        createParameterDefinitions();
        rebuildParameterTabs();
        applyDefaults(false);
        setupControllerProcess();
        setupRos();

        ros_timer_ = new QTimer(this);
        connect(ros_timer_, &QTimer::timeout, this, [this] {
            if (!ros::ok()) { close(); return; }
            ros::spinOnce();
            updateUi();
        });
        ros_timer_->start(50);

        appendLocalLog(QString("Kamikaze Vector MPC GUI ready. Backend: %1/%2")
                       .arg(QString::fromStdString(controller_package_),
                            QString::fromStdString(controller_executable_)));
    }

    ~KamikazeVectorGui() override {
        if (controller_process_ && controller_process_->state()!=QProcess::NotRunning) {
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
        double min_value{0.0};
        double max_value{0.0};
        double step{0.1};
        int decimals{3};
        QWidget* editor{nullptr};
    };

    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    std::string controller_package_;
    std::string controller_executable_;
    std::string controller_name_;

    ros::Subscriber state_sub_;
    ros::Subscriber gps_sub_;
    ros::Subscriber alt_sub_;
    ros::Subscriber heading_sub_;
    ros::Subscriber velocity_sub_;
    ros::Publisher abort_pub_;
    ros::Publisher auto_pub_;
    ros::Publisher offset_pub_;
    ros::Publisher rc_override_pub_;
    ros::ServiceClient set_mode_client_;

    QTimer* ros_timer_{nullptr};
    QProcess* controller_process_{nullptr};
    bool stop_requested_{false};
    QString phase_{"NODE STOPPED"};

    QTabWidget* parameter_tabs_{nullptr};
    QPlainTextEdit* log_view_{nullptr};
    QLabel* top_status_{nullptr};
    QLabel* phase_banner_{nullptr};

    QLabel* fcu_status_{nullptr};
    QLabel* gps_status_{nullptr};
    QLabel* alt_status_{nullptr};
    QLabel* vel_status_{nullptr};
    QLabel* controller_status_{nullptr};
    QLabel* armed_status_{nullptr};
    QLabel* mode_status_{nullptr};

    QLabel* current_gps_{nullptr};
    QLabel* target_gps_{nullptr};
    QLabel* rel_alt_{nullptr};
    QLabel* ground_speed_{nullptr};
    QLabel* heading_{nullptr};
    QLabel* track_{nullptr};
    QLabel* target_bearing_{nullptr};
    QLabel* vector_error_{nullptr};
    QLabel* distance_{nullptr};
    QLabel* los_rate_{nullptr};
    QLabel* projected_miss_{nullptr};
    QLabel* tca_{nullptr};
    QLabel* vector_ne_{nullptr};
    QLabel* velocity_neu_{nullptr};

    TypingOnlyDoubleSpinBox* correction_m_{nullptr};
    QLabel* correction_preview_{nullptr};

    std::vector<ParamDef> params_;
    std::map<QString,QFormLayout*> forms_;
    QMap<QWidget*,QVariant> confirmed_values_;
    bool suppress_confirmation_{false};

    mavros_msgs::State state_;
    sensor_msgs::NavSatFix gps_;
    geometry_msgs::TwistStamped velocity_;
    double rel_alt_m_{0.0};
    double heading_deg_{0.0};
    bool gps_valid_{false};
    bool heading_valid_{false};
    bool velocity_valid_{false};
    ros::Time state_stamp_, gps_stamp_, alt_stamp_, heading_stamp_, velocity_stamp_;

    // ---------- UI ----------
    void buildUi() {
        setWindowTitle("TUNGA | Kamikaze GPS Vector MPC");
        const QRect available = QApplication::primaryScreen()->availableGeometry();
        resize(qBound(860, int(available.width()*0.90), available.width()),
               qBound(650, int(available.height()*0.90), available.height()));
        setMinimumSize(800, 580);

        auto* central = new QWidget(this);
        auto* root = new QVBoxLayout(central);
        root->setContentsMargins(12,10,12,10);
        root->setSpacing(6);

        auto* title_row = new QHBoxLayout;
        auto* title = new QLabel("KAMIKAZE GPS VECTOR MPC");
        title->setObjectName("title");
        title_row->addWidget(title);
        title_row->addStretch();
        auto* backend = new QLabel(QString("Backend: %1").arg(QString::fromStdString(controller_executable_)));
        backend->setObjectName("backendLabel");
        title_row->addWidget(backend);
        auto* clock = new QLabel;
        clock->setObjectName("clock");
        title_row->addSpacing(18);
        title_row->addWidget(clock);
        root->addLayout(title_row);

        auto* clock_timer = new QTimer(this);
        connect(clock_timer, &QTimer::timeout, this, [clock] {
            clock->setText(QDateTime::currentDateTime().toString("dd.MM.yyyy  hh:mm:ss"));
        });
        clock_timer->start(1000);

        auto* control_bar = new QFrame;
        control_bar->setObjectName("controlBar");
        auto* controls = new QGridLayout(control_bar);
        controls->setContentsMargins(10,8,10,8);
        controls->setHorizontalSpacing(7);
        controls->setVerticalSpacing(6);

        auto* start = makeButton("▶  START DIVE NODE", "startButton");
        auto* stop = makeButton("■  STOP NODE", "stopButton");
        auto* abort = makeButton("ABORT → RECOVER", "abortButton");
        auto* emergency = makeButton("⚠  EMERGENCY: AUTO + STOP", "emergencyButton");
        auto* release = makeButton("↺  RESET RC OVERRIDE", "resetButton");
        auto* save = makeButton("SAVE PARAMETERS", "normalButton");
        auto* load = makeButton("LOAD PARAMETERS", "normalButton");
        auto* defaults = makeButton("RESET DEFAULTS", "normalButton");

        controls->addWidget(start,0,0);
        controls->addWidget(stop,0,1);
        controls->addWidget(abort,0,2);
        controls->addWidget(emergency,0,3,1,2);
        controls->addWidget(release,1,0);
        controls->addWidget(save,1,1);
        controls->addWidget(load,1,2);
        controls->addWidget(defaults,1,3);

        top_status_ = new QLabel("SAFE DEFAULTS LOADED");
        top_status_->setObjectName("topStatus");
        top_status_->setAlignment(Qt::AlignCenter);
        top_status_->setWordWrap(true);
        controls->addWidget(top_status_,1,4);
        for (int c=0;c<5;++c) controls->setColumnStretch(c,1);
        controls->setColumnStretch(4,2);
        root->addWidget(control_bar);

        connect(start,&QPushButton::clicked,this,[this]{startNode();});
        connect(stop,&QPushButton::clicked,this,[this]{stopNode();});
        connect(abort,&QPushButton::clicked,this,[this]{abortDive();});
        connect(emergency,&QPushButton::clicked,this,[this]{emergencyAutoStop();});
        connect(release,&QPushButton::clicked,this,[this]{releaseRcOverride();});
        connect(save,&QPushButton::clicked,this,[this]{saveParameters();});
        connect(load,&QPushButton::clicked,this,[this]{loadParameters();});
        connect(defaults,&QPushButton::clicked,this,[this]{resetDefaultsWithConfirmation();});

        phase_banner_ = new QLabel("PHASE: NODE STOPPED");
        phase_banner_->setAlignment(Qt::AlignCenter);
        phase_banner_->setObjectName("phaseWaiting");
        root->addWidget(phase_banner_);

        auto* upper = new QGridLayout;
        upper->setHorizontalSpacing(10);
        QWidget* connection_panel = buildConnectionPanel();
        QWidget* live_panel = buildLivePanel();
        connection_panel->setMinimumWidth(350);
        connection_panel->setMaximumWidth(430);
        live_panel->setMinimumWidth(760);
        upper->addWidget(connection_panel,0,0);
        upper->addWidget(live_panel,0,1);
        upper->setColumnStretch(0,1);
        upper->setColumnStretch(1,3);
        root->addLayout(upper);

        root->addWidget(buildCorrectionPanel());

        // Main workspace: parameters and LOGS share the same full-height tab area.
        parameter_tabs_ = new FullWidthTabWidget;
        parameter_tabs_->setUsesScrollButtons(true);
        parameter_tabs_->setDocumentMode(true);
        parameter_tabs_->setMinimumHeight(210);
        parameter_tabs_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        root->addWidget(parameter_tabs_,1);

        setCentralWidget(central);
        applyTheme();
    }

    QPushButton* makeButton(const QString& text,const QString& object_name) {
        auto* b = new QPushButton(text);
        b->setObjectName(object_name);
        b->setMinimumHeight(34);
        b->setMaximumHeight(36);
        b->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);
        return b;
    }

    QWidget* buildConnectionPanel() {
        auto* g = new QGroupBox("CONNECTION & DATA STATUS");
        auto* grid = new QGridLayout(g);
        fcu_status_ = statusLabel("FCU: NO LINK");
        gps_status_ = statusLabel("GPS: NO DATA");
        alt_status_ = statusLabel("Rel Alt: NO DATA");
        vel_status_ = statusLabel("Velocity: NO DATA");
        controller_status_ = statusLabel("Controller: STOPPED");
        armed_status_ = valueLabel("NO");
        mode_status_ = valueLabel("?");
        grid->addWidget(fcu_status_,0,0,1,2);
        grid->addWidget(gps_status_,1,0);
        grid->addWidget(alt_status_,1,1);
        grid->addWidget(vel_status_,2,0,1,2);
        grid->addWidget(controller_status_,3,0,1,2);
        grid->addWidget(new QLabel("Armed"),4,0);
        grid->addWidget(armed_status_,4,1);
        grid->addWidget(new QLabel("Mode"),5,0);
        grid->addWidget(mode_status_,5,1);
        return g;
    }

    QWidget* buildLivePanel() {
        auto* g = new QGroupBox("LIVE VECTOR / INTERCEPT DATA");
        g->setMinimumHeight(145);

        auto* root = new QHBoxLayout(g);
        root->setContentsMargins(10,8,10,8);
        root->setSpacing(18);

        auto* left_widget = new QWidget;
        auto* left = new QGridLayout(left_widget);
        left->setContentsMargins(0,0,0,0);
        left->setHorizontalSpacing(10);
        left->setVerticalSpacing(3);
        left->setColumnStretch(1,1);

        auto* right_widget = new QWidget;
        auto* right = new QGridLayout(right_widget);
        right->setContentsMargins(0,0,0,0);
        right->setHorizontalSpacing(10);
        right->setVerticalSpacing(3);
        right->setColumnStretch(1,1);

        current_gps_ = valueLabel("--");
        target_gps_ = valueLabel("--");
        rel_alt_ = valueLabel("--");
        ground_speed_ = valueLabel("--");
        heading_ = valueLabel("--");
        track_ = valueLabel("--");
        target_bearing_ = valueLabel("--");
        vector_error_ = valueLabel("--");
        distance_ = valueLabel("--");
        los_rate_ = valueLabel("--");
        projected_miss_ = valueLabel("--");
        tca_ = valueLabel("--");
        vector_ne_ = valueLabel("--");
        velocity_neu_ = valueLabel("--");

        addMetric(left,0,0,"Aircraft GPS",current_gps_);
        addMetric(left,1,0,"Rel Alt",rel_alt_);
        addMetric(left,2,0,"Ground Speed",ground_speed_);
        addMetric(left,3,0,"Heading",heading_);
        addMetric(left,4,0,"Target Bearing",target_bearing_);
        addMetric(left,5,0,"LOS Rate",los_rate_);
        addMetric(left,6,0,"Time to Closest",tca_);

        addMetric(right,0,0,"Effective Target",target_gps_);
        addMetric(right,1,0,"Distance",distance_);
        addMetric(right,2,0,"Velocity N/E/U",velocity_neu_);
        addMetric(right,3,0,"Ground Track",track_);
        addMetric(right,4,0,"Vector Error",vector_error_);
        addMetric(right,5,0,"Projected Miss",projected_miss_);
        addMetric(right,6,0,"Target Vector N/E",vector_ne_);

        root->addWidget(left_widget,1);
        root->addWidget(right_widget,1);
        return g;
    }

    QWidget* buildCorrectionPanel() {
        auto* group = new QGroupBox("MANUAL TARGET CORRECTION — AIRCRAFT FRAME");
        auto* root = new QHBoxLayout(group);

        auto* left = new QVBoxLayout;
        auto* row = new QHBoxLayout;
        row->addWidget(new QLabel("Correction distance:"));
        correction_m_ = new TypingOnlyDoubleSpinBox;
        correction_m_->setRange(0.0,100.0);
        correction_m_->setDecimals(1);
        correction_m_->setSingleStep(1.0);
        correction_m_->setValue(2.0);
        correction_m_->setSuffix(" m");
        correction_m_->setMaximumWidth(130);
        correction_m_->setMinimumHeight(26);
        correction_m_->setMaximumHeight(28);
        row->addWidget(correction_m_);
        row->addStretch();
        left->addLayout(row);
        correction_preview_ = new QLabel("Target correction preview");
        correction_preview_->setWordWrap(true);
        correction_preview_->setObjectName("correctionPreview");
        left->addWidget(correction_preview_);
        root->addLayout(left,2);

        auto* dir = new QGridLayout;
        auto makeDir = [this,dir](const QString& text,int r,int c,double f,double right,const QString& name){
            auto* b = new QPushButton(text);
            b->setMinimumHeight(27);
            b->setMaximumHeight(29);
            dir->addWidget(b,r,c);
            connect(b,&QPushButton::clicked,this,[this,f,right,name]{applyTargetCorrectionDirection(f,right,name);});
        };
        makeDir("↖ FWD-L",0,0, 1,-1,"FORWARD-LEFT");
        makeDir("↑ FORWARD",0,1,1,0,"FORWARD");
        makeDir("↗ FWD-R",0,2,1,1,"FORWARD-RIGHT");
        makeDir("← LEFT",1,0,0,-1,"LEFT");
        auto* zero = new QPushButton("● ZERO");
        zero->setObjectName("zeroButton");
        dir->addWidget(zero,1,1);
        connect(zero,&QPushButton::clicked,this,[this]{setTargetOffsetNE(0.0,0.0,"ZERO");});
        makeDir("RIGHT →",1,2,0,1,"RIGHT");
        makeDir("↙ BACK-L",2,0,-1,-1,"BACK-LEFT");
        makeDir("↓ BACK",2,1,-1,0,"BACK");
        makeDir("↘ BACK-R",2,2,-1,1,"BACK-RIGHT");
        root->addLayout(dir,1);
        return group;
    }

    static void addMetric(QGridLayout* grid,int row,int col,const QString& name,QLabel* value) {
        auto* l = new QLabel(name);
        l->setObjectName("metricName");
        l->setMinimumWidth(120);
        l->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Preferred);
        value->setMinimumWidth(235);
        value->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
        value->setTextInteractionFlags(Qt::TextSelectableByMouse);
        value->setWordWrap(false);
        grid->addWidget(l,row,col);
        grid->addWidget(value,row,col+1);
    }

    QLabel* statusLabel(const QString& text) {
        auto* l = new QLabel("●  "+text);
        setIndicator(l,false);
        return l;
    }
    QLabel* valueLabel(const QString& text) {
        auto* l = new QLabel(text);
        l->setObjectName("valueLabel");
        return l;
    }
    void setIndicator(QLabel* l,bool ok,bool warning=false) {
        const char* c = warning ? "#f6c344" : (ok ? "#38d996" : "#ef5b67");
        l->setStyleSheet(QString("font-weight:700;color:%1;").arg(c));
    }
    void setStatusLine(QLabel* l,const QString& title,bool ok,const QString& detail,bool warning=false) {
        l->setText(QString("●  %1: %2").arg(title,detail));
        setIndicator(l,ok,warning);
    }

    // ---------- Parameters ----------
    void addDouble(const QString& tab,const QString& name,double def,double mn,double mx,double step,int dec=3) {
        params_.push_back({tab,name,ParamDef::Double,def,mn,mx,step,dec,nullptr});
    }
    void addInt(const QString& tab,const QString& name,int def,int mn,int mx,int step) {
        params_.push_back({tab,name,ParamDef::Int,def,double(mn),double(mx),double(step),0,nullptr});
    }
    void addBool(const QString& tab,const QString& name,bool def) {
        params_.push_back({tab,name,ParamDef::Bool,def,0,1,1,0,nullptr});
    }
    void addString(const QString& tab,const QString& name,const QString& def) {
        params_.push_back({tab,name,ParamDef::String,def,0,0,0,0,nullptr});
    }

    void createParameterDefinitions() {
        // Preserve the tuned defaults from the previous kamikaze GUI where the backend still uses them.
        addDouble("Mission", "target_lat", 37.9806370, -90, 90, 0.000001, 7);
        addDouble("Mission", "target_lon", 41.8424640, -180, 180, 0.000001, 7);
        addDouble("Mission", "target_offset_north_m", 0.0, -100, 100, 0.1, 2);
        addDouble("Mission", "target_offset_east_m", 0.0, -100, 100, 0.1, 2);
        addDouble("Mission", "trigger_dist_m", 180.0, 20, 5000, 1, 1);
        // Competition limits: normal flight starts at >= 50 m, the kamikaze
        // task may descend to 30 m, and the maximum permitted altitude is 300 m.
        addDouble("Mission", "dive_start_alt_min_m", 110.0, 50, 300, 1, 1);
        addDouble("Mission", "dive_floor_alt_m", 65.0, 30, 300, 1, 1);
        addDouble("Mission", "dive_floor_margin_m", 5.0, 0, 200, 0.5, 1);

        addBool("PRE-GAIN NAV", "use_fbwa_mpc_nav", true);
        addBool("PRE-GAIN NAV", "pregain_from_start_until_trigger", true);
        addBool("PRE-GAIN NAV", "skip_prealign_after_trigger", true);
        addBool("PRE-GAIN NAV", "use_guided_nav_before_trigger", false);
        addBool("PRE-GAIN NAV", "send_reposition_in_nav", false);
        addBool("PRE-GAIN NAV", "auto_arm_on_start", false);
        addDouble("PRE-GAIN NAV", "nav_mode_retry_s", 0.50, 0.05, 10, 0.05, 2);
        addDouble("PRE-GAIN NAV", "nav_throttle", 0.55, 0, 1, 0.01, 3);
        addBool("PRE-GAIN NAV", "nav_alt_hold_enabled", true);
        addDouble("PRE-GAIN NAV", "nav_alt_target_m", -1.0, -1, 10000, 1, 1);
        addDouble("PRE-GAIN NAV", "nav_alt_kp_pitch", 0.55, 0, 3, 0.01, 3);
        addDouble("PRE-GAIN NAV", "nav_mpc_pitch_deg", 0.0, -20, 20, 0.5, 2);
        addDouble("PRE-GAIN NAV", "nav_mpc_pitch_min_deg", -10.0, -45, 20, 0.5, 2);
        addDouble("PRE-GAIN NAV", "nav_mpc_pitch_max_deg", 5.0, -20, 45, 0.5, 2);
        addDouble("PRE-GAIN NAV", "nav_mpc_roll_cmd_max_deg", 36.0, 0, 80, 0.5, 2);
        addDouble("PRE-GAIN NAV", "nav_mpc_roll_grid_deg", 2.0, 0.1, 20, 0.1, 2);
        addDouble("PRE-GAIN NAV", "nav_mpc_pitch_grid_deg", 1.0, 0.1, 20, 0.1, 2);

        // PRE-GAIN-only predictive profile.  These names map one-to-one to the
        // new backend and never alter the DIVE profile below.
        addBool("PRE-GAIN MPC", "pregain_use_vec_filter", true);
        addDouble("PRE-GAIN MPC", "pregain_vec_filter_alpha", 0.16, 0, 1, 0.01, 3);
        addInt("PRE-GAIN MPC", "pregain_mpc_N", 16, 1, 120, 1);
        addDouble("PRE-GAIN MPC", "pregain_mpc_dt", 0.14, 0.01, 0.5, 0.01, 3);
        addDouble("PRE-GAIN MPC", "pregain_mpc_model_kr", 1.0, 0, 20, 0.1, 2);
        addDouble("PRE-GAIN MPC", "pregain_mpc_model_kp", 2.0, 0, 20, 0.1, 2);
        addDouble("PRE-GAIN MPC", "pregain_mpc_terminal_lookahead_s", 12.0, 0.5, 60, 0.5, 2);

        addDouble("PRE-GAIN MPC", "pregain_mpc_q_vec", 8.0, 0, 100, 0.1, 3);
        addDouble("PRE-GAIN MPC", "pregain_mpc_q_cross", 0.030, 0, 10, 0.001, 4);
        addDouble("PRE-GAIN MPC", "pregain_mpc_q_pitch", 7.5, 0, 100, 0.1, 3);
        addDouble("PRE-GAIN MPC", "pregain_mpc_q_terminal", 0.50, 0, 100, 0.05, 3);
        addDouble("PRE-GAIN MPC", "pregain_mpc_q_floor", 5500.0, 0, 50000, 100, 1);
        addDouble("PRE-GAIN MPC", "pregain_mpc_q_los_rate", 1.20, 0, 100, 0.05, 3);
        addDouble("PRE-GAIN MPC", "pregain_mpc_q_terminal_miss", 0.90, 0, 100, 0.05, 3);
        addDouble("PRE-GAIN MPC", "pregain_mpc_q_bad_closing", 0.35, 0, 100, 0.05, 3);
        addDouble("PRE-GAIN MPC", "pregain_mpc_r_roll", 0.040, 0, 10, 0.001, 4);
        addDouble("PRE-GAIN MPC", "pregain_mpc_r_pitch", 0.060, 0, 10, 0.001, 4);
        addDouble("PRE-GAIN MPC", "pregain_mpc_r_droll", 2.2, 0, 100, 0.05, 3);
        addDouble("PRE-GAIN MPC", "pregain_mpc_r_dpitch", 0.35, 0, 100, 0.05, 3);
        addDouble("PRE-GAIN MPC", "pregain_mpc_r_pitch_ref", 1.80, 0, 100, 0.05, 3);

        addDouble("PRE-GAIN MPC", "pregain_roll_slew_deg_s", 45.0, 0, 300, 1, 2);
        addDouble("PRE-GAIN MPC", "pregain_pitch_slew_deg_s", 38.0, 0, 300, 1, 2);
        addDouble("PRE-GAIN MPC", "pregain_cmd_filter_alpha", 0.55, 0, 1, 0.01, 3);
        addDouble("PRE-GAIN MPC", "pregain_roll_deadband_deg", 0.8, 0, 20, 0.1, 2);
        addDouble("PRE-GAIN MPC", "pregain_pitch_deadband_deg", 0.5, 0, 20, 0.1, 2);

        addBool("PRE_ALIGN", "use_fbwa_mpc_prealign", true);
        addDouble("PRE_ALIGN", "align_hdg_tol_deg", 6.0, 0, 45, 0.1, 2);
        addDouble("PRE_ALIGN", "align_kp_roll", 0.28, 0, 2, 0.01, 3);
        addDouble("PRE_ALIGN", "align_roll_max_deg", 7.0, 0, 60, 0.5, 2);
        addDouble("PRE_ALIGN", "align_time_max_s", 1.0, 0, 30, 0.1, 2);
        addDouble("PRE_ALIGN", "pre_align_throttle", 0.65, 0, 1, 0.01, 3);
        addDouble("PRE_ALIGN", "pre_align_mpc_pitch_deg", 0.0, -20, 20, 0.5, 2);
        addDouble("PRE_ALIGN", "pre_align_mpc_pitch_min_deg", -6.0, -45, 20, 0.5, 2);
        addDouble("PRE_ALIGN", "pre_align_mpc_pitch_max_deg", 6.0, -20, 45, 0.5, 2);
        addDouble("PRE_ALIGN", "pre_align_mpc_roll_cmd_max_deg", 18.0, 0, 80, 0.5, 2);
        addDouble("PRE_ALIGN", "pre_align_mpc_roll_grid_deg", 2.0, 0.1, 20, 0.1, 2);
        addDouble("PRE_ALIGN", "pre_align_mpc_pitch_grid_deg", 1.0, 0.1, 20, 0.1, 2);
        addDouble("PRE_ALIGN", "pre_align_mode_retry_s", 0.50, 0.05, 10, 0.05, 2);

        addDouble("DIVE / RECOVERY", "dive_pitch_deg", -34.0, -89, 20, 0.5, 2);
        addDouble("DIVE / RECOVERY", "dive_throttle", 0.30, 0, 1, 0.01, 3);
        addBool("DIVE / RECOVERY", "enable_dive_time_limit", true);
        addDouble("DIVE / RECOVERY", "max_dive_time_s", 1.5, 0.2, 120, 0.1, 2);
        addDouble("DIVE / RECOVERY", "recover_pitch_deg", 16.0, -20, 60, 0.5, 2);
        addDouble("DIVE / RECOVERY", "recover_throttle", 0.80, 0, 1, 0.01, 3);
        addDouble("DIVE / RECOVERY", "recover_time_s", 1.5, 0, 60, 0.1, 2);

        addBool("DIVE LOS", "use_los_pitch_ref", true);
        addDouble("DIVE LOS", "pitch_target_alt_m", 0.0, -500, 10000, 0.5, 2);
        addDouble("DIVE LOS", "pitch_min_down_deg", 8.0, 0, 89, 0.5, 2);
        addDouble("DIVE LOS", "pitch_max_down_deg", 50.0, 0, 89, 0.5, 2);
        addDouble("DIVE LOS", "pitch_blend", 0.65, 0, 1, 0.01, 3);
        addDouble("DIVE LOS", "pitch_ref_filter_alpha", 0.35, 0, 1, 0.01, 3);

        addString("SENSORS / VECTOR", "velocity_topic", "/mavros/local_position/velocity_local");
        addBool("SENSORS / VECTOR", "use_velocity_topic", true);
        addDouble("SENSORS / VECTOR", "velocity_timeout_s", 0.45, 0.05, 5, 0.05, 2);
        addDouble("SENSORS / VECTOR", "gps_stale_abort_s", 0.80, 0.1, 5, 0.05, 2);
        addDouble("SENSORS / VECTOR", "imu_stale_abort_s", 0.60, 0.1, 5, 0.05, 2);
        addDouble("SENSORS / VECTOR", "rel_alt_stale_abort_s", 0.60, 0.1, 5, 0.05, 2);
        addBool("SENSORS / VECTOR", "sensor_guard_enabled", true);
        addDouble("SENSORS / VECTOR", "min_track_speed_mps", 3.0, 0, 50, 0.1, 2);
        addDouble("SENSORS / VECTOR", "flight_path_offset_limit_deg", 18.0, 0, 60, 0.5, 2);
        addDouble("SENSORS / VECTOR", "default_ground_speed_mps", 19.0, 0, 80, 0.5, 2);
        addDouble("SENSORS / VECTOR", "min_ground_speed_mps", 9.0, 0, 80, 0.5, 2);
        addDouble("SENSORS / VECTOR", "max_ground_speed_mps", 38.0, 1, 100, 0.5, 2);
        addDouble("SENSORS / VECTOR", "speed_filter_alpha", 0.20, 0, 1, 0.01, 3);

        // DIVE-only predictive profile.  Existing tuned GUI defaults are retained;
        // the separation changes ownership, not the aircraft's current tune.
        addBool("DIVE MPC", "use_vec_filter", true);
        addDouble("DIVE MPC", "vec_filter_alpha", 0.16, 0, 1, 0.01, 3);
        addInt("DIVE MPC", "mpc_N", 16, 1, 120, 1);
        addDouble("DIVE MPC", "mpc_dt", 0.14, 0.01, 0.5, 0.01, 3);
        addDouble("DIVE MPC", "mpc_model_kr", 2.8, 0, 20, 0.1, 2);
        addDouble("DIVE MPC", "mpc_model_kp", 2.0, 0, 20, 0.1, 2);
        addDouble("DIVE MPC", "mpc_roll_cmd_max_deg", 34.0, 0, 80, 0.5, 2);
        addDouble("DIVE MPC", "mpc_roll_grid_deg", 2.0, 0.1, 20, 0.1, 2);
        addDouble("DIVE MPC", "mpc_pitch_grid_deg", 2.0, 0.1, 20, 0.1, 2);
        addDouble("DIVE MPC", "mpc_pitch_cmd_min_down_deg", 8.0, 0, 89, 0.5, 2);
        addDouble("DIVE MPC", "mpc_pitch_cmd_max_down_deg", 50.0, 0, 89, 0.5, 2);
        addDouble("DIVE MPC", "mpc_terminal_lookahead_s", 12.0, 0.5, 60, 0.5, 2);

        addDouble("DIVE MPC", "mpc_q_vec", 8.0, 0, 100, 0.1, 3);
        addDouble("DIVE MPC", "mpc_q_cross", 0.030, 0, 10, 0.001, 4);
        addDouble("DIVE MPC", "mpc_q_pitch", 7.5, 0, 100, 0.1, 3);
        addDouble("DIVE MPC", "mpc_q_terminal", 0.50, 0, 100, 0.05, 3);
        addDouble("DIVE MPC", "mpc_q_floor", 5500.0, 0, 50000, 100, 1);
        addDouble("DIVE MPC", "mpc_q_los_rate", 1.20, 0, 100, 0.05, 3);
        addDouble("DIVE MPC", "mpc_q_terminal_miss", 0.90, 0, 100, 0.05, 3);
        addDouble("DIVE MPC", "mpc_q_bad_closing", 0.35, 0, 100, 0.05, 3);
        addDouble("DIVE MPC", "mpc_r_roll", 0.040, 0, 10, 0.001, 4);
        addDouble("DIVE MPC", "mpc_r_pitch", 0.060, 0, 10, 0.001, 4);
        addDouble("DIVE MPC", "mpc_r_droll", 0.22, 0, 100, 0.05, 3);
        addDouble("DIVE MPC", "mpc_r_dpitch", 0.35, 0, 100, 0.05, 3);
        addDouble("DIVE MPC", "mpc_r_pitch_ref", 1.80, 0, 100, 0.05, 3);

        addDouble("DIVE MPC", "roll_slew_deg_s", 45.0, 0, 300, 1, 2);
        addDouble("DIVE MPC", "pitch_slew_deg_s", 38.0, 0, 300, 1, 2);
        addDouble("DIVE MPC", "cmd_filter_alpha", 0.55, 0, 1, 0.01, 3);
        addDouble("DIVE MPC", "roll_deadband_deg", 0.8, 0, 20, 0.1, 2);
        addDouble("DIVE MPC", "pitch_deadband_deg", 0.5, 0, 20, 0.1, 2);

        addInt("RC / Modes", "rc_ch_roll", 1, 1, 16, 1);
        addInt("RC / Modes", "rc_ch_pitch", 2, 1, 16, 1);
        addInt("RC / Modes", "rc_ch_throttle", 3, 1, 16, 1);
        addInt("RC / Modes", "rc_ch_yaw", 4, 1, 16, 1);
        addInt("RC / Modes", "stick_center_pwm", 1500, 900, 2100, 1);
        addInt("RC / Modes", "stick_half_range_pwm", 400, 100, 700, 1);
        addInt("RC / Modes", "thr_min_pwm", 1100, 900, 1500, 1);
        addInt("RC / Modes", "thr_max_pwm", 1900, 1500, 2100, 1);
        addDouble("RC / Modes", "lim_roll_max_deg", 45.0, 5, 89, 0.5, 2);
        addDouble("RC / Modes", "lim_pitch_up_deg", 25.0, 0, 89, 0.5, 2);
        addDouble("RC / Modes", "lim_pitch_down_deg", 45.0, 0, 89, 0.5, 2);
        addBool("RC / Modes", "invert_pitch_sign", false);
        addDouble("RC / Modes", "imu_pitch_sign", -1.0, -2, 2, 0.1, 2);
        addDouble("RC / Modes", "imu_roll_sign", 1.0, -2, 2, 0.1, 2);
        addString("RC / Modes", "guided_mode", "GUIDED");
        addString("RC / Modes", "fbw_mode", "FBWA");
        addString("RC / Modes", "auto_mode", "AUTO");
        addDouble("RC / Modes", "loop_hz", 50.0, 5, 300, 1, 1);
        addDouble("RC / Modes", "reposition_period_s", 1.0, 0.1, 60, 0.1, 2);
    }

    void rebuildParameterTabs() {
        const QStringList order = {"Mission","PRE-GAIN NAV","PRE-GAIN MPC","PRE_ALIGN",
                                   "DIVE / RECOVERY","DIVE LOS","DIVE MPC",
                                   "SENSORS / VECTOR","RC / Modes"};
        for (const QString& tab: order) {
            auto* content = new QWidget;
            auto* form = new QFormLayout(content);
            form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
            form->setLabelAlignment(Qt::AlignLeft|Qt::AlignVCenter);
            form->setContentsMargins(12,7,12,7);
            form->setHorizontalSpacing(14);
            form->setVerticalSpacing(3);
            forms_[tab] = form;

            QString scope_text;
            QString scope_style;
            if (tab=="PRE-GAIN NAV") {
                scope_text="PRE-GAIN ONLY — NAV command limits, altitude hold and throttle. Predictive gains are in PRE-GAIN MPC.";
                scope_style="pregainScope";
            } else if (tab=="PRE-GAIN MPC") {
                scope_text="PRE-GAIN ONLY — used by NAV and FBWA PRE_ALIGN. Changes here do not alter DIVE tuning.";
                scope_style="pregainScope";
            } else if (tab=="PRE_ALIGN") {
                scope_text="PRE_ALIGN command limits are shown here. Its predictive gains and smoothing come from PRE-GAIN MPC.";
                scope_style="pregainScope";
            } else if (tab=="DIVE / RECOVERY" || tab=="DIVE LOS") {
                scope_text="DIVE / RECOVERY ONLY — these values do not alter PRE-GAIN MPC tuning.";
                scope_style="diveScope";
            } else if (tab=="DIVE MPC") {
                scope_text="DIVE ONLY — vector filter, prediction, weights and smoothing are fully independent from PRE-GAIN.";
                scope_style="diveScope";
            }
            if (!scope_text.isEmpty()) {
                auto* scope = new QLabel(scope_text);
                scope->setObjectName(scope_style);
                scope->setWordWrap(true);
                scope->setMinimumHeight(34);
                form->addRow(scope);
            }

            auto* scroll = new QScrollArea;
            scroll->setWidgetResizable(true);
            scroll->setFrameShape(QFrame::NoFrame);
            scroll->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
            scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
            scroll->setWidget(content);
            parameter_tabs_->addTab(scroll,tab);
        }

        auto* logs_page = new QWidget;
        auto* logs_layout = new QVBoxLayout(logs_page);
        logs_layout->setContentsMargins(10,10,10,10);
        log_view_ = new QPlainTextEdit;
        log_view_->setReadOnly(true);
        log_view_->setMaximumBlockCount(1800);
        log_view_->setPlaceholderText("Controller and GUI logs appear here...");
        log_view_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        logs_layout->addWidget(log_view_);
        parameter_tabs_->addTab(logs_page,"LOGS");

        for (ParamDef& p: params_) {
            QWidget* editor=nullptr;
            if (p.type==ParamDef::Double) {
                auto* s = new TypingOnlyDoubleSpinBox;
                s->setDecimals(p.decimals); s->setRange(p.min_value,p.max_value); s->setSingleStep(p.step); editor=s;
            } else if (p.type==ParamDef::Int) {
                auto* s = new TypingOnlySpinBox;
                s->setRange(int(p.min_value),int(p.max_value)); s->setSingleStep(std::max(1,int(p.step))); editor=s;
            } else if (p.type==ParamDef::Bool) editor=new QCheckBox;
            else editor=new QLineEdit;
            p.editor=editor;

            editor->setMinimumHeight(24);
            editor->setMaximumHeight(28);
            editor->setMinimumWidth(260);
            auto* container=new QWidget;
            container->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
            container->setMinimumHeight(26);
            container->setMaximumHeight(30);
            auto* h=new QHBoxLayout(container);
            h->setContentsMargins(0,0,0,0);
            h->setSpacing(10);
            h->addWidget(editor,1);
            auto* def=new QLabel("Default: "+valueToText(p.default_value));
            def->setObjectName("defaultValue");
            def->setMinimumWidth(150);
            def->setAlignment(Qt::AlignLeft|Qt::AlignVCenter);
            h->addWidget(def);
            forms_.at(p.tab)->addRow(p.name,container);
            confirmed_values_[editor]=p.default_value;

            if (auto* s=qobject_cast<QDoubleSpinBox*>(editor)) {
                connect(s,&QAbstractSpinBox::editingFinished,this,[this,editor]{confirmEditorChange(editor); targetParamsMaybeChanged(editor);});
            } else if (auto* s=qobject_cast<QSpinBox*>(editor)) {
                connect(s,&QAbstractSpinBox::editingFinished,this,[this,editor]{confirmEditorChange(editor); targetParamsMaybeChanged(editor);});
            } else if (auto* l=qobject_cast<QLineEdit*>(editor)) {
                connect(l,&QLineEdit::editingFinished,this,[this,editor]{confirmEditorChange(editor);});
            } else if (auto* c=qobject_cast<QCheckBox*>(editor)) {
                connect(c,&QCheckBox::toggled,this,[this,editor](bool){
                    if (!suppress_confirmation_) QTimer::singleShot(0,this,[this,editor]{confirmEditorChange(editor);});
                });
            }
        }
    }

    QVariant editorValue(QWidget* e) const {
        if (auto* s=qobject_cast<QDoubleSpinBox*>(e)) return s->value();
        if (auto* s=qobject_cast<QSpinBox*>(e)) return s->value();
        if (auto* c=qobject_cast<QCheckBox*>(e)) return c->isChecked();
        if (auto* l=qobject_cast<QLineEdit*>(e)) return l->text().trimmed();
        return {};
    }
    void setEditorValue(QWidget* e,const QVariant& v) {
        const bool prev=suppress_confirmation_; suppress_confirmation_=true;
        if (auto* s=qobject_cast<QDoubleSpinBox*>(e)) s->setValue(v.toDouble());
        else if (auto* s=qobject_cast<QSpinBox*>(e)) s->setValue(v.toInt());
        else if (auto* c=qobject_cast<QCheckBox*>(e)) c->setChecked(v.toBool());
        else if (auto* l=qobject_cast<QLineEdit*>(e)) l->setText(v.toString());
        suppress_confirmation_=prev;
    }
    const ParamDef* findParam(const QString& name) const {
        for (const auto& p: params_) {
            if (p.name==name) return &p;
        }
        return nullptr;
    }
    ParamDef* findParam(const QString& name) {
        for (auto& p: params_) {
            if (p.name==name) return &p;
        }
        return nullptr;
    }
    QVariant value(const QString& name) const {
        const ParamDef* p=findParam(name); return p ? editorValue(p->editor) : QVariant();
    }
    QString valueToText(const QVariant& v) const {
        switch(v.type()) {
        case QVariant::Bool: return v.toBool()?"true":"false";
        case QVariant::Double: return QString::number(v.toDouble(),'g',12);
        case QVariant::Int: return QString::number(v.toInt());
        default: return v.toString();
        }
    }
    bool variantsEqual(const QVariant& a,const QVariant& b) const {
        if (a.type()==QVariant::Double || b.type()==QVariant::Double)
            return std::fabs(a.toDouble()-b.toDouble())<1e-10;
        return a==b;
    }
    QString parameterName(QWidget* e) const {
        for (const auto& p: params_) {
            if (p.editor==e) return p.name;
        }
        return "unknown";
    }
    bool confirmEditorChange(QWidget* e) {
        if (!e || suppress_confirmation_) return true;
        const QVariant old=confirmed_values_.value(e,editorValue(e));
        const QVariant now=editorValue(e);
        if (variantsEqual(old,now)) return true;
        const QString name=parameterName(e);
        const auto ans=QMessageBox::warning(this,"Flight Parameter Change",
            QString("Parameter: %1\nOld: %2\nNew: %3\n\nApply this change?")
                .arg(name,valueToText(old),valueToText(now)),
            QMessageBox::Yes|QMessageBox::No,QMessageBox::No);
        if (ans==QMessageBox::Yes) {
            confirmed_values_[e]=now;
            appendLocalLog(QString("Parameter accepted: %1 %2 -> %3").arg(name,valueToText(old),valueToText(now)));
            return true;
        }
        setEditorValue(e,old);
        appendLocalLog("Parameter restored: "+name);
        return false;
    }
    void targetParamsMaybeChanged(QWidget* e) {
        const QString n=parameterName(e);
        if (n=="target_lat" || n=="target_lon" || n=="target_offset_north_m" || n=="target_offset_east_m")
            updateCorrectionPreview();
    }

    void applyDefaults(bool show) {
        suppress_confirmation_=true;
        for (auto& p: params_) { setEditorValue(p.editor,p.default_value); confirmed_values_[p.editor]=p.default_value; }
        suppress_confirmation_=false;
        top_status_->setText(QString("DEFAULTS: %1/%1 LOADED").arg(params_.size()));
        updateCorrectionPreview();
        if (show) QMessageBox::information(this,"Defaults Restored",QString("Restored %1 parameters.").arg(params_.size()));
    }
    void resetDefaultsWithConfirmation() {
        if (QMessageBox::question(this,"Reset Defaults","Restore all kamikaze parameters to the saved corrected defaults?",
                                  QMessageBox::Yes|QMessageBox::No,QMessageBox::No)==QMessageBox::Yes)
            applyDefaults(true);
    }
    QString settingsPath() const { return QDir::homePath()+"/.ros/advanced_dive_mpc_vector_gui.ini"; }
    QString yamlPath() const { return QDir::homePath()+"/.ros/advanced_dive_mpc_vector_gui.yaml"; }

    void saveParameters() {
        QString err; if (!validateParameters(err)) { QMessageBox::critical(this,"Invalid Parameters",err); return; }
        QDir().mkpath(QDir::homePath()+"/.ros");
        QSettings s(settingsPath(),QSettings::IniFormat); s.clear();
        for (auto& p: params_) { const QVariant cur=editorValue(p.editor); s.setValue(p.name,cur); confirmed_values_[p.editor]=cur; }
        s.sync();
        QFile yaml(yamlPath());
        if (yaml.open(QIODevice::WriteOnly|QIODevice::Truncate|QIODevice::Text)) {
            QTextStream out(&yaml); out << "advanced_dive__mpc_vector:\n";
            for (const auto& p: params_) {
                const QVariant cur=editorValue(p.editor);
                out << "  " << p.name << ": ";
                if (p.type==ParamDef::String) {
                    QString q=cur.toString(); q.replace("\\","\\\\"); q.replace("\"","\\\""); out << "\"" << q << "\"";
                } else out << valueToText(cur);
                out << "\n";
            }
        }
        writeValuesToRosParameterServer();
        top_status_->setText(QString("%1 PARAMETERS SAVED").arg(params_.size()));
        QMessageBox::information(this,"Parameters Saved",QString("INI:\n%1\n\nYAML:\n%2").arg(settingsPath(),yamlPath()));
    }
    void loadParameters() {
        if (!QFile::exists(settingsPath())) { QMessageBox::information(this,"No Saved Parameters","No saved configuration yet."); return; }
        QSettings s(settingsPath(),QSettings::IniFormat); int loaded=0; bool migrated=false; suppress_confirmation_=true;
        for (auto& p: params_) if (s.contains(p.name)) { setEditorValue(p.editor,s.value(p.name)); confirmed_values_[p.editor]=editorValue(p.editor); ++loaded; }

        // One-time compatibility for configurations saved before PRE-GAIN and
        // DIVE were separated.  The former shared MPC values are copied into the
        // new PRE-GAIN fields so loading an old tune does not change flight behavior.
        if (!s.contains("pregain_mpc_N")) {
            const std::vector<std::pair<QString,QString>> legacy_to_pregain = {
                {"pregain_use_vec_filter", "use_vec_filter"},
                {"pregain_vec_filter_alpha", "vec_filter_alpha"},
                {"pregain_mpc_N", "mpc_N"},
                {"pregain_mpc_dt", "mpc_dt"},
                {"pregain_mpc_model_kr", "mpc_model_kr"},
                {"pregain_mpc_model_kp", "mpc_model_kp"},
                {"pregain_mpc_terminal_lookahead_s", "mpc_terminal_lookahead_s"},
                {"pregain_mpc_q_vec", "mpc_q_vec"},
                {"pregain_mpc_q_cross", "mpc_q_cross"},
                {"pregain_mpc_q_pitch", "mpc_q_pitch"},
                {"pregain_mpc_q_terminal", "mpc_q_terminal"},
                {"pregain_mpc_q_floor", "mpc_q_floor"},
                {"pregain_mpc_q_los_rate", "mpc_q_los_rate"},
                {"pregain_mpc_q_terminal_miss", "mpc_q_terminal_miss"},
                {"pregain_mpc_q_bad_closing", "mpc_q_bad_closing"},
                {"pregain_mpc_r_roll", "mpc_r_roll"},
                {"pregain_mpc_r_pitch", "mpc_r_pitch"},
                {"pregain_mpc_r_droll", "mpc_r_droll"},
                {"pregain_mpc_r_dpitch", "mpc_r_dpitch"},
                {"pregain_mpc_r_pitch_ref", "mpc_r_pitch_ref"},
                {"pregain_roll_slew_deg_s", "roll_slew_deg_s"},
                {"pregain_pitch_slew_deg_s", "pitch_slew_deg_s"},
                {"pregain_cmd_filter_alpha", "cmd_filter_alpha"},
                {"pregain_roll_deadband_deg", "roll_deadband_deg"},
                {"pregain_pitch_deadband_deg", "pitch_deadband_deg"}
            };
            for (const auto& names: legacy_to_pregain) {
                if (!s.contains(names.second)) continue;
                ParamDef* destination=findParam(names.first);
                if (!destination) continue;
                setEditorValue(destination->editor,s.value(names.second));
                confirmed_values_[destination->editor]=editorValue(destination->editor);
                ++loaded;
                migrated=true;
            }
        }
        suppress_confirmation_=false; updateCorrectionPreview();
        top_status_->setText(QString("SAVED CONFIG: %1/%2 LOADED%3")
                             .arg(loaded).arg(params_.size()).arg(migrated?" — PRE-GAIN MIGRATED":""));
        if (migrated) appendLocalLog("Legacy shared MPC tune copied into the independent PRE-GAIN profile.");
        QMessageBox::information(this,"Parameters Loaded",
            QString("Loaded %1/%2 parameters.%3")
                .arg(loaded).arg(params_.size())
                .arg(migrated?"\n\nLegacy shared MPC values were copied into PRE-GAIN once.":""));
    }

    bool validateParameters(QString& err) const {
        auto d=[this](const QString& n){return value(n).toDouble();};
        if (d("dive_floor_alt_m")+d("dive_floor_margin_m") >= d("dive_start_alt_min_m")) {
            err="Dive floor + margin must stay below dive start minimum altitude."; return false;
        }
        if (d("pitch_min_down_deg") > d("pitch_max_down_deg")) {
            err="pitch_min_down_deg cannot exceed pitch_max_down_deg."; return false;
        }
        if (d("mpc_pitch_cmd_min_down_deg") > d("mpc_pitch_cmd_max_down_deg")) {
            err="MPC pitch min-down cannot exceed max-down."; return false;
        }
        if (d("nav_mpc_pitch_min_deg") > d("nav_mpc_pitch_max_deg")) {
            err="NAV pitch min cannot exceed NAV pitch max."; return false;
        }
        if (d("pre_align_mpc_pitch_min_deg") > d("pre_align_mpc_pitch_max_deg")) {
            err="PRE_ALIGN pitch min cannot exceed max."; return false;
        }
        if (!(d("min_ground_speed_mps") <= d("default_ground_speed_mps") &&
              d("default_ground_speed_mps") <= d("max_ground_speed_mps"))) {
            err="Ground-speed values must satisfy min <= default <= max."; return false;
        }
        if (d("thr_min_pwm") >= d("thr_max_pwm")) {
            err="thr_min_pwm must be lower than thr_max_pwm."; return false;
        }
        if (d("mpc_terminal_lookahead_s") < d("mpc_N")*d("mpc_dt")*0.2) {
            err="DIVE terminal lookahead is unusually shorter than the DIVE MPC horizon."; return false;
        }
        if (d("pregain_mpc_terminal_lookahead_s") < d("pregain_mpc_N")*d("pregain_mpc_dt")*0.2) {
            err="PRE-GAIN terminal lookahead is unusually shorter than the PRE-GAIN MPC horizon."; return false;
        }
        return true;
    }

    std::string fullRosParameter(const QString& name) const {
        return "/"+controller_name_+"/"+name.toStdString();
    }
    std::vector<std::pair<QString,QString>> compatibilityAliases() const {
        // {backend alias, canonical GUI parameter}.  Mirroring these prevents a
        // stale alias left on the ROS parameter server from overriding the GUI.
        return {
            {"use_dive_time_limit", "enable_dive_time_limit"},
            {"use_guided_before_dive", "use_guided_nav_before_trigger"},
            {"use_fbwa_mpc_nav_before_trigger", "use_fbwa_mpc_nav"},
            {"use_fbwa_mpc_pregain", "use_fbwa_mpc_prealign"}
        };
    }
    void writeValuesToRosParameterServer() {
        for (const auto& p: params_) {
            const std::string key=fullRosParameter(p.name); const QVariant cur=editorValue(p.editor);
            if (p.type==ParamDef::Double) ros::param::set(key,cur.toDouble());
            else if (p.type==ParamDef::Int) ros::param::set(key,cur.toInt());
            else if (p.type==ParamDef::Bool) ros::param::set(key,cur.toBool());
            else ros::param::set(key,cur.toString().toStdString());
        }
        for (const auto& alias: compatibilityAliases()) {
            ros::param::set(fullRosParameter(alias.first),value(alias.second).toBool());
        }
    }
    QString launchValue(const ParamDef& p) const {
        const QVariant cur=editorValue(p.editor);
        if (p.type==ParamDef::Bool) return cur.toBool()?"true":"false";
        if (p.type==ParamDef::Int) return QString::number(cur.toInt());
        if (p.type==ParamDef::Double) return QString::number(cur.toDouble(),'g',15);
        return cur.toString().trimmed();
    }

    // ---------- ROS / process ----------
    void setupRos() {
        state_sub_=nh_.subscribe("/mavros/state",10,&KamikazeVectorGui::stateCb,this);
        gps_sub_=nh_.subscribe("/mavros/global_position/global",10,&KamikazeVectorGui::gpsCb,this);
        alt_sub_=nh_.subscribe("/mavros/global_position/rel_alt",10,&KamikazeVectorGui::altCb,this);
        heading_sub_=nh_.subscribe("/mavros/global_position/compass_hdg",10,&KamikazeVectorGui::headingCb,this);
        velocity_sub_=nh_.subscribe("/mavros/local_position/velocity_local",20,&KamikazeVectorGui::velocityCb,this);
        abort_pub_=nh_.advertise<std_msgs::Empty>("/dive/abort",1);
        auto_pub_=nh_.advertise<std_msgs::Empty>("/mission/auto",1,true);
        offset_pub_=nh_.advertise<std_msgs::Float64MultiArray>("/dive/target_offset_ne",1,true);
        rc_override_pub_=nh_.advertise<mavros_msgs::OverrideRCIn>("/mavros/rc/override",1);
        set_mode_client_=nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    }

    void setupControllerProcess() {
        controller_process_=new QProcess(this);
        controller_process_->setProcessChannelMode(QProcess::MergedChannels);
        connect(controller_process_,&QProcess::readyReadStandardOutput,this,[this]{
            QString output=cleanAnsi(QString::fromLocal8Bit(controller_process_->readAllStandardOutput()));
            const QStringList lines=output.split('\n',QString::SkipEmptyParts);
            for (const QString& line: lines) {
                parseControllerLine(line);
                log_view_->appendPlainText(QDateTime::currentDateTime().toString("hh:mm:ss.zzz")+"  [CONTROLLER] "+line);
            }
        });
        connect(controller_process_,QOverload<int,QProcess::ExitStatus>::of(&QProcess::finished),this,
                [this](int code,QProcess::ExitStatus status){
            appendLocalLog(QString("Controller finished code=%1 status=%2").arg(code).arg(status==QProcess::NormalExit?"Normal":"Crash"));
            stop_requested_=false; if (phase_!="DONE / AUTO") phase_="NODE STOPPED"; updatePhase();
        });
        connect(controller_process_,&QProcess::errorOccurred,this,[this](QProcess::ProcessError e){
            appendLocalLog(QString("Controller process error=%1").arg(int(e))); top_status_->setText("NODE PROCESS ERROR");
        });
    }

    void parseControllerLine(const QString& line) {
        if (line.contains("[PREGain NAV]") || line.contains("[PREGain-MPC]") ||
            line.contains("CONTINUOUS PRE-GAIN")) phase_="PRE-GAIN / NAV";
        if (line.contains("PRE ALIGN START") || line.contains("[ALIGN FBWA-MPC]")) phase_="PRE_ALIGN";
        if (line.contains("=== DIVE START") || line.contains("[DIVE-V2]")) phase_="DIVE / VECTOR MPC";
        if (line.contains("=== DIVE END") || line.contains("RECOVER")) phase_="RECOVER";
        if (line.contains("Switched ->") && line.contains("DONE")) phase_="DONE / AUTO";
        if (line.contains("SENSOR") && line.contains("STALE")) top_status_->setText("SENSOR GUARD WARNING");
        updatePhase();
    }

    void startNode() {
        if (controller_process_->state()!=QProcess::NotRunning) {
            QMessageBox::information(this,"START NODE","Dive node is already running."); return;
        }
        if (QWidget* focused=QApplication::focusWidget()) {
            for (const auto& p: params_) if (p.editor==focused && !confirmEditorChange(focused)) return;
        }
        QString err; if (!validateParameters(err)) { QMessageBox::critical(this,"Unsafe / Invalid Parameters",err); return; }
        if (!essentialDataReady()) {
            QMessageBox::critical(this,"Cannot Start Safely",
                "Start blocked because FCU/GPS/relative altitude are missing or stale.\n\n"+connectionSummary());
            return;
        }
        const auto ans=QMessageBox::question(this,"Confirm START DIVE NODE",
            connectionSummary()+"\n\nTarget: "+effectiveTargetText()+"\n\nStart GPS Vector MPC node?",
            QMessageBox::Yes|QMessageBox::No,QMessageBox::No);
        if (ans!=QMessageBox::Yes) return;

        writeValuesToRosParameterServer();
        QStringList args;
        args << QString::fromStdString(controller_package_)
             << QString::fromStdString(controller_executable_)
             << QString("__name:=%1").arg(QString::fromStdString(controller_name_));
        QString cmd="rosrun "+QString::fromStdString(controller_package_)+" "+QString::fromStdString(controller_executable_);
        for (auto& p: params_) {
            const QString a="_"+p.name+":="+launchValue(p); args<<a; cmd+=" \\\n  "+a; confirmed_values_[p.editor]=editorValue(p.editor);
        }
        for (const auto& alias: compatibilityAliases()) {
            const QString a="_"+alias.first+":="+(value(alias.second).toBool()?"true":"false");
            args<<a;
            cmd+=" \\\n  "+a;
        }
        stop_requested_=false; phase_="STARTING"; top_status_->setText("STARTING NODE...");
        appendLocalLog("Starting controller:\n"+cmd);
        controller_process_->start("rosrun",args);
        if (!controller_process_->waitForStarted(3000)) {
            top_status_->setText("NODE START FAILED");
            QMessageBox::critical(this,"START NODE Failed","Could not start advanced_dive__mpc_vector. Check CMake target and sourced workspace.");
            return;
        }
        top_status_->setText("NODE RUNNING"); phase_="PRE-GAIN / NAV"; updatePhase();
    }

    void terminateControllerProcess() {
        if (controller_process_->state()==QProcess::NotRunning) return;
        stop_requested_=true; controller_process_->terminate();
        if (!controller_process_->waitForFinished(1800)) {
            controller_process_->kill(); controller_process_->waitForFinished(1000);
        }
    }
    void abortDive() {
        if (QMessageBox::question(this,"ABORT DIVE","Send /dive/abort? The backend should enter RECOVER.",
                                  QMessageBox::Yes|QMessageBox::No,QMessageBox::No)!=QMessageBox::Yes) return;
        std_msgs::Empty e; for(int i=0;i<3;++i){abort_pub_.publish(e); ros::spinOnce();}
        phase_="RECOVER"; appendLocalLog("Published /dive/abort x3."); updatePhase();
    }
    void stopNode() {
        std_msgs::Empty e; abort_pub_.publish(e); releaseRcOverride(); terminateControllerProcess();
        top_status_->setText("NODE STOPPED"); phase_="NODE STOPPED"; updatePhase();
        appendLocalLog("STOP NODE: abort sent, RC released, process stopped.");
    }
    void releaseRcOverride() {
        mavros_msgs::OverrideRCIn m;
        for (std::size_t i=0;i<m.channels.size();++i) m.channels[i]=mavros_msgs::OverrideRCIn::CHAN_RELEASE;
        for(int k=0;k<3;++k){rc_override_pub_.publish(m); ros::spinOnce();}
        appendLocalLog("All RC override channels released.");
    }
    bool callSetMode(const QString& mode) {
        if (!set_mode_client_.exists()) { appendLocalLog("SetMode service unavailable."); return false; }
        mavros_msgs::SetMode s; s.request.custom_mode=mode.toStdString();
        const bool ok=set_mode_client_.call(s)&&s.response.mode_sent;
        appendLocalLog(QString("SetMode('%1') => %2").arg(mode,ok?"true":"false")); return ok;
    }
    void emergencyAutoStop() {
        appendLocalLog("EMERGENCY AUTO + STOP activated.");
        std_msgs::Empty e; for(int i=0;i<3;++i){abort_pub_.publish(e); auto_pub_.publish(e); ros::spinOnce();}
        terminateControllerProcess(); releaseRcOverride();
        QString auto_mode=value("auto_mode").toString().trimmed(); if(auto_mode.isEmpty()) auto_mode="AUTO";
        bool ok=false; for(int i=0;i<3 && !ok;++i){ok=callSetMode(auto_mode); if(!ok && auto_mode!="AUTO") ok=callSetMode("AUTO"); ros::Duration(0.12).sleep();}
        top_status_->setText(ok?"EMERGENCY: AUTO REQUESTED":"EMERGENCY: AUTO FAILED");
        phase_=ok?"DONE / AUTO":"EMERGENCY / MODE FAILED"; updatePhase();
    }

    // ---------- Live calculations ----------
    bool stampFresh(const ros::Time& s,double age) const { return !s.isZero() && (ros::Time::now()-s).toSec()<age; }
    QString ageText(const ros::Time& s) const { return s.isZero()?"NO DATA":QString("%1 s").arg((ros::Time::now()-s).toSec(),0,'f',2); }
    bool essentialDataReady() const {
        return stampFresh(state_stamp_,kFreshStateS) && state_.connected && gps_valid_ && stampFresh(gps_stamp_,kFreshDataS) && stampFresh(alt_stamp_,kFreshDataS);
    }
    QString connectionSummary() const {
        return QString("FCU: %1\nGPS: %2\nRel Alt: %3\nVelocity: %4")
            .arg(stampFresh(state_stamp_,kFreshStateS)&&state_.connected?"CONNECTED":"NO LINK")
            .arg(gps_valid_&&stampFresh(gps_stamp_,kFreshDataS)?"LIVE":"NO / STALE")
            .arg(stampFresh(alt_stamp_,kFreshDataS)?"LIVE":"NO / STALE")
            .arg(velocity_valid_&&stampFresh(velocity_stamp_,kFreshDataS)?"LIVE":"FALLBACK MAY BE USED");
    }
    void effectiveTarget(double& lat,double& lon) const {
        offsetLatLonMeters(value("target_lat").toDouble(),value("target_lon").toDouble(),
                           value("target_offset_north_m").toDouble(),value("target_offset_east_m").toDouble(),lat,lon);
    }
    QString effectiveTargetText() const {
        double lat=0,lon=0; effectiveTarget(lat,lon); return QString("%1, %2").arg(lat,0,'f',7).arg(lon,0,'f',7);
    }
    void computeGuidance(double& dist,double& brg,double& track,double& err,double& los_rate,double& miss,double& tc,
                         double& n,double& e,double& vn,double& ve,double& vu) const {
        double tlat=0,tlon=0; effectiveTarget(tlat,tlon);
        dist=haversineM(gps_.latitude,gps_.longitude,tlat,tlon);
        brg=bearingDeg(gps_.latitude,gps_.longitude,tlat,tlon);
        deltaNorthEast(gps_.latitude,gps_.longitude,tlat,tlon,n,e);

        if (velocity_valid_ && stampFresh(velocity_stamp_,kFreshDataS)) {
            // MAVROS velocity_local is ENU: x=East, y=North, z=Up.
            ve=velocity_.twist.linear.x; vn=velocity_.twist.linear.y; vu=velocity_.twist.linear.z;
        } else {
            const double gs=value("default_ground_speed_mps").toDouble();
            const double psi=deg2rad(heading_valid_?heading_deg_:brg);
            vn=gs*std::cos(psi); ve=gs*std::sin(psi); vu=0.0;
        }
        const double vh=std::hypot(vn,ve);
        track=vh>=value("min_track_speed_mps").toDouble()?wrap360(rad2deg(std::atan2(ve,vn))):(heading_valid_?heading_deg_:brg);
        err=wrap180(brg-track);
        const double r2=n*n+e*e;
        los_rate=r2>4.0?rad2deg((e*vn-n*ve)/r2):0.0;
        const double v2=vn*vn+ve*ve;
        tc=0.0;
        const bool pregain_phase = phase_.contains("PRE-GAIN") || phase_.contains("PRE_ALIGN") ||
                                   phase_.contains("STARTING") || phase_.contains("STOPPED");
        const double lookahead = value(pregain_phase ? "pregain_mpc_terminal_lookahead_s"
                                                     : "mpc_terminal_lookahead_s").toDouble();
        if (v2>1.0) tc=std::max(0.0,std::min(lookahead,(n*vn+e*ve)/v2));
        miss=std::hypot(n-vn*tc,e-ve*tc);
    }

    void updateUi() {
        const bool fcu=stampFresh(state_stamp_,kFreshStateS)&&state_.connected;
        const bool gpslive=gps_valid_&&stampFresh(gps_stamp_,kFreshDataS);
        const bool altlive=stampFresh(alt_stamp_,kFreshDataS);
        const bool vellive=velocity_valid_&&stampFresh(velocity_stamp_,kFreshDataS);
        setStatusLine(fcu_status_,"FCU",fcu,fcu?"CONNECTED":"NO LINK");
        setStatusLine(gps_status_,"GPS",gpslive,gpslive?"LIVE age "+ageText(gps_stamp_):"NO / STALE");
        setStatusLine(alt_status_,"Rel Alt",altlive,altlive?"LIVE age "+ageText(alt_stamp_):"NO / STALE");
        setStatusLine(vel_status_,"Velocity",vellive,vellive?"VEL_LOCAL LIVE":"FALLBACK",!vellive&&gpslive);
        const bool running=controller_process_&&controller_process_->state()!=QProcess::NotRunning;
        setStatusLine(controller_status_,"Controller",running,running?"RUNNING":"STOPPED");
        armed_status_->setText(state_.armed?"YES":"NO");
        armed_status_->setStyleSheet(state_.armed?"color:#38d996;font-weight:700;":"color:#ef5b67;font-weight:700;");
        mode_status_->setText(state_.mode.empty()?"?":QString::fromStdString(state_.mode));

        current_gps_->setText(gpslive?QString("%1, %2").arg(gps_.latitude,0,'f',7).arg(gps_.longitude,0,'f',7):"--");
        target_gps_->setText(effectiveTargetText());
        rel_alt_->setText(altlive?QString("%1 m").arg(rel_alt_m_,0,'f',1):"--");
        heading_->setText(heading_valid_&&stampFresh(heading_stamp_,kFreshDataS)?QString("%1°").arg(heading_deg_,0,'f',1):"--");

        if (gpslive) {
            double dist,brg,trk,err,los,miss,tc,n,e,vn,ve,vu;
            computeGuidance(dist,brg,trk,err,los,miss,tc,n,e,vn,ve,vu);
            ground_speed_->setText(QString("%1 m/s").arg(std::hypot(vn,ve),0,'f',1));
            velocity_neu_->setText(QString("N %1 | E %2 | U %3").arg(vn,0,'f',1).arg(ve,0,'f',1).arg(vu,0,'f',1));
            track_->setText(QString("%1°").arg(trk,0,'f',1));
            target_bearing_->setText(QString("%1°").arg(brg,0,'f',1));
            vector_error_->setText(QString("%1°").arg(err,0,'f',1));
            distance_->setText(QString("%1 m").arg(dist,0,'f',1));
            los_rate_->setText(QString("%1 °/s").arg(los,0,'f',2));
            projected_miss_->setText(QString("%1 m").arg(miss,0,'f',1));
            tca_->setText(QString("%1 s").arg(tc,0,'f',1));
            vector_ne_->setText(QString("N %1 | E %2 m").arg(n,0,'f',1).arg(e,0,'f',1));
            projected_miss_->setStyleSheet(miss<5.0?"color:#38d996;font-weight:800;":(miss<15.0?"color:#f6c344;font-weight:800;":"color:#ef5b67;font-weight:800;"));
        } else {
            ground_speed_->setText("--"); velocity_neu_->setText("--"); track_->setText("--"); target_bearing_->setText("--");
            vector_error_->setText("--"); distance_->setText("--"); los_rate_->setText("--"); projected_miss_->setText("--"); tca_->setText("--"); vector_ne_->setText("--");
        }
        updateCorrectionPreview();
        updatePhase();
    }

    void updatePhase() {
        QString text="PHASE: "+phase_;
        QString obj="phaseWaiting";
        if (phase_.contains("DIVE")) obj="phaseDive";
        else if (phase_.contains("RECOVER")) obj="phaseRecover";
        else if (phase_.contains("PRE-GAIN") || phase_.contains("PRE_ALIGN")) obj="phaseFbwa";
        else if (phase_.contains("AUTO") || phase_.contains("DONE")) obj="phaseDone";
        if (phase_banner_->text()!=text || phase_banner_->objectName()!=obj) {
            phase_banner_->setText(text); phase_banner_->setObjectName(obj);
            phase_banner_->style()->unpolish(phase_banner_); phase_banner_->style()->polish(phase_banner_);
        }
    }

    void updateCorrectionPreview() {
        if (!correction_preview_) return;
        double lat=0,lon=0; effectiveTarget(lat,lon);
        const double n=value("target_offset_north_m").toDouble();
        const double e=value("target_offset_east_m").toDouble();
        correction_preview_->setText(QString("Heading: %1 | Offset N %2 m / E %3 m | Effective target: %4, %5")
            .arg(heading_valid_?QString::number(heading_deg_,'f',1)+"°":"--")
            .arg(n,0,'f',2).arg(e,0,'f',2).arg(lat,0,'f',7).arg(lon,0,'f',7));
    }
    void setParamDouble(const QString& name,double v) {
        ParamDef* p=findParam(name); if (!p) return;
        setEditorValue(p->editor,v); confirmed_values_[p->editor]=editorValue(p->editor);
    }
    void publishTargetOffset(double n,double e) {
        std_msgs::Float64MultiArray m; m.data.resize(2); m.data[0]=n; m.data[1]=e; offset_pub_.publish(m);
    }
    void setTargetOffsetNE(double n,double e,const QString& name) {
        setParamDouble("target_offset_north_m",n); setParamDouble("target_offset_east_m",e); publishTargetOffset(n,e);
        appendLocalLog(QString("Target correction %1: N=%2 E=%3 m").arg(name).arg(n,0,'f',2).arg(e,0,'f',2)); updateCorrectionPreview();
    }
    void applyTargetCorrectionDirection(double forward_unit,double right_unit,const QString& name) {
        const double amount=correction_m_?correction_m_->value():0.0;
        const double norm=std::hypot(forward_unit,right_unit);
        if (norm<1e-9 || amount<1e-9) { setTargetOffsetNE(0,0,"ZERO"); return; }
        if (!heading_valid_ || !stampFresh(heading_stamp_,2.0)) {
            QMessageBox::warning(this,"Heading unavailable","Live compass heading is missing/stale. Aircraft-frame correction was blocked."); return;
        }
        const double f=amount*forward_unit/norm;
        const double r=amount*right_unit/norm;
        const double psi=deg2rad(heading_deg_);
        const double n=f*std::cos(psi)-r*std::sin(psi);
        const double e=f*std::sin(psi)+r*std::cos(psi);
        setTargetOffsetNE(n,e,QString("%1 @ %2°").arg(name).arg(heading_deg_,0,'f',1));
    }

    // ---------- callbacks ----------
    void stateCb(const mavros_msgs::State::ConstPtr& m) { state_=*m; state_stamp_=ros::Time::now(); }
    void gpsCb(const sensor_msgs::NavSatFix::ConstPtr& m) {
        gps_=*m; gps_valid_=m->status.status>=0&&std::isfinite(m->latitude)&&std::isfinite(m->longitude); gps_stamp_=ros::Time::now();
    }
    void altCb(const std_msgs::Float64::ConstPtr& m) { rel_alt_m_=m->data; alt_stamp_=ros::Time::now(); }
    void headingCb(const std_msgs::Float64::ConstPtr& m) {
        if(!std::isfinite(m->data)) return;
        heading_deg_=wrap360(m->data);
        heading_valid_=true;
        heading_stamp_=ros::Time::now();
    }
    void velocityCb(const geometry_msgs::TwistStamped::ConstPtr& m) {
        if(!std::isfinite(m->twist.linear.x)||!std::isfinite(m->twist.linear.y)||!std::isfinite(m->twist.linear.z)) return;
        velocity_=*m; velocity_valid_=true; velocity_stamp_=ros::Time::now();
    }

    void appendLocalLog(const QString& text) {
        if (!log_view_) return;
        log_view_->appendPlainText(QDateTime::currentDateTime().toString("hh:mm:ss.zzz")+"  [GUI] "+text);
    }

    void applyTheme() {
        setStyleSheet(R"(
            QWidget { background:#10151d; color:#d7e1ec; font-family:"DejaVu Sans"; font-size:12px; }
            QMainWindow { background:#0b1017; }
            QLabel#title { font-size:22px; font-weight:800; color:#e9f1f8; letter-spacing:1px; }
            QLabel#clock, QLabel#backendLabel { color:#8fa6bb; font-weight:600; }
            QFrame#controlBar { background:#182231; border:1px solid #2e4054; border-radius:7px; }
            QPushButton { border:1px solid #3a4e64; border-radius:5px; padding:7px 10px; background:#243246; font-weight:700; }
            QPushButton:hover { background:#30435d; }
            QPushButton#startButton { background:#14865f; border-color:#27ba88; color:white; }
            QPushButton#stopButton { background:#825b1e; border-color:#d39a3b; color:white; }
            QPushButton#abortButton { background:#6c3d1d; border-color:#d7823d; color:white; }
            QPushButton#emergencyButton { background:#a3222e; border-color:#ef5b67; color:white; }
            QPushButton#emergencyButton:hover { background:#c42e3d; }
            QPushButton#resetButton { background:#5c466f; border-color:#9a75bd; color:white; }
            QPushButton#zeroButton { background:#293342; color:#d7e1ec; }
            QLabel#topStatus { color:#8fc5f4; font-weight:800; }
            QLabel#phaseWaiting, QLabel#phaseFbwa, QLabel#phaseDive, QLabel#phaseRecover, QLabel#phaseDone {
                padding:5px; border-radius:5px; font-size:13px; font-weight:800;
            }
            QLabel#phaseWaiting { background:#293342; color:#b8c7d6; }
            QLabel#phaseFbwa { background:#173c60; color:#75c8ff; }
            QLabel#phaseDive { background:#6f1d2a; color:#ff9ca7; }
            QLabel#phaseRecover { background:#6a4a16; color:#ffd36e; }
            QLabel#phaseDone { background:#174e3b; color:#6ee7b7; }
            QGroupBox { border:1px solid #2b3b4d; border-radius:6px; margin-top:12px; padding-top:10px; font-weight:800; color:#8fc5f4; }
            QGroupBox::title { subcontrol-origin:margin; left:10px; padding:0 5px; }
            QLabel#valueLabel { color:#f2f6fb; font-weight:800; font-size:13px; }
            QLabel#metricName { color:#9cb2c7; font-size:12px; font-weight:600; }
            QLabel#defaultValue { color:#8296aa; font-size:10px; }
            QLabel#correctionPreview { color:#b9cfdf; background:#0d141d; border:1px solid #35485e; border-radius:4px; padding:6px; }
            QLabel#pregainScope { color:#8ed1ff; background:#132b40; border:1px solid #2b6088; border-radius:4px; padding:7px; font-weight:700; }
            QLabel#diveScope { color:#ffb0b9; background:#3b1c26; border:1px solid #78404c; border-radius:4px; padding:7px; font-weight:700; }
            QTabWidget::pane { border:1px solid #2b3b4d; }
            QTabBar::tab { background:#172130; min-width:96px; padding:8px 7px; border:1px solid #2b3b4d; font-size:10px; font-weight:700; }
            QTabBar::tab:selected { background:#28415e; color:#9dd4ff; }
            QDoubleSpinBox, QSpinBox, QLineEdit { background:#0d141d; border:1px solid #35485e; border-radius:4px; padding:3px 7px; min-height:22px; max-height:28px; font-size:12px; }
            QDoubleSpinBox:focus, QSpinBox:focus, QLineEdit:focus { border:1px solid #75c8ff; }
            QPlainTextEdit { background:#080d12; border:1px solid #2b3b4d; color:#b9cfdf; font-family:"DejaVu Sans Mono"; font-size:11px; }
            QScrollArea { border:none; }
        )");
    }
};

int main(int argc,char** argv) {
    ros::init(argc,argv,"advanced_dive_mpc_vector_gui",ros::init_options::NoSigintHandler);
    QApplication app(argc,argv);
    KamikazeVectorGui w;
    w.show();
    return app.exec();
}
