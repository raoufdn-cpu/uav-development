// mc_gui.cpp
// Qt5 + ROS1/MAVROS GUI for the runtime-configurable ArduPlane KARTAL mode.
//
// This GUI does NOT start the old ROS controller and does NOT use RC override.
// It communicates directly with ArduPilot through MAVROS:
//   - /mavros/param/get
//   - /mavros/param/set
//   - /mavros/set_mode
//   - /mavros/cmd/arming
//
// Main flow inside ArduPilot:
//   KARTAL NAV -> optional PRE_ALIGN -> DIVE -> RECOVER -> AUTO
//
// The file can replace the previous mc_gui.cpp without changing the target name.

#include <ros/ros.h>

#include <sensor_msgs/NavSatFix.h>
#include <std_msgs/Float64.h>

#include <mavros_msgs/State.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/ParamGet.h>
#include <mavros_msgs/ParamSet.h>
#include <mavros_msgs/ParamValue.h>
#include <mavros_msgs/StatusText.h>

#include <QApplication>
#include <QMainWindow>
#include <QWidget>
#include <QScrollArea>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGroupBox>
#include <QFrame>
#include <QDialog>
#include <QDialogButtonBox>
#include <QLabel>
#include <QLineEdit>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QCheckBox>
#include <QPushButton>
#include <QTextEdit>
#include <QTimer>
#include <QDateTime>
#include <QMessageBox>
#include <QScrollBar>
#include <QFile>
#include <QDir>
#include <QStandardPaths>
#include <QWheelEvent>
#include <QCoreApplication>
#include <QThread>
#include <QSizePolicy>
#include <QMap>
#include <QSet>
#include <QQueue>
#include <QVector>
#include <QProgressBar>
#include <QSignalBlocker>

#include <cmath>
#include <algorithm>
#include <cstdint>
#include <limits>

// ============================================================================
// Parameter model
// ============================================================================

enum class ParamType {
    BOOL_INT,   // AP_Int8 used as bool
    INT_VALUE,  // AP_Int8/AP_Int16/AP_Int32
    REAL_VALUE, // AP_Float
    COORD_E7    // GUI degrees <-> ArduPilot integer degrees*1e7
};

struct ParamSpec {
    QString apName;
    QString label;
    QString group;
    ParamType type;
    double defaultValue;
    double minValue;
    double maxValue;
    double step;
    QString note;
    bool safetyCritical;
};

class NoWheelDoubleSpinBox : public QDoubleSpinBox {
public:
    explicit NoWheelDoubleSpinBox(QWidget *parent = nullptr) : QDoubleSpinBox(parent) {
        setKeyboardTracking(false);
        setFocusPolicy(Qt::StrongFocus);
    }
protected:
    void wheelEvent(QWheelEvent *event) override { event->ignore(); }
};

class NoWheelSpinBox : public QSpinBox {
public:
    explicit NoWheelSpinBox(QWidget *parent = nullptr) : QSpinBox(parent) {
        setKeyboardTracking(false);
        setFocusPolicy(Qt::StrongFocus);
    }
protected:
    void wheelEvent(QWheelEvent *event) override { event->ignore(); }
};

// ============================================================================
// GUI
// ============================================================================

class KartalModeGui : public QMainWindow {
public:
    explicit KartalModeGui(QWidget *parent = nullptr)
        : QMainWindow(parent), nh_() {

        setWindowTitle("ArduPlane KARTAL Mode Control - Runtime Parameters - Qt5/MAVROS");
        resize(1540, 980);
        setMinimumSize(1050, 650);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);

        QWidget *central = new QWidget(this);
        QVBoxLayout *root = new QVBoxLayout(central);
        root->setContentsMargins(8, 8, 8, 8);
        root->setSpacing(6);

        createConnectionPanel(root);
        createStatusPanel(root);
        createControlPanel(root);
        createParameterPanel(root);
        createLogPanel(root);

        setCentralWidget(central);

        addParameterSpecs();
        buildParameterWidgets();
        setupRosIo();
        setupTimers();
        updateDistanceLabel();
        updateDirtyLabel();

        appendLog("واجهة مود KARTAL جاهزة.");
        appendLog("التحكم مباشر داخل ArduPilot عبر MAVROS ParamGet/ParamSet؛ لا يتم تشغيل نود التحكم القديم.");
        appendLog("بعد اتصال MAVROS ستقرأ الواجهة جميع باراميترات KRTL_* تلقائياً.");
        appendLog("زر Smooth + Precise يغير توجيه المود فقط ولا يغير إحداثيات الهدف أو قيم الأمان.");
    }

private:
    // ========================================================================
    // UI creation
    // ========================================================================

    void createConnectionPanel(QVBoxLayout *root) {
        QGroupBox *box = new QGroupBox("MAVROS Connection / اتصال MAVROS");
        QHBoxLayout *h = new QHBoxLayout(box);
        box->setMaximumHeight(62);
        h->setContentsMargins(8, 5, 8, 5);
        h->setSpacing(8);

        h->addWidget(new QLabel("Namespace:"));
        mavrosNsEdit_ = new QLineEdit("/mavros");
        mavrosNsEdit_->setMaximumWidth(180);
        reconnectBtn_ = new QPushButton("Reconnect");
        readAllBtn_ = new QPushButton("READ ALL / قراءة الكل");
        applyChangedBtn_ = new QPushButton("APPLY CHANGED / إرسال المعدل");
        applyAllBtn_ = new QPushButton("APPLY ALL / إرسال الكل");
        saveYamlBtn_ = new QPushButton("Save Snapshot");
        autoReadCheck_ = new QCheckBox("Auto read on connect");
        autoReadCheck_->setChecked(true);

        readAllBtn_->setStyleSheet("font-weight:bold; background:#e8f1ff;");
        applyChangedBtn_->setStyleSheet("font-weight:bold; background:#e6f8e6;");
        applyAllBtn_->setStyleSheet("font-weight:bold; background:#fff1c9;");

        h->addWidget(mavrosNsEdit_);
        h->addWidget(reconnectBtn_);
        h->addSpacing(10);
        h->addWidget(readAllBtn_);
        h->addWidget(applyChangedBtn_);
        h->addWidget(applyAllBtn_);
        h->addWidget(saveYamlBtn_);
        h->addWidget(autoReadCheck_);
        h->addStretch();

        root->addWidget(box);

        connect(reconnectBtn_, &QPushButton::clicked, this, [this]() { setupRosIo(); });
        connect(readAllBtn_, &QPushButton::clicked, this, [this]() { readAllParameters(); });
        connect(applyChangedBtn_, &QPushButton::clicked, this, [this]() { applyChangedParameters(); });
        connect(applyAllBtn_, &QPushButton::clicked, this, [this]() { applyAllParameters(); });
        connect(saveYamlBtn_, &QPushButton::clicked, this, [this]() { saveSnapshotYaml(); });
    }

    void createStatusPanel(QVBoxLayout *root) {
        QGroupBox *box = new QGroupBox("Live Vehicle Status / حالة الطائرة");
        QGridLayout *g = new QGridLayout(box);
        box->setMaximumHeight(84);
        g->setContentsMargins(8, 5, 8, 5);
        g->setHorizontalSpacing(14);
        g->setVerticalSpacing(3);

        connLbl_ = new QLabel("connected: ?");
        modeLbl_ = new QLabel("mode: ?");
        armedLbl_ = new QLabel("armed: ?");
        gpsLbl_ = new QLabel("gps: n/a");
        altLbl_ = new QLabel("rel_alt: n/a");
        headingLbl_ = new QLabel("heading: n/a");
        distLbl_ = new QLabel("distance: n/a");
        dirtyLbl_ = new QLabel("changed: 0");

        connLbl_->setMinimumWidth(125);
        modeLbl_->setMinimumWidth(140);
        armedLbl_->setMinimumWidth(110);
        gpsLbl_->setMinimumWidth(245);
        altLbl_->setMinimumWidth(125);
        headingLbl_->setMinimumWidth(125);
        distLbl_->setMinimumWidth(150);
        dirtyLbl_->setMinimumWidth(110);

        g->addWidget(connLbl_, 0, 0);
        g->addWidget(modeLbl_, 0, 1);
        g->addWidget(armedLbl_, 0, 2);
        g->addWidget(altLbl_, 0, 3);
        g->addWidget(headingLbl_, 0, 4);
        g->addWidget(distLbl_, 0, 5);
        g->addWidget(dirtyLbl_, 0, 6);
        g->addWidget(gpsLbl_, 1, 0, 1, 4);

        operationLbl_ = new QLabel("operation: idle");
        operationProgress_ = new QProgressBar;
        operationProgress_->setRange(0, 1);
        operationProgress_->setValue(0);
        operationProgress_->setMaximumHeight(18);
        operationProgress_->setTextVisible(true);
        g->addWidget(operationLbl_, 1, 4);
        g->addWidget(operationProgress_, 1, 5, 1, 2);

        root->addWidget(box);
    }

    void createControlPanel(QVBoxLayout *root) {
        QGroupBox *box = new QGroupBox("KARTAL Mode Control / التحكم بالمود");
        QVBoxLayout *v = new QVBoxLayout(box);
        box->setMaximumHeight(118);
        v->setContentsMargins(8, 5, 8, 5);
        v->setSpacing(4);

        QHBoxLayout *row1 = new QHBoxLayout;
        enterKartalBtn_ = new QPushButton("APPLY + ENTER KARTAL");
        targetBtn_ = new QPushButton("SET TARGET NOW");
        restartNavBtn_ = new QPushButton("RESTART KARTAL NAV");
        recoverBtn_ = new QPushButton("CONTROLLED RECOVER");
        emergencyFbwaBtn_ = new QPushButton("EMERGENCY FBWA");
        autoBtn_ = new QPushButton("AUTO");

        enterKartalBtn_->setStyleSheet("font-weight:bold; background:#dff5df; min-height:30px;");
        targetBtn_->setStyleSheet("font-weight:bold; background:#dcecff; min-height:30px;");
        restartNavBtn_->setStyleSheet("font-weight:bold; background:#eee6ff; min-height:30px;");
        recoverBtn_->setStyleSheet("font-weight:bold; background:#fff0bf; min-height:30px;");
        emergencyFbwaBtn_->setStyleSheet("font-weight:bold; background:#ffd2d2; min-height:30px;");
        autoBtn_->setStyleSheet("font-weight:bold; min-height:30px;");

        row1->addWidget(enterKartalBtn_);
        row1->addWidget(targetBtn_);
        row1->addWidget(restartNavBtn_);
        row1->addWidget(recoverBtn_);
        row1->addWidget(emergencyFbwaBtn_);
        row1->addWidget(autoBtn_);
        row1->addStretch();

        QHBoxLayout *row2 = new QHBoxLayout;
        fbwaBtn_ = new QPushButton("Set FBWA");
        rtlBtn_ = new QPushButton("Set RTL");
        armBtn_ = new QPushButton("ARM");
        disarmBtn_ = new QPushButton("DISARM");
        smoothPresetBtn_ = new QPushButton("LOAD SMOOTH + PRECISE PRESET");
        clearLogBtn_ = new QPushButton("Clear Log");
        showAllStatusCheck_ = new QCheckBox("Show all FCU status text");
        showAllStatusCheck_->setChecked(false);

        armBtn_->setStyleSheet("background:#e4ffe4;");
        disarmBtn_->setStyleSheet("background:#ffe4e4;");
        smoothPresetBtn_->setStyleSheet("font-weight:bold; background:#dff3ff;");

        row2->addWidget(fbwaBtn_);
        row2->addWidget(rtlBtn_);
        row2->addSpacing(10);
        row2->addWidget(armBtn_);
        row2->addWidget(disarmBtn_);
        row2->addSpacing(10);
        row2->addWidget(smoothPresetBtn_);
        row2->addWidget(clearLogBtn_);
        row2->addWidget(showAllStatusCheck_);
        row2->addStretch();

        v->addLayout(row1);
        v->addLayout(row2);
        root->addWidget(box);

        connect(enterKartalBtn_, &QPushButton::clicked, this, [this]() { applyAndEnterKartal(); });
        connect(targetBtn_, &QPushButton::clicked, this, [this]() { setTargetNow(); });
        connect(restartNavBtn_, &QPushButton::clicked, this, [this]() { sendKartalCommand(4, "Restart NAV"); });
        connect(recoverBtn_, &QPushButton::clicked, this, [this]() { sendKartalCommand(1, "Controlled RECOVER"); });
        connect(emergencyFbwaBtn_, &QPushButton::clicked, this, [this]() { emergencyFbwa(); });
        connect(autoBtn_, &QPushButton::clicked, this, [this]() { forceAuto(); });
        connect(fbwaBtn_, &QPushButton::clicked, this, [this]() { callSetMode("FBWA"); });
        connect(rtlBtn_, &QPushButton::clicked, this, [this]() { callSetMode("RTL"); });
        connect(armBtn_, &QPushButton::clicked, this, [this]() { callArm(true); });
        connect(disarmBtn_, &QPushButton::clicked, this, [this]() { callArm(false); });
        connect(smoothPresetBtn_, &QPushButton::clicked, this, [this]() { loadSmoothPrecisionPreset(); });
        connect(clearLogBtn_, &QPushButton::clicked, this, [this]() { log_->clear(); });
    }

    void createParameterPanel(QVBoxLayout *root) {
        QGroupBox *box = new QGroupBox("ArduPilot KRTL_* Parameters / باراميترات مود KARTAL");
        box->setStyleSheet("QGroupBox { font-weight:bold; font-size:13px; }");
        QVBoxLayout *v = new QVBoxLayout(box);
        v->setContentsMargins(8, 6, 8, 6);
        v->setSpacing(3);

        QLabel *hint = new QLabel(
            "الأصفر = قيمة تغيرت ولم تُرسل، الأخضر = أُرسلت بنجاح، الأحمر = فشل. "
            "الإحداثيات تُكتب كدرجات عشرية عادية، والواجهة تحولها تلقائياً إلى E7. "
            "قيم الأمان الأساسية تُثبَّت داخل المود عند بدء الغطس.");
        hint->setWordWrap(true);
        hint->setMaximumHeight(38);
        hint->setStyleSheet("color:#333; font-size:11px;");

        paramScroll_ = new QScrollArea;
        paramScroll_->setWidgetResizable(true);
        paramScroll_->setFrameShape(QFrame::StyledPanel);
        paramScroll_->setMinimumHeight(365);
        paramScroll_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);

        QWidget *inner = new QWidget;
        allParamsGrid_ = new QGridLayout(inner);
        allParamsGrid_->setContentsMargins(8, 8, 8, 8);
        allParamsGrid_->setHorizontalSpacing(8);
        allParamsGrid_->setVerticalSpacing(8);
        paramScroll_->setWidget(inner);

        v->addWidget(hint);
        v->addWidget(paramScroll_, 1);
        root->addWidget(box, 14);
    }

    void createLogPanel(QVBoxLayout *root) {
        QGroupBox *box = new QGroupBox("Runtime Log / MAVROS + ArduPilot StatusText");
        QVBoxLayout *v = new QVBoxLayout(box);
        v->setContentsMargins(8, 6, 8, 6);

        log_ = new QTextEdit;
        log_->setReadOnly(true);
        log_->setMinimumHeight(145);
        log_->setLineWrapMode(QTextEdit::NoWrap);
        log_->setStyleSheet("font-family: monospace; font-size:11px; background:#111; color:#e8e8e8;");
        v->addWidget(log_);
        root->addWidget(box, 4);
    }

    // ========================================================================
    // Parameter specification
    // ========================================================================

    void addSpec(const QString &name, const QString &label, const QString &group,
                 ParamType type, double def, double mn, double mx, double step,
                 const QString &note = QString(), bool safety = false) {
        ParamSpec p{name, label, group, type, def, mn, mx, step, note, safety};
        specIndex_.insert(name, specs_.size());
        specs_.push_back(p);
    }

    void addParameterSpecs() {
        specs_.clear();
        specIndex_.clear();

        const QString G1 = "01 - Mission / Target / Safety";
        addSpec("KRTL_LAT",       "Target latitude / خط العرض", G1, ParamType::COORD_E7, -35.3632647, -90.0, 90.0, 0.0000001, "decimal degrees -> E7");
        addSpec("KRTL_LON",       "Target longitude / خط الطول", G1, ParamType::COORD_E7, 149.1650723, -180.0, 180.0, 0.0000001, "decimal degrees -> E7");
        addSpec("KRTL_TRIG",      "Trigger distance / مسافة البدء", G1, ParamType::REAL_VALUE, 210.0, 20.0, 5000.0, 1.0, "m");
        addSpec("KRTL_ALT_MIN",   "Minimum start altitude / أقل ارتفاع", G1, ParamType::REAL_VALUE, 110.0, 0.0, 10000.0, 1.0, "m relative", true);
        addSpec("KRTL_FLOOR",     "Recovery floor / أرضية الغطس", G1, ParamType::REAL_VALUE, 35.0, 0.0, 10000.0, 1.0, "m relative", true);
        addSpec("KRTL_FLOOR_MRG", "Floor margin / هامش الأرضية", G1, ParamType::REAL_VALUE, 4.0, 0.0, 200.0, 0.5, "m", true);
        addSpec("KRTL_SKIP_PRE",  "Skip PRE_ALIGN / تجاوز المحاذاة", G1, ParamType::BOOL_INT, 0, 0, 1, 1, "0: PRE_ALIGN, 1: direct dive phase");
        addSpec("KRTL_PIT_CMD",   "Baseline dive pitch / بيتش الغطس", G1, ParamType::REAL_VALUE, -45.0, -89.0, 20.0, 0.5, "deg", true);
        addSpec("KRTL_THR",       "Dive throttle / ثروتل الغطس", G1, ParamType::REAL_VALUE, 0.90, 0.0, 1.0, 0.01, "0..1", true);
        addSpec("KRTL_TIME_EN",   "Enable dive time guard", G1, ParamType::BOOL_INT, 0, 0, 1, 1, "optional safety timer", true);
        addSpec("KRTL_TIME_MAX",  "Maximum dive time", G1, ParamType::REAL_VALUE, 12.0, 0.2, 120.0, 0.1, "s", true);
        addSpec("KRTL_REC_PIT",   "Recovery pitch / بيتش الاستعادة", G1, ParamType::REAL_VALUE, 22.0, -20.0, 60.0, 0.5, "deg", true);
        addSpec("KRTL_REC_THR",   "Recovery throttle / ثروتل الاستعادة", G1, ParamType::REAL_VALUE, 0.85, 0.0, 1.0, 0.01, "0..1", true);
        addSpec("KRTL_REC_TIME",  "Recovery duration / زمن الاستعادة", G1, ParamType::REAL_VALUE, 4.5, 0.0, 60.0, 0.1, "s", true);
        addSpec("KRTL_LIM_RLL",   "Global roll limit", G1, ParamType::REAL_VALUE, 45.0, 0.0, 89.0, 0.5, "deg", true);
        addSpec("KRTL_LIM_PUP",   "Global pitch-up limit", G1, ParamType::REAL_VALUE, 30.0, 0.0, 89.0, 0.5, "deg", true);
        addSpec("KRTL_LIM_PDN",   "Global pitch-down limit", G1, ParamType::REAL_VALUE, 60.0, 0.0, 89.0, 0.5, "deg", true);

        const QString G2 = "02 - NAV FBWA + MPC";
        addSpec("KRTL_NAV_MPC_EN",  "Enable NAV MPC", G2, ParamType::BOOL_INT, 0, 0, 1, 1, "0 = proven L1 lateral navigation (recommended)");
        addSpec("KRTL_NAV_THR",     "NAV throttle", G2, ParamType::REAL_VALUE, 0.66, 0.0, 1.0, 0.01);
        addSpec("KRTL_NAV_ALT_HLD", "NAV altitude hold", G2, ParamType::BOOL_INT, 1, 0, 1, 1);
        addSpec("KRTL_NAV_ALT_TGT", "NAV altitude target", G2, ParamType::REAL_VALUE, -1.0, -1.0, 10000.0, 1.0, "-1 locks current altitude");
        addSpec("KRTL_NAV_ALT_KP",  "Altitude-to-pitch gain", G2, ParamType::REAL_VALUE, 0.22, 0.0, 3.0, 0.01);
        addSpec("KRTL_NAV_PIT_REF", "Fixed NAV pitch reference", G2, ParamType::REAL_VALUE, 0.0, -30.0, 30.0, 0.5, "deg");
        addSpec("KRTL_NAV_PIT_MIN", "NAV minimum pitch", G2, ParamType::REAL_VALUE, -7.0, -45.0, 30.0, 0.5, "deg");
        addSpec("KRTL_NAV_PIT_MAX", "NAV maximum pitch", G2, ParamType::REAL_VALUE, 8.0, -30.0, 45.0, 0.5, "deg");
        addSpec("KRTL_NAV_RLL_MAX", "NAV maximum roll", G2, ParamType::REAL_VALUE, 20.0, 0.0, 80.0, 0.5, "deg");
        addSpec("KRTL_NAV_RGRID",   "NAV roll grid", G2, ParamType::REAL_VALUE, 6.0, 0.1, 20.0, 0.1, "deg | firmware hard minimum 6");
        addSpec("KRTL_NAV_PGRID",   "NAV pitch grid", G2, ParamType::REAL_VALUE, 3.0, 0.1, 20.0, 0.1, "deg | firmware hard minimum 3");
        addSpec("KRTL_NAV_L1_EN",   "Enable L1 fallback", G2, ParamType::BOOL_INT, 1, 0, 1, 1);
        addSpec("KRTL_NAV_ASST_EN", "Enable L1 heading assist", G2, ParamType::BOOL_INT, 0, 0, 1, 1, "0 = pure L1, less weaving");
        addSpec("KRTL_NAV_ASST_KP", "L1 assist roll gain", G2, ParamType::REAL_VALUE, 0.10, 0.0, 3.0, 0.01);
        addSpec("KRTL_NAV_A_MAX",   "L1 assist roll max", G2, ParamType::REAL_VALUE, 12.0, 0.0, 60.0, 0.5, "deg");
        addSpec("KRTL_NAV_A_BLD",   "L1 assist blend", G2, ParamType::REAL_VALUE, 0.35, 0.0, 1.0, 0.01);
        addSpec("KRTL_NAV_FB_THR",  "Fallback throttle", G2, ParamType::REAL_VALUE, 0.55, 0.0, 1.0, 0.01);

        const QString G3 = "03 - PRE_ALIGN";
        addSpec("KRTL_PRE_MPC_EN",  "Enable PRE_ALIGN MPC", G3, ParamType::BOOL_INT, 0, 0, 1, 1, "0 = smooth legacy alignment (recommended)");
        addSpec("KRTL_PRE_TOL",     "Heading tolerance", G3, ParamType::REAL_VALUE, 4.0, 0.0, 45.0, 0.1, "deg | dive starts only after alignment");
        addSpec("KRTL_PRE_TIME",    "PRE_ALIGN timeout", G3, ParamType::REAL_VALUE, 5.0, 0.5, 30.0, 0.1, "s | updated mode aborts to AUTO if not aligned");
        addSpec("KRTL_PRE_LEG_KP",  "Legacy roll gain", G3, ParamType::REAL_VALUE, 0.30, 0.0, 3.0, 0.01);
        addSpec("KRTL_PRE_LEG_MAX", "Legacy roll max", G3, ParamType::REAL_VALUE, 12.0, 0.0, 60.0, 0.5, "deg");
        addSpec("KRTL_PRE_THR",     "PRE_ALIGN throttle", G3, ParamType::REAL_VALUE, 0.65, 0.0, 1.0, 0.01);
        addSpec("KRTL_PRE_PIT_REF", "PRE_ALIGN pitch ref", G3, ParamType::REAL_VALUE, 0.0, -30.0, 30.0, 0.5, "deg");
        addSpec("KRTL_PRE_PIT_MIN", "PRE_ALIGN pitch min", G3, ParamType::REAL_VALUE, -6.0, -45.0, 30.0, 0.5, "deg");
        addSpec("KRTL_PRE_PIT_MAX", "PRE_ALIGN pitch max", G3, ParamType::REAL_VALUE, 6.0, -30.0, 45.0, 0.5, "deg");
        addSpec("KRTL_PRE_RLL_MAX", "PRE_ALIGN roll max", G3, ParamType::REAL_VALUE, 20.0, 0.0, 80.0, 0.5, "deg");
        addSpec("KRTL_PRE_RGRID",   "PRE_ALIGN roll grid", G3, ParamType::REAL_VALUE, 2.0, 0.1, 20.0, 0.1, "deg");
        addSpec("KRTL_PRE_PGRID",   "PRE_ALIGN pitch grid", G3, ParamType::REAL_VALUE, 1.0, 0.1, 20.0, 0.1, "deg");

        const QString G4 = "04 - LOS Pitch Reference";
        addSpec("KRTL_LOS_EN",      "Enable LOS pitch", G4, ParamType::BOOL_INT, 1, 0, 1, 1);
        addSpec("KRTL_LOS_TGT_ALT", "LOS target altitude", G4, ParamType::REAL_VALUE, 0.0, -500.0, 10000.0, 0.5, "m relative");
        addSpec("KRTL_LOS_PIT_MIN", "Minimum down pitch", G4, ParamType::REAL_VALUE, 12.0, 0.0, 89.0, 0.5, "deg");
        addSpec("KRTL_LOS_PIT_MAX", "Maximum down pitch", G4, ParamType::REAL_VALUE, 58.0, 0.0, 89.0, 0.5, "deg");
        addSpec("KRTL_LOS_BLEND",   "LOS/baseline blend", G4, ParamType::REAL_VALUE, 0.85, 0.0, 1.0, 0.01);
        addSpec("KRTL_LOS_FILT",    "LOS reference filter", G4, ParamType::REAL_VALUE, 0.18, 0.0, 1.0, 0.01);

        const QString G5 = "05 - Speed Estimator";
        addSpec("KRTL_EST_SPD_DEF", "Default ground speed", G5, ParamType::REAL_VALUE, 19.0, 0.0, 80.0, 0.5, "m/s");
        addSpec("KRTL_EST_SPD_MIN", "Minimum estimated speed", G5, ParamType::REAL_VALUE, 9.0, 0.0, 80.0, 0.5, "m/s");
        addSpec("KRTL_EST_SPD_MAX", "Maximum estimated speed", G5, ParamType::REAL_VALUE, 38.0, 1.0, 100.0, 0.5, "m/s");
        addSpec("KRTL_EST_FILT",    "Speed filter alpha", G5, ParamType::REAL_VALUE, 0.20, 0.0, 1.0, 0.01);

        const QString G6 = "06 - MPC Core / Model";
        addSpec("KRTL_MPC_VEC_EN",  "Enable bearing-vector filter", G6, ParamType::BOOL_INT, 1, 0, 1, 1);
        addSpec("KRTL_MPC_VEC_A",   "Vector filter alpha", G6, ParamType::REAL_VALUE, 0.18, 0.0, 1.0, 0.01);
        addSpec("KRTL_MPC_N",       "Prediction horizon steps", G6, ParamType::INT_VALUE, 8, 1, 10, 1, "firmware hard maximum 10");
        addSpec("KRTL_MPC_DT",      "Prediction step dt", G6, ParamType::REAL_VALUE, 0.08, 0.01, 0.50, 0.01, "s");
        addSpec("KRTL_MPC_KR",      "Roll response model KR", G6, ParamType::REAL_VALUE, 2.8, 0.0, 20.0, 0.1, "1/s");
        addSpec("KRTL_MPC_KP",      "Pitch response model KP", G6, ParamType::REAL_VALUE, 2.0, 0.0, 20.0, 0.1, "1/s");
        addSpec("KRTL_MPC_RLL_MAX", "Dive lateral roll max", G6, ParamType::REAL_VALUE, 14.0, 0.0, 45.0, 0.5, "deg | L1-guided in updated mode");
        addSpec("KRTL_MPC_RGRID",   "Dive MPC roll grid", G6, ParamType::REAL_VALUE, 6.0, 0.1, 20.0, 0.1, "deg | retained for compatibility");
        addSpec("KRTL_MPC_PGRID",   "Dive MPC pitch grid", G6, ParamType::REAL_VALUE, 4.0, 0.1, 20.0, 0.1, "deg | firmware hard minimum 4");
        addSpec("KRTL_MPC_PIT_MIN", "Dive minimum down pitch", G6, ParamType::REAL_VALUE, 12.0, 0.0, 89.0, 0.5, "deg");
        addSpec("KRTL_MPC_PIT_MAX", "Dive maximum down pitch", G6, ParamType::REAL_VALUE, 58.0, 0.0, 89.0, 0.5, "deg");

        const QString G7 = "07 - MPC Weights";
        addSpec("KRTL_MPC_QVEC",   "Heading-vector weight", G7, ParamType::REAL_VALUE, 3.5, 0.0, 100.0, 0.1);
        addSpec("KRTL_MPC_QCROSS", "Cross-track weight", G7, ParamType::REAL_VALUE, 0.060, 0.0, 10.0, 0.001);
        addSpec("KRTL_MPC_QPIT",   "Pitch tracking weight", G7, ParamType::REAL_VALUE, 8.0, 0.0, 100.0, 0.1);
        addSpec("KRTL_MPC_QTERM",  "Terminal weight", G7, ParamType::REAL_VALUE, 0.30, 0.0, 100.0, 0.05);
        addSpec("KRTL_MPC_QFLOOR", "Floor violation penalty", G7, ParamType::REAL_VALUE, 6000.0, 0.0, 50000.0, 100.0);
        addSpec("KRTL_MPC_RROLL",  "Roll effort weight", G7, ParamType::REAL_VALUE, 0.20, 0.0, 10.0, 0.001);
        addSpec("KRTL_MPC_RPIT",   "Pitch effort weight", G7, ParamType::REAL_VALUE, 0.060, 0.0, 10.0, 0.001);
        addSpec("KRTL_MPC_RDROLL", "Roll change penalty", G7, ParamType::REAL_VALUE, 5.00, 0.0, 100.0, 0.05);
        addSpec("KRTL_MPC_RDPIT",  "Pitch change penalty", G7, ParamType::REAL_VALUE, 2.40, 0.0, 100.0, 0.05);
        addSpec("KRTL_MPC_RPREF",  "Pitch-reference penalty", G7, ParamType::REAL_VALUE, 1.10, 0.0, 100.0, 0.05);

        const QString G8 = "08 - Smoothing / Anti-Oscillation";
        addSpec("KRTL_MPC_RSLEW",  "Roll slew rate", G8, ParamType::REAL_VALUE, 18.0, 0.0, 300.0, 1.0, "deg/s");
        addSpec("KRTL_MPC_PSLEW",  "Pitch slew rate", G8, ParamType::REAL_VALUE, 25.0, 0.0, 300.0, 1.0, "deg/s");
        addSpec("KRTL_MPC_CFILT",  "Final command filter", G8, ParamType::REAL_VALUE, 0.30, 0.0, 1.0, 0.01, "lower = smoother");
        addSpec("KRTL_MPC_RLL_DB", "Roll deadband", G8, ParamType::REAL_VALUE, 2.5, 0.0, 20.0, 0.1, "deg");
        addSpec("KRTL_MPC_PIT_DB", "Pitch deadband", G8, ParamType::REAL_VALUE, 0.8, 0.0, 20.0, 0.1, "deg");
    }

    // ========================================================================
    // Parameter widget construction
    // ========================================================================

    int decimalsFor(const ParamSpec &p) const {
        if (p.type == ParamType::COORD_E7) return 7;
        if (p.type == ParamType::INT_VALUE || p.type == ParamType::BOOL_INT) return 0;
        if (p.step < 0.001) return 6;
        if (p.step < 0.01) return 4;
        if (p.step < 0.1) return 3;
        if (p.step < 1.0) return 2;
        return 1;
    }

    QString rangeText(const ParamSpec &p) const {
        if (p.type == ParamType::BOOL_INT) return "0 / 1";
        QString s = QString("%1 → %2 | step %3")
            .arg(QString::number(p.minValue, 'g', 9),
                 QString::number(p.maxValue, 'g', 9),
                 QString::number(p.step, 'g', 9));
        if (!p.note.isEmpty()) s += " | " + p.note;
        return s;
    }

    void buildParameterWidgets() {
        groupLayouts_.clear();
        groupRows_.clear();
        int groupCount = 0;

        for (const ParamSpec &p : specs_) {
            if (!groupLayouts_.contains(p.group)) {
                QGroupBox *groupBox = new QGroupBox(p.group);
                groupBox->setStyleSheet(
                    "QGroupBox { font-weight:bold; color:#0b3d75; font-size:12px; "
                    "border:1px solid #9fb5cf; border-radius:6px; margin-top:6px; "
                    "padding-top:7px; background:#fbfdff; } "
                    "QGroupBox::title { subcontrol-origin: margin; left:8px; padding:0 4px; }");

                QGridLayout *grid = new QGridLayout(groupBox);
                grid->setContentsMargins(6, 8, 6, 6);
                grid->setHorizontalSpacing(5);
                grid->setVerticalSpacing(3);

                const QStringList headers{"Parameter", "Value", "Default", "Range / note"};
                for (int c = 0; c < headers.size(); ++c) {
                    QLabel *h = new QLabel(headers[c]);
                    h->setStyleSheet("font-weight:bold; color:#123d73; border-bottom:1px solid #bbb; padding:2px; font-size:10px;");
                    grid->addWidget(h, 0, c);
                }

                const int columns = 2;
                const int row = groupCount / columns;
                const int col = groupCount % columns;
                allParamsGrid_->addWidget(groupBox, row, col);
                allParamsGrid_->setColumnStretch(col, 1);
                groupCount++;

                groupLayouts_.insert(p.group, grid);
                groupRows_.insert(p.group, 1);
            }

            QGridLayout *grid = groupLayouts_.value(p.group);
            const int row = groupRows_.value(p.group);
            addParameterWidget(p, grid, row);
            groupRows_[p.group] = row + 1;
        }

        for (auto it = groupLayouts_.begin(); it != groupLayouts_.end(); ++it) {
            QGridLayout *grid = it.value();
            const int last = groupRows_.value(it.key(), 1);
            grid->setRowStretch(last, 1);
            grid->setColumnStretch(0, 2);
            grid->setColumnStretch(1, 0);
            grid->setColumnStretch(2, 0);
            grid->setColumnStretch(3, 1);
        }
    }

    void addParameterWidget(const ParamSpec &p, QGridLayout *grid, int row) {
        QLabel *nameLbl = new QLabel(p.apName + "\n" + p.label);
        nameLbl->setTextInteractionFlags(Qt::TextSelectableByMouse);
        nameLbl->setMinimumWidth(185);
        nameLbl->setStyleSheet(p.safetyCritical
            ? "font-weight:600; font-size:10px; color:#8a2d00;"
            : "font-weight:600; font-size:10px;");

        QWidget *editor = nullptr;

        if (p.type == ParamType::BOOL_INT) {
            QCheckBox *cb = new QCheckBox;
            cb->setChecked(p.defaultValue != 0.0);
            cb->setMinimumWidth(108);
            editor = cb;
            connect(cb, &QCheckBox::toggled, this, [this, name=p.apName](bool) { markDirty(name); });
        } else if (p.type == ParamType::INT_VALUE) {
            NoWheelSpinBox *sp = new NoWheelSpinBox;
            sp->setRange(static_cast<int>(p.minValue), static_cast<int>(p.maxValue));
            sp->setSingleStep(std::max(1, static_cast<int>(p.step)));
            sp->setValue(static_cast<int>(p.defaultValue));
            sp->setMinimumWidth(116);
            editor = sp;
            connect(sp, QOverload<int>::of(&QSpinBox::valueChanged), this,
                    [this, name=p.apName](int) { markDirty(name); });
        } else {
            NoWheelDoubleSpinBox *ds = new NoWheelDoubleSpinBox;
            ds->setDecimals(decimalsFor(p));
            ds->setRange(p.minValue, p.maxValue);
            ds->setSingleStep(p.step);
            ds->setValue(p.defaultValue);
            ds->setMinimumWidth(126);
            editor = ds;
            connect(ds, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
                    [this, name=p.apName](double) {
                        markDirty(name);
                        if (name == "KRTL_LAT" || name == "KRTL_LON") updateDistanceLabel();
                    });
        }

        QLabel *defLbl = new QLabel(QString::number(p.defaultValue, 'f', decimalsFor(p)));
        defLbl->setStyleSheet("color:#666; font-size:10px;");
        defLbl->setMinimumWidth(72);
        defLbl->setTextInteractionFlags(Qt::TextSelectableByMouse);

        QLabel *rangeLbl = new QLabel(rangeText(p));
        rangeLbl->setStyleSheet("color:#555; font-size:9px;");
        rangeLbl->setMinimumWidth(150);
        rangeLbl->setTextInteractionFlags(Qt::TextSelectableByMouse);
        rangeLbl->setWordWrap(true);

        const QString tip = p.apName + "\n" + p.label + "\n" + rangeText(p)
                          + (p.safetyCritical ? "\nSafety-critical: locked by the mode at dive-phase entry." : "");
        nameLbl->setToolTip(tip);
        editor->setToolTip(tip);
        defLbl->setToolTip(tip);
        rangeLbl->setToolTip(tip);

        grid->addWidget(nameLbl, row, 0);
        grid->addWidget(editor, row, 1);
        grid->addWidget(defLbl, row, 2);
        grid->addWidget(rangeLbl, row, 3);

        editors_.insert(p.apName, editor);
    }

    // ========================================================================
    // ROS/MAVROS setup
    // ========================================================================

    QString normalizedNamespace() const {
        QString ns = mavrosNsEdit_->text().trimmed();
        if (ns.isEmpty()) ns = "/mavros";
        if (!ns.startsWith('/')) ns.prepend('/');
        while (ns.endsWith('/') && ns.size() > 1) ns.chop(1);
        return ns;
    }

    std::string rosName(const QString &suffix) const {
        return (mavrosNs_ + suffix).toStdString();
    }

    void setupRosIo() {
        stopParameterJob();

        stateSub_.shutdown();
        gpsSub_.shutdown();
        altSub_.shutdown();
        headingSub_.shutdown();
        statusTextSub_.shutdown();
        setModeCli_.shutdown();
        armCli_.shutdown();
        paramGetCli_.shutdown();
        paramSetCli_.shutdown();

        mavrosNs_ = normalizedNamespace();
        mavrosNsEdit_->setText(mavrosNs_);

        stateSub_ = nh_.subscribe(rosName("/state"), 20, &KartalModeGui::stateCb, this);
        gpsSub_ = nh_.subscribe(rosName("/global_position/global"), 20, &KartalModeGui::gpsCb, this);
        altSub_ = nh_.subscribe(rosName("/global_position/rel_alt"), 20, &KartalModeGui::relAltCb, this);
        headingSub_ = nh_.subscribe(rosName("/global_position/compass_hdg"), 20, &KartalModeGui::headingCb, this);
        statusTextSub_ = nh_.subscribe(rosName("/statustext/recv"), 100, &KartalModeGui::statusTextCb, this);

        setModeCli_ = nh_.serviceClient<mavros_msgs::SetMode>(rosName("/set_mode"));
        armCli_ = nh_.serviceClient<mavros_msgs::CommandBool>(rosName("/cmd/arming"));
        paramGetCli_ = nh_.serviceClient<mavros_msgs::ParamGet>(rosName("/param/get"));
        paramSetCli_ = nh_.serviceClient<mavros_msgs::ParamSet>(rosName("/param/set"));

        autoReadPerformed_ = false;
        appendLog("MAVROS endpoints configured under " + mavrosNs_);
    }

    void setupTimers() {
        rosTimer_ = new QTimer(this);
        connect(rosTimer_, &QTimer::timeout, this, [this]() {
            if (ros::ok()) ros::spinOnce();
        });
        rosTimer_->start(20);

        distanceTimer_ = new QTimer(this);
        connect(distanceTimer_, &QTimer::timeout, this, [this]() { updateDistanceLabel(); });
        distanceTimer_->start(300);

        parameterJobTimer_ = new QTimer(this);
        parameterJobTimer_->setInterval(35);
        connect(parameterJobTimer_, &QTimer::timeout, this, [this]() { processNextParameterJob(); });
    }

    // ========================================================================
    // MAVROS callbacks
    // ========================================================================

    void stateCb(const mavros_msgs::State::ConstPtr &msg) {
        const bool wasConnected = connected_;
        connected_ = msg->connected;
        armed_ = msg->armed;
        mode_ = QString::fromStdString(msg->mode);

        connLbl_->setText(QString("connected: %1").arg(connected_ ? "YES" : "NO"));
        modeLbl_->setText("mode: " + mode_);
        armedLbl_->setText(QString("armed: %1").arg(armed_ ? "YES" : "NO"));
        connLbl_->setStyleSheet(connected_ ? "font-weight:bold; color:green;" : "font-weight:bold; color:red;");
        modeLbl_->setStyleSheet(mode_.contains("KARTAL", Qt::CaseInsensitive)
                                ? "font-weight:bold; color:#9a2500;" : "font-weight:bold;");

        if (connected_ && !wasConnected) {
            appendLog("FCU connected. Current mode=" + mode_);
            if (autoReadCheck_->isChecked() && !autoReadPerformed_) {
                autoReadPerformed_ = true;
                QTimer::singleShot(700, this, [this]() {
                    if (connected_ && !jobActive_) readAllParameters();
                });
            }
        } else if (!connected_ && wasConnected) {
            appendLog("FCU disconnected.");
            autoReadPerformed_ = false;
        }
    }

    void gpsCb(const sensor_msgs::NavSatFix::ConstPtr &msg) {
        if (msg->status.status >= 0 && std::isfinite(msg->latitude) && std::isfinite(msg->longitude)) {
            haveGps_ = true;
            currentLat_ = msg->latitude;
            currentLon_ = msg->longitude;
            gpsLbl_->setText(QString("gps: %1, %2")
                             .arg(QString::number(currentLat_, 'f', 7),
                                  QString::number(currentLon_, 'f', 7)));
            updateDistanceLabel();
        }
    }

    void relAltCb(const std_msgs::Float64::ConstPtr &msg) {
        haveRelAlt_ = true;
        relativeAlt_ = msg->data;
        altLbl_->setText(QString("rel_alt: %1 m").arg(QString::number(relativeAlt_, 'f', 1)));
    }

    void headingCb(const std_msgs::Float64::ConstPtr &msg) {
        haveHeading_ = true;
        headingDeg_ = msg->data;
        headingLbl_->setText(QString("heading: %1°").arg(QString::number(headingDeg_, 'f', 1)));
    }

    void statusTextCb(const mavros_msgs::StatusText::ConstPtr &msg) {
        const QString text = QString::fromStdString(msg->text);
        if (showAllStatusCheck_->isChecked() || text.contains("KARTAL", Qt::CaseInsensitive)) {
            appendLog(QString("[FCU sev=%1] %2").arg(msg->severity).arg(text));
        }
    }

    // ========================================================================
    // Parameter value conversion
    // ========================================================================

    const ParamSpec *specFor(const QString &name) const {
        auto it = specIndex_.constFind(name);
        if (it == specIndex_.constEnd()) return nullptr;
        const int idx = it.value();
        if (idx < 0 || idx >= specs_.size()) return nullptr;
        return &specs_[idx];
    }

    double editorDisplayValue(const QString &name) const {
        QWidget *w = editors_.value(name, nullptr);
        if (!w) return 0.0;
        if (QCheckBox *cb = qobject_cast<QCheckBox*>(w)) return cb->isChecked() ? 1.0 : 0.0;
        if (QSpinBox *sp = qobject_cast<QSpinBox*>(w)) return sp->value();
        if (QDoubleSpinBox *ds = qobject_cast<QDoubleSpinBox*>(w)) return ds->value();
        return 0.0;
    }

    int64_t displayToInteger(const ParamSpec &p, double display) const {
        if (p.type == ParamType::COORD_E7) return static_cast<int64_t>(std::llround(display * 1.0e7));
        return static_cast<int64_t>(std::llround(display));
    }

    double paramResponseToDisplay(const ParamSpec &p, const mavros_msgs::ParamValue &v) const {
        if (p.type == ParamType::COORD_E7) return static_cast<double>(v.integer) / 1.0e7;
        if (p.type == ParamType::BOOL_INT || p.type == ParamType::INT_VALUE) return static_cast<double>(v.integer);
        return v.real;
    }

    mavros_msgs::ParamValue editorToParamValue(const ParamSpec &p) const {
        mavros_msgs::ParamValue value;
        value.integer = 0;
        value.real = 0.0;
        const double display = editorDisplayValue(p.apName);
        if (p.type == ParamType::REAL_VALUE) value.real = display;
        else value.integer = displayToInteger(p, display);
        return value;
    }

    void setEditorFromDisplayValue(const ParamSpec &p, double display) {
        QWidget *w = editors_.value(p.apName, nullptr);
        if (!w) return;
        QSignalBlocker blocker(w);
        if (QCheckBox *cb = qobject_cast<QCheckBox*>(w)) cb->setChecked(std::llround(display) != 0);
        else if (QSpinBox *sp = qobject_cast<QSpinBox*>(w)) sp->setValue(static_cast<int>(std::llround(display)));
        else if (QDoubleSpinBox *ds = qobject_cast<QDoubleSpinBox*>(w)) ds->setValue(display);
    }

    void markDirty(const QString &name) {
        if (loadingEditors_) return;
        dirtyParams_.insert(name);
        setEditorVisual(name, "dirty");
        updateDirtyLabel();
    }

    void setEditorVisual(const QString &name, const QString &state) {
        QWidget *w = editors_.value(name, nullptr);
        if (!w) return;
        if (state == "dirty") w->setStyleSheet("background:#fff2b8;");
        else if (state == "ok") w->setStyleSheet("background:#dff5df;");
        else if (state == "fail") w->setStyleSheet("background:#ffd3d3;");
        else w->setStyleSheet(QString());
    }

    void updateDirtyLabel() {
        dirtyLbl_->setText(QString("changed: %1").arg(dirtyParams_.size()));
        dirtyLbl_->setStyleSheet(dirtyParams_.isEmpty()
            ? "font-weight:bold; color:green;"
            : "font-weight:bold; color:#a85b00;");
        applyChangedBtn_->setText(QString("APPLY CHANGED (%1)").arg(dirtyParams_.size()));
    }

    // ========================================================================
    // Parameter jobs (non-blocking queue between service calls)
    // ========================================================================

    bool servicesReady(bool needGet, bool needSet) {
        if (!connected_) {
            QMessageBox::warning(this, "MAVROS", "FCU is not connected.");
            return false;
        }
        if (needGet && !paramGetCli_.exists() && !paramGetCli_.waitForExistence(ros::Duration(1.0))) {
            QMessageBox::warning(this, "MAVROS", "Service not available: " + mavrosNs_ + "/param/get");
            return false;
        }
        if (needSet && !paramSetCli_.exists() && !paramSetCli_.waitForExistence(ros::Duration(1.0))) {
            QMessageBox::warning(this, "MAVROS", "Service not available: " + mavrosNs_ + "/param/set");
            return false;
        }
        return true;
    }

    void startParameterJob(bool write, const QStringList &names, const QString &title) {
        if (jobActive_) {
            QMessageBox::warning(this, "Busy", "A parameter operation is already running.");
            return;
        }
        if (names.isEmpty()) {
            appendLog(title + ": no parameters to process.");
            if (!pendingModeAfterJob_.isEmpty()) {
                const QString pending = pendingModeAfterJob_;
                pendingModeAfterJob_.clear();
                enterModeAfterWrite(pending);
            }
            return;
        }
        if (!servicesReady(!write, write)) return;

        jobQueue_.clear();
        for (const QString &name : names) jobQueue_.enqueue(name);
        jobWrite_ = write;
        jobTitle_ = title;
        jobTotal_ = names.size();
        jobDone_ = 0;
        jobSuccess_ = 0;
        jobFailure_ = 0;
        jobActive_ = true;

        operationLbl_->setText("operation: " + title);
        operationProgress_->setRange(0, jobTotal_);
        operationProgress_->setValue(0);
        setParameterButtonsEnabled(false);
        appendLog(QString("%1 started (%2 parameters)").arg(title).arg(jobTotal_));
        parameterJobTimer_->start();
    }

    void stopParameterJob() {
        if (parameterJobTimer_) parameterJobTimer_->stop();
        jobQueue_.clear();
        jobActive_ = false;
        setParameterButtonsEnabled(true);
        if (operationLbl_) operationLbl_->setText("operation: idle");
    }

    void setParameterButtonsEnabled(bool enabled) {
        readAllBtn_->setEnabled(enabled);
        applyChangedBtn_->setEnabled(enabled);
        applyAllBtn_->setEnabled(enabled);
        targetBtn_->setEnabled(enabled);
        enterKartalBtn_->setEnabled(enabled);
        smoothPresetBtn_->setEnabled(enabled);
        reconnectBtn_->setEnabled(enabled);
    }

    void processNextParameterJob() {
        if (!jobActive_) {
            parameterJobTimer_->stop();
            return;
        }
        if (jobQueue_.isEmpty()) {
            finishParameterJob();
            return;
        }

        const QString name = jobQueue_.dequeue();
        bool ok = jobWrite_ ? writeOneParameter(name) : readOneParameter(name);
        jobDone_++;
        if (ok) jobSuccess_++; else jobFailure_++;
        operationProgress_->setValue(jobDone_);

        if (jobQueue_.isEmpty()) finishParameterJob();
    }

    void finishParameterJob() {
        parameterJobTimer_->stop();
        jobActive_ = false;
        setParameterButtonsEnabled(true);
        operationLbl_->setText(QString("operation: done | ok=%1 fail=%2").arg(jobSuccess_).arg(jobFailure_));
        appendLog(QString("%1 finished: success=%2 failure=%3")
                  .arg(jobTitle_).arg(jobSuccess_).arg(jobFailure_));
        updateDirtyLabel();
        updateDistanceLabel();

        if (!pendingModeAfterJob_.isEmpty()) {
            const QString pending = pendingModeAfterJob_;
            pendingModeAfterJob_.clear();
            if (jobFailure_ == 0) enterModeAfterWrite(pending);
            else QMessageBox::warning(this, "KARTAL", "Some parameters failed. KARTAL mode was not entered.");
        }
    }

    bool readOneParameter(const QString &name) {
        const ParamSpec *p = specFor(name);
        if (!p) return false;

        mavros_msgs::ParamGet srv;
        srv.request.param_id = name.toStdString();
        const bool ok = paramGetCli_.call(srv) && srv.response.success;
        if (!ok) {
            setEditorVisual(name, "fail");
            appendLog("READ FAIL: " + name);
            return false;
        }

        const double display = paramResponseToDisplay(*p, srv.response.value);
        loadingEditors_ = true;
        setEditorFromDisplayValue(*p, display);
        loadingEditors_ = false;
        dirtyParams_.remove(name);
        setEditorVisual(name, "normal");
        return true;
    }

    bool writeOneParameter(const QString &name) {
        const ParamSpec *p = specFor(name);
        if (!p) return false;

        mavros_msgs::ParamSet srv;
        srv.request.param_id = name.toStdString();
        srv.request.value = editorToParamValue(*p);
        const bool ok = paramSetCli_.call(srv) && srv.response.success;
        if (!ok) {
            setEditorVisual(name, "fail");
            appendLog("WRITE FAIL: " + name);
            return false;
        }

        const double sentDisplay = editorDisplayValue(name);
        const double returnedDisplay = paramResponseToDisplay(*p, srv.response.value);
        dirtyParams_.remove(name);
        setEditorVisual(name, "ok");
        appendLog(QString("WRITE OK: %1 = %2 | FCU=%3")
                  .arg(name)
                  .arg(QString::number(sentDisplay, 'g', 12))
                  .arg(QString::number(returnedDisplay, 'g', 12)));
        return true;
    }

    QStringList allParameterNames() const {
        QStringList names;
        for (const ParamSpec &p : specs_) names << p.apName;
        return names;
    }

    void readAllParameters() {
        startParameterJob(false, allParameterNames(), "READ ALL KRTL_*");
    }

    bool hasDirtySafetyCritical() const {
        for (const QString &name : dirtyParams_) {
            const ParamSpec *p = specFor(name);
            if (p && p->safetyCritical) return true;
        }
        return false;
    }

    void applyChangedParameters() {
        if (dirtyParams_.isEmpty()) {
            appendLog("No changed parameters.");
            return;
        }

        QString message = QString("Send %1 changed KARTAL parameters to ArduPilot?").arg(dirtyParams_.size());
        if (hasDirtySafetyCritical()) {
            message += "\n\nWARNING: the selection includes safety-critical altitude, pitch, throttle, or recovery values.";
        }
        if (mode_.contains("KARTAL", Qt::CaseInsensitive)) {
            message += "\n\nThe aircraft is currently in KARTAL mode. Target/NAV values may update live; safety-critical dive/recovery values are latched on the next dive-phase entry.";
        }
        if (!askConfirm("Apply Changed Parameters", message)) return;

        QStringList names;
        for (const ParamSpec &p : specs_) if (dirtyParams_.contains(p.apName)) names << p.apName;
        startParameterJob(true, names, "APPLY CHANGED");
    }

    void applyAllParameters() {
        QString message = "Send ALL visible KARTAL parameters to ArduPilot?\n\n"
                          "This overwrites the current KRTL_* values stored in the flight controller.";
        if (mode_.contains("KARTAL", Qt::CaseInsensitive)) {
            message += "\n\nWARNING: aircraft is currently in KARTAL mode.";
        }
        if (!askConfirm("Apply All Parameters", message)) return;
        startParameterJob(true, allParameterNames(), "APPLY ALL");
    }

    // ========================================================================
    // Smooth + precise preset
    // ========================================================================

    void setPresetEditorValue(const QString &name, double value) {
        const ParamSpec *p = specFor(name);
        if (!p || !editors_.contains(name)) return;

        loadingEditors_ = true;
        setEditorFromDisplayValue(*p, value);
        loadingEditors_ = false;

        dirtyParams_.insert(name);
        setEditorVisual(name, "dirty");
    }

    void loadSmoothPrecisionPreset() {
        const QString message =
            "Load the smooth + precise KARTAL preset into the GUI?\n\n"
            "This preset DOES NOT change:\n"
            "- KRTL_LAT / KRTL_LON target coordinates\n"
            "- Trigger, altitude, floor, throttle, recovery, or pitch safety values\n\n"
            "It changes only navigation/alignment/MPC steering values.\n"
            "Press APPLY CHANGED after reviewing the highlighted fields.";

        if (!askConfirm("Smooth + Precise Preset", message)) return;

        // Proven L1 lateral navigation before the dive.
        setPresetEditorValue("KRTL_NAV_MPC_EN",  0);
        setPresetEditorValue("KRTL_NAV_RLL_MAX", 20.0);
        setPresetEditorValue("KRTL_NAV_RGRID",   6.0);
        setPresetEditorValue("KRTL_NAV_PGRID",   3.0);
        setPresetEditorValue("KRTL_NAV_L1_EN",   1);
        setPresetEditorValue("KRTL_NAV_ASST_EN", 0);
        setPresetEditorValue("KRTL_NAV_A_BLD",   0.15);

        // Do not begin the dive while badly misaligned.
        setPresetEditorValue("KRTL_PRE_MPC_EN",  0);
        setPresetEditorValue("KRTL_PRE_TOL",     4.0);
        setPresetEditorValue("KRTL_PRE_TIME",    5.0);
        setPresetEditorValue("KRTL_PRE_LEG_KP",  0.30);
        setPresetEditorValue("KRTL_PRE_LEG_MAX", 12.0);
        setPresetEditorValue("KRTL_PRE_RGRID",   6.0);
        setPresetEditorValue("KRTL_PRE_PGRID",   3.0);

        // Updated 10 Hz / N<=10 firmware values.
        setPresetEditorValue("KRTL_MPC_VEC_A",   0.18);
        setPresetEditorValue("KRTL_MPC_N",       8);
        setPresetEditorValue("KRTL_MPC_DT",      0.08);
        setPresetEditorValue("KRTL_MPC_RLL_MAX", 14.0);
        setPresetEditorValue("KRTL_MPC_RGRID",   6.0);
        setPresetEditorValue("KRTL_MPC_PGRID",   4.0);

        // Less left-right hunting; stronger command-change damping.
        setPresetEditorValue("KRTL_MPC_QVEC",    3.5);
        setPresetEditorValue("KRTL_MPC_QCROSS",  0.060);
        setPresetEditorValue("KRTL_MPC_QTERM",   0.30);
        setPresetEditorValue("KRTL_MPC_RROLL",   0.20);
        setPresetEditorValue("KRTL_MPC_RDROLL",  5.00);
        setPresetEditorValue("KRTL_MPC_RSLEW",   18.0);
        setPresetEditorValue("KRTL_MPC_CFILT",   0.30);
        setPresetEditorValue("KRTL_MPC_RLL_DB",  2.5);

        updateDirtyLabel();
        appendLog("Loaded Smooth + Precise preset. Target LAT/LON and safety/mission values were NOT changed.");
    }

    // ========================================================================
    // Mode and command controls
    // ========================================================================

    bool callSetMode(const QString &mode) {
        if (!connected_) {
            appendLog("SetMode failed: FCU not connected.");
            return false;
        }
        if (!setModeCli_.exists() && !setModeCli_.waitForExistence(ros::Duration(1.0))) {
            appendLog("SetMode service unavailable.");
            return false;
        }

        mavros_msgs::SetMode srv;
        srv.request.base_mode = 0;
        srv.request.custom_mode = mode.toStdString();
        const bool ok = setModeCli_.call(srv) && srv.response.mode_sent;
        appendLog(QString("SetMode('%1') => %2").arg(mode, ok ? "OK" : "FAIL"));
        return ok;
    }

    bool enterKartalMode() {
        // This installation uses custom Plane mode number 27. Send the numeric
        // value first so stock MAVROS/pymavlink mappings do not log a false
        // failure for the custom readable name.
        if (callSetMode("27")) return true;
        QThread::msleep(100);
        return callSetMode("KARTAL");
    }

    void enterModeAfterWrite(const QString &mode) {
        if (mode == "KARTAL") {
            if (!enterKartalMode()) {
                QMessageBox::warning(this, "KARTAL", "Failed to enter KARTAL mode using numeric mode '27' and name fallback 'KARTAL'.");
            }
        } else {
            callSetMode(mode);
        }
    }

    void applyAndEnterKartal() {
        QString msg = "Enter ArduPlane KARTAL mode?\n\n"
                      "Required checks:\n"
                      "- Verify target coordinates and distance.\n"
                      "- Verify KRTL_FLOOR + KRTL_FLOOR_MRG.\n"
                      "- Keep the safety pilot ready.\n"
                      "- Test in SITL before real flight.";
        if (!dirtyParams_.isEmpty()) {
            msg += QString("\n\n%1 changed parameters will be sent first.").arg(dirtyParams_.size());
        }
        if (!askConfirm("APPLY + ENTER KARTAL", msg)) return;

        if (!dirtyParams_.isEmpty()) {
            QStringList names;
            for (const ParamSpec &p : specs_) if (dirtyParams_.contains(p.apName)) names << p.apName;
            pendingModeAfterJob_ = "KARTAL";
            startParameterJob(true, names, "APPLY BEFORE KARTAL");
        } else {
            enterKartalMode();
        }
    }

    void setTargetNow() {
        const double lat = editorDisplayValue("KRTL_LAT");
        const double lon = editorDisplayValue("KRTL_LON");
        const QString msg = QString("Send target coordinates now?\n\nLatitude: %1\nLongitude: %2\n\n"
                                    "The KARTAL mode can update these coordinates live during NAV.")
                            .arg(QString::number(lat, 'f', 7), QString::number(lon, 'f', 7));
        if (!askConfirm("Set KARTAL Target", msg)) return;
        startParameterJob(true, QStringList{"KRTL_LAT", "KRTL_LON"}, "SET TARGET");
    }

    bool setRawIntegerParameter(const QString &name, int64_t value) {
        if (!servicesReady(false, true)) return false;
        mavros_msgs::ParamSet srv;
        srv.request.param_id = name.toStdString();
        srv.request.value.integer = value;
        srv.request.value.real = 0.0;
        const bool ok = paramSetCli_.call(srv) && srv.response.success;
        appendLog(QString("ParamSet %1=%2 => %3").arg(name).arg(value).arg(ok ? "OK" : "FAIL"));
        return ok;
    }

    void sendKartalCommand(int command, const QString &description) {
        QString extra;
        if (command == 1) extra = "The mode will enter its controlled RECOVER phase.";
        else if (command == 4) extra = "The mode will restart its NAV phase and relock NAV altitude.";
        if (!askConfirm(description, description + "?\n\n" + extra)) return;
        setRawIntegerParameter("KRTL_CMD", command);
    }

    void emergencyFbwa() {
        if (!askConfirm("EMERGENCY FBWA", "Immediately leave KARTAL and switch to FBWA?\n\nThe safety pilot must take control.")) return;
        // Both routes are used: the KARTAL command is handled by the custom mode,
        // while SetMode provides a direct fallback.
        setRawIntegerParameter("KRTL_CMD", 2);
        QThread::msleep(80);
        callSetMode("FBWA");
    }

    void forceAuto() {
        if (!askConfirm("AUTO", "Leave KARTAL and switch to AUTO?")) return;
        setRawIntegerParameter("KRTL_CMD", 3);
        QThread::msleep(80);
        callSetMode("AUTO");
    }

    bool callArm(bool arm) {
        const QString action = arm ? "ARM" : "DISARM";
        if (!askConfirm(action, QString("%1 the aircraft?").arg(action))) return false;
        if (!connected_) return false;
        if (!armCli_.exists() && !armCli_.waitForExistence(ros::Duration(1.0))) {
            appendLog("Arming service unavailable.");
            return false;
        }
        mavros_msgs::CommandBool srv;
        srv.request.value = arm;
        const bool ok = armCli_.call(srv) && srv.response.success;
        appendLog(QString("%1 => %2").arg(action, ok ? "OK" : "FAIL"));
        return ok;
    }

    // ========================================================================
    // Distance and persistence
    // ========================================================================

    static double deg2rad(double deg) { return deg * M_PI / 180.0; }

    static double haversine(double lat1, double lon1, double lat2, double lon2) {
        const double R = 6371000.0;
        const double dLat = deg2rad(lat2 - lat1);
        const double dLon = deg2rad(lon2 - lon1);
        double a = std::sin(dLat / 2.0) * std::sin(dLat / 2.0)
                 + std::cos(deg2rad(lat1)) * std::cos(deg2rad(lat2))
                 * std::sin(dLon / 2.0) * std::sin(dLon / 2.0);
        a = std::max(0.0, std::min(1.0, a));
        return R * 2.0 * std::atan2(std::sqrt(a), std::sqrt(1.0 - a));
    }

    void updateDistanceLabel() {
        if (!haveGps_ || !editors_.contains("KRTL_LAT") || !editors_.contains("KRTL_LON")) {
            distLbl_->setText("distance: n/a");
            return;
        }
        const double targetLat = editorDisplayValue("KRTL_LAT");
        const double targetLon = editorDisplayValue("KRTL_LON");
        const double d = haversine(currentLat_, currentLon_, targetLat, targetLon);
        distLbl_->setText(QString("distance: %1 m").arg(QString::number(d, 'f', 1)));
        if (d <= editorDisplayValue("KRTL_TRIG")) distLbl_->setStyleSheet("font-weight:bold; color:#b33a00;");
        else distLbl_->setStyleSheet("font-weight:bold;");
    }

    void saveSnapshotYaml() {
        const QString home = QStandardPaths::writableLocation(QStandardPaths::HomeLocation);
        const QString dir = home + "/.ros";
        QDir().mkpath(dir);
        const QString path = dir + "/kartal_mode_runtime_params.yaml";
        QFile file(path);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
            QMessageBox::warning(this, "Save Snapshot", "Could not write:\n" + path);
            return;
        }

        QString out;
        out += "# Runtime ArduPlane KARTAL parameters\n";
        out += "# Coordinates are stored below in ArduPilot E7 integer form.\n";
        out += "kartal_mode:\n";
        for (const ParamSpec &p : specs_) {
            const double display = editorDisplayValue(p.apName);
            out += "  " + p.apName + ": ";
            if (p.type == ParamType::COORD_E7 || p.type == ParamType::BOOL_INT || p.type == ParamType::INT_VALUE) {
                out += QString::number(displayToInteger(p, display));
            } else {
                out += QString::number(display, 'g', 12);
            }
            out += "\n";
        }
        file.write(out.toUtf8());
        file.close();
        appendLog("Saved parameter snapshot: " + path);
        QMessageBox::information(this, "Save Snapshot", "Saved:\n" + path);
    }

    // ========================================================================
    // Dialog/log helpers
    // ========================================================================

    bool askConfirm(const QString &title, const QString &message) {
        QDialog dlg(this);
        dlg.setWindowTitle(title);
        dlg.setModal(true);
        dlg.resize(690, 390);

        QVBoxLayout *v = new QVBoxLayout(&dlg);
        QLabel *head = new QLabel(title);
        head->setStyleSheet("font-weight:bold; font-size:15px; color:#8a0000;");
        v->addWidget(head);

        QTextEdit *txt = new QTextEdit;
        txt->setReadOnly(true);
        txt->setPlainText(message + "\n\nAre you sure?");
        txt->setLineWrapMode(QTextEdit::WidgetWidth);
        v->addWidget(txt, 1);

        QDialogButtonBox *buttons = new QDialogButtonBox;
        QPushButton *yes = buttons->addButton("YES", QDialogButtonBox::AcceptRole);
        QPushButton *no = buttons->addButton("NO", QDialogButtonBox::RejectRole);
        yes->setMinimumWidth(110);
        no->setMinimumWidth(110);
        no->setDefault(true);
        connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        v->addWidget(buttons);
        return dlg.exec() == QDialog::Accepted;
    }

    void appendLog(const QString &text) {
        if (!log_) return;
        const QString stamp = QDateTime::currentDateTime().toString("hh:mm:ss.zzz");
        log_->append("[" + stamp + "] " + text.trimmed());
        log_->verticalScrollBar()->setValue(log_->verticalScrollBar()->maximum());
    }

private:
    // ROS
    ros::NodeHandle nh_;
    ros::Subscriber stateSub_;
    ros::Subscriber gpsSub_;
    ros::Subscriber altSub_;
    ros::Subscriber headingSub_;
    ros::Subscriber statusTextSub_;
    ros::ServiceClient setModeCli_;
    ros::ServiceClient armCli_;
    ros::ServiceClient paramGetCli_;
    ros::ServiceClient paramSetCli_;

    QString mavrosNs_{"/mavros"};

    // Top/status widgets
    QLineEdit *mavrosNsEdit_{nullptr};
    QPushButton *reconnectBtn_{nullptr};
    QPushButton *readAllBtn_{nullptr};
    QPushButton *applyChangedBtn_{nullptr};
    QPushButton *applyAllBtn_{nullptr};
    QPushButton *saveYamlBtn_{nullptr};
    QCheckBox *autoReadCheck_{nullptr};

    QLabel *connLbl_{nullptr};
    QLabel *modeLbl_{nullptr};
    QLabel *armedLbl_{nullptr};
    QLabel *gpsLbl_{nullptr};
    QLabel *altLbl_{nullptr};
    QLabel *headingLbl_{nullptr};
    QLabel *distLbl_{nullptr};
    QLabel *dirtyLbl_{nullptr};
    QLabel *operationLbl_{nullptr};
    QProgressBar *operationProgress_{nullptr};

    // Control widgets
    QPushButton *enterKartalBtn_{nullptr};
    QPushButton *targetBtn_{nullptr};
    QPushButton *restartNavBtn_{nullptr};
    QPushButton *recoverBtn_{nullptr};
    QPushButton *emergencyFbwaBtn_{nullptr};
    QPushButton *autoBtn_{nullptr};
    QPushButton *fbwaBtn_{nullptr};
    QPushButton *rtlBtn_{nullptr};
    QPushButton *armBtn_{nullptr};
    QPushButton *disarmBtn_{nullptr};
    QPushButton *smoothPresetBtn_{nullptr};
    QPushButton *clearLogBtn_{nullptr};
    QCheckBox *showAllStatusCheck_{nullptr};

    // Parameter UI
    QScrollArea *paramScroll_{nullptr};
    QGridLayout *allParamsGrid_{nullptr};
    QTextEdit *log_{nullptr};
    QVector<ParamSpec> specs_;
    QMap<QString, int> specIndex_;
    QMap<QString, QWidget*> editors_;
    QMap<QString, QGridLayout*> groupLayouts_;
    QMap<QString, int> groupRows_;
    QSet<QString> dirtyParams_;
    bool loadingEditors_{false};

    // Timers/jobs
    QTimer *rosTimer_{nullptr};
    QTimer *distanceTimer_{nullptr};
    QTimer *parameterJobTimer_{nullptr};
    QQueue<QString> jobQueue_;
    bool jobActive_{false};
    bool jobWrite_{false};
    QString jobTitle_;
    int jobTotal_{0};
    int jobDone_{0};
    int jobSuccess_{0};
    int jobFailure_{0};
    QString pendingModeAfterJob_;

    // Vehicle state
    bool connected_{false};
    bool armed_{false};
    QString mode_{"?"};
    bool autoReadPerformed_{false};

    bool haveGps_{false};
    double currentLat_{0.0};
    double currentLon_{0.0};
    bool haveRelAlt_{false};
    double relativeAlt_{0.0};
    bool haveHeading_{false};
    double headingDeg_{0.0};
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "kartal_mode_gui");
    QApplication app(argc, argv);
    KartalModeGui gui;
    gui.show();
    return app.exec();
}
