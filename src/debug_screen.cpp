#include "debug_screen.hpp"

#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

constexpr int SCREEN_W = 480;
constexpr int SCREEN_H = 272;
constexpr float PI = 3.14159265358979323846f;

// Screen-space rectangles. The V5 screen is 480x272.
struct Rect {
    int x0, y0, x1, y1;
};

const Rect TABS[4] = {
    {110, 4, 190, 30}, // Pose
    {195, 4, 275, 30}, // Drive
    {280, 4, 360, 30}, // Diag
    {365, 4, 470, 30}, // Ctrl
};

const char* TAB_LABELS[4] = {"POSE", "DRIVE", "DIAG", "CTRL"};

enum Page {
    PAGE_POSE = 0,
    PAGE_DRIVE = 1,
    PAGE_DIAG = 2,
    PAGE_CTRL = 3,
};

dbg::Config g_cfg;
std::atomic<bool> g_running{false};
pros::Task* g_task = nullptr;

int g_page = PAGE_POSE;
int32_t g_lastPressCount = -1;
int g_lastTouchX = 0;
int g_lastTouchY = 0;

char g_actionMsg[64] = "";
uint32_t g_actionTime = 0;

bool hit(const Rect& r, int x, int y) {
    return x >= r.x0 && x <= r.x1 && y >= r.y0 && y <= r.y1;
}

float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

template <typename... Args>
void printAt(int x, int y, const char* fmt, Args... args) {
    // Coordinate-based printing only supports the small font on V5.
    pros::screen::print(pros::E_TEXT_SMALL, x, y, fmt, args...);
}

void drawButton(const Rect& r, const char* label, bool active) {
    if (active) {
        pros::screen::set_pen(pros::Color::white);
        pros::screen::fill_rect(r.x0, r.y0, r.x1, r.y1);
        pros::screen::set_pen(pros::Color::blue);
    } else {
        pros::screen::set_pen(pros::Color::gray);
        pros::screen::fill_rect(r.x0, r.y0, r.x1, r.y1);
        pros::screen::set_pen(pros::Color::white);
    }

    pros::screen::print(pros::E_TEXT_SMALL, r.x0 + 7, r.y0 + 7, "%s", label);
}

void drawHeader() {
    pros::screen::set_pen(pros::Color::blue);
    pros::screen::fill_rect(0, 0, SCREEN_W - 1, 34);

    pros::screen::set_pen(pros::Color::white);
    printAt(8, 9, "LEMLIB DEBUG");

    for (int i = 0; i < 4; i++) {
        drawButton(TABS[i], TAB_LABELS[i], g_page == i);
    }
}

void drawFooter() {
    pros::screen::set_pen(pros::Color::white);
    printAt(8, 252, "Page %d/4   Touch a tab   Uptime: %u ms",
            g_page + 1, static_cast<unsigned>(pros::millis()));
}

void drawPoseGraph(const lemlib::Pose& pose) {
    const int gx = 300;
    const int gy = 60;
    const int gs = 150;

    // Field view: -72 in to +72 in on each axis.
    const float minPos = -72.0f;
    const float maxPos = 72.0f;

    float x = clampf(pose.x, minPos, maxPos);
    float y = clampf(pose.y, minPos, maxPos);

    float px = gx + ((x - minPos) / (maxPos - minPos)) * gs;
    float py = gy + gs - ((y - minPos) / (maxPos - minPos)) * gs;

    pros::screen::set_pen(pros::Color::grey);
    pros::screen::draw_rect(gx, gy, gx + gs, gy + gs);

    // Crosshair at 0,0.
    pros::screen::draw_line(gx + gs / 2, gy, gx + gs / 2, gy + gs);
    pros::screen::draw_line(gx, gy + gs / 2, gx + gs, gy + gs / 2);

    // Robot marker.
    pros::screen::set_pen(pros::Color::cyan);
    pros::screen::fill_circle(static_cast<int16_t>(px),
                              static_cast<int16_t>(py), 5);

    // Heading line. LemLib theta is degrees by default.
    float rad = pose.theta * PI / 180.0f;
    pros::screen::draw_line(
        static_cast<int16_t>(px),
        static_cast<int16_t>(py),
        static_cast<int16_t>(px + std::cos(rad) * 18.0f),
        static_cast<int16_t>(py - std::sin(rad) * 18.0f));
}

void drawPosePage() {
    if (!g_cfg.chassis) {
        printAt(14, 48, "No chassis configured.");
        return;
    }

    lemlib::Pose p = g_cfg.chassis->getPose(false); // degrees
    lemlib::Pose pr = g_cfg.chassis->getPose(true); // radians
    lemlib::Pose ps = g_cfg.chassis->getPose(true, true);

    printAt(14, 46, "X:      %8.2f in", p.x);
    printAt(14, 64, "Y:      %8.2f in", p.y);
    printAt(14, 82, "Theta:  %8.2f deg", p.theta);
    printAt(14, 100, "Theta:  %8.3f rad", pr.theta);

    printAt(14, 124, "Motion: %s",
            g_cfg.chassis->isInMotion() ? "YES" : "NO");

    printAt(14, 146, "Pose(rad,std): %.2f, %.2f, %.3f",
            ps.x, ps.y, ps.theta);

    printAt(14, 182, "Field view: -72 to +72 in");

    printAt(300, 42, "FIELD");
    drawPoseGraph(p);
}

void drawMotorGroup(const char* name, pros::MotorGroup* group, int x, int y) {
    if (!group) {
        printAt(x, y, "%s: not configured", name);
        return;
    }

    std::vector<double> temps = group->get_temperature_all();
    std::vector<double> vels = group->get_actual_velocity_all();
    std::vector<double> powers = group->get_power_all();

    printAt(x, y, "%s  (%d motors)", name, static_cast<int>(temps.size()));

    for (std::size_t i = 0; i < temps.size() && i < 3; i++) {
        double vel = i < vels.size() ? vels[i] : 0.0;
        double power = i < powers.size() ? powers[i] : 0.0;

        printAt(x, y + 18 + static_cast<int>(i) * 17,
                "#%d  T:%3.0fC  V:%5.0frpm  P:%4.1fW",
                static_cast<int>(i) + 1,
                temps[i],
                vel,
                power);
    }
}

void drawDrivePage() {
    double capacity = pros::battery::get_capacity();
    double voltage = pros::battery::get_voltage();
    int32_t current = pros::battery::get_current();
    double temp = pros::battery::get_temperature();

    printAt(14, 44, "Battery: %.0f%%   %.1fV   %d mA   %.0fC",
            capacity, voltage, static_cast<int>(current), temp);

    drawMotorGroup("LEFT", g_cfg.leftMotors, 14, 86);
    drawMotorGroup("RIGHT", g_cfg.rightMotors, 250, 86);

    if (g_cfg.imu) {
        printAt(14, 222, "IMU heading: %.1f deg   rotation: %.1f deg   cal: %s",
                g_cfg.imu->get_heading(),
                g_cfg.imu->get_rotation(),
                g_cfg.imu->is_calibrating() ? "YES" : "NO");
    } else {
        printAt(14, 222, "IMU: not configured");
    }
}

void drawDiagPage() {
    printAt(14, 44, "Touch: x=%d  y=%d  press_count=%d",
            g_lastTouchX, g_lastTouchY,
            static_cast<int>(g_lastPressCount));

    printAt(14, 64, "Uptime: %u ms",
            static_cast<unsigned>(pros::millis()));

    if (g_cfg.chassis) {
        printAt(14, 84, "Chassis in motion: %s",
                g_cfg.chassis->isInMotion() ? "YES" : "NO");

        lemlib::Pose ps = g_cfg.chassis->getPose(true, true);
        printAt(14, 104, "Pose(rad,std): %.2f, %.2f, %.3f",
                ps.x, ps.y, ps.theta);
    }

    if (g_cfg.imu) {
        printAt(14, 132, "IMU heading: %.2f deg",
                g_cfg.imu->get_heading());
        printAt(14, 150, "IMU rotation: %.2f deg   calibrating: %s",
                g_cfg.imu->get_rotation(),
                g_cfg.imu->is_calibrating() ? "YES" : "NO");
    } else {
        printAt(14, 132, "IMU: not configured");
    }

    if (g_cfg.verticalTracking) {
        printAt(14, 178, "Vert tracking: pos=%.2f  angle=%.2f  vel=%.1f",
                g_cfg.verticalTracking->get_position(),
                g_cfg.verticalTracking->get_angle(),
                g_cfg.verticalTracking->get_velocity());
    } else {
        printAt(14, 178, "Vert tracking: not configured");
    }

    if (g_cfg.horizontalTracking) {
        printAt(14, 196, "Horiz tracking: pos=%.2f  angle=%.2f  vel=%.1f",
                g_cfg.horizontalTracking->get_position(),
                g_cfg.horizontalTracking->get_angle(),
                g_cfg.horizontalTracking->get_velocity());
    } else {
        printAt(14, 196, "Horiz tracking: not configured");
    }
}

void doZeroPose() {
    if (!g_cfg.chassis) return;

    g_cfg.chassis->setPose(0, 0, 0);
    std::snprintf(g_actionMsg, sizeof(g_actionMsg), "Pose zeroed");
    g_actionTime = pros::millis();
}

void doCancelMotions() {
    if (!g_cfg.chassis) return;

    g_cfg.chassis->cancelAllMotions();
    std::snprintf(g_actionMsg, sizeof(g_actionMsg), "Motions cancelled");
    g_actionTime = pros::millis();
}

void drawCtrlPage() {
    const Rect zeroBtn{40, 80, 220, 124};
    const Rect cancelBtn{250, 80, 450, 124};

    drawButton(zeroBtn, "ZERO POSE", false);
    drawButton(cancelBtn, "CANCEL MOTIONS", false);

    printAt(40, 150, "ZERO POSE -> chassis.setPose(0, 0, 0)");
    printAt(40, 168, "CANCEL -> chassis.cancelAllMotions()");
    printAt(40, 194, "Use ZERO POSE while stopped for best results.");

    if (g_actionMsg[0] != '\0' &&
        static_cast<uint32_t>(pros::millis() - g_actionTime) < 2000) {
        printAt(40, 220, "Last action: %s", g_actionMsg);
    }
}

void drawPage() {
    switch (g_page) {
        case PAGE_POSE:  drawPosePage();  break;
        case PAGE_DRIVE: drawDrivePage(); break;
        case PAGE_DIAG:  drawDiagPage();  break;
        case PAGE_CTRL:  drawCtrlPage();  break;
        default: break;
    }
}

void handleTouch() {
    pros::screen_touch_status_s_t status = pros::screen::touch_status();

    g_lastTouchX = status.x;
    g_lastTouchY = status.y;

    // press_count changes when the screen is pressed. Use that instead of
    // touch_status so a held finger does not repeatedly trigger.
    if (status.press_count <= 0 || status.press_count == g_lastPressCount) {
        return;
    }

    g_lastPressCount = status.press_count;

    int x = status.x;
    int y = status.y;

    for (int i = 0; i < 4; i++) {
        if (hit(TABS[i], x, y)) {
            g_page = i;
            return;
        }
    }

    if (g_page == PAGE_CTRL) {
        if (hit(Rect{40, 80, 220, 124}, x, y)) {
            doZeroPose();
        } else if (hit(Rect{250, 80, 450, 124}, x, y)) {
            doCancelMotions();
        }
    }
}

void taskLoop() {
    pros::screen::set_eraser(pros::Color::black);
    pros::screen::erase();

    while (g_running) {
        handleTouch();

        pros::screen::set_eraser(pros::Color::black);
        pros::screen::erase();

        drawHeader();
        drawPage();
        drawFooter();

        pros::delay(100); // ~10 Hz
    }
}

} // namespace

namespace dbg {

void start(const Config& cfg) {
    if (g_running || !cfg.chassis) return;

    g_cfg = cfg;
    g_page = cfg.startOnPosePage ? PAGE_POSE : PAGE_DRIVE;
    g_lastPressCount = -1;
    g_lastTouchX = 0;
    g_lastTouchY = 0;
    g_actionMsg[0] = '\0';
    g_actionTime = 0;

    g_running = true;
    g_task = new pros::Task(taskLoop);
}

void stop() {
    g_running = false;
}

} // namespace dbg