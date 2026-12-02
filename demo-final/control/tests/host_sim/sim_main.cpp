/*
 * EENG350 Final Demo - Runs final.ino on a PC against a simulated robot,
 * camera and Pi on a whole course of markers. Built and run by run_sim.py,
 * which is the thing to use (course.py makes the courses).
 *
 * The sketch is compiled unchanged (it is #included below) on top of the
 * stand-in Arduino.h. Its pins are connected to this file's model:
 *
 *   motors    direction + PWM pins -> voltage -> first order wheel speed
 *             (K*sigma/(s + sigma) with a friction deadzone), per wheel
 *   encoders  the A/B pins toggle and the sketch's interrupt handlers run
 *             as each simulated wheel turns
 *   robot     x, y, heading integrated from the two wheel speeds
 *   course    markers on cards, each facing a direction, with an arrow
 *             (left or right) or none, read from a course file:
 *                 start  x y heading_deg
 *                 marker x y facing_deg L|R|N     the path, in order
 *                 other  x y facing_deg L|R|N     a marker not in the path
 *             (meters; facing = the direction the card's front points)
 *   camera    every frame: each marker whose card faces the camera, inside
 *             the measured field of view (26.1 deg left, 32.4 deg right),
 *             between min_range and max_range, while the robot turns slower
 *             than blur_limit; with noise, misses and a delay
 *   Pi        packs up to 3 markers, nearest first, into the 22 byte I2C
 *             message (from the table in demo-final/README.md, not from the
 *             sketch's struct) and delivers it latency seconds later
 *   USB       sends 'g' at go_time
 *   referee   a marker counts when the center of rotation comes within
 *             1.5 ft of it while it is the next one in the path. Coming
 *             within 1.5 ft of a later marker first is a skip; the robot's
 *             outline touching any card is a hit. Both end the run.
 *
 * Simulated time only moves when the sketch calls millis(), 50 us a call.
 *
 * Usage: final_sim course=FILE [name=value ...]   (the Settings fields below,
 * plus trace=FILE for the path and serial=FILE for the sketch's output).
 * Prints one line of name=value results.
 */

#include <algorithm>
#include <deque>
#include <random>
#include <string>
#include <vector>

#include "Arduino.h"

namespace sim {

// ------------------------------ settings ------------------------------------
struct Settings {
    double max_time = 240;        // give up after this long [s]
    double seed = 1;
    double go_time = 0.3;         // s, when 'g' arrives over USB

    // The robot. Defaults are what the sketch believes.
    double wheel_radius = 0.0725; // m
    double wheel_base = 0.35;     // m
    double motor_gain = 2.276;    // wheel rad/s per V (K_rho 0.0825, K_phi 0.471)
    double motor_sigma = 5.0;     // 1/s
    double friction_v = 0.5;      // V lost to friction
    double battery_v = 8.0;       // V
    double camera_offset = 0.13;  // m, lens ahead of the wheel axis
    double camera_side = 0.0;     // m, lens to the left of the center line
    double robot_front = 0.14;    // m, center to the front of the robot (camera + body)
    double robot_back = 0.15;     // m
    double robot_half_width = 0.20; // m, including the wheels

    // The camera and Pi, as measured on the robot
    double fov_left_deg = 26.1;
    double fov_right_deg = 32.4;
    double min_range = 0.30;      // m, closer and the marker leaves the bottom of the picture
    double max_range = 2.2;       // m, head-on; less at an angle (x sqrt(cos(view)))
    double card_max_view_deg = 70;// the card must face the camera at least this squarely
    double frame_period = 0.059;  // s (17 frames/s)
    double latency = 0.35;        // s from picture to message arriving
    double latency_jitter = 0.03; // s
    double blur_limit = 0.3;      // rad/s, nothing detected while turning faster
    double detect_miss = 0.1;     // chance a marker in view is missed in a frame
    double angle_noise_deg = 0.15;
    double distance_noise = 0.01; // fraction of the distance, per meter of distance
    double distance_scale = 1.0;  // reported distance = true x this
    double arrow_range = 1.52;    // m, arrow can't be read farther away
    double arrow_max_view_deg = 50;
    double arrow_miss = 0.2;      // chance a frame reports a readable arrow as unknown
    double arrow_wrong = 0.02;    // chance a frame reports the wrong arrow
    double none_range = 1.2;      // m, "no arrow" only reported this close
    double none_miss = 0.3;       // chance a frame reports a card with no arrow as unknown
    double none_false = 0.0;      // chance a frame reports a card WITH an arrow as having none
    // The Arduino's I2C locking up (seen on the robot): every this many
    // seconds (0 = never) it stops taking messages until the sketch restarts it
    double i2c_lockups = 0;
};
Settings set;
std::string course_path, trace_path, serial_path;

struct Name { const char *name; double *value; };
const Name NAMES[] = {
    {"max_time", &set.max_time}, {"seed", &set.seed}, {"go_time", &set.go_time},
    {"wheel_radius", &set.wheel_radius}, {"wheel_base", &set.wheel_base},
    {"motor_gain", &set.motor_gain}, {"motor_sigma", &set.motor_sigma},
    {"friction_v", &set.friction_v}, {"battery_v", &set.battery_v},
    {"camera_offset", &set.camera_offset}, {"camera_side", &set.camera_side},
    {"robot_front", &set.robot_front}, {"robot_back", &set.robot_back}, {"robot_half_width", &set.robot_half_width},
    {"fov_left_deg", &set.fov_left_deg}, {"fov_right_deg", &set.fov_right_deg},
    {"min_range", &set.min_range}, {"max_range", &set.max_range}, {"card_max_view_deg", &set.card_max_view_deg},
    {"frame_period", &set.frame_period}, {"latency", &set.latency}, {"latency_jitter", &set.latency_jitter},
    {"blur_limit", &set.blur_limit}, {"detect_miss", &set.detect_miss},
    {"angle_noise_deg", &set.angle_noise_deg}, {"distance_noise", &set.distance_noise},
    {"distance_scale", &set.distance_scale},
    {"arrow_range", &set.arrow_range}, {"arrow_max_view_deg", &set.arrow_max_view_deg},
    {"arrow_miss", &set.arrow_miss}, {"arrow_wrong", &set.arrow_wrong},
    {"none_range", &set.none_range}, {"none_miss", &set.none_miss}, {"none_false", &set.none_false},
    {"i2c_lockups", &set.i2c_lockups},
};

// ------------------------------ the robot's wiring --------------------------
const int HW_EN_PIN = 4;
const int HW_NSF_PIN = 12;
const int HW_DIR_PIN[2] = {8, 7};
const int HW_PWM_PIN[2] = {10, 9};
const int HW_ENC_A_PIN[2] = {2, 3};
const int HW_ENC_B_PIN[2] = {6, 5};
const int HW_FORWARD_LEVEL[2] = {LOW, HIGH};
const int HW_ENC_DIR[2] = {1, -1};
const double COUNTS_PER_RAD = 1600.0 / (2 * PI);
const double FT = 0.3048;
const double MARKER_W = 0.0508;      // marker width; the arrow is 0.73-1.48 widths from its center
const double CARD_HALF = 0.11;        // m, half the card's width (a letter-size sheet)

// ------------------------------ course --------------------------------------
struct Marker {
    double x, y;
    double normal;                   // direction the card faces [rad]: a camera must be on this side
    int arrow;                       // 1 left, 2 right, 3 none (as the message encodes them)
};
std::vector<Marker> course;          // the path in order, then any other markers (not in the path)
int path_length = 0;
double start_x = 0, start_y = 0, start_heading = 0;

// ------------------------------ state ---------------------------------------
const unsigned long STEP_US = 50;
unsigned long now_us = 0;
const int PINS = 20;
int pin_level[PINS];
int pwm_duty[PINS];
void (*pin_isr[PINS])();

double wheel_speed[2] = {0, 0};
double wheel_angle[2] = {0, 0};
long encoder_count[2] = {0, 0};
double x = 0, y = 0, heading = 0;

struct Message { double arrive_time; uint8_t bytes[22]; };
std::deque<Message> in_flight;
double next_frame_time = 0;
uint8_t seq = 0;
std::mt19937 rng;

uint8_t wire_buffer[32];
int wire_length = 0, wire_position = 0;
void (*wire_callback)(int) = nullptr;
bool wire_locked = false;
double next_lockup = -1;
int lockups = 0, i2c_restarts_seen = 0;
std::deque<char> serial_in;
bool go_sent = false;

std::string serial_line, sketch_reason;
std::string stop_distances;          // center to marker [cm] each time the sketch says it reached one
int sketch_markers = -1;
bool finished = false;
FILE *serial_file = nullptr, *trace_file = nullptr;

// Referee
int next_marker = 0;
std::vector<double> reach_times;
std::string end_reason;
int end_marker = -1;                 // the card hit or the marker skipped (1 = first in the file)
double end_time = -1;
double min_clearance = 1e9;
double first_move_time = -1;

double wrapPi(double a) { return atan2(sin(a), cos(a)); }

// ------------------------------ camera and Pi -------------------------------
struct Sighting { double distance, angle_deg; int arrow; double yaw_deg; };

void takeFrame(double time) {
    std::normal_distribution<double> noise(0, 1);
    std::uniform_real_distribution<double> chance(0, 1);
    double cx = x + set.camera_offset * cos(heading) - set.camera_side * sin(heading);
    double cy = y + set.camera_offset * sin(heading) + set.camera_side * cos(heading);
    double turn_rate = set.wheel_radius * (wheel_speed[1] - wheel_speed[0]) / set.wheel_base;
    std::vector<Sighting> seen;
    for (const Marker &m : course) {
        double dx = m.x - cx, dy = m.y - cy;
        double distance = hypot(dx, dy);
        double angle = wrapPi(atan2(dy, dx) - heading);              // + = left
        double view = fabs(wrapPi(atan2(-dy, -dx) - m.normal));      // 0 = camera straight in front of the card
        bool visible = angle < set.fov_left_deg * PI / 180 && angle > -set.fov_right_deg * PI / 180 &&
                       view < set.card_max_view_deg * PI / 180 && distance > set.min_range &&
                       distance < set.max_range * sqrt(cos(view)) && fabs(turn_rate) < set.blur_limit &&
                       chance(rng) >= set.detect_miss;
        if (!visible) continue;
        Sighting s;
        s.distance = distance * (1 + set.distance_noise * distance * noise(rng)) * set.distance_scale;
        s.angle_deg = angle * 180 / PI + set.angle_noise_deg * noise(rng);
        s.yaw_deg = wrapPi(m.normal + PI - heading) * 180 / PI;
        s.arrow = 0;
        // The arrow (or the blank card where it would be) must be in the picture too
        double left_x = -sin(m.normal), left_y = cos(m.normal);    // the viewer's left, along the card
        if (m.arrow == 2) { left_x = -left_x; left_y = -left_y; }    // a right arrow is on the viewer's right
        double ax = m.x + 1.1 * MARKER_W * left_x - cx, ay = m.y + 1.1 * MARKER_W * left_y - cy;
        double arrow_angle = wrapPi(atan2(ay, ax) - heading);
        bool arrow_in_view = arrow_angle < set.fov_left_deg * PI / 180 && arrow_angle > -set.fov_right_deg * PI / 180;
        if (m.arrow == 3) {
            // "None" needs both sides of the marker in the picture
            double bx = m.x - 1.1 * MARKER_W * left_x - cx, by = m.y - 1.1 * MARKER_W * left_y - cy;
            double other = wrapPi(atan2(by, bx) - heading);
            bool both = arrow_in_view && other < set.fov_left_deg * PI / 180 && other > -set.fov_right_deg * PI / 180;
            if (both && distance < set.none_range && view < set.arrow_max_view_deg * PI / 180 && chance(rng) >= set.none_miss) s.arrow = 3;
        } else if (arrow_in_view && distance < set.arrow_range && view < set.arrow_max_view_deg * PI / 180) {
            if (chance(rng) < set.none_false) s.arrow = 3;
            else if (chance(rng) >= set.arrow_miss) s.arrow = (chance(rng) < set.arrow_wrong) ? 3 - m.arrow : m.arrow;
        }
        seen.push_back(s);
    }
    std::sort(seen.begin(), seen.end(), [](const Sighting &a, const Sighting &b) { return a.distance < b.distance; });

    Message msg;
    msg.arrive_time = time + set.latency + set.latency_jitter * noise(rng);
    memset(msg.bytes, 0, sizeof(msg.bytes));
    msg.bytes[0] = 0x02;
    int n = (int)(std::min<size_t>)(seen.size(), 3);
    msg.bytes[1] = n;
    msg.bytes[2] = seq++;
    for (int i = 0; i < n; i++) {
        uint8_t *slot = msg.bytes + 3 + 6 * i;
        int16_t angle_cdeg = (int16_t)lround(seen[i].angle_deg * 100);
        uint16_t distance_mm = (uint16_t)(std::min)(65535L, lround(seen[i].distance * 1000));
        slot[0] = angle_cdeg & 0xFF;
        slot[1] = (angle_cdeg >> 8) & 0xFF;
        slot[2] = distance_mm & 0xFF;
        slot[3] = (distance_mm >> 8) & 0xFF;
        slot[4] = seen[i].arrow;
        slot[5] = (uint8_t)(int8_t)lround((std::max)(-127.0, (std::min)(127.0, seen[i].yaw_deg)));
    }
    for (int i = 1; i <= 20; i++) msg.bytes[21] += msg.bytes[i];
    // Messages can't overtake each other on the bus
    if (!in_flight.empty() && msg.arrive_time < in_flight.back().arrive_time) msg.arrive_time = in_flight.back().arrive_time;
    in_flight.push_back(msg);
}

// ------------------------------ referee -------------------------------------
// Clearance [m] between the robot's outline and a card (negative = overlap)
double cardClearance(const Marker &m) {
    double ux = -sin(m.normal), uy = cos(m.normal);       // along the card
    double best = 1e9;
    for (int k = 0; k <= 20; k++) {
        double s = -CARD_HALF + 2 * CARD_HALF * k / 20.0;
        double px = m.x + s * ux - x, py = m.y + s * uy - y;
        double fwd = px * cos(heading) + py * sin(heading);    // the point in the robot's frame
        double side = -px * sin(heading) + py * cos(heading);
        double cx = (fwd > 0) ? fwd - set.robot_front : -fwd - set.robot_back;
        double cy = fabs(side) - set.robot_half_width;
        double d = (cx > 0 || cy > 0) ? hypot((std::max)(cx, 0.0), (std::max)(cy, 0.0)) : (std::max)(cx, cy);
        best = (std::min)(best, d);
    }
    return best;
}

void referee(double time) {
    if (!end_reason.empty()) return;
    for (size_t j = 0; j < course.size(); j++) {
        double d = hypot(course[j].x - x, course[j].y - y);
        if ((int)j < path_length && d < 1.5 * FT) {
            if ((int)j == next_marker) {
                reach_times.push_back(time - set.go_time);
                next_marker++;
            } else if ((int)j > next_marker && end_reason.empty()) {
                end_reason = "skip";
                end_marker = j + 1;
                end_time = time - set.go_time;
            }
        }
        double c = cardClearance(course[j]);
        min_clearance = (std::min)(min_clearance, c);
        if (c < 0 && end_reason.empty()) {
            end_reason = "hit";
            end_marker = j + 1;
            end_time = time - set.go_time;
        }
    }
}

// ------------------------------ one time step -------------------------------
void step() {
    const double dt = STEP_US * 1e-6;
    now_us += STEP_US;
    double time = now_us * 1e-6;

    for (int i = 0; i < 2; i++) {
        double duty = pin_level[HW_EN_PIN] ? pwm_duty[HW_PWM_PIN[i]] / 255.0 : 0;
        double voltage = duty * set.battery_v;
        if (pin_level[HW_DIR_PIN[i]] != HW_FORWARD_LEVEL[i]) voltage = -voltage;
        double pushing = 0;
        if (fabs(voltage) > set.friction_v) pushing = voltage - copysign(set.friction_v, voltage);
        wheel_speed[i] += dt * set.motor_sigma * (set.motor_gain * pushing - wheel_speed[i]);
        wheel_angle[i] += dt * wheel_speed[i];
        if (fabs(wheel_speed[i]) > 0.05 && first_move_time < 0) first_move_time = time;
        long count_now = (long)floor(wheel_angle[i] * COUNTS_PER_RAD);
        while (encoder_count[i] != count_now) {
            int direction = (count_now > encoder_count[i]) ? 1 : -1;
            encoder_count[i] += direction;
            int a = !pin_level[HW_ENC_A_PIN[i]];
            pin_level[HW_ENC_A_PIN[i]] = a;
            pin_level[HW_ENC_B_PIN[i]] = (direction * HW_ENC_DIR[i] > 0) ? !a : a;
            if (pin_isr[HW_ENC_A_PIN[i]]) pin_isr[HW_ENC_A_PIN[i]]();
        }
    }
    double speed = set.wheel_radius * (wheel_speed[0] + wheel_speed[1]) / 2;
    double turn_rate = set.wheel_radius * (wheel_speed[1] - wheel_speed[0]) / set.wheel_base;
    x += dt * speed * cos(heading);
    y += dt * speed * sin(heading);
    heading += dt * turn_rate;
    if (now_us % 1000 == 0) referee(time);

    if (!go_sent && time >= set.go_time) {
        serial_in.push_back('g');
        go_sent = true;
    }
    if (time >= next_frame_time) {
        next_frame_time += set.frame_period;
        takeFrame(time);
    }
    if (set.i2c_lockups > 0 && next_lockup < 0) next_lockup = set.go_time + set.i2c_lockups;
    if (next_lockup > 0 && time >= next_lockup) {
        wire_locked = true;
        lockups++;
        next_lockup = time + set.i2c_lockups;
    }
    while (!in_flight.empty() && in_flight.front().arrive_time <= time) {
        if (wire_locked) {                    // lost, as on the robot
            in_flight.pop_front();
            continue;
        }
        memcpy(wire_buffer, in_flight.front().bytes, 22);
        wire_length = 22;
        wire_position = 0;
        in_flight.pop_front();
        if (wire_callback) wire_callback(wire_length);
    }
    if (trace_file && now_us % 20000 == 0) fprintf(trace_file, "%.2f,%.4f,%.4f,%.4f\n", time, x, y, heading);
}

bool readCourse(const std::string &path) {
    FILE *f = fopen(path.c_str(), "r");
    if (!f) return false;
    char line[256];
    while (fgets(line, sizeof(line), f)) {
        char kind[16], arrow[8];
        double a, b, c;
        if (sscanf(line, "%15s %lf %lf %lf %7s", kind, &a, &b, &c, arrow) >= 4) {
            if (!strcmp(kind, "start")) {
                start_x = a; start_y = b; start_heading = c * PI / 180;
            } else if (!strcmp(kind, "marker") || !strcmp(kind, "other")) {
                Marker m{a, b, c * PI / 180, arrow[0] == 'L' ? 1 : (arrow[0] == 'R' ? 2 : 3)};
                course.push_back(m);
                if (!strcmp(kind, "marker")) path_length++;
            }
        }
    }
    fclose(f);
    return path_length > 0;
}

}  // namespace sim

// ------------------------------ Arduino functions ---------------------------
unsigned long millis() { sim::step(); return sim::now_us / 1000; }
unsigned long micros() { return sim::now_us; }
void pinMode(int pin, int mode) { if (mode == INPUT_PULLUP) sim::pin_level[pin] = HIGH; }
void digitalWrite(int pin, int value) { sim::pin_level[pin] = value; }
int digitalRead(int pin) { return sim::pin_level[pin]; }
uint8_t readPortD() {
    uint8_t p = 0;
    for (int pin = 0; pin < 8; pin++) if (sim::pin_level[pin]) p |= 1 << pin;
    return p;
}
void analogWrite(int pin, int value) { sim::pwm_duty[pin] = constrain(value, 0, 255); }
void attachInterrupt(int pin, void (*isr)(), int) { sim::pin_isr[pin] = isr; }

SerialSim Serial;
int SerialSim::available() { return (int)sim::serial_in.size(); }
int SerialSim::read() {
    if (sim::serial_in.empty()) return -1;
    char c = sim::serial_in.front();
    sim::serial_in.pop_front();
    return c;
}
void SerialSim::print(const char *text) { for (const char *c = text; *c; c++) print(*c); }
void SerialSim::print(const __FlashStringHelper *text) { print(reinterpret_cast<const char *>(text)); }
void SerialSim::print(char c) {
    if (c != '\n') { sim::serial_line += c; return; }
    const std::string &l = sim::serial_line;
    if (l.rfind("Finished", 0) == 0) {
        sim::finished = true;
        size_t r = l.find("reason=");
        sim::sketch_reason = (r == std::string::npos) ? "?" : l.substr(r + 7);
        size_t k = l.find("markers=");
        if (k != std::string::npos) sim::sketch_markers = atoi(l.c_str() + k + 8);
    }
    if (l.rfind("# reached marker ", 0) == 0) {
        int k = atoi(l.c_str() + 17) - 1;                   // the sketch's count; the referee's marker
        if (k >= 0 && k < sim::path_length) {
            char d[16];
            snprintf(d, sizeof(d), "%s%.1f", sim::stop_distances.empty() ? "" : ",",
                     100 * hypot(sim::course[k].x - sim::x, sim::course[k].y - sim::y));
            sim::stop_distances += d;
        }
    }
    if (sim::serial_file) fprintf(sim::serial_file, "%.3f %s\n", sim::now_us * 1e-6, l.c_str());
    sim::serial_line.clear();
}
void SerialSim::print(int value) { print((long)value); }
void SerialSim::print(unsigned int value) { print((unsigned long)value); }
void SerialSim::print(long value) { print(std::to_string(value).c_str()); }
void SerialSim::print(unsigned long value) { print(std::to_string(value).c_str()); }
void SerialSim::print(double value, int digits) {
    char text[40];
    snprintf(text, sizeof(text), "%.*f", digits, value);
    print(text);
}

WireSim Wire;
void WireSim::onReceive(void (*callback)(int)) { sim::wire_callback = callback; }
int WireSim::available() { return sim::wire_length - sim::wire_position; }
int WireSim::read() { return sim::wire_buffer[sim::wire_position++]; }
void WireSim::end() {
    sim::wire_locked = false;
    sim::i2c_restarts_seen++;
}

// ------------------------------ the sketch ----------------------------------
#include SKETCH

// ------------------------------ main ----------------------------------------
// message=HEX: hand these bytes to the sketch's I2C receive code and print
// what readFrame() makes of them (a check of the message format, used by
// run_sim.py --message-test)
int checkMessage(const std::string &hex) {
    setup();
    sim::wire_length = 0;
    for (size_t i = 0; i + 1 < hex.size() && sim::wire_length < 32; i += 2)
        sim::wire_buffer[sim::wire_length++] = (uint8_t)strtol(hex.substr(i, 2).c_str(), nullptr, 16);
    sim::wire_position = 0;
    sim::wire_callback(sim::wire_length);
    FrameMsg m;
    if (!readFrame(m)) {
        printf("dropped\n");
        return 0;
    }
    printf("count=%d seq=%d", m.count, m.seq);
    for (int i = 0; i < MAX_SEEN; i++)
        printf(" m%d=%d,%u,%d,%d", i, m.m[i].angle_cdeg, m.m[i].distance_mm, m.m[i].arrow, m.m[i].yaw_deg);
    printf("\n");
    return 0;
}

int main(int argc, char **argv) {
    std::string message_hex;
    for (int a = 1; a < argc; a++) {
        std::string arg = argv[a];
        size_t eq = arg.find('=');
        std::string name = arg.substr(0, eq), value = (eq == std::string::npos) ? "" : arg.substr(eq + 1);
        bool known = false;
        if (name == "course") { sim::course_path = value; known = true; }
        if (name == "trace")  { sim::trace_path = value;  known = true; }
        if (name == "serial") { sim::serial_path = value; known = true; }
        if (name == "message") { message_hex = value; known = true; }
        for (const sim::Name &n : sim::NAMES) {
            if (name == n.name) { *n.value = atof(value.c_str()); known = true; }
        }
        if (!known || eq == std::string::npos) {
            fprintf(stderr, "unknown setting: %s\n", arg.c_str());
            return 2;
        }
    }
    if (!message_hex.empty()) return checkMessage(message_hex);
    if (!sim::readCourse(sim::course_path)) {
        fprintf(stderr, "can't read course file '%s'\n", sim::course_path.c_str());
        return 2;
    }
    if (!sim::trace_path.empty()) {
        sim::trace_file = fopen(sim::trace_path.c_str(), "w");
        if (sim::trace_file) fprintf(sim::trace_file, "time,x,y,heading\n");
    }
    if (!sim::serial_path.empty()) sim::serial_file = fopen(sim::serial_path.c_str(), "w");

    sim::rng.seed((unsigned)sim::set.seed);
    sim::x = sim::start_x;
    sim::y = sim::start_y;
    sim::heading = sim::start_heading;
    sim::pin_level[sim::HW_NSF_PIN] = HIGH;

    setup();
    double finish_time = -1;
    while (sim::now_us * 1e-6 < sim::set.max_time) {
        loop();
        double time = sim::now_us * 1e-6;
        if (sim::finished && finish_time < 0) finish_time = time;
        if (finish_time >= 0 && time > finish_time + 1.0) break;     // let it coast to a stop
        if (!sim::end_reason.empty()) break;
    }
    std::string end = sim::end_reason;
    if (end.empty()) end = sim::finished ? sim::sketch_reason : "timeout";
    std::string times;
    for (double tr : sim::reach_times) times += (times.empty() ? "" : ",") + std::to_string(tr).substr(0, 6);
    printf("reached=%d total=%d t_last=%.2f end=%s end_marker=%d end_time=%.2f sketch_markers=%d first_move=%.2f min_clear=%.3f stops=%s lockups=%d i2c_restarts=%d times=%s\n",
           sim::next_marker, sim::path_length,
           sim::reach_times.empty() ? -1.0 : sim::reach_times.back(), end.c_str(), sim::end_marker, sim::end_time,
           sim::sketch_markers,
           sim::first_move_time < 0 ? -1.0 : sim::first_move_time - sim::set.go_time, sim::min_clearance,
           sim::stop_distances.empty() ? "-" : sim::stop_distances.c_str(), sim::lockups, sim::i2c_restarts_seen,
           times.empty() ? "-" : times.c_str());
    if (sim::trace_file) fclose(sim::trace_file);
    if (sim::serial_file) fclose(sim::serial_file);
    return 0;
}
