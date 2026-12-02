/*
 * EENG350 Final Demo - Follow a path of ArUco markers.
 *
 * The robot waits for 'g' on the USB serial port (sent by run.py on the Pi).
 * Then, for each marker in the path:
 *   SEARCH    first marker only: turn counter-clockwise in 45 deg steps,
 *             looking while still, until a marker is seen
 *   FACE      turn toward it
 *   APPROACH  drive until the center of rotation is STOP_DISTANCE_FT from it,
 *             tallying the arrow beside it on the way
 *   READ      only if the arrow wasn't read: back up a little and look again
 *   TURN      turn toward where the next marker should be (left or right as
 *             the arrow says, aimed using the positions of the markers so far)
 *   LOOK      coast to a stop, look; if nothing, look 25 deg to each side;
 *             if still nothing, fall back to a counter-clockwise search
 * and stops (DONE) at a card with no arrow, after MAX_PATH markers, or when
 * nothing more can be found.
 *
 * The motion controller is Demo 1's (demo-1/control): distance rho and heading
 * phi each follow a trapezoidal reference with an outer PI position loop
 * around an inner speed loop. The marker handling is Demo 2's
 * (demo-2/control/beacon): every camera reading is turned into a heading and a
 * distance target in the encoders' own coordinates, matched with where the
 * robot was when the picture was taken (CAMERA_LATENCY_MS earlier). What is
 * new is everything needed to do that several times in a row: per-marker
 * state is reset for every leg, the robot keeps x/y odometry and a list of
 * the markers it has reached (so it never goes back to one), the Pi sends
 * every marker in view (not just one) and says when a card has no arrow.
 *
 * I2C message (Pi -> Arduino at address 0x08, see ../../README.md), 22 bytes,
 * multi-byte values little-endian, one per camera frame:
 *     byte 0      MARKER_MSG_ID (0x02)
 *     byte 1      count: markers in this frame, 0 to 3 (nearest first)
 *     byte 2      seq: frame counter, wraps at 256
 *     byte 3-20   3 slots of 6 bytes: angle_cdeg int16 (camera axis to marker,
 *                 0.01 deg, + = left), distance_mm uint16 (camera to marker
 *                 along the floor), arrow uint8 (0 unknown, 1 left, 2 right,
 *                 3 none: the card has no arrow), yaw_deg int8 (log only)
 *     byte 21     checksum: low byte of the sum of bytes 1 to 20
 * Bytes 1 to 20 are struct FrameMsg below. To change the message, change it
 * here, in vision/final.py (make_message), in
 * control/tests/marker_echo/marker_echo.ino and in the simulator's packer
 * (control/tests/host_sim/sim_main.cpp).
 *
 * Serial commands (115200 baud): g = go (starts a run from wherever the robot
 * is, also after DONE), s = stop.
 *
 * Hardware (same as Demo 2)
 *   Pololu dual MC33926 motor driver shield: pin 4 enable, pins 7/8 motor
 *   1/2 direction, pins 9/10 motor 1/2 PWM, pin 12 status flag.
 *   LEFT wheel:  motor on M2 (pins 8/10), encoder A -> pin 2, B -> pin 6
 *   RIGHT wheel: motor on M1 (pins 7/9),  encoder A -> pin 3, B -> pin 5
 *   Raspberry Pi GPIO2 (SDA) -> A4, GPIO3 (SCL) -> A5, GND -> GND
 */

#include <Wire.h>

// ------------------------------ the run -------------------------------------
const bool  WAIT_FOR_GO      = true;     // true: start on 'g' over USB serial. false: START_DELAY_S after reset
const float START_DELAY_S    = 0.2;      // only when WAIT_FOR_GO is false
const float STOP_DISTANCE_FT = 1.0;      // stop with the center of rotation this far from each marker (must be < 1.5).
                                         // The front of the robot (the camera lens) is 13 cm ahead of the center
const int   MIN_PATH         = 5;        // the rules: 5 to 8 markers. A card with no arrow only ends
const int   MAX_PATH         = 8;        // the run from the MIN_PATH-th marker on; the run always ends at MAX_PATH
const int   SEARCH_DIRECTION = 1;        // search turning counter-clockwise (+1), as the rules ask
const int   DEFAULT_TURN     = 1;        // turn to make if the arrow can't be read at all: +1 left, -1 right

// ------------------------------ camera --------------------------------------
const float CAMERA_OFFSET_M = 0.13;      // lens ahead of the line between the wheels (measured)
const float CAMERA_SIDE_M   = 0.0;       // lens to the left of the center line (negative = right)
// How old a reading is when it gets here (exposure + processing + I2C),
// measured about 350 ms with demo2.py on the robot (Nov 12)
const unsigned long CAMERA_LATENCY_MS = 350;
// A reading is ignored if the robot turned faster than this at any time
// between just before the picture was taken and now: paired with the wrong
// heading it would point the robot the wrong way
const float SIGHTING_MAX_TURN = 0.3;     // rad/s

// ------------------------------ looking for markers -------------------------
// Every look happens with the robot still: the camera can't see the marker
// while the robot turns. A look starts once the robot has been still (turning
// slower than STILL_RATE) and lasts the camera delay plus LOOK_S, so it gets
// LOOK_S worth of pictures taken while still.
const float STILL_RATE      = 0.1;       // rad/s
const float LOOK_S          = 0.45;      // s of still pictures per look
const float HOLD_TIMEOUT_S  = 1.5;       // look anyway if the robot isn't still this long after stopping
const float SEARCH_PHI_DOT  = 4.5;       // rad/s, turning between looks (search and sweeps)
const float SEARCH_PHI_ACCEL = 18.0;     // rad/s^2: a 45 deg step takes about 0.42 s
const float SEARCH_STEP_DEG = 45.0;      // the camera sees about 58 deg, so 45 deg steps overlap
const float SETTLE_DEG      = 5.0;       // a step counts as done within this of its heading
const float SWEEP_DEG       = 25.0;      // after a turn: look at the aim, then this far to each side
const float AIM_LEG_FT      = 3.5;       // aim the turn at a point this far past the marker (see TURN)
const float COAST_RATE      = 0.2;       // rad/s: after a turn, coast with the motors off until this slow
const float COAST_MAX_S     = 0.5;
const int   FALLBACK_STEPS  = 16;        // a lost search after the first marker gives up after 2 turns

// Which markers may be chosen as the next one. The rules promise the next
// marker is under 5 ft away and every other one in view over 5 ft.
const float MIN_ACCEPT_M    = 0.15;      // closer than STOP_DISTANCE + this: the marker just reached
const float MAX_RANGE_FT    = 5.1;       // farther (center of rotation to marker) is not the next one.
                                         // 0.1 ft for the camera's distance error
const float VISITED_M       = 0.4;       // a marker this close to one already reached is that one again
// While turning to it and driving at it, a reading belongs to the chosen
// marker if it agrees with it this well (other markers are ignored)
const float ASSOC_DEG       = 10.0;
const float ASSOC_M         = 0.4;

// ------------------------------ at the marker -------------------------------
const float FACE_TOL_DEG    = 5.0;       // start driving once the marker is this close to straight ahead
const float FACE_RATE       = 0.15;      // ... and the turn has slowed to this [rad/s]
const float MARKER_LOST_S   = 1.5;       // facing where the marker was and not seen for this long: look again
const float ARRIVE_TOL_M    = 0.02;      // arrived when this close to the stop point
const float ARRIVE_SPEED    = 0.02;      // ... and the reference has slowed to this [m/s]
const int   ARROW_MIN_VOTES = 3;         // left/right readings, one net of the other, to believe the arrow
const int   NONE_MIN_VOTES  = 6;         // "no arrow" readings to believe the path ends here
const float READ_BACKUP_M   = 0.25;      // arrow unknown at the stop: back up this far (the marker drops
                                         // out of the bottom of the picture closer than ~0.3 m) and look again
const float READ_LOOK_S     = 0.8;
const float TURN_DONE_TOL_DEG = 10.0;    // the turn ends this close to its target; the robot coasts the rest
// While turning at the marker, also back up to this far behind the stop
// point (taking back any overshoot). The next marker is along the line of
// this card, so the robot drives off past its edge: this is the clearance
const float TURN_BACKUP_M   = 0.10;      // (while it turns, so no extra time; more backs into the card before on short legs)
// Each reading of the chosen marker moves its estimated position this
// fraction of the way to the new reading (averaging out the camera's noise)
const float MARKER_SMOOTH   = 0.35;

// ------------------------------ robot ---------------------------------------
const float WHEEL_RADIUS_M = 0.0725;     // r
const float WHEEL_BASE_M   = 0.35;       // d, between the wheel contact points
const float COUNTS_PER_REV = 1600.0;
// {left, right}. MOTOR_SIGN: flip if a positive voltage turns that wheel
// backward. ENC_SIGN: flip if that wheel's count goes down rolling forward.
const int MOTOR_SIGN[2] = {-1, 1};
const int ENC_SIGN[2]   = {1, -1};

// ------------------------------ controller (Demo 1 and 2) -------------------
const float K_rho = 0.0825;              // (m/s) per V of Vbar
const float K_phi = 0.471;               // (rad/s) per V of dVa
const float V_STATIC = 0.5;              // V, static friction
const float Kp_rho_dot = 48.0;           // V per m/s
const float Kp_phi_dot = 8.5;            // V per rad/s
const float Kp_rho = 3.0;                // (m/s) per m
const float Ki_rho = 2.0;                // (m/s) per m*s
const float Kp_phi = 4.0;                // (rad/s) per rad
const float Ki_phi = 2.0;                // (rad/s) per rad*s
const float RHO_DOT_LIMIT = 1.125;       // limit on rho_dot_d [m/s], 1.5 x MAX_RHO_DOT
const float PHI_DOT_LIMIT = 6.75;        // limit on phi_dot_d [rad/s], 1.5 x SEARCH_PHI_DOT
// Reference profiles (Demo 2's final speeds)
const float MAX_RHO_DOT = 0.75;          // m/s
const float RHO_ACCEL   = 1.35;          // m/s^2
const float MAX_PHI_DOT = 2.25;          // rad/s, turning to face a marker and the turn at a marker
const float PHI_ACCEL   = 4.5;           // rad/s^2
const float MAX_VOLTAGE = 6.0;           // V, cap on each wheel
const float RHO_TOL = 0.003;             // m, deadband
const float PHI_TOL = 0.017;             // rad, deadband
const float SETTLE_TIMEOUT_S = 3.0;      // a turn ends this long after its reference, whatever the robot does
const float Battery_Voltage = 8.0;
const unsigned long desired_Ts_ms = 10;
const unsigned int PRINT_EVERY = 3;      // a data line every this many samples (30 ms)
// ----------------------------------------------------------------------------

// ------------------------------ message from the Pi -------------------------
const uint8_t I2C_ADDRESS   = 0x08;
const uint8_t MARKER_MSG_ID = 0x02;
const uint8_t ARROW_UNKNOWN = 0, ARROW_LEFT = 1, ARROW_RIGHT = 2, ARROW_NONE = 3;
const uint8_t MAX_SEEN = 3;

struct __attribute__((packed)) Seen {
    int16_t  angle_cdeg;    // camera axis to marker [0.01 deg], positive = left
    uint16_t distance_mm;   // camera to marker along the floor [mm]
    uint8_t  arrow;         // ARROW_UNKNOWN, ARROW_LEFT, ARROW_RIGHT or ARROW_NONE
    int8_t   yaw_deg;       // card yaw, for the log only
};
struct __attribute__((packed)) FrameMsg {
    uint8_t count;          // markers in m[], nearest first
    uint8_t seq;            // frame counter
    Seen    m[MAX_SEEN];
};
const uint8_t MSG_LENGTH = sizeof(FrameMsg) + 2;   // + ID byte + checksum = 22

// (Types used by functions are defined above the first function: the Arduino
// build puts its function prototypes there.)
struct Profile {
    float pos;   // reference position
    float vel;   // reference speed (feedforward)
};
struct Candidate {          // one reading, in odometry coordinates
    float phi;              // heading that points the robot at it
    float range;            // center of rotation to marker [m]
    float rho_stop;         // rho at which the robot is STOP_DISTANCE from it
    float wx, wy;           // where it is [m]
    uint8_t arrow;
};
enum Stage { WAIT, SEARCH, FACE, APPROACH, READ, TURN, LOOK, DONE };   // printed as 0 to 7
enum LookState { MOVING, HOLDING, LOOKING, COASTING };

volatile uint8_t rx_payload[sizeof(FrameMsg)];      // newest valid message
volatile bool rx_new = false;

// Called (inside an interrupt) when the Pi writes. Keeps the message only if
// its length, ID and checksum are right.
void receiveEvent(int) {
    uint8_t buf[MSG_LENGTH];
    uint8_t n = 0;
    while (Wire.available()) {
        uint8_t c = Wire.read();
        if (n < MSG_LENGTH) buf[n] = c;
        if (n < 255) n++;
    }
    if (n != MSG_LENGTH || buf[0] != MARKER_MSG_ID) return;
    uint8_t sum = 0;
    for (uint8_t i = 1; i < MSG_LENGTH - 1; i++) sum += buf[i];
    if (sum != buf[MSG_LENGTH - 1]) return;
    for (uint8_t i = 0; i < sizeof(FrameMsg); i++) rx_payload[i] = buf[i + 1];
    rx_new = true;
}

// Copies the newest message into m. False if nothing new has arrived.
bool readFrame(FrameMsg &m) {
    noInterrupts();
    bool fresh = rx_new;
    rx_new = false;
    if (fresh) memcpy(&m, (const void *)rx_payload, sizeof(FrameMsg));
    interrupts();
    return fresh;
}

// ------------------------------ pins, encoders, motors ----------------------
const float FT = 0.3048;
const float DEG = PI / 180.0;
const float STOP_DISTANCE_M = STOP_DISTANCE_FT * FT;

const int EN_PIN       = 4;
const int DIR_PIN[2]   = {8, 7};    // left motor is on M2, right on M1
const int PWM_PIN[2]   = {10, 9};
const int ENC_A_PIN[2] = {2, 3};
const int ENC_B_PIN[2] = {6, 5};

volatile long count[2] = {0, 0};

// Channels A and B are read together in one instruction (PIND: pins 0 to 7,
// which all four encoder pins are on). Two digitalRead() calls lost counts on
// the left wheel turning forward (Nov 12 turn test).
void encoder1ISR() {
    uint8_t p = PIND;
    if (((p >> ENC_A_PIN[0]) & 1) != ((p >> ENC_B_PIN[0]) & 1)) count[0] += ENC_SIGN[0];
    else                                                        count[0] -= ENC_SIGN[0];
}
void encoder2ISR() {
    uint8_t p = PIND;
    if (((p >> ENC_A_PIN[1]) & 1) != ((p >> ENC_B_PIN[1]) & 1)) count[1] += ENC_SIGN[1];
    else                                                        count[1] -= ENC_SIGN[1];
}

long readCount(int i) {
    noInterrupts();
    long c = count[i];
    interrupts();
    return c;
}

float wheelAngle(int i) {
    return 2 * PI * (float)readCount(i) / COUNTS_PER_REV;
}

void applyVoltage(int i, float Voltage) {
    digitalWrite(DIR_PIN[i], (MOTOR_SIGN[i] * Voltage > 0) ? HIGH : LOW);
    float PWM = 255.0 * fabs(Voltage) / Battery_Voltage;
    analogWrite(PWM_PIN[i], min(PWM, 255.0));
}

// Trapezoidal reference (Demo 2): pos moves toward target with speed at most
// vmax and acceleration at most amax, slowing in time to stop on it. If the
// target jumps closer than it can stop, it brakes, runs past and comes back.
void stepProfile(Profile &p, float target, float vmax, float amax, float dt) {
    float remaining = target - p.pos;
    float dir = (remaining >= 0) ? 1.0 : -1.0;
    float v_want = dir * min(vmax, sqrt(2 * amax * fabs(remaining)));
    p.vel += constrain(v_want - p.vel, -amax * dt, amax * dt);
    p.pos += p.vel * dt;
    if ((target - p.pos) * dir <= 0 && fabs(p.vel) <= 4 * amax * dt) {
        p.pos = target;
        p.vel = 0;
    }
}

bool profileDone(const Profile &p, float target) {
    return p.pos == target && p.vel == 0;
}

// Angle a, moved by whole turns into -PI..PI
float wrapPi(float a) {
    while (a > PI)  a -= 2 * PI;
    while (a < -PI) a += 2 * PI;
    return a;
}

// ------------------------------ state ---------------------------------------
Stage stage = WAIT;
LookState look_state = MOVING;

// Odometry
float rho = 0, phi = 0, x = 0, y = 0;
float prev_rho = 0, prev_phi = 0;
const int HISTORY_LEN = 48;             // samples; must be more than CAMERA_LATENCY_MS / 10 + 5
const int LATENCY_SAMPLES = min((int)(CAMERA_LATENCY_MS / desired_Ts_ms), HISTORY_LEN - 1);
float rho_history[HISTORY_LEN], phi_history[HISTORY_LEN];
int history_head = 0;

// Controller
Profile rho_prof = {0, 0}, phi_prof = {0, 0};
float rho_target = 0, phi_target = 0;
float integral_rho = 0, integral_phi = 0;
float profile_done_time = -1;

// The path so far
int reached = 0;                        // markers reached
float visited_x[MAX_PATH], visited_y[MAX_PATH];
float from_x = 0, from_y = 0;           // where the robot stopped (or started): the rules' 5 ft are from here

// The current leg
float marker_phi = 0, marker_rho = 0;   // the chosen marker, in odometry coordinates
float last_seen_time = -1;
uint8_t votes_left = 0, votes_right = 0, votes_none = 0;
float arrived_time = -1;
bool near_printed = false, read_done = false;
int turn_dir = 0;                       // +1 left, -1 right: the turn at the marker just reached
float aim_phi = 0;                      // where the next marker should be
int look_idx = 0;                       // 0 = at the aim, 1 and 2 = to each side
int search_steps = 0;
bool fallback = false;                  // searching because the look after a turn found nothing

// Looking
float look_since = -1, look_end = -1;
int frames_in_run = 0;
uint8_t last_count = 0;
float cam_angle_deg = 0, cam_distance_m = 0;

float run_start = 0;                    // time of the go

// The Pi sends a message every camera frame (about 20 a second), even with
// no marker in view. If none gets through for I2C_SILENT_S, the Arduino's
// I2C hardware has locked up (seen on the robot Dec 2: after that, nothing
// got through until a reset, and the robot searched forever while the
// camera could see the marker). Restarting I2C clears it.
const float I2C_SILENT_S = 0.5;
float last_message_time = 0;
unsigned int i2c_restarts = 0;
bool finished = false;
unsigned int pass_count = 0;

// The driver pulls its status flag LOW on a fault (overcurrent, short,
// overheating, low battery). Toggling enable clears it. Repeated faults mean
// the cause is still there, so after MAX_FAULTS within FAULT_MEMORY_S of each
// other the motors are left off.
const int NSF_PIN = 12;
const unsigned int MAX_FAULTS = 5;
const float FAULT_MEMORY_S = 10.0;
unsigned int fault_count = 0;
float last_fault = -100;

unsigned long next_ms;
unsigned long start_us, last_us;

float now_s() {
    return (micros() - start_us) * 1e-6;
}

void checkDriverFault(float t) {
    if (fault_count > 0 && fault_count < MAX_FAULTS && t - last_fault > FAULT_MEMORY_S) fault_count = 0;
    if (fault_count >= MAX_FAULTS) return;          // given up, motors stay off
    if (digitalRead(NSF_PIN) == HIGH) return;
    fault_count++;
    last_fault = t;
    digitalWrite(EN_PIN, LOW);
    Serial.print(F("# driver fault "));
    Serial.print(fault_count);
    if (fault_count >= MAX_FAULTS) {
        Serial.println(F(", too many: motors left off, check the battery"));
        return;
    }
    delayMicroseconds(10);
    digitalWrite(EN_PIN, HIGH);
    Serial.println(F(", cleared"));
}

// True if the robot turned faster than max_rate at any time from 50 ms
// before the newest picture was taken until now (in 50 ms steps)
bool turnedSinceLastPicture(float max_rate) {
    const int STEP = 5;
    const float max_change = max_rate * STEP * desired_Ts_ms / 1000.0;
    for (int k = 0; k + STEP <= LATENCY_SAMPLES + STEP; k++) {
        int a = (history_head + HISTORY_LEN - k) % HISTORY_LEN;
        int b = (history_head + HISTORY_LEN - k - STEP) % HISTORY_LEN;
        if (fabs(phi_history[a] - phi_history[b]) > max_change) return true;
    }
    return false;
}

// True if over the last 50 ms the robot turned slower than rate and hardly moved
bool stillNow(float rate) {
    int b = (history_head + HISTORY_LEN - 5) % HISTORY_LEN;
    return fabs(phi_history[history_head] - phi_history[b]) < rate * 0.05 &&
           fabs(rho_history[history_head] - rho_history[b]) < 0.005;
}

// A reading in odometry coordinates, matched with where the robot was when
// the picture was taken
Candidate toOdometry(const Seen &s) {
    Candidate c;
    float angle = s.angle_cdeg / 100.0 * DEG;
    float d = s.distance_mm / 1000.0;
    float mx = CAMERA_OFFSET_M + d * cos(angle);    // from the center of rotation: x ahead, y left
    float my = CAMERA_SIDE_M + d * sin(angle);
    int then = (history_head + HISTORY_LEN - LATENCY_SAMPLES) % HISTORY_LEN;
    c.phi = phi_history[then] + atan2(my, mx);
    c.range = sqrt(mx * mx + my * my);
    c.rho_stop = rho_history[then] + c.range - STOP_DISTANCE_M;
    // Where the robot was then: back along its heading by what it has driven since
    float driven = rho - rho_history[then];
    c.wx = x - driven * cos(phi) + c.range * cos(c.phi);
    c.wy = y - driven * sin(phi) + c.range * sin(c.phi);
    c.arrow = s.arrow;
    return c;
}

// How far c is from where the robot stopped at the last marker (or started).
// The robot backs up while it turns, but the rules' promise (next marker
// under 5 ft, others over) is about the place it stopped
float fromStop(const Candidate &c) {
    return hypot(c.wx - from_x, c.wy - from_y);
}

// May c be chosen as the next marker?
bool acceptable(const Candidate &c) {
    if (c.range < STOP_DISTANCE_M + MIN_ACCEPT_M || fromStop(c) > MAX_RANGE_FT * FT) return false;
    for (int i = 0; i < reached; i++) {
        if (hypot(c.wx - visited_x[i], c.wy - visited_y[i]) < VISITED_M) return false;
    }
    return true;
}

// Is c the marker the robot is turning to or driving at?
bool associated(const Candidate &c) {
    return fabs(wrapPi(c.phi - marker_phi)) < ASSOC_DEG * DEG && fabs(c.rho_stop - marker_rho) < ASSOC_M;
}

void vote(uint8_t arrow) {
    if (arrow == ARROW_LEFT  && votes_left  < 255) votes_left++;
    if (arrow == ARROW_RIGHT && votes_right < 255) votes_right++;
    if (arrow == ARROW_NONE  && votes_none  < 255) votes_none++;
}

// Stay where the robot is: references on the current position, integrals cleared
void holdHere() {
    phi_target = phi;
    phi_prof.pos = phi;
    phi_prof.vel = 0;
    rho_target = rho;
    rho_prof.pos = rho;
    rho_prof.vel = 0;
    integral_rho = 0;
    integral_phi = 0;
}

void startStage(Stage s) {
    stage = s;
    profile_done_time = -1;
    look_state = MOVING;
}

void printEvent(const __FlashStringHelper *what, float t) {
    Serial.print(F("# "));
    Serial.print(what);
    Serial.print(F(" marker "));
    Serial.print(reached + 1);
    Serial.print(F(" t="));
    Serial.println(t - run_start, 2);
}

// A new marker has been chosen: reset everything about the leg
void startLeg(const Candidate &c, float t) {
    marker_phi = c.phi;
    marker_rho = c.rho_stop;
    last_seen_time = t;
    votes_left = votes_right = votes_none = 0;
    vote(c.arrow);
    arrived_time = -1;
    near_printed = false;
    read_done = false;
    fallback = false;
    look_idx = 0;
    search_steps = 0;
    holdHere();
    phi_target = marker_phi;
    startStage(FACE);
    printEvent(F("leg to"), t);
}

void finish(const __FlashStringHelper *reason, float t) {
    startStage(DONE);
    holdHere();
    Serial.print(F("Finished markers="));
    Serial.print(reached);
    Serial.print(F(" t="));
    Serial.print(t - run_start, 2);
    Serial.print(F(" reason="));
    Serial.println(reason);
    finished = true;
}

void beginRun(float t) {
    noInterrupts();
    count[0] = 0;
    count[1] = 0;
    interrupts();
    rho = phi = x = y = prev_rho = prev_phi = 0;
    from_x = from_y = 0;
    for (int i = 0; i < HISTORY_LEN; i++) {
        rho_history[i] = 0;
        phi_history[i] = 0;
    }
    rho_prof.pos = rho_prof.vel = phi_prof.pos = phi_prof.vel = 0;
    holdHere();
    reached = 0;
    turn_dir = 0;
    fallback = false;
    search_steps = 0;
    frames_in_run = 0;
    run_start = t;
    finished = false;
    startStage(SEARCH);
    Serial.println(F("# go"));
}

// The look machinery used by SEARCH, LOOK and READ. Call every sample. The
// robot first finishes the move to phi_target/rho_target (MOVING), holds where
// it is (HOLDING) until it is still, then looks for the camera delay plus
// look_s (LOOKING). Returns true once, when the look is over.
bool lookStep(float t, float look_s) {
    if (look_state == COASTING) {
        if (stillNow(COAST_RATE) || t - look_since > COAST_MAX_S) {
            holdHere();
            look_state = HOLDING;
            look_since = t;
        }
        return false;
    }
    if (look_state == MOVING) {
        bool there = profileDone(phi_prof, phi_target) && profileDone(rho_prof, rho_target) &&
                     fabs(phi_target - phi) < SETTLE_DEG * DEG;
        bool stuck = profile_done_time >= 0 && t - profile_done_time > 1.0;
        if (there || stuck) {
            holdHere();
            look_state = HOLDING;
            look_since = t;
        }
        return false;
    }
    if (look_state == HOLDING) {
        if (stillNow(STILL_RATE) || t - look_since > HOLD_TIMEOUT_S) {
            look_state = LOOKING;
            look_end = t + CAMERA_LATENCY_MS / 1000.0 + look_s;
        }
        return false;
    }
    if (t >= look_end) {
        look_state = MOVING;
        return true;
    }
    return false;
}

// At the marker: turn, read again, or finish
void decide(float t) {
    int net = (int)votes_left - (int)votes_right;
    int turn = 0;
    if (abs(net) >= ARROW_MIN_VOTES) {
        turn = (net > 0) ? 1 : -1;
    } else if (reached >= MIN_PATH && votes_none >= NONE_MIN_VOTES && votes_left + votes_right <= 1) {
        finish(F("final"), t);
        return;
    } else if (reached >= MAX_PATH) {
        finish(F("max"), t);
        return;
    } else if (!read_done) {
        read_done = true;
        holdHere();
        rho_target = rho - READ_BACKUP_M;
        startStage(READ);
        printEvent(F("reading arrow at"), t);
        return;
    } else {
        turn = (net != 0) ? ((net > 0) ? 1 : -1) : DEFAULT_TURN;
        printEvent(F("arrow unsure, guessing at"), t);
    }

    // Aim at a point AIM_LEG_FT along the perpendicular from this marker to
    // the line the path came in on, so the next marker sits near the middle of
    // the picture whatever the leg lengths (turning 90 deg from the heading
    // that faced this marker can put it outside the field of view)
    turn_dir = turn;
    float mk_x = visited_x[reached - 1], mk_y = visited_y[reached - 1];
    float course = marker_phi;
    if (reached >= 2) course = atan2(mk_y - visited_y[reached - 2], mk_x - visited_x[reached - 2]);
    float perp = course + turn * PI / 2;
    float ax = mk_x + AIM_LEG_FT * FT * cos(perp);
    float ay = mk_y + AIM_LEG_FT * FT * sin(perp);
    float rel = wrapPi(atan2(ay - y, ax - x) - phi);
    if (rel * turn < 30 * DEG) rel = turn * PI / 2;     // odd geometry: plain 90 deg turn
    aim_phi = phi + rel;
    holdHere();
    phi_target = aim_phi;
    rho_target = min(rho, marker_rho - TURN_BACKUP_M);
    startStage(TURN);
    Serial.print(F("# turning "));
    Serial.print(turn > 0 ? F("left ") : F("right "));
    Serial.print(rel / DEG, 1);
    Serial.print(F(" deg, votes L/R/N "));
    Serial.print(votes_left);
    Serial.print('/');
    Serial.print(votes_right);
    Serial.print('/');
    Serial.println(votes_none);
}

void arrive(float t) {
    // Where the marker is: ahead along its heading, the rest of the way plus the stop distance
    float ahead = marker_rho - rho + STOP_DISTANCE_M;
    visited_x[reached] = x + ahead * cos(marker_phi);
    visited_y[reached] = y + ahead * sin(marker_phi);
    from_x = x;
    from_y = y;
    reached++;
    arrived_time = t;
    Serial.print(F("# reached marker "));
    Serial.print(reached);
    Serial.print(F(" t="));
    Serial.print(t - run_start, 2);
    Serial.print(F(" past stop point "));
    Serial.print((rho - marker_rho) * 100, 1);
    Serial.print(F(" cm, votes L/R/N "));
    Serial.print(votes_left);
    Serial.print('/');
    Serial.print(votes_right);
    Serial.print('/');
    Serial.println(votes_none);
}

// I2C slave with the internal 5 V pull-ups off (the Pi has its own)
void startI2C() {
    Wire.begin(I2C_ADDRESS);
    digitalWrite(SDA, LOW);
    digitalWrite(SCL, LOW);
    Wire.onReceive(receiveEvent);
}

// No message from the Pi for I2C_SILENT_S: turn the I2C hardware off and on
void checkI2C(float t) {
    if (t - last_message_time < I2C_SILENT_S) return;
    Wire.end();
    startI2C();
    i2c_restarts++;
    last_message_time = t;              // give it another I2C_SILENT_S
    if (stage != WAIT && stage != DONE) {
        Serial.print(F("# no camera messages for "));
        Serial.print(I2C_SILENT_S, 1);
        Serial.print(F(" s, restarted I2C (restart "));
        Serial.print(i2c_restarts);
        Serial.println(')');
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(EN_PIN, OUTPUT);
    digitalWrite(EN_PIN, HIGH);
    pinMode(NSF_PIN, INPUT_PULLUP);
    for (int i = 0; i < 2; i++) {
        pinMode(DIR_PIN[i], OUTPUT);
        pinMode(PWM_PIN[i], OUTPUT);
        pinMode(ENC_A_PIN[i], INPUT_PULLUP);
        pinMode(ENC_B_PIN[i], INPUT_PULLUP);
        analogWrite(PWM_PIN[i], 0);
    }
    attachInterrupt(digitalPinToInterrupt(ENC_A_PIN[0]), encoder1ISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_A_PIN[1]), encoder2ISR, CHANGE);

    startI2C();

    for (int i = 0; i < HISTORY_LEN; i++) {
        rho_history[i] = 0;
        phi_history[i] = 0;
    }
    Serial.print(F("# final demo  MOTOR_SIGN "));
    Serial.print(MOTOR_SIGN[0]);
    Serial.print(' ');
    Serial.print(MOTOR_SIGN[1]);
    Serial.print(F("  ENC_SIGN "));
    Serial.print(ENC_SIGN[0]);
    Serial.print(' ');
    Serial.println(ENC_SIGN[1]);
    Serial.println(F("# time stage reached rho_ref rho phi_ref phi VL VR x y markers_in_frame votesL votesR votesN cam_angle cam_dist seen_age"));
    Serial.println(F("Ready!"));
    start_us = micros();
    last_us = start_us;
    next_ms = millis() + desired_Ts_ms;
}

void loop() {
    while (millis() < next_ms) { }
    next_ms += desired_Ts_ms;
    unsigned long now_us = micros();
    float dt = (now_us - last_us) * 1e-6;
    float t = (now_us - start_us) * 1e-6;
    last_us = now_us;
    checkDriverFault(t);

    // ---- Commands from the Pi over USB ----
    while (Serial.available()) {
        char c = Serial.read();
        if (c == 'g' && (stage == WAIT || stage == DONE)) beginRun(t);
        if (c == 's' && stage != WAIT && stage != DONE) finish(F("stopped"), t);
    }
    if (stage == WAIT && !WAIT_FOR_GO && t >= START_DELAY_S) beginRun(t);

    // ---- Odometry ----
    float thetaL = wheelAngle(0);
    float thetaR = wheelAngle(1);
    rho = WHEEL_RADIUS_M * (thetaL + thetaR) / 2;
    phi = WHEEL_RADIUS_M * (thetaR - thetaL) / WHEEL_BASE_M;
    float drho = rho - prev_rho;
    float mid = (phi + prev_phi) / 2;
    x += drho * cos(mid);
    y += drho * sin(mid);
    float rho_dot = drho / dt;
    float phi_dot = (phi - prev_phi) / dt;
    prev_rho = rho;
    prev_phi = phi;
    history_head = (history_head + 1) % HISTORY_LEN;
    rho_history[history_head] = rho;
    phi_history[history_head] = phi;

    // ---- Camera ----
    // Readings from pictures taken while turning are ignored (paired with the
    // wrong heading). Of the rest: while choosing a marker (SEARCH, LOOK) the
    // nearest acceptable one is chosen; while going to one (FACE, APPROACH,
    // READ) only readings that agree with it count.
    FrameMsg frame;
    bool fresh = readFrame(frame);
    if (fresh) last_message_time = t;
    checkI2C(t);
    bool chose = false;
    Candidate best;
    if (fresh) {
        frames_in_run++;
        last_count = min(frame.count, MAX_SEEN);
        if (last_count > 0) {
            cam_angle_deg = frame.m[0].angle_cdeg / 100.0;
            cam_distance_m = frame.m[0].distance_mm / 1000.0;
        }
        bool usable = !turnedSinceLastPicture(SIGHTING_MAX_TURN);
        for (uint8_t i = 0; usable && i < last_count; i++) {
            Candidate c = toOdometry(frame.m[i]);
            if (stage == SEARCH || stage == LOOK) {
                if (acceptable(c) && (!chose || fromStop(c) < fromStop(best))) {
                    best = c;
                    chose = true;
                }
            } else if ((stage == FACE || stage == APPROACH || stage == READ) && associated(c)) {
                vote(c.arrow);
                last_seen_time = t;
                if (stage == FACE || (stage == APPROACH && arrived_time < 0)) {
                    marker_phi += MARKER_SMOOTH * wrapPi(c.phi - marker_phi);
                    marker_rho += MARKER_SMOOTH * (c.rho_stop - marker_rho);
                }
                break;
            }
        }
    }

    // ---- Stages ----
    float phi_speed = MAX_PHI_DOT, phi_accel = PHI_ACCEL;
    bool motors_off = (stage == WAIT || stage == DONE);

    if (stage == SEARCH) {
        phi_speed = SEARCH_PHI_DOT;
        phi_accel = SEARCH_PHI_ACCEL;
        if (chose) {
            startLeg(best, t);
        } else {
            float look_s = (fallback && search_steps >= FALLBACK_STEPS / 2) ? 2 * LOOK_S : LOOK_S;
            if (lookStep(t, look_s)) {
                search_steps++;
                if (reached > 0 && search_steps > FALLBACK_STEPS) {
                    finish(F("lost"), t);
                } else {
                    phi_target = phi + SEARCH_DIRECTION * SEARCH_STEP_DEG * DEG;
                }
            }
        }
    }

    if (stage == LOOK) {
        phi_speed = SEARCH_PHI_DOT;
        phi_accel = SEARCH_PHI_ACCEL;
        if (look_state == COASTING) motors_off = true;
        if (chose) {
            startLeg(best, t);
        } else if (lookStep(t, LOOK_S)) {
            look_idx++;
            if (look_idx <= 2) {
                // 1: toward the side of the marker just left (short legs put the next one there), 2: the other side
                float side = (look_idx == 1) ? -turn_dir : turn_dir;
                phi_target = aim_phi + side * SWEEP_DEG * DEG;
            } else {
                printEvent(F("nothing in view, searching for"), t);
                fallback = true;
                search_steps = 0;
                startStage(SEARCH);
                phi_target = phi + SEARCH_DIRECTION * SEARCH_STEP_DEG * DEG;
            }
        }
    }

    if (stage == FACE) {
        phi_target = marker_phi;
        if (fabs(phi_target - phi) < FACE_TOL_DEG * DEG && fabs(phi_prof.vel) < FACE_RATE) {
            startStage(APPROACH);
            // Never ask the robot to back up (the marker can already be closer than the stop point)
            rho_target = max(marker_rho, rho_prof.pos);
        } else if (profileDone(phi_prof, phi_target) && t - last_seen_time > MARKER_LOST_S) {
            printEvent(F("lost sight of"), t);
            if (reached == 0) {
                startStage(SEARCH);
            } else {
                startStage(LOOK);              // the same look and sweep around aim_phi as after the turn
                look_idx = 0;
                phi_target = aim_phi;
            }
        }
    }

    if (stage == APPROACH && arrived_time < 0) {
        phi_target = marker_phi;
        // Every new reading refines the stop point, but never behind where the
        // robot can still brake. The braking point is taken one step short:
        // a target exactly on it asks for exactly the present speed, so the
        // reference would never slow down (it ran on into the card in the simulator)
        float v = rho_prof.vel;
        float stop_point = rho_prof.pos + v * fabs(v) / (2 * RHO_ACCEL) - v * desired_Ts_ms / 1000.0;
        rho_target = max(marker_rho, stop_point);
        if (!near_printed && marker_rho - rho + STOP_DISTANCE_M < 1.5 * FT) {
            near_printed = true;
            printEvent(F("within 1.5 ft of"), t);
        }
        if (fabs(rho_target - rho) < ARRIVE_TOL_M && fabs(rho_prof.vel) < ARRIVE_SPEED) {
            arrive(t);
            decide(t);
        }
    }

    if (stage == READ) {
        if (lookStep(t, READ_LOOK_S)) decide(t);
    }

    bool stop_now = false;

    // ---- Controller (Demo 1) ----
    float VL = 0, VR = 0;
    if (!motors_off) {
        stepProfile(rho_prof, rho_target, MAX_RHO_DOT, RHO_ACCEL, dt);
        stepProfile(phi_prof, phi_target, phi_speed, phi_accel, dt);
        bool rho_done = profileDone(rho_prof, rho_target);
        bool phi_done = profileDone(phi_prof, phi_target);
        bool profiles_done = rho_done && phi_done;
        if (profiles_done && profile_done_time < 0) profile_done_time = t;
        if (!profiles_done) profile_done_time = -1;

        float e_rho = rho_prof.pos - rho;
        float e_phi = phi_prof.pos - phi;
        if (rho_done) integral_rho += e_rho * dt;
        if (phi_done) integral_phi += e_phi * dt;
        float rho_dot_d = rho_prof.vel + Kp_rho * e_rho + Ki_rho * integral_rho;
        float phi_dot_d = phi_prof.vel + Kp_phi * e_phi + Ki_phi * integral_phi;

        bool freeze_rho = false, freeze_phi = false;
        if (fabs(rho_dot_d) > RHO_DOT_LIMIT) {
            rho_dot_d = constrain(rho_dot_d, -RHO_DOT_LIMIT, RHO_DOT_LIMIT);
            freeze_rho = true;
        }
        if (fabs(phi_dot_d) > PHI_DOT_LIMIT) {
            phi_dot_d = constrain(phi_dot_d, -PHI_DOT_LIMIT, PHI_DOT_LIMIT);
            freeze_phi = true;
        }

        float Vbar = rho_dot_d / K_rho + Kp_rho_dot * (rho_dot_d - rho_dot);
        float dVa  = phi_dot_d / K_phi + Kp_phi_dot * (phi_dot_d - phi_dot);
        VR = (Vbar + dVa) / 2;
        VL = (Vbar - dVa) / 2;
        if (VR != 0) VR += (VR > 0) ? V_STATIC : -V_STATIC;
        if (VL != 0) VL += (VL > 0) ? V_STATIC : -V_STATIC;
        float biggest = max(fabs(VL), fabs(VR));
        if (biggest > MAX_VOLTAGE) {
            VL *= MAX_VOLTAGE / biggest;
            VR *= MAX_VOLTAGE / biggest;
            freeze_rho = true;
            freeze_phi = true;
        }

        bool in_band = profiles_done && fabs(e_rho) < RHO_TOL && fabs(e_phi) < PHI_TOL;
        if (in_band) {
            VL = 0;
            VR = 0;
            freeze_rho = true;
            freeze_phi = true;
        }
        if (freeze_rho && rho_done) integral_rho -= e_rho * dt;
        if (freeze_phi && phi_done) integral_phi -= e_phi * dt;

        // The turn need not be precise: it ends this close to its target and
        // the robot coasts on with the motors off, then looks (LOOK)
        if (stage == TURN) {
            bool close_enough = fabs(phi_target - phi) < TURN_DONE_TOL_DEG * DEG && rho_done &&
                                fabs(rho_target - rho) < 0.01;
            bool timed_out = profile_done_time >= 0 && t - profile_done_time >= SETTLE_TIMEOUT_S;
            if (close_enough || timed_out) stop_now = true;
        }
    }

    if (stop_now) {
        startStage(LOOK);
        look_state = COASTING;
        look_since = t;
        look_idx = 0;
        VL = 0;
        VR = 0;
    }

    applyVoltage(0, VL);
    applyVoltage(1, VR);

    if (stage == WAIT || (stage == DONE && finished)) {
        if (stage == DONE) finished = false;            // print one last data line after Finished
        else return;
    }
    if (stage == DONE) return;

    if (++pass_count < PRINT_EVERY) return;
    pass_count = 0;
    Serial.print(t - run_start, 3);
    Serial.print('\t');
    Serial.print(stage);
    Serial.print('\t');
    Serial.print(reached);
    Serial.print('\t');
    Serial.print(rho_prof.pos, 3);
    Serial.print('\t');
    Serial.print(rho, 3);
    Serial.print('\t');
    Serial.print(phi_prof.pos, 3);
    Serial.print('\t');
    Serial.print(phi, 3);
    Serial.print('\t');
    Serial.print(VL, 2);
    Serial.print('\t');
    Serial.print(VR, 2);
    Serial.print('\t');
    Serial.print(x, 3);
    Serial.print('\t');
    Serial.print(y, 3);
    Serial.print('\t');
    Serial.print(last_count);
    Serial.print('\t');
    Serial.print(votes_left);
    Serial.print('\t');
    Serial.print(votes_right);
    Serial.print('\t');
    Serial.print(votes_none);
    Serial.print('\t');
    Serial.print(cam_angle_deg, 1);
    Serial.print('\t');
    Serial.print(cam_distance_m, 3);
    Serial.print('\t');
    Serial.println(last_seen_time < 0 ? -1.0 : t - last_seen_time, 2);
}
