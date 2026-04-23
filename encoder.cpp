/*
 * encoder.cpp
 * CSCI502/702 – Hardware/Software Co-Design
 * Task 5: Quadrature Encoder Interfacing
 * Rover 5 chassis – one encoder (left motor), x4 decoding via pigpiod_if2
 *
 * Compile:
 *   g++ encoder.cpp -o encoder -lpigpiod_if2 -lpthread -lm
 *
 * Run:
 *   sudo pigpiod
 *   ./encoder [target_degrees]          (default: run motor speed demo)
 *
 * Wiring (via Pololu logic level shifter 2595):
 *   Encoder Vcc  (red)    -> RPi 5V     (Pin 2)
 *   Encoder GND  (black)  -> RPi GND    (Pin 6)
 *   Encoder A    (white)  -> HV1 -> LV1 -> GPIO17  (Pin 11)
 *   Encoder B    (yellow) -> HV2 -> LV2 -> GPIO25  (Pin 22)
 *   Shifter LV   -> RPi 3.3V
 *   Shifter HV   -> RPi 5V
 *   All GNDs joined: RPi + L298N + Battery + Encoder
 *
 * Motor (left, same as Task 2/4):
 *   GPIO12 -> ENA (PWM)
 *   GPIO23 -> IN1
 *   GPIO24 -> IN2
 *
 * Encoder specs (Rover 5):
 *   333 counts per revolution (CPR) base
 *   x4 quadrature decoding -> 1332 effective counts per revolution
 *
 * x4 decoding: interrupt on BOTH edges of BOTH channels A and B.
 *   State table (A, B) -> direction:
 *   Previous | Current | Direction
 *   00->01, 01->11, 11->10, 10->00  = forward  (+1)
 *   00->10, 10->11, 11->01, 01->00  = reverse  (-1)
 */

#include <iostream>
#include <iomanip>
#include <cmath>
#include <csignal>
#include <atomic>
#include <pthread.h>
#include <unistd.h>
#include <pigpiod_if2.h>

// ── Encoder GPIO pins (BCM) ───────────────────────────────────────────────────
const int ENC_A = 17;
const int ENC_B = 25;

// ── Motor GPIO pins (BCM) ─────────────────────────────────────────────────────
const int ENA = 12;
const int IN1 = 23;
const int IN2 = 24;

// ── PWM settings ──────────────────────────────────────────────────────────────
const int PWM_FREQ  = 1000;
const int PWM_RANGE = 255;

// ── Encoder constants ─────────────────────────────────────────────────────────
const int    CPR_BASE   = 333;          // counts per rev (base, from datasheet)
const int    CPR_X4     = CPR_BASE * 4; // 1332 counts per rev with x4 decoding
const double TWO_PI     = 2.0 * M_PI;

// ── Shared encoder state ──────────────────────────────────────────────────────
std::atomic<long>   g_counts(0);        // total encoder counts (signed)
std::atomic<bool>   g_running(true);

// For speed calculation
volatile long   g_prev_counts  = 0;
volatile double g_speed_rads   = 0.0;  // wheel angular speed rad/s
pthread_mutex_t g_speed_mutex  = PTHREAD_MUTEX_INITIALIZER;

int pi = -1;

// x4 state: track previous AB state
volatile int g_prev_ab = 0;

// ── x4 quadrature lookup table ────────────────────────────────────────────────
// Index = (prev_AB << 2) | curr_AB
// Value: +1 = forward, -1 = reverse, 0 = invalid/no change
const int QEM[16] = {
//  curr: 00  01  10  11
         0,  +1, -1,  0,   // prev: 00
        -1,   0,  0, +1,   // prev: 01
        +1,   0,  0, -1,   // prev: 10
         0,  -1, +1,  0    // prev: 11
};

// ── Encoder callback (fires on any edge of A or B) ────────────────────────────
void encoder_callback(int pi_handle, unsigned gpio, unsigned level, uint32_t tick, void* user) {
    (void)tick; (void)user;

    int a = gpio_read(pi_handle, ENC_A);
    int b = gpio_read(pi_handle, ENC_B);
    int curr_ab = (a << 1) | b;

    int idx = (g_prev_ab << 2) | curr_ab;
    int delta = QEM[idx];

    if (delta != 0) {
        g_counts.fetch_add(delta, std::memory_order_relaxed);
    }

    g_prev_ab = curr_ab;
}

// ── Motor helpers ─────────────────────────────────────────────────────────────
void motor_forward(int pwm) {
    if (pwm < 0) pwm = 0;
    if (pwm > PWM_RANGE) pwm = PWM_RANGE;
    gpio_write(pi, IN1, 1);
    gpio_write(pi, IN2, 0);
    set_PWM_dutycycle(pi, ENA, pwm);
}

void motor_reverse(int pwm) {
    if (pwm < 0) pwm = 0;
    if (pwm > PWM_RANGE) pwm = PWM_RANGE;
    gpio_write(pi, IN1, 0);
    gpio_write(pi, IN2, 1);
    set_PWM_dutycycle(pi, ENA, pwm);
}

void motor_stop() {
    gpio_write(pi, IN1, 0);
    gpio_write(pi, IN2, 0);
    set_PWM_dutycycle(pi, ENA, 0);
}

int pct_to_pwm(int pct) {
    return (pct * PWM_RANGE) / 100;
}

// ── Speed calculation thread (runs at 10 Hz) ──────────────────────────────────
void* speed_thread(void* arg) {
    const int PERIOD_US = 100000; // 100 ms
    const double DT     = 0.1;   // seconds

    while (g_running) {
        usleep(PERIOD_US);

        long curr = g_counts.load(std::memory_order_relaxed);
        long delta = curr - g_prev_counts;
        g_prev_counts = curr;

        double speed = (TWO_PI * delta) / (CPR_X4 * DT); // rad/s

        pthread_mutex_lock(&g_speed_mutex);
        g_speed_rads = speed;
        pthread_mutex_unlock(&g_speed_mutex);
    }
    return nullptr;
}

// ── Print thread (runs at 5 Hz) ───────────────────────────────────────────────
void* print_thread(void* arg) {
    const int PERIOD_US = 200000; // 200 ms

    printf("\n%-10s %-12s %-14s %-12s\n",
           "counts", "angle(deg)", "angle(rad)", "speed(rad/s)");
    printf("%-10s %-12s %-14s %-12s\n",
           "----------", "----------", "----------", "----------");

    while (g_running) {
        usleep(PERIOD_US);

        long   counts = g_counts.load(std::memory_order_relaxed);
        double angle_rad = TWO_PI * counts / CPR_X4;
        double angle_deg = angle_rad * 180.0 / M_PI;

        double speed;
        pthread_mutex_lock(&g_speed_mutex);
        speed = g_speed_rads;
        pthread_mutex_unlock(&g_speed_mutex);

        printf("%-10ld %-12.2f %-14.4f %-12.3f\n",
               counts, angle_deg, angle_rad, speed);
        fflush(stdout);
    }
    return nullptr;
}

// ── Cleanup on Ctrl+C ─────────────────────────────────────────────────────────
void cleanup(int sig) {
    std::cout << "\n[STOP] Shutting down...\n";
    g_running = false;
    usleep(100000);
    motor_stop();
    if (pi >= 0) pigpio_stop(pi);
    exit(0);
}

// ── Main: motor speed demo ────────────────────────────────────────────────────
int main() {
    signal(SIGINT,  cleanup);
    signal(SIGTERM, cleanup);

    // Connect to pigpiod
    pi = pigpio_start(NULL, NULL);
    if (pi < 0) {
        std::cerr << "[ERROR] Cannot connect to pigpiod. Run: sudo pigpiod\n";
        return 1;
    }
    std::cout << "[OK] Connected to pigpiod\n";

    // Configure motor pins
    set_mode(pi, IN1, PI_OUTPUT);
    set_mode(pi, IN2, PI_OUTPUT);
    set_mode(pi, ENA, PI_OUTPUT);
    set_PWM_frequency(pi, ENA, PWM_FREQ);
    set_PWM_range(pi, ENA, PWM_RANGE);
    motor_stop();
    std::cout << "[OK] Motor GPIO configured\n";

    // Configure encoder pins with pull-ups
    set_mode(pi, ENC_A, PI_INPUT);
    set_mode(pi, ENC_B, PI_INPUT);
    set_pull_up_down(pi, ENC_A, PI_PUD_UP);
    set_pull_up_down(pi, ENC_B, PI_PUD_UP);

    // Read initial state
    int a = gpio_read(pi, ENC_A);
    int b = gpio_read(pi, ENC_B);
    g_prev_ab = (a << 1) | b;

    // Register callbacks on BOTH edges of BOTH channels (x4 decoding)
    callback_ex(pi, ENC_A, EITHER_EDGE, encoder_callback, nullptr);
    callback_ex(pi, ENC_B, EITHER_EDGE, encoder_callback, nullptr);
    std::cout << "[OK] Encoder callbacks registered on GPIO" << ENC_A
              << " and GPIO" << ENC_B << "\n";
    std::cout << "[OK] Resolution: " << CPR_X4 << " counts/rev (x4 decoding)\n\n";

    // Launch background threads
    pthread_t speed_tid, print_tid;
    pthread_create(&speed_tid, nullptr, speed_thread, nullptr);
    pthread_create(&print_tid, nullptr, print_thread, nullptr);

    // ── Motor speed demo (matches Task 5 requirement) ─────────────────────────
    std::cout << "[DEMO] Starting motor speed demonstration...\n";
    std::cout << "       Press Ctrl+C to stop at any time.\n\n";

    struct SpeedStep {
        const char* label;
        int pct;
        bool forward;
        int duration_s;
    };

    SpeedStep steps[] = {
        { "Forward  30%", 30,  true,  3 },
        { "Forward  60%", 60,  true,  3 },
        { "Forward 100%", 100, true,  3 },
        { "STOP",          0,  true,  2 },
        { "Reverse  30%", 30,  false, 3 },
        { "Reverse  60%", 60,  false, 3 },
        { "STOP",          0,  true,  2 },
    };

    int n_steps = sizeof(steps) / sizeof(steps[0]);

    for (int i = 0; i < n_steps && g_running; ++i) {
        std::cout << "\n[DEMO] Step " << (i+1) << "/" << n_steps
                  << ": " << steps[i].label << "\n";

        if (steps[i].pct == 0) {
            motor_stop();
        } else if (steps[i].forward) {
            motor_forward(pct_to_pwm(steps[i].pct));
        } else {
            motor_reverse(pct_to_pwm(steps[i].pct));
        }

        sleep(steps[i].duration_s);
    }

    motor_stop();
    std::cout << "\n[DEMO] Speed demonstration complete.\n";
    std::cout << "[INFO] Final count: " << g_counts.load() << " counts\n";

    double final_angle_rad = TWO_PI * g_counts.load() / CPR_X4;
    double final_angle_deg = final_angle_rad * 180.0 / M_PI;
    std::cout << "[INFO] Total wheel rotation: "
              << std::fixed << std::setprecision(2)
              << final_angle_deg << " deg  ("
              << final_angle_rad << " rad)\n";

    // Keep printing for 3 more seconds so you can see final state
    sleep(3);

    g_running = false;
    pthread_join(speed_tid, nullptr);
    pthread_join(print_tid, nullptr);

    pigpio_stop(pi);
    return 0;
}
