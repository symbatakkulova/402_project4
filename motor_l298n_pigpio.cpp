/*
 * motor_l298n_pigpio.cpp
 * CSCI502/702 - Hardware/Software Co-Design
 * Task 2: PWM DC Motor Control via L298N
 *
 * Uses pigpiod_if2 (talks to the pigpiod daemon - no sudo needed for the program)
 *
 * Compile:
 *   g++ motor_l298n_pigpio.cpp -o motor_l298n_pigpio -lpigpiod_if2 -lpthread
 *
 * Run:
 *   sudo pigpiod        (only if not already running)
 *   ./motor_l298n_pigpio
 *
 * Wiring (BCM GPIO numbering):
 *   GPIO12 (PWM0) -> ENA   Motor A speed
 *   GPIO23        -> IN1   Motor A direction
 *   GPIO24        -> IN2   Motor A direction
 *   GPIO13 (PWM1) -> ENB   Motor B speed
 *   GPIO27        -> IN3   Motor B direction
 *   GPIO22        -> IN4   Motor B direction
 *   RPi GND       -> L298N GND
 */

#include <iostream>
#include <pigpiod_if2.h>
#include <unistd.h>
#include <csignal>

// ── Pin definitions (BCM numbering) ──────────────────────────────────────────
const int ENA = 12;
const int IN1 = 23;
const int IN2 = 24;

const int ENB = 13;
const int IN3 = 27;
const int IN4 = 22;

// ── PWM settings ──────────────────────────────────────────────────────────────
const int PWM_FREQ  = 1000;   // 1 kHz - good for L298N + DC motors
const int PWM_RANGE = 255;    // 0 = off, 255 = full speed

// ── Global pi handle (daemon connection) ─────────────────────────────────────
int pi = -1;

// ── Helper: percent (0-100) to PWM range (0-255) ─────────────────────────────
int pct(int percent) {
    if (percent < 0)   percent = 0;
    if (percent > 100) percent = 100;
    return (percent * PWM_RANGE) / 100;
}

// ── Motor A ───────────────────────────────────────────────────────────────────
void motorA_forward(int speed_pct) {
    gpio_write(pi, IN1, 1);
    gpio_write(pi, IN2, 0);
    set_PWM_dutycycle(pi, ENA, pct(speed_pct));
}
void motorA_reverse(int speed_pct) {
    gpio_write(pi, IN1, 0);
    gpio_write(pi, IN2, 1);
    set_PWM_dutycycle(pi, ENA, pct(speed_pct));
}
void motorA_stop() {
    gpio_write(pi, IN1, 0);
    gpio_write(pi, IN2, 0);
    set_PWM_dutycycle(pi, ENA, 0);
}

// ── Motor B ───────────────────────────────────────────────────────────────────
void motorB_forward(int speed_pct) {
    gpio_write(pi, IN3, 1);
    gpio_write(pi, IN4, 0);
    set_PWM_dutycycle(pi, ENB, pct(speed_pct));
}
void motorB_reverse(int speed_pct) {
    gpio_write(pi, IN3, 0);
    gpio_write(pi, IN4, 1);
    set_PWM_dutycycle(pi, ENB, pct(speed_pct));
}
void motorB_stop() {
    gpio_write(pi, IN3, 0);
    gpio_write(pi, IN4, 0);
    set_PWM_dutycycle(pi, ENB, 0);
}

// ── Both motors ───────────────────────────────────────────────────────────────
void robot_forward(int speed_pct) {
    motorA_forward(speed_pct);
    motorB_forward(speed_pct);
}
void robot_reverse(int speed_pct) {
    motorA_reverse(speed_pct);
    motorB_reverse(speed_pct);
}
void robot_stop() {
    motorA_stop();
    motorB_stop();
}

// ── Safe shutdown on Ctrl+C ───────────────────────────────────────────────────
void cleanup(int sig) {
    std::cout << "\n[STOP] Ctrl+C detected - stopping all motors.\n";
    if (pi >= 0) {
        robot_stop();
        pigpio_stop(pi);
    }
    exit(0);
}

// ── Main ──────────────────────────────────────────────────────────────────────
int main() {

    signal(SIGINT,  cleanup);
    signal(SIGTERM, cleanup);

    // Connect to pigpiod daemon
    pi = pigpio_start(NULL, NULL);  // NULL = localhost, default port
    if (pi < 0) {
        std::cerr << "[ERROR] Cannot connect to pigpiod daemon.\n";
        std::cerr << "        Run:  sudo pigpiod\n";
        return 1;
    }
    std::cout << "[OK]   Connected to pigpiod daemon. Handle = " << pi << "\n";

    // Configure all pins as outputs
    set_mode(pi, IN1, PI_OUTPUT);
    set_mode(pi, IN2, PI_OUTPUT);
    set_mode(pi, IN3, PI_OUTPUT);
    set_mode(pi, IN4, PI_OUTPUT);
    set_mode(pi, ENA, PI_OUTPUT);
    set_mode(pi, ENB, PI_OUTPUT);

    // Set PWM frequency and range
    set_PWM_frequency(pi, ENA, PWM_FREQ);
    set_PWM_frequency(pi, ENB, PWM_FREQ);
    set_PWM_range(pi, ENA, PWM_RANGE);
    set_PWM_range(pi, ENB, PWM_RANGE);

    std::cout << "[OK]   GPIO pins configured. PWM freq = "
              << PWM_FREQ << " Hz, range = 0-" << PWM_RANGE << "\n";

    // Safety: ensure motors are stopped at start
    robot_stop();
    std::cout << "[OK]   Motors stopped at startup. Starting test sequence...\n";
    std::cout << "-------------------------------------------------------\n";

    // ── STEP 1: Forward at 30% ───────────────────────────────────────────────
    std::cout << "[STEP 1] FORWARD at 30% speed  (PWM duty = "
              << pct(30) << "/255)\n";
    std::cout << "         >>> Both motors should spin FORWARD slowly <<<\n";
    robot_forward(30);
    sleep(3);

    // ── STEP 2: Increase to 60% ──────────────────────────────────────────────
    std::cout << "[STEP 2] FORWARD at 60% speed  (PWM duty = "
              << pct(60) << "/255)\n";
    std::cout << "         >>> Both motors should spin FORWARD faster <<<\n";
    robot_forward(60);
    sleep(3);

    // ── STEP 3: Stop ─────────────────────────────────────────────────────────
    std::cout << "[STEP 3] STOP (coast)\n";
    std::cout << "         >>> Both motors should STOP <<<\n";
    robot_stop();
    sleep(2);

    // ── STEP 4: Reverse at 30% ───────────────────────────────────────────────
    std::cout << "[STEP 4] REVERSE at 30% speed  (PWM duty = "
              << pct(30) << "/255)\n";
    std::cout << "         >>> Both motors should spin BACKWARD slowly <<<\n";
    robot_reverse(30);
    sleep(3);

    // ── STEP 5: Stop ─────────────────────────────────────────────────────────
    std::cout << "[STEP 5] STOP\n";
    std::cout << "         >>> Both motors should STOP <<<\n";
    robot_stop();

    std::cout << "-------------------------------------------------------\n";
    std::cout << "[DONE]  Test sequence complete.\n";
    std::cout << "[INFO]  Wiring verified if all 5 steps worked correctly.\n";

    pigpio_stop(pi);
    return 0;
}
