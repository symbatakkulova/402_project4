/*
 * pd_orientation_control.cpp
 * CSCI502/702 - Hardware/Software Co-Design
 * Task 4: PD Yaw Orientation Control
 * IMU: Pololu MinIMU-9 v5  (LSM6DS33 gyro/accel + LIS3MDL mag)
 *
 * Compile:
 *   g++ pd_orientation_control.cpp -o pd_orientation_control -lpigpiod_if2 -lpthread -lm
 *
 * Run:
 *   sudo pigpiod          (if not already running)
 *   ./pd_orientation_control
 *
 * Wiring — MinIMU-9 v5 to RPi:
 *   IMU VDD  -> RPi 3.3V  (Pin 1)
 *   IMU GND  -> RPi GND   (Pin 6)
 *   IMU SDA  -> RPi GPIO2 (Pin 3)
 *   IMU SCL  -> RPi GPIO3 (Pin 5)
 *   (VIN and SDA/SCL voltage select: board runs on 3.3V directly from RPi)
 *
 * Motor wiring same as Task 2:
 *   GPIO12->ENA  GPIO23->IN1  GPIO24->IN2   (Left  motor)
 *   GPIO13->ENB  GPIO27->IN3  GPIO22->IN4   (Right motor)
 *
 * I2C addresses (MinIMU-9 v5 defaults):
 *   LSM6DS33  gyro/accel : 0x6B  (SA0 pad unconnected or high)
 *   LIS3MDL   magnetometer: 0x1E
 *   We only use 0x6B for yaw control.
 */

#include <iostream>
#include <cmath>
#include <csignal>
#include <unistd.h>
#include <pthread.h>
#include <pigpiod_if2.h>

// ── LSM6DS33 I2C address ──────────────────────────────────────────────────────
// Default is 0x6B. If you bridged the SA0 pad to GND it becomes 0x6A.
const int I2C_BUS    = 1;
const int LSM6_ADDR  = 0x6B;

// ── LSM6DS33 register map ─────────────────────────────────────────────────────
const uint8_t WHO_AM_I        = 0x0F;   // should read 0x69
const uint8_t CTRL1_XL        = 0x10;   // accel control
const uint8_t CTRL2_G         = 0x11;   // gyro  control
const uint8_t CTRL3_C         = 0x12;   // common control (BDU, IF_INC)
const uint8_t OUTX_L_G        = 0x22;   // gyro  X low byte  (6 bytes X,Y,Z)
const uint8_t OUTX_L_XL       = 0x28;   // accel X low byte  (6 bytes X,Y,Z)

// ── Motor pins (BCM numbering) ────────────────────────────────────────────────
const int ENA = 12;
const int IN1 = 23;
const int IN2 = 24;
const int ENB = 13;
const int IN3 = 27;
const int IN4 = 22;

// ── Robot geometry ────────────────────────────────────────────────────────────
const double WHEEL_BASE   = 0.30;   // metres between tracks
const double WHEEL_RADIUS = 0.05;   // metres

// ── PD gains — tune these! ────────────────────────────────────────────────────
double KP = 1.2;   // Step 1: set KD=0, raise KP until oscillation
double KD = 0.3;   // Step 2: raise KD to damp oscillation

// ── Controller limits ─────────────────────────────────────────────────────────
const double OMEGA_MAX = 2.0;    // rad/s max yaw rate
const double OMEGA_MIN = 0.3;    // rad/s min (dead zone compensation)
const double YAW_TOL   = 0.052;  // ~3 degrees in radians
const double RATE_TOL  = 0.05;   // rad/s stop threshold

// ── PWM ───────────────────────────────────────────────────────────────────────
const int PWM_FREQ  = 1000;
const int PWM_RANGE = 255;

// ── Shared state (IMU thread writes, control thread reads) ────────────────────
double g_yaw      = 0.0;
double g_yaw_rate = 0.0;
double g_yaw_ref  = 0.0;
bool   g_running  = true;
pthread_mutex_t g_mutex = PTHREAD_MUTEX_INITIALIZER;

int pi     = -1;
int imu_fd = -1;

// ─────────────────────────────────────────────────────────────────────────────
// Utility
// ─────────────────────────────────────────────────────────────────────────────
double wrapToPi(double a) { return atan2(sin(a), cos(a)); }

double clamp(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

int to_pwm(double frac) {
    frac = clamp(fabs(frac), 0.0, 1.0);
    return (int)(frac * PWM_RANGE);
}

// ─────────────────────────────────────────────────────────────────────────────
// LSM6DS33 helpers
// ─────────────────────────────────────────────────────────────────────────────
void lsm6_write(uint8_t reg, uint8_t val) {
    i2c_write_byte_data(pi, imu_fd, reg, val);
}

uint8_t lsm6_read(uint8_t reg) {
    return (uint8_t)i2c_read_byte_data(pi, imu_fd, reg);
}

// Read signed 16-bit value from two consecutive registers (little-endian)
int16_t lsm6_read16(uint8_t reg_low) {
    uint8_t lo = lsm6_read(reg_low);
    uint8_t hi = lsm6_read(reg_low + 1);
    return (int16_t)((hi << 8) | lo);
}

bool imu_init() {
    imu_fd = i2c_open(pi, I2C_BUS, LSM6_ADDR, 0);
    if (imu_fd < 0) {
        std::cerr << "[ERROR] Cannot open I2C at 0x6B\n"
                  << "        Check wiring and run: i2cdetect -y 1\n"
                  << "        Expected addresses: 0x6B (gyro) and 0x1E (mag)\n";
        return false;
    }

    // Verify chip ID
    uint8_t who = lsm6_read(WHO_AM_I);
    if (who != 0x69) {
        std::cerr << "[WARN] WHO_AM_I = 0x" << std::hex << (int)who << std::dec
                  << " (expected 0x69 for LSM6DS33). Continuing anyway.\n";
    } else {
        std::cout << "[OK]   LSM6DS33 detected (WHO_AM_I = 0x69)\n";
    }

    // CTRL3_C: enable auto-increment (IF_INC bit), block data update (BDU)
    lsm6_write(CTRL3_C, 0x44);

    // CTRL2_G: gyro  — 416 Hz ODR, ±245 dps full scale
    // Bits [7:4] = ODR_G = 0110 (416Hz), bits [3:2] = FS_G = 00 (245dps)
    lsm6_write(CTRL2_G, 0x60);

    // CTRL1_XL: accel — 416 Hz ODR, ±2g full scale (not used for yaw but good practice)
    lsm6_write(CTRL1_XL, 0x60);

    usleep(100000);  // 100ms startup

    std::cout << "[OK]   LSM6DS33 configured: gyro 416 Hz, ±245 dps\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// IMU thread — integrates gyro Z to get yaw, runs at ~200 Hz
// ─────────────────────────────────────────────────────────────────────────────
void* imu_thread(void* arg) {
    // LSM6DS33 gyro sensitivity at ±245 dps full scale = 8.75 mdps/LSB
    const double GYRO_SENS  = 8.75e-3;          // degrees per LSB
    const double DEG_TO_RAD = M_PI / 180.0;
    const int    PERIOD_US  = 5000;              // 5ms = 200 Hz
    const double DT         = PERIOD_US / 1.0e6;

    // Calibrate: average 200 samples of gyro Z at rest
    std::cout << "[IMU]  Calibrating — keep robot completely still for 1 second...\n";
    double gz_bias = 0.0;
    for (int i = 0; i < 200; i++) {
        gz_bias += lsm6_read16(OUTX_L_G + 4);   // Z is at offset +4 from X_L
        usleep(PERIOD_US);
    }
    gz_bias /= 200.0;
    std::cout << "[IMU]  Gyro Z bias = " << (int)gz_bias << " LSB  ("
              << gz_bias * GYRO_SENS << " dps)\n";
    std::cout << "[IMU]  Calibration done. Integrating yaw...\n";

    double yaw = 0.0;

    while (g_running) {
        int16_t gz_raw = lsm6_read16(OUTX_L_G + 4);
        double  gz_dps = (gz_raw - gz_bias) * GYRO_SENS;   // degrees/s
        double  gz_rad = gz_dps * DEG_TO_RAD;              // rad/s

        yaw += gz_rad * DT;

        pthread_mutex_lock(&g_mutex);
        g_yaw      = yaw;
        g_yaw_rate = gz_rad;
        pthread_mutex_unlock(&g_mutex);

        usleep(PERIOD_US);
    }
    return nullptr;
}

// ─────────────────────────────────────────────────────────────────────────────
// Motor functions
// ─────────────────────────────────────────────────────────────────────────────
void motor_setup() {
    set_mode(pi, IN1, PI_OUTPUT);  set_mode(pi, IN2, PI_OUTPUT);
    set_mode(pi, IN3, PI_OUTPUT);  set_mode(pi, IN4, PI_OUTPUT);
    set_mode(pi, ENA, PI_OUTPUT);  set_mode(pi, ENB, PI_OUTPUT);
    set_PWM_frequency(pi, ENA, PWM_FREQ);
    set_PWM_frequency(pi, ENB, PWM_FREQ);
    set_PWM_range(pi, ENA, PWM_RANGE);
    set_PWM_range(pi, ENB, PWM_RANGE);
}

void motors_stop() {
    gpio_write(pi, IN1, 0); gpio_write(pi, IN2, 0);
    gpio_write(pi, IN3, 0); gpio_write(pi, IN4, 0);
    set_PWM_dutycycle(pi, ENA, 0);
    set_PWM_dutycycle(pi, ENB, 0);
}

// left, right each in [-1.0, +1.0]
void set_motors(double left, double right) {
    // Left motor
    if (left >= 0) { gpio_write(pi, IN1, 1); gpio_write(pi, IN2, 0); }
    else           { gpio_write(pi, IN1, 0); gpio_write(pi, IN2, 1); }
    set_PWM_dutycycle(pi, ENA, to_pwm(left));

    // Right motor
    if (right >= 0) { gpio_write(pi, IN3, 1); gpio_write(pi, IN4, 0); }
    else            { gpio_write(pi, IN3, 0); gpio_write(pi, IN4, 1); }
    set_PWM_dutycycle(pi, ENB, to_pwm(right));
}

// ─────────────────────────────────────────────────────────────────────────────
// PD control thread — 50 Hz
// ─────────────────────────────────────────────────────────────────────────────
void* control_thread(void* arg) {
    const int PERIOD_US = 20000;  // 20ms = 50 Hz

    std::cout << "[CTRL] PD control thread started at 50 Hz\n";
    std::cout << "[CTRL] Kp=" << KP << "  Kd=" << KD << "\n";
    std::cout << "-------------------------------------------------------\n";
    printf("%-8s %-8s %-8s %-8s %-6s %-6s\n",
           "ref(deg)", "cur(deg)", "err(deg)", "omega", "L", "R");
    std::cout << "-------------------------------------------------------\n";

    while (g_running) {
        pthread_mutex_lock(&g_mutex);
        double yaw      = g_yaw;
        double yaw_rate = g_yaw_rate;
        double yaw_ref  = g_yaw_ref;
        pthread_mutex_unlock(&g_mutex);

        // Shortest-path wrapped error
        double e_yaw = wrapToPi(yaw_ref - yaw);

        // PD law: ω_cmd = Kp·e - Kd·ψ̇
        double omega_cmd = KP * e_yaw - KD * yaw_rate;
        omega_cmd = clamp(omega_cmd, -OMEGA_MAX, OMEGA_MAX);

        // Stop condition
        if (fabs(e_yaw) < YAW_TOL && fabs(yaw_rate) < RATE_TOL) {
            motors_stop();
            printf("[CTRL] *** TARGET REACHED ***  yaw=%.1f°  error=%.1f°\n",
                   yaw * 180.0 / M_PI, e_yaw * 180.0 / M_PI);
            usleep(PERIOD_US);
            continue;
        }

        // Dead zone compensation
        if (fabs(omega_cmd) > 1e-3 && fabs(omega_cmd) < OMEGA_MIN)
            omega_cmd = copysign(OMEGA_MIN, omega_cmd);

        // Differential drive: in-place rotation
        // vR =  (L/2)·ω,  vL = -(L/2)·ω
        double vR = ( WHEEL_BASE / 2.0) * omega_cmd;
        double vL = (-WHEEL_BASE / 2.0) * omega_cmd;

        // Normalise to [-1, 1] for set_motors()
        double max_v   = (WHEEL_BASE / 2.0) * OMEGA_MAX;
        double left_n  = vL / max_v;
        double right_n = vR / max_v;

        set_motors(left_n, right_n);

        printf("%-8.1f %-8.1f %-8.1f %-8.3f %-6.2f %-6.2f\n",
               yaw_ref  * 180.0 / M_PI,
               yaw      * 180.0 / M_PI,
               e_yaw    * 180.0 / M_PI,
               omega_cmd, left_n, right_n);

        usleep(PERIOD_US);
    }

    motors_stop();
    return nullptr;
}

// ─────────────────────────────────────────────────────────────────────────────
// Cleanup on Ctrl+C
// ─────────────────────────────────────────────────────────────────────────────
void cleanup(int sig) {
    std::cout << "\n[STOP] Shutting down safely...\n";
    g_running = false;
    usleep(200000);
    motors_stop();
    if (imu_fd >= 0) i2c_close(pi, imu_fd);
    if (pi >= 0)     pigpio_stop(pi);
    exit(0);
}

// ─────────────────────────────────────────────────────────────────────────────
// Main
// ─────────────────────────────────────────────────────────────────────────────
int main() {
    signal(SIGINT,  cleanup);
    signal(SIGTERM, cleanup);

    // Connect to pigpiod daemon
    pi = pigpio_start(NULL, NULL);
    if (pi < 0) {
        std::cerr << "[ERROR] Cannot connect to pigpiod. Run: sudo pigpiod\n";
        return 1;
    }
    std::cout << "[OK]   Connected to pigpiod\n";

    // Init IMU
    if (!imu_init()) return 1;

    // Init motors
    motor_setup();
    motors_stop();
    std::cout << "[OK]   Motors configured\n";

    // ── Set your target yaw angle here ───────────────────────────────────────
    double target_deg = 90.0;   // rotate 90° left — change as needed
    g_yaw_ref = target_deg * M_PI / 180.0;
    std::cout << "[MAIN] Target yaw = " << target_deg << " degrees\n";
    std::cout << "[MAIN] Launching IMU and control threads...\n";

    // Launch IMU thread first
    pthread_t imu_tid;
    pthread_create(&imu_tid, nullptr, imu_thread, nullptr);

    // Wait 1.5s for calibration to finish before starting controller
    sleep(2);

    // Launch control thread
    pthread_t ctrl_tid;
    pthread_create(&ctrl_tid, nullptr, control_thread, nullptr);

    pthread_join(imu_tid,  nullptr);
    pthread_join(ctrl_tid, nullptr);

    cleanup(0);
    return 0;
}
