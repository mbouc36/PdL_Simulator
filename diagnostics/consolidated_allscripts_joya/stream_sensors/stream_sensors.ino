
#include "HX711.h"
#include <Wire.h>
#include <LSM6.h>
#include <LIS3MDL.h>
#include <VL53L1X.h>

struct Position {
  float x;
  float y;
  float z;
};

struct IMUData {
  Position a;
  Position g;
  Position m;
  unsigned long timestamp_us;
};

struct Snapshot {
  IMUData left_imu;
  IMUData right_imu;
  int left_distance;
  int right_distance;
  float front_weight;
  float back_weight;
};

// Serial output
#define PRINT_FREQUENCY 60 // Hz

unsigned long now;
unsigned long last_print = 0;

const unsigned long period_us = 1000000UL / PRINT_FREQUENCY;

Snapshot latest_snapshot;

// Track fresh IMU measurements
bool left_imu_fresh = false;
bool right_imu_fresh = false;

// Load Cell
#define DOUT_BACK 5
#define CLK_BACK 4
#define DOUT_FRONT 3
#define CLK_FRONT 2
#define INIT_NUM_RETRIES 10
#define INIT_RETRY_DELAY 1000

HX711 scale_front, scale_back;

float calibration_factor = -2150.0;

// IMU
#define GYRO_CTRL_REGISTER 0x44 // 104 Hz, +/-500 dps
#define ACC_CTRL_REGISTER  0x40 // 104 Hz, +/-2 g
#define MAG_CTRL_REGISTER  0x7C // 80 Hz

LSM6 imu6_left, imu6_right;
LIS3MDL imu_mag_left, imu_mag_right;

// TOF
#define XSHUT_1 6
#define XSHUT_2 7

#define TOF1_ADDR 0x30
#define TOF2_ADDR 0x31

#define TOF_CONTINUOUS_PERIOD 33
#define TOF_TIMING_BUDGET 2000

constexpr float ACC_G_PER_COUNT = 0.000061f;
constexpr float MAG_UT_PER_COUNT = 100.0f / 6842.0f;

float GYRO_SENSITIVITY = 17.50 / 1000;

VL53L1X lox_left, lox_right;

void calibrate_scale(HX711* scale) {
  Serial.println("Ensure all load is removed");

  scale->set_scale();
  scale->tare();

  scale->set_scale(calibration_factor);
  Serial.println("Loaded calibration factor");
}

void setup() {
  Serial.begin(115200);
  Serial.println("Starting up");

  Wire.begin();

  // IMU setup
  if (!imu6_left.init()) {
    Serial.println("Failed to detect left LSM6!");
    while (1);
  }

  imu6_left.enableDefault();

  if (!imu6_right.init(LSM6::device_auto, LSM6::sa0_low)) {
    Serial.println("Failed to detect right LSM6!");
    while (1);
  }

  imu6_right.enableDefault();

  if (!imu_mag_left.init()) {
    Serial.println("Failed to detect left LIS3MDL!");
    while (1);
  }

  imu_mag_left.enableDefault();

  imu6_left.writeReg(LSM6::CTRL2_G, GYRO_CTRL_REGISTER);
  imu6_left.writeReg(LSM6::CTRL1_XL, ACC_CTRL_REGISTER);
  imu_mag_left.writeReg(LIS3MDL::CTRL_REG1, MAG_CTRL_REGISTER);

  if (!imu_mag_right.init(LIS3MDL::device_auto, LIS3MDL::sa1_low)) {
    Serial.println("Failed to detect right LIS3MDL!");
    while (1);
  }

  imu_mag_right.enableDefault();

  imu6_right.writeReg(LSM6::CTRL2_G, GYRO_CTRL_REGISTER);
  imu6_right.writeReg(LSM6::CTRL1_XL, ACC_CTRL_REGISTER);
  imu_mag_right.writeReg(LIS3MDL::CTRL_REG1, MAG_CTRL_REGISTER);

  Serial.println("Completed IMU setup");

  // TOF setup
  Serial.println("Starting TOF setup");

  pinMode(XSHUT_1, OUTPUT);
  pinMode(XSHUT_2, OUTPUT);

  // Shut down both sensors
  digitalWrite(XSHUT_1, LOW);
  digitalWrite(XSHUT_2, LOW);
  delay(10);

  // Start left TOF sensor
  digitalWrite(XSHUT_1, HIGH);
  delay(10);

  lox_left.setTimeout(500);

  if (!lox_left.init()) {
    Serial.println("Failed to detect and initialize lox_left!");
    while (1);
  }

  lox_left.setAddress(TOF1_ADDR);

  // Start right TOF sensor
  digitalWrite(XSHUT_2, HIGH);
  delay(10);

  lox_right.setTimeout(500);

  if (!lox_right.init()) {
    Serial.println("Failed to detect and initialize lox_right!");
    while (1);
  }

  lox_right.setAddress(TOF2_ADDR);

  lox_left.setDistanceMode(VL53L1X::Short);
  lox_left.setMeasurementTimingBudget(TOF_TIMING_BUDGET);
  lox_left.startContinuous(TOF_CONTINUOUS_PERIOD);

  lox_right.setDistanceMode(VL53L1X::Short);
  lox_right.setMeasurementTimingBudget(TOF_TIMING_BUDGET);
  lox_right.startContinuous(TOF_CONTINUOUS_PERIOD);

  Serial.println("Finished TOF setup");

  // Load Cell Setup
  scale_front.begin(DOUT_FRONT, CLK_FRONT);

  if (!scale_front.wait_ready_retry(
      INIT_NUM_RETRIES, INIT_RETRY_DELAY)) {
    Serial.println("HX711 front not ready");
    while (1);
  }

  scale_back.begin(DOUT_BACK, CLK_BACK);

  if (!scale_back.wait_ready_retry(
      INIT_NUM_RETRIES, INIT_RETRY_DELAY)) {
    Serial.println("HX711 back not ready");
    while (1);
  }

  Serial.println("Calibrate back scale");
  calibrate_scale(&scale_back);

  Serial.println("Calibrate front scale");
  calibrate_scale(&scale_front);

  Serial.println("Ready");

  last_print = micros();
}

void loop() {

  // ========================================
  // 1. ACQUIRE AND TIMESTAMP LEFT IMU
  // ========================================

  if ((imu6_left.readReg(LSM6::STATUS_REG)
       & 0b00000011) == 0b00000011) {

    imu6_left.read();

    latest_snapshot.left_imu.timestamp_us = micros();

    latest_snapshot.left_imu.a.x =
        imu6_left.a.x * ACC_G_PER_COUNT;
    latest_snapshot.left_imu.a.y =
        imu6_left.a.y * ACC_G_PER_COUNT;
    latest_snapshot.left_imu.a.z =
        imu6_left.a.z * ACC_G_PER_COUNT;

    latest_snapshot.left_imu.g.x =
        imu6_left.g.x * GYRO_SENSITIVITY;
    latest_snapshot.left_imu.g.y =
        imu6_left.g.y * GYRO_SENSITIVITY;
    latest_snapshot.left_imu.g.z =
        imu6_left.g.z * GYRO_SENSITIVITY;

    left_imu_fresh = true;
  }

  // Left magnetometer
  if ((imu_mag_left.readReg(LIS3MDL::STATUS_REG)
       & 0b00001000) == 0b00001000) {

    imu_mag_left.read();

    latest_snapshot.left_imu.m.x =
        imu_mag_left.m.x * MAG_UT_PER_COUNT;
    latest_snapshot.left_imu.m.y =
        imu_mag_left.m.y * MAG_UT_PER_COUNT;
    latest_snapshot.left_imu.m.z =
        imu_mag_left.m.z * MAG_UT_PER_COUNT;
  }

  // ========================================
  // 2. ACQUIRE AND TIMESTAMP RIGHT IMU
  // ========================================

  if ((imu6_right.readReg(LSM6::STATUS_REG)
       & 0b00000011) == 0b00000011) {

    imu6_right.read();

    latest_snapshot.right_imu.timestamp_us = micros();

    latest_snapshot.right_imu.a.x =
        imu6_right.a.x * ACC_G_PER_COUNT;
    latest_snapshot.right_imu.a.y =
        imu6_right.a.y * ACC_G_PER_COUNT;
    latest_snapshot.right_imu.a.z =
        imu6_right.a.z * ACC_G_PER_COUNT;

    latest_snapshot.right_imu.g.x =
        imu6_right.g.x * GYRO_SENSITIVITY;
    latest_snapshot.right_imu.g.y =
        imu6_right.g.y * GYRO_SENSITIVITY;
    latest_snapshot.right_imu.g.z =
        imu6_right.g.z * GYRO_SENSITIVITY;

    right_imu_fresh = true;
  }

  // Right magnetometer
  if ((imu_mag_right.readReg(LIS3MDL::STATUS_REG)
       & 0b00001000) == 0b00001000) {

    imu_mag_right.read();

    latest_snapshot.right_imu.m.x =
        imu_mag_right.m.x * MAG_UT_PER_COUNT;
    latest_snapshot.right_imu.m.y =
        imu_mag_right.m.y * MAG_UT_PER_COUNT;
    latest_snapshot.right_imu.m.z =
        imu_mag_right.m.z * MAG_UT_PER_COUNT;
  }

  // ========================================
  // 3. ACQUIRE TOF MEASUREMENTS
  // ========================================

  if (lox_left.dataReady()) {
    latest_snapshot.left_distance = lox_left.read(false);
  }

  if (lox_right.dataReady()) {
    latest_snapshot.right_distance = lox_right.read(false);
  }

  // ========================================
  // 4. ACQUIRE LOAD CELL MEASUREMENTS
  // ========================================

  if (scale_front.is_ready()) {
    latest_snapshot.front_weight = scale_front.get_units(1);
  }

  if (scale_back.is_ready()) {
    latest_snapshot.back_weight = scale_back.get_units(1);
  }

  // ========================================
  // 5. STREAM FRESH SENSOR MEASUREMENTS
  // ========================================

  now = micros();

  if ((now - last_print >= period_us) &&
      left_imu_fresh && right_imu_fresh) {

    last_print = now;

    // Preserve original packet timestamp in milliseconds
    Serial.print(millis()); Serial.print(", ");

    // Load Cells
    Serial.print(latest_snapshot.front_weight); Serial.print(", ");
    Serial.print(latest_snapshot.back_weight); Serial.print(", ");

    // TOF
    Serial.print(latest_snapshot.left_distance); Serial.print(", ");
    Serial.print(latest_snapshot.right_distance); Serial.print(", ");

    // Left IMU
    Serial.print(latest_snapshot.left_imu.a.x); Serial.print(", ");
    Serial.print(latest_snapshot.left_imu.a.y); Serial.print(", ");
    Serial.print(latest_snapshot.left_imu.a.z); Serial.print(", ");

    Serial.print(latest_snapshot.left_imu.g.x); Serial.print(", ");
    Serial.print(latest_snapshot.left_imu.g.y); Serial.print(", ");
    Serial.print(latest_snapshot.left_imu.g.z); Serial.print(", ");

    Serial.print(latest_snapshot.left_imu.m.x); Serial.print(", ");
    Serial.print(latest_snapshot.left_imu.m.y); Serial.print(", ");
    Serial.print(latest_snapshot.left_imu.m.z); Serial.print(", ");

    // Right IMU
    Serial.print(latest_snapshot.right_imu.a.x); Serial.print(", ");
    Serial.print(latest_snapshot.right_imu.a.y); Serial.print(", ");
    Serial.print(latest_snapshot.right_imu.a.z); Serial.print(", ");

    Serial.print(latest_snapshot.right_imu.g.x); Serial.print(", ");
    Serial.print(latest_snapshot.right_imu.g.y); Serial.print(", ");
    Serial.print(latest_snapshot.right_imu.g.z); Serial.print(", ");

    Serial.print(latest_snapshot.right_imu.m.x); Serial.print(", ");
    Serial.print(latest_snapshot.right_imu.m.y); Serial.print(", ");
    Serial.print(latest_snapshot.right_imu.m.z); Serial.print(", ");

    // Individual IMU acquisition timestamps in microseconds
    Serial.print(latest_snapshot.left_imu.timestamp_us);
    Serial.print(", ");
    Serial.println(latest_snapshot.right_imu.timestamp_us);

    // Require new IMU measurements before the next transmission
    left_imu_fresh = false;
    right_imu_fresh = false;
  }
}
