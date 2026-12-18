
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
};

struct Snapshot {
  IMUData left_imu;
  IMUData right_imu;
  int left_distance;
  int right_distance;
  float front_weight;
  float back_weight;
};

#define PRINT_FREQUENCY 60 // Hz

unsigned long now;
unsigned long last_print;
const unsigned long period_ms = 1000 / PRINT_FREQUENCY;

Snapshot latest_snapshot;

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
#define GYRO_CTRL_REGISTER 0b01000100 // 104 Hz, ±500 dps
#define ACC_CTRL_REGISTER  0b01000000 // 104 Hz, ±2 g
#define MAG_CTRL_REGISTER  0b01111100 // 80 Hz

// Block Data Update bit in CTRL3_C
#define BDU_MASK 0x40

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


// Diagnostic only: keep original sensor settings and CSV workload.
const unsigned long TEST_MS = 30000UL;
struct SampleStats {
  uint32_t reads, sentReads, fresh, stale, missing, overwritten;
  uint32_t stamp, maxAge;
  uint64_t sumAge;
};
SampleStats leftAG, rightAG, leftMag, rightMag;
unsigned long testStart;
uint32_t rows = 0;
bool finished = false;

void noteRead(SampleStats &s) {
  s.reads++;
  s.stamp = micros();
}

void noteSend(SampleStats &s, uint32_t t) {
  if (s.reads == 0) { s.missing++; return; }
  uint32_t delta = s.reads - s.sentReads;
  if (delta == 0) s.stale++;
  else {
    s.fresh++;
    s.overwritten += delta - 1;
  }
  s.sentReads = s.reads;
  uint32_t age = t - s.stamp;
  s.sumAge += age;
  if (age > s.maxAge) s.maxAge = age;
}

void report(const char *name, const SampleStats &s, float seconds) {
  Serial.println(name);
  Serial.print(F("  Acquisition events: ")); Serial.println(s.reads);
  Serial.print(F("  Acquisition Hz: ")); Serial.println(s.reads / seconds, 2);
  Serial.print(F("  Fresh rows: ")); Serial.println(s.fresh);
  Serial.print(F("  Stale rows: ")); Serial.println(s.stale);
  Serial.print(F("  Startup rows without sample: ")); Serial.println(s.missing);
  uint32_t valid = s.fresh + s.stale;
  Serial.print(F("  Stale percent (valid rows): "));
  if (valid) Serial.println(100.0f * s.stale / valid, 2);
  else Serial.println(F("N/A"));
  Serial.print(F("  Acquired samples overwritten before print: ")); Serial.println(s.overwritten);
  Serial.print(F("  Acquired samples pending at end: ")); Serial.println(s.reads - s.sentReads);
  Serial.print(F("  Mean age at print start (ms): "));
  if (valid) Serial.println((float)s.sumAge / valid / 1000.0f, 3);
  else Serial.println(F("N/A"));
  Serial.print(F("  Max age at print start (ms): "));
  if (valid) Serial.println(s.maxAge / 1000.0f, 3);
  else Serial.println(F("N/A"));
}

void finishTest(unsigned long elapsed) {
  float seconds = elapsed / 1000.0f;
  Serial.println(F("\n===== IMU STALE DATA SUMMARY ====="));
  Serial.print(F("Duration (s): ")); Serial.println(seconds, 3);
  Serial.print(F("CSV rows: ")); Serial.println(rows);
  Serial.print(F("CSV rate (Hz): ")); Serial.println(rows / seconds, 2);
  report("LEFT ACCEL + GYRO", leftAG, seconds);
  report("RIGHT ACCEL + GYRO", rightAG, seconds);
  report("LEFT MAG", leftMag, seconds);
  report("RIGHT MAG", rightMag, seconds);
  Serial.println(F("Test complete. Reset board to repeat."));
}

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
  Wire.setClock(400000);

  // ==========================
  // Left LSM6 setup
  // ==========================

  if (!imu6_left.init()) {
    Serial.println("Failed to detect left LSM6!");
  }

  imu6_left.enableDefault();

  // NEW: Enable Block Data Update on left LSM6
  imu6_left.writeReg(
    LSM6::CTRL3_C,
    imu6_left.readReg(LSM6::CTRL3_C) | BDU_MASK
  );

  // ==========================
  // Right LSM6 setup
  // ==========================

  if (!imu6_right.init(LSM6::device_auto, LSM6::sa0_low)) {
    Serial.println("Failed to detect right LSM6!");
    while (1);
  }

  imu6_right.enableDefault();

  // NEW: Enable Block Data Update on right LSM6
  imu6_right.writeReg(
    LSM6::CTRL3_C,
    imu6_right.readReg(LSM6::CTRL3_C) | BDU_MASK
  );

  // ==========================
  // Left magnetometer setup
  // ==========================

  if (!imu_mag_left.init()) {
    Serial.println("Failed to detect left LIS3MDL!");
    while (1);
  }

  imu_mag_left.enableDefault();

  imu6_left.writeReg(
    LSM6::CTRL2_G,
    GYRO_CTRL_REGISTER
  );

  imu6_left.writeReg(
    LSM6::CTRL1_XL,
    ACC_CTRL_REGISTER
  );

  imu_mag_left.writeReg(
    LIS3MDL::CTRL_REG1,
    MAG_CTRL_REGISTER
  );

  // ==========================
  // Right magnetometer setup
  // ==========================

  if (!imu_mag_right.init(
        LIS3MDL::device_auto,
        LIS3MDL::sa1_low)) {

    Serial.println("Failed to detect right LIS3MDL!");
    while (1);
  }

  imu_mag_right.enableDefault();

  imu6_right.writeReg(
    LSM6::CTRL2_G,
    GYRO_CTRL_REGISTER
  );

  imu6_right.writeReg(
    LSM6::CTRL1_XL,
    ACC_CTRL_REGISTER
  );

  imu_mag_right.writeReg(
    LIS3MDL::CTRL_REG1,
    MAG_CTRL_REGISTER
  );

  Serial.println("Completed IMU setup");

  // ==========================
  // TOF setup
  // ==========================

  Serial.println("Starting TOF setup");

  pinMode(XSHUT_1, OUTPUT);
  pinMode(XSHUT_2, OUTPUT);

  // Shut down both sensors
  digitalWrite(XSHUT_1, LOW);
  digitalWrite(XSHUT_2, LOW);
  delay(10);

  // Start sensor 1
  digitalWrite(XSHUT_1, HIGH);
  delay(10);

  lox_left.setTimeout(500);

  if (!lox_left.init()) {
    Serial.println(
      "Failed to detect and initialize lox_left!"
    );
    while (1) {}
  }

  lox_left.setAddress(TOF1_ADDR);

  // Start sensor 2
  digitalWrite(XSHUT_2, HIGH);
  delay(10);

  lox_right.setTimeout(500);

  if (!lox_right.init()) {
    Serial.println(
      "Failed to detect and initialize lox_right!"
    );
    while (1) {}
  }

  lox_right.setAddress(TOF2_ADDR);

  lox_left.setDistanceMode(VL53L1X::Short);
  lox_left.setMeasurementTimingBudget(TOF_TIMING_BUDGET);
  lox_left.startContinuous(TOF_CONTINUOUS_PERIOD);

  lox_right.setDistanceMode(VL53L1X::Short);
  lox_right.setMeasurementTimingBudget(TOF_TIMING_BUDGET);
  lox_right.startContinuous(TOF_CONTINUOUS_PERIOD);

  Serial.println("Finished TOF setup");

  // ==========================
  // Load Cell setup
  // ==========================

  scale_front.begin(DOUT_FRONT, CLK_FRONT);

  if (!scale_front.wait_ready_retry(
        INIT_NUM_RETRIES,
        INIT_RETRY_DELAY)) {

    Serial.println("HX711 front not ready");
    while (1);
  }

  scale_back.begin(DOUT_BACK, CLK_BACK);

  if (!scale_back.wait_ready_retry(
        INIT_NUM_RETRIES,
        INIT_RETRY_DELAY)) {

    Serial.println("HX711 back not ready");
    while (1);
  }

  Serial.println("Calibrate back scale");
  calibrate_scale(&scale_back);

  Serial.println("Calibrate front scale");
  calibrate_scale(&scale_front);

  Serial.println("Ready - 30 second IMU test");
  Serial.flush();
  testStart = millis();
  last_print = testStart;
}

void loop() {
  if (finished) return;
  now = millis();
  if (now - testStart >= TEST_MS) {
    finished = true;
    finishTest(now - testStart);
    return;
  }

  // ==========================
  // CSV transmission
  // ==========================

  if (now - last_print >= period_ms) {
    last_print = now;
    uint32_t printTime = micros();
    rows++;
    noteSend(leftAG, printTime);
    noteSend(rightAG, printTime);
    noteSend(leftMag, printTime);
    noteSend(rightMag, printTime);

    Serial.print(now);
    Serial.print(", ");

    // Load Cells
    Serial.print(latest_snapshot.front_weight);
    Serial.print(", ");

    Serial.print(latest_snapshot.back_weight);
    Serial.print(", ");

    // TOF
    Serial.print(latest_snapshot.left_distance);
    Serial.print(", ");

    Serial.print(latest_snapshot.right_distance);
    Serial.print(", ");

    // Left accelerometer
    Serial.print(latest_snapshot.left_imu.a.x,4);
    Serial.print(", ");

    Serial.print(latest_snapshot.left_imu.a.y,4);
    Serial.print(", ");

    Serial.print(latest_snapshot.left_imu.a.z,4);
    Serial.print(", ");

    // Left gyroscope
    Serial.print(latest_snapshot.left_imu.g.x,3);
    Serial.print(", ");

    Serial.print(latest_snapshot.left_imu.g.y,3);
    Serial.print(", ");

    Serial.print(latest_snapshot.left_imu.g.z,3);
    Serial.print(", ");

    // Left magnetometer
    Serial.print(latest_snapshot.left_imu.m.x,3);
    Serial.print(", ");

    Serial.print(latest_snapshot.left_imu.m.y,3);
    Serial.print(", ");

    Serial.print(latest_snapshot.left_imu.m.z,3);
    Serial.print(", ");

    // Right accelerometer
    Serial.print(latest_snapshot.right_imu.a.x,4);
    Serial.print(", ");

    Serial.print(latest_snapshot.right_imu.a.y,4);
    Serial.print(", ");

    Serial.print(latest_snapshot.right_imu.a.z,4);
    Serial.print(", ");

    // Right gyroscope
    Serial.print(latest_snapshot.right_imu.g.x,3);
    Serial.print(", ");

    Serial.print(latest_snapshot.right_imu.g.y,3);
    Serial.print(", ");

    Serial.print(latest_snapshot.right_imu.g.z,3);
    Serial.print(", ");

    // Right magnetometer
    Serial.print(latest_snapshot.right_imu.m.x,3);
    Serial.print(", ");

    Serial.print(latest_snapshot.right_imu.m.y,3);
    Serial.print(", ");

    Serial.print(latest_snapshot.right_imu.m.z,3);
    Serial.println("");
  }

  // ==========================
  // Left accelerometer and gyro
  // ==========================

  if ((imu6_left.readReg(LSM6::STATUS_REG)
       & 0b00000011) == 0b00000011) {

    imu6_left.read();
    noteRead(leftAG);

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
  }

  // ==========================
  // Left magnetometer
  // ==========================

  if ((imu_mag_left.readReg(LIS3MDL::STATUS_REG)
       & 0b00001000) == 0b00001000) {

    imu_mag_left.read();
    noteRead(leftMag);

    latest_snapshot.left_imu.m.x =
      imu_mag_left.m.x * MAG_UT_PER_COUNT;

    latest_snapshot.left_imu.m.y =
      imu_mag_left.m.y * MAG_UT_PER_COUNT;

    latest_snapshot.left_imu.m.z =
      imu_mag_left.m.z * MAG_UT_PER_COUNT;
  }

  // ==========================
  // Right accelerometer and gyro
  // ==========================

  if ((imu6_right.readReg(LSM6::STATUS_REG)
       & 0b00000011) == 0b00000011) {

    imu6_right.read();
    noteRead(rightAG);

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
  }

  // ==========================
  // Right magnetometer
  // ==========================

  if ((imu_mag_right.readReg(LIS3MDL::STATUS_REG)
       & 0b00001000) == 0b00001000) {

    imu_mag_right.read();
    noteRead(rightMag);

    latest_snapshot.right_imu.m.x =
      imu_mag_right.m.x * MAG_UT_PER_COUNT;

    latest_snapshot.right_imu.m.y =
      imu_mag_right.m.y * MAG_UT_PER_COUNT;

    latest_snapshot.right_imu.m.z =
      imu_mag_right.m.z * MAG_UT_PER_COUNT;
  }

  // ==========================
  // TOF acquisition
  // ==========================

  if (lox_left.dataReady()) {
    latest_snapshot.left_distance = lox_left.read(false);
  }

  if (lox_right.dataReady()) {
    latest_snapshot.right_distance = lox_right.read(false);
  }

  // ==========================
  // Load Cell acquisition
  // ==========================

  if (scale_front.is_ready()) {
    latest_snapshot.front_weight = scale_front.get_units(1);
  }

  if (scale_back.is_ready()) {
    latest_snapshot.back_weight = scale_back.get_units(1);
  }
}
