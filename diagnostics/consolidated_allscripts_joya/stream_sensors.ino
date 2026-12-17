#include <Wire.h>
#include <LSM6.h>
#include <LIS3MDL.h>
#include <VL53L1X.h>
#include <HX711.h>

// Classic 16 MHz Nano; Pololu libraries and bogde HX711.
constexpr uint32_t BAUD = 500000UL;
constexpr uint32_t PERIOD_US = 10000UL;
constexpr uint8_t ACC_CTRL = 0x48; // 104 Hz, +/-4 g
constexpr uint8_t GYRO_CTRL = 0x44; // 104 Hz, +/-500 dps
constexpr uint32_t TOF_BUDGET_US = 20000UL;
constexpr uint32_t TOF_PERIOD_MS = 20;
// HX711 RATE pin must be HIGH for 80 SPS (hardware setting).
LSM6 imu6_left, imu6_right;
LIS3MDL imu_mag_left, imu_mag_right;
VL53L1X lox_left, lox_right;
HX711 scale_front, scale_back;

// Bits 0..9: left accel, left gyro, left mag, right accel,
// right gyro, right mag, left ToF, right ToF, front HX, back HX.
struct Axis { int16_t x, y, z; };
struct Snapshot {
  Axis a[2], g[2], m[2];
  uint16_t distance[2];
  uint8_t range_status[2];
  int32_t load[2];
  uint32_t sample_us[10];
  uint16_t fresh, seen;
} s = {};
uint32_t last_print, sequence = 0;

void fail(const __FlashStringHelper *msg) {
  Serial.print(F("# ERROR: ")); Serial.println(msg);
  while (true) { delay(1000); }
}
void mark(uint8_t bit, uint32_t t) {
  s.sample_us[bit] = t;
  s.fresh |= uint16_t(1) << bit;
  s.seen |= uint16_t(1) << bit;
}
void configureIMU(LSM6 &imu, LIS3MDL &mag, bool left) {
  if (!imu.init(LSM6::device_auto, left ? LSM6::sa0_high : LSM6::sa0_low))
    fail(F("LSM6 init"));
  imu.enableDefault();
  imu.writeReg(LSM6::CTRL3_C, 0x44); // BDU, register auto-increment
  imu.writeReg(LSM6::CTRL1_XL, ACC_CTRL);
  imu.writeReg(LSM6::CTRL2_G, GYRO_CTRL);
  if (!mag.init(LIS3MDL::device_auto, left ? LIS3MDL::sa1_high : LIS3MDL::sa1_low))
    fail(F("LIS3MDL init"));
  mag.enableDefault();
  mag.writeReg(LIS3MDL::CTRL_REG1, 0x7C); // 80 Hz, ultra-high XY
  mag.writeReg(LIS3MDL::CTRL_REG2, 0x00); // +/-4 gauss
  mag.writeReg(LIS3MDL::CTRL_REG4, 0x0C); // ultra-high Z
  mag.writeReg(LIS3MDL::CTRL_REG5, 0x40); // BDU
  mag.writeReg(LIS3MDL::CTRL_REG3, 0x00); // continuous
}
void configureToF(VL53L1X &tof, uint8_t pin, uint8_t address) {
  pinMode(pin, INPUT); // release XSHUT; carrier pull-up, never drive 5 V
  delay(10);
  tof.setTimeout(100);
  if (!tof.init()) fail(F("VL53L1X init"));
  tof.setAddress(address);
  if (!tof.setDistanceMode(VL53L1X::Short)) fail(F("ToF mode"));
  if (!tof.setMeasurementTimingBudget(TOF_BUDGET_US)) fail(F("ToF budget"));
}
void setup() {
  Serial.begin(BAUD);
  Wire.begin(); Wire.setClock(400000UL);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
  digitalWrite(6, LOW); pinMode(6, OUTPUT);
  digitalWrite(7, LOW); pinMode(7, OUTPUT);
  delay(10);
  configureIMU(imu6_left, imu_mag_left, true);
  configureIMU(imu6_right, imu_mag_right, false);
  configureToF(lox_left, 6, 0x30);
  configureToF(lox_right, 7, 0x31);
  scale_front.begin(3, 2); scale_back.begin(5, 4);
  if (!scale_front.wait_ready_retry(10, 1000)) fail(F("front HX711"));
  if (!scale_back.wait_ready_retry(10, 1000)) fail(F("back HX711"));
  // No tare or scaling: preserve ADC counts; calibrate on host.
  lox_left.startContinuous(TOF_PERIOD_MS);
  lox_right.startContinuous(TOF_PERIOD_MS);
  s.range_status[0] = s.range_status[1] = 255;
  Serial.println(F("# accel=0.000122 g/count; gyro=0.0175 dps/count; mag=100/6842 uT/count"));
  Serial.println(F("t_us,seq,front_raw,back_raw,left_mm,right_mm,lax,lay,laz,lgx,lgy,lgz,lmx,lmy,lmz,rax,ray,raz,rgx,rgy,rgz,rmx,rmy,rmz,left_status,right_status,fresh_mask,seen_mask,t_la,t_lg,t_lm,t_ra,t_rg,t_rm,t_lt,t_rt,t_front,t_back"));
  last_print = micros();
}
void pollIMU(LSM6 &imu, LIS3MDL &mag, uint8_t i) {
  uint8_t b = i * 3;
  uint8_t status = imu.readReg(LSM6::STATUS_REG);
  if (imu.last_status != 0) status = 0;
  if (imu.last_status == 0 && (status & 1)) {
    uint32_t t = micros(); imu.readAcc();
    if (imu.last_status == 0) { s.a[i] = {imu.a.x, imu.a.y, imu.a.z}; mark(b,t); }
  }
  if (status & 2) {
    uint32_t t = micros(); imu.readGyro();
    if (imu.last_status == 0) { s.g[i] = {imu.g.x, imu.g.y, imu.g.z}; mark(b+1,t); }
  }
  status = mag.readReg(LIS3MDL::STATUS_REG);
  if (mag.last_status == 0 && (status & 8)) {
    uint32_t t = micros(); mag.read();
    if (mag.last_status == 0) { s.m[i] = {mag.m.x, mag.m.y, mag.m.z}; mark(b+2,t); }
  }
}
void pollToF(VL53L1X &tof, uint8_t i) {
  if (tof.dataReady() && tof.last_status == 0) {
    uint32_t t = micros(); uint16_t mm = tof.read(false);
    if (!tof.timeoutOccurred() && tof.last_status == 0) {
      s.distance[i] = mm; s.range_status[i] = uint8_t(tof.ranging_data.range_status);
      mark(6+i,t);
    }
  }
}
void pollLoad(HX711 &hx, uint8_t i) {
  if (hx.is_ready()) { uint32_t t = micros(); s.load[i] = hx.read(); mark(8+i,t); }
}
// Incremental CSV transmission: only write when UART buffer has room.
// Freeze a snapshot so acquisition can continue while its row is sent.
Snapshot tx;
uint32_t tx_time, tx_seq;
uint8_t field = 38;
void sendField() {
  if (field >= 38 || Serial.availableForWrite() < 16) return;
  if (field) Serial.write(',');
  if (field == 0) Serial.print(tx_time);
  else if (field == 1) Serial.print(tx_seq);
  else if (field < 4) Serial.print(tx.load[field-2]);
  else if (field < 6) Serial.print(tx.distance[field-4]);
  else if (field < 24) {
    uint8_t k = field-6, i = k/9, j = k%9;
    const Axis &v = j<3 ? tx.a[i] : (j<6 ? tx.g[i] : tx.m[i]);
    Serial.print(j%3==0 ? v.x : (j%3==1 ? v.y : v.z));
  } else if (field < 26) Serial.print(tx.range_status[field-24]);
  else if (field == 26) Serial.print(tx.fresh);
  else if (field == 27) Serial.print(tx.seen);
  else Serial.print(tx.sample_us[field-28]);
  if (++field == 38) Serial.println();
}
void loop() {
  pollIMU(imu6_left, imu_mag_left, 0);
  pollIMU(imu6_right, imu_mag_right, 1);
  pollToF(lox_left, 0); pollToF(lox_right, 1);
  pollLoad(scale_front, 0); pollLoad(scale_back, 1);
  uint32_t now = micros();
  uint32_t elapsed = now - last_print;
  if (elapsed >= PERIOD_US) {
    uint32_t slots = elapsed / PERIOD_US;
    last_print += slots * PERIOD_US;
    sequence += slots;
    if (field == 38) {
      tx = s; tx_time = now; tx_seq = sequence;
      s.fresh = 0; field = 0;
    }
  }
  // Drain several fields per poll; never wait for UART space.
  for (uint8_t i=0; i<8; ++i) sendField();
}
