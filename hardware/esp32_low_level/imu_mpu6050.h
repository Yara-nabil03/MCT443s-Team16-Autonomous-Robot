#ifndef IMU_MPU6050_H_
#define IMU_MPU6050_H_

#include <Arduino.h>
#include <Wire.h>
#include <stdint.h>

namespace Mpu6050Defaults {
constexpr int      kSdaPin           = 21;
constexpr int      kSclPin           = 22;
constexpr uint32_t kI2cClockHz       = 100000UL;  // Shared with Hiwonder 0x34
constexpr uint8_t  kDefaultAddr      = 0x68;      // AD0 = GND

// MPU-6050 Registers (RM-MPU-6000A-00 Rev 4.2)
constexpr uint8_t  kRegSmplrtDiv     = 0x19;
constexpr uint8_t  kRegConfig        = 0x1A;      // DLPF_CFG[2:0]
constexpr uint8_t  kRegGyroConfig    = 0x1B;      // FS_SEL[4:3]
constexpr uint8_t  kRegAccelConfig   = 0x1C;      // AFS_SEL[4:3]
constexpr uint8_t  kRegAccelXoutH    = 0x3B;      // 14-byte burst: Ax,Ay,Az,Temp,Gx,Gy,Gz
constexpr uint8_t  kRegGyroXoutH     = 0x43;      // 6-byte gyro burst
constexpr uint8_t  kRegPwrMgmt1      = 0x6B;      // 0x01 = PLL w/ X-gyro ref
constexpr uint8_t  kRegWhoAmI        = 0x75;      // Expected 0x68

// Scale constants (FS_SEL=0: +-250 deg/s, AFS_SEL=0: +-2 g)
constexpr float    kGyroSensLsbDps   = 131.0f;
constexpr float    kAccelSensLsbG    = 16384.0f;
constexpr float    kGravityMps2      = 9.80665f;
constexpr float    kDegToRad         = 0.01745329251994329577f;
constexpr float    kMaxValidWzRadS   = 4.20f;

constexpr float    kDefaultWzSign    = 1.0f;
constexpr float    kDefaultScaleCorr = 1.000f;
}  // namespace Mpu6050Defaults

struct ImuSample {
  float    ax      = 0.0f;   // [m/s^2]
  float    ay      = 0.0f;   // [m/s^2]
  float    az      = 0.0f;   // [m/s^2]
  float    gx      = 0.0f;   // [rad/s] bias-corrected
  float    gy      = 0.0f;   // [rad/s] bias-corrected
  float    gz      = 0.0f;   // [rad/s] sign, bias, and scale corrected
  float    temp_c  = 0.0f;   // [deg C]
  uint32_t read_us = 0;      // Burst read duration [us]
  bool     ok      = false;
};

bool recoverI2cBus(int sda = Mpu6050Defaults::kSdaPin,
                   int scl = Mpu6050Defaults::kSclPin,
                   uint32_t clock_hz = Mpu6050Defaults::kI2cClockHz,
                   TwoWire* wire = &Wire);

class Mpu6050Hal {
 public:
  struct Config {
    int      sdaPin            = Mpu6050Defaults::kSdaPin;
    int      sclPin            = Mpu6050Defaults::kSclPin;
    uint32_t clockHz           = Mpu6050Defaults::kI2cClockHz;
    uint8_t  addr              = Mpu6050Defaults::kDefaultAddr;
    bool     initWire          = false;   // Keep false when MotorDriver owns Wire
    uint8_t  dlpfCfg           = 4;
    uint8_t  smplrtDiv         = 9;
    float    maxValidWzRadS    = Mpu6050Defaults::kMaxValidWzRadS;
    bool     allowCloneWhoAmI  = false;
    bool     autoRecover       = false;

    // Calibration parameters
    float    wzSign            = Mpu6050Defaults::kDefaultWzSign;
    float    gyroBiasRadS[3]   = {0.0f, 0.0f, 0.0f};
    float    gzScaleCorr       = Mpu6050Defaults::kDefaultScaleCorr;
  };

  Mpu6050Hal() = default;
  explicit Mpu6050Hal(const Config& cfg, TwoWire& bus = Wire);
  Mpu6050Hal(TwoWire& bus, uint8_t addr = Mpu6050Defaults::kDefaultAddr);

  bool begin();
  bool begin(int sda,
             int scl,
             bool init_wire = false,
             uint8_t dlpf_cfg = 4,
             uint8_t smplrt_div = 9,
             float wz_sign = Mpu6050Defaults::kDefaultWzSign,
             float scale_corr = Mpu6050Defaults::kDefaultScaleCorr,
             uint32_t clock_hz = Mpu6050Defaults::kI2cClockHz,
             bool allow_clone_whoami = false,
             bool auto_recover = false);

  void setCalibration(float wz_sign, float gz_scale_corr,
                      float gx_bias_rads = 0.0f, float gy_bias_rads = 0.0f, float gz_bias_rads = 0.0f);
  void setGyroZBiasRadS(float bias_rads) { cfg_.gyroBiasRadS[2] = bias_rads; }
  void setGyroZScaleCorr(float scale_corr);
  void setAutoRecover(bool enable) { cfg_.autoRecover = enable; }
  void resetFilter();
  void resetCounters();

  bool calibrateGyroBias(uint16_t samples = 300,
                         float max_std_dps = 0.60f,
                         uint16_t sample_delay_ms = 10);

  ImuSample read();

  bool     isReady()          const { return ready_; }
  uint8_t  getWhoAmI()        const { return who_am_i_; }
  uint8_t  getConsecErrors()  const { return consec_errors_; }
  float    getGyroXBiasRadS() const { return cfg_.gyroBiasRadS[0]; }
  float    getGyroYBiasRadS() const { return cfg_.gyroBiasRadS[1]; }
  float    getGyroZBiasRadS() const { return cfg_.gyroBiasRadS[2]; }
  float    getCalibStdRadS()  const { return calib_std_rads_; }
  float    getCalibStdDps()   const { return calib_std_rads_ / Mpu6050Defaults::kDegToRad; }
  uint32_t getErrorCount()    const { return total_errors_; }
  uint32_t getRecoveryCount() const { return recovery_count_; }
  uint32_t getOutlierCount()  const { return outlier_count_; }

 private:
  static constexpr uint8_t kMaxConsecErrors = 5;

  TwoWire* wire_           = &Wire;
  Config   cfg_{};
  uint8_t  who_am_i_       = 0;
  bool     ready_          = false;
  float    calib_std_rads_ = 0.0f;

  uint8_t  consec_errors_  = 0;
  uint32_t total_errors_   = 0;
  uint32_t recovery_count_ = 0;
  uint32_t outlier_count_  = 0;

  bool writeReg(uint8_t reg, uint8_t val);
  bool readReg(uint8_t reg, uint8_t& val);
  bool readRawGyroRadS(float& gx_rads, float& gy_rads, float& gz_rads);
  bool configureChip();
  void handleBusError();
};

#endif  // IMU_MPU6050_H_
