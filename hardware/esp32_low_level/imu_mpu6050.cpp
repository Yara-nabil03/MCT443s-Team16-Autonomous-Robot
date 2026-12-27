#include "imu_mpu6050.h"

#include <math.h>

bool recoverI2cBus(int sda, int scl, uint32_t clock_hz, TwoWire* wire) {
  if (wire != nullptr) {
    wire->end();
  }

  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  delayMicroseconds(10);

  if (digitalRead(scl) == LOW) {
    if (wire != nullptr) {
      wire->begin(sda, scl);
      wire->setClock(clock_hz);
    }
    return false;
  }

  for (int i = 0; i < 9 && digitalRead(sda) == LOW; i++) {
    pinMode(scl, OUTPUT);
    digitalWrite(scl, LOW);
    delayMicroseconds(5);
    pinMode(scl, INPUT_PULLUP);
    delayMicroseconds(5);
    if (digitalRead(scl) == LOW) {
      if (wire != nullptr) {
        wire->begin(sda, scl);
        wire->setClock(clock_hz);
      }
      return false;
    }
  }

  pinMode(sda, OUTPUT);
  digitalWrite(sda, LOW);
  delayMicroseconds(5);
  pinMode(scl, INPUT_PULLUP);
  delayMicroseconds(5);
  pinMode(sda, INPUT_PULLUP);
  delayMicroseconds(5);

  const bool sda_free = (digitalRead(sda) == HIGH) && (digitalRead(scl) == HIGH);
  if (wire != nullptr) {
    wire->begin(sda, scl);
    wire->setClock(clock_hz);
  }
  return sda_free;
}

Mpu6050Hal::Mpu6050Hal(const Config& cfg, TwoWire& bus)
    : wire_(&bus), cfg_(cfg) {}

Mpu6050Hal::Mpu6050Hal(TwoWire& bus, uint8_t addr)
    : wire_(&bus) {
  cfg_.addr = addr;
}

bool Mpu6050Hal::writeReg(uint8_t reg, uint8_t val) {
  wire_->beginTransmission(cfg_.addr);
  wire_->write(reg);
  wire_->write(val);
  return wire_->endTransmission(true) == 0;
}

bool Mpu6050Hal::readReg(uint8_t reg, uint8_t& val) {
  wire_->beginTransmission(cfg_.addr);
  wire_->write(reg);
  if (wire_->endTransmission(false) != 0) {
    return false;
  }
  if (wire_->requestFrom(cfg_.addr, (uint8_t)1) != 1) {
    while (wire_->available()) (void)wire_->read();
    return false;
  }
  val = (uint8_t)wire_->read();
  return true;
}

bool Mpu6050Hal::configureChip() {
  if (!writeReg(Mpu6050Defaults::kRegPwrMgmt1, 0x01)) return false;
  delay(15);

  if (!writeReg(Mpu6050Defaults::kRegSmplrtDiv, cfg_.smplrtDiv)) return false;
  if (!writeReg(Mpu6050Defaults::kRegConfig, cfg_.dlpfCfg & 0x07)) return false;
  if (!writeReg(Mpu6050Defaults::kRegGyroConfig, 0x00)) return false;
  if (!writeReg(Mpu6050Defaults::kRegAccelConfig, 0x00)) return false;

  delay(20);
  return true;
}

bool Mpu6050Hal::begin() {
  cfg_.dlpfCfg     = (cfg_.dlpfCfg >= 1 && cfg_.dlpfCfg <= 6) ? cfg_.dlpfCfg : 4;
  cfg_.wzSign      = (cfg_.wzSign < 0.0f) ? -1.0f : 1.0f;
  cfg_.gzScaleCorr = (isfinite(cfg_.gzScaleCorr) && cfg_.gzScaleCorr > 0.5f && cfg_.gzScaleCorr < 1.5f)
                         ? cfg_.gzScaleCorr
                         : 1.0f;

  ready_ = false;
  resetFilter();

  if (cfg_.initWire) {
    wire_->begin(cfg_.sdaPin, cfg_.sclPin);
    wire_->setClock(cfg_.clockHz);
    delay(20);
  }

  uint8_t who = 0;
  if (!readReg(Mpu6050Defaults::kRegWhoAmI, who)) {
    handleBusError();
    return false;
  }
  who_am_i_ = who;
  if (who != 0x68 && !cfg_.allowCloneWhoAmI) {
    return false;
  }

  if (!configureChip()) {
    handleBusError();
    return false;
  }

  ready_ = true;
  return true;
}

bool Mpu6050Hal::begin(int sda,
                       int scl,
                       bool init_wire,
                       uint8_t dlpf_cfg,
                       uint8_t smplrt_div,
                       float wz_sign,
                       float scale_corr,
                       uint32_t clock_hz,
                       bool allow_clone_whoami,
                       bool auto_recover) {
  cfg_.sdaPin           = sda;
  cfg_.sclPin           = scl;
  cfg_.initWire         = init_wire;
  cfg_.dlpfCfg          = dlpf_cfg;
  cfg_.smplrtDiv        = smplrt_div;
  cfg_.wzSign           = wz_sign;
  cfg_.gzScaleCorr      = scale_corr;
  cfg_.clockHz          = clock_hz;
  cfg_.allowCloneWhoAmI = allow_clone_whoami;
  cfg_.autoRecover      = auto_recover;
  return begin();
}

void Mpu6050Hal::setCalibration(float wz_sign, float gz_scale_corr,
                                float gx_bias_rads, float gy_bias_rads, float gz_bias_rads) {
  cfg_.wzSign = (wz_sign < 0.0f) ? -1.0f : 1.0f;
  setGyroZScaleCorr(gz_scale_corr);
  if (isfinite(gx_bias_rads)) cfg_.gyroBiasRadS[0] = gx_bias_rads;
  if (isfinite(gy_bias_rads)) cfg_.gyroBiasRadS[1] = gy_bias_rads;
  if (isfinite(gz_bias_rads)) cfg_.gyroBiasRadS[2] = gz_bias_rads;
}

void Mpu6050Hal::setGyroZScaleCorr(float scale_corr) {
  if (isfinite(scale_corr) && scale_corr > 0.5f && scale_corr < 1.5f) {
    cfg_.gzScaleCorr = scale_corr;
  }
}

void Mpu6050Hal::resetFilter() {
  consec_errors_ = 0;
  outlier_count_ = 0;
}

void Mpu6050Hal::resetCounters() {
  consec_errors_  = 0;
  total_errors_   = 0;
  recovery_count_ = 0;
  outlier_count_  = 0;
}

void Mpu6050Hal::handleBusError() {
  total_errors_++;
  if (consec_errors_ < 255) {
    consec_errors_++;
  }
  if (cfg_.autoRecover && consec_errors_ >= kMaxConsecErrors) {
    consec_errors_ = 0;
    recovery_count_++;
    if (recoverI2cBus(cfg_.sdaPin, cfg_.sclPin, cfg_.clockHz, wire_)) {
      (void)configureChip();
    }
  }
}

bool Mpu6050Hal::readRawGyroRadS(float& gx_rads, float& gy_rads, float& gz_rads) {
  wire_->beginTransmission(cfg_.addr);
  wire_->write(Mpu6050Defaults::kRegGyroXoutH);
  if (wire_->endTransmission(false) != 0) {
    handleBusError();
    return false;
  }
  if (wire_->requestFrom(cfg_.addr, (uint8_t)6) != 6) {
    while (wire_->available()) (void)wire_->read();
    handleBusError();
    return false;
  }

  const int16_t raw_gx = (int16_t)(((uint16_t)(uint8_t)wire_->read() << 8) | (uint8_t)wire_->read());
  const int16_t raw_gy = (int16_t)(((uint16_t)(uint8_t)wire_->read() << 8) | (uint8_t)wire_->read());
  const int16_t raw_gz = (int16_t)(((uint16_t)(uint8_t)wire_->read() << 8) | (uint8_t)wire_->read());

  const float scale = Mpu6050Defaults::kDegToRad / Mpu6050Defaults::kGyroSensLsbDps;
  gx_rads = (float)raw_gx * scale;
  gy_rads = (float)raw_gy * scale;
  gz_rads = (float)raw_gz * scale * cfg_.wzSign;
  consec_errors_ = 0;
  return true;
}

bool Mpu6050Hal::calibrateGyroBias(uint16_t samples,
                                   float max_std_dps,
                                   uint16_t sample_delay_ms) {
  if (!ready_ || samples < 10 || !isfinite(max_std_dps) || max_std_dps <= 0.0f) {
    return false;
  }

  double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
  double sum_sq_z = 0.0;
  uint16_t valid = 0;
  const uint16_t max_attempts = (uint16_t)(samples + samples / 4 + 10);

  for (uint16_t attempt = 0; attempt < max_attempts && valid < samples; attempt++) {
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    if (readRawGyroRadS(gx, gy, gz)) {
      sum_x += (double)gx;
      sum_y += (double)gy;
      sum_z += (double)gz;
      sum_sq_z += (double)gz * (double)gz;
      valid++;
    }
    if (sample_delay_ms > 0) {
      delay(sample_delay_ms);
    }
  }

  if (valid < (uint16_t)(samples * 0.90f)) {
    return false;
  }

  const double mean_x = sum_x / (double)valid;
  const double mean_y = sum_y / (double)valid;
  const double mean_z = sum_z / (double)valid;
  double var_z = (sum_sq_z / (double)valid) - (mean_z * mean_z);
  if (var_z < 0.0) var_z = 0.0;
  const double std_z_rads = sqrt(var_z);
  const double max_std_rads = (double)max_std_dps * (double)Mpu6050Defaults::kDegToRad;

  calib_std_rads_ = (float)std_z_rads;
  if (std_z_rads > max_std_rads) {
    return false;
  }

  cfg_.gyroBiasRadS[0] = (float)mean_x;
  cfg_.gyroBiasRadS[1] = (float)mean_y;
  cfg_.gyroBiasRadS[2] = (float)mean_z;
  return true;
}

ImuSample Mpu6050Hal::read() {
  ImuSample out;
  if (!ready_) {
    return out;
  }

  const uint32_t t0 = micros();

  wire_->beginTransmission(cfg_.addr);
  wire_->write(Mpu6050Defaults::kRegAccelXoutH);
  if (wire_->endTransmission(false) != 0) {
    out.read_us = (uint32_t)(micros() - t0);
    handleBusError();
    return out;
  }

  if (wire_->requestFrom(cfg_.addr, (uint8_t)14) != 14) {
    while (wire_->available()) (void)wire_->read();
    out.read_us = (uint32_t)(micros() - t0);
    handleBusError();
    return out;
  }

  const int16_t raw_ax   = (int16_t)(((uint16_t)(uint8_t)wire_->read() << 8) | (uint8_t)wire_->read());
  const int16_t raw_ay   = (int16_t)(((uint16_t)(uint8_t)wire_->read() << 8) | (uint8_t)wire_->read());
  const int16_t raw_az   = (int16_t)(((uint16_t)(uint8_t)wire_->read() << 8) | (uint8_t)wire_->read());
  const int16_t raw_temp = (int16_t)(((uint16_t)(uint8_t)wire_->read() << 8) | (uint8_t)wire_->read());
  const int16_t raw_gx   = (int16_t)(((uint16_t)(uint8_t)wire_->read() << 8) | (uint8_t)wire_->read());
  const int16_t raw_gy   = (int16_t)(((uint16_t)(uint8_t)wire_->read() << 8) | (uint8_t)wire_->read());
  const int16_t raw_gz   = (int16_t)(((uint16_t)(uint8_t)wire_->read() << 8) | (uint8_t)wire_->read());

  out.read_us = (uint32_t)(micros() - t0);
  consec_errors_ = 0;

  const float accel_scale = Mpu6050Defaults::kGravityMps2 / Mpu6050Defaults::kAccelSensLsbG;
  const float gyro_scale  = Mpu6050Defaults::kDegToRad / Mpu6050Defaults::kGyroSensLsbDps;

  out.ax     = (float)raw_ax * accel_scale;
  out.ay     = (float)raw_ay * accel_scale;
  out.az     = (float)raw_az * accel_scale;
  out.temp_c = ((float)raw_temp / 340.0f) + 36.53f;

  out.gx = ((float)raw_gx * gyro_scale) - cfg_.gyroBiasRadS[0];
  out.gy = ((float)raw_gy * gyro_scale) - cfg_.gyroBiasRadS[1];
  out.gz = (((float)raw_gz * gyro_scale * cfg_.wzSign) - cfg_.gyroBiasRadS[2]) * cfg_.gzScaleCorr;

  if (!isfinite(out.gz) || fabsf(out.gz) > cfg_.maxValidWzRadS) {
    outlier_count_++;
    out.ok = false;
    return out;
  }

  out.ok = true;
  return out;
}
