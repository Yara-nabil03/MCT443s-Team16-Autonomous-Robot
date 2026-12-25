#include "motor_driver.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

float MotorDriver::clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

int32_t MotorDriver::absDiffI32(int32_t a, int32_t b) {
  const int64_t diff = (int64_t)a - (int64_t)b;
  return (diff < 0) ? (int32_t)(-diff) : (int32_t)diff;
}

int32_t MotorDriver::median3(int32_t a, int32_t b, int32_t c) {
  if (a > b) { int32_t t = a; a = b; b = t; }
  if (b > c) { int32_t t = b; b = c; c = t; }
  if (a > b) { int32_t t = a; a = b; b = t; }
  return b;
}

MotorDriver::MotorDriver(TwoWire& wire)
    : MotorDriver(Config(), wire) {}

MotorDriver::MotorDriver(const Config& cfg, TwoWire& wire)
    : cfg_(cfg), wire_(wire) {
  if (cfg_.encoder_ppr <= 0.0f) cfg_.encoder_ppr = 1490.0f;
  if (cfg_.wheel_radius_m <= 0.0f) cfg_.wheel_radius_m = 0.034f;
  if (cfg_.track_width_m <= 0.0f) cfg_.track_width_m = 0.203f;
  if (cfg_.control_period_us == 0) cfg_.control_period_us = 10000UL;
  if (cfg_.tracking_trip_score < 2) cfg_.tracking_trip_score = 2;

  rad_per_tick_ = (2.0f * (float)M_PI) / cfg_.encoder_ppr;
  ts_s_ = (float)cfg_.control_period_us * 1e-6f;

  delay_samples_ = cfg_.delay_samples;
  if (delay_samples_ < 0) delay_samples_ = 0;
  if (delay_samples_ > kMaxDelaySamples) delay_samples_ = kMaxDelaySamples;

  if (cfg_.ref_fb_tau_s > 0.0f) {
    alpha_ref_fb_ = ts_s_ / (cfg_.ref_fb_tau_s + ts_s_);
  } else {
    alpha_ref_fb_ = 1.0f;
  }

  v_bat_filt_mv_ = cfg_.v_nom_v * 1000.0f;
  telem_.v_bat_mv = (uint16_t)lroundf(v_bat_filt_mv_);
}

bool MotorDriver::begin(bool init_wire) {
  if (init_wire) {
    wire_.begin(cfg_.sda_pin, cfg_.scl_pin);
    wire_.setClock(cfg_.i2c_clock_hz);
    delay(50);
  }

  bool ack = ping();
  if (!ack) {
    telem_.i2c_fault = true;
    return false;
  }

  setMotorType(cfg_.motor_type);
  delay(25);
  setEncoderPolarity(cfg_.encoder_polarity);
  delay(25);
  writeRawPwm(0, 0);

  uint16_t b0 = 0;
  if (readBatteryMv(b0) && b0 >= 6000 && b0 <= 16000) {
    v_bat_filt_mv_ = (float)b0;
    telem_.v_bat_mv = b0;
  }

  have_last_raw_ = false;
  enc_initialized_ = false;
  int32_t eL = 0, eR = 0;
  if (readEncoders(eL, eR)) {
    telem_.enc_l = eL;
    telem_.enc_r = eR;
    left_.prev_enc = eL;
    right_.prev_enc = eR;
    enc_initialized_ = true;
  }

  clearBuffersAndIntegrators();
  consec_i2c_fails_ = 0;
  telem_.i2c_fault = false;
  telem_.tracking_fault = false;
  telem_.tracking_fault_count = 0;
  telem_.last_exec_us = 0;
  telem_.max_exec_us = 0;
  telem_.watchdog_active = true;

  uint32_t now_us = micros();
  uint32_t now_ms = millis();
  next_ctrl_us_ = now_us + cfg_.control_period_us;
  last_bat_ms_ = now_ms;
  last_cmd_ms_ = now_ms;
  return true;
}

bool MotorDriver::ping() {
  wire_.beginTransmission(cfg_.i2c_addr);
  uint8_t err = wire_.endTransmission(true);
  telem_.last_i2c_err = err;
  if (err != 0) {
    telem_.i2c_error_count++;
    return false;
  }
  return true;
}

bool MotorDriver::writeRegByte(uint8_t reg, uint8_t val) {
  wire_.beginTransmission(cfg_.i2c_addr);
  wire_.write(reg);
  wire_.write(val);
  uint8_t err = wire_.endTransmission(true);
  telem_.last_i2c_err = err;
  if (err != 0) {
    telem_.i2c_error_count++;
    return false;
  }
  return true;
}

bool MotorDriver::setMotorType(uint8_t motor_type) {
  cfg_.motor_type = motor_type;
  return writeRegByte(kRegMotorType, motor_type);
}

bool MotorDriver::setEncoderPolarity(uint8_t polarity) {
  cfg_.encoder_polarity = (polarity != 0) ? 1 : 0;
  return writeRegByte(kRegEncoderPol, cfg_.encoder_polarity);
}

void MotorDriver::setCalibration(float wheel_radius_m, float track_width_m,
                                 float encoder_ppr, float med3_scale) {
  if (isfinite(wheel_radius_m) && wheel_radius_m > 0.0f) cfg_.wheel_radius_m = wheel_radius_m;
  if (isfinite(track_width_m)  && track_width_m > 0.0f)  cfg_.track_width_m  = track_width_m;
  if (isfinite(encoder_ppr)    && encoder_ppr > 0.0f)    cfg_.encoder_ppr    = encoder_ppr;
  if (isfinite(med3_scale)     && med3_scale > 0.0f)     cfg_.med3_scale     = med3_scale;
  rad_per_tick_ = (2.0f * (float)M_PI) / cfg_.encoder_ppr;
}

bool MotorDriver::writeRawPwm(int8_t pwm_l, int8_t pwm_r) {
  int m1_i = (int)pwm_l * (int)cfg_.left_pwm_sign;
  int m2_i = (int)pwm_r * (int)cfg_.right_pwm_sign;
  if (m1_i < -100) m1_i = -100;
  if (m1_i > 100)  m1_i = 100;
  if (m2_i < -100) m2_i = -100;
  if (m2_i > 100)  m2_i = 100;

  for (int attempt = 0; attempt < 2; attempt++) {
    wire_.beginTransmission(cfg_.i2c_addr);
    wire_.write(kRegPwmDuty);
    wire_.write((uint8_t)(int8_t)m1_i);
    wire_.write((uint8_t)(int8_t)m2_i);
    wire_.write((uint8_t)0);
    wire_.write((uint8_t)0);
    uint8_t err = wire_.endTransmission(true);
    telem_.last_i2c_err = err;
    if (err == 0) {
      telem_.last_write_ok = true;
      return true;
    }
    telem_.i2c_error_count++;
    if (attempt == 0) {
      telem_.write_retry_count++;
      delayMicroseconds(150);
    }
  }
  telem_.last_write_ok = false;
  return false;
}

bool MotorDriver::readEncodersOnce(int32_t& enc_l, int32_t& enc_r) {
  wire_.beginTransmission(cfg_.i2c_addr);
  wire_.write(kRegEncoderTotal);
  uint8_t err = wire_.endTransmission(true);
  telem_.last_i2c_err = err;
  if (err != 0) {
    telem_.i2c_error_count++;
    return false;
  }

  size_t got = wire_.requestFrom((uint8_t)cfg_.i2c_addr, (uint8_t)16);
  if (got != 16) {
    telem_.i2c_error_count++;
    while (wire_.available()) (void)wire_.read();
    return false;
  }

  int32_t raw[4];
  for (int i = 0; i < 4; i++) {
    uint32_t v = 0;
    v |= (uint32_t)(uint8_t)wire_.read();
    v |= ((uint32_t)(uint8_t)wire_.read() << 8);
    v |= ((uint32_t)(uint8_t)wire_.read() << 16);
    v |= ((uint32_t)(uint8_t)wire_.read() << 24);
    raw[i] = (int32_t)v;
  }

  enc_l = raw[0] * (int32_t)cfg_.left_enc_sign;
  enc_r = raw[1] * (int32_t)cfg_.right_enc_sign;
  return true;
}

bool MotorDriver::readEncoders(int32_t& enc_l, int32_t& enc_r) {
  int32_t c1_l = 0, c1_r = 0;
  if (!readEncodersOnce(c1_l, c1_r)) {
    return false;
  }

  const uint32_t now_us = micros();
  const bool recent = have_last_raw_ && ((uint32_t)(now_us - last_enc_read_us_) < 50000UL);

  if (recent) {
    const int32_t j_l = absDiffI32(c1_l, last_raw_l_);
    const int32_t j_r = absDiffI32(c1_r, last_raw_r_);
    if (j_l > cfg_.max_single_tick_jump || j_r > cfg_.max_single_tick_jump) {
      delayMicroseconds(200);
      int32_t c2_l = 0, c2_r = 0;
      if (readEncodersOnce(c2_l, c2_r)) {
        const int32_t j2_l = absDiffI32(c2_l, last_raw_l_);
        const int32_t j2_r = absDiffI32(c2_r, last_raw_r_);
        if (j2_l <= cfg_.max_single_tick_jump && j2_r <= cfg_.max_single_tick_jump) {
          c1_l = c2_l;
          c1_r = c2_r;
          telem_.torn_read_count++;
        } else if ((int64_t)j2_l + j2_r < (int64_t)j_l + j_r) {
          c1_l = c2_l;
          c1_r = c2_r;
          telem_.torn_read_count++;
        }
      }
    }
  }

  enc_l = c1_l;
  enc_r = c1_r;
  last_raw_l_ = c1_l;
  last_raw_r_ = c1_r;
  last_enc_read_us_ = now_us;
  have_last_raw_ = true;
  return true;
}

bool MotorDriver::readBatteryMv(uint16_t& mv) {
  wire_.beginTransmission(cfg_.i2c_addr);
  wire_.write(kRegBatteryMv);
  uint8_t err = wire_.endTransmission(true);
  telem_.last_i2c_err = err;
  if (err != 0) {
    telem_.i2c_error_count++;
    return false;
  }

  size_t got = wire_.requestFrom((uint8_t)cfg_.i2c_addr, (uint8_t)2);
  if (got != 2) {
    telem_.i2c_error_count++;
    while (wire_.available()) (void)wire_.read();
    return false;
  }

  uint8_t lo = (uint8_t)wire_.read();
  uint8_t hi = (uint8_t)wire_.read();
  mv = (uint16_t)(((uint16_t)hi << 8) | lo);
  return true;
}

void MotorDriver::setCommand(float v_mps, float w_radps) {
  if (!isfinite(v_mps) || !isfinite(w_radps)) return;
  cmd_mode_ = CmdMode::kTwist;
  target_v_ = clampf(v_mps, -1.5f, 1.5f);
  target_w_ = clampf(w_radps, -6.0f, 6.0f);
  last_cmd_ms_ = millis();
  telem_.watchdog_active = false;
}

void MotorDriver::setWheelSpeeds(float w_left_radps, float w_right_radps) {
  if (!isfinite(w_left_radps) || !isfinite(w_right_radps)) return;
  cmd_mode_ = CmdMode::kWheels;
  target_wl_ = clampf(w_left_radps, -cfg_.max_wheel_rad_s, cfg_.max_wheel_rad_s);
  target_wr_ = clampf(w_right_radps, -cfg_.max_wheel_rad_s, cfg_.max_wheel_rad_s);
  last_cmd_ms_ = millis();
  telem_.watchdog_active = false;
}

void MotorDriver::emergencyStop() {
  target_v_ = 0.0f;
  target_w_ = 0.0f;
  target_wl_ = 0.0f;
  target_wr_ = 0.0f;
  clearBuffersAndIntegrators();
  telem_.w_ref_l = 0.0f;
  telem_.w_ref_r = 0.0f;
  telem_.pwm_l = 0;
  telem_.pwm_r = 0;
  telem_.tracking_fault = false;
  writeRawPwm(0, 0);
}

void MotorDriver::resetFilter() {
  clearBuffersAndIntegrators();
  memset(left_.d_hist, 0, sizeof(left_.d_hist));
  memset(right_.d_hist, 0, sizeof(right_.d_hist));
  have_last_raw_ = false;
  consec_i2c_fails_ = 0;
  telem_.i2c_fault = false;
  telem_.tracking_fault = false;
}

void MotorDriver::resetState() {
  emergencyStop();
  enc_initialized_ = false;
  have_last_raw_ = false;
  memset(left_.d_hist, 0, sizeof(left_.d_hist));
  memset(right_.d_hist, 0, sizeof(right_.d_hist));
  telem_.w_meas_l = 0.0f;
  telem_.w_meas_r = 0.0f;
  telem_.v_meas_mps = 0.0f;
  telem_.w_meas_radps = 0.0f;
  consec_i2c_fails_ = 0;
  telem_.i2c_fault = false;
  telem_.tracking_fault = false;
  telem_.tracking_fault_count = 0;
  telem_.last_exec_us = 0;
  telem_.max_exec_us = 0;
  last_cmd_ms_ = millis();
}

void MotorDriver::clearBuffersAndIntegrators() {
  left_.integ = 0.0f;
  right_.integ = 0.0f;
  left_.ref_fb = 0.0f;
  right_.ref_fb = 0.0f;
  left_.last_w_ref = 0.0f;
  right_.last_w_ref = 0.0f;
  left_.fault_score = 0;
  right_.fault_score = 0;
  memset(left_.ref_buf, 0, sizeof(left_.ref_buf));
  memset(right_.ref_buf, 0, sizeof(right_.ref_buf));
  ref_idx_ = 0;
}

void MotorDriver::setGains(float kp, float ki, float kff, float u_dz_l, float u_dz_r) {
  WheelGains gl = {fmaxf(0.0f, kff), fmaxf(0.0f, kp), fmaxf(0.0f, ki), clampf(u_dz_l, 0.0f, 40.0f)};
  WheelGains gr = {fmaxf(0.0f, kff), fmaxf(0.0f, kp), fmaxf(0.0f, ki), clampf(u_dz_r, 0.0f, 40.0f)};
  cfg_.left_gains = gl;
  cfg_.right_gains = gr;
  left_.integ = 0.0f;
  right_.integ = 0.0f;
}

void MotorDriver::setWheelGains(bool is_left, const WheelGains& gains) {
  WheelGains g = gains;
  g.kff = fmaxf(0.0f, g.kff);
  g.kp = fmaxf(0.0f, g.kp);
  g.ki = fmaxf(0.0f, g.ki);
  g.u_dz = clampf(g.u_dz, 0.0f, 40.0f);
  if (is_left) {
    cfg_.left_gains = g;
    left_.integ = 0.0f;
  } else {
    cfg_.right_gains = g;
    right_.integ = 0.0f;
  }
}

int8_t MotorDriver::stepWheelController(float w_ref, float w_ref_fb, float w_meas,
                                        WheelState& st, const WheelGains& g,
                                        float v_scale, float ts_s) {
  if (fabsf(w_ref) < 0.05f) {
    st.integ = 0.0f;
    st.last_w_ref = 0.0f;
    return 0;
  }

  if (st.last_w_ref * w_ref < 0.0f) {
    st.integ = 0.0f;
  }
  st.last_w_ref = w_ref;

  const float err = w_ref_fb - w_meas;
  const float sgn = (w_ref > 0.0f) ? 1.0f : -1.0f;
  const float u_unsat = (g.kff * w_ref + g.kp * err + st.integ + g.u_dz * sgn) * v_scale;
  const float u_sat = clampf(u_unsat, -100.0f, 100.0f);

  const bool unsaturated = (fabsf(u_unsat - u_sat) < 1e-4f);
  const bool unwinding = (err * u_unsat < 0.0f);
  if (unsaturated || unwinding) {
    st.integ += g.ki * ts_s * err;
  }

  return (int8_t)lroundf(u_sat);
}

void MotorDriver::updateTrackingFault(float w_ref, float w_ref_fb, float w_meas,
                                      int8_t pwm, WheelState& st) {
  if (fabsf(w_ref) < 0.05f) {
    st.fault_score = 0;
    return;
  }

  const int abs_pwm = (pwm < 0) ? -(int)pwm : (int)pwm;
  const int16_t max_score = (int16_t)(cfg_.tracking_trip_score * 2 + 12);
  if (fabsf(w_ref) >= cfg_.tracking_min_ref_rad_s &&
      abs_pwm >= (int)cfg_.tracking_min_pwm &&
      fabsf(w_ref_fb - w_meas) > cfg_.tracking_err_thresh_rad_s) {
    int32_t ns = (int32_t)st.fault_score + 2;
    st.fault_score = (ns > max_score) ? max_score : (int16_t)ns;
  } else if (st.fault_score > 0) {
    st.fault_score--;
  }
}

void MotorDriver::applyWheelReferences(float w_ref_l, float w_ref_r) {
  const float max_req = fmaxf(fabsf(w_ref_l), fabsf(w_ref_r));
  if (max_req > cfg_.max_wheel_rad_s) {
    const float scale = cfg_.max_wheel_rad_s / max_req;
    w_ref_l *= scale;
    w_ref_r *= scale;
  }
  telem_.w_ref_l = w_ref_l;
  telem_.w_ref_r = w_ref_r;
}

bool MotorDriver::update() {
  const uint32_t now_us = micros();
  if ((int32_t)(now_us - next_ctrl_us_) < 0) {
    return false;
  }

  const uint32_t exec_start_us = now_us;
  next_ctrl_us_ += cfg_.control_period_us;
  if ((int32_t)(now_us - next_ctrl_us_) > (int32_t)(5UL * cfg_.control_period_us)) {
    next_ctrl_us_ = now_us + cfg_.control_period_us;
  }

  const uint32_t now_ms = millis();
  telem_.timestamp_us = now_us;

  // 1. Command watchdog
  const bool timed_out = (now_ms - last_cmd_ms_) > cfg_.cmd_watchdog_ms;
  telem_.watchdog_active = timed_out;

  float w_ref_l = 0.0f;
  float w_ref_r = 0.0f;
  if (!timed_out) {
    if (cmd_mode_ == CmdMode::kTwist) {
      w_ref_l = (target_v_ - 0.5f * target_w_ * cfg_.track_width_m) / cfg_.wheel_radius_m;
      w_ref_r = (target_v_ + 0.5f * target_w_ * cfg_.track_width_m) / cfg_.wheel_radius_m;
    } else {
      w_ref_l = target_wl_;
      w_ref_r = target_wr_;
    }
  }
  applyWheelReferences(w_ref_l, w_ref_r);

  // 2. Read raw cumulative encoders & Median-of-3 velocity
  int32_t eL = 0, eR = 0;
  const bool enc_ok = readEncoders(eL, eR);
  if (enc_ok) {
    consec_i2c_fails_ = 0;
    telem_.i2c_fault = false;
    telem_.enc_l = eL;
    telem_.enc_r = eR;

    if (!enc_initialized_) {
      left_.prev_enc = eL;
      right_.prev_enc = eR;
      enc_initialized_ = true;
    }

    const int32_t dL = eL - left_.prev_enc;
    const int32_t dR = eR - right_.prev_enc;
    left_.prev_enc = eL;
    right_.prev_enc = eR;

    left_.d_hist[0] = left_.d_hist[1];
    left_.d_hist[1] = left_.d_hist[2];
    left_.d_hist[2] = dL;
    right_.d_hist[0] = right_.d_hist[1];
    right_.d_hist[1] = right_.d_hist[2];
    right_.d_hist[2] = dR;

    const int32_t dL_med = median3(left_.d_hist[0], left_.d_hist[1], left_.d_hist[2]);
    const int32_t dR_med = median3(right_.d_hist[0], right_.d_hist[1], right_.d_hist[2]);

    telem_.w_meas_l = ((float)dL_med * rad_per_tick_ / ts_s_) * cfg_.med3_scale;
    telem_.w_meas_r = ((float)dR_med * rad_per_tick_ / ts_s_) * cfg_.med3_scale;
  } else {
    if (consec_i2c_fails_ < 255) consec_i2c_fails_++;
    if (consec_i2c_fails_ >= cfg_.max_i2c_fails) {
      telem_.i2c_fault = true;
      left_.integ = 0.0f;
      right_.integ = 0.0f;
      left_.fault_score = 0;
      right_.fault_score = 0;
      telem_.tracking_fault = false;
      telem_.pwm_l = 0;
      telem_.pwm_r = 0;
      if (cfg_.inter_txn_gap_us > 0) delayMicroseconds(cfg_.inter_txn_gap_us);
      writeRawPwm(0, 0);
      const uint32_t exec_us = (uint32_t)(micros() - exec_start_us);
      telem_.last_exec_us = exec_us;
      if (exec_us > telem_.max_exec_us) telem_.max_exec_us = exec_us;
      return true;
    }
  }

  telem_.v_meas_mps = 0.5f * (telem_.w_meas_l + telem_.w_meas_r) * cfg_.wheel_radius_m;
  telem_.w_meas_radps = (telem_.w_meas_r - telem_.w_meas_l) * cfg_.wheel_radius_m / cfg_.track_width_m;

  // 3. Slow battery voltage read & low-pass filter
  if ((now_ms - last_bat_ms_) >= cfg_.bat_read_ms) {
    last_bat_ms_ = now_ms;
    if (cfg_.inter_txn_gap_us > 0) delayMicroseconds(cfg_.inter_txn_gap_us);
    uint16_t raw_mv = 0;
    if (readBatteryMv(raw_mv) && raw_mv >= 6000 && raw_mv <= 16000) {
      v_bat_filt_mv_ += cfg_.v_bat_lpf_alpha * ((float)raw_mv - v_bat_filt_mv_);
      telem_.v_bat_mv = (uint16_t)lroundf(v_bat_filt_mv_);
    }
  }

  const float v_bat_v = clampf(v_bat_filt_mv_ * 0.001f, cfg_.v_bat_min_v, cfg_.v_bat_max_v);
  const float v_scale = cfg_.v_nom_v / v_bat_v;

  // 4. 2-DOF delayed-reference buffer
  const int ring_len = delay_samples_ + 1;
  float r_del_l = telem_.w_ref_l;
  float r_del_r = telem_.w_ref_r;
  if (delay_samples_ > 0) {
    left_.ref_buf[ref_idx_] = telem_.w_ref_l;
    right_.ref_buf[ref_idx_] = telem_.w_ref_r;
    const int old_idx = (ref_idx_ + 1) % ring_len;
    r_del_l = left_.ref_buf[old_idx];
    r_del_r = right_.ref_buf[old_idx];
    ref_idx_ = old_idx;
  }

  if (fabsf(telem_.w_ref_l) < 0.05f && fabsf(telem_.w_ref_r) < 0.05f) {
    left_.ref_fb = 0.0f;
    right_.ref_fb = 0.0f;
  } else {
    left_.ref_fb += alpha_ref_fb_ * (r_del_l - left_.ref_fb);
    right_.ref_fb += alpha_ref_fb_ * (r_del_r - right_.ref_fb);
  }

  // 5. Compute 2-DOF PI + FF commands and stream continuously to 0x1F
  telem_.pwm_l = stepWheelController(telem_.w_ref_l, left_.ref_fb, telem_.w_meas_l,
                                     left_, cfg_.left_gains, v_scale, ts_s_);
  telem_.pwm_r = stepWheelController(telem_.w_ref_r, right_.ref_fb, telem_.w_meas_r,
                                     right_, cfg_.right_gains, v_scale, ts_s_);

  // 6. Online tracking-error monitor
  if (enc_ok) {
    updateTrackingFault(telem_.w_ref_l, left_.ref_fb, telem_.w_meas_l, telem_.pwm_l, left_);
    updateTrackingFault(telem_.w_ref_r, right_.ref_fb, telem_.w_meas_r, telem_.pwm_r, right_);
    const bool fault_now = (left_.fault_score >= cfg_.tracking_trip_score) ||
                           (right_.fault_score >= cfg_.tracking_trip_score);
    if (fault_now && !telem_.tracking_fault) {
      telem_.tracking_fault_count++;
    }
    telem_.tracking_fault = fault_now;
  }

  if (cfg_.inter_txn_gap_us > 0) delayMicroseconds(cfg_.inter_txn_gap_us);
  writeRawPwm(telem_.pwm_l, telem_.pwm_r);

  // 7. Execution-time instrumentation
  const uint32_t exec_us = (uint32_t)(micros() - exec_start_us);
  telem_.last_exec_us = exec_us;
  if (exec_us > telem_.max_exec_us) telem_.max_exec_us = exec_us;

  return true;
}

uint8_t MotorDriver::xorChecksum(const char* data, size_t len) {
  uint8_t cs = 0;
  for (size_t i = 0; i < len; i++) {
    cs ^= (uint8_t)data[i];
  }
  return cs;
}

size_t MotorDriver::formatTelemetryLine(char* buf, size_t buf_size) const {
  if (!buf || buf_size < 16) return 0;
  char payload[112];
  int plen = snprintf(payload, sizeof(payload),
                      "T,%lu,%ld,%ld,%.3f,%.3f,%u,%d,%d",
                      (unsigned long)telem_.timestamp_us,
                      (long)telem_.enc_l,
                      (long)telem_.enc_r,
                      telem_.v_meas_mps,
                      telem_.w_meas_radps,
                      (unsigned)telem_.v_bat_mv,
                      (int)telem_.pwm_l,
                      (int)telem_.pwm_r);
  if (plen <= 0 || (size_t)plen >= sizeof(payload)) return 0;
  uint8_t cs = xorChecksum(payload, (size_t)plen);
  int total = snprintf(buf, buf_size, "%s*%02X\n", payload, (unsigned)cs);
  return (total > 0 && (size_t)total < buf_size) ? (size_t)total : 0;
}

size_t MotorDriver::formatDiagLine(char* buf, size_t buf_size) const {
  if (!buf || buf_size < 16) return 0;
  char payload[112];
  int plen = snprintf(payload, sizeof(payload),
                      "D,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%lu",
                      (unsigned long)telem_.last_exec_us,
                      (unsigned long)telem_.max_exec_us,
                      (unsigned long)telem_.i2c_error_count,
                      (unsigned long)telem_.write_retry_count,
                      (unsigned long)telem_.torn_read_count,
                      telem_.watchdog_active ? 1U : 0U,
                      telem_.i2c_fault ? 1U : 0U,
                      telem_.tracking_fault ? 1U : 0U,
                      (unsigned long)telem_.tracking_fault_count);
  if (plen <= 0 || (size_t)plen >= sizeof(payload)) return 0;
  uint8_t cs = xorChecksum(payload, (size_t)plen);
  int total = snprintf(buf, buf_size, "%s*%02X\n", payload, (unsigned)cs);
  return (total > 0 && (size_t)total < buf_size) ? (size_t)total : 0;
}

bool MotorDriver::handleSerialLine(char* line) {
  if (!line) return false;
  char* star = strchr(line, '*');
  if (!star || strlen(star + 1) < 2) return false;

  *star = '\0';
  char* endp = nullptr;
  unsigned long parsed_cs = strtoul(star + 1, &endp, 16);
  if (endp == star + 1 || *endp != '\0') return false;
  if (xorChecksum(line, strlen(line)) != (uint8_t)parsed_cs) return false;

  if ((line[0] == 'V' || line[0] == 'W') && line[1] == ',') {
    char* p1 = line + 2;
    char* p2 = strchr(p1, ',');
    if (!p2) return false;
    *p2 = '\0';
    float a = strtof(p1, nullptr);
    float b = strtof(p2 + 1, nullptr);
    if (!isfinite(a) || !isfinite(b)) return false;
    if (line[0] == 'V') setCommand(a, b);
    else                setWheelSpeeds(a, b);
    return true;
  }

  if (line[0] == 'S' && line[1] == '\0') {
    emergencyStop();
    last_cmd_ms_ = millis();
    return true;
  }

  if (line[0] == 'R' && line[1] == '\0') {
    resetState();
    return true;
  }

  if (line[0] == 'K' && line[1] == ',') {
    float vals[5];
    char* tok = strtok(line + 2, ",");
    int n = 0;
    while (tok && n < 5) {
      vals[n++] = strtof(tok, nullptr);
      tok = strtok(nullptr, ",");
    }
    if (n != 5) return false;
    for (int i = 0; i < 5; i++) {
      if (!isfinite(vals[i])) return false;
    }
    setGains(vals[0], vals[1], vals[2], vals[3], vals[4]);
    return true;
  }

  return false;
}
