#ifndef MOTOR_DRIVER_H_
#define MOTOR_DRIVER_H_

#include <Arduino.h>
#include <Wire.h>
#include <stddef.h>
#include <stdint.h>

class MotorDriver {
 public:
  static constexpr uint8_t kRegBatteryMv    = 0x00;  // uint16_t mV, little-endian
  static constexpr uint8_t kRegMotorType    = 0x14;  // 0: NoEnc, 1: TT, 2: N20, 3: JGB37-520
  static constexpr uint8_t kRegEncoderPol   = 0x15;  // 0 or 1
  static constexpr uint8_t kRegPwmDuty      = 0x1F;  // 4 x int8_t (-100..100)
  static constexpr uint8_t kRegSpeedClosed  = 0x33;  // 4 x int8_t (ticks/10ms)
  static constexpr uint8_t kRegEncoderTotal = 0x3C;  // 4 x int32_t (16 bytes)

  static constexpr int kMaxDelaySamples = 16;

  struct WheelGains {
    float kff;   // Feedforward gain [PWM / (rad/s)]
    float kp;    // Proportional gain [PWM / (rad/s)]
    float ki;    // Integral gain [PWM / rad]
    float u_dz;  // Coulomb deadzone normalized to v_nom_v [PWM]
  };

  struct Config {
    // I2C bus configuration
    int      sda_pin              = 21;
    int      scl_pin              = 22;
    uint32_t i2c_clock_hz         = 100000UL;
    uint8_t  i2c_addr             = 0x34;
    uint8_t  motor_type           = 0;
    uint8_t  encoder_polarity     = 0;
    uint32_t inter_txn_gap_us     = 200UL;

    // Motor / encoder channel sign conventions (M1=Left, M2=Right)
    int8_t left_pwm_sign          = +1;
    int8_t right_pwm_sign         = +1;
    int8_t left_enc_sign          = +1;
    int8_t right_enc_sign         = +1;

    // Chassis kinematics & calibration
    float wheel_radius_m          = 0.034f;
    float track_width_m           = 0.203f;
    float encoder_ppr             = 1490.0f;
    float med3_scale              = 1.0387f;

    // Timing & safety
    uint32_t control_period_us    = 10000UL;
    uint32_t bat_read_ms          = 200UL;
    uint32_t cmd_watchdog_ms      = 300UL;
    uint8_t  max_i2c_fails        = 10;
    int32_t  max_single_tick_jump = 160;

    // Software wheel-speed cap
    float    max_wheel_rad_s      = 20.0f;

    // Battery normalization
    float v_nom_v                 = 12.0f;
    float v_bat_min_v             = 9.0f;
    float v_bat_max_v             = 13.0f;
    float v_bat_lpf_alpha         = 0.20f;

    // 2-DOF delayed-reference parameters
    int   delay_samples           = 5;
    float ref_fb_tau_s            = 0.050f;

    // Online tracking-error monitor
    float   tracking_err_thresh_rad_s = 3.5f;
    float   tracking_min_ref_rad_s    = 2.0f;
    int8_t  tracking_min_pwm          = 35;
    int16_t tracking_trip_score       = 24;

    // Wheel gains
    WheelGains left_gains         = {3.8024f, 1.5960f, 34.568f, 3.07f};
    WheelGains right_gains        = {3.7821f, 1.5441f, 34.383f, 2.07f};
  };

  struct Telemetry {
    uint32_t timestamp_us         = 0;
    int32_t  enc_l                = 0;
    int32_t  enc_r                = 0;
    float    w_meas_l             = 0.0f;
    float    w_meas_r             = 0.0f;
    float    v_meas_mps           = 0.0f;
    float    w_meas_radps         = 0.0f;
    float    w_ref_l              = 0.0f;
    float    w_ref_r              = 0.0f;
    uint16_t v_bat_mv             = 0;
    int8_t   pwm_l                = 0;
    int8_t   pwm_r                = 0;
    uint8_t  last_i2c_err         = 0;
    uint32_t i2c_error_count      = 0;
    uint32_t write_retry_count    = 0;
    uint32_t torn_read_count      = 0;
    uint32_t tracking_fault_count = 0;
    uint32_t last_exec_us         = 0;
    uint32_t max_exec_us          = 0;
    bool     last_write_ok        = true;
    bool     watchdog_active      = true;
    bool     i2c_fault            = false;
    bool     tracking_fault       = false;
  };

  explicit MotorDriver(TwoWire& wire = Wire);
  MotorDriver(const Config& cfg, TwoWire& wire = Wire);

  bool begin(bool init_wire = true);
  bool ping();

  void setCommand(float v_mps, float w_radps);
  void setWheelSpeeds(float w_left_radps, float w_right_radps);
  void emergencyStop();
  void resetFilter();
  void resetState();

  void setCalibration(float wheel_radius_m, float track_width_m, float encoder_ppr, float med3_scale);
  bool setMotorType(uint8_t motor_type);
  bool setEncoderPolarity(uint8_t polarity);
  void setGains(float kp, float ki, float kff, float u_dz_l, float u_dz_r);
  void setWheelGains(bool is_left, const WheelGains& gains);

  bool update();

  const Telemetry& getTelemetry() const { return telem_; }
  const Config& getConfig() const { return cfg_; }

  size_t formatTelemetryLine(char* buf, size_t buf_size) const;
  size_t formatDiagLine(char* buf, size_t buf_size) const;
  bool handleSerialLine(char* line);

  static uint8_t xorChecksum(const char* data, size_t len);

  bool writeRawPwm(int8_t pwm_l, int8_t pwm_r);
  bool readEncoders(int32_t& enc_l, int32_t& enc_r);
  bool readBatteryMv(uint16_t& mv);

 private:
  enum class CmdMode : uint8_t { kTwist = 0, kWheels = 1 };

  struct WheelState {
    int32_t prev_enc                      = 0;
    int32_t d_hist[3]                     = {0, 0, 0};
    float   ref_buf[kMaxDelaySamples + 1] = {0.0f};
    float   ref_fb                        = 0.0f;
    float   last_w_ref                    = 0.0f;
    float   integ                         = 0.0f;
    int16_t fault_score                   = 0;
  };

  Config    cfg_{};
  TwoWire&  wire_;
  Telemetry telem_{};

  WheelState left_{};
  WheelState right_{};
  int        ref_idx_          = 0;
  int        delay_samples_    = 5;
  float      rad_per_tick_     = 0.0f;
  float      ts_s_             = 0.01f;
  float      alpha_ref_fb_     = 1.0f;
  float      v_bat_filt_mv_    = 12000.0f;

  CmdMode    cmd_mode_         = CmdMode::kTwist;
  float      target_v_         = 0.0f;
  float      target_w_         = 0.0f;
  float      target_wl_        = 0.0f;
  float      target_wr_        = 0.0f;

  bool       enc_initialized_  = false;
  bool       have_last_raw_    = false;
  int32_t    last_raw_l_       = 0;
  int32_t    last_raw_r_       = 0;
  uint32_t   last_enc_read_us_ = 0;
  uint8_t    consec_i2c_fails_ = 0;

  uint32_t   next_ctrl_us_     = 0;
  uint32_t   last_bat_ms_      = 0;
  uint32_t   last_cmd_ms_      = 0;

  static float   clampf(float v, float lo, float hi);
  static int32_t absDiffI32(int32_t a, int32_t b);
  static int32_t median3(int32_t a, int32_t b, int32_t c);

  void clearBuffersAndIntegrators();
  void applyWheelReferences(float w_ref_l, float w_ref_r);
  bool writeRegByte(uint8_t reg, uint8_t val);
  bool readEncodersOnce(int32_t& enc_l, int32_t& enc_r);
  int8_t stepWheelController(float w_ref, float w_ref_fb, float w_meas,
                             WheelState& st, const WheelGains& g,
                             float v_scale, float ts_s);
  void updateTrackingFault(float w_ref, float w_ref_fb, float w_meas,
                           int8_t pwm, WheelState& st);
};

#endif  // MOTOR_DRIVER_H_
