#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "imu_mpu6050.h"
#include "motor_driver.h"
#include "ultrasonic_sensor.h"

// ============================================================================
//  MCT443s Autonomous Mobile Robot — ESP32 Low-Level + BLE Dashboard Firmware
//  Integrates:
//    - MotorDriver      (Hiwonder I2C 0x34, 100 Hz 2-DOF PI+FF + encoders)
//    - Mpu6050Hal       (MPU-6050 I2C 0x68, yaw gyro fused with encoders)
//    - UltrasonicSensor (HC-SR04 GPIO 25/26, non-blocking FreeRTOS task Core 0)
//    - BLE UART Server  (Nordic UART Service "MCT443s-AMR" for Web Dashboard)
//
//  Coordinate Frame (ROS REP-103, matching simulation):
//    +X : forward along track [m]  (start = 0.0 m, finish = 10.0 m)
//    +Y : left [m]                 (right lane = 0.00 m, left lane = +0.40 m)
//    +Theta : counter-clockwise / left [rad]
//
//  Commands (USB Serial @ 115200 baud OR Bluetooth Dashboard):
//    GO1          -> Start Task 1 (10 m straight single-lane, odometry + IMU)
//    GO2          -> Start Task 2 (10 m two-lane obstacle avoidance + lane switch)
//    DRIVE,v,w    -> Manual teleop command (v [m/s], w [rad/s], 400 ms deadman)
//    STOP         -> Immediate emergency stop -> IDLE
//    CAL          -> Re-calibrate IMU gyro bias (keep robot still!) & reset pose
//    STATUS       -> Print one-shot status summary
//    HELP         -> Print available commands
//    Also accepts checksummed MotorDriver frames (V,v,w*CS, W,wl,wr*CS, S*CS)
//    for future Raspberry Pi high-level control.
// ============================================================================

namespace RobotConfig {
// ---- Wheel Direction Signs (M1 = Left, M2 = Right) ----
// Fixed so both wheels spin in the SAME direction.
// If BOTH wheels spin backward when commanded forward, flip both PWM & ENC signs to -1.
constexpr int8_t   kLeftPwmSign         = +1;
constexpr int8_t   kRightPwmSign        = +1;
constexpr int8_t   kLeftEncSign         = +1;
constexpr int8_t   kRightEncSign        = +1;

// ---- Bluetooth (BLE Nordic UART Service) ----
constexpr const char* kBleDeviceName    = "MCT443s-AMR";
constexpr const char* kBleServiceUuid   = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr const char* kBleRxCharUuid    = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
constexpr const char* kBleTxCharUuid    = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
constexpr uint32_t kManualWatchdogMs    = 450UL;  // Auto-stop if BLE drive button released

// ---- Startup & Physical Button ----
// 0 = Wait for Serial/BLE command or BOOT button (safest)
// 1 = Auto-start Task 1 after countdown
// 2 = Auto-start Task 2 after countdown
constexpr uint8_t  kAutoStartTask       = 0;
constexpr uint8_t  kBootButtonTask      = 2;
constexpr int      kBootButtonPin       = 0;      // ESP32 onboard BOOT button (active LOW)
constexpr uint32_t kStartCountdownMs    = 3000;

// ---- Track & Lane Geometry ----
constexpr float    kTrackLengthM        = 10.00f;
constexpr float    kRightLaneYM         = 0.00f;
constexpr float    kLeftLaneYM          = 0.40f;

// ---- Speed & Acceleration Limits ----
constexpr float    kWheelLinearMaxMps   = 0.64f;
constexpr float    kCruiseSpeedMps      = 0.45f;
constexpr float    kLaneChangeSpeedMps  = 0.32f;
constexpr float    kAccelMps2           = 0.45f;
constexpr float    kDecelMps2           = 0.90f;
constexpr float    kMinTurnSpeedMps     = 0.02f;

// ---- Straight-Lane Odometry + IMU Tracking Gains ----
constexpr float    kCruiseLatGain       = 1.80f;  // [rad / m]
constexpr float    kCruiseLatClip       = 0.30f;  // [rad]
constexpr float    kCruiseYawGain       = 2.20f;  // [rad/s per rad]
constexpr float    kCruiseTurnClip      = 0.80f;  // [rad/s]

// ---- Task 2 Obstacle Detection & Cubic Hermite Lane Switch ----
constexpr float    kEmergencyDistM      = 0.24f;
constexpr float    kTriggerDistMinM     = 0.15f;
constexpr float    kTriggerDistMaxM     = 1.25f;
constexpr uint8_t  kTriggerHitsRequired = 3;
constexpr float    kRearmMarginM        = 0.42f;
constexpr float    kSwitchLengthM       = 1.15f;
constexpr float    kSwitchLatGain       = 2.60f;
constexpr float    kSwitchLatClip       = 0.40f;
constexpr float    kSwitchYawGain       = 2.80f;
constexpr float    kSwitchTurnClip      = 1.10f;
constexpr float    kExitYTolM           = 0.06f;
constexpr float    kExitYawTolRad       = 0.15f;
constexpr float    kSwitchMaxOverrunM   = 0.60f;

// ---- Ultrasonic Background Polling (Core 0) ----
constexpr uint32_t kUsEchoTimeoutUs     = 18000UL;  // ~3.0 m max round-trip
constexpr uint32_t kUsPeriodMs          = 55UL;     // ~18 Hz
constexpr uint8_t  kUsMissesForClear    = 2;
constexpr uint32_t kUsStaleMs           = 500UL;

// ---- Telemetry Reporting ----
constexpr uint32_t kStatusPrintMs       = 200UL;    // 5 Hz BLE / human status
constexpr uint32_t kRosStreamMs         = 50UL;     // 20 Hz ROS 2 bridge telemetry
constexpr uint32_t kInterDeviceGapUs    = 200UL;    // I2C gap between 0x34 and 0x68
}  // namespace RobotConfig

// ============================================================================
//  Global Hardware Instances
// ============================================================================
MotorDriver::Config makeMotorConfig() {
  MotorDriver::Config cfg;
  cfg.left_pwm_sign  = RobotConfig::kLeftPwmSign;
  cfg.right_pwm_sign = RobotConfig::kRightPwmSign;
  cfg.left_enc_sign  = RobotConfig::kLeftEncSign;
  cfg.right_enc_sign = RobotConfig::kRightEncSign;
  return cfg;
}

MotorDriver      g_motor(makeMotorConfig(), Wire);
Mpu6050Hal       g_imu(Wire);
UltrasonicSensor g_ultrasonic;

// ============================================================================
//  Shared Ultrasonic State (Written by Core 0, Read by Core 1)
// ============================================================================
struct UltrasonicShared {
  float    dist_m       = INFINITY;
  uint32_t last_read_ms = 0;
  uint32_t seq          = 0;
  bool     has_obstacle = false;
};

portMUX_TYPE     g_us_mux         = portMUX_INITIALIZER_UNLOCKED;
UltrasonicShared g_us_shared{};
TaskHandle_t     g_us_task_handle = nullptr;
volatile bool    g_us_reset_req   = false;

// ============================================================================
//  BLE UART State & Thread-Safe RX Command Queue
// ============================================================================
BLEServer*         g_ble_server    = nullptr;
BLECharacteristic* g_ble_tx_char   = nullptr;
volatile bool      g_ble_connected = false;
volatile bool      g_ble_just_disc = false;

constexpr size_t kBleQueueDepth   = 6;
constexpr size_t kBleMaxLineLen   = 96;
portMUX_TYPE     g_ble_mux        = portMUX_INITIALIZER_UNLOCKED;
char             g_ble_q[kBleQueueDepth][kBleMaxLineLen];
volatile uint8_t g_ble_q_head     = 0;
volatile uint8_t g_ble_q_tail     = 0;

void enqueueBleLine(const char* src, size_t len) {
  if (!src || len == 0) return;
  portENTER_CRITICAL(&g_ble_mux);
  uint8_t next_head = (uint8_t)((g_ble_q_head + 1U) % kBleQueueDepth);
  if (next_head != g_ble_q_tail) {
    size_t copy_len = (len >= kBleMaxLineLen) ? (kBleMaxLineLen - 1U) : len;
    memcpy(g_ble_q[g_ble_q_head], src, copy_len);
    g_ble_q[g_ble_q_head][copy_len] = '\0';
    g_ble_q_head = next_head;
  }
  portEXIT_CRITICAL(&g_ble_mux);
}

bool dequeueBleLine(char* dst, size_t dst_size) {
  bool got = false;
  portENTER_CRITICAL(&g_ble_mux);
  if (g_ble_q_tail != g_ble_q_head) {
    strncpy(dst, g_ble_q[g_ble_q_tail], dst_size - 1U);
    dst[dst_size - 1U] = '\0';
    g_ble_q_tail = (uint8_t)((g_ble_q_tail + 1U) % kBleQueueDepth);
    got = true;
  }
  portEXIT_CRITICAL(&g_ble_mux);
  return got;
}

void bleSendText(const char* text) {
  if (!g_ble_connected || g_ble_tx_char == nullptr || !text) return;
  const size_t len = strlen(text);
  if (len == 0) return;
  g_ble_tx_char->setValue((uint8_t*)text, len);
  g_ble_tx_char->notify();
}

void logBoth(const char* msg) {
  Serial.print(msg);
  bleSendText(msg);
}

class BleServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer* /*pServer*/) override {
    g_ble_connected = true;
  }
  void onDisconnect(BLEServer* pServer) override {
    g_ble_connected = false;
    g_ble_just_disc = true;
    pServer->getAdvertising()->start();
  }
};

class BleRxCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    // getData()/getLength() works on both ESP32 Arduino Core 2.x and 3.x
    const uint8_t* data = pChar->getData();
    const size_t   len  = pChar->getLength();
    if (!data || len == 0) return;

    char   line[kBleMaxLineLen];
    size_t idx = 0;
    for (size_t i = 0; i < len; ++i) {
      const char c = (char)data[i];
      if (c == '\n' || c == '\r') {
        if (idx > 0) {
          line[idx] = '\0';
          enqueueBleLine(line, idx);
          idx = 0;
        }
      } else if (idx + 1U < sizeof(line)) {
        line[idx++] = c;
      }
    }
    if (idx > 0) {
      line[idx] = '\0';
      enqueueBleLine(line, idx);
    }
  }
};

void initBleUart() {
  BLEDevice::init(RobotConfig::kBleDeviceName);
  BLEDevice::setMTU(185);
  g_ble_server = BLEDevice::createServer();
  g_ble_server->setCallbacks(new BleServerCb());

  BLEService* service = g_ble_server->createService(RobotConfig::kBleServiceUuid);

  g_ble_tx_char = service->createCharacteristic(
      RobotConfig::kBleTxCharUuid,
      BLECharacteristic::PROPERTY_NOTIFY);
  g_ble_tx_char->addDescriptor(new BLE2902());

  BLECharacteristic* rx_char = service->createCharacteristic(
      RobotConfig::kBleRxCharUuid,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx_char->setCallbacks(new BleRxCb());

  service->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(RobotConfig::kBleServiceUuid);
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);
  adv->start();
}

// ============================================================================
//  Fused Odometry & Autonomous State
// ============================================================================
struct OdometryState {
  float    x            = 0.0f;
  float    y            = 0.0f;
  float    theta        = 0.0f;
  float    wz_radps     = 0.0f;
  int32_t  prev_enc_l   = 0;
  int32_t  prev_enc_r   = 0;
  uint32_t last_us      = 0;
  bool     initialized  = false;
};

enum class RunMode : uint8_t {
  kIdle = 0,
  kCountdown,
  kTask1,
  kTask2,
  kManual,
  kExternalCmd,
  kFinished,
  kFault
};

struct AutonomyState {
  RunMode     mode               = RunMode::kIdle;
  uint8_t     pending_task       = 2;
  uint32_t    countdown_start_ms = 0;
  uint32_t    run_start_ms       = 0;
  float       cmd_v              = 0.0f;
  float       cmd_w              = 0.0f;

  // Manual Bluetooth teleop state
  float       manual_v           = 0.0f;
  float       manual_w           = 0.0f;
  uint32_t    manual_last_ms     = 0;

  // Task 2 lane-switching state
  float       target_lane_y      = RobotConfig::kRightLaneYM;
  uint8_t     switches           = 0;
  bool        changing_lane      = false;
  float       switch_x0          = 0.0f;
  float       switch_y0          = 0.0f;
  float       switch_y_goal      = RobotConfig::kRightLaneYM;
  float       rearm_x            = -1e6f;
  uint8_t     obstacle_hits      = 0;
  uint32_t    last_us_seq        = 0;

  // Latest ultrasonic snapshot
  float       front_dist_m       = INFINITY;
  const char* substate           = "IDLE";
};

OdometryState g_odom{};
ImuSample     g_last_imu{};
AutonomyState g_auto{};

char     g_serial_buf[128];
size_t   g_serial_len      = 0;
bool     g_btn_prev_high   = true;
uint32_t g_btn_last_change = 0;
uint32_t g_last_status_ms  = 0;
uint32_t g_last_ros_ms     = 0;
bool     g_ros_stream_on   = false;

// ============================================================================
//  Math Helpers
// ============================================================================
static inline float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static inline float wrapAngle(float a) {
  return atan2f(sinf(a), cosf(a));
}

static const char* modeName(uint8_t m) {
  switch (static_cast<RunMode>(m)) {
    case RunMode::kIdle:        return "IDLE";
    case RunMode::kCountdown:   return "COUNTDOWN";
    case RunMode::kTask1:       return "TASK1";
    case RunMode::kTask2:       return "TASK2";
    case RunMode::kManual:      return "MANUAL";
    case RunMode::kExternalCmd: return "EXT_CMD";
    case RunMode::kFinished:    return "FINISHED";
    case RunMode::kFault:       return "FAULT";
    default:                    return "UNKNOWN";
  }
}

// ============================================================================
//  Core 0 Background Task: Non-Blocking Ultrasonic Polling
// ============================================================================
void ultrasonicTask(void* /*param*/) {
  uint8_t consec_misses = 0;

  for (;;) {
    if (g_us_reset_req) {
      g_us_reset_req = false;
      g_ultrasonic.resetFilter();
      consec_misses = 0;
    }

    float dist_m = INFINITY;
    const bool ok = g_ultrasonic.readDistanceMeters(dist_m);
    const uint32_t now_ms = millis();

    if (ok && isfinite(dist_m)) {
      consec_misses = 0;
      portENTER_CRITICAL(&g_us_mux);
      g_us_shared.dist_m       = dist_m;
      g_us_shared.has_obstacle = true;
      g_us_shared.last_read_ms = now_ms;
      g_us_shared.seq++;
      portEXIT_CRITICAL(&g_us_mux);
    } else {
      if (consec_misses < 255) consec_misses++;
      if (consec_misses >= RobotConfig::kUsMissesForClear) {
        portENTER_CRITICAL(&g_us_mux);
        g_us_shared.dist_m       = INFINITY;
        g_us_shared.has_obstacle = false;
        g_us_shared.last_read_ms = now_ms;
        g_us_shared.seq++;
        portEXIT_CRITICAL(&g_us_mux);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(RobotConfig::kUsPeriodMs));
  }
}

void readUltrasonicSnapshot(float& dist_m, uint32_t& last_read_ms, uint32_t& seq) {
  portENTER_CRITICAL(&g_us_mux);
  dist_m       = g_us_shared.dist_m;
  last_read_ms = g_us_shared.last_read_ms;
  seq          = g_us_shared.seq;
  portEXIT_CRITICAL(&g_us_mux);
}

// ============================================================================
//  Odometry & Calibration Routines
// ============================================================================
void resetOdometry() {
  const auto& t = g_motor.getTelemetry();
  g_odom.x           = 0.0f;
  g_odom.y           = 0.0f;
  g_odom.theta       = 0.0f;
  g_odom.wz_radps    = 0.0f;
  g_odom.prev_enc_l  = t.enc_l;
  g_odom.prev_enc_r  = t.enc_r;
  g_odom.last_us     = micros();
  g_odom.initialized = true;
}

void updateOdometry(const MotorDriver::Telemetry& telem, const ImuSample& imu_sample) {
  const uint32_t now_us = micros();
  if (!g_odom.initialized) {
    resetOdometry();
    return;
  }

  float dt = (float)(now_us - g_odom.last_us) * 1e-6f;
  g_odom.last_us = now_us;
  if (dt <= 0.0f || dt > 0.10f) {
    dt = (float)g_motor.getConfig().control_period_us * 1e-6f;
  }

  const int32_t dL = telem.enc_l - g_odom.prev_enc_l;
  const int32_t dR = telem.enc_r - g_odom.prev_enc_r;
  g_odom.prev_enc_l = telem.enc_l;
  g_odom.prev_enc_r = telem.enc_r;

  float ds = 0.0f;
  if (abs(dL) < 500 && abs(dR) < 500) {
    const auto& cfg = g_motor.getConfig();
    const float rad_per_tick = (2.0f * (float)M_PI) / cfg.encoder_ppr;
    ds = 0.5f * (float)(dL + dR) * rad_per_tick * cfg.wheel_radius_m;
  } else {
    ds = telem.v_meas_mps * dt;
  }

  float wz = imu_sample.ok ? imu_sample.gz : telem.w_meas_radps;
  if (fabsf(telem.v_meas_mps) < 0.01f && fabsf(wz) < 0.008f) {
    wz = 0.0f;
  }

  g_odom.wz_radps = wz;
  const float theta_mid = g_odom.theta + 0.5f * wz * dt;
  g_odom.x     += ds * cosf(theta_mid);
  g_odom.y     += ds * sinf(theta_mid);
  g_odom.theta  = wrapAngle(g_odom.theta + wz * dt);
}

bool runImuCalibration() {
  g_motor.emergencyStop();
  logBoth("[CAL] Keep robot completely still for 3 seconds...\n");
  delay(250);

  if (!g_imu.isReady()) {
    logBoth("[CAL] IMU not ready!\n");
    return false;
  }

  const bool ok = g_imu.calibrateGyroBias(300, 0.60f, 10);
  char msg[112];
  if (ok) {
    snprintf(msg, sizeof(msg), "[CAL] OK | gz_bias=%.5f rad/s | std=%.3f deg/s\n",
             g_imu.getGyroZBiasRadS(), g_imu.getCalibStdDps());
    logBoth(msg);
    resetOdometry();
  } else {
    snprintf(msg, sizeof(msg), "[CAL] FAILED (robot moved? std=%.3f deg/s). Retry CAL.\n",
             g_imu.getCalibStdDps());
    logBoth(msg);
  }
  return ok;
}

// ============================================================================
//  Mode Transitions
// ============================================================================
void enterIdle(const char* reason) {
  g_motor.emergencyStop();
  g_auto.mode          = RunMode::kIdle;
  g_auto.cmd_v         = 0.0f;
  g_auto.cmd_w         = 0.0f;
  g_auto.manual_v      = 0.0f;
  g_auto.manual_w      = 0.0f;
  g_auto.changing_lane = false;
  g_auto.obstacle_hits = 0;
  g_auto.substate      = reason;

  char msg[80];
  snprintf(msg, sizeof(msg), "[STATE] -> IDLE (%s)\n", reason);
  logBoth(msg);
}

void beginCountdown(uint8_t task_num) {
  if (task_num != 1 && task_num != 2) return;
  g_motor.emergencyStop();
  g_auto.mode               = RunMode::kCountdown;
  g_auto.pending_task       = task_num;
  g_auto.countdown_start_ms = millis();
  g_auto.substate           = "COUNTDOWN";

  char msg[96];
  snprintf(msg, sizeof(msg), "[STATE] Starting Task %u in %.1f s...\n",
           (unsigned)task_num, RobotConfig::kStartCountdownMs * 0.001f);
  logBoth(msg);
}

void launchTask(uint8_t task_num) {
  g_motor.resetFilter();
  g_us_reset_req = true;
  resetOdometry();

  g_auto.mode          = (task_num == 1) ? RunMode::kTask1 : RunMode::kTask2;
  g_auto.run_start_ms  = millis();
  g_auto.cmd_v         = 0.0f;
  g_auto.cmd_w         = 0.0f;
  g_auto.target_lane_y = RobotConfig::kRightLaneYM;
  g_auto.switches      = 0;
  g_auto.changing_lane = false;
  g_auto.switch_x0     = 0.0f;
  g_auto.switch_y0     = 0.0f;
  g_auto.switch_y_goal = RobotConfig::kRightLaneYM;
  g_auto.rearm_x       = -1e6f;
  g_auto.obstacle_hits = 0;
  g_auto.substate      = "LAUNCH";

  char msg[64];
  snprintf(msg, sizeof(msg), "[STATE] -> RUNNING TASK %u\n", (unsigned)task_num);
  logBoth(msg);
}

// ============================================================================
//  Autonomous & Manual Motion Controller (Runs at 100 Hz on Core 1)
// ============================================================================
void stepAutonomy(float dt_s, const MotorDriver::Telemetry& telem) {
  // Handle BLE disconnect safety for manual teleop
  if (g_ble_just_disc) {
    g_ble_just_disc = false;
    Serial.println(F("[BLE] Client disconnected"));
    if (g_auto.mode == RunMode::kManual) {
      enterIdle("BLE_DISCONNECT");
    }
  }

  // Check hardware faults first
  if (telem.i2c_fault) {
    g_motor.emergencyStop();
    g_auto.mode     = RunMode::kFault;
    g_auto.cmd_v    = 0.0f;
    g_auto.cmd_w    = 0.0f;
    g_auto.substate = "I2C_FAULT";
    logBoth("[FAULT] MotorDriver I2C fault! Motors stopped.\n");
    return;
  }

  // Read latest ultrasonic snapshot
  float    us_dist_m  = INFINITY;
  uint32_t us_read_ms = 0;
  uint32_t us_seq     = 0;
  readUltrasonicSnapshot(us_dist_m, us_read_ms, us_seq);
  const uint32_t now_ms = millis();
  const bool us_fresh = (us_seq > 0) && ((now_ms - us_read_ms) <= RobotConfig::kUsStaleMs);
  const float front_m = us_fresh ? us_dist_m : INFINITY;
  g_auto.front_dist_m = front_m;

  // Update consecutive obstacle hit counter ONLY on genuinely new pings
  if (us_seq != g_auto.last_us_seq) {
    g_auto.last_us_seq = us_seq;
    if (us_fresh && front_m >= RobotConfig::kTriggerDistMinM &&
        front_m <= RobotConfig::kTriggerDistMaxM) {
      if (g_auto.obstacle_hits < 255) g_auto.obstacle_hits++;
    } else {
      g_auto.obstacle_hits = 0;
    }
  }

  // Manual Bluetooth dashboard control mode
  if (g_auto.mode == RunMode::kManual) {
    if ((now_ms - g_auto.manual_last_ms) > RobotConfig::kManualWatchdogMs) {
      g_auto.manual_v = 0.0f;
      g_auto.manual_w = 0.0f;
      g_auto.cmd_v    = 0.0f;
      g_auto.cmd_w    = 0.0f;
      g_auto.substate = "MANUAL_HOLD";
      g_motor.setCommand(0.0f, 0.0f);
      return;
    }

    float v_req = clampf(g_auto.manual_v, -RobotConfig::kWheelLinearMaxMps, RobotConfig::kWheelLinearMaxMps);
    float w_req = clampf(g_auto.manual_w, -2.5f, 2.5f);

    // Prevent driving forward into an obstacle in manual mode (reverse/turn still allowed)
    if (v_req > 0.0f && front_m < RobotConfig::kEmergencyDistM) {
      v_req           = 0.0f;
      g_auto.substate = "MANUAL_BLOCKED";
    } else {
      g_auto.substate = "MANUAL_DRIVE";
    }

    g_auto.cmd_v = v_req;
    g_auto.cmd_w = w_req;
    g_motor.setCommand(v_req, w_req);
    return;
  }

  if (g_auto.mode == RunMode::kCountdown) {
    g_motor.emergencyStop();
    if ((now_ms - g_auto.countdown_start_ms) >= RobotConfig::kStartCountdownMs) {
      launchTask(g_auto.pending_task);
    }
    return;
  }

  if (g_auto.mode != RunMode::kTask1 && g_auto.mode != RunMode::kTask2) {
    return;
  }

  // Compute remaining track distance & smooth braking threshold
  const float dist_remaining = RobotConfig::kTrackLengthM - g_odom.x;
  const float stopping_dist =
      (g_auto.cmd_v * g_auto.cmd_v) / (2.0f * RobotConfig::kDecelMps2) + 0.05f;

  float target_v = 0.0f;
  float raw_w    = 0.0f;
  bool  braking  = false;

  // 1. Emergency obstacle proximity check
  if (front_m < RobotConfig::kEmergencyDistM) {
    g_auto.cmd_v    = 0.0f;
    g_auto.cmd_w    = 0.0f;
    g_auto.substate = "OBSTACLE_TOO_CLOSE";
    g_motor.setCommand(0.0f, 0.0f);
    return;
  }

  // 2. Finish-line braking check
  const bool ready_to_finish =
      (g_auto.mode == RunMode::kTask1) ||
      (g_auto.mode == RunMode::kTask2 && !g_auto.changing_lane);

  if (ready_to_finish && dist_remaining <= stopping_dist) {
    braking         = true;
    target_v        = 0.0f;
    raw_w           = clampf(-RobotConfig::kCruiseYawGain * g_odom.theta,
                             -RobotConfig::kCruiseTurnClip, RobotConfig::kCruiseTurnClip);
    g_auto.substate = "BRAKING";
  } else if (g_auto.mode == RunMode::kTask1) {
    // ---- TASK 1: Straight single-lane following (odometry + IMU) ----
    const float y_err     = RobotConfig::kRightLaneYM - g_odom.y;
    const float theta_des = clampf(RobotConfig::kCruiseLatGain * y_err,
                                   -RobotConfig::kCruiseLatClip, RobotConfig::kCruiseLatClip);
    const float h_err     = wrapAngle(theta_des - g_odom.theta);
    raw_w                 = clampf(RobotConfig::kCruiseYawGain * h_err,
                                   -RobotConfig::kCruiseTurnClip, RobotConfig::kCruiseTurnClip);
    target_v              = RobotConfig::kCruiseSpeedMps;
    g_auto.substate       = "LANE_FOLLOW";
  } else {
    // ---- TASK 2: Two-lane obstacle avoidance with cubic Hermite lane switching ----
    if (g_auto.switches < 2 && !g_auto.changing_lane &&
        g_odom.x > g_auto.rearm_x &&
        g_auto.obstacle_hits >= RobotConfig::kTriggerHitsRequired) {
      g_auto.switches++;
      g_auto.changing_lane = true;
      g_auto.switch_x0     = g_odom.x;
      g_auto.switch_y0     = g_odom.y;
      g_auto.switch_y_goal = (g_auto.switches == 1)
                                 ? RobotConfig::kLeftLaneYM
                                 : RobotConfig::kRightLaneYM;
      g_auto.target_lane_y = g_auto.switch_y_goal;
      g_auto.rearm_x       = g_odom.x + front_m + RobotConfig::kRearmMarginM;

      char msg[112];
      snprintf(msg, sizeof(msg), "[TASK2] Obstacle at %.2f m -> Switch #%u to %s lane\n",
               front_m, (unsigned)g_auto.switches,
               (g_auto.switches == 1) ? "LEFT" : "RIGHT");
      logBoth(msg);
    }

    if (g_auto.changing_lane) {
      const float dx    = g_odom.x - g_auto.switch_x0;
      const float u     = clampf(dx / RobotConfig::kSwitchLengthM, 0.0f, 1.0f);
      const float span  = g_auto.switch_y_goal - g_auto.switch_y0;
      const float y_ref = g_auto.switch_y0 + span * u * u * (3.0f - 2.0f * u);
      const float slope = span * 6.0f * u * (1.0f - u) / RobotConfig::kSwitchLengthM;

      const float lat_corr  = clampf(RobotConfig::kSwitchLatGain * (y_ref - g_odom.y),
                                     -RobotConfig::kSwitchLatClip, RobotConfig::kSwitchLatClip);
      const float theta_des = atan2f(slope, 1.0f) + lat_corr;
      const float h_err     = wrapAngle(theta_des - g_odom.theta);

      raw_w    = clampf(RobotConfig::kSwitchYawGain * h_err,
                        -RobotConfig::kSwitchTurnClip, RobotConfig::kSwitchTurnClip);
      target_v = RobotConfig::kLaneChangeSpeedMps;
      g_auto.substate = (g_auto.switches == 1) ? "SWITCH_LEFT" : "SWITCH_RIGHT";

      const bool settled = (u >= 1.0f) &&
                           (fabsf(g_odom.y - g_auto.switch_y_goal) < RobotConfig::kExitYTolM) &&
                           (fabsf(g_odom.theta) < RobotConfig::kExitYawTolRad);
      const bool overrun = (dx >= (RobotConfig::kSwitchLengthM + RobotConfig::kSwitchMaxOverrunM));

      if (settled || overrun) {
        g_auto.changing_lane = false;
        g_auto.obstacle_hits = 0;
        char msg[112];
        snprintf(msg, sizeof(msg), "[TASK2] Switch #%u done at x=%.2f y=%.2f th=%.1fdeg\n",
                 (unsigned)g_auto.switches, g_odom.x, g_odom.y, g_odom.theta * 57.2957795f);
        logBoth(msg);
      }
    } else {
      const float y_err     = g_auto.target_lane_y - g_odom.y;
      const float theta_des = clampf(RobotConfig::kCruiseLatGain * y_err,
                                     -RobotConfig::kCruiseLatClip, RobotConfig::kCruiseLatClip);
      const float h_err     = wrapAngle(theta_des - g_odom.theta);
      raw_w                 = clampf(RobotConfig::kCruiseYawGain * h_err,
                                     -RobotConfig::kCruiseTurnClip, RobotConfig::kCruiseTurnClip);
      target_v              = RobotConfig::kCruiseSpeedMps;
      g_auto.substate       = (g_auto.target_lane_y > 0.20f) ? "CRUISE_LEFT" : "CRUISE_RIGHT";
    }
  }

  // 3. Smooth linear velocity ramp
  const float max_dv = ((target_v > g_auto.cmd_v) ? RobotConfig::kAccelMps2 : RobotConfig::kDecelMps2) * dt_s;
  g_auto.cmd_v += clampf(target_v - g_auto.cmd_v, -max_dv, max_dv);
  if (g_auto.cmd_v < 0.0f) g_auto.cmd_v = 0.0f;

  // 4. Differential-drive wheel-speed saturation guard
  const float half_track = 0.5f * g_motor.getConfig().track_width_m;
  const float turn_limit = fmaxf(0.0f, (RobotConfig::kWheelLinearMaxMps - fabsf(g_auto.cmd_v)) / half_track);
  g_auto.cmd_w = (g_auto.cmd_v > RobotConfig::kMinTurnSpeedMps)
                     ? clampf(raw_w, -turn_limit, turn_limit)
                     : 0.0f;

  // 5. Check completion
  if (braking && g_auto.cmd_v < 0.005f && dist_remaining <= 0.15f) {
    g_motor.emergencyStop();
    g_auto.mode     = RunMode::kFinished;
    g_auto.cmd_v    = 0.0f;
    g_auto.cmd_w    = 0.0f;
    g_auto.substate = "FINISHED";
    const float elapsed_s = (float)(now_ms - g_auto.run_start_ms) * 0.001f;
    char msg[112];
    snprintf(msg, sizeof(msg), "[DONE] Finished in %.2f s | x=%.2f y=%.2f th=%.1fdeg\n",
             elapsed_s, g_odom.x, g_odom.y, g_odom.theta * 57.2957795f);
    logBoth(msg);
    return;
  }

  g_motor.setCommand(g_auto.cmd_v, g_auto.cmd_w);
}

// ============================================================================
//  Telemetry & Command Interface (USB Serial + BLE Dashboard)
// ============================================================================
void printHelp() {
  Serial.println(F("Commands (Serial or BLE):"));
  Serial.println(F("  GO1        - Start Task 1 (10 m straight lane following)"));
  Serial.println(F("  GO2        - Start Task 2 (10 m obstacle avoidance + lane switch)"));
  Serial.println(F("  DRIVE,v,w  - Manual drive (v m/s, w rad/s)"));
  Serial.println(F("  STOP       - Emergency stop -> IDLE"));
  Serial.println(F("  CAL        - Calibrate MPU-6050 gyro bias & zero odometry"));
  Serial.println(F("  STATUS     - Print pose, ultrasonic, battery, and fault status"));
}

void publishRosFrame() {
  const auto& t = g_motor.getTelemetry();
  const float us_val = isfinite(g_auto.front_dist_m) ? g_auto.front_dist_m : 9.99f;
  char payload[128];
  int plen = snprintf(payload, sizeof(payload),
                      "ROS,%.4f,%.4f,%.5f,%.4f,%.4f,%.5f,%.3f,%.2f,%u,%u",
                      g_odom.x,
                      g_odom.y,
                      g_odom.theta,
                      t.v_meas_mps,
                      t.w_meas_radps,
                      g_odom.wz_radps,
                      us_val,
                      t.v_bat_mv * 0.001f,
                      t.i2c_fault ? 1U : 0U,
                      t.tracking_fault ? 1U : 0U);
  if (plen > 0 && (size_t)plen < sizeof(payload)) {
    const uint8_t cs = MotorDriver::xorChecksum(payload, (size_t)plen);
    Serial.printf("%s*%02X\n", payload, (unsigned)cs);
  }
}

void publishTelemetry(bool force_serial) {
  const auto& t = g_motor.getTelemetry();
  const float us_val = isfinite(g_auto.front_dist_m) ? g_auto.front_dist_m : 9.99f;

  // Compact CSV packet for Bluetooth Dashboard
  if (g_ble_connected) {
    char ble_line[128];
    snprintf(ble_line, sizeof(ble_line),
             "TEL,%s,%s,%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%u,%u\n",
             modeName(static_cast<uint8_t>(g_auto.mode)),
             g_auto.substate,
             g_odom.x,
             g_odom.y,
             g_odom.theta * 57.2957795f,
             t.v_meas_mps,
             g_auto.cmd_v,
             g_auto.cmd_w,
             us_val,
             t.v_bat_mv * 0.001f,
             (int)t.pwm_l,
             (int)t.pwm_r,
             t.i2c_fault ? 1U : 0U,
             t.tracking_fault ? 1U : 0U);
    bleSendText(ble_line);
  }

  if (!g_ros_stream_on &&
      (force_serial || g_auto.mode == RunMode::kTask1 || g_auto.mode == RunMode::kTask2 ||
       g_auto.mode == RunMode::kCountdown || g_auto.mode == RunMode::kManual)) {
    Serial.printf("[%s/%s] x=%.2f y=%.2f th=%.1fdeg | v=%.2f(%.2f) w=%.2f | us=%.2fm | bat=%.2fV | pwm=%d,%d | faults=%u/%u\n",
                  modeName(static_cast<uint8_t>(g_auto.mode)),
                  g_auto.substate,
                  g_odom.x,
                  g_odom.y,
                  g_odom.theta * 57.2957795f,
                  t.v_meas_mps,
                  g_auto.cmd_v,
                  g_auto.cmd_w,
                  us_val,
                  t.v_bat_mv * 0.001f,
                  (int)t.pwm_l,
                  (int)t.pwm_r,
                  t.i2c_fault ? 1U : 0U,
                  t.tracking_fault ? 1U : 0U);
  }
}

void processCommandLine(char* line) {
  size_t n = strlen(line);
  while (n > 0 && (line[n - 1] == '\r' || line[n - 1] == '\n' || line[n - 1] == ' ')) {
    line[--n] = '\0';
  }
  if (n == 0) return;

  // Checksummed MotorDriver protocol (Raspberry Pi ROS 2 hardware bridge)
  if (strchr(line, '*') != nullptr) {
    if (g_motor.handleSerialLine(line)) {
      if (line[0] == 'V' || line[0] == 'W') {
        g_auto.mode     = RunMode::kExternalCmd;
        g_auto.substate = "PI_ROS2";
        g_ros_stream_on = true;
      } else if (line[0] == 'S') {
        enterIdle("SERIAL_STOP");
      } else if (line[0] == 'R') {
        resetOdometry();
      }
    }
    return;
  }

  if (strcasecmp(line, "ROS_ON") == 0) {
    g_ros_stream_on = true;
    return;
  }
  if (strcasecmp(line, "ROS_OFF") == 0) {
    g_ros_stream_on = false;
    return;
  }

  // Manual dashboard drive: DRIVE,v,w
  if (strncasecmp(line, "DRIVE,", 6) == 0) {
    char* p1 = line + 6;
    char* p2 = strchr(p1, ',');
    if (p2) {
      *p2 = '\0';
      const float v = strtof(p1, nullptr);
      const float w = strtof(p2 + 1, nullptr);
      if (isfinite(v) && isfinite(w)) {
        g_auto.mode           = RunMode::kManual;
        g_auto.manual_v       = v;
        g_auto.manual_w       = w;
        g_auto.manual_last_ms = millis();
      }
    }
    return;
  }

  if (strcasecmp(line, "GO1") == 0) {
    beginCountdown(1);
  } else if (strcasecmp(line, "GO2") == 0) {
    beginCountdown(2);
  } else if (strcasecmp(line, "STOP") == 0 || strcasecmp(line, "S") == 0) {
    enterIdle("USER_STOP");
  } else if (strcasecmp(line, "CAL") == 0) {
    enterIdle("CALIBRATING");
    runImuCalibration();
  } else if (strcasecmp(line, "ZERO") == 0) {
    resetOdometry();
    logBoth("[ODOM] Pose reset to (0, 0, 0)\n");
  } else if (strcasecmp(line, "STATUS") == 0) {
    publishTelemetry(true);
  } else if (strcasecmp(line, "HELP") == 0) {
    printHelp();
  } else {
    char msg[96];
    snprintf(msg, sizeof(msg), "[CMD] Unknown: '%s'\n", line);
    logBoth(msg);
  }
}

void pollSerialAndBle() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (g_serial_len > 0) {
        g_serial_buf[g_serial_len] = '\0';
        processCommandLine(g_serial_buf);
        g_serial_len = 0;
      }
    } else if (g_serial_len + 1 < sizeof(g_serial_buf)) {
      g_serial_buf[g_serial_len++] = c;
    } else {
      g_serial_len = 0;
    }
  }

  char ble_cmd[kBleMaxLineLen];
  while (dequeueBleLine(ble_cmd, sizeof(ble_cmd))) {
    processCommandLine(ble_cmd);
  }
}

void pollBootButton() {
  const bool high_now = (digitalRead(RobotConfig::kBootButtonPin) == HIGH);
  const uint32_t now_ms = millis();
  if (high_now != g_btn_prev_high && (now_ms - g_btn_last_change) > 60UL) {
    g_btn_last_change = now_ms;
    g_btn_prev_high   = high_now;
    if (!high_now) {
      if (g_auto.mode == RunMode::kIdle || g_auto.mode == RunMode::kFinished ||
          g_auto.mode == RunMode::kFault) {
        beginCountdown(RobotConfig::kBootButtonTask);
      } else {
        enterIdle("BOOT_BTN_STOP");
      }
    }
  }
}

// ============================================================================
//  Arduino Setup & Main 100 Hz Control Loop (Core 1)
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println(F("\n=== MCT443s ESP32 Autonomous + BLE Dashboard Controller ==="));

  pinMode(RobotConfig::kBootButtonPin, INPUT_PULLUP);

  // 1. Initialize MotorDriver (owns shared Wire bus: SDA=21, SCL=22, 100 kHz)
  if (!g_motor.begin(true)) {
    Serial.println(F("[INIT] ERROR: MotorDriver (0x34) not responding on I2C!"));
    g_auto.mode     = RunMode::kFault;
    g_auto.substate = "MOTOR_INIT_FAIL";
  } else {
    Serial.printf("[INIT] MotorDriver OK | Vbat=%.2f V | Signs L=%+d R=%+d\n",
                  g_motor.getTelemetry().v_bat_mv * 0.001f,
                  (int)RobotConfig::kLeftPwmSign, (int)RobotConfig::kRightPwmSign);
  }
  g_motor.emergencyStop();

  // 2. Initialize MPU-6050 on the same Wire bus
  Mpu6050Hal::Config imu_cfg;
  imu_cfg.initWire         = false;
  imu_cfg.autoRecover      = false;
  imu_cfg.allowCloneWhoAmI = true;
  imu_cfg.dlpfCfg          = 4;
  imu_cfg.smplrtDiv        = 9;
  g_imu = Mpu6050Hal(imu_cfg, Wire);

  delay(20);
  if (!g_imu.begin()) {
    Serial.printf("[INIT] WARNING: MPU-6050 (0x68) init failed (WHO_AM_I=0x%02X).\n",
                  (unsigned)g_imu.getWhoAmI());
  } else {
    Serial.printf("[INIT] MPU-6050 OK (WHO_AM_I=0x%02X)\n", (unsigned)g_imu.getWhoAmI());
    runImuCalibration();
  }

  // 3. Initialize Ultrasonic Sensor & launch non-blocking polling task on Core 0
  UltrasonicSensor::Config us_cfg;
  us_cfg.trigPin       = 25;
  us_cfg.echoPin       = 26;
  us_cfg.echoTimeoutUs = RobotConfig::kUsEchoTimeoutUs;
  us_cfg.minValidCm    = 4.0f;
  us_cfg.maxValidCm    = 300.0f;
  g_ultrasonic = UltrasonicSensor(us_cfg);

  if (g_ultrasonic.begin()) {
    xTaskCreatePinnedToCore(
        ultrasonicTask,
        "ultrasonic_task",
        3072,
        nullptr,
        1,
        &g_us_task_handle,
        0);
    Serial.println(F("[INIT] Ultrasonic OK (TRIG=25, ECHO=26, Core 0 task running)"));
  } else {
    Serial.println(F("[INIT] WARNING: Ultrasonic init failed!"));
  }

  // 4. Initialize BLE UART Server for Bluetooth Dashboard
  initBleUart();
  Serial.printf("[INIT] BLE UART ready | Advertised as '%s'\n", RobotConfig::kBleDeviceName);

  resetOdometry();
  printHelp();

  if (g_auto.mode != RunMode::kFault &&
      (RobotConfig::kAutoStartTask == 1 || RobotConfig::kAutoStartTask == 2)) {
    beginCountdown(RobotConfig::kAutoStartTask);
  }
}

void loop() {
  pollSerialAndBle();
  pollBootButton();

  // Deterministic 100 Hz tick driven by MotorDriver::update()
  if (g_motor.update()) {
    if (RobotConfig::kInterDeviceGapUs > 0) {
      delayMicroseconds(RobotConfig::kInterDeviceGapUs);
    }

    if (g_imu.isReady()) {
      g_last_imu = g_imu.read();
    } else {
      g_last_imu.ok = false;
    }

    const auto& telem = g_motor.getTelemetry();
    updateOdometry(telem, g_last_imu);

    const float dt_s = (float)g_motor.getConfig().control_period_us * 1e-6f;
    stepAutonomy(dt_s, telem);

    const uint32_t now_ms = millis();
    if (g_ros_stream_on && (now_ms - g_last_ros_ms) >= RobotConfig::kRosStreamMs) {
      g_last_ros_ms = now_ms;
      publishRosFrame();
    }
    if ((now_ms - g_last_status_ms) >= RobotConfig::kStatusPrintMs) {
      g_last_status_ms = now_ms;
      publishTelemetry(false);
    }
  }
}
