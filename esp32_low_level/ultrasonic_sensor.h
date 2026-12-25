#ifndef ULTRASONIC_SENSOR_H
#define ULTRASONIC_SENSOR_H

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

class UltrasonicSensor {
public:
    struct Config {
        int      trigPin               = 25;
        int      echoPin               = 26;
        uint32_t triggerPulseUs        = 10;
        uint32_t echoTimeoutUs         = 30000;   // ~5.1 m max round-trip
        float    minValidCm            = 2.0f;
        float    maxValidCm            = 400.0f;
        float    ambientTempC          = 25.0f;

        bool     enableOutlierFilter   = true;
        float    maxJumpCm             = 80.0f;
        uint8_t  rejectConfirmCount    = 2;
        uint8_t  maxConsecutiveRejects = 4;

        // Linear calibration parameters: d_cal = scaleCm * d_raw + offsetCm
        float    scaleCm               = 1.0f;
        float    offsetCm              = 0.0f;
    };

    UltrasonicSensor() = default;
    explicit UltrasonicSensor(const Config &cfg);

    bool begin();
    bool begin(int trigPin, int echoPin, uint32_t echoTimeoutUs = 30000);

    void setAmbientTemperatureC(float tempC);
    void setCalibration(float scaleCm, float offsetCm);
    float speedOfSoundCmPerUs() const;
    void resetFilter();

    bool readPulseUs(uint32_t &pulseUsOut);
    bool readDistanceCm(float &distanceCmOut);
    bool readDistanceMeters(float &distanceMOut);

    bool readMedianDistanceCm(float &distanceCmOut, size_t samples = 3, uint32_t interSampleDelayMs = 35);

    uint32_t lastPulseUs() const { return lastPulseUs_; }
    float    lastDistanceCm() const { return lastDistanceCm_; }

private:
    Config   cfg_{};
    bool     initialized_         = false;
    uint32_t lastPulseUs_         = 0;
    float    lastDistanceCm_      = NAN;
    bool     hasAcceptedReading_  = false;
    float    pendingOutlierCm_    = NAN;
    uint8_t  pendingOutlierCount_ = 0;
    uint8_t  consecutiveRejects_  = 0;

    void pulseTrigger() const;
    float pulseToRawCm(uint32_t pulseUs) const;
    float applyCalibration(float rawCm) const;
    bool acceptWithOutlierFilter(float candidateCm, float &acceptedCmOut);
};

#endif
