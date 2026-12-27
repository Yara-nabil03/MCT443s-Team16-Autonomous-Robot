#include "ultrasonic_sensor.h"

#include <algorithm>
#include <cmath>

UltrasonicSensor::UltrasonicSensor(const Config &cfg) : cfg_(cfg) {}

bool UltrasonicSensor::begin() {
    if (cfg_.trigPin < 0 || cfg_.echoPin < 0) {
        return false;
    }

    pinMode(cfg_.trigPin, OUTPUT);
    pinMode(cfg_.echoPin, INPUT);

    digitalWrite(cfg_.trigPin, LOW);
    delayMicroseconds(5);

    resetFilter();
    initialized_ = true;
    return true;
}

bool UltrasonicSensor::begin(int trigPin, int echoPin, uint32_t echoTimeoutUs) {
    cfg_.trigPin = trigPin;
    cfg_.echoPin = echoPin;
    cfg_.echoTimeoutUs = echoTimeoutUs;
    return begin();
}

void UltrasonicSensor::setAmbientTemperatureC(float tempC) {
    if (std::isfinite(tempC)) {
        cfg_.ambientTempC = tempC;
    }
}

void UltrasonicSensor::setCalibration(float scaleCm, float offsetCm) {
    if (std::isfinite(scaleCm)) {
        cfg_.scaleCm = scaleCm;
    }
    if (std::isfinite(offsetCm)) {
        cfg_.offsetCm = offsetCm;
    }
}

float UltrasonicSensor::speedOfSoundCmPerUs() const {
    const float vMetersPerSec = 331.3f + 0.606f * cfg_.ambientTempC;
    return vMetersPerSec * 0.0001f;  // m/s -> cm/us
}

void UltrasonicSensor::resetFilter() {
    hasAcceptedReading_  = false;
    pendingOutlierCm_    = NAN;
    pendingOutlierCount_ = 0;
    consecutiveRejects_  = 0;
    lastDistanceCm_      = NAN;
}

void UltrasonicSensor::pulseTrigger() const {
    digitalWrite(cfg_.trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(cfg_.trigPin, HIGH);
    delayMicroseconds(cfg_.triggerPulseUs);
    digitalWrite(cfg_.trigPin, LOW);
}

float UltrasonicSensor::pulseToRawCm(uint32_t pulseUs) const {
    return (static_cast<float>(pulseUs) * speedOfSoundCmPerUs()) * 0.5f;
}

float UltrasonicSensor::applyCalibration(float rawCm) const {
    return (rawCm * cfg_.scaleCm) + cfg_.offsetCm;
}

bool UltrasonicSensor::acceptWithOutlierFilter(float candidateCm, float &acceptedCmOut) {
    if (!cfg_.enableOutlierFilter || !hasAcceptedReading_) {
        hasAcceptedReading_  = true;
        pendingOutlierCount_ = 0;
        consecutiveRejects_  = 0;
        lastDistanceCm_      = candidateCm;
        acceptedCmOut        = candidateCm;
        return true;
    }

    const float diff = std::fabs(candidateCm - lastDistanceCm_);
    if (diff <= cfg_.maxJumpCm) {
        pendingOutlierCount_ = 0;
        consecutiveRejects_  = 0;
        lastDistanceCm_      = candidateCm;
        acceptedCmOut        = candidateCm;
        return true;
    }

    if (std::isfinite(pendingOutlierCm_) &&
        std::fabs(candidateCm - pendingOutlierCm_) <= cfg_.maxJumpCm) {
        pendingOutlierCount_++;
    } else {
        pendingOutlierCm_    = candidateCm;
        pendingOutlierCount_ = 1;
    }

    if (pendingOutlierCount_ >= cfg_.rejectConfirmCount) {
        pendingOutlierCount_ = 0;
        consecutiveRejects_  = 0;
        lastDistanceCm_      = candidateCm;
        acceptedCmOut        = candidateCm;
        return true;
    }

    consecutiveRejects_++;
    if (consecutiveRejects_ >= cfg_.maxConsecutiveRejects) {
        consecutiveRejects_  = 0;
        pendingOutlierCount_ = 0;
        lastDistanceCm_      = candidateCm;
        acceptedCmOut        = candidateCm;
        return true;
    }

    return false;
}

bool UltrasonicSensor::readPulseUs(uint32_t &pulseUsOut) {
    if (!initialized_) {
        return false;
    }

    pulseTrigger();
    const uint32_t durationUs = pulseIn(cfg_.echoPin, HIGH, cfg_.echoTimeoutUs);
    if (durationUs == 0) {
        return false;
    }

    lastPulseUs_ = durationUs;
    pulseUsOut = durationUs;
    return true;
}

bool UltrasonicSensor::readDistanceCm(float &distanceCmOut) {
    uint32_t pulseUs = 0;
    if (!readPulseUs(pulseUs)) {
        return false;
    }

    const float rawCm = pulseToRawCm(pulseUs);
    if (!std::isfinite(rawCm) || rawCm < cfg_.minValidCm || rawCm > cfg_.maxValidCm) {
        return false;
    }

    const float calCm = applyCalibration(rawCm);
    return acceptWithOutlierFilter(calCm, distanceCmOut);
}

bool UltrasonicSensor::readDistanceMeters(float &distanceMOut) {
    float distCm = 0.0f;
    if (!readDistanceCm(distCm)) {
        return false;
    }
    distanceMOut = distCm * 0.01f;
    return true;
}

bool UltrasonicSensor::readMedianDistanceCm(float &distanceCmOut, size_t samples, uint32_t interSampleDelayMs) {
    if (!initialized_ || samples == 0) {
        return false;
    }

    constexpr size_t kMaxSamples = 15;
    if (samples > kMaxSamples) {
        samples = kMaxSamples;
    }

    struct Sample {
        float    calCm;
        uint32_t pulseUs;
    };

    Sample buffer[kMaxSamples];
    size_t validCount = 0;

    for (size_t i = 0; i < samples; ++i) {
        uint32_t pulseUs = 0;
        if (readPulseUs(pulseUs)) {
            const float rawCm = pulseToRawCm(pulseUs);
            if (std::isfinite(rawCm) && rawCm >= cfg_.minValidCm && rawCm <= cfg_.maxValidCm) {
                buffer[validCount++] = {applyCalibration(rawCm), pulseUs};
            }
        }
        if (i + 1 < samples && interSampleDelayMs > 0) {
            delay(interSampleDelayMs);
        }
    }

    if (validCount == 0) {
        return false;
    }

    std::sort(buffer, buffer + validCount, [](const Sample &a, const Sample &b) {
        return a.calCm < b.calCm;
    });

    const size_t midIdx = validCount / 2;
    const float medianCm = buffer[midIdx].calCm;

    float acceptedCm = 0.0f;
    if (!acceptWithOutlierFilter(medianCm, acceptedCm)) {
        return false;
    }

    lastPulseUs_ = buffer[midIdx].pulseUs;
    distanceCmOut = acceptedCm;
    return true;
}
