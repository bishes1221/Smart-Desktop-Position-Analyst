#pragma once

#include <math.h>
#include <stdint.h>

enum class PostureState : uint8_t {
    UNCALIBRATED,
    EMPTY,
    UNKNOWN,
    WITHIN,
    PENDING,
    ALERT
};

enum class SeatOccupancy : uint8_t {
    EMPTY,
    OCCUPIED,
    UNKNOWN
};

inline const char* postureStateName(PostureState state) {
    switch (state) {
        case PostureState::UNCALIBRATED: return "UNCALIBRATED";
        case PostureState::EMPTY: return "EMPTY";
        case PostureState::UNKNOWN: return "UNKNOWN";
        case PostureState::WITHIN: return "WITHIN";
        case PostureState::PENDING: return "PENDING";
        case PostureState::ALERT: return "ALERT";
        default: return "UNKNOWN";
    }
}

inline bool finiteFloat(float value) {
    return isfinite(value) != 0;
}

inline float clampUnit(float value) {
    if (!finiteFloat(value)) return 0.0f;
    if (value < -1.0f) return -1.0f;
    if (value > 1.0f) return 1.0f;
    return value;
}

inline float smoothReading(float previous, float current, float previousWeight, float currentWeight) {
    if (!finiteFloat(previous)) previous = current;
    if (!finiteFloat(current)) return previous;
    float result = previousWeight * previous + currentWeight * current;
    return finiteFloat(result) ? result : 0.0f;
}

struct LoadingValues {
    float qLeft = 0.0f;
    float qRight = 0.0f;
    float totalRatio = 0.0f;
    float normalisedLeft = 0.0f;
    float normalisedRight = 0.0f;
    float asymmetry = 0.0f;
    bool valid = false;
};

inline LoadingValues calculateLoading(float filteredLeft, float filteredRight,
                                      float emptyLeft, float emptyRight,
                                      float seatedLeft, float seatedRight) {
    LoadingValues result;
    float dl = seatedLeft - emptyLeft;
    float dr = seatedRight - emptyRight;
    float ql = fmaxf(0.0f, filteredLeft - emptyLeft);
    float qr = fmaxf(0.0f, filteredRight - emptyRight);
    float totalDenominator = dl + dr;

    if (finiteFloat(dl) && finiteFloat(dr) && finiteFloat(ql) && finiteFloat(qr) &&
        dl > 0.0f && dr > 0.0f && finiteFloat(totalDenominator) && totalDenominator > 0.0f) {
        result.qLeft = ql;
        result.qRight = qr;
        result.totalRatio = (ql + qr) / totalDenominator;
        result.normalisedLeft = ql / dl;
        result.normalisedRight = qr / dr;
        float sum = result.normalisedLeft + result.normalisedRight;
        if (finiteFloat(sum) && sum > 0.0f) {
            result.asymmetry = fabsf(result.normalisedLeft - result.normalisedRight) / sum;
        } else {
            result.asymmetry = 0.0f;
        }
        result.valid = finiteFloat(result.totalRatio) && finiteFloat(result.asymmetry);
    }
    return result;
}

inline SeatOccupancy classifyOccupancy(SeatOccupancy previous, float totalRatio,
                                       float occupiedThreshold, float emptyThreshold) {
    if (!finiteFloat(totalRatio)) return SeatOccupancy::UNKNOWN;
    if (totalRatio >= occupiedThreshold) return SeatOccupancy::OCCUPIED;
    if (totalRatio <= emptyThreshold) return SeatOccupancy::EMPTY;
    return previous;
}

inline float calculateOrientationDegrees(float cx, float cy, float cz,
                                         float rx, float ry, float rz) {
    float cMagnitude = sqrtf(cx * cx + cy * cy + cz * cz);
    float rMagnitude = sqrtf(rx * rx + ry * ry + rz * rz);
    if (!finiteFloat(cMagnitude) || !finiteFloat(rMagnitude) ||
        cMagnitude <= 0.0f || rMagnitude <= 0.0f) return NAN;
    float dot = cx * rx + cy * ry + cz * rz;
    if (!finiteFloat(dot)) return NAN;
    float cosine = dot / (cMagnitude * rMagnitude);
    cosine = clampUnit(cosine);
    float angle = acosf(cosine) * 180.0f / 3.14159265358979323846f;
    return finiteFloat(angle) ? angle : NAN;
}

class PostureClassifier {
public:
    void reset() {
        state = PostureState::UNCALIBRATED;
        deviationStartedMs = 0;
        recoveryStartedMs = 0;
        alertCount = 0;
    }

    void resetTimers() {
        deviationStartedMs = 0;
        recoveryStartedMs = 0;
        if (state == PostureState::PENDING) state = PostureState::WITHIN;
    }

    PostureState update(uint32_t nowMs, bool calibrated, SeatOccupancy occupancy,
                        bool validData, float tilt, float asymmetry,
                        uint32_t pendingDurationMs, uint32_t recoveryDurationMs,
                        float warningTilt, float recoveryTilt,
                        float warningAsymmetry, float recoveryAsymmetry) {
        if (!calibrated) {
            resetTimers();
            state = PostureState::UNCALIBRATED;
            return state;
        }
        if (occupancy == SeatOccupancy::EMPTY) {
            resetTimers();
            state = PostureState::EMPTY;
            return state;
        }
        if (!validData || occupancy == SeatOccupancy::UNKNOWN ||
            !finiteFloat(tilt) || !finiteFloat(asymmetry)) {
            resetTimers();
            state = PostureState::UNKNOWN;
            return state;
        }

        bool deviation = tilt >= warningTilt || asymmetry >= warningAsymmetry;
        bool recovery = tilt <= recoveryTilt && asymmetry <= recoveryAsymmetry;

        if (deviation) {
            recoveryStartedMs = 0;
            if (state != PostureState::ALERT && state != PostureState::PENDING) {
                state = PostureState::PENDING;
                deviationStartedMs = nowMs;
            } else if (state == PostureState::PENDING) {
                uint32_t elapsed = nowMs - deviationStartedMs;
                if (elapsed >= pendingDurationMs) {
                    state = PostureState::ALERT;
                    alertCount++;
                }
            }
        } else if (recovery) {
            deviationStartedMs = 0;
            if (state == PostureState::ALERT) {
                if (recoveryStartedMs == 0) recoveryStartedMs = nowMs;
                uint32_t elapsed = nowMs - recoveryStartedMs;
                if (elapsed >= recoveryDurationMs) {
                    state = PostureState::WITHIN;
                    recoveryStartedMs = 0;
                }
            } else {
                state = PostureState::WITHIN;
                recoveryStartedMs = 0;
            }
        } else {
            deviationStartedMs = 0;
            recoveryStartedMs = 0;
            if (state == PostureState::ALERT) state = PostureState::ALERT;
            else if (state == PostureState::PENDING) state = PostureState::WITHIN;
            else state = PostureState::WITHIN;
        }
        return state;
    }

    PostureState state = PostureState::UNCALIBRATED;
    uint32_t deviationStartedMs = 0;
    uint32_t recoveryStartedMs = 0;
    uint32_t alertCount = 0;
};
