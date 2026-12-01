#pragma once

#include <Arduino.h>

namespace Config {
constexpr uint8_t MPU_SDA_PIN = 21;
constexpr uint8_t MPU_SCL_PIN = 22;
constexpr uint8_t LEFT_FSR_PIN = 32;
constexpr uint8_t RIGHT_FSR_PIN = 33;
constexpr uint8_t LED_PIN = 25;
constexpr uint8_t BUZZER_PIN = 26;

constexpr uint8_t MPU6050_ADDRESS = 0x68;
constexpr int ADC_MAX_COUNTS = 4095;
constexpr uint32_t SAMPLE_INTERVAL_MS = 100;
constexpr uint32_t MAX_VALID_INTERVAL_MS = 250;

constexpr float ORIENTATION_WARNING_DEG = 15.0f;
constexpr float ORIENTATION_RECOVERY_DEG = 10.0f;
constexpr float ASYMMETRY_WARNING = 0.35f;
constexpr float ASYMMETRY_RECOVERY = 0.25f;
constexpr uint32_t PENDING_DURATION_MS = 10000;
constexpr uint32_t RECOVERY_DURATION_MS = 3000;
constexpr uint32_t BUZZER_PULSE_MS = 300;

constexpr float OCCUPIED_Q_THRESHOLD = 0.30f;
constexpr float EMPTY_Q_THRESHOLD = 0.20f;
constexpr float CALIBRATION_DELTA_MIN_COUNTS = 100.0f;
constexpr float ACCEL_MIN_G = 0.8f;
constexpr float ACCEL_MAX_G = 1.2f;
constexpr float QUIET_MOTION_DPS = 30.0f;
constexpr float EMA_PREVIOUS_WEIGHT = 0.8f;
constexpr float EMA_NEW_WEIGHT = 0.2f;

constexpr uint8_t CALIBRATION_SAMPLE_COUNT = 50;

// Set a unique private password before deployment.
const char AP_SSID[] = "PostureAnalyst";
const char AP_PASSWORD[] = "Posture-Analyst-Private-2026";

constexpr uint32_t HISTORY_BIN_MS = 900000UL;
constexpr uint32_t HISTORY_BINS = 96;
constexpr uint32_t HISTORY_DURATION_MS = HISTORY_BIN_MS * HISTORY_BINS;
}
