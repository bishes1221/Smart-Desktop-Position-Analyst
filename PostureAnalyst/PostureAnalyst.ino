#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include "config.h"
#include "posture_logic.h"
#include "dashboard.h"

WebServer server(80);

struct Vector3 { float x = 0.0f; float y = 0.0f; float z = 0.0f; };

struct SessionBin {
    uint32_t withinMs = 0;
    uint32_t pendingMs = 0;
    uint32_t alertMs = 0;
    uint32_t emptyMs = 0;
    uint32_t unknownMs = 0;
};

SessionBin history[Config::HISTORY_BINS];

bool calibrated = false;
bool emptyCalibrated = false;
bool muted = false;
float emptyLeft = 0.0f, emptyRight = 0.0f;
float seatedLeft = 0.0f, seatedRight = 0.0f;
Vector3 referenceGravity = {0.0f, 0.0f, 1.0f};
float filteredLeft = 0.0f, filteredRight = 0.0f;
bool filteredLeftReady = false, filteredRightReady = false;
SeatOccupancy occupancy = SeatOccupancy::UNKNOWN;
PostureClassifier classifier;

enum class CalibrationMode : uint8_t { NONE, EMPTY, SEATED };
CalibrationMode calibrationMode = CalibrationMode::NONE;
uint16_t calibrationCount = 0;
uint32_t calibrationValidCount = 0;
uint32_t calibrationInvalidCount = 0;
uint32_t calibrationStartedMs = 0;
float calibrationLeftSum = 0.0f, calibrationRightSum = 0.0f;
float calibrationAccelSumX = 0.0f, calibrationAccelSumY = 0.0f, calibrationAccelSumZ = 0.0f;
float calibrationMaxAngularDps = 0.0f;

uint32_t lastLoopMs = 0;
uint32_t lastSuccessfulSampleMs = 0;
uint32_t lastSessionUpdateMs = 0;
uint32_t uptimeStartMs = 0;
uint32_t uptimeS = 0;
uint32_t currentBin = 0;
uint32_t buzzerStartedMs = 0;
bool buzzerActive = false;
bool sensorValid = false;
float currentTilt = NAN;
float currentAsymmetry = NAN;

uint32_t elapsedSince(uint32_t now, uint32_t previous) {
    return now - previous;
}

bool writeMPU(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(Config::MPU6050_ADDRESS);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool readMPU(uint8_t reg, uint8_t count, uint8_t* output) {
    Wire.beginTransmission(Config::MPU6050_ADDRESS);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)Config::MPU6050_ADDRESS, (int)count) != count) return false;
    for (uint8_t i = 0; i < count && Wire.available(); ++i) output[i] = Wire.read();
    return Wire.available() == 0;
}

bool initialiseMPU() {
    Wire.begin(Config::MPU_SDA_PIN, Config::MPU_SCL_PIN);
    Wire.setClock(400000);
    delay(50);
    uint8_t who = 0;
    if (!readMPU(0x75, 1, &who) || who != 0x68) {
        Serial.println(F("ERROR: MPU6050 not found at I2C address 0x68."));
        return false;
    }
    if (!writeMPU(0x6B, 0x00) || !writeMPU(0x1C, 0x00) || !writeMPU(0x1B, 0x00)) {
        Serial.println(F("ERROR: MPU6050 initialization failed."));
        return false;
    }
    Serial.println(F("MPU6050 ready."));
    return true;
}

bool readMPUAndSensors(Vector3& acceleration, Vector3& angularVelocity,
                       float& leftRaw, float& rightRaw) {
    uint8_t data[14];
    if (!readMPU(0x3B, 14, data)) return false;
    int16_t ax = (int16_t)((data[0] << 8) | data[1]);
    int16_t ay = (int16_t)((data[2] << 8) | data[3]);
    int16_t az = (int16_t)((data[4] << 8) | data[5]);
    int16_t gx = (int16_t)((data[8] << 8) | data[9]);
    int16_t gy = (int16_t)((data[10] << 8) | data[11]);
    int16_t gz = (int16_t)((data[12] << 8) | data[13]);
    acceleration = {ax / 16384.0f, ay / 16384.0f, az / 16384.0f};
    angularVelocity = {gx / 131.0f, gy / 131.0f, gz / 131.0f};

    int left = analogRead(Config::LEFT_FSR_PIN);
    int right = analogRead(Config::RIGHT_FSR_PIN);
    if (left < 0 || right < 0 || left >= Config::ADC_MAX_COUNTS || right >= Config::ADC_MAX_COUNTS) {
        return false;
    }
    leftRaw = (float)left;
    rightRaw = (float)right;
    if (!finiteFloat(acceleration.x) || !finiteFloat(acceleration.y) || !finiteFloat(acceleration.z) ||
        !finiteFloat(angularVelocity.x) || !finiteFloat(angularVelocity.y) || !finiteFloat(angularVelocity.z)) {
        return false;
    }
    float magnitude = sqrtf(acceleration.x * acceleration.x + acceleration.y * acceleration.y + acceleration.z * acceleration.z);
    if (!finiteFloat(magnitude) || magnitude < Config::ACCEL_MIN_G || magnitude > Config::ACCEL_MAX_G) {
        return false;
    }
    return true;
}

void beginEmptyCalibration() {
    if (calibrationMode != CalibrationMode::NONE) {
        Serial.println(F("Calibration already in progress."));
        return;
    }
    calibrated = false;
    emptyCalibrated = false;
    occupancy = SeatOccupancy::UNKNOWN;
    classifier.reset();
    calibrationMode = CalibrationMode::EMPTY;
    calibrationCount = 0;
    calibrationValidCount = 0;
    calibrationInvalidCount = 0;
    calibrationStartedMs = millis();
    calibrationLeftSum = 0;
    calibrationRightSum = 0;
    calibrationAccelSumX = 0;
    calibrationAccelSumY = 0;
    calibrationAccelSumZ = 0;
    calibrationMaxAngularDps = 0;
    Serial.println(F("Stage 1: Empty seat calibration started. Keep the chair empty."));
}

void beginSeatedCalibration() {
    if (calibrationMode != CalibrationMode::NONE) {
        Serial.println(F("Calibration already in progress."));
        return;
    }
    if (!emptyCalibrated) {
        Serial.println(F("FAIL: Run empty-seat calibration first using command 'e'."));
        return;
    }
    calibrated = false;
    occupancy = SeatOccupancy::UNKNOWN;
    classifier.reset();
    calibrationMode = CalibrationMode::SEATED;
    calibrationCount = 0;
    calibrationValidCount = 0;
    calibrationInvalidCount = 0;
    calibrationStartedMs = millis();
    calibrationLeftSum = 0;
    calibrationRightSum = 0;
    calibrationAccelSumX = 0;
    calibrationAccelSumY = 0;
    calibrationAccelSumZ = 0;
    calibrationMaxAngularDps = 0;
    Serial.println(F("Stage 2: Sit comfortably, remain still. Calibration started."));
}

void processCalibration(Vector3 acceleration, Vector3 angularVelocity, float left, float right) {
    uint32_t now = millis();
    float angularMagnitude = sqrtf(angularVelocity.x * angularVelocity.x +
                                   angularVelocity.y * angularVelocity.y +
                                   angularVelocity.z * angularVelocity.z);
    if (finiteFloat(angularMagnitude) && angularMagnitude > calibrationMaxAngularDps) {
        calibrationMaxAngularDps = angularMagnitude;
    }

    if (calibrationMode == CalibrationMode::EMPTY) {
        calibrationValidCount++;
        calibrationLeftSum += left;
        calibrationRightSum += right;
        if (calibrationValidCount >= Config::CALIBRATION_SAMPLE_COUNT) {
            emptyLeft = calibrationLeftSum / Config::CALIBRATION_SAMPLE_COUNT;
            emptyRight = calibrationRightSum / Config::CALIBRATION_SAMPLE_COUNT;
            emptyCalibrated = true;
            calibrated = false;
            calibrationMode = CalibrationMode::NONE;
            Serial.println(F("SUCCESS: Empty-seat calibration complete. Now run 'c'."));
        }
    } else if (calibrationMode == CalibrationMode::SEATED) {
        float accelMagnitude = sqrtf(acceleration.x * acceleration.x +
                                     acceleration.y * acceleration.y +
                                     acceleration.z * acceleration.z);
        if (!finiteFloat(accelMagnitude) || accelMagnitude < Config::ACCEL_MIN_G ||
            accelMagnitude > Config::ACCEL_MAX_G ||
            !finiteFloat(angularMagnitude) || angularMagnitude > Config::QUIET_MOTION_DPS) {
            calibrationInvalidCount++;
        } else {
            calibrationValidCount++;
            calibrationLeftSum += left;
            calibrationRightSum += right;
            calibrationAccelSumX += acceleration.x;
            calibrationAccelSumY += acceleration.y;
            calibrationAccelSumZ += acceleration.z;
        }
        if (calibrationValidCount >= Config::CALIBRATION_SAMPLE_COUNT) {
            float leftRef = calibrationLeftSum / calibrationValidCount;
            float rightRef = calibrationRightSum / calibrationValidCount;
            float dl = leftRef - emptyLeft;
            float dr = rightRef - emptyRight;
            float refX = calibrationAccelSumX / calibrationValidCount;
            float refY = calibrationAccelSumY / calibrationValidCount;
            float refZ = calibrationAccelSumZ / calibrationValidCount;
            float refMagnitude = sqrtf(refX * refX + refY * refY + refZ * refZ);
            if (dl <= Config::CALIBRATION_DELTA_MIN_COUNTS || dr <= Config::CALIBRATION_DELTA_MIN_COUNTS) {
                Serial.println(F("FAIL: Seated loading difference must exceed 100 counts per FSR."));
            } else if (!finiteFloat(refMagnitude) || refMagnitude < Config::ACCEL_MIN_G || refMagnitude > Config::ACCEL_MAX_G) {
                Serial.println(F("FAIL: Invalid seated acceleration reference."));
            } else if (calibrationMaxAngularDPS >= Config::QUIET_MOTION_DPS) {
                Serial.println(F("FAIL: Excessive motion during seated calibration."));
            } else {
                seatedLeft = leftRef;
                seatedRight = rightRef;
                referenceGravity = {refX, refY, refZ};
                calibrated = true;
                Serial.println(F("SUCCESS: Seated calibration complete."));
            }
            calibrationMode = CalibrationMode::NONE;
        }
    }
    if (elapsedSince(now, calibrationStartedMs) > 10000 && calibrationMode != CalibrationMode::NONE) {
        Serial.println(F("FAIL: Calibration timed out."));
        calibrationMode = CalibrationMode::NONE;
        if (calibrationMode == CalibrationMode::SEATED) calibrated = false;
    }
}

void processSerialCommands() {
    while (Serial.available() > 0) {
        char command = (char)Serial.read();
        if (command == 'e') beginEmptyCalibration();
        else if (command == 'c') beginSeatedCalibration();
        else if (command == 'm') {
            muted = !muted;
            if (muted) {
                buzzerActive = false;
                digitalWrite(Config::BUZZER_PIN, LOW);
            }
            Serial.print(F("Buzzer muted: "));
            Serial.println(muted ? F("ON") : F("OFF"));
        }
    }
}

void addSessionTime(PostureState state, uint32_t elapsedMs) {
    if (uptimeS >= 86400 || elapsedMs == 0) return;
    uint32_t remaining = elapsedMs;
    uint32_t relative = uptimeS * 1000UL;
    while (remaining > 0 && uptimeS < 86400) {
        uint32_t binOffset = relative % Config::HISTORY_BIN_MS;
        uint32_t binRemaining = Config::HISTORY_BIN_MS - binOffset;
        uint32_t part = remaining < binRemaining ? remaining : binRemaining;
        if (state == PostureState::WITHIN) history[currentBin].withinMs += part;
        else if (state == PostureState::PENDING) history[currentBin].pendingMs += part;
        else if (state == PostureState::ALERT) history[currentBin].alertMs += part;
        else if (state == PostureState::EMPTY) history[currentBin].emptyMs += part;
        else history[currentBin].unknownMs += part;
        remaining -= part;
        relative += part;
        uptimeS = relative / 1000UL;
        if (uptimeS >= 86400) break;
        if (relative % Config::HISTORY_BIN_MS == 0) {
            currentBin = (relative / Config::HISTORY_BIN_MS) % Config::HISTORY_BINS;
        }
    }

    void handleStatus() {
        String json = "{";
        json += "\"state\":\"";
        json += postureStateName(classifier.state);
        json += "\",\"calibrated\":";
        json += calibrated ? "true" : "false";
        json += ",\"occupied\":";
        if (occupancy == SeatOccupancy::OCCUPIED) json += "true";
        else if (occupancy == SeatOccupancy::EMPTY) json += "false";
        else json += "null";
        json += ",\"tilt\":";
        if (occupancy == SeatOccupancy::OCCUPIED && sensorValid && calibrated && finiteFloat(currentTilt)) {
            json += String(currentTilt, 2);
        } else {
            json += "null";
        }
        json += ",\"asym\":";
        if (occupancy == SeatOccupancy::OCCUPIED && sensorValid && calibrated && finiteFloat(currentAsymmetry)) {
            json += String(currentAsymmetry, 4);
        } else {
            json += "null";
        }
        json += ",\"alerts\":";
        json += String(classifier.alertCount);
        json += ",\"uptime_s\":";
        json += String(uptimeS);
        json += ",\"muted\":";
        json += muted ? "true}" : "false}";
        server.sendHeader("Cache-Control", "no-store");
        server.send(200, "application/json", json);
    }

    void handleHistory() {
        String json = "{\"bin_size_s\":900,\"history\":[";
        for (uint32_t i = 0; i < Config::HISTORY_BINS; ++i) {
            if (i > 0) json += ",";
            json += "[";
            json += String(history[i].withinMs / 1000.0, 3);
            json += ",";
            json += String(history[i].pendingMs / 1000.0, 3);
            json += ",";
            json += String(history[i].alertMs / 1000.0, 3);
            json += ",";
            json += String(history[i].emptyMs / 1000.0, 3);
            json += ",";
            json += String(history[i].unknownMs / 1000.0, 3);
            json += "]";
        }
        json += "]}";
        server.sendHeader("Cache-Control", "no-store");
        server.send(200, "application/json", json);
    }

    void handleHistoryCsv() {
        String csv = "bin,within_s,pending_s,alert_s,empty_s,unknown_s\r\n";
        for (uint32_t i = 0; i < Config::HISTORY_BINS; ++i) {
            csv += String(i);
            csv += ",";
            csv += String(history[i].withinMs / 1000.0, 3);
            csv += ",";
            csv += String(history[i].pendingMs / 1000.0, 3);
            csv += ",";
            csv += String(history[i].alertMs / 1000.0, 3);
            csv += ",";
            csv += String(history[i].emptyMs / 1000.0, 3);
            csv += ",";
            csv += String(history[i].unknownMs / 1000.0, 3);
            csv += "\r\n";
        }
        server.sendHeader("Content-Disposition", "attachment; filename=\"posture_history.csv\"");
        server.sendHeader("Cache-Control", "no-store");
        server.send(200, "text/csv", csv);
    }

    void setup() {
        Serial.begin(115200);
        delay(200);
        Serial.println();
        Serial.println(F("IoT-Based Desktop Posture Analyst"));
        Serial.println(F("Serial commands: e = empty calibration, c = seated calibration, m = mute buzzer"));

        pinMode(Config::LED_PIN, OUTPUT);
        pinMode(Config::BUZZER_PIN, OUTPUT);
        digitalWrite(Config::LED_PIN, LOW);
        digitalWrite(Config::BUZZER_PIN, LOW);
        analogReadResolution(12);
        analogSetPinAttenuation(Config::LEFT_FSR_PIN, ADC_11db);
        analogSetPinAttenuation(Config::RIGHT_FSR_PIN, ADC_11db);

        initialiseMPU();
        WiFi.mode(WIFI_AP);
        if (!WiFi.softAP(Config::AP_SSID, Config::AP_PASSWORD)) {
            Serial.println(F("ERROR: Wi-Fi access point startup failed."));
        } else {
            Serial.print(F("Dashboard IP: http://"));
            Serial.println(WiFi.softAPIP());
            Serial.println(F("Wi-Fi password is configured in config.h."));
        }

        server.on("/", HTTP_GET, []() {
            server.sendHeader("Cache-Control", "no-store");
            server.send(200, "text/html", DASHBOARD_HTML);
        });
        server.on("/api/status", HTTP_GET, handleStatus);
        server.on("/api/history", HTTP_GET, handleHistory);
        server.on("/api/history.csv", HTTP_GET, handleHistoryCsv);
        server.begin();

        uptimeStartMs = millis();
        lastLoopMs = millis();
        lastSuccessfulSampleMs = lastLoopMs;
        lastSessionUpdateMs = lastLoopMs;
        classifier.reset();
    }

    void loop() {
        uint32_t now = millis();
        processSerialCommands();

        uint32_t loopGap = elapsedSince(now, lastLoopMs);
        if (loopGap > Config::MAX_VALID_INTERVAL_MS) {
            sensorValid = false;
            currentTilt = NAN;
            currentAsymmetry = NAN;
            occupancy = SeatOccupancy::UNKNOWN;
            classifier.resetTimers();
        }

        if (elapsedSince(now, lastLoopMs) >= Config::SAMPLE_INTERVAL_MS) {
            lastLoopMs = now;
            Vector3 acceleration, angularVelocity;
            float leftRaw = 0.0f, rightRaw = 0.0f;
            bool readOk = readMPUAndSensors(acceleration, angularVelocity, leftRaw, rightRaw);
            if (readOk) {
                sensorValid = true;
                lastSuccessfulSampleMs = now;
                if (!filteredLeftReady) {
                    filteredLeft = leftRaw;
                    filteredLeftReady = true;
                } else {
                    filteredLeft = smoothReading(filteredLeft, leftRaw,
                                                 Config::EMA_PREVIOUS_WEIGHT, Config::EMA_NEW_WEIGHT);
                }
                if (!filteredRightReady) {
                    filteredRight = rightRaw;
                    filteredRightReady = true;
                } else {
                    filteredRight = smoothReading(filteredRight, rightRaw,
                                                  Config::EMA_PREVIOUS_WEIGHT, Config::EMA_NEW_WEIGHT);
                }

                if (calibrationMode != CalibrationMode::NONE) {
                    processCalibration(acceleration, angularVelocity, filteredLeft, filteredRight);
                } else if (calibrated) {
                    LoadingValues loading = calculateLoading(filteredLeft, filteredRight,
                                                             emptyLeft, emptyRight,
                                                             seatedLeft, seatedRight);
                    if (loading.valid) {
                        occupancy = classifyOccupancy(occupancy, loading.totalRatio,
                                                      Config::OCCUPIED_Q_THRESHOLD,
                                                      Config::EMPTY_Q_THRESHOLD);
                        currentAsymmetry = loading.asymmetry;
                        currentTilt = calculateOrientationDegrees(acceleration.x, acceleration.y, acceleration.z,
                                                                  referenceGravity.x, referenceGravity.y, referenceGravity.z);
                    } else {
                        sensorValid = false;
                        occupancy = SeatOccupancy::UNKNOWN;
                        currentTilt = NAN;
                        currentAsymmetry = NAN;
                    }
                } else {
                    occupancy = SeatOccupancy::UNKNOWN;
                    currentTilt = NAN;
                    currentAsymmetry = NAN;
                }
            } else {
                sensorValid = false;
                currentTilt = NAN;
                currentAsymmetry = NAN;
                occupancy = SeatOccupancy::UNKNOWN;
                classifier.resetTimers();
            }

            if (elapsedSince(now, lastSuccessfulSampleMs) > Config::MAX_VALID_INTERVAL_MS) {
                sensorValid = false;
                occupancy = SeatOccupancy::UNKNOWN;
                classifier.resetTimers();
            }
        }

        PostureState previousState = classifier.state;
        PostureState state = classifier.update(now, calibrated, occupancy, sensorValid,
                                               finiteFloat(currentTilt) ? currentTilt : NAN,
                                               finiteFloat(currentAsymmetry) ? currentAsymmetry : NAN,
                                               Config::PENDING_DURATION_MS, Config::RECOVERY_DURATION_MS,
                                               Config::ORIENTATION_WARNING_DEG, Config::ORIENTATION_RECOVERY_DEG,
                                               Config::ASYMMETRY_WARNING, Config::ASYMMETRY_RECOVERY);

        if (state == PostureState::ALERT) {
            digitalWrite(Config::LED_PIN, HIGH);
            if (previousState != PostureState::ALERT && !muted) {
                digitalWrite(Config::BUZZER_PIN, HIGH);
                buzzerStartedMs = now;
                buzzerActive = true;
            }
        } else {
            digitalWrite(Config::LED_PIN, LOW);
            if (buzzerActive) {
                digitalWrite(Config::BUZZER_PIN, LOW);
                buzzerActive = false;
            }
        }
        if (buzzerActive && elapsedSince(now, buzzerStartedMs) >= Config::BUZZER_PULSE_MS) {
            digitalWrite(Config::BUZZER_PIN, LOW);
            buzzerActive = false;
        }
        if (muted && buzzerActive) {
            digitalWrite(Config::BUZZER_PIN, LOW);
            buzzerActive = false;
        }

        uint32_t elapsedSession = elapsedSince(now, lastSessionUpdateMs);
        if (elapsedSession > 0) {
            PostureState sessionState = state;
            if (!sensorValid || occupancy == SeatOccupancy::UNKNOWN) sessionState = PostureState::UNKNOWN;
            if (calibrationMode != CalibrationMode::NONE) sessionState = PostureState::UNKNOWN;
            addSessionTime(sessionState, elapsedSession);
            lastSessionUpdateMs = now;
        }

        uptimeS = elapsedSince(now, uptimeStartMs) / 1000UL;
        server.handleClient();
    }
}
