#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../PostureAnalyst/posture_logic.h"

static void loadingTests() {
    LoadingValues v = calculateLoading(250.0f, 150.0f, 100.0f, 100.0f, 300.0f, 300.0f);
    assert(v.valid);
    assert(fabsf(v.qLeft - 150.0f) < 0.001f);
    assert(fabsf(v.qRight - 50.0f) < 0.001f);
    assert(fabsf(v.totalRatio - 0.5f) < 0.001f);
    assert(fabsf(v.normalisedLeft - 0.75f) < 0.001f);
    assert(fabsf(v.normalisedRight - 0.25f) < 0.001f);
    assert(fabsf(v.asymmetry - 0.5f) < 0.001f);
    LoadingValues zero = calculateLoading(100.0f, 100.0f, 100.0f, 100.0f, 100.0f, 100.0f);
    assert(!zero.valid);
}

static void occupancyTests() {
    assert(classifyOccupancy(SeatOccupancy::EMPTY, 0.31f, 0.30f, 0.20f) == SeatOccupancy::OCCUPIED);
    assert(classifyOccupancy(SeatOccupancy::OCCUPIED, 0.19f, 0.30f, 0.20f) == SeatOccupancy::EMPTY);
    assert(classifyOccupancy(SeatOccupancy::OCCUPIED, 0.25f, 0.30f, 0.20f) == SeatOccupancy::OCCUPIED);
    assert(classifyOccupancy(SeatOccupancy::EMPTY, 0.25f, 0.30f, 0.20f) == SeatOccupancy::EMPTY);
    assert(classifyOccupancy(SeatOccupancy::OCCUPIED, NAN, 0.30f, 0.20f) == SeatOccupancy::UNKNOWN);
}

static void orientationTests() {
    float angle0 = calculateOrientationDegrees(0, 0, 1, 0, 0, 1);
    float angle90 = calculateOrientationDegrees(1, 0, 0, 0, 0, 1);
    assert(fabsf(angle0) < 0.001f);
    assert(fabsf(angle90 - 90.0f) < 0.001f);
    assert(isnan(calculateOrientationDegrees(0, 0, 0, 0, 0, 1)));
}

static void classifierTests() {
    PostureClassifier classifier;
    classifier.reset();
    assert(classifier.update(0, false, SeatOccupancy::UNKNOWN, false, NAN, NAN, 10000, 3000, 15, 10, 0.35f, 0.25f) == PostureState::UNCALIBRATED);

    assert(classifier.update(0, true, SeatOccupancy::EMPTY, true, 0, 0, 10000, 3000, 15, 10, 0.35f, 0.25f) == PostureState::EMPTY);

    assert(classifier.update(100, true, SeatOccupancy::OCCUPIED, true, 16, 0.1f, 10000, 3000, 15, 10, 0.35f, 0.25f) == PostureState::PENDING);
    assert(classifier.update(5000, true, SeatOccupancy::OCCUPIED, true, 16, 0.1f, 10000, 3000, 15, 10, 0.35f, 0.25f) == PostureState::PENDING);
    assert(classifier.update(10100, true, SeatOccupancy::OCCUPIED, true, 16, 0.1f, 10000, 3000, 15, 10, 0.35f, 0.25f) == PostureState::ALERT);
    assert(classifier.alertCount == 1);
    assert(classifier.update(12100, true, SeatOccupancy::OCCUPIED, true, 16, 0.1f, 10000, 3000, 15, 10, 0.35f, 0.25f) == PostureState::ALERT);
    assert(classifier.alertCount == 1);

    assert(classifier.update(13000, true, SeatOccupancy::OCCUPIED, true, 5, 0.1f, 10000, 3000, 15, 10, 0.35f, 0.25f) == PostureState::ALERT);
    assert(classifier.update(15999, true, SeatOccupancy::OCCUPIED, true, 5, 0.1f, 10000, 3000, 15, 10, 0.35f, 0.25f) == PostureState::ALERT);
    assert(classifier.update(16000, true, SeatOccupancy::OCCUPIED, true, 5, 0.1f, 10000, 3000, 15, 10, 0.35f, 0.25f) == PostureState::WITHIN);

    PostureClassifier pending;
    pending.update(0, true, SeatOccupancy::OCCUPIED, true, 16, 0.1f, 10000, 3000, 15, 10, 0.35f, 0.25f);
    assert(pending.update(1000, true, SeatOccupancy::OCCUPIED, true, 12, 0.1f, 10000, 3000, 15, 10, 0.35f, 0.25f) == PostureState::WITHIN);

    assert(pending.update(2000, true, SeatOccupancy::OCCUPIED, false, NAN, NAN, 10000, 3000, 15, 10, 0.35f, 0.25f) == PostureState::UNKNOWN);
}

int main() {
    loadingTests();
    occupancyTests();
    orientationTests();
    classifierTests();
    puts("PASS: posture logic tests");
    return 0;
}
