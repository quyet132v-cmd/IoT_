#pragma once
#include <algorithm>
#include <stdint.h>

namespace mqfast {

constexpr uint16_t kAdcTop = 4095;
constexpr unsigned kMedianSamples = 5;
constexpr unsigned kConsecutive = 5;
constexpr unsigned kCalibrationSamples = 120;
constexpr uint16_t kMinimumMargin = 80;

enum class State { Warming, NeedsCalibration, Calibrating, Ready, Alert };
enum class Update { None, SavedRangeReady, CalibrationRejected };

struct Range {
  uint16_t low;
  uint16_t high;

  bool valid() const { return low > 0 && low < high && high < kAdcTop; }
  uint32_t packed() const { return (uint32_t(low) << 16) | high; }

  static Range fromPacked(uint32_t value) {
    return {uint16_t(value >> 16), uint16_t(value)};
  }
};

class Alarm {
 public:
  bool restoreRange(uint32_t stored) {
    const Range saved = Range::fromPacked(stored);
    if (!saved.valid()) return false;
    range_ = saved;
    return true;
  }

  void beginCalibration() {
    calibrating_ = true;
    active_ = false;
    calibrationCount_ = 0;
    resetFilter();
  }

  Update push(uint16_t adc, uint32_t sampleMs) {
    if (seenSample_) {
      const uint32_t elapsed = sampleMs - lastSampleMs_;
      // A late sampler may wake twice close together. Count only distinct seconds.
      if (elapsed < 750) return Update::None;
      if (elapsed > 1500) {
        resetFilter();
        if (calibrating_) calibrationCount_ = 0;
      }
    }
    lastSampleMs_ = sampleMs;
    seenSample_ = true;

    history_[next_] = adc;
    next_ = (next_ + 1) % kMedianSamples;
    if (historyCount_ < kMedianSamples) ++historyCount_;
    if (historyCount_ < kMedianSamples) return Update::None;

    uint16_t ordered[kMedianSamples];
    std::copy(history_, history_ + kMedianSamples, ordered);
    std::sort(ordered, ordered + kMedianSamples);
    median_ = ordered[kMedianSamples / 2];

    if (calibrating_) {
      calibration_[calibrationCount_++] = median_;
      if (calibrationCount_ == kCalibrationSamples) return finishCalibration();
    } else if (range_.valid()) {
      const bool outside = median_ < range_.low || median_ > range_.high;
      if (outside == active_) {
        consecutive_ = 0;
      } else if (++consecutive_ >= kConsecutive) {
        active_ = outside;
        consecutive_ = 0;
      }
    }
    return Update::None;
  }

  State state() const {
    if (calibrating_) return State::Calibrating;
    if (!range_.valid()) return State::NeedsCalibration;
    return active_ ? State::Alert : State::Ready;
  }

  uint16_t median() const { return median_; }
  unsigned calibrationCount() const { return calibrationCount_; }
  Range range() const { return range_; }

 private:
  void resetFilter() {
    next_ = 0;
    historyCount_ = 0;
    consecutive_ = 0;
    median_ = 0;
  }

  Update finishCalibration() {
    std::sort(calibration_, calibration_ + kCalibrationSamples);
    const uint16_t p05 = calibration_[(kCalibrationSamples - 1) * 5 / 100];
    const uint16_t p95 = calibration_[(kCalibrationSamples - 1) * 95 / 100];
    const unsigned margin = std::max<unsigned>(kMinimumMargin, (p95 - p05) / 4);
    calibrating_ = false;
    // If either limit would reach a rail, the observed signal lacks room to move.
    if (p05 <= margin || p95 + margin >= kAdcTop) return Update::CalibrationRejected;

    range_ = {uint16_t(p05 - margin), uint16_t(p95 + margin)};
    return Update::SavedRangeReady;
  }

  Range range_{0, 0};
  uint16_t history_[kMedianSamples]{};
  uint16_t calibration_[kCalibrationSamples]{};
  uint16_t median_ = 0;
  unsigned historyCount_ = 0;
  unsigned next_ = 0;
  unsigned consecutive_ = 0;
  unsigned calibrationCount_ = 0;
  uint32_t lastSampleMs_ = 0;
  bool seenSample_ = false;
  bool calibrating_ = false;
  bool active_ = false;
};

}  // namespace mqfast
