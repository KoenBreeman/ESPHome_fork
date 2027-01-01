#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace esphome::dmx {

// Coarse slot first, fine slot immediately afterwards. No transport state.
inline constexpr uint16_t word_value(uint8_t coarse, uint8_t fine) {
  return static_cast<uint16_t>((uint16_t(coarse) << 8) | fine);
}
inline bool word_channel_valid(uint16_t coarse) { return coarse >= 1 && coarse < 512; }
inline uint16_t word_number(float value) {
  if (std::isnan(value) || value <= 0.0f)
    return 0;
  if (value >= 65535.0f)
    return 65535;
  return static_cast<uint16_t>(std::lroundf(value));
}
inline uint16_t word_level(float value) {
  if (std::isnan(value) || value <= 0.0f)
    return 0;
  if (value >= 1.0f)
    return 65535;
  return word_number(value * 65535.0f);
}

// Capture from ONE successfully received NSC frame, before a shorter frame
// can overwrite its coarse byte. Hold last on partial reception.
struct WordSample {
  uint16_t value{0};
  bool pending{false};
  void observe(const uint8_t *frame, size_t size, uint16_t coarse) {
    if (frame && word_channel_valid(coarse) && size <= 513 &&
        size > static_cast<size_t>(coarse) + 1) {
      this->value = word_value(frame[coarse], frame[coarse + 1]);
      this->pending = true;
    }
  }
  bool take(uint16_t &out) {
    if (!this->pending)
      return false;
    out = this->value;
    this->pending = false;
    return true;
  }
  void discard() { this->pending = false; }
};

// Bind a coherent pair to the selection used when the frame was consumed.
// Selection changes or timeout invalidate only pending samples, never mix bytes.
struct SelectedWordSample {
  WordSample sample;
  uint16_t selected{0};
  void select(uint16_t coarse) {
    if (this->selected != coarse) {
      this->sample.discard();
      this->selected = coarse;
    }
  }
  void observe(const uint8_t *frame, size_t size, uint16_t coarse) {
    this->select(coarse);
    this->sample.observe(frame, size, coarse);
  }
  bool take(uint16_t coarse, uint16_t &out) {
    this->select(coarse);
    return this->sample.take(out);
  }
  void discard() { this->sample.discard(); }
};

}  // namespace esphome::dmx
