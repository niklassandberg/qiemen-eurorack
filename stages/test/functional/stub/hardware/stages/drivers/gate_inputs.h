// Test stand-in for stages/drivers/gate_inputs.h.
//
// The logic is the real driver's, including the normalization probe: an
// unpatched jack is normalled to a pseudo-random probe signal, and a jack
// counts as patched when it stops following the probe for a 64-block window.
// Only the GPIO reads are replaced: a patched jack reads the test panel's
// gate, an unpatched one reads the probe.

#ifndef STAGES_DRIVERS_GATE_INPUTS_H_
#define STAGES_DRIVERS_GATE_INPUTS_H_

#include "stmlib/stmlib.h"
#include "stmlib/utils/gate_flags.h"

#include "stages/io_buffer.h"
#include "test_panel.h"

namespace stages {

class GateInputs {
 public:
  GateInputs() { }
  ~GateInputs() { }

  void Init() {
    for (size_t i = 0; i < kNumChannels; ++i) {
      normalization_mismatch_count_[i] = 0;
      previous_flags_[i] = 0;
      normalized_[i] = false;
    }
    normalization_probe_state_ = 0;
    normalization_decision_count_ = 0;
  }

  void Read(const IOBuffer::Slice& slice, size_t size) {
    const test_hw::Panel& p = test_hw::panel;
    const bool probe = normalization_probe_state_ >> 31;
    for (size_t i = 0; i < kNumChannels; ++i) {
      const bool pin = p.patched[i] ? p.gate[i](p.now) : probe;
      previous_flags_[i] = stmlib::ExtractGateFlags(previous_flags_[i], pin);
      slice.block->input[i][slice.frame_index] = previous_flags_[i];
    }

    // Extend gate input data to the next samples.
    for (size_t j = 1; j < size; ++j) {
      for (size_t i = 0; i < kNumChannels; ++i) {
        slice.block->input[i][slice.frame_index + j] = \
            previous_flags_[i] & stmlib::GATE_FLAG_HIGH;
      }
    }
  }

  void ReadNormalization(IOBuffer::Block* block) {
    ++normalization_decision_count_;
    if (normalization_decision_count_ >= kProbeSequenceDuration) {
      normalization_decision_count_ = 0;
      for (size_t i = 0; i < kNumChannels; ++i) {
        normalized_[i] =
            normalization_mismatch_count_[i] < kProbeSequenceDuration / 8;
        normalization_mismatch_count_[i] = 0;
      }
    }

    int expected_value = normalization_probe_state_ >> 31;
    for (size_t i = 0; i < kNumChannels; ++i) {
      int read_value = previous_flags_[i] & stmlib::GATE_FLAG_HIGH;
      normalization_mismatch_count_[i] += read_value ^ expected_value;
      block->input_patched[i] = !normalized_[i];
    }

    normalization_probe_state_ =
        1103515245 * normalization_probe_state_ + 12345;
  }

  inline bool is_normalized(int i) const {
    return normalized_[i];
  }

  inline bool value(int i) const {
    return previous_flags_[i] & stmlib::GATE_FLAG_HIGH;
  }

 private:
  static const int kProbeSequenceDuration = 64;

  stmlib::GateFlags previous_flags_[kNumChannels];

  uint32_t normalization_probe_state_;
  bool normalized_[kNumChannels];
  int normalization_mismatch_count_[kNumChannels];
  int normalization_decision_count_;

  DISALLOW_COPY_AND_ASSIGN(GateInputs);
};

}  // namespace stages

#endif  // STAGES_DRIVERS_GATE_INPUTS_H_
