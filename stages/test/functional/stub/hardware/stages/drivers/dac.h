// Test stand-in for stages/drivers/dac.h. Fill() does what the DMA interrupt
// does on the module: ask stages.cc's FillBuffer() for the next frames (which
// also reads the gate inputs) and send them out, here to the test panel.

#ifndef STAGES_DRIVERS_DAC_H_
#define STAGES_DRIVERS_DAC_H_

#include "stmlib/stmlib.h"

#include "stages/io_buffer.h"
#include "test_panel.h"

namespace stages {

const size_t kMaxDacBlockSize = 8;

class Dac {
 public:
  Dac() { }
  ~Dac() { }

  typedef IOBuffer::Slice (*FillBufferCallback)(size_t size);

  void Init(int sample_rate, size_t block_size) {
    block_size_ = block_size;
    first_frame_ = true;
  }
  void Start(FillBufferCallback callback) { callback_ = callback; }
  void Stop() { }

  // One DMA transfer: block_size() frames.
  void Fill(size_t offset) {
    if (first_frame_) {
      // The real driver sends a configuration word to the DAC first; the
      // outputs stay at their reset level (0 V) meanwhile.
      test_hw::DacFrame f;
      f.fill(32768);
      for (size_t i = 0; i < block_size_; ++i) {
        test_hw::panel.dac_output.push_back(f);
      }
      first_frame_ = false;
      return;
    }
    IOBuffer::Slice slice = (*callback_)(block_size_);
    for (size_t i = 0; i < block_size_; ++i) {
      test_hw::DacFrame f;
      for (size_t j = 0; j < kNumChannels; ++j) {
        f[j] = slice.block->output[j][slice.frame_index + i];
      }
      test_hw::panel.dac_output.push_back(f);
    }
  }

  size_t block_size() const { return block_size_; }

 private:
  size_t block_size_;
  FillBufferCallback callback_;
  bool first_frame_;

  DISALLOW_COPY_AND_ASSIGN(Dac);
};

}  // namespace stages

#endif  // STAGES_DRIVERS_DAC_H_
