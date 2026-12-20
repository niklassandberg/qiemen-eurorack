// Test stand-in for stages/drivers/serial_link.h. Transmit() hands the packet
// to the test panel (which may pass it on to a neighbouring test module) and
// available_rx_buffer() returns each received packet once, like the DMA
// half/complete flags of the real driver.

#ifndef STAGES_DRIVERS_SERIAL_LINK_H_
#define STAGES_DRIVERS_SERIAL_LINK_H_

#include <cstring>

#include "stmlib/stmlib.h"

#include "test_panel.h"

namespace stages {

enum SerialLinkDirection {
  SERIAL_LINK_DIRECTION_LEFT,
  SERIAL_LINK_DIRECTION_RIGHT
};

class SerialLink {
 public:
  SerialLink() { }
  ~SerialLink() { }

  void Init(
      SerialLinkDirection direction,
      uint32_t baud_rate,
      uint8_t* rx_buffer,
      size_t rx_block_size) {
    direction_ = direction;
    rx_buffer_ = rx_buffer;
    rx_block_size_ = rx_block_size;
  }

  void Transmit(const void* buffer, size_t size) {
    const auto& tx = test_hw::panel.tx[direction_];
    if (tx) {
      test_hw::SerialPacket p;
      p.fill(0);
      memcpy(p.data(), buffer, size);
      tx(p);
    }
  }

  template<typename T>
  void Transmit(const T& t) {
    Transmit(&t, sizeof(T));
  }

  bool tx_complete() { return true; }

  const uint8_t* available_rx_buffer() {
    auto& rx = test_hw::panel.rx[direction_];
    if (rx.empty()) {
      return NULL;
    }
    memcpy(rx_buffer_, rx.front().data(), rx_block_size_);
    rx.pop_front();
    return rx_buffer_;
  }

  template<typename T>
  inline const T* available_rx_buffer() {
    return static_cast<const T*>(
        static_cast<const void*>(available_rx_buffer()));
  }

 private:
  SerialLinkDirection direction_;
  size_t rx_block_size_;
  uint8_t* rx_buffer_;

  DISALLOW_COPY_AND_ASSIGN(SerialLink);
};

}  // namespace stages

#endif  // STAGES_DRIVERS_SERIAL_LINK_H_
