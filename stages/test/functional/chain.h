// Stages modules side by side, connected by the chaining cables on the back.
//
// The firmware keeps its state in globals, so each module runs in its own
// process (fork): the parent is the leftmost module (position 0), the
// children the others. The serial link between two neighbours is a pair of
// pipes. Every 8 samples (4 DAC transfers, one block) each module sends the
// packets it transmitted and receives its neighbours', so a packet arrives
// up to 8 samples (0.26 ms) after it was sent: about the time 24 bytes take
// at 921.6 kbaud. All processes run the same test script, so they stay in
// lockstep as long as the script calls Run() with the same durations on
// every module; the panel actions and checks depend on the position.

#ifndef STAGES_TEST_FUNCTIONAL_CHAIN_H_
#define STAGES_TEST_FUNCTIONAL_CHAIN_H_

#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <vector>

#include "stages/test/functional/module.h"

namespace module_test {

// Positions in a chain of two.
enum Side { LEFT = 0, RIGHT = 1 };

// One end of the cable between two neighbours.
class SerialCable {
 public:
  // `direction`: which link of this module it is plugged in (0: the left
  // one, 1: the right one).
  SerialCable(int position, int direction, int write_fd, int read_fd)
      : position_(position),
        direction_(direction),
        write_fd_(write_fd),
        read_fd_(read_fd) { }

  void Plug() {
    test_hw::panel.tx[direction_] = [this](const test_hw::SerialPacket& p) {
      outgoing_.push_back(p);
    };
  }

  // One message: the number of packets, then the packets.
  void Send() {
    if (broken_) {
      outgoing_.clear();
      return;
    }
    const uint32_t n = outgoing_.size();
    std::vector<uint8_t> message(sizeof(n) + n * test_hw::kSerialPacketSize);
    memcpy(message.data(), &n, sizeof(n));
    for (uint32_t i = 0; i < n; ++i) {
      memcpy(&message[sizeof(n) + i * test_hw::kSerialPacketSize],
             outgoing_[i].data(), test_hw::kSerialPacketSize);
    }
    outgoing_.clear();
    if (!WriteAll(message.data(), message.size())) Break();
  }

  void Receive() {
    if (broken_) return;
    uint32_t n = 0;
    bool ok = ReadAll(&n, sizeof(n));
    for (uint32_t i = 0; ok && i < n; ++i) {
      test_hw::SerialPacket p;
      ok = ReadAll(p.data(), p.size());
      if (ok) test_hw::panel.rx[direction_].push_back(p);
    }
    if (!ok) Break();
  }

  void Close() {
    close(write_fd_);
    close(read_fd_);
  }

 private:
  // The neighbour's script ended (or failed) before this one: from now on
  // this side of the module is unconnected. The test fails through the
  // neighbour's result.
  void Break() {
    fprintf(stderr, "module %d: the module on its %s stopped\n", position_,
            direction_ ? "right" : "left");
    broken_ = true;
  }

  bool WriteAll(const void* data, size_t size) {
    const char* p = static_cast<const char*>(data);
    while (size) {
      ssize_t w = write(write_fd_, p, size);
      if (w <= 0) return false;
      p += w;
      size -= w;
    }
    return true;
  }

  bool ReadAll(void* data, size_t size) {
    char* p = static_cast<char*>(data);
    while (size) {
      ssize_t r = read(read_fd_, p, size);
      if (r <= 0) return false;
      p += r;
      size -= r;
    }
    return true;
  }

  int position_;
  int direction_;
  int write_fd_;
  int read_fd_;
  bool broken_ = false;
  std::vector<test_hw::SerialPacket> outgoing_;
};

// Runs `script(position, module)` on `n` chained modules. Returns 0 if every
// module passed.
inline int RunChained(int n, std::function<int(int, Module*)> script) {
  // Cable i links module i (its right link) and module i + 1 (its left
  // link): to_right[i] carries packets from i to i + 1, to_left[i] back.
  std::vector<std::array<int, 2>> to_right(n - 1);
  std::vector<std::array<int, 2>> to_left(n - 1);
  for (int i = 0; i < n - 1; ++i) {
    if (pipe(to_right[i].data()) || pipe(to_left[i].data())) {
      perror("pipe");
      return 1;
    }
  }
  signal(SIGPIPE, SIG_IGN);  // a stopped neighbour is handled by the cable
  fflush(stdout);

  int position = 0;
  std::vector<pid_t> children;
  for (int i = 1; i < n; ++i) {
    pid_t child = fork();
    if (child < 0) {
      perror("fork");
      return 1;
    }
    if (child == 0) {
      position = i;
      children.clear();
      break;
    }
    children.push_back(child);
  }

  // Keep this module's ends of its two cables, close everything else so
  // that each module sees the end of its neighbours' scripts.
  std::vector<SerialCable> cables;
  for (int i = 0; i < n - 1; ++i) {
    if (i == position - 1) {
      cables.emplace_back(position, 0, to_left[i][1], to_right[i][0]);
      close(to_left[i][0]);
      close(to_right[i][1]);
    } else if (i == position) {
      cables.emplace_back(position, 1, to_right[i][1], to_left[i][0]);
      close(to_right[i][0]);
      close(to_left[i][1]);
    } else {
      close(to_right[i][0]);
      close(to_right[i][1]);
      close(to_left[i][0]);
      close(to_left[i][1]);
    }
  }

  Module m;
  for (SerialCable& c : cables) c.Plug();
  uint32_t ticks = 0;
  m.set_on_tick([&cables, &ticks]() {
    if (++ticks % 4 == 0) {
      for (SerialCable& c : cables) c.Send();
      for (SerialCable& c : cables) c.Receive();
    }
  });

  int result = script(position, &m);
  if (result) {
    printf("  (failed on module %d of %d, from the left)\n", position + 1, n);
  }
  fflush(stdout);
  for (SerialCable& c : cables) c.Close();
  if (position != 0) {
    _exit(result);
  }
  for (pid_t child : children) {
    int status = 0;
    waitpid(child, &status, 0);
    result |= WIFEXITED(status) ? WEXITSTATUS(status) : 1;
  }
  return result;
}

}  // namespace module_test

#endif  // STAGES_TEST_FUNCTIONAL_CHAIN_H_
