// Test stand-in for stmlib/system/storage.h.
//
// The real ChunkStorage writes to the STM32's flash. This one keeps the
// "flash" in memory, so the real stages/settings.cc can run on the host. It
// follows the real behaviour that matters to Settings:
//  - Init() on blank flash formats it with the current (default) data and
//    returns false; otherwise it loads the last saved data and returns true.
//  - SaveState() / SavePersistentData() store a copy of the data.
// The flash outlives the Settings object, so a test can "power cycle" the
// module by creating a new Settings and calling Init() again.

#ifndef STMLIB_SYSTEM_STORAGE_H_
#define STMLIB_SYSTEM_STORAGE_H_

#include <cstring>

#include "stmlib/stmlib.h"

namespace stmlib {

template<
    uint32_t flash_start,
    uint32_t flash_end,
    typename PersistentData,
    typename StateData>
class ChunkStorage {
 public:
  struct Flash {
    bool formatted;
    PersistentData persistent_data;
    StateData state_data;
    int num_state_writes;
  };

  ChunkStorage() { }
  ~ChunkStorage() { }

  bool Init(PersistentData* persistent_data, StateData* state_data) {
    persistent_data_ = persistent_data;
    state_data_ = state_data;
    Flash* f = flash();
    if (f->formatted) {
      memcpy(persistent_data, &f->persistent_data, sizeof(PersistentData));
      memcpy(state_data, &f->state_data, sizeof(StateData));
      return true;
    }
    Format();
    return false;
  }

  void SaveState() {
    memcpy(&flash()->state_data, state_data_, sizeof(StateData));
    ++flash()->num_state_writes;
  }

  void SavePersistentData() {
    Format();
  }

  // Test helpers.
  static Flash* flash() {
    static Flash f;
    return &f;
  }

  static void Erase() {
    memset(static_cast<void*>(flash()), 0, sizeof(Flash));
  }

 private:
  void Format() {
    Flash* f = flash();
    memcpy(&f->persistent_data, persistent_data_, sizeof(PersistentData));
    memcpy(&f->state_data, state_data_, sizeof(StateData));
    f->formatted = true;
  }

  PersistentData* persistent_data_;
  StateData* state_data_;

  DISALLOW_COPY_AND_ASSIGN(ChunkStorage);
};

}  // namespace stmlib

#endif  // STMLIB_SYSTEM_STORAGE_H_
