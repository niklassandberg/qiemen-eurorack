// Stand-in for stages/factory_test.cc. The factory test only starts on a
// module whose flash has never been written; the tests always power on a
// calibrated module, so reaching any of this is a test harness bug.

#include <cstdio>
#include <cstdlib>

#include "stages/factory_test.h"

namespace stages {

/* static */
FactoryTest* FactoryTest::instance_ = NULL;

static void Unexpected(const char* what) {
  fprintf(stderr, "Unexpected factory test call: %s\n", what);
  abort();
}

void FactoryTest::Start(
    Settings* settings, CvReader* cv_reader, GateInputs* gate_inputs, Ui* ui) {
  Unexpected("Start (the flash was blank)");
}

/* static */
void FactoryTest::ProcessFn(IOBuffer::Block* block, size_t size) {
  Unexpected("ProcessFn");
}

void FactoryTest::Process(IOBuffer::Block* block, size_t size) {
  Unexpected("Process");
}

uint8_t FactoryTest::HandleRequest(uint8_t command) {
  Unexpected("HandleRequest");
  return 0;
}

}  // namespace stages
