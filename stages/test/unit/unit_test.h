#ifndef STAGES_TEST_UNIT_TEST_H_
#define STAGES_TEST_UNIT_TEST_H_

#include <cmath>
#include <cstdio>

// Number of failed tests in this test program; main() returns UT_RESULT() so
// that a failing test fails `make`.
static int ut_failures = 0;
#define UT_RESULT() (ut_failures == 0 ? 0 : 1)

#define UT_TEST(name) int test_##name()
#define UT_ASSERT_TRUE(x) \
  if (!(x)) { \
    printf("FAIL: %s (%s:%d)\n", #x, __FILE__, __LINE__); \
    return 1; \
  }
#define UT_ASSERT_EQ(a, b) \
  if ((a) != (b)) { \
    printf("FAIL: %s != %s (%ld != %ld) (%s:%d)\n", #a, #b, (long)(a), \
           (long)(b), __FILE__, __LINE__); \
    return 1; \
  }
#define UT_ASSERT_FLOAT_EQ(a, b, eps) \
  if (fabsf((a) - (b)) > (eps)) { \
    printf("FAIL: %s ~= %s (%f != %f) (%s:%d)\n", #a, #b, (float)(a), \
           (float)(b), __FILE__, __LINE__); \
    return 1; \
  }
#define UT_RUN_TEST(name) \
  do { \
    printf("Running %s...\n", #name); \
    if (test_##name()) { \
      printf("FAIL: %s\n", #name); \
      ++ut_failures; \
    } else { \
      printf("PASSED\n"); \
    } \
  } while (0)

#endif
