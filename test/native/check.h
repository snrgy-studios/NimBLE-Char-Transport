#pragma once

// Minimal assertion helper. These tests run on the host, not on target, so they
// deliberately avoid pulling in a framework — `./run.sh` is the whole harness.

#include <stdio.h>

inline int& checkFailures() {
  static int failures = 0;
  return failures;
}

#define CHECK(cond)                                          \
  do {                                                       \
    if (!(cond)) {                                           \
      printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
      checkFailures()++;                                     \
    }                                                        \
  } while (0)

inline int checkReport(const char* suite) {
  if (checkFailures() == 0) {
    printf("%s: all checks passed\n", suite);
    return 0;
  }
  printf("%s: %d CHECK(s) FAILED\n", suite, checkFailures());
  return 1;
}
