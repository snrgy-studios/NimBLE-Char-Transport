#pragma once
#include <stdlib.h>
#define MALLOC_CAP_SPIRAM 1
#define MALLOC_CAP_8BIT 2
// Pretend PSRAM is absent so the fallback path is what gets exercised.
static inline void* heap_caps_malloc(size_t, int) { return nullptr; }
