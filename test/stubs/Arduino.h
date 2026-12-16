#pragma once
#include <stdint.h>
#include <stddef.h>
#include <math.h>

#define PROGMEM

template <typename T>
inline T constrain(T x, T a, T b) {
    return (x < a) ? a : ((x > b) ? b : x);
}
