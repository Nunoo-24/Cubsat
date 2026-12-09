#pragma once

// Minimal test helper. Failures stay active in Release builds (unlike assert).
#include <cstdio>

namespace sensing_test {
inline int failures = 0;
}

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++sensing_test::failures;                                            \
        }                                                                        \
    } while (0)

// Returns the process exit code and prints a one-line result.
inline int finish(const char* name) {
    if (sensing_test::failures == 0) {
        std::printf("PASS: %s\n", name);
        return 0;
    }
    std::fprintf(stderr, "FAILED: %s (%d failed checks)\n", name, sensing_test::failures);
    return 1;
}
