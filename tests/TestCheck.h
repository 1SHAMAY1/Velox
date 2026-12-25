#pragma once

/**
 * @file TestCheck.h
 * @brief Always-active test check macros that execute in both Debug and Release builds
 *        (never stripped by /DNDEBUG).
 */

#include <iostream>
#include <cstdlib>

#define VELOX_CHECK(expr) \
    do { \
        if (!(expr)) { \
            std::cerr << "\n[VELOX_CHECK FAILED] " << #expr \
                      << "\n  at " << __FILE__ << ":" << __LINE__ << std::endl; \
            std::exit(1); \
        } \
    } while (0)

#define VELOX_CHECK_MSG(expr, msg) \
    do { \
        if (!(expr)) { \
            std::cerr << "\n[VELOX_CHECK FAILED] " << #expr \
                      << "\n  message: " << msg \
                      << "\n  at " << __FILE__ << ":" << __LINE__ << std::endl; \
            std::exit(1); \
        } \
    } while (0)
