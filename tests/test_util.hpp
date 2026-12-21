#ifndef TEST_UTIL_HPP
#define TEST_UTIL_HPP

#include <iostream>
#include <sstream>
#include <string>

inline int test_failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            std::cerr << __FILE__ << ":" << __LINE__ << " CHECK failed: "     \
                      << #cond << "\n";                                       \
            ++test_failures;                                                   \
        }                                                                      \
    } while (0)

#define CHECK_EQ(a, b)                                                         \
    do {                                                                       \
        const auto _a = (a);                                                   \
        const auto _b = (b);                                                   \
        if (!(_a == _b)) {                                                     \
            std::cerr << __FILE__ << ":" << __LINE__ << " CHECK_EQ failed: "  \
                      << #a << " != " << #b << " (" << _a << " vs " << _b     \
                      << ")\n";                                                \
            ++test_failures;                                                   \
        }                                                                      \
    } while (0)

#endif // TEST_UTIL_HPP
