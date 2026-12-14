#pragma once

#include <cmath>
#include <functional>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace test {

struct TestCase {
    std::string name;
    std::function<void()> fn;
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> cases;
    return cases;
}

struct Registrar {
    Registrar(const char* name, std::function<void()> fn) {
        registry().push_back(TestCase{name, std::move(fn)});
    }
};

class AssertionFailure : public std::runtime_error {
public:
    explicit AssertionFailure(const std::string& msg)
        : std::runtime_error(msg) {}
};

inline void fail(const char* file, int line, const std::string& message) {
    std::ostringstream oss;
    oss << file << ":" << line << ": " << message;
    throw AssertionFailure(oss.str());
}

template <typename T, typename = void>
struct is_streamable : std::false_type {};

template <typename T>
struct is_streamable<T,
    std::void_t<decltype(std::declval<std::ostream&>() << std::declval<const T&>())>>
    : std::true_type {};

template <typename T>
void appendValue(std::ostringstream& oss, const T& value) {
    if constexpr (is_streamable<T>::value) {
        oss << value;
    } else {
        oss << "<non-streamable>";
    }
}

template <typename T, typename U>
void expectEq(const T& actual,
              const U& expected,
              const char* actualExpr,
              const char* expectedExpr,
              const char* file,
              int line) {
    if (!(actual == expected)) {
        std::ostringstream oss;
        oss << "Expected " << actualExpr << " == " << expectedExpr << " (actual=";
        appendValue(oss, actual);
        oss << ", expected=";
        appendValue(oss, expected);
        oss << ")";
        fail(file, line, oss.str());
    }
}

inline void expectNear(double actual,
                       double expected,
                       double tol,
                       const char* actualExpr,
                       const char* expectedExpr,
                       const char* file,
                       int line) {
    if (std::isnan(actual) || std::isnan(expected) || std::fabs(actual - expected) > tol) {
        std::ostringstream oss;
        oss << "Expected |" << actualExpr << " - " << expectedExpr << "| <= " << tol
            << " (actual=" << actual << ", expected=" << expected << ")";
        fail(file, line, oss.str());
    }
}

inline int runAllTests(const std::string& suiteName) {
    int passed = 0;
    int failed = 0;

    std::cout << "[SUITE] " << suiteName << " (" << registry().size() << " tests)\n";
    for (const auto& tc : registry()) {
        try {
            tc.fn();
            ++passed;
            std::cout << "  [PASS] " << tc.name << '\n';
        } catch (const std::exception& ex) {
            ++failed;
            std::cerr << "  [FAIL] " << tc.name << " -> " << ex.what() << '\n';
        }
    }

    std::cout << "[SUMMARY] " << passed << " passed, " << failed << " failed\n";
    return failed == 0 ? 0 : 1;
}

} // namespace test

#define TEST_CONCAT_IMPL(a, b) a##b
#define TEST_CONCAT(a, b) TEST_CONCAT_IMPL(a, b)

#define TEST_CASE(name)                                                                           \
    static void TEST_CONCAT(testFn_, __LINE__)();                                                 \
    static ::test::Registrar TEST_CONCAT(testReg_, __LINE__)(name, TEST_CONCAT(testFn_, __LINE__)); \
    static void TEST_CONCAT(testFn_, __LINE__)()

#define EXPECT_TRUE(cond)                                                                         \
    do {                                                                                          \
        if (!(cond)) {                                                                            \
            ::test::fail(__FILE__, __LINE__, std::string("Expected true: ") + #cond);             \
        }                                                                                         \
    } while (false)

#define EXPECT_FALSE(cond)                                                                        \
    do {                                                                                          \
        if ((cond)) {                                                                             \
            ::test::fail(__FILE__, __LINE__, std::string("Expected false: ") + #cond);            \
        }                                                                                         \
    } while (false)

#define EXPECT_EQ(actual, expected)                                                               \
    ::test::expectEq((actual), (expected), #actual, #expected, __FILE__, __LINE__)

#define EXPECT_NEAR(actual, expected, tol)                                                        \
    ::test::expectNear((actual), (expected), (tol), #actual, #expected, __FILE__, __LINE__)

#define EXPECT_THROW(stmt, excType)                                                               \
    do {                                                                                          \
        bool caught = false;                                                                      \
        try {                                                                                     \
            stmt;                                                                                 \
        } catch (const excType&) {                                                                \
            caught = true;                                                                        \
        }                                                                                         \
        if (!caught) {                                                                            \
            ::test::fail(__FILE__, __LINE__, std::string("Expected exception ") + #excType);      \
        }                                                                                         \
    } while (false)
