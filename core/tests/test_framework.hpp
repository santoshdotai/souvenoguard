// Minimal dependency-free test harness.
#pragma once

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace mptest {

struct Case {
  const char* name;
  std::function<void()> fn;
};
inline std::vector<Case>& registry() {
  static std::vector<Case> r;
  return r;
}
inline int& failures() {
  static int f = 0;
  return f;
}
struct Registrar {
  Registrar(const char* n, std::function<void()> f) { registry().push_back({n, std::move(f)}); }
};

}  // namespace mptest

#define MP_CAT2(a, b) a##b
#define MP_CAT(a, b) MP_CAT2(a, b)
#define TEST(name)                                                        \
  static void name();                                                     \
  static mptest::Registrar MP_CAT(reg_, name)(#name, name);               \
  static void name()

#define CHECK(cond)                                                                        \
  do {                                                                                     \
    if (!(cond)) {                                                                         \
      std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                        \
      ++mptest::failures();                                                                \
    }                                                                                      \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                              \
  do {                                                                                     \
    const double va_ = (a), vb_ = (b);                                                     \
    if (!(std::abs(va_ - vb_) <= (tol))) {                                                 \
      std::printf("  FAIL %s:%d: %s = %.6g vs %s = %.6g (tol %.3g)\n", __FILE__, __LINE__, \
                  #a, va_, #b, vb_, static_cast<double>(tol));                            \
      ++mptest::failures();                                                                \
    }                                                                                      \
  } while (0)

#define TEST_MAIN()                                                   \
  int main() {                                                        \
    for (auto& c : mptest::registry()) {                              \
      const int before = mptest::failures();                          \
      c.fn();                                                         \
      std::printf("[%s] %s\n", mptest::failures() == before ? "PASS" : "FAIL", c.name); \
    }                                                                 \
    std::printf("%d failure(s)\n", mptest::failures());               \
    return mptest::failures() == 0 ? 0 : 1;                           \
  }
