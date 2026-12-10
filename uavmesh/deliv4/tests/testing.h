// Tiny self-registering test framework (no external dependencies).
#pragma once
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

namespace testing {
inline std::string tmpdir() { return "/tmp"; }
struct TestCase { const char* name; void (*fn)(); };
inline std::vector<TestCase>& registry() { static std::vector<TestCase> r; return r; }
inline int& failures() { static int f = 0; return f; }
struct Registrar { Registrar(const char* n, void (*f)()) { registry().push_back({n, f}); } };

template <class F>
std::string thrownMessage(F f) {
  try { f(); } catch (const std::exception& e) { return e.what(); }
  return "<no exception thrown>";
}
}  // namespace testing

#define TEST(name) \
  static void name(); \
  static testing::Registrar reg_##name(#name, name); \
  static void name()

#define CHECK(cond) \
  do { if (!(cond)) { ++testing::failures(); std::cerr << __FILE__ << ":" << __LINE__ << ": CHECK failed: " #cond "\n"; } } while (0)

#define CHECK_NEAR(a, b, tol) \
  do { const double va_ = (a), vb_ = (b); if (!(std::fabs(va_ - vb_) <= (tol))) { ++testing::failures(); \
    std::cerr << __FILE__ << ":" << __LINE__ << ": CHECK_NEAR failed: " #a "=" << va_ << " vs " #b "=" << vb_ << " (tol " << (tol) << ")\n"; } } while (0)

#define CHECK_THROWS_WITH(expr, substr) \
  do { const std::string m_ = testing::thrownMessage([&] { (void)(expr); }); \
    if (m_.find(substr) == std::string::npos) { ++testing::failures(); \
      std::cerr << __FILE__ << ":" << __LINE__ << ": expected error containing '" << (substr) << "', got: " << m_ << "\n"; } } while (0)
