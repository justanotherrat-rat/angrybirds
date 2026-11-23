#include "testing.h"
int main() {
  int failedTests = 0;
  for (const auto& t : testing::registry()) {
    const int before = testing::failures();
    std::cout << "[ RUN  ] " << t.name << "\n";
    t.fn();
    const bool ok = testing::failures() == before;
    failedTests += !ok;
    std::cout << (ok ? "[  OK  ] " : "[ FAIL ] ") << t.name << "\n";
  }
  std::cout << "\n" << testing::registry().size() - failedTests << "/" << testing::registry().size()
            << " tests passed\n";
  return failedTests ? 1 : 0;
}
