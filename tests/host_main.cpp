#include <unity.h>

void setup();

void setUp() {}
void tearDown() {}

int main() {
  setup();
  return Unity.TestFailures != 0;
}
