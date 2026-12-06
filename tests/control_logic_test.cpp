#include "../control_logic.h"

#include <cstdlib>
#include <iostream>

namespace {

int failures = 0;

void expectEqual(uint16_t actual, uint16_t expected, const char* name) {
  if (actual == expected) return;
  std::cerr << name << ": expected " << expected << ", got " << actual << '\n';
  ++failures;
}

void testTemperatureTargets() {
  expectEqual(control_logic::targetRpmForTemperature(19.9f), 0,
              "temperature below minimum");
  expectEqual(control_logic::targetRpmForTemperature(20.0f), 500,
              "20 C threshold");
  expectEqual(control_logic::targetRpmForTemperature(24.9f), 500,
              "below 25 C threshold");
  expectEqual(control_logic::targetRpmForTemperature(25.0f), 800,
              "25 C threshold");
  expectEqual(control_logic::targetRpmForTemperature(27.9f), 800,
              "below 28 C threshold");
  expectEqual(control_logic::targetRpmForTemperature(28.0f), 1000,
              "28 C threshold");
  expectEqual(control_logic::targetRpmForTemperature(29.9f), 1000,
              "below 30 C threshold");
  expectEqual(control_logic::targetRpmForTemperature(30.0f), 1300,
              "30 C threshold");
  expectEqual(control_logic::targetRpmForTemperature(32.9f), 1300,
              "below 33 C threshold");
  expectEqual(control_logic::targetRpmForTemperature(33.0f), 1600,
              "33 C threshold");
  expectEqual(control_logic::targetRpmForTemperature(40.0f), 1600,
              "temperature above maximum");
}

void testManualTargetSteps() {
  constexpr uint16_t minRpm = 500;
  constexpr uint16_t stepRpm = 100;
  constexpr uint16_t normalMaxRpm = 1600;
  constexpr uint16_t boostRpm = 3000;

  expectEqual(control_logic::stepManualTargetUp(1200, stepRpm, normalMaxRpm,
                                                 boostRpm),
              1300, "manual up step");
  expectEqual(control_logic::stepManualTargetUp(1500, stepRpm, normalMaxRpm,
                                                 boostRpm),
              normalMaxRpm, "manual up to normal maximum");
  expectEqual(control_logic::stepManualTargetUp(1600, stepRpm, normalMaxRpm,
                                                 boostRpm),
              boostRpm, "manual up to boost");
  expectEqual(control_logic::stepManualTargetDown(600, minRpm, stepRpm,
                                                   normalMaxRpm, boostRpm),
              minRpm, "manual down to minimum");
  expectEqual(control_logic::stepManualTargetDown(700, minRpm, stepRpm,
                                                   normalMaxRpm, boostRpm),
              600, "manual down step");
  expectEqual(control_logic::stepManualTargetDown(3000, minRpm, stepRpm,
                                                   normalMaxRpm, boostRpm),
              normalMaxRpm, "manual down from boost");
}

}  // namespace

int main() {
  testTemperatureTargets();
  testManualTargetSteps();

  if (failures != 0) {
    std::cerr << failures << " control-logic test(s) failed\n";
    return EXIT_FAILURE;
  }

  std::cout << "All control-logic tests passed\n";
  return EXIT_SUCCESS;
}
