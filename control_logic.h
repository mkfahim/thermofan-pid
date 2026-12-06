#ifndef THERMOFAN_CONTROL_LOGIC_H
#define THERMOFAN_CONTROL_LOGIC_H

#include <stdint.h>

namespace control_logic {

struct TempStep {
  float minTempC;
  uint16_t targetRpm;
};

constexpr TempStep kTempCurve[] = {
    {33.0f, 1600},
    {30.0f, 1300},
    {28.0f, 1000},
    {25.0f, 800},
    {20.0f, 500},
};

inline uint16_t targetRpmForTemperature(float tempC) {
  for (const TempStep& step : kTempCurve) {
    if (tempC >= step.minTempC) return step.targetRpm;
  }
  return 0;
}

inline uint16_t stepManualTargetUp(uint16_t rpm, uint16_t stepRpm,
                                   uint16_t normalMaxRpm, uint16_t boostRpm) {
  const uint16_t next = rpm + stepRpm;
  return (next > normalMaxRpm) ? boostRpm : next;
}

inline uint16_t stepManualTargetDown(uint16_t rpm, uint16_t minRpm,
                                     uint16_t stepRpm, uint16_t normalMaxRpm,
                                     uint16_t boostRpm) {
  if (rpm >= boostRpm) return normalMaxRpm;
  const uint16_t floorRpm = minRpm + stepRpm;
  return (rpm > floorRpm) ? (rpm - stepRpm) : minRpm;
}

}  // namespace control_logic

#endif  // THERMOFAN_CONTROL_LOGIC_H
