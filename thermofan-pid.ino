/**
 * @file    TempControlledFan.ino
 * @brief   Dual-mode (AUTO / MANUAL) closed-loop DC fan controller.
 *
 * AUTO   : DHT11 temperature selects a target RPM from a lookup curve.
 * MANUAL : UP / DOWN buttons step the target RPM.
 * In both modes a PID loop trims the PWM duty so the tach-measured RPM
 * converges on the target. Status is shown on a 16x2 I2C LCD and logged
 * over Serial.
 *
 * Hardware : Arduino Uno/Nano, L298N-style H-bridge, DHT11, 16x2 I2C LCD,
 *            tach (1 pulse/rev) on an external-interrupt pin, 5 push buttons.
 */

#include <DHT.h>
#include <LiquidCrystal_I2C.h>
#include <Wire.h>

// ============================================================================
// Configuration
// ============================================================================
namespace cfg {

// ---- Pin map ---------------------------------------------------------------
constexpr uint8_t kPinTach     = 2;  // Must be an external-interrupt pin.
constexpr uint8_t kPinBtnDir   = 3;
constexpr uint8_t kPinBtnUp    = 4;
constexpr uint8_t kPinBtnDown  = 5;
constexpr uint8_t kPinBtnMode  = 6;
constexpr uint8_t kPinBtnPower = 7;
constexpr uint8_t kPinDht      = 8;
constexpr uint8_t kPinMotorEn  = 9;   // PWM
constexpr uint8_t kPinMotorIn1 = 10;
constexpr uint8_t kPinMotorIn2 = 11;

// ---- LCD -------------------------------------------------------------------
constexpr uint8_t kLcdI2cAddress = 0x27;
constexpr uint8_t kLcdCols       = 16;
constexpr uint8_t kLcdRows       = 2;
constexpr char    kDegreeGlyph   = static_cast<char>(0xDF);  // HD44780 ROM '°'

// ---- Timing (ms) -----------------------------------------------------------
constexpr uint32_t kSplashMs             = 2000;
constexpr uint32_t kButtonDebounceMs     = 30;
constexpr uint32_t kTachDebounceMs       = 20;
constexpr uint32_t kRpmWindowMs          = 3000;  // RPM measurement + PID period
constexpr uint32_t kTempSampleIntervalMs = 2000;  // DHT11 max rate is ~1 Hz
constexpr uint32_t kDisplayRefreshMs     = 200;

// ---- Tachometer ------------------------------------------------------------
constexpr float kPulsesPerRev = 1.0f;

// ---- Motor limits ----------------------------------------------------------
constexpr uint8_t  kMinPwm    = 50;   // Below this the motor stalls.
constexpr uint8_t  kMaxPwm    = 255;
constexpr uint16_t kMinRunRpm = 300;  // Targets below this mean "stopped".

// ---- Manual mode -----------------------------------------------------------
constexpr uint16_t kManualDefaultRpm   = 1200;
constexpr uint16_t kManualMinRpm       = 500;
constexpr uint16_t kManualStepRpm      = 100;
constexpr uint16_t kManualNormalMaxRpm = 1600;
constexpr uint16_t kManualBoostRpm     = 3000;  // Shown as "MAX" on the LCD.

// ---- PID -------------------------------------------------------------------
constexpr float kKp            = 0.08f;
constexpr float kKi            = 0.02f;
constexpr float kKd            = 0.005f;
constexpr float kIntegralLimit = 100.0f;
constexpr float kRpmLogEpsilon = 1.0f;  // Min RPM change that triggers a log line.

}  // namespace cfg

// ============================================================================
// Temperature -> target RPM curve (ordered hottest first)
// ============================================================================
struct TempStep {
  float    minTempC;
  uint16_t targetRpm;
};

constexpr TempStep kTempCurve[] = {
    {33.0f, 1600},
    {30.0f, 1300},
    {28.0f, 1000},
    {25.0f, 800},
    {20.0f, 500},
};

// ============================================================================
// Types
// ============================================================================
enum class Mode : uint8_t { kAuto, kManual };

struct FanState {
  bool     powerOn      = true;
  Mode     mode         = Mode::kAuto;
  bool     forward      = true;
  float    tempC        = 0.0f;
  uint16_t targetRpm    = 0;
  float    measuredRpm  = 0.0f;
  float    duty         = 0.0f;   // Accumulated PWM command, 0..255
  bool     logPending   = true;   // Emit a Serial status line on next pass.
};

/** Debounced, edge-detecting active-low push button (non-blocking). */
class Button {
 public:
  explicit Button(uint8_t pin) : pin_(pin) {}

  void begin() {
    pinMode(pin_, INPUT_PULLUP);
    lastReading_ = stable_ = (digitalRead(pin_) == HIGH);
  }

  /** @return true exactly once per debounced press. Call every loop. */
  bool wasPressed(uint32_t now) {
    const bool reading = (digitalRead(pin_) == HIGH);
    if (reading != lastReading_) {
      lastReading_ = reading;
      lastChangeMs_ = now;
    }
    if ((now - lastChangeMs_) >= cfg::kButtonDebounceMs && reading != stable_) {
      stable_ = reading;
      return !stable_;  // Pressed == LOW.
    }
    return false;
  }

 private:
  const uint8_t pin_;
  bool          lastReading_  = true;
  bool          stable_       = true;
  uint32_t      lastChangeMs_ = 0;
};

/** H-bridge driver: direction pins + PWM enable. */
class MotorDriver {
 public:
  MotorDriver(uint8_t pinEn, uint8_t pinIn1, uint8_t pinIn2)
      : en_(pinEn), in1_(pinIn1), in2_(pinIn2) {}

  void begin() const {
    pinMode(en_, OUTPUT);
    pinMode(in1_, OUTPUT);
    pinMode(in2_, OUTPUT);
    stop();
  }

  void drive(bool forward, uint8_t duty) const {
    digitalWrite(in1_, forward ? HIGH : LOW);
    digitalWrite(in2_, forward ? LOW : HIGH);
    analogWrite(en_, duty);
  }

  void stop() const {
    analogWrite(en_, 0);
    digitalWrite(in1_, LOW);
    digitalWrite(in2_, LOW);
  }

 private:
  const uint8_t en_, in1_, in2_;
};

/**
 * PID term calculator. Returns the raw P+I+D sum; the caller decides how to
 * apply it (see updateControlLoop(): it is accumulated onto the duty).
 */
class PidController {
 public:
  PidController(float kp, float ki, float kd) : kp_(kp), ki_(ki), kd_(kd) {}

  void reset() {
    integral_ = 0.0f;
    previousError_ = 0.0f;
  }

  float compute(float error, float dtSeconds) {
    integral_ += error * dtSeconds;
    integral_ = constrain(integral_, -cfg::kIntegralLimit, cfg::kIntegralLimit);
    const float derivative = (error - previousError_) / dtSeconds;
    previousError_ = error;
    return (kp_ * error) + (ki_ * integral_) + (kd_ * derivative);
  }

 private:
  const float kp_, ki_, kd_;
  float integral_      = 0.0f;
  float previousError_ = 0.0f;
};

// ============================================================================
// Tachometer (ISR-shared state is kept private to this namespace)
// ============================================================================
namespace tach {

volatile uint32_t pulseCount  = 0;
volatile uint32_t lastPulseMs = 0;

void onPulse() {
  const uint32_t now = millis();
  if ((now - lastPulseMs) > cfg::kTachDebounceMs) {
    ++pulseCount;
    lastPulseMs = now;
  }
}

/** Atomically read-and-clear the pulse counter. */
uint32_t takePulseCount() {
  noInterrupts();
  const uint32_t count = pulseCount;
  pulseCount = 0;
  interrupts();
  return count;
}

}  // namespace tach

// ============================================================================
// Global objects
// ============================================================================
namespace {

LiquidCrystal_I2C lcd(cfg::kLcdI2cAddress, cfg::kLcdCols, cfg::kLcdRows);
DHT               dht(cfg::kPinDht, DHT11);
MotorDriver       motor(cfg::kPinMotorEn, cfg::kPinMotorIn1, cfg::kPinMotorIn2);
PidController     pid(cfg::kKp, cfg::kKi, cfg::kKd);

Button btnPower(cfg::kPinBtnPower);
Button btnMode(cfg::kPinBtnMode);
Button btnDir(cfg::kPinBtnDir);
Button btnUp(cfg::kPinBtnUp);
Button btnDown(cfg::kPinBtnDown);

FanState fan;

uint32_t lastRpmSampleMs  = 0;
uint32_t lastTempSampleMs = 0;
uint32_t lastDisplayMs    = 0;

}  // namespace

// ============================================================================
// Pure helpers
// ============================================================================
static uint16_t targetRpmForTemperature(float tempC) {
  for (const TempStep& step : kTempCurve) {
    if (tempC >= step.minTempC) return step.targetRpm;
  }
  return 0;  // Cooler than the lowest step: fan off.
}

static uint16_t stepManualTargetUp(uint16_t rpm) {
  const uint16_t next = rpm + cfg::kManualStepRpm;
  return (next > cfg::kManualNormalMaxRpm) ? cfg::kManualBoostRpm : next;
}

static uint16_t stepManualTargetDown(uint16_t rpm) {
  if (rpm >= cfg::kManualBoostRpm) return cfg::kManualNormalMaxRpm;
  const uint16_t floorRpm = cfg::kManualMinRpm + cfg::kManualStepRpm;
  return (rpm > floorRpm) ? (rpm - cfg::kManualStepRpm) : cfg::kManualMinRpm;
}

// ============================================================================
// State transitions
// ============================================================================
static void resetControlState() {
  pid.reset();
  fan.duty = 0.0f;
}

static void togglePower(uint32_t now) {
  fan.powerOn = !fan.powerOn;
  resetControlState();

  if (fan.powerOn) {
    // Discard pulses accumulated while off so the first RPM sample is clean.
    tach::takePulseCount();
    lastRpmSampleMs = now;
    fan.logPending = true;
    Serial.println(F("[EVENT] System Power -> ON"));
  } else {
    fan.measuredRpm = 0.0f;
    Serial.println(F("[EVENT] System Power -> OFF"));
  }

  lcd.clear();
  lastDisplayMs = now - cfg::kDisplayRefreshMs;  // Force immediate redraw.
}

static void toggleMode() {
  fan.mode = (fan.mode == Mode::kAuto) ? Mode::kManual : Mode::kAuto;
  resetControlState();
  if (fan.mode == Mode::kManual) fan.targetRpm = cfg::kManualDefaultRpm;
  fan.logPending = true;
}

static void toggleDirection() {
  fan.forward = !fan.forward;
  fan.logPending = true;
}

// ============================================================================
// Sensing & target selection
// ============================================================================
static void sampleTemperature(uint32_t now) {
  if ((now - lastTempSampleMs) < cfg::kTempSampleIntervalMs) return;
  lastTempSampleMs = now;

  const float t = dht.readTemperature();
  if (isnan(t)) return;  // Sensor glitch: keep last good value.

  // Act on whole-degree changes only; filters sub-degree jitter.
  if (static_cast<int>(t) != static_cast<int>(fan.tempC)) {
    fan.tempC = t;
    fan.logPending = true;
  }
}

static void updateTargetRpm(uint32_t now, bool upPressed, bool downPressed) {
  if (fan.mode == Mode::kAuto) {
    sampleTemperature(now);
    fan.targetRpm = targetRpmForTemperature(fan.tempC);
    return;
  }

  if (upPressed) {
    fan.targetRpm = stepManualTargetUp(fan.targetRpm);
    fan.logPending = true;
  }
  if (downPressed) {
    fan.targetRpm = stepManualTargetDown(fan.targetRpm);
    fan.logPending = true;
  }
}

// ============================================================================
// Control loop
// ============================================================================
static void updateControlLoop(uint32_t now) {
  if ((now - lastRpmSampleMs) < cfg::kRpmWindowMs) return;
  lastRpmSampleMs = now;

  constexpr float kWindowSec = cfg::kRpmWindowMs / 1000.0f;

  const float revolutions = static_cast<float>(tach::takePulseCount()) / cfg::kPulsesPerRev;
  const float rpm = (revolutions / kWindowSec) * 60.0f;

  if (fabsf(rpm - fan.measuredRpm) > cfg::kRpmLogEpsilon) fan.logPending = true;
  fan.measuredRpm = rpm;

  if (fan.targetRpm < cfg::kMinRunRpm) {
    resetControlState();
    return;
  }

  const float error = static_cast<float>(fan.targetRpm) - fan.measuredRpm;
  fan.duty += pid.compute(error, kWindowSec);

  if (fan.duty < cfg::kMinPwm)      fan.duty = 0.0f;
  else if (fan.duty > cfg::kMaxPwm) fan.duty = cfg::kMaxPwm;
}

static void applyMotorOutput() {
  const bool shouldRun = (fan.targetRpm >= cfg::kMinRunRpm) && (fan.duty >= cfg::kMinPwm);
  if (shouldRun) {
    motor.drive(fan.forward, static_cast<uint8_t>(fan.duty));
  } else {
    motor.stop();
  }
}

// ============================================================================
// Output: LCD + Serial
// ============================================================================
/** Writes `text` to a row, space-padded to the full width (no lcd.clear flicker). */
static void printRow(uint8_t row, const char* text) {
  char line[cfg::kLcdCols + 1];
  uint8_t i = 0;
  for (; i < cfg::kLcdCols && text[i] != '\0'; ++i) line[i] = text[i];
  for (; i < cfg::kLcdCols; ++i) line[i] = ' ';
  line[cfg::kLcdCols] = '\0';

  lcd.setCursor(0, row);
  lcd.print(line);
}

static void refreshDisplay(uint32_t now) {
  if ((now - lastDisplayMs) < cfg::kDisplayRefreshMs) return;
  lastDisplayMs = now;

  if (!fan.powerOn) {
    printRow(0, "  SYSTEM: OFF");
    printRow(1, "Press PWR to ON");
    return;
  }

  char row0[24];
  char row1[24];

  // Fixed-point formatting: AVR snprintf has no %f support.
  const int tenths = static_cast<int>(fan.tempC * 10.0f);
  snprintf(row0, sizeof(row0), "%02d.%d%cC %-4s  %s",
           tenths / 10, abs(tenths % 10), cfg::kDegreeGlyph,
           (fan.mode == Mode::kAuto) ? "AUTO" : "MAN",
           fan.forward ? "FWD" : "REV");

  const int rpm = static_cast<int>(fan.measuredRpm);
  if (fan.targetRpm > cfg::kManualNormalMaxRpm) {
    snprintf(row1, sizeof(row1), "T:MAX  R:%4d", rpm);
  } else {
    snprintf(row1, sizeof(row1), "T:%4u R:%4d", static_cast<unsigned>(fan.targetRpm), rpm);
  }

  printRow(0, row0);
  printRow(1, row1);
}

static void logStatus() {
  Serial.print(F("[UPDATE] Temp: "));
  Serial.print(fan.tempC);
  Serial.print(F("C | Mode: "));
  Serial.print(fan.mode == Mode::kAuto ? F("AUTO") : F("MAN"));
  Serial.print(F(" | Target RPM: "));
  Serial.print(fan.targetRpm);
  Serial.print(F(" | Actual RPM: "));
  Serial.print(static_cast<int>(fan.measuredRpm));
  Serial.print(F(" | PWM: "));
  Serial.print(static_cast<int>(fan.duty));
  Serial.print(F(" | Dir: "));
  Serial.println(fan.forward ? F("FWD") : F("REV"));
}

// ============================================================================
// Arduino entry points
// ============================================================================
void setup() {
  Serial.begin(9600);
  dht.begin();

  lcd.init();
  lcd.backlight();
  printRow(0, "TEMP CONTROLLED");
  printRow(1, "FAN Starting...");

  Serial.println(F("=========================================="));
  Serial.println(F(" Dual-Mode PID Fan Control System Started "));
  Serial.println(F("=========================================="));

  motor.begin();

  pinMode(cfg::kPinTach, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(cfg::kPinTach), tach::onPulse, FALLING);

  btnPower.begin();
  btnMode.begin();
  btnDir.begin();
  btnUp.begin();
  btnDown.begin();

  delay(cfg::kSplashMs);  // Also gives the DHT11 time to settle.
  lcd.clear();

  lastRpmSampleMs = millis();
}

void loop() {
  const uint32_t now = millis();

  // Poll every button each pass so edge state never goes stale.
  const bool powerPressed = btnPower.wasPressed(now);
  const bool modePressed  = btnMode.wasPressed(now);
  const bool dirPressed   = btnDir.wasPressed(now);
  const bool upPressed    = btnUp.wasPressed(now);
  const bool downPressed  = btnDown.wasPressed(now);

  if (powerPressed) togglePower(now);

  if (fan.powerOn) {
    if (modePressed) toggleMode();
    if (dirPressed)  toggleDirection();

    updateTargetRpm(now, upPressed, downPressed);
    updateControlLoop(now);
    applyMotorOutput();

    if (fan.logPending) {
      logStatus();
      fan.logPending = false;
    }
  } else {
    motor.stop();
    fan.measuredRpm = 0.0f;
  }

  refreshDisplay(now);
}
