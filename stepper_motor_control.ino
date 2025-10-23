#include <Arduino.h>

// Simple open-loop control for a unipolar/bipolar four-wire stepper motor.
// Two normally-open push buttons request clockwise or counter-clockwise
// rotation.  Motion is handled without calls to delay() so that the sketch
// remains responsive while the motor spins.  Coils are automatically released
// shortly after motion stops to avoid unnecessary heating.

const uint8_t kStepperPins[] = {8, 9, 10, 11};
constexpr size_t kStepperPinCount = sizeof(kStepperPins) / sizeof(kStepperPins[0]);

const uint8_t kButtonClockwise = 2;           // Active LOW with INPUT_PULLUP
const uint8_t kButtonCounterClockwise = 3;    // Active LOW with INPUT_PULLUP

const unsigned long kStepIntervalMs = 4;      // Time between steps during motion
const unsigned long kDebounceIntervalMs = 25; // Button debounce interval
const unsigned long kCoilHoldMs = 250;        // Keep coils energized after motion

const uint8_t kStepSequence[][kStepperPinCount] = {
  {HIGH, LOW, HIGH, LOW},
  {LOW, HIGH, HIGH, LOW},
  {LOW, HIGH, LOW, HIGH},
  {HIGH, LOW, LOW, HIGH},
};
constexpr int kStepSequenceLength = static_cast<int>(sizeof(kStepSequence) / sizeof(kStepSequence[0]));

struct DebouncedButton {
  const uint8_t pin;
  bool lastReading;
  bool stableState;
  unsigned long lastChange;
};

DebouncedButton gClockwiseButton = {kButtonClockwise, false, false, 0};
DebouncedButton gCounterClockwiseButton = {kButtonCounterClockwise, false, false, 0};

int gCurrentStepIndex = 0;
int gRequestedDirection = 0;
bool gCoilsEnergized = false;
unsigned long gLastStepTimestamp = 0;
unsigned long gLastMotionTimestamp = 0;

bool readButtonPressed(uint8_t pin) {
  return digitalRead(pin) == LOW;
}

bool updateButton(DebouncedButton &button, unsigned long now) {
  const bool reading = readButtonPressed(button.pin);

  if (reading != button.lastReading) {
    button.lastReading = reading;
    button.lastChange = now;
  }

  if ((now - button.lastChange) >= kDebounceIntervalMs && button.stableState != button.lastReading) {
    button.stableState = button.lastReading;
  }

  return button.stableState;
}

void applyStep(int stepIndex) {
  for (size_t i = 0; i < kStepperPinCount; ++i) {
    digitalWrite(kStepperPins[i], kStepSequence[stepIndex][i]);
  }
}

void releaseMotor() {
  for (size_t i = 0; i < kStepperPinCount; ++i) {
    digitalWrite(kStepperPins[i], LOW);
  }
}

void performStep(int direction, unsigned long now) {
  gCurrentStepIndex = (gCurrentStepIndex + direction + kStepSequenceLength) % kStepSequenceLength;
  applyStep(gCurrentStepIndex);

  gCoilsEnergized = true;
  gLastStepTimestamp = now;
  gLastMotionTimestamp = now;
}

void setup() {
  for (size_t i = 0; i < kStepperPinCount; ++i) {
    pinMode(kStepperPins[i], OUTPUT);
    digitalWrite(kStepperPins[i], LOW);
  }

  pinMode(kButtonClockwise, INPUT_PULLUP);
  pinMode(kButtonCounterClockwise, INPUT_PULLUP);

  gClockwiseButton.lastReading = readButtonPressed(kButtonClockwise);
  gClockwiseButton.stableState = gClockwiseButton.lastReading;

  gCounterClockwiseButton.lastReading = readButtonPressed(kButtonCounterClockwise);
  gCounterClockwiseButton.stableState = gCounterClockwiseButton.lastReading;
}

void loop() {
  const unsigned long now = millis();

  const bool clockwisePressed = updateButton(gClockwiseButton, now);
  const bool counterClockwisePressed = updateButton(gCounterClockwiseButton, now);

  if (clockwisePressed != counterClockwisePressed) {
    gRequestedDirection = clockwisePressed ? 1 : -1;
  } else {
    gRequestedDirection = 0;
  }

  if (gRequestedDirection != 0) {
    if ((now - gLastStepTimestamp) >= kStepIntervalMs) {
      performStep(gRequestedDirection, now);
    }
  } else if (gCoilsEnergized && (now - gLastMotionTimestamp) >= kCoilHoldMs) {
    releaseMotor();
    gCoilsEnergized = false;
  }
}
