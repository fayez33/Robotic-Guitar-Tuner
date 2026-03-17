#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "arduinoFFT.h"
#include <PID_v1.h>

#define SAMPLES 128
#define SAMPLING_FREQUENCY 2048

arduinoFFT FFT = arduinoFFT();
LiquidCrystal_I2C lcd(0x27, 16, 2);

unsigned int samplingPeriod;
unsigned long microSeconds;
double vReal[SAMPLES];
double vImag[SAMPLES];
double peaks[5];
double freqsum = 0;
double freqavg = 0;
int j = 0;
double lastFreq = 0;
const double tolerance = 20.0;

float targetFreqs[] = { 82.4, 110.0, 146.8, 196.0, 246.9, 329.6 };
const char* stringNames[] = { "E2", "A2", "D3", "G3", "B3", "E4" };
int currentString = 1;

const int controlPin = 2;
const int autoTuneButton = 3;
const int upButton = 4;
const int downButton = 5;
const int stepPin = 6;

const int dirPin = 8;
const int enablePin = 9;
const int sleepPin = 10;
const int resetPin = 11;

double kp = 1.27;
double ki = 0.005;
double kd = 0.01;

double pidInput;
double pidOutput;
double pidSetpoint = 0;

PID myPID(&pidInput, &pidOutput, &pidSetpoint, kp, ki, kd, DIRECT);

const int stepsPerRevolution = 200;
const int microsteps = 16;
const int totalSteps = stepsPerRevolution * microsteps;
const int stepDelay = 4500;

const float tuningTolerance = 8.0;
const int maxTuningAttempts = 10;
const int maxStepsPerAdjustment = 400;

unsigned long lastButtonPress = 0;
const int debounceDelay = 300;

volatile bool fftTrigger = false;

void setup() {
  lcd.init();
  lcd.backlight();

  pinMode(controlPin, INPUT);
  pinMode(upButton, INPUT_PULLUP);
  pinMode(downButton, INPUT_PULLUP);
  pinMode(autoTuneButton, INPUT_PULLUP);

  pinMode(stepPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  pinMode(enablePin, OUTPUT);
  pinMode(sleepPin, OUTPUT);
  pinMode(resetPin, OUTPUT);

  digitalWrite(resetPin, HIGH);
  digitalWrite(sleepPin, LOW);
  digitalWrite(enablePin, HIGH);

  attachInterrupt(digitalPinToInterrupt(controlPin), triggerFFT, RISING);

  samplingPeriod = round(1000000.0 / SAMPLING_FREQUENCY);

  // PID settings
  myPID.SetOutputLimits(-maxStepsPerAdjustment, maxStepsPerAdjustment);
  myPID.SetMode(AUTOMATIC);

  displayIdleScreen(0.0);
}

void loop() {
  checkButtons();

  if (digitalRead(autoTuneButton) == LOW && (millis() - lastButtonPress > debounceDelay)) {
    delay(50);
    if (digitalRead(autoTuneButton) == LOW) {
      performAutoTuning();
      displayIdleScreen(0.0);
      lastButtonPress = millis();
    }
  }
}

void performAutoTuning() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Auto Tuning...");
  lcd.setCursor(0, 1);
  lcd.print(stringNames[currentString - 1]);
  lcd.print(" String");

  digitalWrite(sleepPin, HIGH);
  delay(2);
  digitalWrite(enablePin, LOW);
  delay(100);

  int attempts = 0;
  bool tuned = false;

  while (attempts < maxTuningAttempts && !tuned) {
    if (checkStopButton()) return;

    attempts++;
    lcd.setCursor(0, 1);
    lcd.print("Attempt ");
    lcd.print(attempts);
    lcd.print("      ");

    delay(1000);
    lcd.setCursor(0, 1);
    lcd.print("Pluck string   ");

    fftTrigger = false;
    unsigned long startWait = millis();
    while (!fftTrigger && (millis() - startWait < 10000)) {
      if (checkStopButton()) return;
      delay(10);
    }

    if (!fftTrigger) {
      lcd.setCursor(0, 1);
      lcd.print("Timeout!       ");
      delay(2000);
      break;
    }

    fftTrigger = false;
    double measuredFreq = measureFrequency();

    if (checkStopButton()) return;

    float target = targetFreqs[currentString - 1];
    measuredFreq *= 0.98;
    float upperBound = target * pow(2.0, 300.0 / 1200.0);
    float lowerBound = target * pow(2.0, -300.0 / 1200.0);

    if (measuredFreq < lowerBound || measuredFreq > upperBound) {
      displayTuningStatus(measuredFreq, "ERROR");
      delay(2000);
      continue;
    }

    float centsDiff = 1200.0 * log2(measuredFreq / target);

    if (abs(centsDiff) <= tuningTolerance) {
      tuned = true;
      displayTuningStatus(measuredFreq, "In Tune");
      delay(2000);
      break;
    } else if (centsDiff > 0) {
      displayTuningStatus(measuredFreq, "Too High");
    } else {
      displayTuningStatus(measuredFreq, "Too Low");
    }

    // === PID Control ===
    pidInput = centsDiff;
    myPID.Compute();
    int steps = round(pidOutput);


    if (steps != 0) {
      lcd.setCursor(0, 1);
      lcd.print("Adjusting...   ");
      moveStepperWithStopCheck(steps);
      delay(2000);
    }
  }

  if (!tuned && attempts >= maxTuningAttempts) {
    lcd.setCursor(0, 1);
    lcd.print("Failed to tune ");
    delay(2000);
  }

  digitalWrite(enablePin, HIGH);
  digitalWrite(sleepPin, LOW);
}

bool checkStopButton() {
  if (digitalRead(autoTuneButton) == LOW) {
    disableStepperAndReturn();
    while (digitalRead(autoTuneButton) == LOW)
      ;  // wait for release
    return true;
  }
  return false;
}

void disableStepperAndReturn() {
  digitalWrite(enablePin, HIGH);
  digitalWrite(sleepPin, LOW);
  displayCancelledMessage();
}

void displayCancelledMessage() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Tuning Stopped");
  lcd.setCursor(0, 1);
  lcd.print("by User        ");
  delay(2000);
}

double measureFrequency() {
  freqsum = 0;
  j = 0;
  ClearPeaks();

  while (j < 5) {
    for (int i = 0; i < SAMPLES; i++) {
      microSeconds = micros();
      vReal[i] = analogRead(3);
      vImag[i] = 0;
      while (micros() < (microSeconds + samplingPeriod)) {}
    }

    FFT.Windowing(vReal, SAMPLES, FFT_WIN_TYP_HAMMING, FFT_FORWARD);
    FFT.Compute(vReal, vImag, SAMPLES, FFT_FORWARD);
    FFT.ComplexToMagnitude(vReal, vImag, SAMPLES);

    double peak = FFT.MajorPeak(vReal, SAMPLES, SAMPLING_FREQUENCY);

    if ((currentString == 1 || currentString == 2) && peak > 120) {
      if (peak < 230) {
        peak /= 2.0;
      } else {
        peak /= 3.0;
      }
    }
    if (currentString == 5 && peak > 490 && peak < 540) {
      peak /= 2.0;
    }

    if (j > 0 && abs(peak - lastFreq) > tolerance) {
      peak = lastFreq;
    } else {
      lastFreq = peak;
    }

    peaks[j] = peak;
    freqsum += peak;
    j++;
  }

  freqavg = freqsum / j;
  freqavg = GetAvg(freqavg, peaks);

  return freqavg;
}

void moveStepperWithStopCheck(int steps) {
  if (steps == 0) return;
  if (steps > 0) digitalWrite(dirPin, HIGH);
  else {
    digitalWrite(dirPin, LOW);
    steps = -steps;
  }

  for (int i = 0; i < steps; i++) {
    if (digitalRead(autoTuneButton) == LOW) return;
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(stepDelay);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(stepDelay);
  }
}

void triggerFFT() {
  fftTrigger = true;
}

void checkButtons() {
  unsigned long now = millis();

  if (digitalRead(upButton) == LOW && now - lastButtonPress > debounceDelay) {
    currentString++;
    if (currentString > 6) currentString = 1;
    displayIdleScreen(0.0);
    lastButtonPress = now;
  }
  if (digitalRead(downButton) == LOW && now - lastButtonPress > debounceDelay) {
    currentString--;
    if (currentString < 1) currentString = 6;
    displayIdleScreen(0.0);
    lastButtonPress = now;
  }
}

void displayIdleScreen(double freq) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(stringNames[currentString - 1]);
  lcd.print(" ");
  lcd.print(targetFreqs[currentString - 1], 1);
  lcd.print(" | ");
  lcd.print(freq, 1);
  lcd.setCursor(0, 1);
  lcd.print("START|AUTO      ");
}

void displayTuningStatus(double measuredFreq, const char* status) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(stringNames[currentString - 1]);
  lcd.print(" ");
  lcd.print(targetFreqs[currentString - 1], 1);
  lcd.print(" | ");
  lcd.print(measuredFreq, 1);
  lcd.setCursor(0, 1);
  lcd.print(status);
  lcd.print("        ");  // Clear rest of line
}

float log2(float x) {
  return log(x) / log(2);
}

void ClearPeaks() {
  for (int i = 0; i < 5; i++) {
    peaks[i] = 0;
  }
}

double GetAvg(double avg, double peaks1[]) {
  double sum = 0;
  int count = 0;
  for (int i = 0; i < 5; i++) {
    if (abs(peaks1[i] - avg) <= 10) {
      sum += peaks1[i];
      count++;
    }
  }
  return (count > 3) ? (sum / count) : 0;
}