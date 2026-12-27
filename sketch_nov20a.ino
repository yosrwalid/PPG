#include <Wire.h>
#include "MAX30105.h"

MAX30105 particleSensor;

float ppgWave = 0;
float filteredBPM = 0;
float spo2 = 0;
int rpm = 0;

float dcFilterIR = 0;
float dcFilterRed = 0;
float respFast = 0;
float respSlow = 0;
float irAC = 0, redAC = 0;

float peakThreshold = 120.0;
unsigned long lastBeat = 0;
float beatHistory[4] = {800, 800, 800, 800};
byte beatIdx = 0;
byte validBeats = 0;

bool isBreathPhase = false;
unsigned long lastBreathTime = 0;
float breathIntervals[2] = {4000, 4000};
byte breathIndex = 0;
byte breathCount = 0;

unsigned long fingerTouchTime = 0;
unsigned long lastPrintTime = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    while (1);
  }

  particleSensor.setup(0x1F, 4, 2, 100, 411, 4096);
}

void loop() {
  particleSensor.check();

  while (particleSensor.available()) {
    uint32_t rawIR = particleSensor.getIR();
    uint32_t rawRed = particleSensor.getRed();
    particleSensor.nextSample();

    if (rawIR > 50000) {
      if (fingerTouchTime == 0) fingerTouchTime = millis();
      
      if (millis() - fingerTouchTime < 1200) {
        dcFilterIR = rawIR;
        dcFilterRed = rawRed;
        respFast = rawIR;
        respSlow = rawIR;
        lastBreathTime = millis();
        continue;
      }

      // 1. إشارة PPG الصافية
      dcFilterIR = (dcFilterIR * 0.90) + (rawIR * 0.10);
      float rawPPG = dcFilterIR - rawIR; 
      ppgWave = (ppgWave * 0.5) + (rawPPG * 0.5);

      // 2. حساب BPM
      if (ppgWave > peakThreshold) peakThreshold = ppgWave * 0.65;
      peakThreshold *= 0.985;
      if (peakThreshold < 60) peakThreshold = 60;

      static bool beatDetected = false;
      if (ppgWave > peakThreshold && !beatDetected) {
        beatDetected = true;
        unsigned long delta = millis() - lastBeat;
        if (delta > 350 && delta < 1400) {
          float instantBPM = 60000.0 / delta;
          if (filteredBPM == 0) filteredBPM = instantBPM;
          else if (abs(instantBPM - filteredBPM) < 25) {
            filteredBPM = (filteredBPM * 0.75) + (instantBPM * 0.25);
          }
          beatHistory[beatIdx] = delta;
          beatIdx = (beatIdx + 1) % 4;
          if (validBeats < 4) validBeats++;
        }
        lastBeat = millis();
      } else if (ppgWave < 0) {
        beatDetected = false;
      }

      // 3. حساب التنفس RPM (دمج تباين النبض RSA + خط الأساس RIIV للراحة وبعد الجري)
      respFast = (respFast * 0.985) + (rawIR * 0.015);
      respSlow = (respSlow * 0.996) + (rawIR * 0.004);
      float riivWave = respFast - respSlow;

      float rsaWave = 0;
      if (validBeats == 4) {
        float avgDelta = (beatHistory[0] + beatHistory[1] + beatHistory[2] + beatHistory[3]) / 4.0;
        rsaWave = avgDelta - (millis() - lastBeat);
      }

      bool breathTriggerHigh = (riivWave > 0.2) || (rsaWave > 5.0 && filteredBPM < 95);
      bool breathTriggerLow  = (riivWave < -0.2) && (rsaWave <= 0);

      if (breathTriggerHigh && !isBreathPhase) {
        isBreathPhase = true;
        unsigned long bDuration = millis() - lastBreathTime;
        if (bDuration > 1300 && bDuration < 10000) {
          breathIntervals[breathIndex] = bDuration;
          breathIndex = (breathIndex + 1) % 2;
          breathCount++;
          if (breathCount == 1) {
            rpm = (int)(60000.0 / bDuration);
          } else {
            float avgBreath = (breathIntervals[0] + breathIntervals[1]) / 2.0;
            rpm = (int)(60000.0 / avgBreath);
          }
          lastBreathTime = millis();
        } else if (bDuration >= 10000) {
          lastBreathTime = millis();
          breathCount = 0;
        }
      } else if (breathTriggerLow) {
        isBreathPhase = false;
      }

      // تصفير الـ RPM عند كتم النفس لمدة 10 ثواني
      if (millis() - lastBreathTime > 10000 && lastBreathTime != 0) {
        rpm = 0;
        breathCount = 0;
      }

      // 4. حساب SpO2
      dcFilterRed = (dcFilterRed * 0.90) + (rawRed * 0.10);
      float redPPG = dcFilterRed - rawRed;
      irAC = (irAC * 0.95) + (abs(ppgWave) * 0.05);
      redAC = (redAC * 0.95) + (abs(redPPG) * 0.05);

      if (irAC > 10) {
        float R = (redAC / dcFilterRed) / (irAC / dcFilterIR);
        float calcSpo2 = 104.0 - (17.0 * R);
        if (calcSpo2 > 99.5) calcSpo2 = 99.0;
        if (calcSpo2 < 85.0) calcSpo2 = 95.0;
        if (spo2 == 0) spo2 = calcSpo2;
        else spo2 = (spo2 * 0.95) + (calcSpo2 * 0.05);
      }

    } else {
      fingerTouchTime = 0;
      ppgWave = 0;
      filteredBPM = 0;
      spo2 = 0;
      rpm = 0;
      validBeats = 0;
      breathCount = 0;
      lastBreathTime = 0;
      dcFilterIR = 0;
      dcFilterRed = 0;
      respFast = 0;
      respSlow = 0;
    }
  }

  if (millis() - lastPrintTime > 40) {
    lastPrintTime = millis();
    Serial.print("PPG:");
    Serial.print(ppgWave / 8.0);
    Serial.print(",");
    Serial.print("BPM:");
    Serial.print((int)filteredBPM);
    Serial.print(",");
    Serial.print("SpO2:");
    Serial.print((int)spo2);
    Serial.print(",");
    Serial.print("RPM:");
    Serial.println(rpm);
  }
}