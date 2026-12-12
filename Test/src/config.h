#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ==================================================
// CAU HINH: chan va thong so cua 6 dong co
// Chan theo so do: Sơ đồ chân esp32.jpg (ESP32-DEVKITC-32U)
// ==================================================

#define NUM_MOTORS 6

// Chan ENA dung chung cho ca 6 driver
#define ENA_PIN 22

// Cau hinh rieng cua mot dong co
struct MotorConfig
{
    int pulPin;          // Chan xung (PUL)
    int dirPin;          // Chan chieu (DIR)
    int motorSteps;      // So buoc / vong cua dong co (1.8 do = 200)
    int microstep;       // Phai khop voi DIP switch tren driver cua dong co do
    int stepDelayUs;     // Nua chu ky xung (us): nho hon = quay nhanh hon
    int dirForwardLevel; // Muc DIR ung voi chieu THUAN (doi HIGH <-> LOW de dao chieu)

    // So xung de quay 1 vong
    long pulsesPerRev() const { return (long)motorSteps * microstep; }
};

// Luu y: toc do (vong/phut) = 30000000 / (stepDelayUs * motorSteps * microstep)
// => tang microstep gap doi thi dong co quay cham di mot nua,
//    muon giu nguyen toc do thi giam stepDelayUs di mot nua.
static const MotorConfig MOTORS[NUM_MOTORS] = {
    // PUL, DIR, buoc/vong, microstep, delay(us), muc THUAN
    {25, 26, 200, 4, 500, HIGH}, // M1
    {27, 14, 200, 4, 500, HIGH}, // M2
    {32, 33, 200, 4, 500, HIGH}, // M3
    {4, 16, 200, 4, 500, HIGH},  // M4
    {17, 18, 200, 4, 500, HIGH}, // M5
    {19, 21, 200, 4, 500, HIGH}, // M6
};

#endif
