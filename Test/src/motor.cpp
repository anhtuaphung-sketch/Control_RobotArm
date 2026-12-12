#include "motor.h"
#include "config.h"

// Trang thai chung: ENA dung chung nen khoa / mo khoa la chung cho ca 6 dong co
static bool motorsLocked = true;

// Chieu quay tung dong co (true = THUAN, false = NGUOC)
static bool dirForward[NUM_MOTORS];

// ==================================================
// KHOI TAO
// ==================================================
void initMotors()
{
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        pinMode(MOTORS[i].pulPin, OUTPUT);
        pinMode(MOTORS[i].dirPin, OUTPUT);

        digitalWrite(MOTORS[i].pulPin, LOW);
        digitalWrite(MOTORS[i].dirPin, LOW);

        dirForward[i] = true;
    }

    pinMode(ENA_PIN, OUTPUT);

    // Mac dinh khoa dong co
    lockMotors();
}

// ==================================================
// CHON CHIEU QUAY
// ==================================================
void setDirection(int idx, bool forward)
{
    dirForward[idx] = forward;

    Serial.printf("[M%d] >>> CHIEU QUAY: %s\n", idx + 1, forward ? "THUAN" : "NGUOC");
}

// ==================================================
// KHOA / MO KHOA (ENA chung)
// ==================================================
void lockMotors()
{
    digitalWrite(ENA_PIN, LOW);
    motorsLocked = true;

    Serial.println(">>> LOCK: ca 6 dong co (ENA chung)");
}

void unlockMotors()
{
    digitalWrite(ENA_PIN, HIGH);
    motorsLocked = false;

    Serial.println(">>> UNLOCK: ca 6 dong co (ENA chung)");
}

// ==================================================
// PHAT XUNG
// ==================================================
static void motorStep(int idx, long numberOfPulses)
{
    const MotorConfig &cfg = MOTORS[idx];

    for (long i = 0; i < numberOfPulses; i++)
    {
        digitalWrite(cfg.pulPin, HIGH);
        delayMicroseconds(cfg.stepDelayUs);

        digitalWrite(cfg.pulPin, LOW);
        delayMicroseconds(cfg.stepDelayUs);
    }
}

// ==================================================
// QUAY DONG CO
// ==================================================
void rotateMotor(int idx, float revolutions)
{
    if (!motorsLocked)
    {
        Serial.println("Hay khoa driver truoc khi quay!");
        return;
    }

    const MotorConfig &cfg = MOTORS[idx];
    bool forward = dirForward[idx];
    long totalPulses = (long)(revolutions * cfg.pulsesPerRev());

    Serial.println();
    Serial.printf("[M%d] So vong yeu cau: %.3f\n", idx + 1, revolutions);
    Serial.printf("[M%d] Chieu quay: %s\n", idx + 1, forward ? "THUAN" : "NGUOC");
    Serial.printf("[M%d] Tong so xung: %ld\n", idx + 1, totalPulses);

    // Kich hoat driver
    digitalWrite(ENA_PIN, LOW);

    // Chieu quay (doi dirForwardLevel trong config.h neu dong co quay sai chieu)
    digitalWrite(cfg.dirPin, forward ? cfg.dirForwardLevel : !cfg.dirForwardLevel);
    delayMicroseconds(10); // TB6600 can DIR on dinh truoc xung dau tien

    Serial.printf("[M%d] Dong co dang quay...\n", idx + 1);

    motorStep(idx, totalPulses);

    // Giu dong co sau khi quay xong
    lockMotors();

    Serial.printf("[M%d] Dong co da quay xong!\n", idx + 1);
}

// ==================================================
// XU LY LENH CHO DONG CO idx
// ==================================================
void handleMotorCommand(int idx, const String &cmd)
{
    if (cmd == "L")
    {
        lockMotors();
    }
    else if (cmd == "U")
    {
        unlockMotors();
    }
    else if (cmd == "T")
    {
        setDirection(idx, true);
    }
    else if (cmd == "N")
    {
        setDirection(idx, false);
    }
    else
    {
        float revolutions = cmd.toFloat();

        if (revolutions > 0 && revolutions <= 10000)
        {
            rotateMotor(idx, revolutions);
        }
        else
        {
            Serial.println("Lenh khong hop le!");
        }
    }
}
