#include "motor2.h"
#include "config.h"

// Trang thai dong co 2
static bool motor2Locked = true;
static bool dir2Forward = true;

// ==================================================
// KHOI TAO DONG CO 2
// ==================================================
void initMotor2()
{
    pinMode(PUL2_PIN, OUTPUT);
    pinMode(DIR2_PIN, OUTPUT);
    pinMode(ENA2_PIN, OUTPUT);

    digitalWrite(PUL2_PIN, LOW);
    digitalWrite(DIR2_PIN, LOW);

    // Mac dinh khoa dong co
    lockMotor2();
}

// ==================================================
// CHON CHIEU QUAY
// ==================================================
void setDirection2(bool forward)
{
    dir2Forward = forward;

    Serial.print("[M2] >>> CHIEU QUAY: ");
    Serial.println(dir2Forward ? "THUAN" : "NGUOC");
}

// ==================================================
// KHOA / MO KHOA
// ==================================================
void lockMotor2()
{
    digitalWrite(ENA2_PIN, LOW);
    motor2Locked = true;

    Serial.println("[M2] >>> MOTOR LOCKED");
}

void unlockMotor2()
{
    digitalWrite(ENA2_PIN, HIGH);
    motor2Locked = false;

    Serial.println("[M2] >>> MOTOR UNLOCKED");
}

// ==================================================
// PHAT XUNG
// ==================================================
static void motorStep2(long numberOfPulses)
{
    for (long i = 0; i < numberOfPulses; i++)
    {
        digitalWrite(PUL2_PIN, HIGH);
        delayMicroseconds(STEP_DELAY_US);

        digitalWrite(PUL2_PIN, LOW);
        delayMicroseconds(STEP_DELAY_US);
    }
}

// ==================================================
// QUAY DONG CO 2
// ==================================================
void rotateMotor2(float revolutions)
{
    if (!motor2Locked)
    {
        Serial.println("[M2] Hay khoa driver truoc khi quay!");
        return;
    }

    bool forward = dir2Forward;
    long totalPulses = (long)(revolutions * PULSES_PER_REV);

    Serial.println();
    Serial.print("[M2] So vong yeu cau: ");
    Serial.println(revolutions, 3);
    Serial.print("[M2] Chieu quay: ");
    Serial.println(forward ? "THUAN" : "NGUOC");
    Serial.print("[M2] Tong so xung: ");
    Serial.println(totalPulses);

    digitalWrite(ENA2_PIN, LOW);
    digitalWrite(DIR2_PIN, forward ? DIR_FORWARD_LEVEL : !DIR_FORWARD_LEVEL);
    delayMicroseconds(10);

    Serial.println("[M2] Dong co 2 dang quay...");

    motorStep2(totalPulses);

    lockMotor2();

    Serial.println("[M2] Dong co 2 da quay xong!");
}

// ==================================================
// XU LY LENH DONG CO 2
// ==================================================
void handleMotor2Command(String cmd)
{
    if (cmd == "L")
    {
        lockMotor2();
    }
    else if (cmd == "U")
    {
        unlockMotor2();
    }
    else if (cmd == "T")
    {
        setDirection2(true);
    }
    else if (cmd == "N")
    {
        setDirection2(false);
    }
    else
    {
        float revolutions = cmd.toFloat();

        if (revolutions > 0 && revolutions <= 10000)
        {
            rotateMotor2(revolutions);
        }
        else
        {
            Serial.println("[M2] Lenh khong hop le!");
        }
    }
}
