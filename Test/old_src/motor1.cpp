#include "motor1.h"
#include "config.h"

// Trang thai dong co 1
bool motorLocked = true;

// Chieu quay do nguoi dung chon (true = THUAN, false = NGUOC)
bool dirForward = true;

// ==================================================
// KHOI TAO DONG CO 1
// ==================================================
void initMotor1()
{
    pinMode(PUL_PIN, OUTPUT);
    pinMode(DIR_PIN, OUTPUT);
    pinMode(ENA_PIN, OUTPUT);

    digitalWrite(PUL_PIN, LOW);
    digitalWrite(DIR_PIN, LOW);

    // Mac dinh khoa dong co
    lockMotor();
}

// ==================================================
// CHON CHIEU QUAY
// ==================================================
void setDirection(bool forward)
{
    dirForward = forward;

    Serial.print(">>> CHIEU QUAY: ");
    Serial.println(dirForward ? "THUAN" : "NGUOC");
}

// ==================================================
// KHOA DONG CO
// ==================================================
void lockMotor()
{
    digitalWrite(ENA_PIN, LOW);
    motorLocked = true;

    Serial.println(">>> MOTOR LOCKED");
    Serial.println("Dong co dang giu vi tri.");
}

// ==================================================
// MO KHOA DONG CO
// ==================================================
void unlockMotor()
{
    digitalWrite(ENA_PIN, HIGH);
    motorLocked = false;

    Serial.println(">>> MOTOR UNLOCKED");
    Serial.println("Dong co co the quay tu do.");
}

// ==================================================
// PHAT XUNG
// ==================================================
static void motorStep(long numberOfPulses)
{
    for (long i = 0; i < numberOfPulses; i++)
    {
        digitalWrite(PUL_PIN, HIGH);
        delayMicroseconds(STEP_DELAY_US);

        digitalWrite(PUL_PIN, LOW);
        delayMicroseconds(STEP_DELAY_US);
    }
}

// ==================================================
// QUAY DONG CO
// ==================================================
void rotateMotor(float revolutions)
{
    if (!motorLocked)
    {
        Serial.println("Hay khoa driver truoc khi quay!");
        return;
    }

    // Chieu quay lay tu lenh T/N nguoi dung da nhap
    bool forward = dirForward;
    long totalPulses = (long)(revolutions * PULSES_PER_REV);

    Serial.println();
    Serial.println("========== THONG TIN QUAY ==========");

    Serial.print("So vong yeu cau: ");
    Serial.println(revolutions, 3);

    Serial.print("Chieu quay: ");
    Serial.println(forward ? "THUAN" : "NGUOC");

    Serial.print("Tong so xung: ");
    Serial.println(totalPulses);

    // Kich hoat driver
    digitalWrite(ENA_PIN, LOW);

    // Chieu quay (doi HIGH/LOW o DIR_FORWARD_LEVEL neu dong co quay sai chieu)
    digitalWrite(DIR_PIN, forward ? DIR_FORWARD_LEVEL : !DIR_FORWARD_LEVEL);
    delayMicroseconds(10); // TB6600 can DIR on dinh truoc xung dau tien

    Serial.println("Dong co dang quay...");

    motorStep(totalPulses);

    // Giu dong co sau khi quay xong
    lockMotor();

    Serial.println("Dong co da quay xong!");
    Serial.println("===================================");
}
