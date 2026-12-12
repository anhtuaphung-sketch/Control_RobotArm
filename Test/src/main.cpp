
#include <Arduino.h>

#include "config.h"
#include "motor.h"

// ==================================================
// ESP32 + TB6600 + NEMA17 (x6)
// Chuc nang:
// M<1-6> T = chon chieu THUAN cho dong co do
// M<1-6> N = chon chieu NGUOC cho dong co do
// M<1-6> <so vong> = quay dong co do (vd: M3 2, M5 1.5)
// L = LOCK (khoa ca 6 dong co, ENA chung)
// U = UNLOCK (mo khoa ca 6 dong co, ENA chung)
// Lenh khong co M (T, N, 2, ...) mac dinh ap dung cho M1
//
// Cac file:
// config.h  - chan va thong so rieng cua tung dong co
// motor.*   - dieu khien 6 dong co
// ==================================================

// ==================================================
// SETUP
// ==================================================
void setup()
{
    Serial.begin(115200);

    initMotors();

    Serial.println();
    Serial.println("===================================");
    Serial.println(" ESP32 + TB6600 + NEMA17 (x6)");
    Serial.println("===================================");

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        Serial.printf("M%d: microstep 1/%d, %ld xung / vong\n",
                      i + 1, MOTORS[i].microstep, MOTORS[i].pulsesPerRev());
    }

    Serial.println();
    Serial.println("LENH DIEU KHIEN:");
    Serial.println("M1..M6 T: Chon chieu THUAN cho dong co do (vd: M3 T)");
    Serial.println("M1..M6 N: Chon chieu NGUOC cho dong co do (vd: M3 N)");
    Serial.println("M1..M6 <so vong>: Quay dong co do (vd: M3 2, M3 1.5)");
    Serial.println("L: LOCK - Khoa ca 6 dong co (ENA chung)");
    Serial.println("U: UNLOCK - Mo khoa ca 6 dong co (ENA chung)");
    Serial.println("T / N / <so vong> khong co M: ap dung cho M1");
    Serial.println("===================================");
}

// ==================================================
// LOOP
// ==================================================
void loop()
{
    if (Serial.available() > 0)
    {
        String input = Serial.readStringUntil('\n');
        input.trim();

        input.toUpperCase();

        // LENH CHO TUNG DONG CO: M<1-6> <lenh>
        if (input.startsWith("M"))
        {
            int sp = input.indexOf(' ');
            int motorNo = (sp > 0) ? input.substring(1, sp).toInt() : 0;
            String cmd = (sp > 0) ? input.substring(sp + 1) : String("");
            cmd.trim();

            if (motorNo >= 1 && motorNo <= NUM_MOTORS && cmd.length() > 0)
            {
                handleMotorCommand(motorNo - 1, cmd);
            }
            else
            {
                Serial.println("Lenh khong hop le! Dung M1..M6 <lenh>");
            }
        }

        // LENH KHONG CO M: ap dung cho M1 (L/U la chung cho ca 6)
        else
        {
            handleMotorCommand(0, input);
        }

        Serial.println();
        Serial.println("Nhap lenh tiep theo:");
    }
}
