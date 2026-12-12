#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

// ==================================================
// DIEU KHIEN 6 DONG CO (chan trong config.h)
// Dong co dung index 0..NUM_MOTORS-1 (tuong ung M1..M6)
// ENA dung chung cho ca 6 driver: khoa / mo khoa tac dong het
// ==================================================

// Khoi tao chan cua tat ca dong co, khoa driver
void initMotors();

// Chon chieu quay cho dong co idx (true = THUAN, false = NGUOC)
void setDirection(int idx, bool forward);

// Khoa / mo khoa (ENA chung cho ca 6 dong co)
void lockMotors();
void unlockMotors();

// Quay dong co idx theo so vong, theo chieu da chon
void rotateMotor(int idx, float revolutions);

// Xu ly lenh cho dong co idx: T / N / L / U / <so vong>
// (cmd da trim, viet hoa)
void handleMotorCommand(int idx, const String &cmd);

#endif
