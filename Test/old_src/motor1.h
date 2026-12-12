#ifndef MOTOR1_H
#define MOTOR1_H

#include <Arduino.h>

// ==================================================
// DONG CO 1 (PUL_PIN, DIR_PIN, ENA_PIN trong config.h)
// ==================================================

// Trang thai dong co 1
extern bool motorLocked;

// Chieu quay do nguoi dung chon (true = THUAN, false = NGUOC)
extern bool dirForward;

// Cau hinh chan va khoa dong co mac dinh
void initMotor1();

// Chon chieu quay
void setDirection(bool forward);

// Khoa / mo khoa dong co
void lockMotor();
void unlockMotor();

// Quay dong co theo so vong, theo chieu da chon
void rotateMotor(float revolutions);

#endif
