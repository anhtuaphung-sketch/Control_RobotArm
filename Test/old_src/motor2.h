#ifndef MOTOR2_H
#define MOTOR2_H

#include <Arduino.h>

// ==================================================
// DONG CO 2 (PUL2_PIN, DIR2_PIN, ENA2_PIN trong config.h)
// Lenh qua Serial: M2 T / M2 N / M2 L / M2 U / M2 <so vong>
// ==================================================

// Cau hinh chan va khoa dong co mac dinh
void initMotor2();

// Chon chieu quay
void setDirection2(bool forward);

// Khoa / mo khoa dong co
void lockMotor2();
void unlockMotor2();

// Quay dong co theo so vong, theo chieu da chon
void rotateMotor2(float revolutions);

// Xu ly lenh dong co 2 (cmd da trim, viet hoa, khong co tien to "M2 ")
void handleMotor2Command(String cmd);

#endif
