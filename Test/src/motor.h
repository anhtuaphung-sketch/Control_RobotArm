#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>
#include "config.h"

// ==================================================
// DIEU KHIEN 6 KHOP (chan, hop so trong config.h)
// Khop dung index 0..NUM_MOTORS-1 (tuong ung khop 1..6)
// Vi tri luu theo so xung (long) de khong bi troi goc
// ENA dung chung cho ca 6 driver: khoa / mo khoa tac dong het
// ==================================================

// Khoi tao chan, khoa driver, dat vi tri hien tai = 0
void initMotors();

// Khoa / mo khoa (ENA chung)
void lockMotors();
void unlockMotors();
bool isLocked();

// Dat vi tri hien tai lam goc 0 (khong quay)
void setZeroPose();

// Goc hien tai cua 6 khop (do)
void getJointAnglesDeg(double qDeg[NUM_MOTORS]);

// Quay 6 khop den goc qDeg (do), ca 6 khop cung ket thuc cung luc
// Goc da duoc kiem tra gioi han truoc khi goi
// Tra ve false neu driver dang mo khoa
bool moveToJointAnglesDeg(const double qDeg[NUM_MOTORS]);

// Nhu tren nhung tu chon toc do dinh (xung/s) va tang / giam toc (xung/s^2) cua khop chay dai nhat.
// Gia tri vuot toc do / gia toc toi da trong config.h (hoac <= 0) thi lay muc toi da do.
bool moveToJointAnglesDeg(const double qDeg[NUM_MOTORS], float vMaxPps, float accPps2, float decPps2);

// Lan quay gan nhat co bi dung bang lenh S giua chung khong
bool lastMoveAborted();

// Chay quy dao lien tuc: qDeg[k] = goc diem k (do), dtMs[k] = thoi gian doan tu diem k-1 toi k (ms).
// Khong dung giua cac diem. Tra ve true neu chay het; false neu bi dung bang lenh S
// hoac chua khoa driver. donePts = so diem da toi.
bool runTrajectoryDeg(double qDeg[][NUM_MOTORS], const double dtMs[], int n, int &donePts);

// Che do tay cam (lenh JG): chay theo van toc. Nhan dong "V v1 .. v6" (deg/s, co dau) lien tuc,
// S hoac X de thoat. Neu khong co V moi trong 300 ms thi dung het khop (van o che do nay).
// Tra ve false neu driver dang mo khoa. Goc khop duoc cap nhat theo tung xung.
bool runJogMode();

// Ve HOME: khop 1..HALL_COUNT (khop 6 khong co cam bien) tuan tu: tim mep vao / ra cua vung tu,
// ve tam vung, dat goc = 0 (6 buoc trong config.h). Tra ve true neu tat ca tim duoc.
// Khi that bai hoac bi S: in "Huy lenh HOME: ...", khoa driver, tra ve false (lastMoveAborted() = true neu bi S).
// homeDir[i] = chieu tim cam bien cua khop i (+1 / -1), mac dinh HOME_DIR trong config.h.
bool homeAllJoints(const int homeDir[HALL_COUNT]);

#endif
