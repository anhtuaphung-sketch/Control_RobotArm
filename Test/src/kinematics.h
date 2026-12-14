#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <Arduino.h>
#include "config.h"

// ==================================================
// DONG HOC (DH modified, theo DH.pdf, kich thuoc do thuc te)
// Dong hoc thuan: nhan 6 ma tran DH (khong dung cong thuc rut gon cua PDF)
// Dong hoc nghich: cong thuc dong (closed form), tach co tay (wrist center)
// ==================================================
static const double DH_L0 = 163.07; // Chieu cao de -> truc khop 1 (theo z0)
static const double DH_L1 = 305.58; // Canh tay tren: khop 2 -> khop 3 (theo x2)
static const double DH_L2 = 249.32; // Canh tay duoi: khop 3 -> khop 5 (theo z3)
static const double DH_D0 = 14.0;   // Lech ngang tai khop 3 (theo z2)
static const double DH_L3 = 74.7;   // Khop 6 -> dau cong tac (theo z6)

// Ham FK: qDeg[6] = goc khop (do) -> pos[3] = (X, Y, Z) mm cua dau cong tac
// R[3][3] = ma tran xoay cua khung 6 trong he goc de (cot 3 = truc z6 = huong tiep can)
void forwardKinematics(const double qDeg[NUM_MOTORS], double pos[3], double R[3][3]);

// Ket qua IK
enum IkResult
{
    IK_OK,
    IK_BAD_APPROACH,  // vector tiep can bang 0
    IK_OUT_OF_RADIUS, // diem nam trong vung khong voi toi (Wx^2 + Wy^2 < D0^2)
    IK_OUT_OF_REACH,  // diem nam ngoai tam voi cua tay
    IK_NO_LIMIT_SOL,  // co nghiem nhung deu vuot gioi han khop
    IK_CHECK_FAILED   // kiem tra lai bang FK thay sai so lon
};

// Ham IK: pos[3] = vi tri dau cong tac (mm), approach[3] = huong truc z6 (khong can chuan hoa)
// qCurDeg = goc hien tai (de chon nghiem gan nhat, va lay goc xoay quanh truc tiep can)
// qOutDeg = goc khop dich (do), chi ghi khi tra ve IK_OK
// Goc xoay quanh truc tiep can lay tu tu the hien tai, nen khong can nhap them huong xoay
IkResult inverseKinematics(const double pos[3], const double approach[3],
                           const double qCurDeg[NUM_MOTORS], double qOutDeg[NUM_MOTORS]);

#endif
