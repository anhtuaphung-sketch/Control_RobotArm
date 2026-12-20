#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ==================================================
// CAU HINH: chan, hop so va gioi han cua 6 khop
// Chan theo so do: So do chan esp32.jpg (ESP32-DEVKITC-32U)
// ==================================================

#define NUM_MOTORS 6

// Cam bien Hall (KY-003) cho ve HOME: khop 1..5 (khop 6 khong co cam bien).
// Khop 1..3 dung GPIO strapping (15, 2, 0) theo quyet dinh cua nguoi dung:
// khong duoc giu nam cham gan cam bien luc bat nguon / reset.
// DO cua KY-003 keo xuong LOW khi co nam cham (gia dinh, can kiem tra module).
#define HALL_COUNT 5
static const int HALL_PIN[HALL_COUNT] = {15, 2, 0, 5, 23};
// Muc DO khi thay nam cham (gia dinh: KY-003 keo LOW khi co nam cham, can kiem tra module)
#define HALL_ACTIVE_LEVEL LOW

// Ve HOME (lenh HOME): khop 1..5 tuan tu. Moi khop:
// 1) dang trong vung tu thi quay nguoc HOME_DIR ra khoi vung
// 2) quay theo HOME_DIR den khi vao vung tu (enter)
// 3) quay tiep cung chieu den khi ra khoi vung (exit)
// 4) tam = (enter + exit) / 2
// 5) quay nguoc ve tam, dat bo dem buoc = 0 (goc khop = 0)
// 6) moi buoc co so xung toi da (timeout) de khong ket khi cam bien hong / thieu nam cham
#define HOME_FAST_HALF_US 1000     // nua chu ky xung luc tim vung tu (us)
#define HOME_SLOW_HALF_US 3000     // nua chu ky xung khi di trong vung tu va ve tam (us)
#define HOME_ZONE_MAX_DEG 30.0     // be rong vung tu toi da (do): timeout cho buoc 1 va 3
// Timeout buoc 2 = toan bo hanh trinh khop (qMax - qMin). Khong dung qMin/qMax de chan vi
// truoc khi HOME vi tri trong phan mem chua dang tin.
// Chieu tim cam bien cua tung khop (+1 hoac -1). GIA DINH, can chinh theo co khi.
static const int HOME_DIR[HALL_COUNT] = {+1, +1, +1, -1, -1};

// Chan ENA dung chung cho ca 6 driver
// LOW = ENA kich hoat (dong co giu luc = LOCK), HIGH = tha tu do (UNLOCK)
#define ENA_PIN 22

// Nua chu ky xung STEP (us): nho hon = quay nhanh hon
// Ca 6 khop di chuyen dong thoi, moi vong lap = 2 * STEP_HALF_PERIOD_US
#define STEP_HALF_PERIOD_US 250

// Profile S-curve cho lenh J / JV / M / IK / PP (tinh theo xung cua khop chay dai nhat).
// MOVE_ACCEL_PPS2: gia toc dinh (xung/s^2). 0 = khong ramp.
// MOVE_JERK_PPS3: jerk (xung/s^3). Gia toc tang tu 0 len dinh trong MOVE_ACCEL_PPS2 / MOVE_JERK_PPS3 giay
// (8000 -> 0,25 s). Khi gia toc nho hon (JV, gioi han rieng cua khop) jerk giam theo cung ti le,
// nen thoi gian nay khong doi. 0 = khong gioi han jerk (hinh thang nhu cu).
// Che do tay cam (JG) va HOME cung dung hai gia tri nay. TR khong ramp: giao dien da lam muot quy dao.
#define MOVE_ACCEL_PPS2 2000.0f
#define MOVE_JERK_PPS3 8000.0f

// Toc do cong COM. Giao dien tu do 921600 roi 115200, nen doi o day khong phai sua HTML.
// Neu duong truyen loi (cap dai / kem): dat lai 115200, va doi monitor_speed trong platformio.ini theo.
#define SERIAL_BAUD 921600

// Bo dem nhan serial (byte) va so dong TP giao dien duoc gui truoc ma chua can tra loi (bao qua lenh INFO).
// 1 dong TP dai toi da khoang 65 byte, nen TP_WINDOW * 65 phai nho hon nhieu so voi SERIAL_RX_BYTES.
#define SERIAL_RX_BYTES 2048
#define TP_WINDOW 16

// Cau hinh rieng cua mot khop
struct JointConfig
{
    int pulPin;            // Chan xung (PUL)
    int dirPin;            // Chan chieu (DIR)
    int motorSteps;        // So buoc / vong cua dong co (1.8 do = 200)
    int microstep;         // Phai khop voi DIP switch tren TB6600 (4)
    double gearRatio;      // Ti so hop so: 8 = dong co quay 8 vong thi khop quay 1 vong
    int dirPositiveLevel;  // Muc DIR khi khop quay theo chieu DUONG (doi HIGH <-> LOW neu quay nguoc)
    double qMin;           // Gioi han goc khop nho nhat (do)
    double qMax;           // Gioi han goc khop lon nhat (do)
    double vMaxDps;        // Toc do toi da rieng cua khop (do/s, so nguyen). 0 = chi theo STEP_HALF_PERIOD_US
    double aMaxDps2;       // Gia toc toi da rieng cua khop (do/s^2, so nguyen). 0 = chi theo MOVE_ACCEL_PPS2

    // So xung dong co de khop quay 1 do
    double pulsesPerDeg() const { return motorSteps * microstep * gearRatio / 360.0; }
};

// Thu tu: khop 1..6. Gioi han goc theo q (goc dieu khien, khong phai theta DH).
// PUL, DIR, buoc/vong, microstep, hop so, muc DIR duong, qMin, qMax, vMax rieng, aMax rieng
// Khop 3 mang can tay + co tay (momen trong luc lon nhat khi nam ngang): gioi han 25 do/s va 25 do/s^2,
// bang mot nua muc chung (2000 xung/s, 2000 xung/s^2 = 50 do/s, 50 do/s^2 o khop 3).
// Giao dien doc cac gioi han nay qua lenh INFO.
static const JointConfig JOINTS[NUM_MOTORS] = {
    {25, 26, 200, 4, 8.0,    LOW, -170.0,  170.0,  0.0,  0.0}, // Khop 1
    {27, 14, 200, 4, 42.0,   HIGH,  -90.0,   60.0,  0.0,  0.0}, // Khop 2
    {32, 33, 200, 8, 9.0,   LOW,  -80.0,  225.0, 25.0, 25.0}, // Khop 3
    { 4, 16, 200, 4, 8.0,    LOW, -180.0,  180.0,  0.0,  0.0}, // Khop 4
    {17, 18, 200, 4, 5.78,   HIGH, -135.0,  135.0,  0.0,  0.0}, // Khop 5
    {19, 21, 200, 4, 1.0,    HIGH, -360.0,  360.0,  0.0,  0.0}, // Khop 6
};

#endif
