#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ==================================================
// CAU HINH: chan, hop so va gioi han cua 6 khop
// Chan theo so do: So do chan esp32.jpg (ESP32-DEVKITC-32U)
// ==================================================

#define NUM_MOTORS 6

// Chan ENA dung chung cho ca 6 driver
// LOW = ENA kich hoat (dong co giu luc = LOCK), HIGH = tha tu do (UNLOCK)
#define ENA_PIN 22

// Nua chu ky xung STEP (us): nho hon = quay nhanh hon
// Ca 6 khop di chuyen dong thoi, moi vong lap = 2 * STEP_HALF_PERIOD_US
#define STEP_HALF_PERIOD_US 200

// Gia toc hinh thang cho lenh J / M / IK / PP (xung/s^2 cua khop chay dai nhat).
// Tang toc tu 0 den toc do toi da mat (1e6 / (2*STEP_HALF_PERIOD_US)) xung/s.
// 0 = khong ramp. Ramp khong ap dung cho TR / JG.
#define MOVE_ACCEL_PPS2 2000.0f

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

    // So xung dong co de khop quay 1 do
    double pulsesPerDeg() const { return motorSteps * microstep * gearRatio / 360.0; }
};

// Thu tu: khop 1..6. Gioi han goc theo q (goc dieu khien, khong phai theta DH).
// PUL, DIR, buoc/vong, microstep, hop so, muc DIR duong, qMin, qMax
static const JointConfig JOINTS[NUM_MOTORS] = {
    {25, 26, 200, 4, 8.0,    LOW, -170.0,  170.0}, // Khop 1
    {27, 14, 200, 4, 42.0,   HIGH,  -90.0,   60.0}, // Khop 2
    {32, 33, 200, 4, 9.0,    HIGH,  -60.0,  225.0}, // Khop 3
    { 4, 16, 200, 4, 8.0,    LOW, -180.0,  180.0}, // Khop 4
    {17, 18, 200, 4, 5.78,   HIGH, -135.0,  135.0}, // Khop 5
    {19, 21, 200, 4, 1.0,    HIGH, -360.0,  360.0}, // Khop 6
};

#endif
