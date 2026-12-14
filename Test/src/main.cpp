#include <Arduino.h>

#include "config.h"
#include "motor.h"
#include "kinematics.h"

// ==================================================
// ESP32 + TB6600 + NEMA17 (x6) - Canh tay 6 bac tu do
// Dieu khien theo dong hoc nghich: nhap vi tri dau cong tac (mm) + huong tiep can
// Lenh (khong phan biet hoa thuong):
// IK x y z [ax ay az] = di den (x,y,z) mm; (ax,ay,az) = huong truc z6 (mac dinh 0 0 -1)
// J q1 q2 q3 q4 q5 q6 = quay ca 6 khop den goc tuyet doi (do), vd: J 0 -30 90 0 45 0
// M<1-6> <do>         = quay mot khop tuong doi (co dau), vd: M3 15, M5 -10
// P                   = in goc khop va vi tri/huong dau cong tac (khong quay)
// Z                   = dat vi tri hien tai lam goc 0 (khong quay)
// L                   = LOCK (khoa ca 6 khop, ENA chung)
// U                   = UNLOCK (mo khoa ca 6 khop, ENA chung)
// TB n                = bat dau nhan n diem quy dao (2..300)
// TP q1..q6 dt        = them 1 diem; dt (ms) = thoi gian doan tu diem truoc toi diem nay
// TR                  = chay ca quy dao lien tuc (khong dung giua cac diem)
// S                   = DUNG KHAN CAP khi dang chay J / M / IK / TR; thoat che do tay cam
// JG                  = vao che do tay cam (chay theo van toc, dieu khien boi V)
// V v1 .. v6          = van toc 6 khop (deg/s, co dau), chi trong che do JG; mat V 300 ms thi dung
//
// Luu y: khi cap nguon, he thong coi tay robot dang o goc 0 ca 6 khop.
// Khong co encoder nen neu tay bi dich chuyen thi dung Z de dat lai goc 0.
//
// Cac file:
// config.h     - chan, hop so, gioi han goc tung khop
// kinematics.* - dong hoc thuan (DH) va dong hoc nghich (IK)
// motor.*      - dieu khien 6 khop
// ==================================================

// Tach toi da maxN so thuc tu chuoi (cach nhau boi khoang trang)
static int parseNumbers(const String &s, double out[], int maxN)
{
    int n = 0;
    int pos = 0;
    int len = s.length();

    while (pos < len && n < maxN)
    {
        while (pos < len && s[pos] == ' ')
        {
            pos++;
        }
        if (pos >= len)
        {
            break;
        }

        int end = s.indexOf(' ', pos);
        if (end < 0)
        {
            end = len;
        }

        out[n++] = s.substring(pos, end).toFloat();
        pos = end;
    }

    return n;
}

// Kiem tra goc co nam trong gioi han khop; in khop vi pham
static bool checkLimits(const double q[NUM_MOTORS])
{
    bool ok = true;

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        if (q[i] < JOINTS[i].qMin || q[i] > JOINTS[i].qMax)
        {
            Serial.printf("Khop %d: %.2f nam ngoai gioi han [%.1f, %.1f]\n",
                          i + 1, q[i], JOINTS[i].qMin, JOINTS[i].qMax);
            ok = false;
        }
    }

    return ok;
}

// In goc khop hien tai, vi tri va ma tran xoay cua dau cong tac
static void printPose()
{
    double q[NUM_MOTORS];
    double p[3];
    double R[3][3];

    getJointAnglesDeg(q);
    forwardKinematics(q, p, R);

    Serial.print("Goc khop (do): ");
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        Serial.printf("q%d=%.2f ", i + 1, q[i]);
    }
    Serial.println();

    Serial.printf("Vi tri dau cong tac (mm): X=%.2f  Y=%.2f  Z=%.2f\n", p[0], p[1], p[2]);

    Serial.println("Ma tran xoay R:");
    for (int r = 0; r < 3; r++)
    {
        Serial.printf("  [%+.4f %+.4f %+.4f]\n", R[r][0], R[r][1], R[r][2]);
    }
}

// J q1 .. q6: quay ca 6 khop den goc tuyet doi
static void cmdMoveAbsolute(const String &args)
{
    double q[NUM_MOTORS];
    int n = parseNumbers(args, q, NUM_MOTORS);

    if (n != NUM_MOTORS)
    {
        Serial.println("Can dung 6 goc: J q1 q2 q3 q4 q5 q6");
        return;
    }

    if (!checkLimits(q))
    {
        Serial.println("Huy lenh: goc vuot gioi han");
        return;
    }

    if (moveToJointAnglesDeg(q))
    {
        printPose();
    }
}

// M<n> <do>: quay mot khop tuong doi
static void cmdJog(const String &line)
{
    int sp = line.indexOf(' ');
    int motorNo = (sp > 0) ? line.substring(1, sp).toInt() : 0;
    String value = (sp > 0) ? line.substring(sp + 1) : String("");
    value.trim();

    if (motorNo < 1 || motorNo > NUM_MOTORS || value.length() == 0)
    {
        Serial.println("Lenh khong hop le! Dung: M<1-6> <do>  (vd: M3 15)");
        return;
    }

    double delta[1];
    if (parseNumbers(value, delta, 1) != 1)
    {
        Serial.println("Lenh khong hop le! Goc phai la so");
        return;
    }

    int idx = motorNo - 1;

    double q[NUM_MOTORS];
    getJointAnglesDeg(q);
    q[idx] += delta[0];

    if (!checkLimits(q))
    {
        Serial.println("Huy lenh: goc vuot gioi han");
        return;
    }

    if (moveToJointAnglesDeg(q))
    {
        printPose();
    }
}

// IK x y z [ax ay az]: tim goc khop dat dau cong tac toi (x,y,z) mm,
// truc tiep can z6 = (ax, ay, az) (mac dinh xuong: 0 0 -1), roi quay den nghiem do
static void cmdIK(const String &args)
{
    double v[6];
    int n = parseNumbers(args, v, 6);

    if (n != 3 && n != 6)
    {
        Serial.println("Lenh IK khong hop le! Dung: IK x y z [ax ay az]  (vd: IK 250 0 300)");
        return;
    }

    double approach[3] = {0.0, 0.0, -1.0};
    if (n == 6)
    {
        approach[0] = v[3];
        approach[1] = v[4];
        approach[2] = v[5];
    }

    double qCur[NUM_MOTORS];
    double qTarget[NUM_MOTORS];
    getJointAnglesDeg(qCur);

    IkResult r = inverseKinematics(v, approach, qCur, qTarget);
    switch (r)
    {
    case IK_OK:
        break;
    case IK_BAD_APPROACH:
        Serial.println("Huy lenh IK: vector tiep can bang 0");
        return;
    case IK_OUT_OF_RADIUS:
        Serial.println("Huy lenh IK: diem nam trong vung khong voi toi (Wx^2+Wy^2 < D0^2)");
        return;
    case IK_OUT_OF_REACH:
        Serial.println("Huy lenh IK: diem nam ngoai tam voi cua tay");
        return;
    case IK_NO_LIMIT_SOL:
        Serial.println("Huy lenh IK: khong co nghiem nam trong gioi han khop");
        return;
    case IK_CHECK_FAILED:
        Serial.println("Huy lenh IK: kiem tra FK sai so lon, khong quay");
        return;
    }

    Serial.printf("IK: goc dich q1=%.2f q2=%.2f q3=%.2f q4=%.2f q5=%.2f q6=%.2f\n",
                  qTarget[0], qTarget[1], qTarget[2], qTarget[3], qTarget[4], qTarget[5]);

    if (moveToJointAnglesDeg(qTarget))
    {
        printPose();
    }
}

// ==================================================
// QUY DAO (TB / TP / TR / S)
// ==================================================
#define TRAJ_MAX 300
static double trajQ[TRAJ_MAX][NUM_MOTORS];
static double trajDt[TRAJ_MAX];
static int trajN = 0;
static int trajCount = 0;
static bool trajActive = false;

// TB n: bat dau nhan n diem
static void cmdTrajBegin(const String &args)
{
    double v[1];
    int n = parseNumbers(args, v, 1);

    if (n != 1 || v[0] < 2 || v[0] > TRAJ_MAX)
    {
        trajActive = false;
        Serial.printf("Huy lenh TB: so diem phai tu 2 den %d\n", TRAJ_MAX);
        return;
    }

    trajN = (int)v[0];
    trajCount = 0;
    trajActive = true;
    Serial.printf("TB ok: nhan %d diem\n", trajN);
}

// TP q1..q6 dt: them 1 diem (goc da kiem tra gioi han)
static void cmdTrajPoint(const String &args)
{
    double v[NUM_MOTORS + 1];
    int n = parseNumbers(args, v, NUM_MOTORS + 1);

    if (!trajActive)
    {
        Serial.println("Huy lenh TP: chua co lenh TB");
        return;
    }
    if (n != NUM_MOTORS + 1)
    {
        trajActive = false;
        Serial.println("Huy lenh TP: can 6 goc va thoi gian (ms)");
        return;
    }
    if (trajCount >= trajN)
    {
        trajActive = false;
        Serial.println("Huy lenh TP: da du so diem");
        return;
    }
    if (!checkLimits(v))
    {
        trajActive = false;
        Serial.println("Huy lenh: goc vuot gioi han");
        return;
    }
    if (v[NUM_MOTORS] < 1.0)
    {
        trajActive = false;
        Serial.println("Huy lenh TP: thoi gian doan phai >= 1 ms");
        return;
    }

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        trajQ[trajCount][i] = v[i];
    }
    trajDt[trajCount] = v[NUM_MOTORS];
    trajCount++;
    Serial.printf("TP ok %d/%d\n", trajCount, trajN);
}

// TR: chay ca quy dao
static void cmdTrajRun()
{
    if (!trajActive || trajCount != trajN)
    {
        Serial.println("Huy lenh TR: chua nhan du diem (TB, TP)");
        return;
    }
    if (!isLocked())
    {
        Serial.println("Huy lenh TR: hay khoa driver truoc");
        return;
    }

    trajActive = false;
    int done = 0;

    if (runTrajectoryDeg(trajQ, trajDt, trajN, done))
    {
        Serial.printf("Quy dao xong: %d diem\n", trajN);
    }
    else
    {
        Serial.printf("Da dung sau %d/%d diem (lenh S)\n", done, trajN);
    }
    printPose();
}

// JG: vao che do tay cam; thoat bang S. Sau khi thoat in goc khop hien tai
static void cmdJogMode()
{
    if (runJogMode())
    {
        printPose();
    }
}

// ==================================================
// SETUP
// ==================================================
void setup()
{
    Serial.begin(115200);

    initMotors();

    Serial.println();
    Serial.println("===================================");
    Serial.println(" ESP32 + TB6600 + NEMA17 (x6) - Canh tay 6 khop");
    Serial.println("===================================");

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        Serial.printf("Khop %d: hop so 1:%.2f, microstep 1/%d, %.2f xung/do, gioi han [%.1f, %.1f]\n",
                      i + 1, JOINTS[i].gearRatio, JOINTS[i].microstep,
                      JOINTS[i].pulsesPerDeg(), JOINTS[i].qMin, JOINTS[i].qMax);
    }

    Serial.println();
    Serial.println("LENH DIEU KHIEN:");
    Serial.println("IK x y z [ax ay az] : di den diem (mm), huong tiep can mac dinh 0 0 -1");
    Serial.println("J q1 q2 q3 q4 q5 q6 : quay 6 khop den goc tuyet doi (do)");
    Serial.println("M<1-6> <do>         : quay 1 khop tuong doi (vd: M3 15)");
    Serial.println("P                   : in goc khop + vi tri dau cong tac");
    Serial.println("Z                   : dat vi tri hien tai lam goc 0");
    Serial.println("L / U               : khoa / mo khoa ca 6 khop");
    Serial.println("JG                  : che do tay cam (V v1..v6 deg/s, S de thoat)");
    Serial.println("===================================");
    printPose();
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

        if (input.length() == 0)
        {
            return;
        }

        if (input == "L")
        {
            lockMotors();
        }
        else if (input == "U")
        {
            unlockMotors();
        }
        else if (input == "P")
        {
            printPose();
        }
        else if (input == "Z")
        {
            setZeroPose();
            Serial.println(">>> Dat goc 0 tai vi tri hien tai (ca 6 khop)");
            printPose();
        }
        else if (input == "J" || input.startsWith("J "))
        {
            cmdMoveAbsolute(input.substring(1));
        }
        else if (input == "IK" || input.startsWith("IK "))
        {
            cmdIK(input.substring(2));
        }
        else if (input == "TB" || input.startsWith("TB "))
        {
            cmdTrajBegin(input.substring(2));
        }
        else if (input == "TP" || input.startsWith("TP "))
        {
            cmdTrajPoint(input.substring(2));
        }
        else if (input == "TR")
        {
            cmdTrajRun();
        }
        else if (input == "S")
        {
            Serial.println("Huy lenh S: khong co chuyen dong dang chay");
        }
        else if (input == "JG")
        {
            cmdJogMode();
        }
        else if (input.startsWith("V"))
        {
            // V ngoai che do JG (vi du sau khi firmware da thoat do watchdog): bo qua, khong in gi
            return;
        }
        else if (input.startsWith("M"))
        {
            cmdJog(input);
        }
        else
        {
            Serial.println("Lenh khong hop le!");
        }

        Serial.println();
        Serial.println("Nhap lenh tiep theo:");
    }
}
