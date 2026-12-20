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
// JV v acc dec q1..q6 = nhu J, chon toc do dinh (xung/s) va gia toc dinh tang / giam toc (xung/s^2)
//                       cua khop chay dai nhat. J / JV / M / IK / PP chay theo S-curve (xem config.h)
// INFO                = in thong so de giao dien tu dong bo (khong quay)
// M<1-6> <do>         = quay mot khop tuong doi (co dau), vd: M3 15, M5 -10
// P                   = in goc khop va vi tri/huong dau cong tac (khong quay)
// Z                   = dat vi tri hien tai lam goc 0 (khong quay)
// HOME [d1..d5]       = ve HOME: khop 1..5 tim cam bien Hall tuan tu, khop 6 khong co cam bien (can driver khoa)
//                       d = chieu tim cua tung khop (1 / -1), khong nhap = HOME_DIR trong config.h
// L                   = LOCK (khoa ca 6 khop, ENA chung)
// U                   = UNLOCK (mo khoa ca 6 khop, ENA chung)
// TB n                = bat dau nhan n diem quy dao (2..300)
// TP q1..q6 dt        = them 1 diem; dt (ms) = thoi gian doan tu diem truoc toi diem nay
// TR                  = chay ca quy dao lien tuc (khong dung giua cac diem)
// S                   = DUNG KHAN CAP khi dang chay J / M / IK / TR; thoat ngay che do tay cam
// JG                  = vao che do tay cam (chay theo van toc, dieu khien boi V, gia toc S-curve)
// X                   = trong che do tay cam: giam toc ve 0 roi thoat
// V v1 .. v6          = van toc 6 khop (deg/s, co dau), chi trong che do JG; mat V 300 ms thi dung
// PA / PB [x y z [ax ay az]] = luu diem gap A / tha B (khong nhap = vi tri hien tai)
// PH mm               = chieu cao nang tren diem A/B (10..300 mm, mac dinh 50)
// PP [dwell_ms]       = chay A -> tren A -> tren B -> B voi dung tai A va B (mac dinh 300 ms)
// Luu y: khi cap nguon, he thong coi tay robot dang o goc 0 ca 6 khop.
// Khong co encoder nen neu tay bi dich chuyen thi dung Z de dat lai goc 0.
//
// Cac file:
// config.h     - chan, hop so, gioi han goc tung khop
// kinematics.* - dong hoc thuan (DH) va dong hoc nghich (IK)
// motor.*      - dieu khien 6 khop
// ==================================================

// Tach cac so thuc tu chuoi (cach nhau boi khoang trang), ghi toi da maxN so vao out.
// Tra ve so luong so; -1 neu co phan tu khong phai so (vd "O" thay cho "0", "nan"); maxN + 1 neu thua so.
// Truoc day chu bi hieu la 0 nen mot ky tu sai co the lam khop quay ve 0.
static int parseNumbers(const String &s, double out[], int maxN)
{
    int n = 0;
    int pos = 0;
    int len = s.length();

    while (pos < len)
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

        if (n >= maxN)
        {
            return maxN + 1;
        }

        String tok = s.substring(pos, end);
        char *stop;
        double x = strtod(tok.c_str(), &stop);
        if (stop == tok.c_str() || *stop != '\0' || !isfinite(x))
        {
            return -1;
        }
        out[n++] = x;
        pos = end;
    }

    return n;
}

// Dong lenh dang xu ly co kem ma kiem tra hop le khong
static bool lineHadCk = false;

// Lenh co the kem ma kiem tra: "<lenh>*HH", HH = CRC-8 (da thuc 0x07) cua phan truoc dau *, viet hex.
// Giao dien luon gui kem; go tay tren serial monitor thi khong can. Tra ve false neu ma sai.
static bool stripChecksum(String &line)
{
    lineHadCk = false;
    int star = line.lastIndexOf('*');
    if (star < 0)
    {
        return true;
    }

    uint8_t crc = 0;
    for (int i = 0; i < star; i++)
    {
        crc ^= (uint8_t)line[i];
        for (int b = 0; b < 8; b++)
        {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }

    char want[3];
    snprintf(want, sizeof(want), "%02X", crc);
    if (line.substring(star + 1) != want)
    {
        return false;
    }
    line = line.substring(0, star);
    lineHadCk = true;
    return true;
}

// Kiem tra goc co nam trong gioi han khop; in khop vi pham
static bool checkLimits(const double q[NUM_MOTORS])
{
    bool ok = true;

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        if (!(q[i] >= JOINTS[i].qMin && q[i] <= JOINTS[i].qMax)) // viet nguoc de NaN cung bi tu choi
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

// JV v acc dec q1 .. q6: nhu J nhung tu chon toc do dinh (xung/s) va tang / giam toc (xung/s^2)
// cua khop chay dai nhat. Giao dien dung lenh nay thay cho chuoi TB / TP / TR khi chay cham hon 100 %
static void cmdMoveProfile(const String &args)
{
    double v[3 + NUM_MOTORS];
    if (parseNumbers(args, v, 3 + NUM_MOTORS) != 3 + NUM_MOTORS || v[0] < 1.0 || v[1] < 0.0 || v[2] < 0.0)
    {
        Serial.println("Huy lenh JV: dung JV v acc dec q1 q2 q3 q4 q5 q6");
        return;
    }
    if (!checkLimits(v + 3))
    {
        Serial.println("Huy lenh: goc vuot gioi han");
        return;
    }
    if (moveToJointAnglesDeg(v + 3, (float)v[0], (float)v[1], (float)v[2]))
    {
        printPose();
    }
}

// INFO: thong so ma giao dien can de khop voi firmware (khong quay). Giu nguyen ten cac truong
static void cmdInfo()
{
    // giat = jerk (xung/s^3, 0 = hinh thang); v<i> / a<i> = gioi han rieng cua khop i (do/s, do/s^2, 0 = khong co).
    // Giao dien chi doc so nguyen (ten=so) nen in khong co phan thap phan.
    Serial.printf("INFO: cua_so=%d jv=1 nua_chu_ky_us=%d gia_toc=%.0f giat=%.0f ck=1 baud=%d",
                  TP_WINDOW, (int)STEP_HALF_PERIOD_US, (double)MOVE_ACCEL_PPS2, (double)MOVE_JERK_PPS3,
                  (int)SERIAL_BAUD);
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        Serial.printf(" v%d=%.0f a%d=%.0f", i + 1, JOINTS[i].vMaxDps, i + 1, JOINTS[i].aMaxDps2);
    }
    Serial.println();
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

// Giai IK cho diem p (mm) voi huong tiep can a; loi thi in "Huy lenh <who>: ..." va tra ve false
static bool ikSolveReport(const char *who, const double p[3], const double a[3],
                          const double qRef[NUM_MOTORS], double qOut[NUM_MOTORS])
{
    IkResult r = inverseKinematics(p, a, qRef, qOut);
    switch (r)
    {
    case IK_OK:
        return true;
    case IK_BAD_APPROACH:
        Serial.printf("Huy lenh %s: vector tiep can bang 0\n", who);
        break;
    case IK_OUT_OF_RADIUS:
        Serial.printf("Huy lenh %s: diem nam trong vung khong voi toi (Wx^2+Wy^2 < D0^2)\n", who);
        break;
    case IK_OUT_OF_REACH:
        Serial.printf("Huy lenh %s: diem nam ngoai tam voi cua tay\n", who);
        break;
    case IK_NO_LIMIT_SOL:
        Serial.printf("Huy lenh %s: khong co nghiem nam trong gioi han khop\n", who);
        break;
    case IK_CHECK_FAILED:
        Serial.printf("Huy lenh %s: kiem tra FK sai so lon, khong quay\n", who);
        break;
    }
    return false;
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

    if (!ikSolveReport("IK", v, approach, qCur, qTarget))
    {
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
static bool trajNeedCk = false; // TB co ma kiem tra thi moi dong TP cung phai co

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
    trajNeedCk = lineHadCk;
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
    if (trajNeedCk && !lineHadCk)
    {
        trajActive = false;
        Serial.println("Huy lenh TP: mat ma kiem tra (loi duong truyen)");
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
// GAP / THA (PA, PB, PH, PP)
// PA / PB [x y z [ax ay az]] : luu diem gap (A) / tha (B) bang toa do mm (IK), huong mac dinh 0 0 -1.
//                              Khong nhap toa do thi lay vi tri hien tai lam diem. Luu ca diem tren cao PH.
// PH mm                      : chieu cao nang (10..300 mm, mac dinh 50)
// PP [dwell_ms]              : chay ngay: tren A -> A -> dung -> tren A -> tren B -> B -> dung -> tren B
//                              (dwell mac dinh 300 ms). Chay tren ESP32, khong can PC gui tung buoc
// ==================================================
struct Waypoint
{
    bool set;
    double p[3];          // toa do dau cong tac (mm)
    double a[3];          // huong tiep can z6
    double q[NUM_MOTORS]; // goc khop tai diem
    double qUp[NUM_MOTORS]; // goc khop tai diem nang (cung huong, cao hon liftMm)
};

static Waypoint pickWp;  // A (gap)
static Waypoint placeWp; // B (tha)
static double liftMm = 50.0;

// Tinh goc khop cua diem nang: IK tai (p + lift * z), nhanh gan qPt nhat
static bool solveLift(const char *who, const double p[3], const double a[3],
                      const double qPt[NUM_MOTORS], double lift, double qUp[NUM_MOTORS])
{
    double pUp[3] = {p[0], p[1], p[2] + lift};
    return ikSolveReport(who, pUp, a, qPt, qUp);
}

// PA / PB: luu mot diem (xem ghi chu o tren)
static void cmdPoint(const char *who, Waypoint &wp, const String &args)
{
    double v[6];
    int n = parseNumbers(args, v, 6);

    double p[3] = {0.0, 0.0, 0.0};
    double a[3] = {0.0, 0.0, -1.0};
    double qPt[NUM_MOTORS];
    double qUp[NUM_MOTORS];

    if (n == 0)
    {
        // Khong nhap toa do: lay vi tri hien tai (dau cong tac va huong z6 tu FK)
        double q[NUM_MOTORS];
        double R[3][3];
        getJointAnglesDeg(q);
        forwardKinematics(q, p, R);
        a[0] = R[0][2];
        a[1] = R[1][2];
        a[2] = R[2][2];
        for (int i = 0; i < NUM_MOTORS; i++)
        {
            qPt[i] = q[i];
        }
    }
    else if (n == 3 || n == 6)
    {
        p[0] = v[0];
        p[1] = v[1];
        p[2] = v[2];
        if (n == 6)
        {
            a[0] = v[3];
            a[1] = v[4];
            a[2] = v[5];
        }
        double qCur[NUM_MOTORS];
        getJointAnglesDeg(qCur);
        if (!ikSolveReport(who, p, a, qCur, qPt))
        {
            return;
        }
    }
    else
    {
        Serial.printf("Lenh %s khong hop le! Dung: %s x y z [ax ay az] hoac %s (lay vi tri hien tai)\n",
                      who, who, who);
        return;
    }

    if (!solveLift(who, p, a, qPt, liftMm, qUp))
    {
        return;
    }

    wp.set = true;
    for (int i = 0; i < 3; i++)
    {
        wp.p[i] = p[i];
        wp.a[i] = a[i];
    }
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        wp.q[i] = qPt[i];
        wp.qUp[i] = qUp[i];
    }

    Serial.printf("%s ok: diem (%.2f, %.2f, %.2f) mm, diem tren +%.0f mm\n",
                  who, p[0], p[1], p[2], liftMm);
}

// PH mm: doi chieu cao nang; tinh lai diem tren cua A va B da luu
static void cmdLift(const String &args)
{
    double v[1];
    if (parseNumbers(args, v, 1) != 1 || v[0] < 10.0 || v[0] > 300.0)
    {
        Serial.println("Huy lenh PH: chieu cao phai tu 10 den 300 mm");
        return;
    }

    double qUpPick[NUM_MOTORS];
    double qUpPlace[NUM_MOTORS];

    if (pickWp.set && !solveLift("PH", pickWp.p, pickWp.a, pickWp.q, v[0], qUpPick))
    {
        return;
    }
    if (placeWp.set && !solveLift("PH", placeWp.p, placeWp.a, placeWp.q, v[0], qUpPlace))
    {
        return;
    }

    liftMm = v[0];
    if (pickWp.set)
    {
        for (int i = 0; i < NUM_MOTORS; i++)
        {
            pickWp.qUp[i] = qUpPick[i];
        }
    }
    if (placeWp.set)
    {
        for (int i = 0; i < NUM_MOTORS; i++)
        {
            placeWp.qUp[i] = qUpPlace[i];
        }
    }
    Serial.printf("PH ok: nang %.0f mm\n", liftMm);
}

// HOME [d1 .. d5]: khong nhap = chieu HOME_DIR trong config.h; nhap thi du HALL_COUNT so, moi so la 1 hoac -1
static void cmdHome(const String &args)
{
    int dir[HALL_COUNT];
    for (int i = 0; i < HALL_COUNT; i++)
    {
        dir[i] = HOME_DIR[i];
    }

    double v[HALL_COUNT];
    int n = parseNumbers(args, v, HALL_COUNT);
    if (n != 0)
    {
        if (n != HALL_COUNT)
        {
            Serial.printf("Huy lenh HOME: can dung %d so chieu (1 hoac -1), vd: HOME 1 1 1 -1 -1\n", HALL_COUNT);
            return;
        }
        for (int i = 0; i < HALL_COUNT; i++)
        {
            if (v[i] != 1.0 && v[i] != -1.0)
            {
                Serial.printf("Huy lenh HOME: chieu khop %d phai la 1 hoac -1\n", i + 1);
                return;
            }
            dir[i] = (v[i] > 0) ? 1 : -1;
        }
    }

    if (homeAllJoints(dir))
    {
        printPose();
    }
}

// Dung cho ms, van nhan S: tra ve true neu co S
static bool dwellOrStop(unsigned long ms)
{
    unsigned long t0 = millis();
    while (millis() - t0 < ms)
    {
        while (Serial.available() > 0)
        {
            char c = (char)Serial.read();
            if (c == 'S' || c == 's')
            {
                return true;
            }
        }
        delay(1);
    }
    return false;
}

// PP [dwell_ms]: chuoi gap / tha
static void cmdPickPlace(const String &args)
{
    double v[1] = {300.0};
    if (args.length() > 0 && (parseNumbers(args, v, 1) != 1 || v[0] < 0.0 || v[0] > 10000.0))
    {
        Serial.println("Huy lenh PP: thoi gian dung phai tu 0 den 10000 ms");
        return;
    }
    if (!pickWp.set || !placeWp.set)
    {
        Serial.println("Huy lenh PP: chua luu diem A va B (dung PA, PB)");
        return;
    }
    if (!isLocked())
    {
        Serial.println("Huy lenh PP: Hay khoa driver truoc");
        return;
    }

    const double *seq[6] = {pickWp.qUp, pickWp.q, pickWp.qUp, placeWp.qUp, placeWp.q, placeWp.qUp};
    const char *name[6] = {"tren A", "A (gap)", "tren A", "tren B", "B (tha)", "tren B"};

    for (int k = 0; k < 6; k++)
    {
        if (!moveToJointAnglesDeg(seq[k]))
        {
            Serial.printf("Huy lenh PP: buoc %d/6 (%s) khong chay\n", k + 1, name[k]);
            return;
        }
        if (lastMoveAborted())
        {
            Serial.printf("Huy lenh PP: DUNG KHAN CAP (S) tai buoc %d/6 (%s)\n", k + 1, name[k]);
            printPose();
            return;
        }
        if ((k == 1 || k == 4) && dwellOrStop((unsigned long)v[0]))
        {
            Serial.printf("Huy lenh PP: DUNG KHAN CAP (S) khi dung tai %s\n", name[k]);
            printPose();
            return;
        }
    }

    Serial.println("PP xong: gap tai A, tha tai B");
    printPose();
}

// ==================================================
// SETUP
// ==================================================
void setup()
{
    Serial.setRxBufferSize(SERIAL_RX_BYTES); // phai goi truoc begin()
    Serial.begin(SERIAL_BAUD);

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
    Serial.println("HOME [d1..d5]       : ve HOME khop 1..5 bang cam bien Hall (d = 1 / -1)");
    Serial.println("L / U               : khoa / mo khoa ca 6 khop");
    Serial.println("JG                  : che do tay cam (V v1..v6 deg/s, S de thoat)");
    Serial.println("PA / PB [x y z]     : luu diem gap A / tha B (khong nhap = vi tri hien tai)");
    Serial.println("PH mm               : chieu cao nang tren A/B (mac dinh 50 mm)");
    Serial.println("PP [dwell_ms]       : chay gap A -> tha B (dung tai moi diem)");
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

        if (input.length() == 0)
        {
            return;
        }

        if (!stripChecksum(input))
        {
            trajActive = false; // dong hong co the la mot dong TP: bo ca quy dao dang nap
            Serial.println("Huy lenh: sai ma kiem tra (loi duong truyen)");
            Serial.println();
            Serial.println("Nhap lenh tiep theo:");
            return;
        }
        input.toUpperCase();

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
        else if (input == "HOME" || input.startsWith("HOME "))
        {
            cmdHome(input.substring(4));
        }
        else if (input == "J" || input.startsWith("J "))
        {
            cmdMoveAbsolute(input.substring(1));
        }
        else if (input == "JV" || input.startsWith("JV "))
        {
            cmdMoveProfile(input.substring(2));
        }
        else if (input == "INFO")
        {
            cmdInfo();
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
        else if (input == "PA" || input.startsWith("PA "))
        {
            cmdPoint("PA", pickWp, input.substring(2));
        }
        else if (input == "PB" || input.startsWith("PB "))
        {
            cmdPoint("PB", placeWp, input.substring(2));
        }
        else if (input == "PH" || input.startsWith("PH "))
        {
            cmdLift(input.substring(2));
        }
        else if (input == "PP" || input.startsWith("PP "))
        {
            cmdPickPlace(input.substring(2));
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
