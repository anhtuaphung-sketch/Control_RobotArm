#include <math.h>
#include <stdlib.h>
#include "motor.h"
#include "config.h"

// Trang thai chung: ENA dung chung nen khoa / mo khoa la chung cho ca 6 khop
static bool motorsLocked = true;

// Vi tri hien tai cua tung khop tinh theo so xung STEP (duong = chieu DUONG cua khop)
static long jointSteps[NUM_MOTORS];

// ==================================================
// KHOI TAO
// ==================================================
void initMotors()
{
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        pinMode(JOINTS[i].pulPin, OUTPUT);
        pinMode(JOINTS[i].dirPin, OUTPUT);

        digitalWrite(JOINTS[i].pulPin, LOW);
        digitalWrite(JOINTS[i].dirPin, LOW);

        jointSteps[i] = 0;
    }

    for (int i = 0; i < HALL_COUNT; i++)
    {
        pinMode(HALL_PIN[i], INPUT);
    }

    pinMode(ENA_PIN, OUTPUT);

    // Mac dinh khoa dong co
    lockMotors();
}

// ==================================================
// KHOA / MO KHOA (ENA chung)
// ==================================================
void lockMotors()
{
    digitalWrite(ENA_PIN, LOW);
    motorsLocked = true;

    Serial.println(">>> LOCK: ca 6 khop (ENA chung)");
}

void unlockMotors()
{
    digitalWrite(ENA_PIN, HIGH);
    motorsLocked = false;

    Serial.println(">>> UNLOCK: ca 6 khop (ENA chung)");
}

bool isLocked()
{
    return motorsLocked;
}

// ==================================================
// VI TRI
// ==================================================
void setZeroPose()
{
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        jointSteps[i] = 0;
    }
}

void getJointAnglesDeg(double qDeg[NUM_MOTORS])
{
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        qDeg[i] = jointSteps[i] / JOINTS[i].pulsesPerDeg();
    }
}

// Doc het ky tu dang cho, tra ve true neu co S (dung khan cap)
static bool stopRequested();

// Trang thai lan quay gan nhat (true = bi S dung giua chung)
static bool moveAborted = false;

bool lastMoveAborted()
{
    return moveAborted;
}

// Chieu quay cua khop i (sgn = +1 / -1) -> muc chan DIR
static void setDir(int i, int sgn)
{
    int level = (sgn > 0) ? JOINTS[i].dirPositiveLevel
                          : (JOINTS[i].dirPositiveLevel == HIGH ? LOW : HIGH);
    digitalWrite(JOINTS[i].dirPin, level);
}

// ==================================================
// GIOI HAN TOC DO / GIA TOC
// ==================================================
// Toc do toi da cua mot khop theo STEP_HALF_PERIOD_US (xung/s)
static const float V_LIMIT_PPS = 1e6f / (2.0f * (float)STEP_HALF_PERIOD_US);

// Thoi gian gia toc tang tu 0 len dinh (s). 0 = khong gioi han jerk (hinh thang)
static const float JERK_RISE_S =
    (MOVE_ACCEL_PPS2 > 0.0f && MOVE_JERK_PPS3 > 0.0f) ? MOVE_ACCEL_PPS2 / MOVE_JERK_PPS3 : 0.0f;

// Toc do toi da cua khop i tinh theo xung cua chinh no (muc chung va gioi han rieng trong JOINTS)
static float jointVCapPps(int i)
{
    float c = V_LIMIT_PPS;
    if (JOINTS[i].vMaxDps > 0.0)
    {
        c = fminf(c, (float)(JOINTS[i].vMaxDps * JOINTS[i].pulsesPerDeg()));
    }
    return c;
}

// Gia toc toi da cua khop i tinh theo xung cua chinh no. 0 = khong ramp
static float jointACapPps2(int i)
{
    float c = MOVE_ACCEL_PPS2;
    if (JOINTS[i].aMaxDps2 > 0.0)
    {
        float j = (float)(JOINTS[i].aMaxDps2 * JOINTS[i].pulsesPerDeg());
        c = (c > 0.0f) ? fminf(c, j) : j;
    }
    return c;
}

// Gia toc yeu cau khong duoc vuot MOVE_ACCEL_PPS2 (muc da thu tren may). <= 0: lay muc toi da
static float clampAccel(float a)
{
    if (MOVE_ACCEL_PPS2 > 0.0f && !(a > 0.0f && a <= MOVE_ACCEL_PPS2))
    {
        return MOVE_ACCEL_PPS2;
    }
    return a;
}

// ==================================================
// S-CURVE (gia toc gioi han jerk)
// Mot doan tang toc tu 0 len v (xung/s), gia toc dinh <= a (xung/s^2), jerk J = a / JERK_RISE_S.
// 3 pha: jerk +J trong Tj, gia toc deu ap trong Tm, jerk -J trong Tj. Doan ngan: Tm = 0 va ap < a.
// Doan giam toc la doan tang toc chay nguoc thoi gian.
// Giao dien (mvPlan trong GiaoDien_FK_IK.html) tinh dung cac cong thuc nay: sua mot ben thi sua ca hai.
// ==================================================
struct SRamp
{
    float v;          // toc do cuoi doan (xung/s)
    float J;          // jerk (xung/s^3); 0 = hinh thang
    float ap;         // gia toc dinh dat duoc (xung/s^2)
    float Tj, Tm, T;  // thoi gian pha 1 (= pha 3), pha 2, ca doan (s)
    float D;          // quang duong ca doan (xung)
    float v1, p1, p2; // toc do va vi tri cuoi pha 1, vi tri cuoi pha 2
};

static SRamp makeRamp(float v, float a)
{
    SRamp r = {};
    r.v = v;
    if (v <= 0.0f || a <= 0.0f)
    {
        return r; // khong ramp: T = D = 0 (toc do nhay ngay len v)
    }
    if (JERK_RISE_S > 0.0f)
    {
        r.J = a / JERK_RISE_S;
        r.Tj = fminf(JERK_RISE_S, sqrtf(v * JERK_RISE_S / a));
        r.ap = r.J * r.Tj;
    }
    else
    {
        r.ap = a;
    }
    r.Tm = fmaxf(0.0f, v / r.ap - r.Tj);
    r.T = r.Tm + 2.0f * r.Tj;
    r.D = 0.5f * v * r.T; // van toc doi xung quanh diem giua doan
    r.v1 = 0.5f * r.J * r.Tj * r.Tj;
    r.p1 = r.J * r.Tj * r.Tj * r.Tj / 6.0f;
    r.p2 = r.p1 + r.v1 * r.Tm + 0.5f * r.ap * r.Tm * r.Tm;
    return r;
}

// Van toc sau t giay tinh tu dau doan tang toc
static float rampVel(const SRamp &r, float t)
{
    if (t <= 0.0f)
    {
        return 0.0f;
    }
    if (t >= r.T)
    {
        return r.v;
    }
    if (t < r.Tj)
    {
        return 0.5f * r.J * t * t;
    }
    if (t < r.Tj + r.Tm)
    {
        return r.v1 + r.ap * (t - r.Tj);
    }
    float w = r.T - t;
    return r.v - 0.5f * r.J * w * w;
}

// Thoi diem (s, tu dau doan tang toc) di het p xung, 0 <= p <= D
static float rampTime(const SRamp &r, float p)
{
    if (p <= 0.0f)
    {
        return 0.0f;
    }
    if (p >= r.D)
    {
        return r.T;
    }
    if (p <= r.p1)
    {
        return cbrtf(6.0f * p / r.J); // pha 1: p = J t^3 / 6 (p1 = 0 khi khong co jerk)
    }
    if (p <= r.p2)
    {
        // pha 2: p - p1 = v1 u + ap u^2 / 2 (dang on dinh so)
        float q = p - r.p1;
        return r.Tj + 2.0f * q / (r.v1 + sqrtf(r.v1 * r.v1 + 2.0f * r.ap * q));
    }
    // pha 3: voi w = T - t: v w - J w^3 / 6 = D - p. Newton tu ben trai, ham lom nen hoi tu don dieu
    float q = r.D - p;
    float w = q / r.v;
    for (int k = 0; k < 4; k++)
    {
        float f = r.v * w - r.J * w * w * w / 6.0f - q;
        float df = r.v - 0.5f * r.J * w * w;
        w -= f / df;
    }
    w = fminf(fmaxf(w, 0.0f), r.Tj);
    return r.T - w;
}

// Ca chuyen dong n xung: tang toc (up), chay deu, giam toc (dn)
struct SProfile
{
    long n;
    float v;        // toc do dinh dat duoc (xung/s)
    SRamp up, dn;
    double Dc;      // quang duong chay deu (xung)
    double T;       // tong thoi gian (s)
};

// Toc do dinh lon nhat <= vMax sao cho doan tang + giam toc vua trong n xung (chia doi 40 lan)
static void planProfile(SProfile &pf, long n, float vMax, float acc, float dec)
{
    SRamp up = makeRamp(vMax, acc);
    SRamp dn = makeRamp(vMax, dec);
    if (up.D + dn.D > (float)n)
    {
        float lo = 0.0f, hi = vMax;
        for (int k = 0; k < 40; k++)
        {
            float mid = 0.5f * (lo + hi);
            if (makeRamp(mid, acc).D + makeRamp(mid, dec).D <= (float)n)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }
        up = makeRamp(lo, acc);
        dn = makeRamp(lo, dec);
    }
    pf.n = n;
    pf.v = up.v;
    pf.up = up;
    pf.dn = dn;
    pf.Dc = (double)n - (double)up.D - (double)dn.D;
    if (pf.Dc < 0.0)
    {
        pf.Dc = 0.0;
    }
    pf.T = (double)up.T + pf.Dc / (double)pf.v + (double)dn.T;
}

// Thoi diem (s) khop dan dau di het p xung
static double profileTime(const SProfile &pf, double p)
{
    if (p <= (double)pf.up.D)
    {
        return (double)rampTime(pf.up, (float)p);
    }
    if (p <= (double)pf.up.D + pf.Dc)
    {
        return (double)pf.up.T + (p - (double)pf.up.D) / (double)pf.v;
    }
    return pf.T - (double)rampTime(pf.dn, (float)((double)pf.n - p));
}

// ==================================================
// DDA: MOT CHU KY CUA KHOP DAN DAU
// ==================================================
// Do rong xung STEP toi thieu cho khop phu (us). TB6600 can >= 2.2 us
static const uint32_t DDA_MIN_PULSE_US = 10UL;

// Chu ky s cua khop dan dau bat dau dung luc t0 (micros, lich tuyet doi nen khong troi thoi gian) va dai T us.
// Khop i co absD[i] xung tren maxD chu ky: xung thu k nam o x = (k + 0.5) * maxD / absD - 0.5 (don vi chu ky),
// tinh bang so nguyen: x - s = ((2k+1) maxD - absD - 2 absD s) / (2 absD). Khop dan dau len o dau chu ky,
// xuong sau T/2. Ham tra ve ngay khi cac xung cua chu ky nay xong (khong cho het chu ky), de ben goi
// tinh truoc thoi diem cua chu ky sau trong luc cho.
// sent[i] = so xung da phat cua khop i; jointSteps duoc cap nhat theo sgn[i].
static void ddaPeriod(uint32_t t0, uint32_t T, long s, long maxD, const long absD[NUM_MOTORS],
                      const int sgn[NUM_MOTORS], long sent[NUM_MOTORS])
{
    const uint32_t half = T / 2;

    bool fire[NUM_MOTORS];
    uint32_t onAt[NUM_MOTORS];
    uint32_t offAt[NUM_MOTORS];
    uint32_t hiAt[NUM_MOTORS];
    uint8_t state[NUM_MOTORS]; // 0 = cho len, 1 = dang cao, 2 = xong
    int pending = 0;

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        fire[i] = false;
        state[i] = 2;
        if (sent[i] >= absD[i])
        {
            continue;
        }
        const int64_t den = 2 * (int64_t)absD[i];
        const int64_t num = (2 * (int64_t)sent[i] + 1) * (int64_t)maxD - (int64_t)absD[i] - den * (int64_t)s;
        if (num >= den)
        {
            continue; // xung tiep theo cua khop nay nam o chu ky sau
        }
        uint32_t on = (num <= 0) ? 0UL : (uint32_t)(num * (int64_t)T / den);
        if (on + DDA_MIN_PULSE_US > T)
        {
            on = (T > DDA_MIN_PULSE_US) ? T - DDA_MIN_PULSE_US : 0UL;
        }
        uint32_t w = T - on;
        if (w > half)
        {
            w = half;
        }
        onAt[i] = on;
        offAt[i] = on + w;
        fire[i] = true;
        state[i] = 0;
        pending++;
    }

    while (pending > 0)
    {
        const long ts = (long)(micros() - t0);
        if (ts < 0)
        {
            continue; // chua toi dau chu ky
        }
        const uint32_t t = (uint32_t)ts;

        for (int i = 0; i < NUM_MOTORS; i++)
        {
            if (!fire[i])
            {
                continue;
            }
            if (state[i] == 0 && t >= onAt[i])
            {
                digitalWrite(JOINTS[i].pulPin, HIGH);
                hiAt[i] = t;
                state[i] = 1;
            }
            else if (state[i] == 1 && t >= offAt[i] && t - hiAt[i] >= DDA_MIN_PULSE_US)
            {
                digitalWrite(JOINTS[i].pulPin, LOW);
                jointSteps[i] += sgn[i];
                sent[i]++;
                state[i] = 2;
                fire[i] = false;
                pending--;
            }
        }
    }
}

// ==================================================
// QUAY 6 KHOP DONG THOI (DDA + S-curve)
// Khop nao can nhieu xung hon thi xung day hon; moi khop dung dung so xung can thiet,
// nen ca 6 khop den dich cung luc. Xung thu s cua khop dan dau phat khi profile di het s + 0.5 xung.
// Nhan S trong luc quay: dung ngay, vi tri dung theo so xung da phat
// ==================================================
bool moveToJointAnglesDeg(const double qDeg[NUM_MOTORS])
{
    return moveToJointAnglesDeg(qDeg, V_LIMIT_PPS, MOVE_ACCEL_PPS2, MOVE_ACCEL_PPS2);
}

bool moveToJointAnglesDeg(const double qDeg[NUM_MOTORS], float vMaxPps, float accPps2, float decPps2)
{
    moveAborted = false;

    float vMax = (vMaxPps >= 1.0f && vMaxPps <= V_LIMIT_PPS) ? vMaxPps : V_LIMIT_PPS;
    float acc = clampAccel(accPps2);
    float dec = clampAccel(decPps2);

    if (!motorsLocked)
    {
        Serial.println("Hay khoa driver truoc khi quay!");
        return false;
    }

    long target[NUM_MOTORS];
    long delta[NUM_MOTORS];
    long absDelta[NUM_MOTORS];
    long maxDelta = 0;

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        // Lam tron tu goc tuyet doi -> khong tich luy sai so theo tung lenh
        target[i] = (long)floor(qDeg[i] * JOINTS[i].pulsesPerDeg() + 0.5);
        delta[i] = target[i] - jointSteps[i];
        absDelta[i] = labs(delta[i]);

        if (absDelta[i] > maxDelta)
        {
            maxDelta = absDelta[i];
        }
    }

    if (maxDelta == 0)
    {
        Serial.println("Da o goc nay roi, khong can quay.");
        return true;
    }

    // Gioi han rieng cua tung khop -> tran cho khop dan dau (khop i chay absD / maxD lan khop dan dau)
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        if (absDelta[i] == 0)
        {
            continue;
        }
        const float k = (float)maxDelta / (float)absDelta[i];
        const float ppd = (float)JOINTS[i].pulsesPerDeg();
        if (JOINTS[i].vMaxDps > 0.0)
        {
            vMax = fminf(vMax, (float)JOINTS[i].vMaxDps * ppd * k);
        }
        if (JOINTS[i].aMaxDps2 > 0.0)
        {
            const float a = (float)JOINTS[i].aMaxDps2 * ppd * k;
            acc = (acc > 0.0f) ? fminf(acc, a) : a;
            dec = (dec > 0.0f) ? fminf(dec, a) : a;
        }
    }

    // Dat chieu quay cho cac khop se di chuyen
    int sgn[NUM_MOTORS];
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        sgn[i] = (delta[i] > 0) ? 1 : -1;
        if (absDelta[i] > 0)
        {
            setDir(i, sgn[i]);
        }
    }

    // Kich hoat driver
    digitalWrite(ENA_PIN, LOW);
    delayMicroseconds(10); // TB6600 can DIR on dinh truoc xung dau tien

    SProfile pf;
    planProfile(pf, maxDelta, vMax, acc, dec);

    // Moc thoi gian (us, tinh tu xung dau) cua chu ky k. Chu ky cuoi ket thuc o cuoi profile
    const double tFirst = profileTime(pf, 0.5);
    auto periodStartUs = [&](long k) -> uint32_t {
        double t = (k < maxDelta) ? profileTime(pf, (double)k + 0.5) : pf.T;
        return (uint32_t)((t - tFirst) * 1e6 + 0.5);
    };

    long sent[NUM_MOTORS] = {0};
    bool aborted = false;
    uint32_t offA = 0;
    uint32_t offB = periodStartUs(1);
    const uint32_t start = micros();

    for (long s = 0; s < maxDelta; s++)
    {
        if (stopRequested())
        {
            aborted = true;
            break;
        }

        if (offB < offA + 2 * DDA_MIN_PULSE_US)
        {
            offB = offA + 2 * DDA_MIN_PULSE_US;
        }
        ddaPeriod(start + offA, offB - offA, s, maxDelta, absDelta, sgn, sent);

        // Tinh truoc moc cua chu ky sau trong luc cho (khop dan dau da xuong o giua chu ky)
        offA = offB;
        offB = periodStartUs(s + 2);
    }

    // Giu dong co sau khi quay xong (ca khi bi dung)
    lockMotors();

    moveAborted = aborted;
    if (aborted)
    {
        Serial.println("Huy lenh: DUNG KHAN CAP (S), driver van khoa");
    }

    return true;
}

// ==================================================
// CHAY QUY DAO LIEN TUC (lenh TR)
// Doan k -> k+1 chay deu trong dtMs[k] ms, khong dung giua cac diem (giao dien da lam muot quy dao).
// Toc do khop bi gioi han boi STEP_HALF_PERIOD_US: neu can nhanh hon thi doan do cham hon ke hoach.
// Moc cac chu ky tinh tuyet doi tu dau doan nen khong cong don sai so lam tron.
// Trong luc chay, nhan ky tu S (hoac s) de dung ngay sau xung hien tai.
// ==================================================
static bool stopRequested()
{
    bool stop = false;

    while (Serial.available() > 0)
    {
        char c = (char)Serial.read();
        if (c == 'S' || c == 's')
        {
            stop = true;
        }
    }

    return stop;
}

bool runTrajectoryDeg(double qDeg[][NUM_MOTORS], const double dtMs[], int n, int &donePts)
{
    donePts = 0;

    if (!motorsLocked)
    {
        Serial.println("Hay khoa driver truoc khi quay!");
        return false;
    }

    digitalWrite(ENA_PIN, LOW);
    delayMicroseconds(10);

    uint32_t segStart = micros();

    for (int k = 0; k < n; k++)
    {
        long target[NUM_MOTORS];
        long absD[NUM_MOTORS];
        int dirSgn[NUM_MOTORS];
        long maxD = 0;

        for (int i = 0; i < NUM_MOTORS; i++)
        {
            target[i] = (long)floor(qDeg[k][i] * JOINTS[i].pulsesPerDeg() + 0.5);
            long d = target[i] - jointSteps[i];
            absD[i] = labs(d);
            dirSgn[i] = (d >= 0) ? 1 : -1;
            if (absD[i] > maxD)
            {
                maxD = absD[i];
            }
        }

        // Doan ket thuc dung luc ke hoach, hoac muon hon neu bi gioi han toc do
        uint32_t segEnd = segStart + (uint32_t)(dtMs[k] * 1000.0 + 0.5);

        if (maxD > 0)
        {
            // Dat chieu quay cho cac khop se di chuyen
            for (int i = 0; i < NUM_MOTORS; i++)
            {
                if (absD[i] > 0)
                {
                    setDir(i, dirSgn[i]);
                }
            }
            delayMicroseconds(10);

            // Moi chu ky dai P us (so thuc). Doan co maxD xung phai ket thuc dung luc segEnd
            double P = (dtMs[k] * 1000.0) / (double)maxD;
            if (P < 2.0 * STEP_HALF_PERIOD_US)
            {
                P = 2.0 * STEP_HALF_PERIOD_US;
            }

            long sent[NUM_MOTORS] = {0};
            uint32_t offA = 0;
            uint32_t offB = (uint32_t)(P + 0.5);

            for (long s = 0; s < maxD; s++)
            {
                if (stopRequested())
                {
                    return false; // dung ngay: jointSteps da khop voi xung da phat
                }

                ddaPeriod(segStart + offA, offB - offA, s, maxD, absD, dirSgn, sent);
                offA = offB;
                offB = (uint32_t)((double)(s + 2) * P + 0.5);
            }

            const uint32_t pulsesEnd = segStart + offA; // offA = maxD * P sau vong lap
            if ((long)(pulsesEnd - segEnd) > 0)
            {
                segEnd = pulsesEnd;
            }
        }

        // Cho het thoi gian doan (neu da toi som, hoac doan dung yen). Van nhan S trong luc cho
        while ((long)(micros() - segEnd) < 0)
        {
            if (stopRequested())
            {
                return false;
            }
        }

        // Doan sau bat dau dung moc segEnd; chi lay thoi diem hien tai neu da bi tre nhieu (> 2 ms)
        uint32_t now = micros();
        segStart = ((long)(now - segEnd) > 2000L) ? now : segEnd;
        donePts = k + 1;
    }

    return true;
}

// ==================================================
// CHE DO TAY CAM (lenh JG)
// Moi khop bam theo van toc dat (V) voi gia toc va jerk gioi han (S-curve), khong nhay toc do.
// Xung duoc phat bang bo tich luy pha: pha += v * dt, du 1 xung thi phat.
// Khop gan qMin / qMax tu ha toc do de dung kip; cham gioi han thi dung rieng khop do.
// X: giam toc ve 0 roi thoat. S: dung ngay (khan cap).
// ==================================================
static const unsigned long JOG_VEL_TIMEOUT_US = 300000UL; // khong co V trong 300 ms -> giam toc ve 0
static const unsigned long JOG_STATUS_US = 500000UL;      // in goc khop moi 0.5 s
static const unsigned long JOG_PULSE_US = 5UL;            // do rong xung STEP
static const unsigned long JOG_DIR_SETUP_US = 10UL;       // cho DIR on dinh truoc xung dau

// Doc "V v1 .. v6" (chuoi da viet hoa, da cat khoang trang). Tra ve false neu sai dinh dang.
static bool parseVelocityLine(const String &line, double v[NUM_MOTORS])
{
    int pos = 1, n = 0, len = line.length();

    while (n < NUM_MOTORS)
    {
        while (pos < len && line[pos] == ' ')
        {
            pos++;
        }
        if (pos >= len)
        {
            break;
        }
        int end = line.indexOf(' ', pos);
        if (end < 0)
        {
            end = len;
        }
        String tok = line.substring(pos, end);
        char *stop;
        double x = strtod(tok.c_str(), &stop);
        if (stop == tok.c_str() || *stop != '\0' || !isfinite(x))
        {
            return false; // dong V bi hong: bo qua, giu van toc cu (watchdog 300 ms lo phan con lai)
        }
        v[n++] = x;
        pos = end;
    }

    return n == NUM_MOTORS;
}

// Toc do lon nhat (xung/s) con dung kip trong dist xung: S-curve dung tu v mat v/2 * (v/a + Tr) xung
static float stopSpeedFor(float dist, float a)
{
    if (dist <= 0.0f)
    {
        return 0.0f;
    }
    if (a <= 0.0f)
    {
        return 1e9f; // khong ramp: dung ngay o gioi han
    }
    const float h = 0.5f * JERK_RISE_S;
    return a * (-h + sqrtf(h * h + 2.0f * dist / a));
}

// Bam van toc v toi tgt: gia toc a doi toi da jMax * dt, |a| <= aMax, va giam dan ve 0 khi gan dich
// (|a| <= can(2 jMax |e|)) nen khong vot. aMax <= 0: nhay ngay.
static void trackVelocity(float &v, float &a, float tgt, float aMax, float jMax, float dt)
{
    if (aMax <= 0.0f)
    {
        v = tgt;
        a = 0.0f;
        return;
    }
    const float e = tgt - v;
    if (e == 0.0f && a == 0.0f)
    {
        return;
    }
    float aDes = (jMax > 0.0f) ? fminf(aMax, sqrtf(2.0f * jMax * fabsf(e))) : aMax;
    if (e < 0.0f)
    {
        aDes = -aDes;
    }
    if (jMax > 0.0f)
    {
        float da = aDes - a;
        const float m = jMax * dt;
        if (da > m)
        {
            da = m;
        }
        else if (da < -m)
        {
            da = -m;
        }
        a += da;
    }
    else
    {
        a = aDes;
    }
    float vNew = v + a * dt;
    if ((e >= 0.0f && vNew >= tgt) || (e <= 0.0f && vNew <= tgt))
    {
        vNew = tgt;
        a = 0.0f;
    }
    v = vNew;
}

bool runJogMode()
{
    if (!motorsLocked)
    {
        Serial.println("Hay khoa driver truoc khi quay!");
        return false;
    }

    digitalWrite(ENA_PIN, LOW);
    Serial.println("Che do tay cam: san sang (V v1..v6 de dieu khien, X giam toc roi thoat, S dung ngay)");

    float vTgt[NUM_MOTORS], vCur[NUM_MOTORS], aCur[NUM_MOTORS], phase[NUM_MOTORS];
    float vCap[NUM_MOTORS], aCap[NUM_MOTORS], jCap[NUM_MOTORS];
    long minSteps[NUM_MOTORS], maxSteps[NUM_MOTORS];
    int dirSgn[NUM_MOTORS]; // chieu dang dat tren chan DIR, 0 = chua dat

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        const double ppd = JOINTS[i].pulsesPerDeg();
        vTgt[i] = vCur[i] = aCur[i] = phase[i] = 0.0f;
        vCap[i] = jointVCapPps(i);
        aCap[i] = jointACapPps2(i);
        jCap[i] = (aCap[i] > 0.0f && JERK_RISE_S > 0.0f) ? aCap[i] / JERK_RISE_S : 0.0f;
        maxSteps[i] = (long)floor(JOINTS[i].qMax * ppd + 1e-9);
        minSteps[i] = (long)ceil(JOINTS[i].qMin * ppd - 1e-9);
        dirSgn[i] = 0;
    }

    uint32_t now = micros();
    uint32_t lastUs = now;
    uint32_t lastVUs = now;
    uint32_t lastStatusUs = now;
    bool stopping = false;

    String buf;

    while (true)
    {
        // 1) Doc lenh. Doc tung ky tu de khong bi cho dong khi thieu xuong dong
        bool hardStop = false;
        while (Serial.available() > 0)
        {
            char c = (char)Serial.read();
            if (c == '\r')
            {
                continue;
            }
            if (c != '\n')
            {
                if (buf.length() < 80)
                {
                    buf += c;
                }
                continue;
            }

            buf.trim();
            buf.toUpperCase();
            if (buf == "S")
            {
                hardStop = true;
            }
            else if (buf == "X")
            {
                stopping = true;
            }
            else if (!stopping && buf.startsWith("V"))
            {
                double v[NUM_MOTORS];
                if (parseVelocityLine(buf, v))
                {
                    for (int i = 0; i < NUM_MOTORS; i++)
                    {
                        float p = (float)(v[i] * JOINTS[i].pulsesPerDeg());
                        vTgt[i] = fmaxf(-vCap[i], fminf(vCap[i], p));
                    }
                    lastVUs = micros();
                }
            }
            // Lenh khac trong che do nay bi bo qua
            buf = "";
        }
        if (hardStop)
        {
            break; // dung ngay o xung hien tai
        }

        // 2) Dang thoat (X) hoac mat lenh V: giam toc ve 0 (van o che do tay cam neu chua X)
        if (stopping || (long)(micros() - lastVUs) > (long)JOG_VEL_TIMEOUT_US)
        {
            for (int i = 0; i < NUM_MOTORS; i++)
            {
                vTgt[i] = 0.0f;
            }
        }

        // 3) Cap nhat van toc va phat xung
        now = micros();
        float dt = (float)(uint32_t)(now - lastUs) * 1e-6f;
        lastUs = now;
        if (dt > 0.01f)
        {
            dt = 0.01f; // vong lap bi cham bat thuong: khong de van toc nhay
        }

        bool moving = false;
        for (int i = 0; i < NUM_MOTORS; i++)
        {
            // Gan gioi han: ha toc do dat de dung kip
            float tgt = vTgt[i];
            if (tgt > 0.0f)
            {
                tgt = fminf(tgt, stopSpeedFor((float)(maxSteps[i] - jointSteps[i]), aCap[i]));
            }
            else if (tgt < 0.0f)
            {
                tgt = fmaxf(tgt, -stopSpeedFor((float)(jointSteps[i] - minSteps[i]), aCap[i]));
            }

            trackVelocity(vCur[i], aCur[i], tgt, aCap[i], jCap[i], dt);
            if (vCur[i] != 0.0f || aCur[i] != 0.0f)
            {
                moving = true;
            }

            phase[i] += vCur[i] * dt;
            if (phase[i] < 1.0f && phase[i] > -1.0f)
            {
                continue;
            }

            const int sgn = (phase[i] > 0.0f) ? 1 : -1;

            // Da o gioi han theo chieu nay: khong phat xung, khop khac van chay
            if ((sgn > 0 && jointSteps[i] >= maxSteps[i]) || (sgn < 0 && jointSteps[i] <= minSteps[i]))
            {
                vCur[i] = aCur[i] = phase[i] = 0.0f;
                continue;
            }

            if (dirSgn[i] != sgn)
            {
                setDir(i, sgn);
                dirSgn[i] = sgn;
                delayMicroseconds(JOG_DIR_SETUP_US);
            }

            digitalWrite(JOINTS[i].pulPin, HIGH);
            delayMicroseconds(JOG_PULSE_US);
            digitalWrite(JOINTS[i].pulPin, LOW);
            jointSteps[i] += sgn;
            phase[i] -= (float)sgn;
            if (phase[i] >= 1.0f || phase[i] <= -1.0f)
            {
                phase[i] = 0.0f; // khong phat don xung bu sau khi vong lap bi tre
            }
        }

        if (stopping && !moving)
        {
            break; // X: da dung han
        }

        // 4) In goc khop dinh ky (mot dong ngan, de giao dien cap nhat)
        now = micros();
        if (now - lastStatusUs >= JOG_STATUS_US)
        {
            lastStatusUs = now;
            double q[NUM_MOTORS];
            getJointAnglesDeg(q);
            Serial.printf("Goc khop (do): q1=%.2f q2=%.2f q3=%.2f q4=%.2f q5=%.2f q6=%.2f\n",
                          q[0], q[1], q[2], q[3], q[4], q[5]);
        }
    }

    // Thoat: xung da phat xong, driver van khoa (ENA LOW)
    return true;
}

// ==================================================
// VE HOME (lenh HOME): tim cam bien Hall cua khop 1..HALL_COUNT
// ==================================================
static bool hallTriggered(int i)
{
    return digitalRead(HALL_PIN[i]) == HALL_ACTIVE_LEVEL;
}

// Mot xung cho khop i theo chieu sgn, nua chu ky halfUs; cap nhat jointSteps
static void pulseJoint(int i, int sgn, unsigned long halfUs)
{
    setDir(i, sgn);
    delayMicroseconds(10);

    digitalWrite(JOINTS[i].pulPin, HIGH);
    delayMicroseconds(halfUs);
    digitalWrite(JOINTS[i].pulPin, LOW);
    delayMicroseconds(halfUs);

    jointSteps[i] += sgn;
}

// Toc do (xung/s) -> nua chu ky (us), khong nhanh hon STEP_HALF_PERIOD_US
static unsigned long halfUsFor(float v)
{
    if (v < 1.0f)
    {
        v = 1.0f;
    }
    unsigned long half = (unsigned long)(5e5f / v);
    return (half < STEP_HALF_PERIOD_US) ? STEP_HALF_PERIOD_US : half;
}

// Ket qua tim HOME cho mot khop
enum HomeResult
{
    HOME_OK,
    HOME_ABORTED,       // bi S
    HOME_STUCK_INSIDE,  // buoc 1: khong ra khoi vung tu duoc
    HOME_NOT_FOUND,     // buoc 2: khong gap vung tu
    HOME_ZONE_TOO_WIDE  // buoc 3: khong ra khoi vung tu duoc
};

// Quay khop i theo chieu sgn, toi da maxSteps xung, den khi hallTriggered(i) == want, o toc do khong doi.
// Tra ve HOME_OK khi dat, HOME_ABORTED neu co S, failCode neu het maxSteps.
static HomeResult stepUntilHall(int i, int sgn, bool want, long maxSteps,
                                unsigned long halfUs, HomeResult failCode)
{
    for (long n = 0; hallTriggered(i) != want; n++)
    {
        if (stopRequested())
        {
            return HOME_ABORTED;
        }
        if (n >= maxSteps)
        {
            return failCode;
        }
        pulseJoint(i, sgn, halfUs);
    }
    return HOME_OK;
}

// Nhu stepUntilHall nhung toc do doi tu v (xung/s) sang vTo theo S-curve roi giu vTo.
// v duoc cap nhat thanh toc do luc dung. Vi tri mep vung tu dem theo xung nen khong phu thuoc toc do.
static HomeResult stepUntilHallRamp(int i, int sgn, bool want, long maxSteps,
                                    float &v, float vTo, HomeResult failCode)
{
    const float v0 = v;
    const SRamp r = makeRamp(fabsf(vTo - v0), jointACapPps2(i));
    const float dir = (vTo >= v0) ? 1.0f : -1.0f;
    float t = 0.0f;

    for (long n = 0; hallTriggered(i) != want; n++)
    {
        if (stopRequested())
        {
            return HOME_ABORTED;
        }
        if (n >= maxSteps)
        {
            return failCode;
        }
        v = v0 + dir * rampVel(r, t);
        const unsigned long half = halfUsFor(v);
        pulseJoint(i, sgn, half);
        t += 2e-6f * (float)half;
    }
    return HOME_OK;
}

// Doi toc do tu v ve vTo theo S-curve, cung chieu sgn, khong xet cam bien. false neu bi S
static bool rampJointTo(int i, int sgn, float &v, float vTo)
{
    const float v0 = v;
    const SRamp r = makeRamp(fabsf(vTo - v0), jointACapPps2(i));
    const float dir = (vTo >= v0) ? 1.0f : -1.0f;

    for (float t = 0.0f; t < r.T;)
    {
        if (stopRequested())
        {
            return false;
        }
        v = v0 + dir * rampVel(r, t);
        const unsigned long half = halfUsFor(v);
        pulseJoint(i, sgn, half);
        t += 2e-6f * (float)half;
    }
    v = vTo;
    return true;
}

// Ve HOME cho khop i theo 6 buoc (xem config.h). zoneDeg = be rong vung tu do duoc (do).
static HomeResult homeOneJoint(int i, int homeDir, double &zoneDeg)
{
    const double ppd = JOINTS[i].pulsesPerDeg();
    const int dir = (homeDir > 0) ? 1 : -1;
    const long zoneMax = (long)ceil(HOME_ZONE_MAX_DEG * ppd);
    const long searchMax = (long)ceil((JOINTS[i].qMax - JOINTS[i].qMin) * ppd);
    const unsigned long fastUs = (HOME_FAST_HALF_US > STEP_HALF_PERIOD_US) ? HOME_FAST_HALF_US : STEP_HALF_PERIOD_US;
    const unsigned long slowUs = (HOME_SLOW_HALF_US > STEP_HALF_PERIOD_US) ? HOME_SLOW_HALF_US : STEP_HALF_PERIOD_US;
    const float vSlow = 5e5f / (float)slowUs;
    const float vFast = fminf(5e5f / (float)fastUs, jointVCapPps(i));

    HomeResult r;

    // 1) Dang trong vung tu: quay nguoc HOME_DIR ra khoi vung (cham, toc do khong doi)
    r = stepUntilHall(i, -dir, false, zoneMax, slowUs, HOME_STUCK_INSIDE);
    if (r != HOME_OK)
    {
        return r;
    }

    // 2) Quay theo HOME_DIR, tang toc mem tu vSlow len vFast, den khi vao vung tu, ghi enter
    float v = vSlow;
    r = stepUntilHallRamp(i, dir, true, searchMax, v, vFast, HOME_NOT_FOUND);
    if (r != HOME_OK)
    {
        return r;
    }
    const long enter = jointSteps[i];

    // 3) Quay tiep cung chieu, giam toc mem ve vSlow, den khi ra khoi vung tu, ghi exit
    r = stepUntilHallRamp(i, dir, false, zoneMax, v, vSlow, HOME_ZONE_TOO_WIDE);
    if (r != HOME_OK)
    {
        return r;
    }
    const long exitPos = jointSteps[i];

    // Vung tu hep: ra khoi vung khi chua giam het toc -> giam tiep (cung chieu) roi moi quay lai
    if (!rampJointTo(i, dir, v, vSlow))
    {
        return HOME_ABORTED;
    }

    // 4) Tam vung tu
    const long center = (enter + exitPos) / 2;
    zoneDeg = labs(exitPos - enter) / ppd;

    // 5) Quay nguoc ve tam (so xung da biet), roi dat bo dem = 0
    while (jointSteps[i] != center)
    {
        if (stopRequested())
        {
            return HOME_ABORTED;
        }
        pulseJoint(i, (center > jointSteps[i]) ? 1 : -1, slowUs);
    }
    jointSteps[i] = 0;

    return HOME_OK;
}

bool homeAllJoints(const int homeDir[HALL_COUNT])
{
    moveAborted = false;

    if (!motorsLocked)
    {
        Serial.println("Hay khoa driver truoc khi quay!");
        return false;
    }

    Serial.printf("HOME: tim cam bien cho khop 1..%d (khop 6 khong co cam bien, giu nguyen)\n", HALL_COUNT);

    digitalWrite(ENA_PIN, LOW);
    delayMicroseconds(10);

    for (int i = 0; i < HALL_COUNT; i++)
    {
        Serial.printf("HOME khop %d: dang tim cam bien (chieu %c)\n", i + 1, (homeDir[i] > 0) ? '+' : '-');

        double zoneDeg = 0.0;
        HomeResult r = homeOneJoint(i, homeDir[i], zoneDeg);

        if (r != HOME_OK)
        {
            lockMotors();
            switch (r)
            {
            case HOME_ABORTED:
                moveAborted = true;
                Serial.printf("Huy lenh HOME: DUNG KHAN CAP (S) o khop %d, driver van khoa\n", i + 1);
                break;
            case HOME_STUCK_INSIDE:
                Serial.printf("Huy lenh HOME: khop %d khong ra khoi vung tu sau %.0f do (kiem tra cam bien)\n",
                              i + 1, HOME_ZONE_MAX_DEG);
                break;
            case HOME_NOT_FOUND:
                Serial.printf("Huy lenh HOME: khop %d khong gap vung tu sau %.0f do (kiem tra cam bien / HOME_DIR)\n",
                              i + 1, JOINTS[i].qMax - JOINTS[i].qMin);
                break;
            default:
                Serial.printf("Huy lenh HOME: khop %d vung tu rong hon %.0f do (kiem tra nam cham)\n",
                              i + 1, HOME_ZONE_MAX_DEG);
                break;
            }
            return false;
        }

        Serial.printf("HOME khop %d xong: vung tu rong %.2f do, goc = 0 tai tam\n", i + 1, zoneDeg);
    }

    lockMotors();
    return true;
}
