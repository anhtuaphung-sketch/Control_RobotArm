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

// Toc do toi da cua khop dan dau (xung/s)
static const float V_LIMIT_PPS = 1e6f / (2.0f * (float)STEP_HALF_PERIOD_US);

// Nua chu ky xung (us) cho xung thu s (0-based) cua doan co n xung o khop dan dau.
// Hinh thang: tang toc theo can(2 * acc * s), giam toc theo dec, tran o vMax. acc / dec <= 0: khong ramp.
static unsigned long rampHalfUs(long s, long n, float vMax, float acc, float dec)
{
    float v = vMax;

    if (acc > 0.0f)
    {
        v = fminf(v, sqrtf(2.0f * acc * ((float)s + 0.5f)));
    }
    if (dec > 0.0f)
    {
        v = fminf(v, sqrtf(2.0f * dec * ((float)(n - s) - 0.5f)));
    }

    unsigned long half = (unsigned long)(1e6f / (2.0f * v));
    return (half < STEP_HALF_PERIOD_US) ? STEP_HALF_PERIOD_US : half;
}

// Gia toc yeu cau khong duoc vuot MOVE_ACCEL_PPS2 (muc da thu tren may)
static float clampAccel(float a)
{
    if (MOVE_ACCEL_PPS2 > 0.0f && !(a > 0.0f && a <= MOVE_ACCEL_PPS2))
    {
        return MOVE_ACCEL_PPS2;
    }
    return a;
}

bool moveToJointAnglesDeg(const double qDeg[NUM_MOTORS])
{
    return moveToJointAnglesDeg(qDeg, V_LIMIT_PPS, MOVE_ACCEL_PPS2, MOVE_ACCEL_PPS2);
}

// ==================================================
// QUAY 6 KHOP DONG THOI (thuat toan DDA + ramp hinh thang)
// Khop nao can nhieu xung hon thi xung day hon; moi khop
// dung dung so xung can thiet, nen ca 6 khop den dich cung luc.
// Nhan S trong luc quay: dung ngay, vi tri dung theo so xung da phat
// ==================================================
bool moveToJointAnglesDeg(const double qDeg[NUM_MOTORS], float vMaxPps, float accPps2, float decPps2)
{
    moveAborted = false;

    const float vMax = (vMaxPps >= 1.0f && vMaxPps <= V_LIMIT_PPS) ? vMaxPps : V_LIMIT_PPS;
    const float acc = clampAccel(accPps2);
    const float dec = clampAccel(decPps2);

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

    // Dat chieu quay cho cac khop se di chuyen
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        if (absDelta[i] > 0)
        {
            bool positive = delta[i] > 0;
            int level = positive ? JOINTS[i].dirPositiveLevel
                                 : (JOINTS[i].dirPositiveLevel == HIGH ? LOW : HIGH);
            digitalWrite(JOINTS[i].dirPin, level);
        }
    }

    // Kich hoat driver
    digitalWrite(ENA_PIN, LOW);
    delayMicroseconds(10); // TB6600 can DIR on dinh truoc xung dau tien

    long err[NUM_MOTORS] = {0};
    bool stepNow[NUM_MOTORS];

    bool aborted = false;

    for (long s = 0; s < maxDelta; s++)
    {
        if (stopRequested())
        {
            aborted = true;
            break;
        }

        unsigned long half = rampHalfUs(s, maxDelta, vMax, acc, dec);

        for (int i = 0; i < NUM_MOTORS; i++)
        {
            stepNow[i] = false;

            if (absDelta[i] == 0)
            {
                continue;
            }

            err[i] += absDelta[i];
            if (err[i] >= maxDelta)
            {
                err[i] -= maxDelta;
                stepNow[i] = true;
                digitalWrite(JOINTS[i].pulPin, HIGH);
            }
        }

        delayMicroseconds(half);

        for (int i = 0; i < NUM_MOTORS; i++)
        {
            if (stepNow[i])
            {
                digitalWrite(JOINTS[i].pulPin, LOW);
                jointSteps[i] += (delta[i] > 0) ? 1 : -1;
            }
        }

        delayMicroseconds(half);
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
// Doan k -> k+1 chay trong dtMs[k] ms, khong dung giua cac diem.
// Toc do khop bi gioi han boi STEP_HALF_PERIOD_US: neu can nhanh hon thi doan do cham hon ke hoach.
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

    unsigned long segStart = micros();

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

        unsigned long segEnd = segStart + (unsigned long)(dtMs[k] * 1000.0);

        if (maxD > 0)
        {
            // Dat chieu quay cho cac khop se di chuyen
            for (int i = 0; i < NUM_MOTORS; i++)
            {
                if (absD[i] > 0)
                {
                    bool positive = dirSgn[i] > 0;
                    int level = positive ? JOINTS[i].dirPositiveLevel
                                         : (JOINTS[i].dirPositiveLevel == HIGH ? LOW : HIGH);
                    digitalWrite(JOINTS[i].dirPin, level);
                }
            }
            delayMicroseconds(10);

            // Moi xung = 2 * half. Doan co maxD xung phai ket thuc dung luc segEnd
            double halfUs = (dtMs[k] * 1000.0) / (2.0 * (double)maxD);
            if (halfUs < STEP_HALF_PERIOD_US)
            {
                halfUs = STEP_HALF_PERIOD_US;
            }
            unsigned long half = (unsigned long)halfUs;

            long err[NUM_MOTORS] = {0};
            bool stepNow[NUM_MOTORS];

            for (long s = 0; s < maxD; s++)
            {
                if (stopRequested())
                {
                    return false; // dung ngay: jointSteps da khop voi xung da phat
                }

                for (int i = 0; i < NUM_MOTORS; i++)
                {
                    stepNow[i] = false;
                    if (absD[i] == 0)
                    {
                        continue;
                    }
                    err[i] += absD[i];
                    if (err[i] >= maxD)
                    {
                        err[i] -= maxD;
                        stepNow[i] = true;
                        digitalWrite(JOINTS[i].pulPin, HIGH);
                    }
                }

                delayMicroseconds(half);

                for (int i = 0; i < NUM_MOTORS; i++)
                {
                    if (stepNow[i])
                    {
                        digitalWrite(JOINTS[i].pulPin, LOW);
                        jointSteps[i] += dirSgn[i];
                    }
                }

                delayMicroseconds(half);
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

        unsigned long now = micros();
        segStart = ((long)(now - segEnd) > 0) ? now : segEnd;
        donePts = k + 1;
    }

    return true;
}

// ==================================================
// CHE DO TAY CAM (lenh JG)
// Moi khop co chu ky xung rieng = 1 / (|v| * xung/do). Chu ky toi thieu = 2 * STEP_HALF_PERIOD_US.
// Khop cham qMin/qMax thi dung rieng khop do, cac khop khac van chay.
// ==================================================
static const unsigned long JOG_VEL_TIMEOUT_US = 300000UL; // khong co V trong 300 ms -> dung het khop
static const unsigned long JOG_STATUS_US = 500000UL;      // in goc khop moi 0.5 s
static const unsigned long JOG_PULSE_US = 5UL;            // do rong xung STEP
static const unsigned long JOG_DIR_SETUP_US = 10UL;       // cho DIR on dinh truoc xung dau
static const unsigned long JOG_MIN_INTERVAL_US = 2UL * STEP_HALF_PERIOD_US;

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

bool runJogMode()
{
    if (!motorsLocked)
    {
        Serial.println("Hay khoa driver truoc khi quay!");
        return false;
    }

    digitalWrite(ENA_PIN, LOW);
    Serial.println("Che do tay cam: san sang (V v1..v6 de dieu khien, S de thoat)");

    double vel[NUM_MOTORS] = {0};
    int dirSgn[NUM_MOTORS] = {0}; // chieu dang dat tren chan DIR, 0 = chua dat
    unsigned long nextUs[NUM_MOTORS];
    unsigned long now = micros();
    unsigned long lastVUs = now;
    unsigned long lastStatusUs = now;
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        nextUs[i] = now;
    }

    String buf;

    while (true)
    {
        // 1) Doc lenh. Doc tung ky tu de khong bi cho dong khi thieu xuong dong
        bool exitReq = false;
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
            if (buf == "S" || buf == "X")
            {
                exitReq = true;
            }
            else if (buf.startsWith("V"))
            {
                double v[NUM_MOTORS];
                if (parseVelocityLine(buf, v))
                {
                    for (int i = 0; i < NUM_MOTORS; i++)
                    {
                        vel[i] = v[i];
                    }
                    lastVUs = micros();
                }
            }
            // Lenh khac trong che do nay bi bo qua
            buf = "";
        }
        if (exitReq)
        {
            break;
        }

        // 2) Watchdog: mat lenh V thi dung het khop (van o che do tay cam)
        if ((long)(micros() - lastVUs) > (long)JOG_VEL_TIMEOUT_US)
        {
            for (int i = 0; i < NUM_MOTORS; i++)
            {
                vel[i] = 0.0;
            }
        }

        // 3) Phat xung cho cac khop den luot
        for (int i = 0; i < NUM_MOTORS; i++)
        {
            if (vel[i] == 0.0)
            {
                continue;
            }
            if ((long)(micros() - nextUs[i]) < 0)
            {
                continue;
            }

            double ppd = JOINTS[i].pulsesPerDeg();
            int sgn = (vel[i] > 0) ? 1 : -1;
            long maxSteps = (long)floor(JOINTS[i].qMax * ppd + 1e-9);
            long minSteps = (long)ceil(JOINTS[i].qMin * ppd - 1e-9);

            // Dang o gioi han theo chieu nay: khong phat xung, khop khac van chay
            if ((sgn > 0 && jointSteps[i] >= maxSteps) || (sgn < 0 && jointSteps[i] <= minSteps))
            {
                nextUs[i] = micros();
                continue;
            }

            if (dirSgn[i] != sgn)
            {
                bool positive = sgn > 0;
                int level = positive ? JOINTS[i].dirPositiveLevel
                                     : (JOINTS[i].dirPositiveLevel == HIGH ? LOW : HIGH);
                digitalWrite(JOINTS[i].dirPin, level);
                dirSgn[i] = sgn;
                delayMicroseconds(JOG_DIR_SETUP_US);
            }

            digitalWrite(JOINTS[i].pulPin, HIGH);
            delayMicroseconds(JOG_PULSE_US);
            digitalWrite(JOINTS[i].pulPin, LOW);
            jointSteps[i] += sgn;

            double intervalD = 1e6 / (fabs(vel[i]) * ppd);
            unsigned long interval = (intervalD < (double)JOG_MIN_INTERVAL_US)
                                         ? JOG_MIN_INTERVAL_US
                                         : (unsigned long)intervalD;
            nextUs[i] += interval;
            unsigned long t = micros();
            if ((long)(t - nextUs[i]) > (long)interval)
            {
                nextUs[i] = t; // tre qua: khong bu lai, tranh chay vot
            }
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
