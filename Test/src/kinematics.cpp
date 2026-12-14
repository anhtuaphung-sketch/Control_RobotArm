#include <math.h>
#include "kinematics.h"

// ==================================================
// THAM SO DH MODIFIED (bang Table 1 trong DH.pdf)
// Hang i: a(i-1), alpha(i-1), d_i, offset cua theta_i
// theta_i = q_i + offset. Chi khop 2 co offset +90 do.
// ==================================================
static const double DH_A[NUM_MOTORS]                = {0.0, 0.0, DH_L1, 0.0, 0.0, 0.0};
static const double DH_ALPHA_DEG[NUM_MOTORS]        = {0.0, 90.0, 0.0, 90.0, -90.0, 90.0};
static const double DH_D[NUM_MOTORS]                = {DH_L0, 0.0, -DH_D0, DH_L2, 0.0, 0.0};
static const double DH_THETA_OFFSET_DEG[NUM_MOTORS] = {0.0, 90.0, 0.0, 0.0, 0.0, 0.0};

static const double PI_D = 3.14159265358979323846;

struct Mat4
{
    double m[4][4];
};

static Mat4 matIdentity()
{
    Mat4 r = {{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}};
    return r;
}

static Mat4 matMul(const Mat4 &A, const Mat4 &B)
{
    Mat4 C;
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            C.m[i][j] = 0;
            for (int k = 0; k < 4; k++)
            {
                C.m[i][j] += A.m[i][k] * B.m[k][j];
            }
        }
    }
    return C;
}

// Ma tran bien doi DH modified: i-1 T i
// [ct, -st, 0, a; st*ca, ct*ca, -sa, -sa*d; st*sa, ct*sa, ca, ca*d; 0 0 0 1]
static Mat4 dhTransform(double a, double alphaRad, double d, double thetaRad)
{
    double ct = cos(thetaRad), st = sin(thetaRad);
    double ca = cos(alphaRad), sa = sin(alphaRad);

    Mat4 T;
    T.m[0][0] = ct;      T.m[0][1] = -st;     T.m[0][2] = 0;   T.m[0][3] = a;
    T.m[1][0] = st * ca; T.m[1][1] = ct * ca; T.m[1][2] = -sa; T.m[1][3] = -sa * d;
    T.m[2][0] = st * sa; T.m[2][1] = ct * sa; T.m[2][2] = ca;  T.m[2][3] = ca * d;
    T.m[3][0] = 0;       T.m[3][1] = 0;       T.m[3][2] = 0;   T.m[3][3] = 1;
    return T;
}

// Tich n ma tran DH dau tien: 0 T n (qDeg la goc khop, do)
static Mat4 chainT(const double qDeg[NUM_MOTORS], int n)
{
    Mat4 T = matIdentity();

    for (int i = 0; i < n; i++)
    {
        double alphaRad = DH_ALPHA_DEG[i] * PI_D / 180.0;
        double thetaRad = (qDeg[i] + DH_THETA_OFFSET_DEG[i]) * PI_D / 180.0;
        T = matMul(T, dhTransform(DH_A[i], alphaRad, DH_D[i], thetaRad));
    }
    return T;
}

void forwardKinematics(const double qDeg[NUM_MOTORS], double pos[3], double R[3][3])
{
    Mat4 T = chainT(qDeg, NUM_MOTORS);

    // Dau cong tac = goc khung 6 + L3 * truc z6 (cot thu 3 cua T)
    for (int k = 0; k < 3; k++)
    {
        pos[k] = T.m[k][3] + DH_L3 * T.m[k][2];

        for (int j = 0; j < 3; j++)
        {
            R[k][j] = T.m[k][j];
        }
    }
}

// ==================================================
// DONG HOC NGHICH
//
// 1) Tam co tay: khung 4, 5, 6 co cung goc (a = 0, d5 = d6 = 0).
//    W = P - L3 * z6. W chi phu thuoc q1, q2, q3.
// 2) q1: W = (r*c1 - D0*s1, r*s1 + D0*c1, L0 + L1*c2 + L2*s23)
//    voi r = L2*c23 - L1*s2. Suy ra r = +-sqrt(Wx^2+Wy^2-D0^2), q1 = psi - atan2(D0, r).
// 3) q2, q3: bai toan 2 khau phang, p = (r, Wz - L0) = L1*e^(i*phi1) + L2*e^(i*phi2),
//    phi1 = q2 + 90, phi2 = q2 + q3. Co 2 nghiem (khuyu len / xuong).
// 4) Co tay: R36 = Rx(90) Rz(q4) Ry(q5) Rz(q6). M = Rx(-90) R03^T R06 = Rz(q4) Ry(q5) Rz(q6)
//    (ZYZ Euler). Co 2 nghiem (q5 duong / am). Tai q5 = 0 (ky di) giu q4 hien tai, tinh q6.
// 5) Tat ca nghiem (toi da 8): moi goc chon ban goc (+-360) trong gioi han, gan goc hien tai nhat.
//    Chon nghiem co tong |dq| nho nhat. Kiem tra lai bang FK.
// Vector x6 (quay quanh tiep can) lay tu tu the hien tai: cot 1 cua R hien tai, chieu lai vuong goc
// voi tiep can. Nhu vay IK(FK(q)) tra ve dung q, khong gay xoay khop 6.
// ==================================================

static double toDeg(double rad)
{
    return rad * 180.0 / PI_D;
}

// Dua goc ve khoang [-180, 180)
static double wrap180(double d)
{
    return (d + 180.0) - 360.0 * floor((d + 180.0) / 360.0) - 180.0;
}

// Chon goc tuong duong (d + k*360) nam trong gioi han khop i, gan goc hien tai nhat
static bool pickInLimits(int i, double d, double qCur, double &out)
{
    double base = wrap180(d);
    bool found = false;
    double best = 0.0;

    for (int k = -2; k <= 2; k++)
    {
        double v = base + 360.0 * k;
        if (v < JOINTS[i].qMin - 1e-9 || v > JOINTS[i].qMax + 1e-9)
        {
            continue;
        }
        if (!found || fabs(v - qCur) < fabs(best - qCur))
        {
            best = v;
            found = true;
        }
    }

    out = best;
    return found;
}

IkResult inverseKinematics(const double pos[3], const double approach[3],
                           const double qCurDeg[NUM_MOTORS], double qOutDeg[NUM_MOTORS])
{
    // --- Tiep can z6 (chuan hoa)
    double na = sqrt(approach[0] * approach[0] + approach[1] * approach[1] + approach[2] * approach[2]);
    if (na < 1e-9)
    {
        return IK_BAD_APPROACH;
    }
    double a[3] = {approach[0] / na, approach[1] / na, approach[2] / na};

    // --- Tam co tay W
    double W[3];
    for (int k = 0; k < 3; k++)
    {
        W[k] = pos[k] - DH_L3 * a[k];
    }

    // --- R06 = [x6 y6 z6], z6 = a, y6 = z6 x x6
    // x6 lay tu tu the hien tai (cot 1 cua R hien tai), de IK(FK(q)) khong lam khop xoay
    // Neu cot 1 gan song song voi a thi dung cot 2
    double pCur[3];
    double RCur[3][3];
    forwardKinematics(qCurDeg, pCur, RCur);

    int refCol = 0;
    double dp = RCur[0][0] * a[0] + RCur[1][0] * a[1] + RCur[2][0] * a[2];
    if (fabs(dp) > 0.99)
    {
        refCol = 1;
        dp = RCur[0][1] * a[0] + RCur[1][1] * a[1] + RCur[2][1] * a[2];
    }
    double ref[3] = {RCur[0][refCol], RCur[1][refCol], RCur[2][refCol]};
    double x6[3];
    for (int k = 0; k < 3; k++)
    {
        x6[k] = ref[k] - dp * a[k];
    }
    double nx = sqrt(x6[0] * x6[0] + x6[1] * x6[1] + x6[2] * x6[2]);
    for (int k = 0; k < 3; k++)
    {
        x6[k] /= nx;
    }
    double y6[3] = {a[1] * x6[2] - a[2] * x6[1],
                    a[2] * x6[0] - a[0] * x6[2],
                    a[0] * x6[1] - a[1] * x6[0]};

    double R06[3][3];
    for (int r = 0; r < 3; r++)
    {
        R06[r][0] = x6[r];
        R06[r][1] = y6[r];
        R06[r][2] = a[r];
    }

    // --- q1 (2 nghiem)
    double rho2 = W[0] * W[0] + W[1] * W[1];
    double d0sq = DH_D0 * DH_D0;
    if (rho2 < d0sq - 1e-9)
    {
        return IK_OUT_OF_RADIUS;
    }
    double rr = sqrt(rho2 > d0sq ? rho2 - d0sq : 0.0);
    double psi = atan2(W[1], W[0]);
    double h = W[2] - DH_L0;

    // Toi da 8 nghiem: 2 (q1) x 2 (khuyu) x 2 (co tay)
    double cand[8][6];
    int nc = 0;
    bool reach = false;

    for (int s1 = 1; s1 >= -1; s1 -= 2)
    {
        double r = s1 * rr;
        double q1 = psi - atan2(DH_D0, r);

        // --- q2, q3 (2 khau phang)
        double Dn = (r * r + h * h - DH_L1 * DH_L1 - DH_L2 * DH_L2) / (2.0 * DH_L1 * DH_L2);
        if (fabs(Dn) > 1.0 + 1e-9)
        {
            continue;
        }
        if (Dn > 1.0)
        {
            Dn = 1.0;
        }
        if (Dn < -1.0)
        {
            Dn = -1.0;
        }
        reach = true;

        for (int s3 = 1; s3 >= -1; s3 -= 2)
        {
            double dl = s3 * acos(Dn);                       // dl = q3 - 90 (rad)
            double phi1 = atan2(h, r) - atan2(DH_L2 * sin(dl), DH_L1 + DH_L2 * cos(dl));
            double q2 = phi1 - PI_D / 2.0;                    // rad
            double q3 = dl + PI_D / 2.0;                      // rad

            // R03 tu 3 khop dau
            double qTmp[NUM_MOTORS] = {toDeg(q1), toDeg(q2), toDeg(q3), 0, 0, 0};
            Mat4 T03 = chainT(qTmp, 3);
            double R03[3][3];
            for (int r2 = 0; r2 < 3; r2++)
            {
                for (int c = 0; c < 3; c++)
                {
                    R03[r2][c] = T03.m[r2][c];
                }
            }

            // N = R03^T * R06
            double N[3][3];
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    N[i][j] = 0;
                    for (int k = 0; k < 3; k++)
                    {
                        N[i][j] += R03[k][i] * R06[k][j];
                    }
                }
            }

            // M = Rx(-90) * N = Rz(q4) Ry(q5) Rz(q6)
            double M[3][3];
            for (int j = 0; j < 3; j++)
            {
                M[0][j] = N[0][j];
                M[1][j] = N[2][j];
                M[2][j] = -N[1][j];
            }

            double c5 = M[2][2];
            double sq = sqrt(M[0][2] * M[0][2] + M[1][2] * M[1][2]);

            if (sq < 1e-6)
            {
                // Ky di co tay: q5 = 0 (c5 > 0). Giu q4 hien tai, chi xac dinh q4 + q6
                if (c5 <= 0)
                {
                    continue; // q5 = 180 nam ngoai gioi han khop 5
                }
                double q4d = qCurDeg[3];
                double q6d = toDeg(atan2(M[1][0], M[0][0])) - q4d;
                cand[nc][0] = toDeg(q1);
                cand[nc][1] = toDeg(q2);
                cand[nc][2] = toDeg(q3);
                cand[nc][3] = q4d;
                cand[nc][4] = 0.0;
                cand[nc][5] = q6d;
                nc++;
            }
            else
            {
                for (int w = 1; w >= -1; w -= 2)
                {
                    double s5 = w * sq;
                    double sg = (s5 > 0) ? 1.0 : -1.0;
                    cand[nc][0] = toDeg(q1);
                    cand[nc][1] = toDeg(q2);
                    cand[nc][2] = toDeg(q3);
                    cand[nc][3] = toDeg(atan2(sg * M[1][2], sg * M[0][2]));
                    cand[nc][4] = toDeg(atan2(s5, c5));
                    cand[nc][5] = toDeg(atan2(sg * M[2][1], -sg * M[2][0]));
                    nc++;
                }
            }
        }
    }

    if (!reach)
    {
        return IK_OUT_OF_REACH;
    }

    // --- Chon nghiem trong gioi han khop, gan goc hien tai nhat
    bool have = false;
    double bestCost = 0.0;
    double best[NUM_MOTORS];

    for (int c = 0; c < nc; c++)
    {
        double qf[NUM_MOTORS];
        bool ok = true;
        for (int i = 0; i < NUM_MOTORS && ok; i++)
        {
            ok = pickInLimits(i, cand[c][i], qCurDeg[i], qf[i]);
        }
        if (!ok)
        {
            continue;
        }

        double cost = 0.0;
        for (int i = 0; i < NUM_MOTORS; i++)
        {
            cost += fabs(qf[i] - qCurDeg[i]);
        }
        if (!have || cost < bestCost)
        {
            have = true;
            bestCost = cost;
            for (int i = 0; i < NUM_MOTORS; i++)
            {
                best[i] = qf[i];
            }
        }
    }

    if (!have)
    {
        return IK_NO_LIMIT_SOL;
    }

    // --- Kiem tra lai bang FK
    double pChk[3];
    double RChk[3][3];
    forwardKinematics(best, pChk, RChk);
    double err = sqrt((pChk[0] - pos[0]) * (pChk[0] - pos[0]) +
                      (pChk[1] - pos[1]) * (pChk[1] - pos[1]) +
                      (pChk[2] - pos[2]) * (pChk[2] - pos[2]));
    if (err > 0.05)
    {
        return IK_CHECK_FAILED;
    }

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        qOutDeg[i] = best[i];
    }
    return IK_OK;
}
