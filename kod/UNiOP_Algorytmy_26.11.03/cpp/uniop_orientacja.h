/*
  uniop_orientacja.h - UNiOP 2026, rdzen obliczeniowy obu metod (C++, float32)
  ============================================================================

  Ten sam algorytm co python/orientacja.py, krok po kroku, z tymi samymi etykietami:
    [A*] przygotowanie danych, [I*] inicjalizacja,
    [E*] metoda E - katy Eulera Z-Y-X + filtr komplementarny,
    [M*] metoda M - kwaternion + filtr Madgwicka 6DOF,
    [P*] przeliczenia do porownania.

  Plik nie zalezy od Arduino (tylko <math.h> i <stdint.h>), dzieki czemu:
    - na mikrokontrolerze wystarczy #include "uniop_orientacja.h" w szkicu,
    - na komputerze ten sam kod jest kompilowany i porownywany z Pythonem
      (cpp/test_zgodnosci.cpp + python/porownaj_cpp.py).

  Wszystkie obliczenia w float (Cortex-M4F ma sprzetowa jednostke tylko dla float):
  funkcje sinf/cosf/atan2f/sqrtf/ceilf i stale z przyrostkiem f - bez niejawnej
  promocji do double (sprawdzane flaga -Wdouble-promotion).

  KONWENCJE: uklad odniesienia X-przod, Y-lewo, Z-gora; g = [0, 0, -9.80665] m/s^2;
  q = [q0 q1 q2 q3] (q0 - czesc skalarna) - obrot ukladu ciala do ukladu odniesienia;
  katy Z-Y-X: R = Rz(psi) Ry(theta) Rx(phi); jednostki: rad, rad/s, s.
*/
#ifndef UNIOP_ORIENTACJA_H
#define UNIOP_ORIENTACJA_H

#include <math.h>
#include <stdint.h>

namespace uniop {

// ----------------------------------------------------------------------------
// Stale
// ----------------------------------------------------------------------------
static const float PI_F = 3.14159265358979f;
static const float DWA_PI_F = 6.28318530717959f;
static const float POL_PI_F = 1.57079632679490f;
static const float G0 = 9.80665f;                 // [m/s^2]
static const float EPS_NORMA_A2 = 1.0e-12f;       // |a|^2 ponizej -> brak kierunku
static const float EPS_GRADIENT2 = 1.0e-12f;      // |grad f|^2 ponizej -> brak korekcji
static const float EPS_NORMA_Q2 = 1.0e-12f;       // |q|^2 ponizej -> blad numeryczny

// ----------------------------------------------------------------------------
// Typy danych
// ----------------------------------------------------------------------------
struct Kwaternion { float q0, q1, q2, q3; };
struct KatyEulera { float phi, theta, psi; };     // [rad]

// Probka po kalibracji ([A2], [A3]): omega [rad/s], a_m [m/s^2] (liczy sie kierunek).
struct Probka { float wx, wy, wz, ax, ay, az; };

struct ParametryWspolne {
    float dtNom;       // [s]  krok nominalny
    float dtMax;       // [s]  dluzsza przerwa -> krok nominalny
    float aMinG;       // [g]  dolny prog wiarygodnosci |a_m|
    float aMaxG;       // [g]  gorny prog wiarygodnosci |a_m|
    bool brama;        // false -> korekcja zawsze, gdy |a_m| > 0
    ParametryWspolne(float dn = 0.01f, float dm = 0.05f, float amin = 0.8f, float amax = 1.2f,
                     bool b = true) : dtNom(dn), dtMax(dm), aMinG(amin), aMaxG(amax), brama(b) {}
};

struct ParametryEuler {
    float alfa;        // 0 < alfa < 1 (1 -> sam zyroskop)
    float cosMin;      // dolny prog cos(theta)
    float thetaMax;    // ograniczenie |theta| [rad]
    ParametryEuler(float a = 0.98f, float c = 1.0e-3f, float t = POL_PI_F)
        : alfa(a), cosMin(c), thetaMax(t) {}
};

struct ParametryMadgwick {
    float beta;        // [rad/s] (0 -> sam zyroskop)
    explicit ParametryMadgwick(float b = 0.1f) : beta(b) {}
};

// ----------------------------------------------------------------------------
// Funkcje pomocnicze
// ----------------------------------------------------------------------------
// Skonczonosc liczby bez makr z <cmath>: x - x == 0 tylko dla skonczonego x.
inline bool skonczona(float x) { return (x - x) == 0.0f; }

inline float ogranicz(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// wrap(x) = x - 2 pi ceil((x - pi) / (2 pi))  ->  przedzial (-pi, pi]
inline float wrapPi(float x) { return x - DWA_PI_F * ceilf((x - PI_F) / DWA_PI_F); }

// [A4] Krok czasowy z licznika micros() (odejmowanie modulo 2^32 obsluguje przepelnienie).
inline float wyznaczDt(uint32_t tUs, uint32_t tPoprzUs, const ParametryWspolne& p, bool* zastapiono = 0) {
    float dt = (float)(uint32_t)(tUs - tPoprzUs) * 1.0e-6f;
    bool zle = !(dt > 0.0f && dt <= p.dtMax);
    if (zastapiono) *zastapiono = zle;
    return zle ? p.dtNom : dt;
}

// [A5] Znacznik k_a: czy kierunek a_m mozna uznac za kierunek pionu (wspolny dla E i M).
inline bool akcelerometrWiarygodny(const Probka& s, const ParametryWspolne& p) {
    const float n2 = s.ax * s.ax + s.ay * s.ay + s.az * s.az;
    if (!skonczona(n2) || n2 <= EPS_NORMA_A2) return false;
    if (!p.brama) return true;
    const float nG = sqrtf(n2) / G0;
    return nG >= p.aMinG && nG <= p.aMaxG;
}

// [E5]/[I2] Przechylenie i pochylenie z kierunku a_m.
inline void katyZAkcelerometru(float ax, float ay, float az, float& phiA, float& thetaA) {
    phiA = atan2f(ay, az);
    thetaA = atan2f(-ax, sqrtf(ay * ay + az * az));
}

// [I3]/[P1] Katy Z-Y-X -> kwaternion: q = qz(psi) (x) qy(theta) (x) qx(phi).
inline Kwaternion eulerDoKw(float phi, float theta, float psi) {
    const float cf = cosf(0.5f * phi), sf = sinf(0.5f * phi);
    const float ct = cosf(0.5f * theta), st = sinf(0.5f * theta);
    const float cp = cosf(0.5f * psi), sp = sinf(0.5f * psi);
    Kwaternion q = { cp * ct * cf + sp * st * sf,
                     cp * ct * sf - sp * st * cf,
                     cp * st * cf + sp * ct * sf,
                     sp * ct * cf - cp * st * sf };
    const float inv = 1.0f / sqrtf(q.q0 * q.q0 + q.q1 * q.q1 + q.q2 * q.q2 + q.q3 * q.q3);
    q.q0 *= inv; q.q1 *= inv; q.q2 *= inv; q.q3 *= inv;
    return q;
}

// [M10] Kwaternion -> katy Z-Y-X (tylko prezentacja; argument asin obciety do [-1, 1]).
inline KatyEulera kwDoEuler(const Kwaternion& q) {
    KatyEulera e;
    e.phi = atan2f(2.0f * (q.q0 * q.q1 + q.q2 * q.q3), 1.0f - 2.0f * (q.q1 * q.q1 + q.q2 * q.q2));
    e.theta = asinf(ogranicz(2.0f * (q.q0 * q.q2 - q.q3 * q.q1), -1.0f, 1.0f));
    e.psi = atan2f(2.0f * (q.q0 * q.q3 + q.q1 * q.q2), 1.0f - 2.0f * (q.q2 * q.q2 + q.q3 * q.q3));
    return e;
}

// ============================================================================
// METODA E - katy Eulera + filtr komplementarny
// ============================================================================
class FiltrEuler {
public:
    explicit FiltrEuler(const ParametryEuler& p = ParametryEuler()) : par(p), phi_(0), theta_(0), psi_(0) {}

    void inicjalizuj(float phi0, float theta0, float psi0) {
        phi_ = wrapPi(phi0);
        theta_ = ogranicz(theta0, -par.thetaMax, par.thetaMax);
        psi_ = wrapPi(psi0);
    }

    // Jedna iteracja E1-E7. Zwraca false i nie zmienia stanu, gdy wynik nie jest skonczony.
    bool krok(const Probka& s, float dt, bool korekcja) {
        // [E1] wejscie: stan z poprzedniej iteracji, omega, a_m, dt, k_a
        if (!(skonczona(dt) && dt > 0.0f)) return false;

        // [E2] funkcje trygonometryczne; |theta| <= 90 st. => cos(theta) >= 0 -> dolny prog
        const float sPhi = sinf(phi_), cPhi = cosf(phi_);
        float cTheta = cosf(theta_);
        if (cTheta < par.cosMin) cTheta = par.cosMin;
        const float tTheta = sinf(theta_) / cTheta;

        // [E3] kinematyka katow Eulera Z-Y-X
        const float u = s.wy * sPhi + s.wz * cPhi;
        const float phiDot = s.wx + u * tTheta;
        const float thetaDot = s.wy * cPhi - s.wz * sPhi;
        const float psiDot = u / cTheta;

        // [E4] predykcja (calkowanie metoda Eulera)
        const float phiP = wrapPi(phi_ + phiDot * dt);
        const float thetaP = ogranicz(theta_ + thetaDot * dt, -par.thetaMax, par.thetaMax);
        const float psiP = wrapPi(psi_ + psiDot * dt);

        // [E5] + [E6] korekcja przechylenia i pochylenia z akcelerometru
        float phiN = phiP, thetaN = thetaP;
        if (korekcja) {
            float phiA, thetaA;
            katyZAkcelerometru(s.ax, s.ay, s.az, phiA, thetaA);
            const float k = 1.0f - par.alfa;
            phiN = wrapPi(phiP + k * wrapPi(phiA - phiP));
            thetaN = thetaP + k * (thetaA - thetaP);
        }

        // [E7] kontrola i zapis stanu (odchylenie bez korekcji)
        if (!(skonczona(phiN) && skonczona(thetaN) && skonczona(psiP))) return false;
        phi_ = phiN; theta_ = thetaN; psi_ = psiP;
        return true;
    }

    KatyEulera katy() const { KatyEulera e = { phi_, theta_, psi_ }; return e; }   // [E8]
    Kwaternion kwaternion() const { return eulerDoKw(phi_, theta_, psi_); }       // [P1]

    ParametryEuler par;

private:
    float phi_, theta_, psi_;
};

// ============================================================================
// METODA M - kwaternion + filtr Madgwicka (6DOF)
// ============================================================================
class FiltrMadgwick {
public:
    explicit FiltrMadgwick(const ParametryMadgwick& p = ParametryMadgwick()) : par(p) {
        q_.q0 = 1.0f; q_.q1 = q_.q2 = q_.q3 = 0.0f;
    }

    void inicjalizuj(const Kwaternion& q0) {
        const float n2 = q0.q0 * q0.q0 + q0.q1 * q0.q1 + q0.q2 * q0.q2 + q0.q3 * q0.q3;
        const float inv = 1.0f / sqrtf(n2);
        q_.q0 = q0.q0 * inv; q_.q1 = q0.q1 * inv; q_.q2 = q0.q2 * inv; q_.q3 = q0.q3 * inv;
    }

    // Jedna iteracja M1-M9. Zwraca false i nie zmienia stanu, gdy wynik nie jest skonczony.
    bool krok(const Probka& s, float dt, bool korekcja) {
        // [M1] wejscie: q z poprzedniej iteracji, omega, a_m, dt, k_a
        if (!(skonczona(dt) && dt > 0.0f)) return false;
        const float q0 = q_.q0, q1 = q_.q1, q2 = q_.q2, q3 = q_.q3;

        // [M2] predykcja z zyroskopu: q_dot_omega = 1/2 q (x) (0, omega)
        float d0 = 0.5f * (-q1 * s.wx - q2 * s.wy - q3 * s.wz);
        float d1 = 0.5f * ( q0 * s.wx + q2 * s.wz - q3 * s.wy);
        float d2 = 0.5f * ( q0 * s.wy - q1 * s.wz + q3 * s.wx);
        float d3 = 0.5f * ( q0 * s.wz + q1 * s.wy - q2 * s.wx);

        if (korekcja) {
            // [M3] normalizacja pomiaru akcelerometru
            const float na2 = s.ax * s.ax + s.ay * s.ay + s.az * s.az;
            if (skonczona(na2) && na2 > EPS_NORMA_A2) {
                const float invA = 1.0f / sqrtf(na2);
                const float ax = s.ax * invA, ay = s.ay * invA, az = s.az * invA;

                // [M4] funkcja celu f = R(q)^T [0 0 1]^T - a_norm
                const float f1 = 2.0f * (q1 * q3 - q0 * q2) - ax;
                const float f2 = 2.0f * (q0 * q1 + q2 * q3) - ay;
                const float f3 = 1.0f - 2.0f * (q1 * q1 + q2 * q2) - az;

                // [M5] gradient J^T f
                const float g0 = -2.0f * q2 * f1 + 2.0f * q1 * f2;
                const float g1 =  2.0f * q3 * f1 + 2.0f * q0 * f2 - 4.0f * q1 * f3;
                const float g2 = -2.0f * q0 * f1 + 2.0f * q3 * f2 - 4.0f * q2 * f3;
                const float g3 =  2.0f * q1 * f1 + 2.0f * q2 * f2;

                // [M6] normalizacja gradientu; [M7] q_dot = q_dot_omega - beta grad/|grad|
                const float ng2 = g0 * g0 + g1 * g1 + g2 * g2 + g3 * g3;
                if (skonczona(ng2) && ng2 > EPS_GRADIENT2) {
                    const float k = par.beta / sqrtf(ng2);
                    d0 -= k * g0; d1 -= k * g1; d2 -= k * g2; d3 -= k * g3;
                }
            }
        }

        // [M8] calkowanie: q <- q + q_dot dt
        const float p0 = q0 + d0 * dt, p1 = q1 + d1 * dt, p2 = q2 + d2 * dt, p3 = q3 + d3 * dt;

        // [M9] normalizacja i kontrola
        const float n2 = p0 * p0 + p1 * p1 + p2 * p2 + p3 * p3;
        if (!skonczona(n2) || n2 < EPS_NORMA_Q2) return false;
        const float inv = 1.0f / sqrtf(n2);
        q_.q0 = p0 * inv; q_.q1 = p1 * inv; q_.q2 = p2 * inv; q_.q3 = p3 * inv;
        return true;
    }

    Kwaternion kwaternion() const { return q_; }
    KatyEulera katy() const { return kwDoEuler(q_); }                              // [M10]

    ParametryMadgwick par;

private:
    Kwaternion q_;
};

}  // namespace uniop

#endif  // UNIOP_ORIENTACJA_H
