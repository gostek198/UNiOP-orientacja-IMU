# -*- coding: utf-8 -*-
"""
orientacja.py - UNiOP 2026, implementacja referencyjna algorytmow estymacji orientacji
=====================================================================================

Dwie porownywane metody (rozdz. 3 raportu):
  (E) katy Eulera Z-Y-X + filtr komplementarny,
  (M) kwaternion jednostkowy + filtr Madgwicka w wariancie 6DOF (bez magnetometru).

KONWENCJE (rozdz. 2.2 raportu)
  * Uklad odniesienia: X - przod, Y - w lewo, Z - w gore (prawoskretny).
    Wektor grawitacji g = [0, 0, -9.80665] m/s^2, wiec akcelerometr w spoczynku
    przy Z do gory wskazuje ok. +9.81 m/s^2 na osi Z.
  * Kwaternion q = [q0, q1, q2, q3], q0 - czesc skalarna (konwencja Hamiltona).
    q opisuje obrot UKLAD CIALA -> UKLAD ODNIESIENIA:  v_odn = R(q) v_ciala.
  * Katy Eulera w kolejnosci Z-Y-X:  R = Rz(psi) * Ry(theta) * Rx(phi),
    phi - przechylenie (roll), theta - pochylenie (pitch), psi - odchylenie (yaw).
  * Predkosc katowa omega = [wx, wy, wz] - wzgledem ukladu odniesienia,
    wyrazona w ukladzie ciala (tak mierzy zyroskop).
  * Jednostki wewnetrzne: rad, rad/s, s. Z akcelerometru wykorzystywany jest
    wylacznie KIERUNEK wektora, wiec jego jednostka nie wplywa na wynik
    (prog wiarygodnosci [A5] wyrazony jest w g).

ETYKIETY KROKOW
  [A*] przygotowanie danych (wspolne), [I*] inicjalizacja (wspolna),
  [E*] metoda E (Euler), [M*] metoda M (Madgwick), [P*] porownanie wynikow.
  Te same etykiety wystepuja w opisie algorytmu (rozdz. 3) i w kodzie C++.

Modul nie zalezy od sprzetu - te same funkcje przetwarzaja dane syntetyczne
(symulacja) i dane zapisane z plytki XIAO nRF52840 Sense.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# =============================================================================
# STALE
# =============================================================================
G0 = 9.80665                                  # przyspieszenie normalne [m/s^2]
G_WEKTOR = np.array([0.0, 0.0, -G0])          # g w ukladzie odniesienia [m/s^2]
Z_GORA = np.array([0.0, 0.0, 1.0])            # wersor osi Z odniesienia (= -g/|g|)

DEG = math.pi / 180.0                         # 1 stopien w radianach
EPS_NORMA_A2 = 1.0e-12                        # |a|^2 ponizej -> brak kierunku
EPS_GRADIENT2 = 1.0e-12                       # |grad f|^2 ponizej -> brak korekcji
EPS_NORMA_Q2 = 1.0e-12                        # |q|^2 ponizej -> blad numeryczny


# =============================================================================
# 1. ALGEBRA KWATERNIONOW
# =============================================================================
def kw_iloczyn(p, q) -> np.ndarray:
    """Iloczyn kwaternionow p (x) q (Hamilton): (p0 + p)(q0 + q) =
    (p0 q0 - p.q,  p0 q + q0 p + p x q)."""
    p0, p1, p2, p3 = p
    q0, q1, q2, q3 = q
    return np.array([
        p0 * q0 - p1 * q1 - p2 * q2 - p3 * q3,
        p0 * q1 + p1 * q0 + p2 * q3 - p3 * q2,
        p0 * q2 - p1 * q3 + p2 * q0 + p3 * q1,
        p0 * q3 + p1 * q2 - p2 * q1 + p3 * q0,
    ])


def kw_sprzezenie(q) -> np.ndarray:
    """q* = [q0, -q1, -q2, -q3]; dla kwaternionu jednostkowego q* = q^-1."""
    return np.array([q[0], -q[1], -q[2], -q[3]])


def kw_normalizuj(q) -> np.ndarray:
    """q / |q|. Zglasza wyjatek, gdy |q| ~ 0 (stan niepoprawny)."""
    q = np.asarray(q, dtype=float)
    n2 = float(q @ q)
    if not math.isfinite(n2) or n2 < EPS_NORMA_Q2:
        raise ValueError("Kwaternion o zerowej lub niesk. normie")
    return q / math.sqrt(n2)


def kw_obroc(q, v) -> np.ndarray:
    """Obrot wektora v z ukladu ciala do ukladu odniesienia: q (x) (0,v) (x) q*."""
    return kw_iloczyn(kw_iloczyn(q, np.r_[0.0, v]), kw_sprzezenie(q))[1:]


def macierz_obrotu(q) -> np.ndarray:
    """R(q) - macierz obrotu z ukladu ciala do ukladu odniesienia (q jednostkowy)."""
    q0, q1, q2, q3 = q
    return np.array([
        [1 - 2 * (q2 * q2 + q3 * q3), 2 * (q1 * q2 - q0 * q3), 2 * (q1 * q3 + q0 * q2)],
        [2 * (q1 * q2 + q0 * q3), 1 - 2 * (q1 * q1 + q3 * q3), 2 * (q2 * q3 - q0 * q1)],
        [2 * (q1 * q3 - q0 * q2), 2 * (q2 * q3 + q0 * q1), 1 - 2 * (q1 * q1 + q2 * q2)],
    ])


def kw_z_wektora_obrotu(r) -> np.ndarray:
    """Kwaternion obrotu o kat |r| wokol osi r/|r| (odwzorowanie wykladnicze)."""
    r = np.asarray(r, dtype=float)
    kat = float(np.linalg.norm(r))
    if kat < 1.0e-15:
        return np.array([1.0, 0.5 * r[0], 0.5 * r[1], 0.5 * r[2]]) / math.sqrt(1.0 + 0.25 * kat * kat)
    s = math.sin(0.5 * kat) / kat
    return np.array([math.cos(0.5 * kat), s * r[0], s * r[1], s * r[2]])


# =============================================================================
# 2. KATY EULERA Z-Y-X I PRZELICZENIA
# =============================================================================
def macierz_euler(phi, theta, psi) -> np.ndarray:
    """R = Rz(psi) Ry(theta) Rx(phi) - z definicji (do testow)."""
    cf, sf = math.cos(phi), math.sin(phi)
    ct, st = math.cos(theta), math.sin(theta)
    cp, sp = math.cos(psi), math.sin(psi)
    rx = np.array([[1, 0, 0], [0, cf, -sf], [0, sf, cf]])
    ry = np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]])
    rz = np.array([[cp, -sp, 0], [sp, cp, 0], [0, 0, 1]])
    return rz @ ry @ rx


def euler_do_kw(phi, theta, psi) -> np.ndarray:
    """[I3]/[P1] q = qz(psi) (x) qy(theta) (x) qx(phi)  (konwencja Z-Y-X)."""
    cf, sf = math.cos(0.5 * phi), math.sin(0.5 * phi)
    ct, st = math.cos(0.5 * theta), math.sin(0.5 * theta)
    cp, sp = math.cos(0.5 * psi), math.sin(0.5 * psi)
    q = np.array([
        cp * ct * cf + sp * st * sf,
        cp * ct * sf - sp * st * cf,
        cp * st * cf + sp * ct * sf,
        sp * ct * cf - cp * st * sf,
    ])
    return q / np.linalg.norm(q)


def kw_do_euler(q):
    """[M10] Katy Eulera Z-Y-X z kwaternionu (tylko prezentacja/porownanie).
    Argument arcsin jest obcinany do [-1, 1] (zaokraglenia dla |theta| ~ 90 st.)."""
    q0, q1, q2, q3 = q
    phi = math.atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2))
    theta = math.asin(max(-1.0, min(1.0, 2 * (q0 * q2 - q3 * q1))))
    psi = math.atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3))
    return phi, theta, psi


def kw_do_euler_tablica(Q: np.ndarray) -> np.ndarray:
    """Wersja wektorowa kw_do_euler dla tablicy (N,4); wynik (N,3) w rad."""
    q0, q1, q2, q3 = Q.T
    phi = np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2))
    theta = np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1.0, 1.0))
    psi = np.arctan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3))
    return np.column_stack([phi, theta, psi])


def euler_do_kw_tablica(E: np.ndarray) -> np.ndarray:
    """Wersja wektorowa euler_do_kw dla tablicy (N,3) [rad]; wynik (N,4)."""
    cf, sf = np.cos(0.5 * E[:, 0]), np.sin(0.5 * E[:, 0])
    ct, st = np.cos(0.5 * E[:, 1]), np.sin(0.5 * E[:, 1])
    cp, sp = np.cos(0.5 * E[:, 2]), np.sin(0.5 * E[:, 2])
    Q = np.column_stack([cp * ct * cf + sp * st * sf,
                         cp * ct * sf - sp * st * cf,
                         cp * st * cf + sp * ct * sf,
                         sp * ct * cf - cp * st * sf])
    return Q / np.linalg.norm(Q, axis=1, keepdims=True)


def wrap(x: float) -> float:
    """Sprowadzenie kata do przedzialu (-pi, pi]:  wrap(x) = x - 2 pi * ceil((x - pi) / (2 pi))."""
    return x - 2.0 * math.pi * math.ceil((x - math.pi) / (2.0 * math.pi))


def katy_z_akcelerometru(a):
    """[E5] Przechylenie i pochylenie z kierunku pomiaru akcelerometru.
    W spoczynku a_m = R^T (-g) = |g| [-sin th, sin ph cos th, cos ph cos th]^T, stad:
        phi_a = atan2(a_y, a_z),   theta_a = atan2(-a_x, sqrt(a_y^2 + a_z^2))."""
    ax, ay, az = a
    return math.atan2(ay, az), math.atan2(-ax, math.sqrt(ay * ay + az * az))


# =============================================================================
# 3. PRZYGOTOWANIE DANYCH I INICJALIZACJA (WSPOLNE DLA OBU METOD)
# =============================================================================
@dataclass
class ParametryWspolne:
    """Parametry wspolne obu metod (rozdz. 3.4 i 4.2 raportu)."""
    g0: float = G0                 # [m/s^2] - przeliczenie g -> m/s^2
    dt_nom: float = 0.01           # [s] krok nominalny (odpytywanie 100 Hz)
    dt_max: float = 0.05           # [s] dluzsza przerwa -> krok nominalny
    a_min_g: float = 0.8           # [g] dolny prog wiarygodnosci |a_m|
    a_max_g: float = 1.2           # [g] gorny prog wiarygodnosci |a_m|
    brama_akcelerometru: bool = True   # False -> korekcja zawsze, gdy |a_m| > 0


def kalibracja_akcelerometru(a_raw_g, offset_g, skala, g0=G0) -> np.ndarray:
    """[A2] a_corr,i = (a_raw,i - o_i) k_i  [g];  a_m = g0 * a_corr  [m/s^2]."""
    return (np.asarray(a_raw_g) - np.asarray(offset_g)) * np.asarray(skala) * g0


def kalibracja_zyroskopu(w_raw_dps, bias_rad) -> np.ndarray:
    """[A3] omega = omega_raw * pi/180 - b_g  [rad/s]."""
    return np.asarray(w_raw_dps) * DEG - np.asarray(bias_rad)


def wyznacz_dt(t_us: int, t_poprz_us: int, par: ParametryWspolne) -> tuple[float, bool]:
    """[A4] Krok czasowy z zegara mikrosekundowego (licznik 32-bitowy).
    Zwraca (dt, czy_zastapiono_nominalnym)."""
    dt = ((int(t_us) - int(t_poprz_us)) % (1 << 32)) * 1.0e-6
    if not (0.0 < dt <= par.dt_max):
        return par.dt_nom, True
    return dt, False


def akcelerometr_wiarygodny(a, par: ParametryWspolne) -> bool:
    """[A5] Czy pomiar akcelerometru mozna uznac za kierunek pionu.
    Ten sam znacznik k_a steruje korekcja w OBU metodach (wspolne warunki)."""
    n2 = float(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    if not math.isfinite(n2) or n2 <= EPS_NORMA_A2:
        return False
    if not par.brama_akcelerometru:
        return True
    n_g = math.sqrt(n2) / par.g0
    return par.a_min_g <= n_g <= par.a_max_g


def wyznacz_bias_zyroskopu(w_dps: np.ndarray, max_std_dps=1.0, max_srednia_dps=5.0):
    """[I1] Bias zyroskopu ze probek zarejestrowanych w spoczynku (N,3) [deg/s].
    Zwraca (b_g [rad/s], std [deg/s], czy_zaakceptowano)."""
    w = np.asarray(w_dps, dtype=float)
    srednia = w.mean(axis=0)
    std = w.std(axis=0)                     # odchylenie populacyjne, jak w szkicu
    ok = bool(np.all(std <= max_std_dps) and np.all(np.abs(srednia) <= max_srednia_dps))
    return srednia * DEG, std, ok


def orientacja_poczatkowa(a_m: np.ndarray):
    """[I2] phi_0, theta_0 ze sredniej z probek akcelerometru w spoczynku (N,3); psi_0 = 0."""
    a_sr = np.asarray(a_m, dtype=float).mean(axis=0)
    phi0, theta0 = katy_z_akcelerometru(a_sr)
    return phi0, theta0, 0.0


def orientacja_poczatkowa_z_kontrola(a_m: np.ndarray, omega: np.ndarray,
                                     par: ParametryWspolne | None = None,
                                     max_omega_dps=2.0, max_std_g=0.02, min_udzial=0.95):
    """[I2] z kryteriami akceptacji spoczynku (jak w programie na plytce):
    probka brana do sredniej, gdy a_min <= |a_m|/g0 <= a_max i |omega| <= 2 deg/s;
    wymagane >= 95 % takich probek i odchylenie std kazdej skladowej a <= 0.02 g.
    Zwraca (phi0, theta0, psi0) albo None (pomiar nalezy powtorzyc)."""
    par = par or ParametryWspolne()
    a_m, omega = np.asarray(a_m, dtype=float), np.asarray(omega, dtype=float)
    n_g = np.linalg.norm(a_m, axis=1) / par.g0
    m = (n_g >= par.a_min_g) & (n_g <= par.a_max_g) & (np.linalg.norm(omega, axis=1) <= max_omega_dps * DEG)
    if m.sum() < min_udzial * len(a_m):
        return None
    if np.any(np.std(a_m[m] / par.g0, axis=0) > max_std_g):
        return None
    return orientacja_poczatkowa(a_m[m])


# =============================================================================
# 4. METODA E - KATY EULERA + FILTR KOMPLEMENTARNY
# =============================================================================
@dataclass
class ParametryEuler:
    alfa: float = 0.98              # wspolczynnik filtru, 0 < alfa < 1 (1 -> sam zyroskop)
    cos_min: float = 1.0e-3         # dolny prog cos(theta) (zabezpieczenie dzielenia)
    theta_max: float = math.pi / 2  # ograniczenie |theta|


class FiltrKomplementarnyEuler:
    """Metoda E. Stan: phi, theta, psi [rad]."""

    def __init__(self, par: ParametryEuler | None = None):
        self.par = par or ParametryEuler()
        self.phi = self.theta = self.psi = 0.0

    def inicjalizuj(self, phi0: float, theta0: float, psi0: float = 0.0) -> None:
        self.phi = wrap(phi0)
        self.theta = min(max(theta0, -self.par.theta_max), self.par.theta_max)
        self.psi = wrap(psi0)

    def krok(self, omega, a, dt: float, korekcja: bool, slad: dict | None = None) -> bool:
        """Jedna iteracja (kroki E1-E7). Zwraca False i NIE zmienia stanu,
        gdy wynik nie jest skonczony. Opcjonalny slownik `slad` dostaje wartosci posrednie."""
        p = self.par
        # [E1] wejscie: stan z poprzedniej iteracji, omega [rad/s], a_m, dt [s], k_a
        if not (math.isfinite(dt) and dt > 0.0):
            return False
        wx, wy, wz = (float(v) for v in omega)
        phi, theta, psi = self.phi, self.theta, self.psi

        # [E2] funkcje trygonometryczne; theta w [-90, 90] st. => cos(theta) >= 0,
        #      wiec wystarczy dolny prog c_min (chroni wylacznie przed dzieleniem przez 0)
        s_phi, c_phi = math.sin(phi), math.cos(phi)
        c_theta = max(math.cos(theta), p.cos_min)
        t_theta = math.sin(theta) / c_theta

        # [E3] kinematyka katow Eulera Z-Y-X (pochodne katow)
        u = wy * s_phi + wz * c_phi
        phi_dot = wx + u * t_theta
        theta_dot = wy * c_phi - wz * s_phi
        psi_dot = u / c_theta

        # [E4] predykcja - calkowanie metoda Eulera (jawna, 1. rzedu)
        phi_p = wrap(phi + phi_dot * dt)
        theta_p = min(max(theta + theta_dot * dt, -p.theta_max), p.theta_max)
        psi_p = wrap(psi + psi_dot * dt)

        # [E5] + [E6] korekcja z akcelerometru (tylko phi i theta)
        if korekcja:
            phi_a, theta_a = katy_z_akcelerometru(a)
            phi_n = wrap(phi_p + (1.0 - p.alfa) * wrap(phi_a - phi_p))
            # theta_p i theta_a leza w [-90, 90] st., kombinacja wypukla tez -> bez ograniczania
            theta_n = theta_p + (1.0 - p.alfa) * (theta_a - theta_p)
        else:
            phi_a = theta_a = float("nan")
            phi_n, theta_n = phi_p, theta_p
        psi_n = psi_p                       # odchylenie nie jest korygowane

        # [E7] kontrola poprawnosci numerycznej i zapis stanu
        if not (math.isfinite(phi_n) and math.isfinite(theta_n) and math.isfinite(psi_n)):
            return False
        self.phi, self.theta, self.psi = phi_n, theta_n, psi_n

        if slad is not None:
            slad.update(dict(wejscie_phi=phi, wejscie_theta=theta, wejscie_psi=psi,
                             s_phi=s_phi, c_phi=c_phi, c_theta=c_theta, t_theta=t_theta,
                             u=u, phi_dot=phi_dot, theta_dot=theta_dot, psi_dot=psi_dot,
                             phi_p=phi_p, theta_p=theta_p, psi_p=psi_p,
                             phi_a=phi_a, theta_a=theta_a,
                             phi=phi_n, theta=theta_n, psi=psi_n))
        return True

    def katy(self):
        """[E8] wynik metody E: (phi, theta, psi) [rad]."""
        return self.phi, self.theta, self.psi

    def kwaternion(self) -> np.ndarray:
        """[P1] przeliczenie wyniku metody E na kwaternion (porownanie)."""
        return euler_do_kw(self.phi, self.theta, self.psi)


# =============================================================================
# 5. METODA M - KWATERNION + FILTR MADGWICKA (6DOF)
# =============================================================================
@dataclass
class ParametryMadgwick:
    beta: float = 0.1               # [rad/s] wzmocnienie korekcji (0 -> sam zyroskop)


class FiltrMadgwick6DOF:
    """Metoda M. Stan: q = [q0, q1, q2, q3] (jednostkowy)."""

    def __init__(self, par: ParametryMadgwick | None = None):
        self.par = par or ParametryMadgwick()
        self.q = np.array([1.0, 0.0, 0.0, 0.0])

    def inicjalizuj(self, q0) -> None:
        self.q = kw_normalizuj(q0)

    def krok(self, omega, a, dt: float, korekcja: bool, slad: dict | None = None) -> bool:
        """Jedna iteracja (kroki M1-M9). Zwraca False i NIE zmienia stanu,
        gdy wynik nie jest skonczony."""
        # [M1] wejscie: q z poprzedniej iteracji, omega [rad/s], a_m, dt [s], k_a
        if not (math.isfinite(dt) and dt > 0.0):
            return False
        wx, wy, wz = (float(v) for v in omega)
        q0, q1, q2, q3 = (float(v) for v in self.q)

        # [M2] predykcja z zyroskopu: q_dot_omega = 1/2 q (x) (0, omega)
        d0 = 0.5 * (-q1 * wx - q2 * wy - q3 * wz)
        d1 = 0.5 * (q0 * wx + q2 * wz - q3 * wy)
        d2 = 0.5 * (q0 * wy - q1 * wz + q3 * wx)
        d3 = 0.5 * (q0 * wz + q1 * wy - q2 * wx)
        qdot_w = (d0, d1, d2, d3)

        an = f = grad = grad_n = None
        korekcja_wykonana = False
        if korekcja:
            # [M3] normalizacja pomiaru akcelerometru
            ax, ay, az = (float(v) for v in a)
            na2 = ax * ax + ay * ay + az * az
            if math.isfinite(na2) and na2 > EPS_NORMA_A2:
                inv = 1.0 / math.sqrt(na2)
                ax, ay, az = ax * inv, ay * inv, az * inv
                an = (ax, ay, az)

                # [M4] funkcja celu f = R(q)^T z_gora - a_norm
                f1 = 2.0 * (q1 * q3 - q0 * q2) - ax
                f2 = 2.0 * (q0 * q1 + q2 * q3) - ay
                f3 = 1.0 - 2.0 * (q1 * q1 + q2 * q2) - az
                f = (f1, f2, f3)

                # [M5] gradient grad f = J^T f
                g0 = -2.0 * q2 * f1 + 2.0 * q1 * f2
                g1 = 2.0 * q3 * f1 + 2.0 * q0 * f2 - 4.0 * q1 * f3
                g2 = -2.0 * q0 * f1 + 2.0 * q3 * f2 - 4.0 * q2 * f3
                g3 = 2.0 * q1 * f1 + 2.0 * q2 * f2
                grad = (g0, g1, g2, g3)

                # [M6] normalizacja gradientu (zerowy gradient -> brak korekcji)
                ng2 = g0 * g0 + g1 * g1 + g2 * g2 + g3 * g3
                if math.isfinite(ng2) and ng2 > EPS_GRADIENT2:
                    inv = 1.0 / math.sqrt(ng2)
                    grad_n = (g0 * inv, g1 * inv, g2 * inv, g3 * inv)
                    # [M7] q_dot = q_dot_omega - beta * grad / |grad|
                    b = self.par.beta
                    d0 -= b * grad_n[0]
                    d1 -= b * grad_n[1]
                    d2 -= b * grad_n[2]
                    d3 -= b * grad_n[3]
                    korekcja_wykonana = True

        # [M8] calkowanie: q <- q + q_dot * dt
        p0, p1, p2, p3 = q0 + d0 * dt, q1 + d1 * dt, q2 + d2 * dt, q3 + d3 * dt

        # [M9] normalizacja: q <- q / |q|  (+ kontrola poprawnosci)
        n2 = p0 * p0 + p1 * p1 + p2 * p2 + p3 * p3
        if not math.isfinite(n2) or n2 < EPS_NORMA_Q2:
            return False
        inv = 1.0 / math.sqrt(n2)
        q_nowy = np.array([p0 * inv, p1 * inv, p2 * inv, p3 * inv])
        if not np.all(np.isfinite(q_nowy)):
            return False
        if slad is not None:
            slad.update(dict(wejscie_q=(q0, q1, q2, q3), qdot_omega=qdot_w, a_norm=an,
                             f=f, grad=grad, grad_n=grad_n, qdot=(d0, d1, d2, d3),
                             q_przed_norm=(p0, p1, p2, p3), norma_przed=math.sqrt(n2),
                             q=tuple(q_nowy), korekcja_wykonana=korekcja_wykonana))
        self.q = q_nowy
        return True

    def katy(self):
        """[M10] przeliczenie q -> (phi, theta, psi) [rad] (tylko prezentacja)."""
        return kw_do_euler(self.q)


# =============================================================================
# 6. MIARY POROWNAWCZE
# =============================================================================
def blad_katowy(Q_est: np.ndarray, Q_ref: np.ndarray) -> np.ndarray:
    """[P2] Blad katowy (geodezyjny) [rad] miedzy orientacjami (N,4) lub (4,).
    q_D = q_ref* (x) q_est;  e = 2 atan2(|vec(q_D)|, |q_D,0|)
    (rownowazne 2 arccos(min(1,|q_D,0|)), ale dokladne rowniez dla malych katow;
    |.| uwzglednia rownowaznosc q i -q)."""
    Q_est = np.atleast_2d(Q_est)
    Q_ref = np.atleast_2d(Q_ref)
    r0, r1, r2, r3 = Q_ref.T
    e0, e1, e2, e3 = Q_est.T
    # q_ref* (x) q_est (sprzezenie: zmiana znaku czesci wektorowej q_ref)
    d0 = r0 * e0 + r1 * e1 + r2 * e2 + r3 * e3
    d1 = r0 * e1 - r1 * e0 - r2 * e3 + r3 * e2
    d2 = r0 * e2 + r1 * e3 - r2 * e0 - r3 * e1
    d3 = r0 * e3 - r1 * e2 + r2 * e1 - r3 * e0
    e = 2.0 * np.arctan2(np.sqrt(d1 * d1 + d2 * d2 + d3 * d3), np.abs(d0))
    return e if e.size > 1 else e.reshape(())


def blad_pionu(Q_est: np.ndarray, Q_ref: np.ndarray) -> np.ndarray:
    """Blad wyznaczenia pionu [rad]: kat miedzy R_est^T z i R_ref^T z
    (czesc bledu orientacji, ktora korekcja z akcelerometru moze usunac;
    nie zalezy od bledu odchylenia)."""
    def pion_w_ciele(Q):
        Q = np.atleast_2d(Q)
        q0, q1, q2, q3 = Q.T
        return np.column_stack([2 * (q1 * q3 - q0 * q2), 2 * (q0 * q1 + q2 * q3),
                                1 - 2 * (q1 * q1 + q2 * q2)])
    v1, v2 = pion_w_ciele(Q_est), pion_w_ciele(Q_ref)
    c = np.cross(v1, v2)
    return np.arctan2(np.linalg.norm(c, axis=1), np.sum(v1 * v2, axis=1))


def dryf_odchylenia(t: np.ndarray, psi: np.ndarray) -> float:
    """[P3] Dryf odchylenia [rad/s] - nachylenie prostej MNK dopasowanej do psi(t)
    (psi rozwijane, aby przejscia przez +-180 st. nie psuly dopasowania)."""
    return float(np.polyfit(t, np.unwrap(psi), 1)[0])


def czas_ustalenia(t: np.ndarray, e: np.ndarray, t_start: float, prog: float) -> float:
    """[P4] Czas od t_start, po ktorym blad e pozostaje ponizej progu do konca zapisu.
    Zwraca nan, gdy blad nie ustala sie ponizej progu."""
    maska = t >= t_start
    tt, ee = t[maska], e[maska]
    powyzej = np.nonzero(ee >= prog)[0]
    if powyzej.size == 0:
        return 0.0
    k = powyzej[-1] + 1
    return float(tt[k] - t_start) if k < tt.size else float("nan")


# =============================================================================
# 7. PRZETWARZANIE CALEGO NAGRANIA (OBA ALGORYTMY NA TYCH SAMYCH DANYCH)
# =============================================================================
def przetworz_nagranie(dt: np.ndarray, omega: np.ndarray, a: np.ndarray,
                       phi0: float, theta0: float, psi0: float = 0.0,
                       par_e: ParametryEuler | None = None,
                       par_m: ParametryMadgwick | None = None,
                       par_w: ParametryWspolne | None = None) -> dict:
    """Uruchamia obie metody na tych samych probkach (rozdz. 3.4 raportu).

    dt (N,) [s], omega (N,3) [rad/s] po kalibracji, a (N,3) po kalibracji.
    Wynik: slownik z tablicami (N,...) - stan PO przetworzeniu kazdej probki."""
    par_w = par_w or ParametryWspolne()
    fe = FiltrKomplementarnyEuler(par_e)
    fm = FiltrMadgwick6DOF(par_m)
    fe.inicjalizuj(phi0, theta0, psi0)                       # [I2]
    fm.inicjalizuj(euler_do_kw(fe.phi, fe.theta, fe.psi))    # [I3] wspolny punkt startowy

    n = len(dt)
    E = np.empty((n, 3))
    QE = np.empty((n, 4))
    QM = np.empty((n, 4))
    ka = np.zeros(n, dtype=bool)
    ok_e = np.zeros(n, dtype=bool)
    ok_m = np.zeros(n, dtype=bool)
    for k in range(n):
        ka[k] = akcelerometr_wiarygodny(a[k], par_w)          # [A5] wspolny znacznik
        ok_e[k] = fe.krok(omega[k], a[k], dt[k], ka[k])
        ok_m[k] = fm.krok(omega[k], a[k], dt[k], ka[k])
        E[k] = fe.katy()
        QE[k] = fe.kwaternion()                               # [P1]
        QM[k] = fm.q
    return dict(euler=E, q_euler=QE, q_madgwick=QM, euler_madgwick=kw_do_euler_tablica(QM),
                korekcja=ka, ok_euler=ok_e, ok_madgwick=ok_m)
