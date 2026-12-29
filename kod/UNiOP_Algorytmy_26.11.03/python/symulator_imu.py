# -*- coding: utf-8 -*-
"""
symulator_imu.py - UNiOP 2026, dane syntetyczne o znanej orientacji
====================================================================

Generuje nagrania odpowiadajace temu, co zwraca plytka XIAO nRF52840 Sense,
ale dla ZNANEJ trajektorii, co pozwala wyznaczyc blad wzgledem prawdy.

Model pomiaru (rozdz. 3.1 raportu):
    omega_m = omega + b_g + n_g
    a_m     = R(q)^T (a - g) + b_a + n_a,          g = [0, 0, -9.80665] m/s^2

Przebieg symulacji odtwarza przebieg programu na mikrokontrolerze:
    1) 10 s spoczynku (1000 probek)  -> [I1] wyznaczenie biasu zyroskopu,
    2)  1 s spoczynku (100 probek)   -> [I2] orientacja poczatkowa z akcelerometru,
    3)  wlasciwy scenariusz ruchu    -> [A*] + kroki E i M (orientacja.py).

Prawdziwa orientacja jest calkowana z dokladnoscia ~1e-11 (scipy solve_ivp, DOP853),
dla obrotow wokol stalej osi - wzorem analitycznym.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from scipy.integrate import solve_ivp

import orientacja as ori

DEG = ori.DEG


# =============================================================================
# 1. PARAMETRY CZUJNIKA
# =============================================================================
@dataclass
class ParametryCzujnika:
    """Parametry bledow pomiaru (przyjete w rzedzie wielkosci dla LSM6DS3)."""
    fs: float = 100.0                                   # [Hz] czestotliwosc odpytywania
    sigma_g_dps: float = 0.07                           # [deg/s] szum zyroskopu (1 sigma, probka)
    sigma_a_g: float = 0.003                            # [g] szum akcelerometru (1 sigma, probka)
    bias_g_dps: tuple = (0.60, -0.40, 0.30)             # [deg/s] bias zyroskopu (usuwany w [I1])
    zmiana_biasu_dps: tuple = (0.010, -0.010, 0.020)    # [deg/s] zmiana biasu po kalibracji
    bias_a_g: tuple = (0.002, -0.001, 0.003)            # [g] resztkowy bias akcelerometru
    jitter_us: float = 20.0                             # [us] rozrzut chwil probkowania (1 sigma)
    ziarno: int = 2026                                  # ziarno generatora liczb losowych

    @staticmethod
    def idealny(fs: float = 100.0) -> "ParametryCzujnika":
        """Czujnik bez bledow (do testow zgodnosci i zbieznosci)."""
        return ParametryCzujnika(fs=fs, sigma_g_dps=0.0, sigma_a_g=0.0,
                                 bias_g_dps=(0, 0, 0), zmiana_biasu_dps=(0, 0, 0),
                                 bias_a_g=(0, 0, 0), jitter_us=0.0)


# =============================================================================
# 2. SEGMENTY RUCHU
# =============================================================================
def _okno(tau):
    """Gladkie okno sin^2(pi tau) na [0,1] (zerowe wartosci i pochodne na koncach)."""
    return np.sin(np.pi * tau) ** 2


@dataclass
class Segment:
    """Odcinek ruchu o czasie trwania T. Podklasy definiuja omega(t) i a(t)
    (t mierzone od poczatku segmentu)."""
    T: float
    nazwa: str = ""

    def omega(self, t):            # predkosc katowa w ukladzie ciala [rad/s], (3,) lub (3,N)
        t = np.asarray(t, dtype=float)
        return np.zeros((3,) + t.shape)

    def a_lin(self, t):            # przyspieszenie liniowe w ukladzie odniesienia [m/s^2]
        t = np.asarray(t, dtype=float)
        return np.zeros((3,) + t.shape)

    def stala_os(self):            # (os, kat(t)) gdy obrot wokol stalej osi ciala, inaczej None
        return None


@dataclass
class Spoczynek(Segment):
    def stala_os(self):
        return np.array([0.0, 0.0, 1.0]), (lambda t: np.zeros_like(np.asarray(t, float)))


@dataclass
class Obrot(Segment):
    """Obrot o kat `kat_deg` wokol stalej osi ciala `os` z gladkim profilem predkosci:
    omega(t) = os * kat * (1 - cos(2 pi t/T)) / T  (calka po T rowna kat)."""
    os: tuple = (0.0, 0.0, 1.0)
    kat_deg: float = 90.0

    def _e(self):
        e = np.asarray(self.os, dtype=float)
        return e / np.linalg.norm(e)

    def omega(self, t):
        t = np.asarray(t, dtype=float)
        w = self.kat_deg * DEG * (1.0 - np.cos(2.0 * np.pi * t / self.T)) / self.T
        return np.multiply.outer(self._e(), w)

    def stala_os(self):
        kat = self.kat_deg * DEG
        T = self.T
        return self._e(), (lambda t: kat * (np.asarray(t, float) / T
                                            - np.sin(2.0 * np.pi * np.asarray(t, float) / T) / (2.0 * np.pi)))


@dataclass
class Drgania(Segment):
    """Gwaltowny ruch: sumy sinusoid predkosci katowej (uklad ciala) i przyspieszenia
    liniowego (uklad odniesienia), z oknem sin^2 - start i koniec bez skoku."""
    amp_omega_dps: tuple = (200.0, 150.0, 250.0)
    f_omega_hz: tuple = (2.3, 3.1, 1.7)
    amp_a_g: tuple = (0.8, 0.6, 1.0)
    f_a_hz: tuple = (3.0, 2.0, 2.5)

    def omega(self, t):
        t = np.asarray(t, dtype=float)
        okno = _okno(t / self.T)
        return np.stack([A * DEG * np.sin(2 * np.pi * f * t) * okno
                         for A, f in zip(self.amp_omega_dps, self.f_omega_hz)])

    def a_lin(self, t):
        t = np.asarray(t, dtype=float)
        okno = _okno(t / self.T)
        return np.stack([A * ori.G0 * np.sin(2 * np.pi * f * t) * okno
                         for A, f in zip(self.amp_a_g, self.f_a_hz)])


@dataclass
class RuchGladki(Segment):
    """Gladki ruch 3D bez przyspieszen liniowych (test zbieznosci calkowania)."""
    amp_rads: tuple = (0.8, 0.6, 0.7)
    f_hz: tuple = (0.50, 0.30, 0.40)
    faza: tuple = (0.0, 1.0, 2.0)

    def omega(self, t):
        t = np.asarray(t, dtype=float)
        return np.stack([A * np.sin(2 * np.pi * f * t + p)
                         for A, f, p in zip(self.amp_rads, self.f_hz, self.faza)])


# =============================================================================
# 3. ORIENTACJA PRAWDZIWA (CALKOWANIE KINEMATYKI)
# =============================================================================
def _calkuj_segment(seg: Segment, q_start: np.ndarray, t_lok: np.ndarray):
    """Zwraca (q(t_lok) (N,4), q(T)) dla segmentu, z dokladnoscia ~1e-11."""
    so = seg.stala_os()
    if so is not None:                                   # rozwiazanie analityczne
        e, kat = so
        def q_od(tt):
            k = kat(tt)
            return np.column_stack([np.cos(0.5 * k), np.multiply.outer(np.sin(0.5 * k), e)])
        Qrel = q_od(t_lok) if len(t_lok) else np.zeros((0, 4))
        Q = np.array([ori.kw_iloczyn(q_start, r) for r in Qrel]).reshape(-1, 4)
        q_end = ori.kw_iloczyn(q_start, q_od(np.array([seg.T]))[0])
        return Q, q_end / np.linalg.norm(q_end)

    def f(t, q):                                          # dq/dt = 1/2 q (x) (0, omega)
        w = seg.omega(t)
        return 0.5 * ori.kw_iloczyn(q, np.r_[0.0, w])
    t_ev = np.r_[t_lok, seg.T] if len(t_lok) == 0 or t_lok[-1] < seg.T else np.asarray(t_lok)
    sol = solve_ivp(f, (0.0, seg.T), q_start, method="DOP853", t_eval=t_ev,
                    rtol=1e-12, atol=1e-13, max_step=0.02)
    if not sol.success:
        raise RuntimeError(sol.message)
    Q = sol.y.T
    Q = Q / np.linalg.norm(Q, axis=1, keepdims=True)
    return Q[:len(t_lok)], Q[-1]


# =============================================================================
# 4. NAGRANIE
# =============================================================================
@dataclass
class Nagranie:
    nazwa: str
    t: np.ndarray            # (N,) czas probek [s] (0 = poczatek scenariusza)
    dt: np.ndarray           # (N,) krok czasowy uzywany przez filtry [s] ([A4])
    omega_m: np.ndarray      # (N,3) zyroskop po kalibracji [rad/s] ([A3])
    a_m: np.ndarray          # (N,3) akcelerometr po kalibracji [m/s^2] ([A2])
    q_ref: np.ndarray        # (N,4) orientacja prawdziwa
    omega_true: np.ndarray   # (N,3) prawdziwa predkosc katowa [rad/s]
    phi0: float              # [I2] orientacja poczatkowa wyznaczona z akcelerometru
    theta0: float
    bias_g_est: np.ndarray   # [I1] wyznaczony bias zyroskopu [rad/s]
    bias_g_resztkowy: np.ndarray  # rzeczywisty bias pozostajacy po kalibracji [rad/s]
    znaczniki: dict = field(default_factory=dict)   # nazwane chwile [s]


def generuj_nagranie(nazwa: str, segmenty: list[Segment], q0_ref: np.ndarray,
                     cz: ParametryCzujnika | None = None,
                     t_kal: float = 10.0, t_init: float = 1.0) -> Nagranie:
    """Symuluje caly przebieg: kalibracja (spoczynek) -> inicjalizacja -> scenariusz."""
    cz = cz or ParametryCzujnika()
    rng = np.random.default_rng(cz.ziarno)
    h = 1.0 / cz.fs
    q0_ref = ori.kw_normalizuj(q0_ref)

    # --- 1) faza kalibracji i inicjalizacji: plytka nieruchoma w orientacji q0_ref
    n_kal, n_init = int(round(t_kal * cz.fs)), int(round(t_init * cz.fs))
    b_g = np.asarray(cz.bias_g_dps) * DEG
    w_raw_kal = (b_g + rng.normal(0.0, cz.sigma_g_dps * DEG, (n_kal, 3))) / DEG     # [deg/s]
    b_est, std_dps, ok = ori.wyznacz_bias_zyroskopu(w_raw_kal)                       # [I1]
    if not ok:
        raise RuntimeError("Symulowana kalibracja zyroskopu odrzucona")
    a_spocz = ori.macierz_obrotu(q0_ref).T @ (-ori.G_WEKTOR)
    a_init = (a_spocz / ori.G0 + np.asarray(cz.bias_a_g)
              + rng.normal(0.0, cz.sigma_a_g, (n_init, 3))) * ori.G0
    w_init = (b_g - b_est) + rng.normal(0.0, cz.sigma_g_dps * DEG, (n_init, 3))      # po [A3]
    wynik_i2 = ori.orientacja_poczatkowa_z_kontrola(a_init, w_init)                  # [I2]
    if wynik_i2 is None:
        raise RuntimeError("Symulowana orientacja poczatkowa odrzucona")
    phi0, theta0, _ = wynik_i2

    # --- 2) chwile probkowania scenariusza (z rozrzutem), dt mierzone w us jak na MCU
    T_calk = sum(s.T for s in segmenty)
    n = int(math.floor(T_calk * cz.fs + 1e-9))
    t_nom = np.arange(1, n + 1) * h
    t = t_nom + rng.normal(0.0, cz.jitter_us * 1e-6, n) if cz.jitter_us > 0 else t_nom
    t = np.clip(t, 0.0, T_calk)
    t_us = np.round(t * 1e6).astype(np.int64)
    dt = np.diff(np.r_[0, t_us]) * 1e-6            # [A4]: odstep miedzy kolejnymi probkami

    # --- 3) prawdziwa orientacja, predkosc katowa i przyspieszenie liniowe
    q_ref = np.empty((n, 4))
    w_true = np.empty((n, 3))
    a_lin = np.empty((n, 3))
    znaczniki = {}
    q_s, t0 = q0_ref.copy(), 0.0
    for i, seg in enumerate(segmenty):
        t1 = t0 + seg.T
        m = (t > t0 - 1e-12) & (t <= t1 + 1e-12) if i == 0 else (t > t0) & (t <= t1 + 1e-12)
        idx = np.nonzero(m)[0]
        t_lok = t[idx] - t0
        Q, q_s_nowe = _calkuj_segment(seg, q_s, t_lok)
        q_ref[idx] = Q
        w_true[idx] = seg.omega(t_lok).T if len(idx) else w_true[idx]
        a_lin[idx] = seg.a_lin(t_lok).T if len(idx) else a_lin[idx]
        if seg.nazwa:
            znaczniki[seg.nazwa] = (t0, t1)
        q_s, t0 = q_s_nowe, t1

    # --- 4) pomiary (model z rozdz. 3.1), po kalibracji
    b_reszt = (b_g - b_est) + np.asarray(cz.zmiana_biasu_dps) * DEG
    omega_m = w_true + b_reszt + rng.normal(0.0, cz.sigma_g_dps * DEG, (n, 3))
    a_m = np.empty((n, 3))
    for k in range(n):
        a_m[k] = ori.macierz_obrotu(q_ref[k]).T @ (a_lin[k] - ori.G_WEKTOR)
    a_m += (np.asarray(cz.bias_a_g) + rng.normal(0.0, cz.sigma_a_g, (n, 3))) * ori.G0

    return Nagranie(nazwa=nazwa, t=t, dt=dt, omega_m=omega_m, a_m=a_m, q_ref=q_ref,
                    omega_true=w_true, phi0=phi0, theta0=theta0, bias_g_est=b_est,
                    bias_g_resztkowy=b_reszt, znaczniki=znaczniki)


# =============================================================================
# 5. SCENARIUSZE (odpowiadaja testom z rozdz. 5 raportu)
# =============================================================================
X, Y, Z = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)


def scenariusz_spoczynek(T=300.0, phi_deg=4.0, theta_deg=-3.0, cz=None) -> Nagranie:
    """S1 - test spoczynku (dryf odchylenia, stalosc phi i theta)."""
    q0 = ori.euler_do_kw(phi_deg * DEG, theta_deg * DEG, 0.0)
    return generuj_nagranie("S1_spoczynek", [Spoczynek(T, "spoczynek")], q0, cz)


def scenariusz_obrot_i_powrot(cz=None) -> Nagranie:
    """S2 - znane obroty o 90/90/60 st. wokol osi Z, X, Y z powrotem (punkty kontrolne)."""
    seg = [Spoczynek(2.0, "start"),
           Obrot(2.0, "Z+90", Z, 90.0), Spoczynek(3.0, "kontrola_Z90"),
           Obrot(2.0, "Z-90", Z, -90.0), Spoczynek(3.0, "kontrola_powrot_Z"),
           Obrot(2.0, "X+90", X, 90.0), Spoczynek(3.0, "kontrola_X90"),
           Obrot(2.0, "X-90", X, -90.0), Spoczynek(3.0, "kontrola_powrot_X"),
           Obrot(2.0, "Y+60", Y, 60.0), Spoczynek(3.0, "kontrola_Y60"),
           Obrot(2.0, "Y-60", Y, -60.0), Spoczynek(5.0, "kontrola_koniec")]
    return generuj_nagranie("S2_obrot_i_powrot", seg, np.array([1.0, 0, 0, 0]), cz)


def scenariusz_gwaltowny(cz=None) -> Nagranie:
    """S3 - gwaltowne ruchy (do 250 deg/s, przyspieszenia liniowe do ~1.5 g), potem spoczynek."""
    seg = [Spoczynek(2.0, "start"), Drgania(6.0, "drgania"), Spoczynek(12.0, "po_ruchu")]
    return generuj_nagranie("S3_gwaltowny", seg, np.array([1.0, 0, 0, 0]), cz)


def scenariusz_osobliwosc(cz=None) -> Nagranie:
    """S4 - pochylenie do 80, 89 st. i przejscie przez 90 st. (do 100 st.) z powrotem.
    Niewielki poczatkowy przechyl (3 st.) i drobne kolysanie podczas postoju."""
    kol = dict(amp_omega_dps=(3.0, 2.0, 4.0), f_omega_hz=(0.7, 0.9, 0.5), amp_a_g=(0, 0, 0))
    seg = [Spoczynek(2.0, "start"),
           Obrot(2.0, "Y+80", Y, 80.0), Drgania(3.0, "postoj_80", **kol), Obrot(2.0, "Y-80", Y, -80.0),
           Spoczynek(3.0, "powrot_80"),
           Obrot(2.0, "Y+89", Y, 89.0), Drgania(3.0, "postoj_89", **kol), Obrot(2.0, "Y-89", Y, -89.0),
           Spoczynek(3.0, "powrot_89"),
           Obrot(2.0, "Y+100", Y, 100.0), Drgania(3.0, "postoj_100", **kol), Obrot(2.0, "Y-100", Y, -100.0),
           Spoczynek(5.0, "powrot_100")]
    q0 = ori.euler_do_kw(3.0 * DEG, 0.0, 0.0)
    return generuj_nagranie("S4_osobliwosc", seg, q0, cz)


def scenariusz_gladki(T=20.0, cz=None) -> Nagranie:
    """S5 - gladki ruch 3D (|theta| < 70 st.), bez przyspieszen liniowych."""
    q0 = ori.euler_do_kw(10 * DEG, -5 * DEG, 0.0)
    return generuj_nagranie("S5_gladki", [RuchGladki(T, "ruch")], q0, cz)
