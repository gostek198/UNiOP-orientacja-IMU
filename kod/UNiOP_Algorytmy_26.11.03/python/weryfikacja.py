# -*- coding: utf-8 -*-
"""
weryfikacja.py - UNiOP 2026, sprawdzenie poprawnosci implementacji (rozdz. 5 raportu)
=====================================================================================

Kazdy test porownuje wynik implementacji z wartoscia, ktorej poprawnosc wynika
z niezaleznego zrodla: definicji matematycznej, rozniczkowania numerycznego,
biblioteki referencyjnej (scipy, ahrs) albo rozwiazania analitycznego.

Uruchomienie:   python weryfikacja.py
Wynik:          tabela PASS/FAIL na ekranie + wyniki/raport_weryfikacji.txt
                + wyniki/T08_zbieznosc.png
Kod wyjscia 0 oznacza, ze wszystkie testy przeszly.
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import numpy as np

import orientacja as ori
import symulator_imu as sim

DEG = ori.DEG
WYNIKI = Path(__file__).resolve().parent / "wyniki"
RNG = np.random.default_rng(12345)
WYNIKI_TESTOW: list[tuple] = []


def test(nr: str, nazwa: str):
    """Dekorator rejestrujacy test; funkcja zwraca liste (opis, wartosc, prog, ok)."""
    def dek(fun):
        def uruchom():
            t0 = time.perf_counter()
            try:
                wiersze = fun()
            except Exception as exc:                       # pragma: no cover
                wiersze = [(f"WYJATEK: {exc!r}", float("nan"), float("nan"), False)]
            WYNIKI_TESTOW.append((nr, nazwa, wiersze, time.perf_counter() - t0))
        uruchom.nr = nr
        return uruchom
    return dek


def kw_rowne(q1, q2) -> float:
    """Najwieksza roznica skladowych z uwzglednieniem q == -q."""
    q1, q2 = np.asarray(q1), np.asarray(q2)
    return float(min(np.max(np.abs(q1 - q2)), np.max(np.abs(q1 + q2))))


def losowy_kw(n=None):
    q = RNG.normal(size=(4,) if n is None else (n, 4))
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def losowe_katy(n, theta_max_deg=89.0):
    return np.column_stack([RNG.uniform(-math.pi, math.pi, n),
                            RNG.uniform(-theta_max_deg * DEG, theta_max_deg * DEG, n),
                            RNG.uniform(-math.pi, math.pi, n)])


# =============================================================================
@test("T01", "Algebra kwaternionow (definicje)")
def t01():
    i, j, k = np.eye(4)[1], np.eye(4)[2], np.eye(4)[3]
    minus1 = np.array([-1.0, 0, 0, 0])
    e_def = max(kw_rowne(ori.kw_iloczyn(i, i), minus1), kw_rowne(ori.kw_iloczyn(j, j), minus1),
                kw_rowne(ori.kw_iloczyn(k, k), minus1),
                kw_rowne(ori.kw_iloczyn(ori.kw_iloczyn(i, j), k), minus1),
                np.max(np.abs(ori.kw_iloczyn(i, j) - k)))
    e_norma = e_ort = e_det = e_obr = e_skl = 0.0
    for _ in range(2000):
        p, q = losowy_kw(), losowy_kw()
        v = RNG.normal(size=3)
        R = ori.macierz_obrotu(q)
        e_norma = max(e_norma, abs(np.linalg.norm(ori.kw_iloczyn(p, q)) - 1.0))
        e_ort = max(e_ort, np.max(np.abs(R.T @ R - np.eye(3))))
        e_det = max(e_det, abs(np.linalg.det(R) - 1.0))
        e_obr = max(e_obr, np.max(np.abs(R @ v - ori.kw_obroc(q, v))))
        e_skl = max(e_skl, np.max(np.abs(ori.macierz_obrotu(ori.kw_iloczyn(p, q))
                                          - ori.macierz_obrotu(p) @ R)))
    return [("i^2=j^2=k^2=ijk=-1, ij=k", e_def, 1e-15, e_def <= 1e-15),
            ("|p (x) q| = |p||q|", e_norma, 1e-14, e_norma <= 1e-14),
            ("R(q)^T R(q) = I", e_ort, 1e-14, e_ort <= 1e-14),
            ("det R(q) = 1", e_det, 1e-14, e_det <= 1e-14),
            ("R(q) v = q (x) v (x) q*", e_obr, 1e-14, e_obr <= 1e-14),
            ("R(p (x) q) = R(p) R(q)", e_skl, 1e-14, e_skl <= 1e-14)]


@test("T02", "Konwersje Euler Z-Y-X <-> kwaternion (definicja, scipy)")
def t02():
    from scipy.spatial.transform import Rotation
    E = losowe_katy(20000)
    e_def = e_scipy_q = e_scipy_e = e_powrot = 0.0
    for phi, theta, psi in E[:5000]:
        q = ori.euler_do_kw(phi, theta, psi)
        e_def = max(e_def, np.max(np.abs(ori.macierz_obrotu(q) - ori.macierz_euler(phi, theta, psi))))
        e_powrot = max(e_powrot, np.max(np.abs(np.array(ori.kw_do_euler(q)) - (phi, theta, psi))))
    Q = ori.euler_do_kw_tablica(E)
    # scipy: obroty wlasne 'ZYX' = Rz(psi) Ry(theta) Rx(phi); kwaternion w kolejnosci [x,y,z,w]
    Rs = Rotation.from_euler("ZYX", E[:, ::-1])
    Qs = Rs.as_quat()[:, [3, 0, 1, 2]]
    znak = np.sign(np.sum(Q * Qs, axis=1))[:, None]
    e_scipy_q = float(np.max(np.abs(Q - znak * Qs)))
    E_s = Rotation.from_quat(Q[:, [1, 2, 3, 0]]).as_euler("ZYX")[:, ::-1]
    e_scipy_e = float(np.max(np.abs(ori.kw_do_euler_tablica(Q) - E_s)))
    return [("R(euler_do_kw) = Rz Ry Rx", e_def, 1e-14, e_def <= 1e-14),
            ("kw_do_euler(euler_do_kw(E)) = E, |theta|<89 st. [rad]", e_powrot, 1e-10, e_powrot <= 1e-10),
            ("euler_do_kw vs scipy (20000 losowych)", e_scipy_q, 1e-14, e_scipy_q <= 1e-14),
            ("kw_do_euler vs scipy [rad]", e_scipy_e, 1e-10, e_scipy_e <= 1e-10)]


@test("T03", "Katy z akcelerometru [E5] dla a = R^T(-g)")
def t03():
    e = 0.0
    for phi, theta, psi in losowe_katy(20000, 89.0):
        a = ori.macierz_euler(phi, theta, psi).T @ (-ori.G_WEKTOR)
        pa, ta = ori.katy_z_akcelerometru(a)
        e = max(e, abs(ori.wrap(pa - phi)), abs(ta - theta))
    return [("|phi_a - phi|, |theta_a - theta| [rad]", e, 1e-10, e <= 1e-10)]


@test("T04", "Kinematyka katow Eulera [E3] vs rozniczkowanie numeryczne")
def t04():
    f = ori.FiltrKomplementarnyEuler(ori.ParametryEuler(alfa=1.0, cos_min=1e-12))
    e_wzgl = 0.0
    h = 1e-6
    for phi, theta, psi in losowe_katy(3000, 80.0):
        w = RNG.normal(size=3)
        q = ori.euler_do_kw(phi, theta, psi)
        qp = ori.kw_iloczyn(q, ori.kw_z_wektora_obrotu(w * h))       # q(t+h), omega w ukl. ciala
        qm = ori.kw_iloczyn(q, ori.kw_z_wektora_obrotu(-w * h))      # q(t-h)
        Ep, Em = np.array(ori.kw_do_euler(qp)), np.array(ori.kw_do_euler(qm))
        d = np.array([ori.wrap(x) for x in (Ep - Em)]) / (2 * h)     # roznica centralna
        f.inicjalizuj(phi, theta, psi)
        s = {}
        f.krok(w, (0, 0, 1), 1.0, False, s)
        an = np.array([s["phi_dot"], s["theta_dot"], s["psi_dot"]])
        e_wzgl = max(e_wzgl, np.max(np.abs(an - d)) / max(1.0, np.max(np.abs(an))))
    return [("max |analityczne - numeryczne| (wzgl.)", e_wzgl, 1e-6, e_wzgl <= 1e-6)]


@test("T05", "Kinematyka kwaternionu [M2] vs rozniczkowanie numeryczne")
def t05():
    f = ori.FiltrMadgwick6DOF(ori.ParametryMadgwick(beta=0.0))
    e = 0.0
    h = 1e-6
    for _ in range(3000):
        q, w = losowy_kw(), RNG.normal(size=3) * 3
        d = (ori.kw_iloczyn(q, ori.kw_z_wektora_obrotu(w * h))
             - ori.kw_iloczyn(q, ori.kw_z_wektora_obrotu(-w * h))) / (2 * h)
        f.inicjalizuj(q)
        s = {}
        f.krok(w, (0, 0, 1), 1.0, False, s)
        e = max(e, np.max(np.abs(np.array(s["qdot_omega"]) - d)))
    return [("max |q_dot_omega - dq/dt num.|", e, 1e-8, e <= 1e-8)]


@test("T06", "Funkcja celu, jakobian i gradient Madgwicka [M4]-[M5]")
def t06():
    def f_cel(q, a):        # f jako wielomian (tak jak w kodzie; f3 z warunkiem |q|=1)
        q0, q1, q2, q3 = q
        return np.array([2 * (q1 * q3 - q0 * q2) - a[0], 2 * (q0 * q1 + q2 * q3) - a[1],
                         1 - 2 * (q1 * q1 + q2 * q2) - a[2]])

    def J_an(q):
        q0, q1, q2, q3 = q
        return np.array([[-2 * q2, 2 * q3, -2 * q0, 2 * q1],
                         [2 * q1, 2 * q0, 2 * q3, 2 * q2],
                         [0.0, -4 * q1, -4 * q2, 0.0]])
    e_f = e_J = e_g = e_kod = 0.0
    h = 1e-6
    fm = ori.FiltrMadgwick6DOF(ori.ParametryMadgwick(beta=0.1))
    for _ in range(3000):
        q = losowy_kw()
        a = RNG.normal(size=3)
        a /= np.linalg.norm(a)
        # f = R(q)^T z - a (definicja)
        e_f = max(e_f, np.max(np.abs(f_cel(q, a) - (ori.macierz_obrotu(q).T @ ori.Z_GORA - a))))
        Jn = np.column_stack([(f_cel(q + h * np.eye(4)[i], a) - f_cel(q - h * np.eye(4)[i], a)) / (2 * h)
                              for i in range(4)])
        e_J = max(e_J, np.max(np.abs(Jn - J_an(q))))
        F = lambda x: 0.5 * float(f_cel(x, a) @ f_cel(x, a))      # gradient 1/2|f|^2 = J^T f
        gn = np.array([(F(q + h * np.eye(4)[i]) - F(q - h * np.eye(4)[i])) / (2 * h) for i in range(4)])
        e_g = max(e_g, np.max(np.abs(gn - J_an(q).T @ f_cel(q, a))))
        fm.inicjalizuj(q)
        s = {}
        fm.krok((0, 0, 0), a * 9.81, 0.01, True, s)
        e_kod = max(e_kod, np.max(np.abs(np.array(s["grad"]) - J_an(q).T @ f_cel(q, a))))
    return [("f = R(q)^T z - a_norm (wzory skladowych)", e_f, 1e-14, e_f <= 1e-14),
            ("J analityczny vs numeryczny", e_J, 1e-8, e_J <= 1e-8),
            ("J^T f = grad(1/2 |f|^2) numeryczny", e_g, 1e-8, e_g <= 1e-8),
            ("gradient w kodzie [M5] = J^T f", e_kod, 1e-14, e_kod <= 1e-14)]


@test("T07", "Filtr Madgwicka vs biblioteka referencyjna ahrs")
def t07():
    try:
        from ahrs.filters import Madgwick
    except ImportError:
        return [("biblioteka ahrs niedostepna (pip install ahrs)", float("nan"), float("nan"), False)]
    wiersze = []
    for nag in (sim.scenariusz_gwaltowny(), sim.scenariusz_obrot_i_powrot()):
        beta = 0.1
        par_w = ori.ParametryWspolne(brama_akcelerometru=False)      # ahrs nie ma bramki |a|
        w = ori.przetworz_nagranie(nag.dt, nag.omega_m, nag.a_m, nag.phi0, nag.theta0,
                                   par_m=ori.ParametryMadgwick(beta), par_w=par_w)
        ref = Madgwick(gain=beta, frequency=100.0)
        q = ori.euler_do_kw(nag.phi0, nag.theta0, 0.0)
        Qa = np.empty_like(w["q_madgwick"])
        for k in range(len(nag.dt)):
            q = ref.updateIMU(q, gyr=nag.omega_m[k], acc=nag.a_m[k], dt=nag.dt[k])
            Qa[k] = q
        e = float(np.max(np.degrees(ori.blad_katowy(w["q_madgwick"], Qa))))
        d = float(np.max(np.abs(w["q_madgwick"] - Qa)))
        wiersze += [(f"{nag.nazwa}: max blad katowy [deg]", e, 1e-9, e <= 1e-9),
                    (f"{nag.nazwa}: max |dq| skladowych", d, 1e-11, d <= 1e-11)]
    return wiersze


@test("T08", "Zbieznosc calkowania (alfa=1, beta=0, dane bez bledow)")
def t08():
    fsy = [50.0, 100.0, 200.0, 400.0, 800.0]
    eE, eM, eEM = [], [], []
    for fs in fsy:
        nag = sim.scenariusz_gladki(T=20.0, cz=sim.ParametryCzujnika.idealny(fs))
        w = ori.przetworz_nagranie(nag.dt, nag.omega_m, nag.a_m, nag.phi0, nag.theta0,
                                   par_e=ori.ParametryEuler(alfa=1.0),
                                   par_m=ori.ParametryMadgwick(beta=0.0))
        eE.append(np.max(ori.blad_katowy(w["q_euler"], nag.q_ref)))
        eM.append(np.max(ori.blad_katowy(w["q_madgwick"], nag.q_ref)))
        eEM.append(np.max(ori.blad_katowy(w["q_euler"], w["q_madgwick"])))
        th_max = float(np.max(np.abs(ori.kw_do_euler_tablica(nag.q_ref)[:, 1])))
    rzE = np.log2(eE[-2] / eE[-1])
    rzM = np.log2(eM[-2] / eM[-1])
    rzEM = np.log2(eEM[-2] / eEM[-1])
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        dts = 1.0 / np.array(fsy)
        fig, ax = plt.subplots(figsize=(6.4, 4.4))
        ax.loglog(dts, np.degrees(eE), "o-", label="E: kąty Eulera (całkowanie kinematyki)")
        ax.loglog(dts, np.degrees(eM), "s-", label="M: kwaternion (całkowanie + normalizacja)")
        ax.loglog(dts, np.degrees(eE[0]) * dts / dts[0], "k--", lw=0.8, label=r"nachylenie 1 ($\sim\Delta t$)")
        ax.set_xlabel(r"$\Delta t$ [s]")
        ax.set_ylabel("maks. błąd kątowy e [°]")
        ax.set_title("T08: zbieżność całkowania (bez korekcji, dane bez błędów)")
        ax.grid(True, which="both", alpha=0.3)
        ax.legend()
        fig.tight_layout()
        fig.savefig(WYNIKI / "T08_zbieznosc.png", dpi=150)
        plt.close(fig)
    except Exception:
        pass
    return [(f"max |theta| trajektorii [deg] (z dala od osobliwosci)", math.degrees(th_max), 70.0, math.degrees(th_max) < 70),
            (f"E: blad przy dt=10 ms [deg]", math.degrees(eE[1]), 1.0, math.degrees(eE[1]) < 1.0),
            (f"M: blad przy dt=10 ms [deg]", math.degrees(eM[1]), 1.0, math.degrees(eM[1]) < 1.0),
            ("E: rzad zbieznosci (oczekiwany 1)", rzE, 1.0, abs(rzE - 1.0) < 0.1),
            ("M: rzad zbieznosci (oczekiwany 1)", rzM, 1.0, abs(rzM - 1.0) < 0.1),
            ("|E - M| przy dt=10 ms [deg]", math.degrees(eEM[1]), float("nan"), True),
            ("|E - M| -> 0 jak dt (rzad, oczekiwany 1): ta sama orientacja", rzEM, 1.0,
             abs(rzEM - 1.0) < 0.1)]


@test("T09", "Niezmiennik |q| = 1 i brak wartosci niesk. (dlugi przebieg)")
def t09():
    nag = sim.scenariusz_spoczynek(T=300.0)
    w = ori.przetworz_nagranie(nag.dt, nag.omega_m, nag.a_m, nag.phi0, nag.theta0)
    en = float(np.max(np.abs(np.linalg.norm(w["q_madgwick"], axis=1) - 1.0)))
    ok = bool(np.all(w["ok_euler"]) and np.all(w["ok_madgwick"]) and np.all(np.isfinite(w["euler"])))
    return [("max ||q| - 1| po 30 000 krokach", en, 1e-14, en <= 1e-14),
            ("wszystkie kroki poprawne i skonczone", float(ok), 1.0, ok)]


@test("T10", "Korekcja z akcelerometru: zbieznosc od bledu poczatkowego (spoczynek)")
def t10():
    q_true = ori.euler_do_kw(20 * DEG, -15 * DEG, 0.0)
    a = ori.macierz_obrotu(q_true).T @ (-ori.G_WEKTOR)
    dt, alfa, beta = 0.01, 0.98, 0.1
    fe = ori.FiltrKomplementarnyEuler(ori.ParametryEuler(alfa=alfa))
    fm = ori.FiltrMadgwick6DOF(ori.ParametryMadgwick(beta=beta))
    fe.inicjalizuj(0.0, 0.0, 0.0)
    fm.inicjalizuj([1.0, 0, 0, 0])
    eE, eM = [], []
    for _ in range(1000):
        fe.krok((0, 0, 0), a, dt, True)
        fm.krok((0, 0, 0), a, dt, True)
        eE.append(float(ori.blad_pionu(fe.kwaternion(), q_true)[0]))
        eM.append(float(ori.blad_pionu(fm.q, q_true)[0]))
    eE, eM = np.array(eE), np.array(eM)
    t = dt * np.arange(1, 1001)
    # E: phi, theta zbiegaja wykladniczo, e_k = e_0 alfa^k  =>  tau = -dt / ln(alfa)
    tau_teor = -dt / math.log(alfa)
    e_phi = np.abs(np.array([20 * DEG]) * alfa ** np.arange(1, 1001))
    m = t < 3.0
    tau_E = -1.0 / np.polyfit(t[m], np.log(eE[m]), 1)[0]
    # M: krok o stalej dlugosci => predkosc korekcji ok. 2 beta [rad/s], potem cykl graniczny ~ 2 beta dt
    e0 = float(ori.blad_pionu(np.array([1.0, 0, 0, 0]), q_true)[0])
    v_M = (e0 - eM[99]) / 1.0
    cykl = float(np.max(eM[-200:]))
    return [("E: stala czasowa tau [s] vs -dt/ln(alfa) = %.4f" % tau_teor, tau_E, tau_teor,
             abs(tau_E / tau_teor - 1) < 0.01),
            ("E: blad po 10 s [deg]", math.degrees(eE[-1]), 1e-6, math.degrees(eE[-1]) < 1e-6),
            ("M: predkosc korekcji [deg/s] vs 2 beta = %.3f" % math.degrees(2 * beta), math.degrees(v_M),
             math.degrees(2 * beta), abs(v_M / (2 * beta) - 1) < 0.03),
            ("M: amplituda cyklu granicznego [deg] <= 2 beta dt", math.degrees(cykl),
             math.degrees(2 * beta * dt), cykl <= 2 * beta * dt)]


@test("T11", "Korekcja przechylenia przy przejsciu przez +-180 st. (operacja wrap)")
def t11():
    fe = ori.FiltrKomplementarnyEuler(ori.ParametryEuler(alfa=0.98))
    fe.inicjalizuj(179 * DEG, 0.0, 0.0)
    a = ori.macierz_euler(-179 * DEG, 0.0, 0.0).T @ (-ori.G_WEKTOR)     # akcelerometr: phi_a = -179 st.
    fe.krok((0, 0, 0), a, 0.01, True)
    oczek = 179.0 + 0.02 * 2.0                                          # najkrotsza droga: +2 st. * (1-alfa)
    wynik = math.degrees(fe.phi)
    w1, w2 = ori.wrap(math.pi), ori.wrap(-math.pi)
    return [("phi po 1 kroku [deg] (oczekiwane 179.04, nie ~0)", wynik, oczek, abs(wynik - oczek) < 1e-9),
            ("wrap(pi) = pi, wrap(-pi) = pi  (przedzial (-pi, pi])", w1 + w2, 2 * math.pi,
             w1 == math.pi and w2 == math.pi),
            ("postac przyrostowa = alfa*phi_p + (1-alfa)*phi_a (z dala od +-180)",
             abs((0.3 + 0.02 * (0.5 - 0.3)) - (0.98 * 0.3 + 0.02 * 0.5)), 1e-15,
             abs((0.3 + 0.02 * (0.5 - 0.3)) - (0.98 * 0.3 + 0.02 * 0.5)) < 1e-15)]


@test("T12", "Przygotowanie danych [A2]-[A5] i inicjalizacja [I1]-[I3]")
def t12():
    par = ori.ParametryWspolne()
    w = []
    # [A2] wzor kalibracji 6-pozycyjnej: a_+ -> +1 g, a_- -> -1 g
    o, kk = -0.0002655, 0.9914756
    a_plus, a_minus = o + 1 / kk, o - 1 / kk
    ap = ori.kalibracja_akcelerometru([a_plus, 0, 0], [o, 0, 0], [kk, 1, 1], 1.0)[0]
    am = ori.kalibracja_akcelerometru([a_minus, 0, 0], [o, 0, 0], [kk, 1, 1], 1.0)[0]
    w.append(("[A2] a_+ -> +1 g, a_- -> -1 g", max(abs(ap - 1), abs(am + 1)), 1e-12,
              max(abs(ap - 1), abs(am + 1)) < 1e-12))
    # [A4] licznik 32-bitowy i przerwy
    d1, z1 = ori.wyznacz_dt(5000, (1 << 32) - 5000, par)
    d2, z2 = ori.wyznacz_dt(1_000_000, 900_000, par)
    d3, z3 = ori.wyznacz_dt(100, 100, par)
    ok = abs(d1 - 0.01) < 1e-12 and not z1 and d2 == par.dt_nom and z2 and d3 == par.dt_nom and z3
    w.append(("[A4] przepelnienie micros(), przerwa > 50 ms, dt = 0", float(ok), 1.0, ok))
    # [A5] progi wiarygodnosci (wlacznie z granicami)
    tests = [(0.79, False), (0.8, True), (1.0, True), (1.2, True), (1.21, False), (0.0, False)]
    ok = all(ori.akcelerometr_wiarygodny(np.array([0, 0, x * ori.G0]), par) == oczek for x, oczek in tests)
    w.append(("[A5] k_a dla |a| = 0.79/0.8/1.0/1.2/1.21/0 g", float(ok), 1.0, ok))
    # [I1] bias z 1000 probek: blad ~ sigma/sqrt(N)
    b_true = np.array([0.6, -0.4, 0.3])
    sig = 0.07
    b, std, okb = ori.wyznacz_bias_zyroskopu(b_true + RNG.normal(0, sig, (1000, 3)))
    eb = float(np.max(np.abs(b / DEG - b_true)))
    w.append(("[I1] |b_est - b| [deg/s] <= 4 sigma/sqrt(N)", eb, 4 * sig / math.sqrt(1000),
              okb and eb <= 4 * sig / math.sqrt(1000)))
    # [I2]-[I3] wspolny punkt startowy obu metod
    q_true = ori.euler_do_kw(12 * DEG, -7 * DEG, 0.0)
    a = ori.macierz_obrotu(q_true).T @ (-ori.G_WEKTOR)
    phi0, th0, psi0 = ori.orientacja_poczatkowa(np.tile(a, (100, 1)))
    w.append(("[I2] phi_0, theta_0 z akcelerometru [deg]", math.degrees(max(abs(phi0 - 12 * DEG), abs(th0 + 7 * DEG))),
              1e-12, max(abs(phi0 - 12 * DEG), abs(th0 + 7 * DEG)) < 1e-12))
    e = float(ori.blad_katowy(ori.euler_do_kw(phi0, th0, psi0), q_true))
    w.append(("[I3] q_0 = q(phi_0, theta_0, 0) zgodny z orientacja", e, 1e-12, e < 1e-12))
    # [I2] kryteria spoczynku: ruch lub drgania -> odrzucenie
    A = np.tile(a, (100, 1)) + RNG.normal(0, 0.003 * ori.G0, (100, 3))
    W0 = RNG.normal(0, 0.07 * DEG, (100, 3))
    ok1 = ori.orientacja_poczatkowa_z_kontrola(A, W0) is not None
    W1 = W0.copy()
    W1[:10] += 5 * DEG                                   # 10 % probek z ruchem 5 deg/s/os
    ok2 = ori.orientacja_poczatkowa_z_kontrola(A, W1) is None
    A2 = A + RNG.normal(0, 0.05 * ori.G0, (100, 3))      # drgania 0.05 g
    ok3 = ori.orientacja_poczatkowa_z_kontrola(A2, W0) is None
    w.append(("[I2] akceptacja spoczynku / odrzucenie ruchu i drgan", float(ok1 and ok2 and ok3), 1.0,
              ok1 and ok2 and ok3))
    return w


@test("T13", "Miara bledu katowego [P2]")
def t13():
    e_zero = e_znak = e_kat = e_acos = 0.0
    for _ in range(2000):
        q = losowy_kw()
        os_ = RNG.normal(size=3)
        os_ /= np.linalg.norm(os_)
        g = RNG.uniform(0, math.pi)
        q2 = ori.kw_iloczyn(q, ori.kw_z_wektora_obrotu(os_ * g))
        e_zero = max(e_zero, float(ori.blad_katowy(q, q)))
        e_znak = max(e_znak, float(ori.blad_katowy(-q, q)))
        e_kat = max(e_kat, abs(float(ori.blad_katowy(q2, q)) - g))
        d0 = abs(float(ori.kw_iloczyn(ori.kw_sprzezenie(q), q2)[0]))
        if g > 1e-3:
            e_acos = max(e_acos, abs(2 * math.acos(min(1.0, d0)) - float(ori.blad_katowy(q2, q))))
    q = losowy_kw()
    maly = float(ori.blad_katowy(ori.kw_iloczyn(q, ori.kw_z_wektora_obrotu([1e-8, 0, 0])), q))
    return [("e(q, q) = 0, e(-q, q) = 0", max(e_zero, e_znak), 1e-7, max(e_zero, e_znak) < 1e-7),
            ("e = kat obrotu gamma (0..180 st.) [rad]", e_kat, 1e-12, e_kat < 1e-12),
            ("postac atan2 = postac 2 arccos (gamma > 0.06 st.)", e_acos, 1e-10, e_acos < 1e-10),
            ("maly kat 1e-8 rad odtworzony (wzgl.)", abs(maly / 1e-8 - 1), 1e-6, abs(maly / 1e-8 - 1) < 1e-6)]


@test("T14", "Dryf odchylenia w spoczynku vs wzory analityczne [P3]")
def t14():
    cz = sim.ParametryCzujnika.idealny()
    cz.zmiana_biasu_dps = (0.03, -0.02, 0.05)
    w = []
    for phi_d, th_d in [(4, -3), (0, 30), (20, -35)]:
        nag = sim.scenariusz_spoczynek(T=120.0, phi_deg=phi_d, theta_deg=th_d, cz=cz)
        r = ori.przetworz_nagranie(nag.dt, nag.omega_m, nag.a_m, nag.phi0, nag.theta0)
        bx, by, bz = nag.bias_g_resztkowy
        f, t = phi_d * DEG, th_d * DEG
        oczE = (by * math.sin(f) + bz * math.cos(f)) / math.cos(t)
        oczM = -math.sin(t) * bx + math.sin(f) * math.cos(t) * by + math.cos(f) * math.cos(t) * bz
        m = nag.t > 10.0
        dE = ori.dryf_odchylenia(nag.t[m], r["euler"][m, 2])
        dM = ori.dryf_odchylenia(nag.t[m], r["euler_madgwick"][m, 2])
        k = 60.0 / DEG
        w.append((f"E (phi={phi_d}, theta={th_d}): dryf [deg/min] vs oczek. {oczE * k:.4f}",
                  dE * k, oczE * k, abs(dE / oczE - 1) < 0.005))
        w.append((f"M (phi={phi_d}, theta={th_d}): dryf [deg/min] vs oczek. {oczM * k:.4f}",
                  dM * k, oczM * k, abs(dM / oczM - 1) < 0.005))
    return w


@test("T15", "Wspolne warunki: ta sama probka, dt i znacznik k_a dla obu metod")
def t15():
    nag = sim.scenariusz_gwaltowny()
    par_w = ori.ParametryWspolne()
    r = ori.przetworz_nagranie(nag.dt, nag.omega_m, nag.a_m, nag.phi0, nag.theta0, par_w=par_w)
    norma = np.linalg.norm(nag.a_m, axis=1) / ori.G0
    oczek = (norma >= par_w.a_min_g) & (norma <= par_w.a_max_g)
    zgod = bool(np.array_equal(r["korekcja"], oczek))
    # bez korekcji krok E/M = krok przy alfa=1 / beta=0
    fe1, fe2 = ori.FiltrKomplementarnyEuler(), ori.FiltrKomplementarnyEuler(ori.ParametryEuler(alfa=1.0))
    fm1, fm2 = ori.FiltrMadgwick6DOF(), ori.FiltrMadgwick6DOF(ori.ParametryMadgwick(beta=0.0))
    for f in (fe1, fe2):
        f.inicjalizuj(0.1, -0.2, 0.3)
    for f in (fm1, fm2):
        f.inicjalizuj(ori.euler_do_kw(0.1, -0.2, 0.3))
    for k in range(500):
        fe1.krok(nag.omega_m[k], nag.a_m[k], nag.dt[k], False)
        fe2.krok(nag.omega_m[k], nag.a_m[k], nag.dt[k], True)
        fm1.krok(nag.omega_m[k], nag.a_m[k], nag.dt[k], False)
        fm2.krok(nag.omega_m[k], nag.a_m[k], nag.dt[k], True)
    d = max(np.max(np.abs(np.array(fe1.katy()) - fe2.katy())), np.max(np.abs(fm1.q - fm2.q)))
    return [("k_a = (0.8 g <= |a_m| <= 1.2 g) dla kazdej probki", float(zgod), 1.0, zgod),
            ("k_a = 0  <=>  alfa = 1 / beta = 0 (sam zyroskop)", d, 1e-15, d < 1e-15),
            ("udzial probek z korekcja w S3 [%]", 100 * float(r["korekcja"].mean()), float("nan"), True)]


@test("T16", "Madgwick: wyprzedzenie o 1 probke (gradient dla q z poprzedniej iteracji)")
def t16():
    # Standardowy algorytm (Madgwick 2010, ahrs): gradient liczony dla q_(k-1) i pomiaru a_k.
    # Przy obrocie z predkoscia omega rozbieznosc wynosi omega*dt, a korekcja ja "nadrabia",
    # wiec estymata wyprzedza prawde o ok. jedna probke. Test potwierdza to wyjasnienie.
    nag = sim.scenariusz_obrot_i_powrot(cz=sim.ParametryCzujnika.idealny())
    w = ori.przetworz_nagranie(nag.dt, nag.omega_m, nag.a_m, nag.phi0, nag.theta0)
    p = ori.blad_pionu(w["q_madgwick"], nag.q_ref)
    k = int(np.argmax(p))
    p_nast = float(ori.blad_pionu(w["q_madgwick"][k], nag.q_ref[k + 1])[0])
    wdt = float(np.linalg.norm(nag.omega_true[k]) * nag.dt[k])
    pE = float(np.max(ori.blad_pionu(w["q_euler"], nag.q_ref)))
    return [("M: max bledu pionu [deg] vs omega*dt w tej chwili", math.degrees(p[k]), math.degrees(wdt),
             abs(p[k] / wdt - 1) < 0.15),
            ("M: ta sama estymata vs prawda z chwili t_(k+1) [deg] <= 2 beta dt", math.degrees(p_nast),
             math.degrees(2 * 0.1 * 0.01), p_nast <= 2 * 0.1 * 0.01),
            ("E (korekcja po predykcji): max bledu pionu [deg]", math.degrees(pE), float("nan"), True)]


# =============================================================================
def main() -> int:
    WYNIKI.mkdir(exist_ok=True)
    testy = [t01, t02, t03, t04, t05, t06, t07, t08, t09, t10, t11, t12, t13, t14, t15, t16]
    for t in testy:
        print(f"  uruchamiam {t.nr} ...", flush=True)
        t()
    linie = ["UNiOP 2026 - RAPORT WERYFIKACJI IMPLEMENTACJI (orientacja.py)",
             "=" * 100,
             f"{'Test':<5} {'Sprawdzana wlasnosc':<66} {'wartosc':>11} {'prog/oczek.':>11}  wynik",
             "-" * 100]
    n_ok = n_all = 0
    for nr, nazwa, wiersze, czas in WYNIKI_TESTOW:
        linie.append(f"{nr:<5} {nazwa}   ({czas:.1f} s)")
        for opis, wart, prog, ok in wiersze:
            n_all += 1
            n_ok += bool(ok)
            linie.append(f"{'':<5}   {opis:<64} {wart:>11.3e} {prog:>11.3e}  {'PASS' if ok else 'FAIL'}")
    linie += ["-" * 100, f"PODSUMOWANIE: {n_ok}/{n_all} sprawdzen zaliczonych"]
    tekst = "\n".join(linie)
    print(tekst)
    (WYNIKI / "raport_weryfikacji.txt").write_text(tekst + "\n", encoding="utf-8")
    return 0 if n_ok == n_all else 1


if __name__ == "__main__":
    sys.exit(main())
