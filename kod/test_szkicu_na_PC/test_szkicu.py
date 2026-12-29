# -*- coding: utf-8 -*-
"""
test_szkicu.py - UNiOP 2026: sprawdzenie CALEGO szkicu UNiOP_Orientacja.ino na komputerze
=========================================================================================

Szkic (bez zadnych zmian) jest kompilowany na komputer razem z atrapa Arduino i biblioteki
LSM6DS3 (katalog atrapa/). Atrapa czujnika zwraca surowe wskazania (a [g] PRZED kalibracja
6-pozycyjna, omega [deg/s] z biasem, kwantyzacja jak w bibliotece) dla znanej trajektorii
ze scenariuszy symulator_imu.py. Dzieki temu sprawdzane sa wszystkie kroki programu
na plytke: [I1] bias zyroskopu, [I2]-[I3] orientacja poczatkowa, [A1]-[A5] (w tym
przepelnienie micros() i odrzucanie blednych odczytow), [E1]-[E8], [M1]-[M10] i zapis CSV.

Testy (scenariusze S2, S3, S4 oraz S5 - bardzo szybki ruch z nasyceniem czujnika):
  1. wiersze CSV: ciaglosc numeru probki k, dt, t_s, |q| = 1,
  2. k_a z plytki == k_a z implementacji referencyjnej (orientacja.py),
  3. pojedynczy krok: stan Pythona przed krokiem = stan wypisany przez szkic -> roznica jednego kroku,
  4. caly przebieg: Python liczy od orientacji poczatkowej z naglowka CSV,
  5. bias [I1] i orientacja [I2] wzgledem wartosci prawdziwych, blad obu metod wzgledem prawdy.

Uruchomienie (w tym katalogu; wymaga g++ oraz numpy i scipy):
    python test_szkicu.py            # testy S2, S3, S4
    python test_szkicu.py --demo     # dodatkowo pliki demonstracyjne dla programu Processing

Katalog z orientacja.py i symulator_imu.py: ../UNiOP_Algorytmy_26.11.03/python
(albo ../../UNiOP_Algorytmy_26.11.03/python, albo ../../UNIOP/UNiOP_Algorytmy_26.11.03/python)
"""
from __future__ import annotations

import math
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

KATALOG = Path(__file__).resolve().parent
SZKIC = KATALOG.parent / "UNiOP_Orientacja"
PYTHON_REF = KATALOG.parent / "UNiOP_Algorytmy_26.11.03" / "python"   # uklad repozytorium UNIOP_github
if not PYTHON_REF.exists():
    PYTHON_REF = KATALOG.parents[1] / "UNiOP_Algorytmy_26.11.03" / "python"
if not PYTHON_REF.exists():                  # folder z algorytmami w Pulpit/UNIOP
    PYTHON_REF = KATALOG.parents[1] / "UNIOP" / "UNiOP_Algorytmy_26.11.03" / "python"
DEMO = KATALOG.parent / "UNiOP_Wizualizacja" / "data"
sys.path.insert(0, str(PYTHON_REF))
import orientacja as ori          # noqa: E402
import symulator_imu as sim       # noqa: E402

DEG = ori.DEG
OFFSET = np.array([-0.0002655, -0.0015311, 0.0544855])   # tabela 2 raportu
SKALA = np.array([0.9914756, 0.9957497, 0.9990954])
B_G_DPS = np.array([0.60, -0.40, 0.30])                    # bias zyroskopu (usuwany w [I1])
T_PRE = 11.0                      # spoczynek przed ruchem: [I1] + [I2] trwaja ok. 8,7 s
T0_US = 2**32 - 12_000_000        # micros() przepelnia sie w trakcie pracy filtrow
FS_SWIATA = 1000.0


def scenariusz(nazwa):
    X, Y, Z = sim.X, sim.Y, sim.Z
    if nazwa == "S4":
        kol = dict(amp_omega_dps=(3.0, 2.0, 4.0), f_omega_hz=(0.7, 0.9, 0.5), amp_a_g=(0, 0, 0))
        seg = [sim.Spoczynek(2.0, "start"),
               sim.Obrot(2.0, "Y+80", Y, 80.0), sim.Drgania(3.0, "postoj_80", **kol), sim.Obrot(2.0, "Y-80", Y, -80.0),
               sim.Spoczynek(3.0, "powrot_80"),
               sim.Obrot(2.0, "Y+89", Y, 89.0), sim.Drgania(3.0, "postoj_89", **kol), sim.Obrot(2.0, "Y-89", Y, -89.0),
               sim.Spoczynek(3.0, "powrot_89"),
               sim.Obrot(2.0, "Y+100", Y, 100.0), sim.Drgania(3.0, "postoj_100", **kol), sim.Obrot(2.0, "Y-100", Y, -100.0),
               sim.Spoczynek(5.0, "powrot_100")]
        return seg, ori.euler_do_kw(3.0 * DEG, 0.0, 0.0), "S4 - pochylenie do 80, 89 i 100 st. (przejscie przez theta = 90 st.) z powrotami"
    if nazwa == "S3":
        return ([sim.Spoczynek(2.0, "start"), sim.Drgania(6.0, "drgania"), sim.Spoczynek(12.0, "po_ruchu")],
                np.array([1.0, 0, 0, 0]),
                "S3 - 6 s gwaltownego ruchu (do 250 deg/s, przyspieszenia liniowe do ok. 1 g), potem spoczynek")
    if nazwa == "S2":
        seg = [sim.Spoczynek(2.0, "start"),
               sim.Obrot(2.0, "Z+90", Z, 90.0), sim.Spoczynek(3.0, "k1"), sim.Obrot(2.0, "Z-90", Z, -90.0), sim.Spoczynek(3.0, "k2"),
               sim.Obrot(2.0, "X+90", X, 90.0), sim.Spoczynek(3.0, "k3"), sim.Obrot(2.0, "X-90", X, -90.0), sim.Spoczynek(3.0, "k4"),
               sim.Obrot(2.0, "Y+60", Y, 60.0), sim.Spoczynek(3.0, "k5"), sim.Obrot(2.0, "Y-60", Y, -60.0), sim.Spoczynek(5.0, "k6")]
        return seg, np.array([1.0, 0, 0, 0]), "S2 - obroty o 90 st. wokol Z, 90 st. wokol X i 60 st. wokol Y z powrotami"
    if nazwa == "S5":
        szybki = dict(amp_omega_dps=(1700.0, 1300.0, 2150.0), f_omega_hz=(4.0, 5.0, 3.0),
                      amp_a_g=(9.0, 7.0, 6.0), f_a_hz=(5.0, 4.0, 6.0))
        return ([sim.Spoczynek(2.0, "start"), sim.Drgania(4.0, "bardzo_szybki", **szybki), sim.Spoczynek(6.0, "po_ruchu")],
                np.array([1.0, 0, 0, 0]),
                "S5 - 4 s bardzo szybkiego ruchu (do ok. 2150 deg/s, przyspieszenia liniowe do ok. 10 g)")
    raise ValueError(nazwa)


def generuj_swiat(nazwa, katalog: Path):
    """Probki 1 kHz: surowe wskazania czujnika + orientacja prawdziwa."""
    seg, q0, opis = scenariusz(nazwa)
    seg = [sim.Spoczynek(T_PRE, "pre")] + seg
    T = sum(s.T for s in seg)
    n = int(round(T * FS_SWIATA))
    t = np.arange(n) / FS_SWIATA
    Q = np.empty((n, 4)); W = np.zeros((n, 3)); A = np.zeros((n, 3))
    q_s, t0 = ori.kw_normalizuj(q0), 0.0
    for s in seg:
        idx = np.nonzero((t >= t0 - 1e-12) & (t < t0 + s.T - 1e-12))[0]
        tl = t[idx] - t0
        Qs, q_s = sim._calkuj_segment(s, q_s, tl)
        Q[idx] = Qs; W[idx] = s.omega(tl).T; A[idx] = s.a_lin(tl).T
        t0 += s.T
    rng = np.random.default_rng(7)
    zmiana = np.where(t[:, None] > 10.0, np.array([0.010, -0.010, 0.020]), 0.0)   # zmiana biasu po [I1]
    w_raw = W / DEG + B_G_DPS + zmiana + rng.normal(0, 0.07, (n, 3))               # [deg/s]
    R = np.array([ori.macierz_obrotu(q) for q in Q])
    a_corr = np.einsum("nji,nj->ni", R, A - ori.G_WEKTOR) / ori.G0
    a_corr += np.array([0.002, -0.001, 0.003]) + rng.normal(0, 0.003, (n, 3))     # resztkowy bias i szum [g]
    a_raw = a_corr / SKALA + OFFSET                                                # odwrotnosc kroku [A2]
    plik = katalog / f"swiat_{nazwa}.txt"
    np.savetxt(plik, np.column_stack([t * 1e6, a_raw, w_raw]), fmt="%.9g")
    return plik, t, Q, T, opis


def kompiluj(katalog: Path) -> Path:
    gpp = shutil.which("g++") or shutil.which("clang++")
    if gpp is None:
        raise SystemExit("Brak kompilatora g++ / clang++")
    exe = katalog / ("uruchom_szkic.exe" if sys.platform.startswith("win") else "uruchom_szkic")
    subprocess.run([gpp, "-std=gnu++17", "-O2", "-Wall", "-Wextra", "-I", str(KATALOG / "atrapa"), "-I", str(SZKIC),
                    "-x", "c++", str(KATALOG / "uruchom_szkic.cpp"), "-o", str(exe)], check=True)
    return exe


def czytaj_csv(tekst: str):
    linie = tekst.splitlines()
    i0 = max(i for i, l in enumerate(linie) if l.startswith("t_s,"))
    kom = [l for l in linie[:i0] if l.startswith("# orientacja poczatkowa")][-1]
    phi0 = float(re.search(r"phi0=([-0-9.]+)", kom).group(1))
    theta0 = float(re.search(r"theta0=([-0-9.]+)", kom).group(1))
    kol = {n: i for i, n in enumerate(linie[i0].split(","))}
    D = np.array([[float(x) for x in l.split(",")] for l in linie[i0 + 1:] if l and l[0].isdigit()])
    bias = [l for l in linie if l.startswith("# [I1] bias przyjety")]
    return linie, i0, kol, D, phi0, theta0, bias


def test(nazwa, exe, katalog, demo=False):
    plik, ts, Qt, T, opis = generuj_swiat(nazwa, katalog)
    r = subprocess.run([str(exe), str(plik), str(T0_US), str(T), "0:c"], capture_output=True, text=True, check=True)
    t_init = float([l for l in r.stderr.splitlines() if l.startswith("t_init_swiata")][0].split()[1])
    linie, i0, c, D, phi0, theta0, bias = czytaj_csv(r.stdout)
    t, dt, k = D[:, c["t_s"]], D[:, c["dt_s"]], D[:, c["k"]]
    W = D[:, [c["wx"], c["wy"], c["wz"]]]; A = D[:, [c["ax"], c["ay"], c["az"]]]
    E = D[:, [c["phi_E"], c["theta_E"], c["psi_E"]]]
    QM = D[:, [c["q0_M"], c["q1_M"], c["q2_M"], c["q3_M"]]]
    ka = D[:, c["k_a"]].astype(bool)
    wyn = {}
    wyn["ciaglosc k"] = bool(np.all(np.diff(k) == 1))
    wyn["dt w [9,9; 10,1] ms"] = bool(np.all((dt > 0.0099) & (dt < 0.0101)))
    wyn["|q|-1 < 1e-6"] = bool(np.max(np.abs(np.linalg.norm(QM, axis=1) - 1)) < 1e-6)
    # caly przebieg w Pythonie od orientacji z naglowka
    ref = ori.przetworz_nagranie(dt, W, A, phi0, theta0)
    wyn["k_a zgodne"] = bool(np.array_equal(ref["korekcja"], ka))
    QE = ori.euler_do_kw_tablica(E)
    QMn = QM / np.linalg.norm(QM, axis=1)[:, None]
    eE_cal = np.degrees(ori.blad_katowy(QE, ref["q_euler"])).max()
    eM_cal = np.degrees(ori.blad_katowy(QMn, ref["q_madgwick"])).max()
    # pojedynczy krok
    # (kierunek korekcji M to grad/|grad| [M6] - gdy |grad| jest bliskie zera, kierunek jest zle
    #  uwarunkowany i zaokraglenia float/zapisu CSV zmieniaja go wyraznie; dlatego prog M dotyczy
    #  99,9 % krokow, a dla wszystkich krokow sprawdzany jest prog 0,01 deg)
    pw = ori.ParametryWspolne()
    lE, lM, lG = [], [], []
    for j in range(1, len(D)):
        fe = ori.FiltrKomplementarnyEuler(); fm = ori.FiltrMadgwick6DOF()
        fe.inicjalizuj(*E[j - 1]); fm.inicjalizuj(QM[j - 1])
        kaj = ori.akcelerometr_wiarygodny(A[j], pw)
        fe.krok(W[j], A[j], dt[j], kaj); fm.krok(W[j], A[j], dt[j], kaj)
        lE.append(float(np.degrees(np.ravel(ori.blad_katowy(fe.kwaternion()[None], QE[j][None]))[0])))
        lM.append(float(np.degrees(np.ravel(ori.blad_katowy(fm.q[None], QMn[j][None]))[0])))
        q0, q1, q2, q3 = QMn[j - 1]; an = A[j] / np.linalg.norm(A[j])
        f = [2 * (q1 * q3 - q0 * q2) - an[0], 2 * (q0 * q1 + q2 * q3) - an[1], 1 - 2 * (q1 * q1 + q2 * q2) - an[2]]
        g = [-2 * q2 * f[0] + 2 * q1 * f[1], 2 * q3 * f[0] + 2 * q0 * f[1] - 4 * q1 * f[2],
             -2 * q0 * f[0] + 2 * q3 * f[1] - 4 * q2 * f[2], 2 * q1 * f[0] + 2 * q2 * f[1]]
        lG.append(float(np.linalg.norm(g)))
    lE, lM, lG = np.array(lE), np.array(lM), np.array(lG)
    eE1, eM1, eM999 = lE.max(), lM.max(), float(np.quantile(lM, 0.999))
    wyn["pojedynczy krok: E < 0,01 deg; M < 0,001 deg (99,9 % krokow), M < 0,01 deg (wszystkie)"] = \
        eE1 < 0.01 and eM999 < 0.001 and eM1 < 0.01
    if nazwa == "S5":
        # Szybki obrot wokol kilku osi przeprowadza metode E przez theta = +-90 st.: tam obliczenia
        # E sa zle uwarunkowane (1/cos theta do 1000), wiec roznice zaokraglen float (szkic) i double
        # (Python) rosna bez ograniczen - porownanie calego przebiegu ma sens tylko dla metody M.
        # Poprawnosc E sprawdza test pojedynczego kroku powyzej.
        wyn["caly przebieg: M < 0,05 deg (E - patrz komentarz)"] = eM_cal < 0.05
    else:
        wyn["caly przebieg: E i M < 0,05 deg"] = eE_cal < 0.05 and eM_cal < 0.05
    # prawda
    tq = t_init + t + 0.0003
    idx = np.clip(np.round(tq * FS_SWIATA).astype(int), 0, len(ts) - 1)
    QR = Qt[idx]
    eEt = np.degrees(ori.blad_katowy(QE, QR)); eMt = np.degrees(ori.blad_katowy(QMn, QR))
    b = np.array([float(x) for x in re.findall(r"[-0-9.]+", bias[-1].split("=")[1])[:3]]) if bias else np.full(3, np.nan)
    print(f"\n{nazwa}: {opis}")
    print(f"  {len(D)} probek; [I1] b_g = {np.round(b / DEG, 3)} deg/s (prawda {B_G_DPS}); "
          f"[I2] phi0 = {math.degrees(phi0):.3f} deg, theta0 = {math.degrees(theta0):.3f} deg")
    print(f"  szkic vs Python: pojedynczy krok E {eE1:.1e} / M {eM1:.1e} deg (99,9 %: {eM999:.1e}, |grad f| w najgorszym"
          f" kroku M {lG[np.argmax(lM)]:.1e}); caly przebieg E {eE_cal:.1e} / M {eM_cal:.1e} deg")
    print(f"  blad wzgledem prawdy: E maks {eEt.max():.2f} / RMS {np.sqrt(np.mean(eEt**2)):.2f} deg;"
          f"  M maks {eMt.max():.2f} / RMS {np.sqrt(np.mean(eMt**2)):.2f} deg;  k_a = 0: {np.sum(~ka)} probek")
    for n, ok in wyn.items():
        print(f"    [{'PASS' if ok else 'FAIL'}] {n}")
    if demo and nazwa in ("S2", "S3", "S4"):
        j0 = max(i for i, l in enumerate(linie[:i0]) if l.startswith("# UNiOP 2026 - zapis z plytki"))
        wy = ["# UNiOP 2026 - DEMO (dane syntetyczne, nie pomiar): " + opis,
              "# wejscie: symulator_imu.py (model pomiaru z rozdz. 2.3, szum i bias jak w rozdz. 6); wyniki obliczyl szkic",
              "# UNiOP_Orientacja uruchomiony na komputerze z atrapa czujnika - te same obliczenia co na plytce;",
              "# kolumny q0_ref..q3_ref - orientacja prawdziwa (znana tylko w symulacji)"]
        wy += linie[j0 + 1:i0] + [linie[i0] + ",q0_ref,q1_ref,q2_ref,q3_ref"]
        dane = [l for l in linie[i0 + 1:] if l and l[0].isdigit()]
        for l, tt in zip(dane, tq):
            x = tt * FS_SWIATA; i = min(max(int(np.floor(x)), 0), len(ts) - 2); f = x - i
            q = (1 - f) * Qt[i] + f * Qt[i + 1]; q /= np.linalg.norm(q)
            wy.append(l + "," + ",".join(f"{v:.7f}" for v in q))
        nazwy = {"S4": "demo_S4_osobliwosc.csv", "S3": "demo_S3_gwaltowny_ruch.csv", "S2": "demo_S2_obroty.csv"}
        (DEMO / nazwy[nazwa]).write_text("\n".join(wy) + "\n", encoding="utf-8", newline="\n")
        print(f"  zapisano plik demonstracyjny: {nazwy[nazwa]}")
    return all(wyn.values())


def main() -> int:
    demo = "--demo" in sys.argv
    with tempfile.TemporaryDirectory() as d:
        katalog = Path(d)
        exe = kompiluj(katalog)
        print("Szkic UNiOP_Orientacja.ino skompilowany na komputer z atrapa czujnika.")
        ok = all([test(n, exe, katalog, demo) for n in ("S2", "S3", "S4", "S5")])
        # odporosc: bledy I2C (co 997. odczyt), komendy z i p, wolny komputer
        r = subprocess.run([str(exe), str(katalog / "swiat_S2.txt"), str(T0_US), "45", "0:c,22:z,30:p,31:t", "997", "0.02"],
                           capture_output=True, text=True, check=True)
        bloki = r.stdout.count("\nt_s,")
        print(f"\nOdpornosc (bledy I2C co 997. odczyt, komendy c/z/p/t, wolny port 20 kB/s): "
              f"naglowki CSV {bloki} (oczekiwane 2), {r.stderr.strip().splitlines()[-1]}")
        ok = ok and bloki == 2
        # zawieszenie czujnika (jak na plytce: kazdy odczyt I2C bledny az do ponownego uruchomienia
        # czujnika) od 25 s do 26,2 s czasu swiata - szkic ma sam uruchomic czujnik i liczyc dalej
        r = subprocess.run([str(exe), str(katalog / "swiat_S2.txt"), str(T0_US), "40", "0:c", "0", "0.5", "25", "26.2"],
                           capture_output=True, text=True, check=True)
        linie = r.stdout.splitlines()
        i_bl = [i for i, l in enumerate(linie) if l.startswith("# BLAD: czujnik IMU nie odpowiada")]
        i_ok = [i for i, l in enumerate(linie) if l.startswith("# czujnik IMU dziala ponownie")]
        dane_po = [l for l in linie[i_ok[-1]:] if l and l[0].isdigit()] if i_ok else []
        k_po = [int(l.split(",")[-1]) for l in dane_po]
        ok_aw = bool(i_bl) and bool(i_ok) and len(dane_po) > 1000 and all(b - a == 1 for a, b in zip(k_po, k_po[1:]))
        print(f"Zawieszenie czujnika (25-26,2 s): prob uruchomienia {len(i_bl)}, udanych {len(i_ok)}, "
              f"wierszy danych po odzyskaniu {len(dane_po)} -> [{'PASS' if ok_aw else 'FAIL'}]")
        ok = ok and ok_aw
        # micros() jak w rdzeniu Seeed nRF52 z wlaczonym DWT: powrot do zera co 2^32/64 us = 67,1 s.
        # Przed poprawka 26.12.06 szkic przestawal mierzyc po pierwszym powrocie (ok. 1 min od startu).
        P = 67108864
        r = subprocess.run([str(exe), str(katalog / "swiat_S2.txt"), str(3 * P - 25_000_000), "150", "0:c", "0", "0.5",
                            "0", "0", str(P)], capture_output=True, text=True, check=True)
        d = [l.split(",") for l in r.stdout.splitlines() if l and l[0].isdigit()]
        t_ost = float(d[-1][0]) if d else 0.0
        dts = [float(x[1]) for x in d]
        kk = [int(x[-1]) for x in d]
        ok_z = t_ost > 130 and all(0.0099 < x < 0.0101 for x in dts) and all(b - a == 1 for a, b in zip(kk, kk[1:]))
        print(f"micros() co 67,1 s (dwa przepelnienia): {len(d)} wierszy, ostatni t = {t_ost:.1f} s -> [{'PASS' if ok_z else 'FAIL'}]")
        ok = ok and ok_z
    print("\nPODSUMOWANIE:", "WSZYSTKIE TESTY PASS" if ok else "SA BLEDY")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
