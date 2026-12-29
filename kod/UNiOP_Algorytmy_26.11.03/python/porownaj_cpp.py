# -*- coding: utf-8 -*-
"""
porownaj_cpp.py - UNiOP 2026: zgodnosc rdzenia C++ (float32) z implementacja w Pythonie (float64)
==============================================================================================

1) kompiluje cpp/test_zgodnosci.cpp (g++ lub clang++, ostre ostrzezenia, -Werror),
2) dla scenariuszy S2-S5 uruchamia obie implementacje na tych samych danych:
   - tryb "pojedynczy krok": C++ dostaje stan z Pythona przed kazdym krokiem
     -> sprawdza, czy kazdy krok liczy to samo (niezaleznie od kumulacji zaokraglen),
   - tryb "caly przebieg": C++ przenosi wlasny stan w float32
     -> pokazuje, ile wynosi roznica po tysiacach krokow,
3) zapisuje wyniki/raport_cpp.txt. Kod wyjscia 0 = zgodnosc w granicach progow.

Wymaga kompilatora C++ (Linux/macOS: g++/clang++; Windows: np. MinGW-w64 lub MSYS2).
"""
from __future__ import annotations

import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

import orientacja as ori
import symulator_imu as sim

KATALOG = Path(__file__).resolve().parent
CPP = KATALOG.parent / "cpp"
WYNIKI = KATALOG / "wyniki"
ALFA, BETA = 0.98, 0.10


def kompiluj(cel: Path) -> None:
    kompilator = shutil.which("g++") or shutil.which("clang++")
    if kompilator is None:
        raise SystemExit("Brak kompilatora C++ (g++ / clang++) - test pominiety.")
    cmd = [kompilator, "-std=c++11", "-O2", "-Wall", "-Wextra", "-Wconversion",
           "-Wdouble-promotion", "-Wshadow", "-Werror",
           str(CPP / "test_zgodnosci.cpp"), "-o", str(cel)]
    subprocess.run(cmd, check=True)


def uruchom_cpp(exe: Path, nag: sim.Nagranie, tryb: int, stan=None) -> np.ndarray:
    with tempfile.TemporaryDirectory() as d:
        we, wy = Path(d) / "we.txt", Path(d) / "wy.txt"
        with open(we, "w") as f:
            f.write(f"{len(nag.dt)} {tryb} {nag.phi0:.9g} {nag.theta0:.9g} {ALFA} {BETA} 1\n")
            for k in range(len(nag.dt)):
                wiersz = [nag.dt[k], *nag.omega_m[k], *nag.a_m[k]]
                if tryb == 1:
                    wiersz += list(stan[k])
                f.write(" ".join(f"{x:.9g}" for x in wiersz) + "\n")
        subprocess.run([str(exe), str(we), str(wy)], check=True)
        return np.loadtxt(wy)


def main() -> int:
    WYNIKI.mkdir(exist_ok=True)
    katalog_tmp = tempfile.TemporaryDirectory()
    exe = Path(katalog_tmp.name) / ("test_zgodnosci.exe" if sys.platform.startswith("win") else "test_zgodnosci")
    kompiluj(exe)
    linie = ["UNiOP 2026 - zgodnosc rdzenia C++ (float32) z Pythonem (float64)",
             f"alfa = {ALFA}, beta = {BETA} rad/s; e - blad katowy miedzy wynikami [deg]", "=" * 92,
             f"{'scenariusz':<20}{'tryb':<16}{'k_a rozne':>10}{'max e (E)':>14}{'max e (M)':>14}{'wynik':>10}",
             "-" * 92]
    wszystko_ok = True
    scen = [sim.scenariusz_obrot_i_powrot(), sim.scenariusz_gwaltowny(),
            sim.scenariusz_gladki(), sim.scenariusz_osobliwosc()]
    for nag in scen:
        # referencja w Pythonie + stan PRZED kazdym krokiem (do trybu pojedynczego kroku)
        fe = ori.FiltrKomplementarnyEuler(ori.ParametryEuler(alfa=ALFA))
        fm = ori.FiltrMadgwick6DOF(ori.ParametryMadgwick(beta=BETA))
        fe.inicjalizuj(nag.phi0, nag.theta0, 0.0)
        fm.inicjalizuj(ori.euler_do_kw(nag.phi0, nag.theta0, 0.0))
        n = len(nag.dt)
        stan = np.empty((n, 7))
        QE, QM, KA = np.empty((n, 4)), np.empty((n, 4)), np.empty(n, dtype=bool)
        par_w = ori.ParametryWspolne()
        for k in range(n):
            stan[k] = [*fe.katy(), *fm.q]
            KA[k] = ori.akcelerometr_wiarygodny(nag.a_m[k], par_w)
            fe.krok(nag.omega_m[k], nag.a_m[k], nag.dt[k], KA[k])
            fm.krok(nag.omega_m[k], nag.a_m[k], nag.dt[k], KA[k])
            QE[k], QM[k] = fe.kwaternion(), fm.q
        osobliwy = nag.nazwa.startswith("S4")
        for tryb, opis in ((1, "pojedynczy krok"), (0, "caly przebieg")):
            wy = uruchom_cpp(exe, nag, tryb, stan)
            rozne_ka = int(np.sum(wy[:, 0].astype(bool) != KA))
            eE = float(np.max(np.degrees(ori.blad_katowy(wy[:, 4:8], QE))))
            eM = float(np.max(np.degrees(ori.blad_katowy(wy[:, 8:12], QM))))
            if tryb == 1:
                ok = rozne_ka == 0 and eE < 0.01 and eM < 1e-3
            else:
                ok = rozne_ka <= 2 and ((eE < 0.05 and eM < 0.05) or osobliwy)
            if tryb == 0 and osobliwy:
                opis += "*"
            wszystko_ok &= ok
            linie.append(f"{nag.nazwa:<20}{opis:<16}{rozne_ka:>10d}{eE:>14.2e}{eM:>14.2e}{'PASS' if ok else 'FAIL':>10}")
    linie += ["-" * 92,
              "Progi: pojedynczy krok - E < 0.01 deg (w poblizu theta=90 st. tan(theta) do 1000 wzmacnia",
              "zaokraglenia float), M < 0.001 deg; caly przebieg - E i M < 0.05 deg.",
              "* S4 (przejscie przez theta = 90 st.): obliczenia E sa tam zle uwarunkowane, wiec roznice",
              "  float/double moga narastac - wynik informacyjny, liczy sie zgodnosc pojedynczych krokow.",
              f"PODSUMOWANIE: {'ZGODNE' if wszystko_ok else 'NIEZGODNE'}"]
    tekst = "\n".join(linie)
    print(tekst)
    (WYNIKI / "raport_cpp.txt").write_text(tekst + "\n", encoding="utf-8")
    return 0 if wszystko_ok else 1


if __name__ == "__main__":
    sys.exit(main())
