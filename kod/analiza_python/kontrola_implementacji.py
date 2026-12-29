# -*- coding: utf-8 -*-
"""
kontrola_implementacji.py - UNiOP 2026, SPRAWDZENIE POPRAWNOSCI NA NAGRANIU Z PLYTKI - rozdz. 5
==============================================================================================

Uruchomienie:  python kontrola_implementacji.py nagrania/obrot.csv  [kolejne pliki...]

Dla kazdego nagrania:
  1. kompletnosc danych: luki w numerze probki k, statystyka dt, udzial k_a = 0,
  2. niezmiennik |q| = 1 w metodzie M,
  3. plytka vs Python: te same probki przeliczone implementacja referencyjna (orientacja.py)
     z tymi samymi alfa, beta i orientacja poczatkowa:
       - pojedynczy krok (stan Pythona przed krokiem = stan z plytki) - sprawdza wzory,
       - caly przebieg - sprawdza zgodnosc w czasie (dla metody E przy theta ~ 90 st. roznice
         zaokraglen float/double rosna, bo obliczenia sa tam zle uwarunkowane - to nie blad),
  4. Python vs biblioteka referencyjna ahrs (filtr Madgwicka): ten sam filtr bez progu |a|
     (ahrs go nie ma) na tych samych danych - roznica powinna byc na poziomie zaokraglen,
  5. czas jednej iteracji na mikrokontrolerze (licznik cykli DWT, 64 MHz): mediana, 99. percentyl
     i maksimum dla krokow E [E1-E7] i M [M1-M9]. Czas przeliczenia q -> katy [M10] podaje
     tabela plytki (tryb 't', wiersz diagnostyczny co 5 s).
Wynik: wyniki/kontrola_<nazwa>.txt (+ histogram czasu iteracji .png)
"""
from __future__ import annotations

import argparse
import math

import numpy as np

import orientacja as ori
import wspolne as ws


def czas_iteracji(nag: ws.Nagranie) -> dict | None:
    if not (np.any(nag.cykleE > 0) and np.any(nag.cykleM > 0)):
        return None
    wyn = {}
    for nazwa, c in [("E", nag.cykleE), ("M", nag.cykleM)]:
        us = c[c > 0] / ws.ZEGAR_MHZ
        wyn[nazwa] = dict(mediana=float(np.median(us)), p99=float(np.percentile(us, 99)), maks=float(np.max(us)),
                          srednia=float(np.mean(us)), us=us)
    return wyn


def analizuj(plik, rysuj: bool = True) -> dict:
    nag = ws.wczytaj(plik)
    r = ws.Raport(f"kontrola_{nag.nazwa}", "KONTROLA IMPLEMENTACJI NA NAGRANIU Z PLYTKI")
    ws.opis_nagrania(nag, r)
    wynik = dict(nazwa=nag.nazwa)

    # 1. kompletnosc
    dk = np.diff(nag.k)
    luki = int(np.sum(dk[dk > 1] - 1))
    dt_ms = nag.dt * 1e3
    r()
    r("1. KOMPLETNOSC DANYCH")
    r(f"   utracone wiersze (luki w k): {luki}  ({100 * luki / max(1, len(nag) + luki):.3f} %)")
    r(f"   dt [ms]: mediana {np.median(dt_ms):.3f}, min {dt_ms.min():.3f}, maks {dt_ms.max():.3f}, "
      f"probki z dt > 15 ms: {int(np.sum(dt_ms > 15))}")
    r(f"   korekcja z akcelerometru pominieta (k_a = 0): {100 * np.mean(~nag.ka):.1f} % probek")
    wynik["luki"] = luki

    # 2. niezmiennik |q| = 1
    nq = np.abs(np.linalg.norm(nag.QM, axis=1) - 1.0)
    r()
    r("2. NIEZMIENNIK |q| = 1 (metoda M, po normalizacji [M9])")
    r(f"   maks. ||q| - 1| = {nq.max():.2e}  (zapis CSV ma 7 cyfr po przecinku -> spodziewane < 1e-6)")
    wynik["norma_q"] = float(nq.max())

    # 3. plytka vs Python
    pe = ori.ParametryEuler(alfa=nag.alfa)
    pm = ori.ParametryMadgwick(beta=nag.beta)
    pw = ori.ParametryWspolne()
    ref = ori.przetworz_nagranie(nag.dt, nag.omega, nag.a, nag.phi0, nag.theta0, par_e=pe, par_m=pm, par_w=pw)
    QE = nag.QE
    eE_cal = ws.kat_deg(QE, ref["q_euler"])
    eM_cal = ws.kat_deg(nag.QM, ref["q_madgwick"])
    ka_zg = float(np.mean(ref["korekcja"] == nag.ka))
    lE, lM = np.empty(len(nag) - 1), np.empty(len(nag) - 1)
    for j in range(1, len(nag)):
        fe, fm = ori.FiltrKomplementarnyEuler(pe), ori.FiltrMadgwick6DOF(pm)
        fe.inicjalizuj(*nag.E[j - 1])
        fm.inicjalizuj(nag.QM[j - 1])
        fe.krok(nag.omega[j], nag.a[j], nag.dt[j], bool(nag.ka[j]))
        fm.krok(nag.omega[j], nag.a[j], nag.dt[j], bool(nag.ka[j]))
        lE[j - 1] = ws.kat_deg(fe.kwaternion(), QE[j])
        lM[j - 1] = ws.kat_deg(fm.q, nag.QM[j])
    r()
    r("3. PLYTKA (C++, float) vs PYTHON (orientacja.py, double) - te same probki, te same parametry")
    r(f"   zgodnosc znacznika k_a: {100 * ka_zg:.2f} % probek")
    r(f"   pojedynczy krok: E maks {lE.max():.1e} deg (99,9 %: {np.quantile(lE, 0.999):.1e}),"
      f"  M maks {lM.max():.1e} deg (99,9 %: {np.quantile(lM, 0.999):.1e})")
    r(f"   caly przebieg:   E maks {eE_cal.max():.1e} deg,  M maks {eM_cal.max():.1e} deg")
    if eE_cal.max() > 0.05 and np.max(np.abs(nag.E[:, 1])) > 80 * ws.DEG:
        r("   (E: w nagraniu |theta| > 80 st. - tam male roznice zaokraglen sa wzmacniane przez 1/cos(theta),")
        r("    dlatego o poprawnosci wzorow E swiadczy test pojedynczego kroku)")
    ok3 = lE.max() < 0.01 and lM.max() < 0.01
    r(f"   wniosek: {'ZGODNE' if ok3 else 'ROZBIEZNE - sprawdz parametry/wersje szkicu'} (prog pojedynczego kroku 0,01 deg)")
    wynik.update(krok_E=float(lE.max()), krok_M=float(lM.max()), caly_E=float(eE_cal.max()), caly_M=float(eM_cal.max()))

    # 4. Python vs ahrs
    r()
    r("4. FILTR MADGWICKA: PYTHON vs BIBLIOTEKA REFERENCYJNA ahrs (bez progu |a|, te same dane)")
    try:
        from ahrs.filters import Madgwick
        w = ori.przetworz_nagranie(nag.dt, nag.omega, nag.a, nag.phi0, nag.theta0, par_m=pm,
                                   par_w=ori.ParametryWspolne(brama_akcelerometru=False))
        fa = Madgwick(gain=nag.beta, frequency=1.0 / float(np.median(nag.dt)))
        q = ori.euler_do_kw(nag.phi0, nag.theta0, 0.0)
        Qa = np.empty_like(w["q_madgwick"])
        for k in range(len(nag)):
            q = fa.updateIMU(q, gyr=nag.omega[k], acc=nag.a[k], dt=float(nag.dt[k]))
            Qa[k] = q
        ea = ws.kat_deg(w["q_madgwick"], Qa)
        r(f"   maks. kat miedzy wynikami: {ea.max():.2e} deg  -> {'ZGODNE' if ea.max() < 1e-6 else 'ROZBIEZNE'}")
        wynik["ahrs"] = float(ea.max())
    except ImportError:
        r("   biblioteka ahrs niedostepna - zainstaluj: pip install ahrs")
        wynik["ahrs"] = float("nan")

    # 5. czas iteracji
    r()
    r("5. CZAS JEDNEJ ITERACJI NA MIKROKONTROLERZE (licznik cykli DWT, 64 MHz)")
    ci = czas_iteracji(nag)
    if ci is None:
        r("   brak pomiaru (kolumny cykle_E/cykle_M = 0: dane syntetyczne albo rdzen bez DWT)")
    else:
        r(f"   {'krok':28s}{'mediana [us]':>14s}{'99. perc. [us]':>16s}{'maks. [us]':>12s}")
        r(f"   {'E: [E1]-[E7] (Euler)':28s}{ci['E']['mediana']:14.2f}{ci['E']['p99']:16.2f}{ci['E']['maks']:12.2f}")
        r(f"   {'M: [M1]-[M9] (Madgwick)':28s}{ci['M']['mediana']:14.2f}{ci['M']['p99']:16.2f}{ci['M']['maks']:12.2f}")
        r(f"   stosunek median M/E: {ci['M']['mediana'] / ci['E']['mediana']:.2f};  okres probkowania 10 000 us"
          f" -> oba kroki zajmuja {100 * (ci['E']['mediana'] + ci['M']['mediana']) / 1e4:.2f} % czasu procesora")
        wynik.update(czas_E=ci["E"]["mediana"], czas_M=ci["M"]["mediana"], czas_E_maks=ci["E"]["maks"],
                     czas_M_maks=ci["M"]["maks"])
        if rysuj:
            plt = ws.styl_wykresow()
            fig, ax = plt.subplots(figsize=(7, 3.2))
            hi = max(ci["E"]["p99"], ci["M"]["p99"]) * 1.3
            bins = np.linspace(0, hi, 60)
            ax.hist(np.clip(ci["E"]["us"], 0, hi), bins=bins, color=ws.KOLOR_E, alpha=0.7, label="E [E1]-[E7]")
            ax.hist(np.clip(ci["M"]["us"], 0, hi), bins=bins, color=ws.KOLOR_M, alpha=0.7, label="M [M1]-[M9]")
            ax.set_xlabel("czas iteracji [µs]")
            ax.set_ylabel("liczba próbek")
            ax.set_title(f"Czas iteracji na nRF52840 – {nag.nazwa}")
            ax.legend()
            fig.tight_layout()
            ws.zapisz_wykres(fig, f"czas_iteracji_{nag.nazwa}")
            plt.close(fig)
    r.zapisz()
    return wynik


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Kontrola implementacji na nagraniu z plytki")
    ap.add_argument("pliki", nargs="+", help="nagrania CSV")
    ap.add_argument("--bez-wykresu", action="store_true")
    arg = ap.parse_args()
    for p in arg.pliki:
        analizuj(p, rysuj=not arg.bez_wykresu)
        print()
