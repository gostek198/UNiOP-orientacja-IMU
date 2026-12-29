# -*- coding: utf-8 -*-
"""
test_spoczynku.py - UNiOP 2026, TEST SPOCZYNKU (dryf) - rozdz. 5 opisu projektu
==============================================================================

Jak nagrac:  plytka lezy nieruchomo kilka minut (np. 5 min) - po kalibracji [I1]-[I3]
             wcisnij R w programie Processing (albo zapisz CSV z trybu 'c' plytki).
Uruchomienie:  python test_spoczynku.py nagrania/spoczynek.csv

Co liczy:
  * dryf odchylenia psi [deg/min] obu metod - nachylenie prostej MNK dopasowanej do psi(t) [P3].
    Odchylenie nie jest korygowane (grawitacja nie niesie informacji o obrocie wokol pionu),
    wiec dryfuje w obu metodach - przyczyna jest resztkowy bias zyroskopu,
  * przewidywany dryf z resztkowego biasu: srednia omega w spoczynku rzutowana na pion,
  * stalosc przechylenia i pochylenia: srednia, odchylenie standardowe, zmiana poczatek-koniec,
  * kat miedzy orientacjami E i M (na poczatku i na koncu).
Wynik: wyniki/spoczynek_<nazwa>.txt i .png
"""
from __future__ import annotations

import argparse
import math

import numpy as np

import orientacja as ori
import wspolne as ws


def analizuj(plik, rysuj: bool = True) -> dict:
    nag = ws.wczytaj(plik)
    r = ws.Raport(f"spoczynek_{nag.nazwa}", "TEST SPOCZYNKU (dryf odchylenia, stalosc przechylenia i pochylenia)")
    ws.opis_nagrania(nag, r)

    t = nag.t - nag.t[0]
    w_dps = np.linalg.norm(nag.omega, axis=1) / ws.DEG
    max_w = float(np.max(w_dps))
    p99_w = float(np.percentile(w_dps, 99))
    if p99_w > 3.0:
        r(f"UWAGA: plytka nie byla nieruchoma (99. percentyl |omega| = {p99_w:.1f} deg/s) - wynik dryfu niewiarygodny.")

    psiE = nag.E[:, 2]
    EM = nag.EM
    psiM = EM[:, 2]
    dE = ori.dryf_odchylenia(t, psiE) / ws.DEG * 60.0
    dM = ori.dryf_odchylenia(t, psiM) / ws.DEG * 60.0

    # Przewidywany dryf: obrot wokol pionu wynika z rzutu predkosci katowej (resztkowego biasu)
    # na kierunek pionu w ukladzie plytki: psi_dot = omega . z_ciala / cos(theta) dla E
    # (w spoczynku obie metody daja w przyblizeniu omega . pion).
    pion = ws.pion_w_ciele(nag.QM)
    w_pion = np.sum(nag.omega * pion, axis=1)
    przew = float(np.mean(w_pion)) / ws.DEG * 60.0
    bias_res = nag.omega.mean(axis=0) / ws.DEG

    r()
    r(f"czas nagrania: {t[-1] / 60:.2f} min;  |omega| maks {max_w:.2f} deg/s, 99. percentyl {p99_w:.2f} deg/s")
    r(f"resztkowy bias zyroskopu (srednia omega po kalibracji [I1]) [deg/s]: "
      f"{bias_res[0]:+.4f} / {bias_res[1]:+.4f} / {bias_res[2]:+.4f}")
    r()
    r(f"{'miara':58s}{'E (Euler)':>14s}{'M (Madgwick)':>14s}")
    r("-" * 86)
    r(f"{'dryf odchylenia psi [deg/min] (prosta MNK)':58s}{dE:14.3f}{dM:14.3f}")
    r(f"{'przewidywany z resztkowego biasu [deg/min]':58s}{przew:14.3f}{przew:14.3f}")
    r(f"{'zmiana psi od poczatku do konca [deg]':58s}{math.degrees(np.unwrap(psiE)[-1] - psiE[0]):14.3f}"
      f"{math.degrees(np.unwrap(psiM)[-1] - psiM[0]):14.3f}")
    wynik = dict(nazwa=nag.nazwa, czas_min=t[-1] / 60, dryf_E=dE, dryf_M=dM, dryf_przew=przew)
    for i, (n, nazwa) in enumerate([("phi", "przechylenie phi"), ("theta", "pochylenie theta")]):
        xE = np.degrees(nag.E[:, i]) if i == 1 else np.degrees(np.unwrap(nag.E[:, i]))
        xM = np.degrees(EM[:, i]) if i == 1 else np.degrees(np.unwrap(EM[:, i]))
        r(f"{nazwa + ' - srednia [deg]':58s}{xE.mean():14.3f}{xM.mean():14.3f}")
        r(f"{nazwa + ' - odch. standardowe (szum) [deg]':58s}{xE.std():14.4f}{xM.std():14.4f}")
        n1 = max(1, int(len(t) * 0.05))
        r(f"{nazwa + ' - zmiana: ost. 5% minus pierwsze 5% [deg]':58s}"
          f"{xE[-n1:].mean() - xE[:n1].mean():14.4f}{xM[-n1:].mean() - xM[:n1].mean():14.4f}")
        wynik[f"std_{n}_E"], wynik[f"std_{n}_M"] = float(xE.std()), float(xM.std())
    eEM = ws.kat_deg(nag.QE, nag.QM)
    r(f"{'kat miedzy E i M: poczatek / koniec [deg]':58s}{eEM[0]:14.3f}{eEM[-1]:14.3f}")
    if nag.QR is not None:
        eE, eM = ws.kat_deg(nag.QE, nag.QR), ws.kat_deg(nag.QM, nag.QR)
        r(f"{'blad wzgledem prawdy na koncu [deg] (dane syntetyczne)':58s}{eE[-1]:14.3f}{eM[-1]:14.3f}")
    r(f"{'udzial probek z korekcja k_a = 1 [%]':58s}{100 * nag.ka.mean():14.1f}{100 * nag.ka.mean():14.1f}")
    r()
    r("Interpretacja: dryf odchylenia jest spodziewany w obu metodach (brak magnetometru) i powinien byc")
    r("zblizony do przewidywanego z resztkowego biasu. Odchylenie std przechylenia i pochylenia to szum")
    r("estymaty w spoczynku - filtr komplementarny (stala waga 1-alfa) zwykle daje mniejszy szum niz Madgwick.")
    r.zapisz()

    if rysuj:
        plt = ws.styl_wykresow()
        fig, ax = plt.subplots(3, 1, figsize=(9, 7.5), sharex=True)
        tm = t / 60
        for x, kol, et, d in [(psiE, ws.KOLOR_E, "E", dE), (psiM, ws.KOLOR_M, "M (z q)", dM)]:
            y = np.degrees(np.unwrap(x))
            ax[0].plot(tm, y, color=kol, lw=1.0, label=f"{et}: dryf {d:.2f} °/min")
            wsp = np.polyfit(t, y, 1)
            ax[0].plot(tm, np.polyval(wsp, t), color=kol, lw=0.8, ls="--")
        ax[0].set_ylabel("odchylenie ψ [°]")
        ax[0].set_title(f"Test spoczynku – {nag.nazwa}")
        ax[0].legend(loc="best")
        for i, (a_, nazwa) in enumerate([(ax[1], "przechylenie φ [°]"), (ax[2], "pochylenie θ [°]")]):
            a_.plot(tm, np.degrees(nag.E[:, i]), color=ws.KOLOR_E, lw=0.8, label="E")
            a_.plot(tm, np.degrees(EM[:, i]), color=ws.KOLOR_M, lw=0.8, label="M (z q)", alpha=0.85)
            a_.set_ylabel(nazwa)
            a_.legend(loc="best")
        ax[2].set_xlabel("czas [min]")
        fig.tight_layout()
        ws.zapisz_wykres(fig, f"spoczynek_{nag.nazwa}")
        plt.close(fig)
    return wynik


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Test spoczynku: dryf odchylenia i stalosc przechylenia/pochylenia")
    ap.add_argument("plik", help="nagranie CSV (plytka nieruchoma kilka minut)")
    ap.add_argument("--bez-wykresu", action="store_true")
    arg = ap.parse_args()
    analizuj(arg.plik, rysuj=not arg.bez_wykresu)
