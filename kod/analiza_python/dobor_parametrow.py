# -*- coding: utf-8 -*-
"""
dobor_parametrow.py - UNiOP 2026, DOBOR alfa (metoda E) i beta (metoda M) NA NAGRANIACH - rozdz. 2.8
====================================================================================================

Te same nagrania z plytki sa przeliczane ponownie (orientacja.py) dla kilku wartosci alfa i beta.
Kryterium wyboru (jak w opisie projektu): blad w punktach kontrolnych oraz - pomocniczo - dryf
odchylenia i szum w spoczynku.

Uruchomienie (wystarczy jedno nagranie dowolnego rodzaju; im wiecej, tym pewniejszy wynik):
  python dobor_parametrow.py --obrot nagrania/obrot.csv --katy 90,90,60 \
                             --gwaltowny nagrania/gwaltowny.csv --spoczynek nagrania/spoczynek.csv

Miary dla kazdej wartosci parametru:
  * J_obrot   - RMS bledow w punktach kontrolnych testu obrotu (kat obrotu i zamkniecie petli),
  * J_pion    - RMS ustalonego bledu pionu wzgledem akcelerometru w odcinkach spoczynku po ruchu
                (test gwaltownych ruchow),
  * J         - RMS wszystkich bledow z J_obrot i J_pion razem (kryterium wyboru),
  * szum      - odchylenie std przechylenia i pochylenia w spoczynku (pomocniczo),
  * dryf      - dryf odchylenia w spoczynku [deg/min] (pomocniczo; alfa/beta prawie na niego nie wplywaja).
Wynik: wyniki/dobor_parametrow.txt, .csv, .png
"""
from __future__ import annotations

import argparse

import numpy as np

import orientacja as ori
import wspolne as ws
from test_gwaltowny import bledy_pionu
from test_obrotu import parsuj_katy, punkty_kontrolne

ALFY = [0.90, 0.95, 0.97, 0.98, 0.99, 0.995, 0.998, 0.999]
BETY = [0.005, 0.01, 0.02, 0.033, 0.05, 0.1, 0.2, 0.5]


def przelicz(nag: ws.Nagranie, alfa: float, beta: float) -> dict:
    return ori.przetworz_nagranie(nag.dt, nag.omega, nag.a, nag.phi0, nag.theta0,
                                  par_e=ori.ParametryEuler(alfa=alfa), par_m=ori.ParametryMadgwick(beta=beta))


def rms(x) -> float:
    x = np.asarray(x, dtype=float)
    return float(np.sqrt(np.mean(np.square(x)))) if x.size else float("nan")


def main() -> None:
    ap = argparse.ArgumentParser(description="Dobor alfa i beta na nagraniach z plytki")
    ap.add_argument("--obrot", nargs="*", default=[], help="nagrania testu znanego obrotu")
    ap.add_argument("--katy", default="90", help="nominalne katy obrotow [deg], np. 90,90,60")
    ap.add_argument("--gwaltowny", nargs="*", default=[], help="nagrania testu gwaltownych ruchow")
    ap.add_argument("--spoczynek", nargs="*", default=[], help="nagrania testu spoczynku")
    ap.add_argument("--prog", type=float, default=1.0)
    arg = ap.parse_args()
    if not (arg.obrot or arg.gwaltowny or arg.spoczynek):
        ap.error("podaj co najmniej jedno nagranie (--obrot / --gwaltowny / --spoczynek)")
    katy = parsuj_katy(arg.katy)

    nag_o = [ws.wczytaj(p) for p in arg.obrot]
    nag_g = [ws.wczytaj(p) for p in arg.gwaltowny]
    nag_s = [ws.wczytaj(p) for p in arg.spoczynek]
    # punkty kontrolne wykrywane raz, na danych pomiarowych (niezalezne od alfa, beta)
    odc_o = [ws.odcinki_spoczynku(n) for n in nag_o]
    odc_g = [ws.odcinki_spoczynku(n) for n in nag_g]

    r = ws.Raport("dobor_parametrow", "DOBOR PARAMETROW alfa (E) i beta (M) NA NAGRANIACH")
    r("nagrania: " + ", ".join([f"obrot: {n.plik.name}" for n in nag_o] + [f"gwaltowny: {n.plik.name}" for n in nag_g]
                               + [f"spoczynek: {n.plik.name}" for n in nag_s]))
    wiersze = []
    for alfa, beta in zip(ALFY, BETY):
        bE_o, bM_o, bE_g, bM_g, szE, szM, drE, drM = [], [], [], [], [], [], [], []
        for nag, odc in zip(nag_o, odc_o):
            if len(odc) < 2:
                continue
            w = przelicz(nag, alfa, beta)
            bE_o += [p["blad"] for p in punkty_kontrolne(odc, w["q_euler"], katy, nag.QM)]
            bM_o += [p["blad"] for p in punkty_kontrolne(odc, w["q_madgwick"], katy, nag.QM)]
        for nag, odc in zip(nag_g, odc_g):
            if len(odc) < 2:
                continue
            w = przelicz(nag, alfa, beta)
            bE_g += [p["e_ust"] for p in bledy_pionu(nag, w["q_euler"], odc, arg.prog)[1:]]
            bM_g += [p["e_ust"] for p in bledy_pionu(nag, w["q_madgwick"], odc, arg.prog)[1:]]
        for nag in nag_s:
            w = przelicz(nag, alfa, beta)
            t = nag.t - nag.t[0]
            szE.append(np.degrees(np.hypot(np.std(np.unwrap(w["euler"][:, 0])), np.std(w["euler"][:, 1]))))
            szM.append(np.degrees(np.hypot(np.std(np.unwrap(w["euler_madgwick"][:, 0])), np.std(w["euler_madgwick"][:, 1]))))
            drE.append(ori.dryf_odchylenia(t, w["euler"][:, 2]) / ws.DEG * 60)
            drM.append(ori.dryf_odchylenia(t, w["euler_madgwick"][:, 2]) / ws.DEG * 60)
        wiersze.append(dict(alfa=alfa, tau=0.01 * alfa / (1 - alfa), beta=beta,
                            JoE=rms(bE_o), JoM=rms(bM_o), JgE=rms(bE_g), JgM=rms(bM_g),
                            JE=rms(bE_o + bE_g), JM=rms(bM_o + bM_g),
                            szE=float(np.mean(szE)) if szE else float("nan"), szM=float(np.mean(szM)) if szM else float("nan"),
                            drE=float(np.mean(drE)) if drE else float("nan"), drM=float(np.mean(drM)) if drM else float("nan")))
        print(f"  alfa = {alfa:<6g} beta = {beta:<6g} gotowe")

    r()
    r("METODA E - filtr komplementarny (tau = dt * alfa / (1 - alfa) - stala czasowa korekcji)")
    r(f"{'alfa':>7s} {'tau [s]':>8s} {'J_obrot':>9s} {'J_pion':>9s} {'J':>9s} {'szum [deg]':>11s} {'dryf [deg/min]':>15s}")
    for w in wiersze:
        r(f"{w['alfa']:7g} {w['tau']:8.2f} {w['JoE']:9.3f} {w['JgE']:9.3f} {w['JE']:9.3f} {w['szE']:11.4f} {w['drE']:15.3f}")
    r()
    r("METODA M - filtr Madgwicka")
    r(f"{'beta':>7s} {'':8s} {'J_obrot':>9s} {'J_pion':>9s} {'J':>9s} {'szum [deg]':>11s} {'dryf [deg/min]':>15s}")
    for w in wiersze:
        r(f"{w['beta']:7g} {'':8s} {w['JoM']:9.3f} {w['JgM']:9.3f} {w['JM']:9.3f} {w['szM']:11.4f} {w['drM']:15.3f}")

    def najlepszy(klucz):
        x = [w for w in wiersze if np.isfinite(w[klucz])]
        return min(x, key=lambda w: w[klucz]) if x else None

    bE, bM = najlepszy("JE"), najlepszy("JM")
    r()
    if bE and bM:
        r(f"NAJMNIEJSZE J:  alfa = {bE['alfa']:g} (J = {bE['JE']:.3f} deg),  beta = {bM['beta']:g} rad/s (J = {bM['JM']:.3f} deg)")
        r("Wybor koncowy: najmniejsze J, ale przy podobnych J lepsza wartosc z mniejszym szumem w spoczynku.")
        r("Przy zmianie wartosci popraw ALFA i BETA w UNiOP_Orientacja.ino i opisz wybor w rozdz. 2.8 raportu.")
    else:
        r("Brak miar J (nagrania obrotu/gwaltownych ruchow bez wykrytych odcinkow spoczynku) - widac tylko szum i dryf.")
    r.zapisz()

    ws.WYNIKI.mkdir(exist_ok=True)
    with open(ws.WYNIKI / "dobor_parametrow.csv", "w", encoding="utf-8") as f:
        f.write("alfa,tau_s,J_obrot_E,J_pion_E,J_E,szum_E_deg,dryf_E_deg_min,beta,J_obrot_M,J_pion_M,J_M,szum_M_deg,dryf_M_deg_min\n")
        for w in wiersze:
            f.write(f"{w['alfa']},{w['tau']:.4f},{w['JoE']:.4f},{w['JgE']:.4f},{w['JE']:.4f},{w['szE']:.5f},{w['drE']:.4f},"
                    f"{w['beta']},{w['JoM']:.4f},{w['JgM']:.4f},{w['JM']:.4f},{w['szM']:.5f},{w['drM']:.4f}\n")
    print(f"-> zapisano wyniki/dobor_parametrow.csv")

    plt = ws.styl_wykresow()
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    x = 1 - np.array(ALFY)
    for klucz, styl, et in [("JE", "o-", "J (razem)"), ("JoE", "s--", "J_obrot"), ("JgE", "^:", "J_pion")]:
        y = [w[klucz] for w in wiersze]
        if np.any(np.isfinite(y)):
            ax[0].semilogx(x, y, styl, color=ws.KOLOR_E, label=et)
    for klucz, styl, et in [("JM", "o-", "J (razem)"), ("JoM", "s--", "J_obrot"), ("JgM", "^:", "J_pion")]:
        y = [w[klucz] for w in wiersze]
        if np.any(np.isfinite(y)):
            ax[1].semilogx(BETY, y, styl, color=ws.KOLOR_M, label=et)
    ax[0].set_xlabel(r"$1-\alpha$")
    ax[0].set_ylabel("RMS błędu [°]")
    ax[0].set_title(r"Metoda E: wpływ $\alpha$")
    ax[1].set_xlabel(r"$\beta$ [rad/s]")
    ax[1].set_title(r"Metoda M: wpływ $\beta$")
    for a in ax:
        if a.get_legend_handles_labels()[0]:
            a.legend()
    fig.tight_layout()
    ws.zapisz_wykres(fig, "dobor_parametrow")
    plt.close(fig)


if __name__ == "__main__":
    main()
