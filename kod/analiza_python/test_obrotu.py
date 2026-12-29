# -*- coding: utf-8 -*-
"""
test_obrotu.py - UNiOP 2026, TEST ZNANEGO OBROTU I POWROTU - rozdz. 5 opisu projektu
===================================================================================

Jak nagrac (np. plytka przylozona do krawedzi pudelka / katownika):
  1. plytka lezy nieruchomo ok. 3 s (polozenie wyjsciowe),
  2. obrot o znany kat (np. 90 st. wokol osi Z - po stole), przytrzymanie nieruchomo ok. 3 s,
  3. powrot do polozenia wyjsciowego, nieruchomo ok. 3 s,
  4. kolejne obroty (np. 90 st. wokol X, 60 st. wokol Y) - zawsze z powrotem.
Uruchomienie:
  python test_obrotu.py nagrania/obrot.csv --katy 90,90,60
  (--katy - nominalne katy kolejnych obrotow; jedna liczba = ten sam kat dla wszystkich)

Punkty kontrolne to odcinki spoczynku wykryte automatycznie. Orientacja odniesienia jest znana
z ustawienia plytki: kat obrotu wzgledem polozenia wyjsciowego powinien wynosic kat nominalny
(w punkcie "obrot"), a po powrocie - zero (test zamkniecia petli). Bledem jest roznica, przy czym
kat obrotu nie zalezy od tego, wokol jakiej osi obrocono plytke - nie trzeba znac osi dokladnie.
Dokladnosc ustawienia plytki recznie to ok. 1-2 st. - to ogranicza wiarygodnosc wyniku.
Wynik: wyniki/obrot_<nazwa>.txt i .png
"""
from __future__ import annotations

import argparse

import numpy as np

import wspolne as ws


def punkty_kontrolne(odc: list, Q: np.ndarray, katy: list[float], QM_klasyfikacja: np.ndarray | None = None) -> list[dict]:
    """Bledy w punktach kontrolnych dla orientacji Q (N,4).

    Odcinek 0 - polozenie wyjsciowe. Kazdy nastepny odcinek jest "obrotem" (gdy kat wzgledem
    polozenia wyjsciowego > polowa kata nominalnego) albo "powrotem". Klasyfikacje mozna wykonac
    na innej orientacji (QM_klasyfikacja), aby obie metody mialy te same punkty kontrolne."""
    Qk = Q if QM_klasyfikacja is None else QM_klasyfikacja
    q0 = ws.kw_srednia(Q[odc[0].i0:odc[0].i1])
    q0k = ws.kw_srednia(Qk[odc[0].i0:odc[0].i1])
    wynik, nr = [], 0
    for o in odc[1:]:
        q = ws.kw_srednia(Q[o.i0:o.i1])
        kat = float(ws.kat_deg(q0, q))
        katk = float(ws.kat_deg(q0k, ws.kw_srednia(Qk[o.i0:o.i1])))
        nominal = katy[min(nr, len(katy) - 1)]
        if katk > 0.5 * nominal:
            os_, _ = ws.os_obrotu(q0, q)
            wynik.append(dict(typ="obrot", nominal=nominal, kat=kat, blad=abs(kat - nominal),
                              os=ws.nazwa_osi(os_), wektor_osi=os_, t0=o.t0, t1=o.t1))
            nr += 1
        else:
            wynik.append(dict(typ="powrot", nominal=0.0, kat=kat, blad=kat, os="", wektor_osi=None, t0=o.t0, t1=o.t1))
    return wynik


def analizuj(plik, katy: list[float], rysuj: bool = True) -> dict:
    nag = ws.wczytaj(plik)
    r = ws.Raport(f"obrot_{nag.nazwa}", "TEST ZNANEGO OBROTU I POWROTU (bledy w punktach kontrolnych)")
    ws.opis_nagrania(nag, r)
    odc = ws.odcinki_spoczynku(nag)
    r(f"nominalne katy obrotow: {', '.join(f'{k:g}' for k in katy)} deg;  wykryte odcinki spoczynku: {len(odc)}")
    if len(odc) < 2:
        r("BLAD: za malo odcinkow spoczynku (potrzebne polozenie wyjsciowe i co najmniej jeden punkt kontrolny).")
        r("Trzymaj plytke nieruchomo co najmniej 1,5 s w kazdym polozeniu.")
        r.zapisz()
        return dict(nazwa=nag.nazwa, ok=False)

    QE, QM = nag.QE, nag.QM
    pE = punkty_kontrolne(odc, QE, katy, QM)
    pM = punkty_kontrolne(odc, QM, katy, QM)
    r()
    r(f"{'nr':>3s} {'typ':8s} {'czas [s]':>14s} {'os':>4s} {'nominal':>8s} "
      f"{'kat E':>8s} {'kat M':>8s} {'blad E':>8s} {'blad M':>8s}" + ("  prawda: e_E / e_M" if nag.QR is not None else ""))
    r("-" * (90 if nag.QR is not None else 72))
    for i, (a, b) in enumerate(zip(pE, pM), start=1):
        dop = ""
        if nag.QR is not None:
            o = odc[i]
            qr = ws.kw_srednia(nag.QR[o.i0:o.i1])
            dop = f"  {ws.kat_deg(ws.kw_srednia(QE[o.i0:o.i1]), qr):7.3f} / {ws.kat_deg(ws.kw_srednia(QM[o.i0:o.i1]), qr):.3f}"
        r(f"{i:3d} {a['typ']:8s} {a['t0'] - nag.t[0]:6.1f}-{a['t1'] - nag.t[0]:6.1f} {b['os']:>4s} {a['nominal']:8.1f} "
          f"{a['kat']:8.3f} {b['kat']:8.3f} {a['blad']:8.3f} {b['blad']:8.3f}{dop}")

    def rms(lst, typ):
        x = [p["blad"] for p in lst if p["typ"] == typ]
        return float(np.sqrt(np.mean(np.square(x)))) if x else float("nan"), (max(x) if x else float("nan")), len(x)

    r()
    r(f"{'miara':52s}{'E (Euler)':>14s}{'M (Madgwick)':>14s}")
    r("-" * 80)
    wynik = dict(nazwa=nag.nazwa, ok=True)
    for typ, opis in [("obrot", "blad kata obrotu"), ("powrot", "blad zamkniecia petli (po powrocie)")]:
        eE, mE, n = rms(pE, typ)
        eM, mM, _ = rms(pM, typ)
        r(f"{opis + f' - RMS z {n} pkt [deg]':52s}{eE:14.3f}{eM:14.3f}")
        r(f"{opis + ' - maks. [deg]':52s}{mE:14.3f}{mM:14.3f}")
        wynik[f"rms_{typ}_E"], wynik[f"rms_{typ}_M"] = eE, eM
    wynik["koniec_E"], wynik["koniec_M"] = pE[-1]["blad"] if pE[-1]["typ"] == "powrot" else float("nan"), \
        pM[-1]["blad"] if pM[-1]["typ"] == "powrot" else float("nan")
    thmax = float(np.max(np.abs(np.degrees(nag.E[:, 1]))))
    r(f"{'maks. |theta| metody E w nagraniu [deg]':52s}{thmax:14.1f}")
    r()
    r("Interpretacja: blad kata obrotu obejmuje blad algorytmu i niedokladnosc ustawienia plytki (1-2 st.).")
    r("Po obrocie wokol osi pionowej (Z) odchylenie nie jest korygowane - blad pochodzi tylko z calkowania")
    r("zyroskopu. Jesli w nagraniu |theta| zblizylo sie do 90 st., metoda E moze miec duzy blad (osobliwosc).")
    r.zapisz()

    if rysuj:
        plt = ws.styl_wykresow()
        fig, ax = plt.subplots(3, 1, figsize=(9, 7.5), sharex=True, gridspec_kw={"height_ratios": [2, 1, 1]})
        t = nag.t - nag.t[0]
        q0E = ws.kw_srednia(QE[odc[0].i0:odc[0].i1])
        q0M = ws.kw_srednia(QM[odc[0].i0:odc[0].i1])
        ax[0].plot(t, ws.kat_deg(q0E, QE), color=ws.KOLOR_E, lw=1.1, label="E")
        ax[0].plot(t, ws.kat_deg(q0M, QM), color=ws.KOLOR_M, lw=1.1, ls="--", label="M")
        for k in sorted(set(katy)):
            ax[0].axhline(k, color="k", lw=0.6, ls=":")
        for o in odc:
            ax[0].axvspan(o.t0 - nag.t[0], o.t1 - nag.t[0], color=ws.KOLOR_SPOCZYNEK, alpha=0.2, lw=0)
        for i, (a, b) in enumerate(zip(pE, pM), start=1):
            ax[0].annotate(f"{i}: E {a['blad']:.2f}°\nM {b['blad']:.2f}°", ((a["t0"] + a["t1"]) / 2 - nag.t[0], max(a["kat"], b["kat"])),
                           textcoords="offset points", xytext=(0, 6), ha="center", fontsize=7)
        ax[0].set_ylim(-5, max(max(katy), max(p["kat"] for p in pE + pM)) * 1.22)
        ax[0].set_ylabel("kąt obrotu względem\npołożenia wyjściowego [°]")
        ax[0].set_title(f"Test znanego obrotu i powrotu – {nag.nazwa} (szare pola: punkty kontrolne)")
        ax[0].legend(loc="upper right")
        ax[1].plot(t, ws.kat_deg(QE, QM), color="#7b61c4", lw=0.9)
        ax[1].set_ylabel("kąt między E i M [°]")
        ax[2].plot(t, np.degrees(nag.E[:, 1]), color=ws.KOLOR_E, lw=0.9, label="θ (E)")
        ax[2].plot(t, np.degrees(nag.EM[:, 1]), color=ws.KOLOR_M, lw=0.9, ls="--", label="θ (M)")
        ax[2].set_ylabel("pochylenie θ [°]")
        ax[2].set_xlabel("czas [s]")
        ax[2].legend(loc="best")
        fig.tight_layout()
        ws.zapisz_wykres(fig, f"obrot_{nag.nazwa}")
        plt.close(fig)
    wynik["punkty_E"], wynik["punkty_M"] = pE, pM
    return wynik


def parsuj_katy(s: str) -> list[float]:
    return [float(x) for x in s.replace(";", ",").split(",") if x.strip()]


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Test znanego obrotu i powrotu (bledy w punktach kontrolnych)")
    ap.add_argument("plik", help="nagranie CSV")
    ap.add_argument("--katy", default="90", help="nominalne katy kolejnych obrotow [deg], np. 90,90,60")
    ap.add_argument("--bez-wykresu", action="store_true")
    arg = ap.parse_args()
    analizuj(arg.plik, parsuj_katy(arg.katy), rysuj=not arg.bez_wykresu)
