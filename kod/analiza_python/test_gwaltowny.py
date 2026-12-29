# -*- coding: utf-8 -*-
"""
test_gwaltowny.py - UNiOP 2026, TEST GWALTOWNYCH RUCHOW I POLOZENIA theta ~ 90 st. - rozdz. 5
=============================================================================================

Jak nagrac:
  1. plytka nieruchomo ok. 3 s (polozenie wyjsciowe, np. przylozona do krawedzi pudelka),
  2. gwaltowne ruchy (potrzasanie, szybkie obroty) przez kilka sekund,
  3. plytka nieruchomo ok. 3 s,
  4. powolne pochylenie przodem (USB-C) w dol do pionu (theta ~ 90 st.), przytrzymanie ok. 3 s,
  5. powrot do polozenia wyjsciowego i nieruchomo ok. 5 s.
  (kolejnosc i liczba fragmentow dowolna - kazdy odcinek spoczynku jest punktem pomiarowym)
Uruchomienie:  python test_gwaltowny.py nagrania/gwaltowny.csv [--prog 1.0]

Co liczy:
  * dla kazdego odcinka spoczynku - blad pionu wzgledem akcelerometru: w spoczynku akcelerometr
    mierzy sama grawitacje, wiec jego kierunek jest niezaleznym odniesieniem dla przechylenia
    i pochylenia (nie dla odchylenia). Liczony jest czas ustalenia (blad pionu ponizej progu,
    domyslnie 1 st., do konca odcinka) i blad ustalony (srednia z 2. polowy odcinka),
  * blad po powrocie: kat miedzy orientacja w ostatnim i pierwszym odcinku spoczynku
    (zawiera tez blad odchylenia; wymaga powrotu plytki do polozenia wyjsciowego),
  * podczas ruchu: maks. kat miedzy E i M, maks. |theta|, czas przy |theta| > 80 st.,
    maks. 1/cos(theta), udzial probek bez korekcji (k_a = 0), probki w nasyceniu czujnika,
  * zachowanie przy theta -> 90 st.: najwieksza predkosc zmian phi i psi w metodzie E i M
    (w metodzie E rosnie jak 1/cos(theta) - zle uwarunkowanie, rozdz. 2.4).
Wynik: wyniki/gwaltowny_<nazwa>.txt i .png
"""
from __future__ import annotations

import argparse

import numpy as np

import orientacja as ori
import wspolne as ws

NASYCENIE_ZYRO_DPS = 2280.0
NASYCENIE_ACC_G = 15.9


def bledy_pionu(nag: ws.Nagranie, Q: np.ndarray, odc: list, prog: float, margines_s: float = 0.2) -> list[dict]:
    """Blad pionu wzgledem akcelerometru w kazdym odcinku spoczynku (od konca ruchu do konca odcinka)."""
    wynik = []
    for j, o in enumerate(odc):
        v_ref = nag.a[o.i0:o.i1].mean(axis=0)
        v_ref = v_ref / np.linalg.norm(v_ref)               # w spoczynku a_m wskazuje "do gory" w ukladzie plytki
        t_start = o.t0 - margines_s                          # koniec ruchu (odcinek ma odciety margines)
        i_start = int(np.searchsorted(nag.t, t_start))
        sl = slice(i_start, o.i1)
        e = ws.kat_wektorow_deg(ws.pion_w_ciele(Q[sl]), v_ref)
        tt = nag.t[sl]
        polowa = len(e) // 2
        wynik.append(dict(nr=j, t0=t_start, t1=o.t1, e_ust=float(np.mean(e[polowa:])), e_max=float(np.max(e)),
                          t_ust=ori.czas_ustalenia(tt, e, t_start, prog) if j > 0 else float("nan"),
                          t=tt, e=e))
    return wynik


def analizuj(plik, prog: float = 1.0, rysuj: bool = True) -> dict:
    nag = ws.wczytaj(plik)
    r = ws.Raport(f"gwaltowny_{nag.nazwa}", "TEST GWALTOWNYCH RUCHOW I POLOZENIA theta ~ 90 st.")
    ws.opis_nagrania(nag, r)
    odc = ws.odcinki_spoczynku(nag)
    if len(odc) < 2:
        r("BLAD: potrzebne co najmniej 2 odcinki spoczynku (przed i po ruchu), kazdy >= 1,5 s.")
        r.zapisz()
        return dict(nazwa=nag.nazwa, ok=False)
    QE, QM = nag.QE, nag.QM
    EM = nag.EM
    t = nag.t

    # --- odcinki spoczynku: blad pionu, czas ustalenia, kat wzgledem polozenia wyjsciowego
    pE = bledy_pionu(nag, QE, odc, prog)
    pM = bledy_pionu(nag, QM, odc, prog)
    q0E, q0M = ws.kw_srednia(QE[odc[0].i0:odc[0].i1]), ws.kw_srednia(QM[odc[0].i0:odc[0].i1])
    r()
    r(f"ODCINKI SPOCZYNKU (blad pionu wzgledem akcelerometru; prog ustalenia {prog:g} deg)")
    r(f"{'nr':>3s} {'czas [s]':>13s} {'theta M':>8s} | {'e_pion ust. E':>13s} {'M':>7s} | "
      f"{'t_ust E [s]':>11s} {'M':>6s} | {'kat do pol. wyjsc. E':>20s} {'M':>7s}")
    r("-" * 104)
    for j, o in enumerate(odc):
        th = float(np.degrees(np.mean(EM[o.i0:o.i1, 1])))
        kE = float(ws.kat_deg(q0E, ws.kw_srednia(QE[o.i0:o.i1])))
        kM = float(ws.kat_deg(q0M, ws.kw_srednia(QM[o.i0:o.i1])))
        f = lambda x: "    -" if not np.isfinite(x) else f"{x:5.2f}"
        r(f"{j:3d} {o.t0 - t[0]:6.1f}-{o.t1 - t[0]:6.1f} {th:8.1f} | {pE[j]['e_ust']:13.3f} {pM[j]['e_ust']:7.3f} | "
          f"{f(pE[j]['t_ust']):>11s} {f(pM[j]['t_ust']):>6s} | {kE:20.3f} {kM:7.3f}")
    r("(t_ust = nan: blad nie spadl ponizej progu do konca odcinka; '-' dla odcinka wyjsciowego)")

    # --- caly fragment ruchu (miedzy pierwszym a ostatnim odcinkiem spoczynku)
    m = (t > odc[0].t1) & (t < odc[-1].t0)
    w_dps = np.linalg.norm(nag.omega, axis=1) / ws.DEG
    a_g = np.linalg.norm(nag.a, axis=1) / ws.G0
    thE = np.degrees(nag.E[:, 1])
    eEM = ws.kat_deg(QE, QM)
    nas = (np.max(np.abs(nag.omega), axis=1) / ws.DEG >= NASYCENIE_ZYRO_DPS) | \
          (np.max(np.abs(nag.a), axis=1) / ws.G0 >= NASYCENIE_ACC_G)
    blisko = np.abs(np.degrees(EM[:, 1])) > 80.0
    dt_med = float(np.median(nag.dt))

    def maks_predkosc(x, maska):
        v = np.abs(np.gradient(np.unwrap(x), t)) / ws.DEG
        return float(np.max(v[maska])) if maska.any() else float("nan")

    r()
    r("FRAGMENT RUCHU (od konca pierwszego do poczatku ostatniego odcinka spoczynku)")
    r(f"{'miara':60s}{'E (Euler)':>14s}{'M (Madgwick)':>14s}")
    r("-" * 88)
    if m.any():
        r(f"{'czas ruchu [s]':60s}{(t[m][-1] - t[m][0]):14.1f}")
        r(f"{'maks. |omega| [deg/s] / maks. |a| [g]':60s}{np.max(w_dps[m]):14.0f}{np.max(a_g[m]):14.2f}")
        r(f"{'udzial probek bez korekcji k_a = 0 [%]':60s}{100 * np.mean(~nag.ka[m]):14.1f}")
        r(f"{'probki w nasyceniu czujnika (>= 2280 deg/s lub >= 15,9 g)':60s}{int(np.sum(nas[m])):14d}")
        r(f"{'maks. kat miedzy E i M [deg]':60s}{np.max(eEM[m]):14.2f}")
    r(f"{'maks. |theta| [deg]':60s}{np.max(np.abs(thE)):14.2f}{np.max(np.abs(np.degrees(EM[:, 1]))):14.2f}")
    r(f"{'czas przy |theta| > 80 deg [s]':60s}{np.sum(np.abs(thE) > 80) * dt_med:14.2f}{np.sum(blisko) * dt_med:14.2f}")
    r(f"{'maks. 1/cos(theta) metody E (wzmocnienie w kinematyce)':60s}"
      f"{1.0 / max(np.min(np.cos(nag.E[:, 1])), 1e-3):14.1f}")
    if blisko.any():
        r(f"{'maks. |d psi/dt| przy |theta_M| > 80 deg [deg/s]':60s}{maks_predkosc(nag.E[:, 2], blisko):14.0f}"
          f"{maks_predkosc(EM[:, 2], blisko):14.0f}")
        r(f"{'maks. |d phi/dt| przy |theta_M| > 80 deg [deg/s]':60s}{maks_predkosc(nag.E[:, 0], blisko):14.0f}"
          f"{maks_predkosc(EM[:, 0], blisko):14.0f}")
        r("   (katy phi i psi przeliczone z q tez zmieniaja sie szybko - osobliwosc dotyczy samego ZAPISU katami")
        r("    Eulera; roznica jest taka, ze kwaternion M nie traci przy tym orientacji, a calkowanie katow w E tak)")
    r()
    kE = float(ws.kat_deg(q0E, ws.kw_srednia(QE[odc[-1].i0:odc[-1].i1])))
    kM = float(ws.kat_deg(q0M, ws.kw_srednia(QM[odc[-1].i0:odc[-1].i1])))
    r(f"{'BLAD PO POWROCIE (ostatni vs pierwszy odcinek spoczynku) [deg]':60s}{kE:14.3f}{kM:14.3f}")
    r(f"{'blad pionu po powrocie (wzgl. akcelerometru) [deg]':60s}{pE[-1]['e_ust']:14.3f}{pM[-1]['e_ust']:14.3f}")
    r(f"{f'czas ustalenia po ostatnim ruchu (prog {prog:g} deg) [s]':60s}{pE[-1]['t_ust']:14.2f}{pM[-1]['t_ust']:14.2f}")
    wynik = dict(nazwa=nag.nazwa, ok=True, powrot_E=kE, powrot_M=kM, pion_E=pE[-1]["e_ust"], pion_M=pM[-1]["e_ust"],
                 t_ust_E=pE[-1]["t_ust"], t_ust_M=pM[-1]["t_ust"], maks_EM=float(np.max(eEM[m])) if m.any() else float("nan"),
                 maks_theta=float(np.max(np.abs(thE))))
    if nag.QR is not None:
        eE, eM = ws.kat_deg(QE, nag.QR), ws.kat_deg(QM, nag.QR)
        r(f"{'blad wzgledem prawdy: maks. / na koncu [deg] (dane syntetyczne)':60s}"
          f"{eE.max():7.2f}/{eE[-1]:6.2f}{eM.max():8.2f}/{eM[-1]:5.2f}")
    r()
    r("Interpretacja: blad pionu i czas ustalenia pokazuja, jak szybko korekcja z akcelerometru usuwa blad")
    r("po ruchu (alfa, beta). Blad po powrocie zawiera tez odchylenie, ktorego nic nie koryguje - jesli metoda E")
    r("przeszla przez theta ~ 90 st., jej odchylenie i przechylenie moga byc trwale przesuniete (blokada przegubow).")
    r("Uwaga: blad po powrocie ma sens tylko, gdy plytka wrocila dokladnie do polozenia wyjsciowego.")
    r.zapisz()

    if rysuj:
        plt = ws.styl_wykresow()
        fig, ax = plt.subplots(4, 1, figsize=(9.5, 10), sharex=True)
        tt = t - t[0]
        ax[0].plot(tt, w_dps, color="#444444", lw=0.7, label="|ω| [°/s]")
        ax0b = ax[0].twinx()
        ax0b.plot(tt, a_g, color="#e09f3e", lw=0.7, label="|a| [g]")
        ax0b.axhspan(0.8, 1.2, color="#e09f3e", alpha=0.08)
        ax0b.set_ylabel("|a| [g]")
        ax0b.grid(False)
        ax[0].set_ylabel("|ω| [°/s]")
        ax[0].set_title(f"Gwałtowne ruchy i θ ≈ 90° – {nag.nazwa}")
        ax[0].legend(loc="upper left")
        ax0b.legend(loc="upper right")
        for a_ in ax:
            ws.zaznacz_odcinki(a_, [ws.Odcinek(o.i0, o.i1, o.t0 - t[0], o.t1 - t[0]) for o in odc], etykieta=None)
        ax[1].plot(tt, thE, color=ws.KOLOR_E, lw=0.9, label="θ (E)")
        ax[1].plot(tt, np.degrees(EM[:, 1]), color=ws.KOLOR_M, lw=0.9, ls="--", label="θ (M)")
        ax[1].axhline(90, color="k", lw=0.5, ls=":")
        ax[1].axhline(-90, color="k", lw=0.5, ls=":")
        ax[1].set_ylabel("pochylenie θ [°]")
        ax[1].legend(loc="best")
        ax[2].plot(tt, np.degrees(nag.E[:, 2]), color=ws.KOLOR_E, lw=0.8, label="ψ (E)")
        ax[2].plot(tt, np.degrees(EM[:, 2]), color=ws.KOLOR_M, lw=0.8, ls="--", label="ψ (M)")
        ax[2].plot(tt, np.degrees(nag.E[:, 0]), color="#f0a35e", lw=0.7, label="φ (E)")
        ax[2].plot(tt, np.degrees(EM[:, 0]), color="#6fb1e0", lw=0.7, ls="--", label="φ (M)")
        ax[2].set_ylabel("φ, ψ [°]")
        ax[2].legend(loc="best", ncol=4, fontsize=7)
        ax[3].plot(tt, eEM, color="#7b61c4", lw=0.8, label="kąt między E i M")
        for a, b in zip(pE, pM):
            ax[3].plot(a["t"] - t[0], a["e"], color=ws.KOLOR_E, lw=1.2)
            ax[3].plot(b["t"] - t[0], b["e"], color=ws.KOLOR_M, lw=1.2, ls="--")
        ax[3].plot([], [], color=ws.KOLOR_E, lw=1.2, label="błąd pionu E (spoczynek)")
        ax[3].plot([], [], color=ws.KOLOR_M, lw=1.2, ls="--", label="błąd pionu M (spoczynek)")
        ax[3].axhline(prog, color="k", lw=0.5, ls=":")
        ax[3].set_yscale("symlog", linthresh=1.0)
        ax[3].set_ylim(bottom=0)
        ax[3].set_ylabel("[°]")
        ax[3].set_xlabel("czas [s]  (szare pola: spoczynek)")
        ax[3].legend(loc="best", fontsize=7)
        fig.tight_layout()
        ws.zapisz_wykres(fig, f"gwaltowny_{nag.nazwa}")
        plt.close(fig)
    return wynik


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Test gwaltownych ruchow i polozenia theta ~ 90 st.")
    ap.add_argument("plik", help="nagranie CSV")
    ap.add_argument("--prog", type=float, default=1.0, help="prog czasu ustalenia bledu pionu [deg] (domyslnie 1)")
    ap.add_argument("--bez-wykresu", action="store_true")
    arg = ap.parse_args()
    analizuj(arg.plik, prog=arg.prog, rysuj=not arg.bez_wykresu)
