# -*- coding: utf-8 -*-
"""
symulacja.py - UNiOP 2026, porownanie metod E i M na danych syntetycznych
=========================================================================

Scenariusze odpowiadaja testom zaplanowanym w rozdz. 5 raportu:
  S1 spoczynek (dryf odchylenia), S2 znany obrot i powrot (punkty kontrolne),
  S3 gwaltowne ruchy (przyspieszenia liniowe, czas ustalenia),
  S4 polozenia theta = 80, 89 i przejscie przez 90 st. (osobliwosc katow Eulera).

Dla kazdego scenariusza: wykres (wyniki/S*.png), miary (wyniki/miary.txt)
i dane wejsciowe w CSV (wyniki/dane/S*.csv - te same dane czyta test C++).
Na koncu: wplyw alfa i beta na blad (wyniki/dobor_parametrow.png / .csv).

Uruchomienie:  python symulacja.py            (wszystko, ok. 1 min)
               python symulacja.py --szybko   (bez doboru parametrow)
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import orientacja as ori
import symulator_imu as sim

DEG = ori.DEG
WYNIKI = Path(__file__).resolve().parent / "wyniki"
KOLOR_E, KOLOR_M, KOLOR_REF = "#2a78d6", "#eb6834", "#3a3a38"
ALFA, BETA = 0.98, 0.10           # wartosci startowe z rozdz. 3.6 raportu
PROG_USTALENIA_DEG = 1.0          # prog czasu ustalenia (blad pionu) [deg]
OPIS_SCEN = {"S2_obrot_i_powrot": "S2: obroty i powroty", "S3_gwaltowny": "S3: gwałtowny ruch"}

plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.25,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "lines.linewidth": 1.3, "legend.frameon": False})


# -----------------------------------------------------------------------------
def zapisz_csv(nag: sim.Nagranie, sciezka: Path) -> None:
    """Dane wejsciowe filtrow + prawdziwa orientacja (zestaw danych testowych)."""
    kol = np.column_stack([nag.t, nag.dt, nag.omega_m, nag.a_m, nag.q_ref])
    naglowek = ("# UNiOP 2026 - dane syntetyczne: " + nag.nazwa + "\n"
                f"# orientacja poczatkowa z akcelerometru [I2]: phi0={nag.phi0:.12f} rad, "
                f"theta0={nag.theta0:.12f} rad, psi0=0\n"
                "# omega po kalibracji [rad/s], a po kalibracji [m/s^2], q_ref - orientacja prawdziwa\n"
                "t_s,dt_s,wx,wy,wz,ax,ay,az,q0_ref,q1_ref,q2_ref,q3_ref")
    np.savetxt(sciezka, kol, delimiter=",", header=naglowek, comments="", fmt="%.12g")


def uruchom(nag: sim.Nagranie, alfa=ALFA, beta=BETA, brama=True) -> dict:
    w = ori.przetworz_nagranie(nag.dt, nag.omega_m, nag.a_m, nag.phi0, nag.theta0,
                               par_e=ori.ParametryEuler(alfa=alfa),
                               par_m=ori.ParametryMadgwick(beta=beta),
                               par_w=ori.ParametryWspolne(brama_akcelerometru=brama))
    w["e_E"] = np.degrees(ori.blad_katowy(w["q_euler"], nag.q_ref))
    w["e_M"] = np.degrees(ori.blad_katowy(w["q_madgwick"], nag.q_ref))
    w["p_E"] = np.degrees(ori.blad_pionu(w["q_euler"], nag.q_ref))
    w["p_M"] = np.degrees(ori.blad_pionu(w["q_madgwick"], nag.q_ref))
    w["E_ref"] = np.degrees(ori.kw_do_euler_tablica(nag.q_ref))
    return w


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def wykres(nag: sim.Nagranie, w: dict, plik: Path, tytul: str, zaznacz=()) -> None:
    t = nag.t
    E = np.degrees(w["euler"])
    EM = np.degrees(w["euler_madgwick"])
    fig, ax = plt.subplots(5, 1, figsize=(10, 10.5), sharex=True,
                           gridspec_kw=dict(height_ratios=[1, 1, 1, 1, 1]))
    nazwy = [r"przechylenie $\varphi$ [°]", r"pochylenie $\theta$ [°]", r"odchylenie $\psi$ [°]"]
    for i in range(3):
        ax[i].plot(t, w["E_ref"][:, i], color=KOLOR_REF, lw=2.2, alpha=0.35, label="prawda")
        ax[i].plot(t, EM[:, i], color=KOLOR_M, lw=0.9, alpha=0.9, label="M: kwaternion + Madgwick (kąty z q)")
        ax[i].plot(t, E[:, i], color=KOLOR_E, lw=1.1, label="E: Euler + filtr komplementarny")
        ax[i].set_ylabel(nazwy[i])
    ax[0].legend(loc="lower left", bbox_to_anchor=(0.0, 1.0), ncol=3, fontsize=8)
    ax[3].plot(t, w["e_M"], color=KOLOR_M, lw=0.9, alpha=0.9, label="M")
    ax[3].plot(t, w["e_E"], color=KOLOR_E, lw=1.1, label="E")
    ax[3].set_ylabel("błąd kątowy e [°]")
    ax[3].legend(loc="upper left", ncol=2)
    ax[4].plot(t, w["p_M"], color=KOLOR_M, lw=0.9, alpha=0.9, label="M")
    ax[4].plot(t, w["p_E"], color=KOLOR_E, lw=1.1, label="E")
    ax[4].set_ylabel("błąd pionu $e_v$ [°]")
    ax[4].set_xlabel("czas od startu filtrów [s]")
    ax[4].legend(loc="upper left", ncol=2)
    bez = ~w["korekcja"]
    if bez.any():                                       # okresy bez korekcji z akcelerometru
        for a in ax[3:]:
            a.fill_between(t, 0, 1, where=bez, transform=a.get_xaxis_transform(),
                           color="#9a9a96", alpha=0.18, lw=0, label="$k_a = 0$")
        ax[4].legend(loc="upper left", ncol=3)
    for nazwa in zaznacz:
        t0, t1 = nag.znaczniki[nazwa]
        for a in ax:
            a.axvspan(t0, t1, color="#1baf7a", alpha=0.07, lw=0)
    fig.suptitle(tytul, fontsize=11)
    fig.tight_layout()
    fig.savefig(plik, dpi=140)
    plt.close(fig)


# -----------------------------------------------------------------------------
def s1(miary: list) -> None:
    nag = sim.scenariusz_spoczynek()
    zapisz_csv(nag, WYNIKI / "dane" / f"{nag.nazwa}.csv")
    w = uruchom(nag)
    wykres(nag, w, WYNIKI / f"{nag.nazwa}.png", "S1: spoczynek 5 min (φ = 4°, θ = −3°) – dryf odchylenia")
    m = nag.t > 10.0
    bx, by, bz = nag.bias_g_resztkowy
    f, th = 4 * DEG, -3 * DEG
    oczE = (by * math.sin(f) + bz * math.cos(f)) / math.cos(th)
    oczM = -math.sin(th) * bx + math.sin(f) * math.cos(th) * by + math.cos(f) * math.cos(th) * bz
    k = 60.0 / DEG
    dE = ori.dryf_odchylenia(nag.t[m], w["euler"][m, 2]) * k
    dM = ori.dryf_odchylenia(nag.t[m], w["euler_madgwick"][m, 2]) * k
    miary.append(("S1", "dryf odchylenia [deg/min] (wzor: E %.3f, M %.3f)" % (oczE * k, oczM * k), dE, dM))
    miary.append(("S1", "odch. std przechylenia [deg]",
                  float(np.std(np.degrees(w["euler"][m, 0]))), float(np.std(np.degrees(w["euler_madgwick"][m, 0])))))
    miary.append(("S1", "odch. std pochylenia [deg]",
                  float(np.std(np.degrees(w["euler"][m, 1]))), float(np.std(np.degrees(w["euler_madgwick"][m, 1])))))
    miary.append(("S1", "RMS bledu pionu [deg]", rms(w["p_E"][m]), rms(w["p_M"][m])))
    print(f"  S1: dryf E {dE:.3f}, M {dM:.3f} deg/min")


def s2(miary: list) -> None:
    nag = sim.scenariusz_obrot_i_powrot()
    zapisz_csv(nag, WYNIKI / "dane" / f"{nag.nazwa}.csv")
    w = uruchom(nag)
    kontrolne = [k for k in nag.znaczniki if k.startswith("kontrola")]
    wykres(nag, w, WYNIKI / f"{nag.nazwa}.png",
           "S2: obroty o 90° (Z), 90° (X), 60° (Y) z powrotem – punkty kontrolne (tło zielone)",
           zaznacz=kontrolne)
    for nazwa in kontrolne:
        t0, t1 = nag.znaczniki[nazwa]
        m = (nag.t > t1 - 1.0) & (nag.t <= t1)               # ostatnia sekunda postoju
        miary.append(("S2", f"e w punkcie '{nazwa}' [deg]", float(np.mean(w["e_E"][m])),
                      float(np.mean(w["e_M"][m]))))
    miary.append(("S2", "RMS e / max e [deg]", f"{rms(w['e_E']):.3f} / {w['e_E'].max():.3f}",
                  f"{rms(w['e_M']):.3f} / {w['e_M'].max():.3f}"))
    miary.append(("S2", "RMS bledu pionu [deg]", rms(w["p_E"]), rms(w["p_M"])))
    print(f"  S2: e koncowe E {w['e_E'][-1]:.3f}, M {w['e_M'][-1]:.3f} deg")


def s3(miary: list) -> None:
    nag = sim.scenariusz_gwaltowny()
    zapisz_csv(nag, WYNIKI / "dane" / f"{nag.nazwa}.csv")
    for brama in (True, False):
        w = uruchom(nag, brama=brama)
        dop = "" if brama else " (bez progu |a|)"
        t0, t1 = nag.znaczniki["drgania"]
        m = (nag.t >= t0) & (nag.t <= t1)
        miary.append(("S3", "max e podczas ruchu [deg]" + dop, float(w["e_E"][m].max()), float(w["e_M"][m].max())))
        miary.append(("S3", "max bledu pionu podczas ruchu [deg]" + dop,
                      float(w["p_E"][m].max()), float(w["p_M"][m].max())))
        tuE = ori.czas_ustalenia(nag.t, w["p_E"], t1, PROG_USTALENIA_DEG)
        tuM = ori.czas_ustalenia(nag.t, w["p_M"], t1, PROG_USTALENIA_DEG)
        miary.append(("S3", f"czas ustalenia bledu pionu < {PROG_USTALENIA_DEG} st. [s]" + dop, tuE, tuM))
        miary.append(("S3", "e na koncu (12 s po ruchu) [deg]" + dop, float(w["e_E"][-1]), float(w["e_M"][-1])))
        if brama:
            miary.append(("S3", "udzial probek z korekcja k_a=1 [%]", 100 * float(w["korekcja"].mean()),
                          100 * float(w["korekcja"].mean())))
            wykres(nag, w, WYNIKI / f"{nag.nazwa}.png",
                   "S3: gwałtowny ruch (do 250 °/s, przyspieszenia liniowe do ok. 1 g) i spoczynek; szare pasy – $k_a = 0$",
                   zaznacz=["drgania"])
    print("  S3: gotowe")


def s4(miary: list) -> None:
    nag = sim.scenariusz_osobliwosc()
    zapisz_csv(nag, WYNIKI / "dane" / f"{nag.nazwa}.csv")
    w = uruchom(nag)
    wykres(nag, w, WYNIKI / f"{nag.nazwa}.png",
           "S4: pochylenie do 80°, 89° i 100° (przejście przez 90°) z powrotem",
           zaznacz=["postoj_80", "postoj_89", "postoj_100"])
    for nazwa in ("postoj_80", "postoj_89", "postoj_100"):
        t0, t1 = nag.znaczniki[nazwa]
        m = (nag.t >= t0) & (nag.t <= t1)
        miary.append(("S4", f"max e w '{nazwa}' [deg]", float(w["e_E"][m].max()), float(w["e_M"][m].max())))
    for nazwa in ("powrot_80", "powrot_89", "powrot_100"):
        t0, t1 = nag.znaczniki[nazwa]
        m = (nag.t > t1 - 1.0) & (nag.t <= t1)
        miary.append(("S4", f"e po '{nazwa}' (ost. 1 s) [deg]", float(np.mean(w["e_E"][m])),
                      float(np.mean(w["e_M"][m]))))
    # szczegolowy wykres przejscia przez osobliwosc
    t0, _ = nag.znaczniki["Y+100"]
    _, t1 = nag.znaczniki["powrot_100"]
    m = (nag.t >= t0 - 1) & (nag.t <= t1)
    fig, ax = plt.subplots(2, 1, figsize=(10, 5.6), sharex=True)
    for i, (nazwa, kol) in enumerate([(r"$\varphi$", "-"), (r"$\psi$", ":")]):
        idx = 0 if i == 0 else 2
        ax[0].plot(nag.t[m], w["E_ref"][m, idx], color=KOLOR_REF, alpha=0.4, lw=2.2, ls=kol)
        ax[0].plot(nag.t[m], np.degrees(w["euler"][m, idx]), color=KOLOR_E, ls=kol, label=f"E: {nazwa}")
        ax[0].plot(nag.t[m], np.degrees(w["euler_madgwick"][m, idx]), color=KOLOR_M, ls=kol,
                   label=f"M: {nazwa} (z q)")
    ax[0].set_ylabel("kąt [°]  (szare: prawda)")
    ax[0].legend(ncol=4, loc="upper left", fontsize=8)
    ax[1].plot(nag.t[m], w["e_E"][m], color=KOLOR_E, label="E")
    ax[1].plot(nag.t[m], w["e_M"][m], color=KOLOR_M, label="M")
    ax[1].set_ylabel("błąd kątowy e [°]")
    ax[1].set_xlabel("czas [s]")
    ax[1].legend()
    fig.suptitle("S4 (fragment): przejście przez θ = 90° – przechylenie i odchylenie", fontsize=11)
    fig.tight_layout()
    fig.savefig(WYNIKI / "S4_osobliwosc_fragment.png", dpi=140)
    plt.close(fig)
    print("  S4: gotowe")


def dobor_parametrow() -> None:
    """Wplyw alfa i beta na RMS bledu pionu (S2 + S3) - metoda z rozdz. 3.6 na danych syntetycznych."""
    nags = [sim.scenariusz_obrot_i_powrot(), sim.scenariusz_gwaltowny()]
    alfy = [0.90, 0.95, 0.97, 0.98, 0.99, 0.995, 0.998, 0.999]
    bety = [0.005, 0.01, 0.02, 0.033, 0.05, 0.1, 0.2, 0.5]
    wynE, wynM = [], []
    for a, b in zip(alfy, bety):
        rE, rM = [], []
        for nag in nags:
            w = uruchom(nag, alfa=a, beta=b)
            rE.append(rms(w["p_E"]))
            rM.append(rms(w["p_M"]))
        wynE.append(rE)
        wynM.append(rM)
    wynE, wynM = np.array(wynE), np.array(wynM)
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    for j, (styl, nag) in enumerate(zip(["o-", "s--"], nags)):
        ax[0].semilogx(1 - np.array(alfy), wynE[:, j], styl, color=KOLOR_E, label=OPIS_SCEN[nag.nazwa])
        ax[1].semilogx(bety, wynM[:, j], styl, color=KOLOR_M, label=OPIS_SCEN[nag.nazwa])
    ax[0].set_xlabel(r"$1-\alpha$  (stała czasowa $\tau \approx \Delta t\,\alpha/(1-\alpha)$)")
    ax[0].set_ylabel("RMS błędu pionu $e_v$ [°]")
    ax[0].set_title(r"E: wpływ $\alpha$")
    ax[1].set_xlabel(r"$\beta$ [rad/s]")
    ax[1].set_title(r"M: wpływ $\beta$")
    for a in ax:
        a.legend()
    fig.tight_layout()
    fig.savefig(WYNIKI / "dobor_parametrow.png", dpi=140)
    plt.close(fig)
    with open(WYNIKI / "dobor_parametrow.csv", "w", encoding="utf-8") as f:
        f.write("alfa,tau_s,RMS_pion_E_S2_deg,RMS_pion_E_S3_deg,beta_rad_s,RMS_pion_M_S2_deg,RMS_pion_M_S3_deg\n")
        for i in range(len(alfy)):
            f.write(f"{alfy[i]},{0.01 * alfy[i] / (1 - alfy[i]):.4f},{wynE[i, 0]:.4f},{wynE[i, 1]:.4f},"
                    f"{bety[i]},{wynM[i, 0]:.4f},{wynM[i, 1]:.4f}\n")
    print("  dobor parametrow: gotowe")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--szybko", action="store_true", help="pomin dobor alfa i beta")
    args = ap.parse_args()
    (WYNIKI / "dane").mkdir(parents=True, exist_ok=True)
    miary: list = []
    s1(miary)
    s2(miary)
    s3(miary)
    s4(miary)
    if not args.szybko:
        dobor_parametrow()
    linie = [f"UNiOP 2026 - miary porownawcze na danych syntetycznych (alfa={ALFA}, beta={BETA} rad/s)",
             "=" * 98, f"{'scen.':<6}{'miara':<62}{'E (Euler)':>14}{'M (Madgwick)':>16}", "-" * 98]
    for sc, opis, e, m in miary:
        fe = f"{e:>14.3f}" if isinstance(e, float) else f"{e:>14}"
        fm = f"{m:>16.3f}" if isinstance(m, float) else f"{m:>16}"
        linie.append(f"{sc:<6}{opis:<62}{fe}{fm}")
    tekst = "\n".join(linie)
    print(tekst)
    (WYNIKI / "miary.txt").write_text(tekst + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
