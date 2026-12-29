# -*- coding: utf-8 -*-
"""
rysunek_pokazu.py - UNiOP 2026: rysunek do raportu z nagrania pokazu na plytce (rozdz. 5)
Uzycie:  python rysunek_pokazu.py ../UNiOP_Wizualizacja/nagrania/UNiOP_nagranie_26.12.06_16-25-14.csv
Wynik:   wyniki/rys_pokaz.png - pochylenie theta (E, M) i kat miedzy orientacjami E i M, fazy A-F.
"""
import sys

import numpy as np

import wspolne as ws

FAZY = [("A", 0.0, 2.6), ("B", 2.6, 7.5), ("C", 7.5, 27.8), ("D", 27.8, 35.8), ("E", 35.8, 46.0), ("F", 46.0, 99.0)]

nag = ws.wczytaj(sys.argv[1])
t = nag.t - nag.t[0]
thE, thM = np.degrees(nag.E[:, 1]), np.degrees(nag.EM[:, 1])
eEM = ws.kat_deg(nag.QE, nag.QM)

plt = ws.styl_wykresow()
fig, ax = plt.subplots(2, 1, figsize=(6.3, 4.4), sharex=True, gridspec_kw={"height_ratios": [1, 1]})
for a in ax:
    for j, (nazwa, t0, t1) in enumerate(FAZY):
        if j % 2 == 1:
            a.axvspan(t0, min(t1, t[-1]), color="#9aa5b1", alpha=0.12, lw=0)
for nazwa, t0, t1 in FAZY:
    ax[0].text((t0 + min(t1, t[-1])) / 2, 101, nazwa, ha="center", va="bottom", fontsize=9, fontweight="bold")
ax[0].plot(t, thE, color=ws.KOLOR_E, lw=1.1, label="metoda E")
ax[0].plot(t, thM, color=ws.KOLOR_M, lw=1.0, ls="--", label="metoda M (z q)")
ax[0].axhline(90, color="k", lw=0.5, ls=":")
ax[0].axhline(-90, color="k", lw=0.5, ls=":")
ax[0].set_ylim(-100, 112)
ax[0].set_yticks([-90, -45, 0, 45, 90])
ax[0].set_ylabel("pochylenie θ [°]")
ax[0].legend(loc="lower left", fontsize=7.5, ncol=2, frameon=False)
ax[1].semilogy(t, np.maximum(eEM, 1e-2), color="#7b61c4", lw=0.9)
ax[1].axhline(1, color="k", lw=0.5, ls=":")
i_k = t > 50.6
ax[1].annotate(f"{eEM[i_k].mean():.1f}".replace(".", ",") + "° po powrocie\ndo położenia płaskiego", xy=(t[-1] - 0.5, eEM[i_k].mean()),
               xytext=(37.5, 0.12), fontsize=7.5, arrowprops=dict(arrowstyle="->", lw=0.7))
im = int(np.argmax(eEM))
ax[1].annotate(f"maks. {eEM[im]:.0f}°", xy=(t[im], eEM[im]), xytext=(t[im] + 4, 120), fontsize=7.5,
               arrowprops=dict(arrowstyle="->", lw=0.7))
ax[1].set_ylim(0.01, 400)
ax[1].set_ylabel("kąt między E i M [°]")
ax[1].set_xlabel("czas [s]")
ax[1].set_xlim(0, t[-1])
fig.tight_layout(h_pad=0.6)
ws.WYNIKI.mkdir(exist_ok=True)
fig.savefig(ws.WYNIKI / "rys_pokaz.png", dpi=300)
print("zapisano wyniki/rys_pokaz.png")
