# -*- coding: utf-8 -*-
"""
generuj_nagrania_testowe.py - UNiOP 2026: przykladowe "nagrania" do sprawdzenia skryptow analizy
===============================================================================================

Szkic UNiOP_Orientacja.ino (bez zmian) jest uruchamiany na komputerze z atrapa czujnika - tak jak
w test_szkicu.py - dla trzech przebiegow odpowiadajacych testom z rozdz. 5:
  spoczynek_syntetyczny.csv  - 3 min bez ruchu (bias zyroskopu zmienia sie po kalibracji -> dryf),
  obrot_syntetyczny.csv      - obroty 90 st. wokol Z, 90 st. wokol X, 60 st. wokol Y z powrotami,
  gwaltowny_syntetyczny.csv  - gwaltowne ruchy, bardzo szybki ruch, pochylenie do 88 st. i powrot.
Wyjscie CSV szkicu ma format identyczny z nagraniem z plytki; dopisane sa kolumny q0_ref..q3_ref
(orientacja prawdziwa - skrypty analizy podaja wtedy tez blad wzgledem prawdy).
To NIE sa pomiary - sluza tylko do sprawdzenia skryptow przed nagraniem prawdziwych danych.

Uruchomienie:  python generuj_nagrania_testowe.py   ->  ../analiza_python/nagrania_przykladowe/
"""
from __future__ import annotations

import subprocess
import tempfile
from pathlib import Path

import numpy as np

import test_szkicu as ts          # atrapa, kompilacja, sciezki, model czujnika

sim, ori = ts.sim, ts.ori
X, Y, Z = sim.X, sim.Y, sim.Z
CEL = ts.KATALOG.parent / "analiza_python" / "nagrania_przykladowe"


def przebiegi():
    drz = dict(amp_omega_dps=(3.0, 2.0, 4.0), f_omega_hz=(0.7, 0.9, 0.5), amp_a_g=(0, 0, 0))
    szybki = dict(amp_omega_dps=(1200.0, 900.0, 1500.0), f_omega_hz=(4.0, 5.0, 3.0),
                  amp_a_g=(6.0, 5.0, 4.0), f_a_hz=(5.0, 4.0, 6.0))
    return {
        "spoczynek_syntetyczny": ([sim.Spoczynek(180.0, "spoczynek")],
                                  "3 min spoczynku (bias zyroskopu zmienia sie o 0,01/-0,01/0,02 deg/s po kalibracji)"),
        "obrot_syntetyczny": ([sim.Spoczynek(3.0, "start"),
                               sim.Obrot(1.5, "Z+90", Z, 90.0), sim.Spoczynek(3.0, "k1"),
                               sim.Obrot(1.5, "Z-90", Z, -90.0), sim.Spoczynek(3.0, "k2"),
                               sim.Obrot(1.5, "X+90", X, 90.0), sim.Spoczynek(3.0, "k3"),
                               sim.Obrot(1.5, "X-90", X, -90.0), sim.Spoczynek(3.0, "k4"),
                               sim.Obrot(1.5, "Y+60", Y, 60.0), sim.Spoczynek(3.0, "k5"),
                               sim.Obrot(1.5, "Y-60", Y, -60.0), sim.Spoczynek(4.0, "koniec")],
                              "obroty 90 st. (Z), 90 st. (X), 60 st. (Y) z powrotami"),
        "gwaltowny_syntetyczny": ([sim.Spoczynek(3.0, "start"), sim.Drgania(5.0, "drgania"),
                                   sim.Spoczynek(3.0, "po_drganiach"), sim.Drgania(3.0, "bardzo_szybki", **szybki),
                                   sim.Spoczynek(3.0, "po_szybkim"),
                                   sim.Obrot(2.0, "Y+88", Y, 88.0), sim.Drgania(3.0, "postoj_88", **drz),
                                   sim.Obrot(2.0, "Y-88", Y, -88.0), sim.Spoczynek(5.0, "koniec")],
                                  "gwaltowne ruchy, bardzo szybki ruch (do 1500 deg/s, 6 g), pochylenie do 88 st. i powrot"),
    }


def swiat(seg, katalog: Path, nazwa: str):
    """Jak ts.generuj_swiat, ale dla dowolnej listy segmentow (te same bledy czujnika)."""
    seg = [sim.Spoczynek(ts.T_PRE, "pre")] + seg
    T = sum(s.T for s in seg)
    n = int(round(T * ts.FS_SWIATA))
    t = np.arange(n) / ts.FS_SWIATA
    Q = np.empty((n, 4)); W = np.zeros((n, 3)); A = np.zeros((n, 3))
    q_s, t0 = np.array([1.0, 0, 0, 0]), 0.0
    for s in seg:
        idx = np.nonzero((t >= t0 - 1e-12) & (t < t0 + s.T - 1e-12))[0]
        tl = t[idx] - t0
        Qs, q_s = sim._calkuj_segment(s, q_s, tl)
        Q[idx] = Qs; W[idx] = s.omega(tl).T; A[idx] = s.a_lin(tl).T
        t0 += s.T
    rng = np.random.default_rng(11)
    zmiana = np.where(t[:, None] > 10.0, np.array([0.010, -0.010, 0.020]), 0.0)
    w_raw = W / ts.DEG + ts.B_G_DPS + zmiana + rng.normal(0, 0.07, (n, 3))
    R = np.array([ori.macierz_obrotu(q) for q in Q])
    a_corr = np.einsum("nji,nj->ni", R, A - ori.G_WEKTOR) / ori.G0
    a_corr += np.array([0.002, -0.001, 0.003]) + rng.normal(0, 0.003, (n, 3))
    a_raw = a_corr / ts.SKALA + ts.OFFSET
    plik = katalog / f"swiat_{nazwa}.txt"
    np.savetxt(plik, np.column_stack([t * 1e6, a_raw, w_raw]), fmt="%.9g")
    return plik, t, Q, T


def main() -> None:
    CEL.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as d:
        katalog = Path(d)
        exe = ts.kompiluj(katalog)
        for nazwa, (seg, opis) in przebiegi().items():
            plik, ts_, Qt, T = swiat(seg, katalog, nazwa)
            r = subprocess.run([str(exe), str(plik), str(ts.T0_US), str(T), "0:c"], capture_output=True, text=True, check=True)
            t_init = float([l for l in r.stderr.splitlines() if l.startswith("t_init_swiata")][0].split()[1])
            linie = r.stdout.splitlines()
            i0 = max(i for i, l in enumerate(linie) if l.startswith("t_s,"))
            j0 = max(i for i, l in enumerate(linie[:i0]) if l.startswith("# UNiOP 2026 - zapis z plytki"))
            wy = [f"# UNiOP 2026 - DANE SYNTETYCZNE (nie pomiar) do sprawdzenia skryptow analizy: {opis}",
                  "# wyniki obliczyl szkic UNiOP_Orientacja uruchomiony na komputerze z atrapa czujnika;",
                  "# kolumny q0_ref..q3_ref - orientacja prawdziwa (znana tylko w symulacji)"]
            wy += linie[j0:i0] + [linie[i0] + ",q0_ref,q1_ref,q2_ref,q3_ref"]
            dane = [l for l in linie[i0 + 1:] if l and l[0].isdigit()]
            for l in dane:
                tt = t_init + float(l.split(",", 1)[0]) + 0.0003
                x = tt * ts.FS_SWIATA
                i = min(max(int(np.floor(x)), 0), len(ts_) - 2)
                f = x - i
                q = (1 - f) * Qt[i] + f * Qt[i + 1]
                q /= np.linalg.norm(q)
                wy.append(l + "," + ",".join(f"{v:.7f}" for v in q))
            (CEL / f"{nazwa}.csv").write_text("\n".join(wy) + "\n", encoding="utf-8", newline="\n")
            print(f"zapisano {nazwa}.csv ({len(dane)} probek): {opis}")


if __name__ == "__main__":
    main()
