# -*- coding: utf-8 -*-
"""
przyklad_iteracji.py - UNiOP 2026: jedna iteracja obu metod "na liczbach"
=======================================================================

Drukuje wszystkie wartosci posrednie krokow [A2]-[A5], [E1]-[E8] i [M1]-[M10]
dla jednej probki. Liczby mozna sprawdzic recznie (kalkulator) - sa to te same
wartosci, ktore zawiera przyklad obliczeniowy w opisie algorytmu (rozdz. 3).

Uruchomienie:  python przyklad_iteracji.py   -> ekran + wyniki/przyklad_iteracji.txt
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

import orientacja as ori

DEG = ori.DEG
WYNIKI = Path(__file__).resolve().parent / "wyniki"

# ----------------------------- DANE PRZYKLADU --------------------------------
OFFSET_G = np.array([-0.0002655, -0.0015311, 0.0544855])    # tabela 2 raportu
SKALA = np.array([0.9914756, 0.9957497, 0.9990954])
B_G = np.array([0.0105, -0.0070, 0.0052])                    # [rad/s] bias z [I1]
OMEGA = np.array([0.10, -0.20, 0.30])                         # [rad/s] po kalibracji
PHI, THETA, PSI = 10.0 * DEG, 20.0 * DEG, 30.0 * DEG          # stan przed iteracja
PHI_A_PRAWDA, THETA_A_PRAWDA = 12.0 * DEG, 19.0 * DEG         # orientacja, z ktorej "pochodzi" a_m
T_POPRZ_US, T_US = 4_294_962_296, 5_000                       # micros() z przepelnieniem
ALFA, BETA = 0.98, 0.10


def main() -> dict:
    par_w = ori.ParametryWspolne()
    # pomiar akcelerometru zgodny z modelem: a_m = R^T(-g) (spoczynek), zaokraglony do 1e-4 m/s^2
    a_m = np.round(ori.macierz_euler(PHI_A_PRAWDA, THETA_A_PRAWDA, 0.0).T @ (-ori.G_WEKTOR), 4)
    # odczyty surowe, ktore po kalibracji daja a_m i OMEGA
    a_raw_g = np.round(a_m / ori.G0 / SKALA + OFFSET_G, 7)
    w_raw_dps = np.round((OMEGA + B_G) / DEG, 4)

    w = {}
    # [A2] [A3]
    a_k = ori.kalibracja_akcelerometru(a_raw_g, OFFSET_G, SKALA)
    om = ori.kalibracja_zyroskopu(w_raw_dps, B_G)
    # [A4]
    dt, zast = ori.wyznacz_dt(T_US, T_POPRZ_US, par_w)
    # [A5]
    ka = ori.akcelerometr_wiarygodny(a_k, par_w)
    w["A"] = dict(a_raw_g=a_raw_g.tolist(), offset_g=OFFSET_G.tolist(), skala=SKALA.tolist(),
                  a_corr_g=(a_k / ori.G0).tolist(), a_m=a_k.tolist(), w_raw_dps=w_raw_dps.tolist(),
                  b_g=B_G.tolist(), omega=om.tolist(), t_us=T_US, t_poprz_us=T_POPRZ_US, dt=dt,
                  dt_zastapiony=zast, norma_a_g=float(np.linalg.norm(a_k) / ori.G0), k_a=ka)

    fe = ori.FiltrKomplementarnyEuler(ori.ParametryEuler(alfa=ALFA))
    fe.inicjalizuj(PHI, THETA, PSI)
    sE = {}
    fe.krok(om, a_k, dt, ka, sE)
    sE["q_P1"] = fe.kwaternion().tolist()
    w["E"] = sE

    fm = ori.FiltrMadgwick6DOF(ori.ParametryMadgwick(beta=BETA))
    q_przed = ori.euler_do_kw(PHI, THETA, PSI)
    fm.inicjalizuj(q_przed)
    sM = {}
    fm.krok(om, a_k, dt, ka, sM)
    sM["katy_M10"] = list(fm.katy())
    sM["norma_grad"] = math.sqrt(sum(g * g for g in sM["grad"]))
    w["M"] = sM
    w["porownanie_deg"] = math.degrees(float(ori.blad_katowy(fe.kwaternion(), fm.q)))

    # ------------------------------- WYDRUK -----------------------------------
    def v(x, n=6):
        return "[" + ", ".join(f"{float(t):.{n}f}" for t in x) + "]"

    L = ["UNiOP 2026 - przyklad jednej iteracji (alfa = 0.98, beta = 0.1 rad/s)", "=" * 78,
         "PRZYGOTOWANIE DANYCH",
         f"[A1] a_raw = {v(a_raw_g, 7)} g,  omega_raw = {v(w_raw_dps, 4)} deg/s",
         f"[A2] a_corr = (a_raw - o) k = {v(a_k / ori.G0, 6)} g  ->  a_m = {v(a_k, 4)} m/s^2",
         f"[A3] omega = omega_raw*pi/180 - b_g = {v(om, 6)} rad/s   (b_g = {v(B_G, 4)})",
         f"[A4] dt = (({T_US} - {T_POPRZ_US}) mod 2^32) * 1e-6 = {dt:.6f} s",
         f"[A5] |a_m|/g0 = {np.linalg.norm(a_k) / ori.G0:.6f} -> k_a = {int(ka)}",
         "",
         f"METODA E   stan: phi = {math.degrees(PHI):.1f}, theta = {math.degrees(THETA):.1f}, psi = {math.degrees(PSI):.1f} deg",
         f"[E2] sin phi = {sE['s_phi']:.6f}, cos phi = {sE['c_phi']:.6f}, cos theta = {sE['c_theta']:.6f}, tan theta = {sE['t_theta']:.6f}",
         f"[E3] u = wy sin phi + wz cos phi = {sE['u']:.6f} rad/s",
         f"     phi_dot = {sE['phi_dot']:.6f}, theta_dot = {sE['theta_dot']:.6f}, psi_dot = {sE['psi_dot']:.6f} rad/s",
         f"[E4] phi_p = {math.degrees(sE['phi_p']):.6f}, theta_p = {math.degrees(sE['theta_p']):.6f}, psi_p = {math.degrees(sE['psi_p']):.6f} deg",
         f"[E5] phi_a = {math.degrees(sE['phi_a']):.6f}, theta_a = {math.degrees(sE['theta_a']):.6f} deg",
         f"[E6] phi = {math.degrees(sE['phi']):.6f}, theta = {math.degrees(sE['theta']):.6f}, psi = {math.degrees(sE['psi']):.6f} deg",
         f"[P1] q(E) = {v(sE['q_P1'], 6)}",
         "",
         f"METODA M   q = {v(q_przed, 6)}  (ta sama orientacja)",
         f"[M2] q_dot_omega = {v(sM['qdot_omega'], 6)} 1/s",
         f"[M3] a_norm = {v(sM['a_norm'], 6)}",
         f"[M4] f = {v(sM['f'], 6)}",
         f"[M5] grad f = J^T f = {v(sM['grad'], 6)},  |grad f| = {sM['norma_grad']:.6f}",
         f"[M6] grad/|grad| = {v(sM['grad_n'], 6)}",
         f"[M7] q_dot = {v(sM['qdot'], 6)} 1/s",
         f"[M8] q + q_dot dt = {v(sM['q_przed_norm'], 7)},  |.| = {sM['norma_przed']:.9f}",
         f"[M9] q = {v(sM['q'], 6)}",
         f"[M10] phi = {math.degrees(sM['katy_M10'][0]):.6f}, theta = {math.degrees(sM['katy_M10'][1]):.6f}, "
         f"psi = {math.degrees(sM['katy_M10'][2]):.6f} deg",
         "",
         f"[P2] blad katowy miedzy wynikami E i M po iteracji: {w['porownanie_deg']:.6f} deg"]
    tekst = "\n".join(L)
    print(tekst)
    WYNIKI.mkdir(exist_ok=True)
    (WYNIKI / "przyklad_iteracji.txt").write_text(tekst + "\n", encoding="utf-8")
    (WYNIKI / "przyklad_iteracji.json").write_text(json.dumps(w, indent=1, default=float), encoding="utf-8")
    return w


if __name__ == "__main__":
    main()
