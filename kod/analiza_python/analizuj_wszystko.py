# -*- coding: utf-8 -*-
"""
analizuj_wszystko.py - UNiOP 2026, wszystkie analizy z rozdz. 5 jednym poleceniem
=================================================================================

Nagrania rozpoznawane sa po nazwie pliku (wielkosc liter bez znaczenia):
  *spoczynek*.csv  -> test_spoczynku.py
  *obrot*.csv      -> test_obrotu.py      (katy obrotow: --katy, domyslnie 90)
  *gwaltowny*.csv  -> test_gwaltowny.py
  kazde nagranie   -> kontrola_implementacji.py
  na koniec        -> dobor_parametrow.py (na wszystkich nagraniach)
Nagrania z programu Processing (klawisz R) maja nazwy UNiOP_nagranie_<data>.csv -
po nagraniu zmien nazwe, np. na spoczynek_1.csv, obrot_1.csv, gwaltowny_1.csv.

Uruchomienie:
  python analizuj_wszystko.py                          # folder ../UNiOP_Wizualizacja/nagrania
  python analizuj_wszystko.py moje_nagrania --katy 90,90,60
Wynik: wyniki/PODSUMOWANIE.txt (tabele do raportu) + raporty i wykresy kazdego testu.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np

import kontrola_implementacji
import test_gwaltowny
import test_obrotu
import test_spoczynku
import wspolne as ws


def f(x, n=3) -> str:
    try:
        return f"{x:.{n}f}" if np.isfinite(x) else "-"
    except (TypeError, ValueError):
        return "-"


def main() -> int:
    ap = argparse.ArgumentParser(description="Wszystkie analizy nagran z plytki")
    ap.add_argument("folder", nargs="?", default=str(ws.KATALOG.parent / "UNiOP_Wizualizacja" / "nagrania"))
    ap.add_argument("--katy", default="90", help="nominalne katy obrotow w nagraniach *obrot* [deg]")
    ap.add_argument("--prog", type=float, default=1.0, help="prog czasu ustalenia [deg]")
    arg = ap.parse_args()
    folder = Path(arg.folder)
    pliki = sorted(folder.glob("*.csv"))
    if not pliki:
        print(f"Brak plikow CSV w {folder}")
        return 1
    katy = test_obrotu.parsuj_katy(arg.katy)
    sp = [p for p in pliki if "spoczynek" in p.name.lower()]
    ob = [p for p in pliki if "obrot" in p.name.lower()]
    gw = [p for p in pliki if "gwaltown" in p.name.lower()]
    print(f"Folder {folder}: spoczynek {len(sp)}, obrot {len(ob)}, gwaltowny {len(gw)}, wszystkich {len(pliki)}\n")

    wS = [test_spoczynku.analizuj(p) for p in sp]
    print()
    wO = [test_obrotu.analizuj(p, katy) for p in ob]
    print()
    wG = [test_gwaltowny.analizuj(p, prog=arg.prog) for p in gw]
    print()
    wK = []
    for p in pliki:
        try:
            wK.append(kontrola_implementacji.analizuj(p))
        except ValueError as e:
            print(f"pominieto {p.name}: {e}")
        print()

    if sp or ob or gw:
        cmd = [sys.executable, str(ws.KATALOG / "dobor_parametrow.py"), "--katy", arg.katy, "--prog", str(arg.prog)]
        if ob:
            cmd += ["--obrot"] + [str(p) for p in ob]
        if gw:
            cmd += ["--gwaltowny"] + [str(p) for p in gw]
        if sp:
            cmd += ["--spoczynek"] + [str(p) for p in sp]
        sys.stdout.flush()
        subprocess.run(cmd, check=False)

    L = ["UNiOP 2026 - PODSUMOWANIE WYNIKOW TESTOW NA NAGRANIACH (do rozdz. 5 raportu)",
         "=" * 76, f"folder: {folder}", ""]
    if wS:
        L += ["Tabela A. Test spoczynku", f"{'nagranie':28s}{'czas [min]':>11s}{'dryf psi E':>12s}{'dryf psi M':>12s}"
              f"{'przewid.':>10s}{'szum th E':>11s}{'szum th M':>11s}", "-" * 95]
        L += [f"{w['nazwa'][:27]:28s}{f(w['czas_min'], 1):>11s}{f(w['dryf_E']):>12s}{f(w['dryf_M']):>12s}"
              f"{f(w['dryf_przew']):>10s}{f(w['std_theta_E'], 4):>11s}{f(w['std_theta_M'], 4):>11s}" for w in wS]
        L += ["(dryf w deg/min, szum = odch. std pochylenia w deg)", ""]
    if wO:
        L += ["Tabela B. Test znanego obrotu i powrotu (RMS bledow w punktach kontrolnych [deg])",
              f"{'nagranie':28s}{'obrot E':>10s}{'obrot M':>10s}{'powrot E':>10s}{'powrot M':>10s}", "-" * 68]
        L += [f"{w['nazwa'][:27]:28s}{f(w.get('rms_obrot_E')):>10s}{f(w.get('rms_obrot_M')):>10s}"
              f"{f(w.get('rms_powrot_E')):>10s}{f(w.get('rms_powrot_M')):>10s}" for w in wO]
        L += [""]
    if wG:
        L += ["Tabela C. Gwaltowne ruchy i theta ~ 90 st.",
              f"{'nagranie':28s}{'powrot E':>9s}{'powrot M':>9s}{'pion E':>8s}{'pion M':>8s}{'t_ust E':>8s}{'t_ust M':>8s}"
              f"{'maks E-M':>9s}{'maks|th|':>9s}", "-" * 96]
        L += [f"{w['nazwa'][:27]:28s}{f(w.get('powrot_E'), 2):>9s}{f(w.get('powrot_M'), 2):>9s}{f(w.get('pion_E'), 2):>8s}"
              f"{f(w.get('pion_M'), 2):>8s}{f(w.get('t_ust_E'), 2):>8s}{f(w.get('t_ust_M'), 2):>8s}"
              f"{f(w.get('maks_EM'), 1):>9s}{f(w.get('maks_theta'), 1):>9s}" for w in wG]
        L += ["(powrot = blad po powrocie, pion = blad pionu po powrocie [deg], t_ust = czas ustalenia [s])", ""]
    if wK:
        L += ["Tabela D. Kontrola implementacji i czas iteracji",
              f"{'nagranie':28s}{'luki':>6s}{'krok E':>10s}{'krok M':>10s}{'ahrs':>10s}{'czas E [us]':>12s}{'czas M [us]':>12s}",
              "-" * 88]
        for w in wK:
            def cz(a, b):
                return f"{f(w[a], 1)}/{f(w[b], 1)}" if a in w else "-"
            ahrs = f"{w['ahrs']:.0e}" if np.isfinite(w["ahrs"]) else "-"
            L.append(f"{w['nazwa'][:27]:28s}{w['luki']:6d}{w['krok_E']:10.1e}{w['krok_M']:10.1e}{ahrs:>10s}"
                     f"{cz('czas_E', 'czas_E_maks'):>12s}{cz('czas_M', 'czas_M_maks'):>12s}")
        L += ["(krok = maks. roznica pojedynczego kroku plytka vs Python [deg]; ahrs = Python vs biblioteka ahrs [deg];",
              " czas = mediana/maks. jednej iteracji)", ""]
    L += ["Dobor alfa i beta: wyniki/dobor_parametrow.txt i dobor_parametrow.png"]
    ws.WYNIKI.mkdir(exist_ok=True)
    (ws.WYNIKI / "PODSUMOWANIE.txt").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    print("-> zapisano wyniki/PODSUMOWANIE.txt")
    return 0


if __name__ == "__main__":
    sys.exit(main())
