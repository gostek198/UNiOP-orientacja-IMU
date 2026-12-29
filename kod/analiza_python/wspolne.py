# -*- coding: utf-8 -*-
"""
wspolne.py - UNiOP 2026, funkcje wspolne skryptow analizy nagran z plytki
========================================================================

Wczytywanie nagrania CSV (tryb 'c' szkicu UNiOP_Orientacja albo nagranie klawiszem R
w programie Processing - format jest ten sam), wykrywanie odcinkow spoczynku,
usrednianie kwaternionow, zapis raportow i wspolny styl wykresow.

Format wiersza danych (naglowek "t_s,..." w pliku):
  t_s,dt_s,wx,wy,wz,ax,ay,az,k_a,phi_E,theta_E,psi_E,q0_M,q1_M,q2_M,q3_M,cykle_E,cykle_M,k
  omega [rad/s] i a [m/s^2] po kalibracji, katy metody E [rad], q metody M,
  cykle CPU krokow E i M (licznik DWT, 64 MHz), k - numer probki.
Pliki demonstracyjne maja dodatkowo q0_ref..q3_ref (orientacja prawdziwa z symulacji).

Wszystkie skrypty korzystaja z implementacji referencyjnej orientacja.py
(kopia z UNiOP_Algorytmy_26.11.03/python - te same wzory co na plytce).
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

import orientacja as ori

DEG = ori.DEG
G0 = ori.G0
KATALOG = Path(__file__).resolve().parent
WYNIKI = KATALOG / "wyniki"
ZEGAR_MHZ = 64.0                       # nRF52840 - przeliczenie cykli DWT na mikrosekundy

KOLOR_E = "#d9534f"                    # metoda E (katy Eulera) - te same kolory co w Processing
KOLOR_M = "#2a7ab9"                    # metoda M (kwaternion)
KOLOR_SPOCZYNEK = "#9aa5b1"


# =============================================================================
# NAGRANIE
# =============================================================================
@dataclass
class Nagranie:
    plik: Path
    t: np.ndarray            # [s] czas od startu filtrow
    dt: np.ndarray           # [s]
    omega: np.ndarray        # (N,3) [rad/s] po kalibracji
    a: np.ndarray            # (N,3) [m/s^2] po kalibracji
    ka: np.ndarray           # (N,) bool - korekcja z akcelerometru [A5]
    E: np.ndarray            # (N,3) [rad] katy metody E (phi, theta, psi)
    QM: np.ndarray           # (N,4) kwaternion metody M
    cykleE: np.ndarray       # (N,) cykle CPU krokow E (0 - brak pomiaru)
    cykleM: np.ndarray
    k: np.ndarray            # (N,) numer probki
    phi0: float              # [rad] orientacja poczatkowa [I2]
    theta0: float
    alfa: float
    beta: float
    QR: np.ndarray | None = None          # orientacja prawdziwa (tylko pliki demonstracyjne)
    sesje: int = 1                        # liczba sesji w pliku (analizowana ostatnia)
    komentarze: list = field(default_factory=list)

    @property
    def nazwa(self) -> str:
        return self.plik.stem

    @property
    def QE(self) -> np.ndarray:
        """Wynik metody E jako kwaternion [P1] - do porownania z metoda M."""
        return ori.euler_do_kw_tablica(self.E)

    @property
    def EM(self) -> np.ndarray:
        """Katy Z-Y-X przeliczone z kwaternionu metody M [M10] [rad]."""
        return ori.kw_do_euler_tablica(self.QM)

    def __len__(self) -> int:
        return len(self.t)


def _liczba_po(tekst: str, klucz: str) -> float:
    m = re.search(re.escape(klucz) + r"\s*([-+0-9.eE]+)", tekst)
    return float(m.group(1)) if m else float("nan")


def wczytaj(plik) -> Nagranie:
    """Wczytuje nagranie CSV z plytki lub z programu Processing.

    Jesli w pliku jest kilka sesji (np. po komendzie 'z' - zerowanie orientacji), analizowana
    jest OSTATNIA sesja: od ostatniego wiersza naglowka "t_s,..." do konca pliku."""
    plik = Path(plik)
    linie = plik.read_text(encoding="utf-8", errors="replace").splitlines()
    naglowki = [i for i, l in enumerate(linie) if l.startswith("t_s,")]
    if not naglowki:
        raise ValueError(f"{plik.name}: brak wiersza naglowka 't_s,...' - to nie jest nagranie CSV z plytki")
    i0 = naglowki[-1]
    kol = {n.strip(): j for j, n in enumerate(linie[i0].split(","))}
    wymagane = ["t_s", "dt_s", "wx", "wy", "wz", "ax", "ay", "az", "k_a",
                "phi_E", "theta_E", "psi_E", "q0_M", "q1_M", "q2_M", "q3_M"]
    brak = [n for n in wymagane if n not in kol]
    if brak:
        raise ValueError(f"{plik.name}: brak kolumn {brak}")

    wiersze = []
    for l in linie[i0 + 1:]:
        if not l or not (l[0].isdigit() or l[0] == "-"):
            continue                                   # komentarze '#', wiersze tabeli itp.
        p = l.split(",")
        if len(p) < len(kol):
            continue                                   # wiersz uciety (np. przy odlaczeniu)
        try:
            wiersze.append([float(x) for x in p[:len(kol)]])
        except ValueError:
            continue
    if len(wiersze) < 10:
        raise ValueError(f"{plik.name}: za malo wierszy danych ({len(wiersze)})")
    D = np.array(wiersze)

    def c(n):
        return D[:, kol[n]] if n in kol else np.zeros(len(D))

    # komentarze sesji: od poprzedniego naglowka (albo poczatku pliku) do biezacego
    pocz = naglowki[-2] + 1 if len(naglowki) > 1 else 0
    kom = [l for l in linie[pocz:i0] if l.startswith("#")]
    tekst = "\n".join(kom)
    phi0 = _liczba_po(tekst, "phi0=")
    theta0 = _liczba_po(tekst, "theta0=")
    alfa = _liczba_po(tekst, "alfa=")
    beta = _liczba_po(tekst, "beta=")

    QM = D[:, [kol["q0_M"], kol["q1_M"], kol["q2_M"], kol["q3_M"]]]
    QR = None
    if all(n in kol for n in ("q0_ref", "q1_ref", "q2_ref", "q3_ref")):
        QR = D[:, [kol["q0_ref"], kol["q1_ref"], kol["q2_ref"], kol["q3_ref"]]]
        QR = QR / np.linalg.norm(QR, axis=1, keepdims=True)

    nag = Nagranie(
        plik=plik, t=c("t_s"), dt=c("dt_s"),
        omega=D[:, [kol["wx"], kol["wy"], kol["wz"]]],
        a=D[:, [kol["ax"], kol["ay"], kol["az"]]],
        ka=c("k_a") > 0.5,
        E=D[:, [kol["phi_E"], kol["theta_E"], kol["psi_E"]]],
        QM=QM, cykleE=c("cykle_E"), cykleM=c("cykle_M"),
        k=c("k") if "k" in kol else np.arange(1, len(D) + 1, dtype=float),
        phi0=phi0, theta0=theta0,
        alfa=alfa if math.isfinite(alfa) else 0.98,
        beta=beta if math.isfinite(beta) else 0.10,
        QR=QR, sesje=len(naglowki), komentarze=kom)

    if not (math.isfinite(phi0) and math.isfinite(theta0)):
        # starsze nagranie bez wiersza [I2]: orientacja poczatkowa ze stanu E po pierwszej probce
        nag.phi0, nag.theta0 = float(nag.E[0, 0]), float(nag.E[0, 1])
    return nag


# =============================================================================
# ODCINKI SPOCZYNKU I RUCHU
# =============================================================================
@dataclass
class Odcinek:
    i0: int                  # indeks pierwszej probki
    i1: int                  # indeks za ostatnia probka
    t0: float
    t1: float

    @property
    def czas(self) -> float:
        return self.t1 - self.t0


def _srednia_kroczaca(x: np.ndarray, n: int) -> np.ndarray:
    if n <= 1:
        return x
    k = np.ones(n) / n
    return np.convolve(x, k, mode="same")


def odcinki_spoczynku(nag: Nagranie, prog_omega_dps: float = 5.0, prog_a_g: float = 0.05,
                      min_czas_s: float = 1.0, okno_s: float = 0.2, margines_s: float = 0.2) -> list[Odcinek]:
    """Odcinki, w ktorych plytka jest nieruchoma (lezy albo jest trzymana w reku - drzenie dloni to
    kilka deg/s, stad prog 5 deg/s): |omega| < prog_omega_dps i ||a|/g0 - 1| < prog_a_g
    (srednia kroczaca z okna okno_s), trwajace co najmniej min_czas_s. Od kazdego odcinka
    odcinany jest margines_s z obu stron (koncowka ruchu i dociskanie plytki do przyrzadu)."""
    fs = 1.0 / max(np.median(nag.dt), 1e-4)
    n = max(1, int(round(okno_s * fs)))
    w = _srednia_kroczaca(np.linalg.norm(nag.omega, axis=1) / DEG, n)
    ag = _srednia_kroczaca(np.abs(np.linalg.norm(nag.a, axis=1) / G0 - 1.0), n)
    m = (w < prog_omega_dps) & (ag < prog_a_g)
    wynik = []
    i, N = 0, len(m)
    marg = int(round(margines_s * fs))
    while i < N:
        if not m[i]:
            i += 1
            continue
        j = i
        while j < N and m[j]:
            j += 1
        a0, a1 = i + marg, j - marg
        if a1 > a0 and nag.t[a1 - 1] - nag.t[a0] >= min_czas_s:
            wynik.append(Odcinek(a0, a1, float(nag.t[a0]), float(nag.t[a1 - 1])))
        i = j
    return wynik


# =============================================================================
# KWATERNIONY
# =============================================================================
def kw_srednia(Q: np.ndarray) -> np.ndarray:
    """Srednia orientacja z odcinka (N,4): znaki ujednolicone (q i -q to ta sama orientacja),
    potem srednia arytmetyczna i normalizacja - dokladne dla malego rozrzutu (spoczynek)."""
    Q = np.atleast_2d(Q).copy()
    znak = np.sign(Q @ Q[0])
    znak[znak == 0] = 1
    q = (Q * znak[:, None]).mean(axis=0)
    return q / np.linalg.norm(q)


def kat_deg(q1, q2) -> float | np.ndarray:
    """Kat obrotu miedzy orientacjami [deg] - blad katowy e z rozdz. 2.7 [P2]."""
    return np.degrees(ori.blad_katowy(np.asarray(q1), np.asarray(q2)))


def os_obrotu(q_start, q_k) -> tuple[np.ndarray, float]:
    """Os (w ukladzie plytki) i kat [deg] obrotu, ktory przeprowadza orientacje q_start w q_k:
    q_D = q_start* (x) q_k = [cos(a/2), n sin(a/2)]."""
    d = ori.kw_iloczyn(ori.kw_sprzezenie(q_start), q_k)
    if d[0] < 0:
        d = -d
    nv = np.linalg.norm(d[1:])
    kat = 2.0 * math.degrees(math.atan2(nv, d[0]))
    return (d[1:] / nv if nv > 1e-9 else np.array([0.0, 0.0, 1.0])), kat


def nazwa_osi(n: np.ndarray) -> str:
    i = int(np.argmax(np.abs(n)))
    return ("+" if n[i] >= 0 else "-") + "XYZ"[i]


def pion_w_ciele(Q: np.ndarray) -> np.ndarray:
    """Kierunek 'do gory' w ukladzie plytki wynikajacy z orientacji: R(q)^T [0 0 1]^T."""
    Q = np.atleast_2d(Q)
    q0, q1, q2, q3 = Q.T
    return np.column_stack([2 * (q1 * q3 - q0 * q2), 2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)])


def kat_wektorow_deg(v1: np.ndarray, v2: np.ndarray) -> np.ndarray:
    v1, v2 = np.atleast_2d(v1), np.atleast_2d(v2)
    c = np.cross(v1, v2)
    return np.degrees(np.arctan2(np.linalg.norm(c, axis=1), np.sum(v1 * v2, axis=1)))


# =============================================================================
# RAPORT I WYKRESY
# =============================================================================
class Raport:
    """Zbiera wiersze tekstu, wypisuje je na ekran i zapisuje do wyniki/<nazwa>.txt."""

    def __init__(self, nazwa: str, tytul: str):
        self.nazwa = nazwa
        self.wiersze = [tytul, "=" * len(tytul)]
        print(tytul)
        print("=" * len(tytul))

    def __call__(self, tekst: str = "") -> None:
        self.wiersze.append(tekst)
        print(tekst)

    def zapisz(self) -> Path:
        WYNIKI.mkdir(exist_ok=True)
        p = WYNIKI / f"{self.nazwa}.txt"
        p.write_text("\n".join(self.wiersze) + "\n", encoding="utf-8")
        print(f"-> zapisano {p.relative_to(KATALOG)}")
        return p


def styl_wykresow():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.25,
                         "axes.spines.top": False, "axes.spines.right": False,
                         "figure.dpi": 100, "savefig.bbox": "tight"})
    return plt


def zapisz_wykres(fig, nazwa: str) -> Path:
    WYNIKI.mkdir(exist_ok=True)
    p = WYNIKI / f"{nazwa}.png"
    fig.savefig(p, dpi=150)
    print(f"-> zapisano {p.relative_to(KATALOG)}")
    return p


def zaznacz_odcinki(ax, odcinki: list[Odcinek], etykieta: str | None = "spoczynek") -> None:
    for j, o in enumerate(odcinki):
        ax.axvspan(o.t0, o.t1, color=KOLOR_SPOCZYNEK, alpha=0.18, lw=0,
                   label=etykieta if j == 0 else None)


def zaznacz_bez_korekcji(ax, nag: Nagranie) -> None:
    """Szare pasy w miejscach k_a = 0 (korekcja z akcelerometru pominieta) - jak w Processing."""
    m = ~nag.ka
    if not m.any():
        return
    d = np.diff(np.concatenate([[0], m.astype(int), [0]]))
    for j, (a, b) in enumerate(zip(np.nonzero(d == 1)[0], np.nonzero(d == -1)[0])):
        ax.axvspan(nag.t[a], nag.t[b - 1], color="#888888", alpha=0.12, lw=0,
                   label="k_a = 0" if j == 0 else None)


def opis_nagrania(nag: Nagranie, r: Raport) -> None:
    r(f"plik: {nag.plik.name}")
    r(f"probek: {len(nag)}, czas: {nag.t[-1] - nag.t[0]:.1f} s, mediana dt: {np.median(nag.dt) * 1e3:.2f} ms"
      + (f"  (w pliku {nag.sesje} sesje - analizowana ostatnia)" if nag.sesje > 1 else ""))
    r(f"orientacja poczatkowa [I2]: phi0 = {math.degrees(nag.phi0):.2f} deg, theta0 = {math.degrees(nag.theta0):.2f} deg;"
      f"  parametry: alfa = {nag.alfa:g}, beta = {nag.beta:g} rad/s")
    if nag.QR is not None:
        r("UWAGA: plik zawiera orientacje prawdziwa (dane syntetyczne) - podano tez blad wzgledem prawdy.")
