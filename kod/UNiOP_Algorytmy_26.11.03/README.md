# UNiOP 2026 – estymacja orientacji: kąty Eulera vs kwaterniony

Implementacja i weryfikacja dwóch metod wyznaczania orientacji z IMU 6DOF
(XIAO nRF52840 Sense, LSM6DS3):

* **metoda E** – kąty Eulera Z-Y-X + filtr komplementarny,
* **metoda M** – kwaternion + filtr Madgwicka (wariant 6DOF, bez magnetometru).

Każdy krok obliczeń ma etykietę ([I1]…[I3], [A1]…[A5], [E1]…[E8], [M1]…[M10], [P1]…[P5]).
Te same etykiety są w opisie algorytmu (plik Word „algorytm i opis programu”), w kodzie Pythona
i w kodzie C++ – zgodność kodu z opisem można sprawdzić krok po kroku.

## Struktura

```
python/
  orientacja.py          implementacja referencyjna obu metod (kroki I, A, E, M, P), konwersje, miary błędu
  symulator_imu.py       dane syntetyczne o znanej orientacji (model pomiaru z rozdz. 3.1), scenariusze S1–S5
  weryfikacja.py         testy poprawności T01–T16  ->  wyniki/raport_weryfikacji.txt
  symulacja.py           scenariusze S1–S4: wykresy, miary, wpływ alfa i beta  ->  wyniki/
  przyklad_iteracji.py   jedna iteracja obu metod na liczbach (przykład z rozdz. 3.9)
  porownaj_cpp.py        kompiluje rdzeń C++ i porównuje go z Pythonem  ->  wyniki/raport_cpp.txt
  requirements.txt
  wyniki/                wyniki ostatniego uruchomienia (wykresy PNG, raporty TXT, dane CSV)
cpp/
  uniop_orientacja.h     rdzeń obliczeniowy obu metod w C++ (float), bez zależności od Arduino
  test_zgodnosci.cpp     uruchamia rdzeń C++ na komputerze (używany przez porownaj_cpp.py)
```

## Uruchomienie (Windows / Linux / macOS)

```
cd python
pip install -r requirements.txt
python weryfikacja.py          # 60 sprawdzeń, kod wyjścia 0 = wszystko poprawne
python symulacja.py            # kilka sekund; --szybko pomija dobór alfa i beta
python przyklad_iteracji.py
python porownaj_cpp.py         # wymaga kompilatora g++ (na Windows np. MSYS2/MinGW-w64)
```

Wszystkie dane losowe mają stałe ziarno – każde uruchomienie daje te same liczby co w opisie.

## Konwencje

* układ odniesienia X – przód, Y – w lewo, Z – w górę; g = [0, 0, −9,80665] m/s²,
* q = [q0, q1, q2, q3], q0 – część skalarna; q opisuje obrót układ ciała → układ odniesienia,
* kąty Z-Y-X: R = Rz(ψ)·Ry(θ)·Rx(φ); obliczenia w rad, rad/s, s,
* wejście filtrów: ω [rad/s] i a_m [m/s²] **po kalibracji** oraz Δt [s] – jak w szkicu na płytkę.

## Wyniki (stan na 26.11.03)

* `weryfikacja.py`: 60/60 sprawdzeń – m.in. zgodność z definicjami, różniczkowaniem numerycznym,
  biblioteką *scipy* (konwersje) i *ahrs* (filtr Madgwicka, różnica ≤ 2,3·10⁻¹³°),
  rząd zbieżności całkowania 1,00, dryf odchylenia zgodny ze wzorami analitycznymi.
* `porownaj_cpp.py`: rdzeń C++ (float) zgodny z Pythonem – pojedynczy krok ≤ 5,3·10⁻⁵°,
  cały przebieg ≤ 6,7·10⁻⁵°. Rdzeń kompiluje się bez ostrzeżeń także na Cortex-M4F
  (arm-none-eabi-g++, `-Wdouble-promotion -Wconversion -Werror`).

## Kolejny etap (Arduino + Processing)

Do szkicu na płytkę wystarczy dołączyć `cpp/uniop_orientacja.h` (skopiować do folderu szkicu)
i w pętli, po odczycie i kalibracji próbki, wywołać:

```cpp
#include "uniop_orientacja.h"
uniop::ParametryWspolne pw;            // 0,01 s / 0,05 s / 0,8–1,2 g
uniop::FiltrEuler      filtrE;         // alfa = 0,98
uniop::FiltrMadgwick   filtrM;         // beta = 0,1 rad/s
// po [I2]:  filtrE.inicjalizuj(phi0, theta0, 0);  filtrM.inicjalizuj(uniop::eulerDoKw(phi0, theta0, 0));
// w petli:  uniop::Probka s = {wx, wy, wz, ax, ay, az};
//           float dt = uniop::wyznaczDt(tUs, tPoprzUs, pw);
//           bool ka = uniop::akcelerometrWiarygodny(s, pw);
//           filtrE.krok(s, dt, ka);  filtrM.krok(s, dt, ka);
```

Uwagi do istniejących szkiców `UNiOP_Etap1…` / `UNiOP_Etap2…`: wzory obu filtrów są w nich
poprawne (sprawdzone wiersz po wierszu), różnią się od opisu parametrami: 104 Hz zamiast 100 Hz,
500 zamiast 1000 próbek biasu, próg cos θ 0,01 zamiast 10⁻³, ograniczenie θ do 89,5°, a CSV
zapisuje co 5. próbkę (do ponownego przetwarzania przy innych α i β potrzebna jest każda).
