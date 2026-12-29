# Instrukcja programów i historia zmian

Estymacja orientacji na **XIAO nRF52840 Sense** (LSM6DS3) dwiema metodami na tych samych danych:

* **metoda E** – kąty Eulera Z-Y-X + filtr komplementarny (α = 0,98),
* **metoda M** – kwaternion + filtr Madgwicka 6DOF (β = 0,1 rad/s),

oraz program w **Processing 4** pokazujący obie reprezentacje w 3D (przeguby kardana dla kątów
Eulera, oś i kąt obrotu dla kwaternionu) z tabelą danych i wykresami.

Układ całego repozytorium opisuje [README główne](../README.md).

Etykiety kroków ([I1]…[I3], [A1]…[A5], [E1]…[E8], [M1]…[M10], [P2]) są takie same jak w opisie
algorytmu (Word „algorytm i opis programu 26.11.03”), w Pythonie i w C++.

---

## 1. Szkic na płytkę – `UNiOP_Orientacja`

**Wymagania:** Arduino IDE 2, pakiet płytek *Seeed nRF52 Boards* **lub** *Seeed nRF52 mbed-enabled
Boards* (płytka *Seeed XIAO nRF52840 Sense*), biblioteka *Seeed Arduino LSM6DS3*.
Szkic skompilowano i zlinkowano dla obu pakietów bez ostrzeżeń we własnym kodzie.

**Start:** po wgraniu (lub resecie) płytka musi leżeć **nieruchomo ok. 9 s**: [I1] bias żyroskopu
z 1000 próbek (~6 s) i [I2] orientacja początkowa z 100 próbek (1 s, ψ0 = 0). Potem obie metody
liczą co 10 ms na tej samej próbce, z tym samym Δt i tym samym znacznikiem k_a.

**Komendy** (Serial Monitor, 115200, litera + Enter):

| komenda | działanie |
|---|---|
| `t` | tabela 10 Hz (domyślnie) – pomiar po kalibracji, kąty E, kwaternion M, kąty z q, kąt E–M |
| `c` | CSV – każda próbka (do analizy w Pythonie; z tego trybu korzysta Processing) |
| `p` | Serial Plotter – kąty obu metod i kąt między nimi |
| `z` | zerowanie orientacji [I2]–[I3] (płytka nieruchoma 1 s) |
| `k` | ponowna kalibracja żyroskopu [I1]–[I3] (ok. 8 s) |
| `h` | pomoc i legenda tabeli |

**Tabela** (a i ω – średnie z okna 0,1 s; kąty i q – stan po ostatniej próbce; co 5 s wiersz
diagnostyczny z liczbą próbek, odrzuceń, k_a = 0 i czasem iteracji z licznika DWT):

```
    czas | AKCELEROMETR a_m [m/s^2]         | ZYROSKOP omega [deg/s]     | METODA E: katy [deg]    | METODA M: kwaternion q          | M: katy z q [deg]       |    E-M
   t [s] |     ax     ay     az  |a|/g  k_a |       wx       wy       wz |     phi   theta     psi |      q0      q1      q2      q3 |     phi   theta     psi |  [deg]
---------+----------------------------------+----------------------------+-------------------------+---------------------------------+-------------------------+-------
     0.1 |   0.02   0.51   9.81  1.002  tak |     0.00     0.00     0.03 |    2.92   -0.13    0.00 |  0.9997  0.0261 -0.0022  0.0001 |    2.99   -0.26    0.00 |   0.15
```

**CSV** – układ zgodny z danymi syntetycznymi z Pythona (`wyniki/dane/S*.csv`): taki sam wiersz
`# orientacja poczatkowa z akcelerometru [I2]: phi0=… rad, theta0=… rad, psi0=0` i te same
pierwsze 8 kolumn, więc nagranie z płytki można przeliczyć tym samym programem przy innych α i β:

```
t_s,dt_s,wx,wy,wz,ax,ay,az,k_a,phi_E,theta_E,psi_E,q0_M,q1_M,q2_M,q3_M,cykle_E,cykle_M,k
```

ω [rad/s], a [m/s²] (6 miejsc – ponowne przeliczenie w Pythonie daje ten sam wynik co płytka),
kąty E [rad], q metody M, cykle CPU kroków [E1–E7] i [M1–M9] (64 MHz), `k` – numer próbki
(luka w `k` = wiersz niewysłany).

**Zmiany 26.12.06 – PRAWDZIWA przyczyna zamierania płytki (ok. 1 min po starcie):**

* **przyczyna:** w rdzeniu „Seeed nRF52 Boards” przy włączonym liczniku cykli DWT (szkic włącza go do pomiaru
  czasu iteracji) `micros()` = `DWT->CYCCNT / 64`, więc wraca do zera co 2³²/64 µs = **67,1 s**, a nie co 71,6 min.
  Harmonogram pętli 100 Hz (`(int32_t)(teraz - nastepnyOdczytUs) < 0`) po takim powrocie uznawał na zawsze, że
  „jeszcze nie czas”: płytka obsługiwała komendy, ale nie wykonywała już odczytów – brak wierszy w tabeli, CSV
  i w Processing (ok. 1 min od startu, czyli kilkanaście sekund pracy po kalibracji). Błąd był też w 26.11.08,
* **poprawka:** funkcja `zegarUs()` – ciągły licznik µs, który przy każdym powrocie `micros()` do zera dodaje okres
  67 108 864 µs; wszystkie odczyty czasu w szkicu korzystają z niej,
* test na PC: atrapa `micros()` z okresem 67,1 s – przed poprawką dane urywały się po 16,3 s, po poprawce
  141 s ciągłych danych przez dwa przepełnienia, dt = 10,00 ms, bez luk (PASS).

**Zmiany 26.11.17 (2) – zabezpieczenie: automatyczny restart czujnika IMU:**

* uwaga 26.12.06: zamieranie, które było powodem tej zmiany, wynikało z `micros()` (wyżej), a nie z czujnika.
  Restart czujnika zostaje jako zabezpieczenie na wypadek prawdziwych błędów I2C,
* **działanie:** po 10 kolejnych błędnych odczytach (0,1 s) szkic wyłącza magistralę, odłącza zasilanie czujnika
  (pin `PIN_LSM6DS3TR_C_POWER`), uruchamia go od nowa i dalej pracuje z zegarem I2C 100 kHz (próby co 0,5 s).
  Bias żyroskopu i stan filtrów zostają; obrót z ok. 0,2 s przerwy nie jest zmierzony. Komunikaty
  `# BLAD: czujnik IMU nie odpowiada…` / `# czujnik IMU dziala ponownie…`, licznik `restarty IMU` w diagnostyce;
  Processing pokazuje je na ekranie i w panelu,
* test na PC: atrapa czujnika „zawiesza się” od 25 do 26,2 s – szkic sam przywraca pomiar (PASS).

**Zmiany 26.11.17 – zacinanie przy szybkich ruchach:**

* **przyczyna:** krok [A1] odrzucał próbki z |a| > 8 g lub |ω| > 2000 °/s, a czujnik pracuje w zakresie
  ±16 g / ±2000 °/s (przetwornik podaje do 15,99 g i 2293,7 °/s). Przy potrząsaniu czy szybkim obrocie
  odrzucane były całe serie próbek: płytka nie wysyłała wierszy (obraz w Processing stał), a po przerwie
  > 50 ms Δt zastępowano 10 ms, więc obrót z przerwy był tracony i model zostawał w złej orientacji
  (test S5 przed poprawką: błąd po ruchu do 180° w obu metodach i luki w danych),
* **poprawka:** granice [A1] = zakres przetwornika (16,5 g, 2300 °/s) – zgodnie z opisem algorytmu
  („poza zakresem pomiarowym”); odrzucane są tylko błędy transmisji i wartości niemożliwe. Próbki
  w nasyceniu przetwornika są przyjmowane i liczone osobno (`nasycone`),
* diagnostyka (tabela co 5 s, w CSV komentarz `# CSV:` co 5 s): `nasycone` oraz `maks. przerwa` – najdłuższa
  przerwa między próbkami w ostatnich 5 s (prawidłowo ok. 10 ms; większa = płytka czekała na port lub odczyt),
* przy starcie wiersz `# Przyczyna uruchomienia: …` (rejestr RESETREAS nRF52840, powtarzany w nagłówku CSV);
  „zanik zasilania” w trakcie pracy oznacza problem z kablem/złączem USB-C, a nie z programem,
* Processing: przy przerwie w danych port jest otwierany ponownie już po 2 s (wcześniej 6 s, ponawianie
  co 3 s zamiast 8 s); komunikat na ekranie, gdy płytka uruchomi się od nowa lub zgłosi zanik zasilania;
  w panelu – liczba nasyceń i maks. przerwa, gdy przekracza 30 ms.

**Zmiany względem `UNiOP_Orientacja` 26.11.03:**

* obliczenia wprost z `uniop_orientacja.h` (zweryfikowany rdzeń; wzory identyczne jak w
  `filtr_euler.h` / `filtr_madgwick.h`) – w raporcie: tabela 4.3 i rozdz. 4.4,
* etykiety kroków jak w opisie algorytmu ([A4] Δt, [A5] k_a),
* przy wyniku nieskończonym każda metoda zachowuje własny stan ([E7], [M9]) – jak w Pythonie
  (poprzednio błąd metody M cofał też metodę E),
* tabela z pomiarem po kalibracji (a, |a|/g, k_a, ω) i legendą,
* wiersze wysyłane w całości jednym `Serial.write()`; dane 100 Hz nigdy nie blokują pętli,
* rdzeń mbed: `Serial.availableForWrite()` zawsze zwraca tam 0 (poprzednia tabela w ogóle by się
  nie wypisywała), a `if (!Serial)` wywołuje `delay(1)` – szkic używa `Serial.dtr()`.

---

## 2. Wizualizacja – `UNiOP_Wizualizacja` (Processing 4)

1. Wgraj szkic na płytkę i **zamknij Serial Monitor** (port może mieć otwarty tylko jeden program).
2. Otwórz `UNiOP_Wizualizacja.pde` w Processing 4 (sprawdzone: 4.3 i 4.5.7; biblioteka Serial jest wbudowana) i uruchom.
3. Wybierz port cyfrą (następnym razem połączenie nastąpi samo). Program sam przełącza płytkę w tryb CSV.

**Bez płytki:** `D` – pokaz na danych syntetycznych z orientacją prawdziwą (S4: pochylenie 80°/89°/100°,
S3: gwałtowny ruch, S2: obroty), `O` – odtworzenie własnego nagrania CSV.

| klawisz | działanie |
|---|---|
| `1` `2` `3` | widok: kąty Eulera / kwaternion / porównanie obok siebie |
| `G` / `N` | przeguby kardana (φ, θ, ψ) / oś i kąt obrotu kwaternionu |
| `W` / `T` | kontur drugiej metody / kontur orientacji prawdziwej (demo) |
| mysz | przeciąganie – kamera, kółko – przybliżenie, `C` – kamera od nowa |
| `Z` / `K` | płytka: zerowanie orientacji / kalibracja żyroskopu |
| `R` | nagrywanie CSV do `nagrania/` (ten sam format co z płytki) |
| spacja, `+` `−` `←` `→` | pauza; w odtwarzaniu: prędkość i przewijanie o 5 s |
| `[` `]` | okno wykresów 10 / 20 / 40 s |
| `S` | zrzut ekranu PNG do `zrzuty/` |
| `M` / `L` / `P` | motyw jasny/ciemny / komunikaty płytki / wybór portu |
| `I` / `H` | „dlaczego kwaterniony?” / pomoc |

**Co pokazać na prezentacji** (opis także pod klawiszem `I`):

1. Widok `3`, płytka płasko – oba modele zgodne (e < 1°).
2. Powoli pochylaj przodem w dół do pionu (θ → 90°): w panelu rośnie 1/cos θ, w widoku `1`
   osie pierścieni φ i ψ ustawiają się w jednej linii (blokada przegubów), model E „pływa”, M stoi.
3. Powrót do poziomu: w metodzie E zostaje trwały błąd odchylenia (w demo S4: 2,3° wobec 0,1°).
4. Potrząśnij: k_a = 0 (szare pasy na wykresach), błąd E rośnie szybciej niż M.
5. Spoczynek: ψ dryfuje w obu metodach – bez magnetometru nie da się go korygować.

Uczciwie: obie metody różnią się zapisem orientacji **i** algorytmem korekcji – w spoczynku
metoda E ma mniejszy szum kątów; program to pokazuje, a nie ukrywa.

---

## 3. Sprawdzenie szkicu na komputerze – `test_szkicu_na_PC`

`python test_szkicu.py` (wymaga g++, numpy, scipy; korzysta z `../UNiOP_Algorytmy_26.11.03/python`)
kompiluje **niezmieniony** szkic z atrapą Arduino/LSM6DS3, podaje mu surowe wskazania czujnika
(przed kalibracją 6-pozycyjną, z biasem i szumem, kwantyzacja jak w bibliotece) dla scenariuszy
S2, S3, S4, S5 i porównuje wyjście CSV z `orientacja.py`. `--demo` odtwarza pliki demonstracyjne.

Wynik (26.11.17) – wszystkie testy PASS:

| scen. | szkic vs Python: pojedynczy krok E / M | cały przebieg E / M | błąd wzgl. prawdy maks. E / M |
|---|---|---|---|
| S2 | 8,9·10⁻⁵° / 1,0·10⁻⁴° | 2,0·10⁻⁴° / 2,9·10⁻⁴° | 0,56° / 1,19° |
| S3 | 8,4·10⁻⁵° / 1,0·10⁻³°* | 1,2·10⁻⁴° / 1,0·10⁻⁴° | 15,10° / 2,87° |
| S4 | 1,7·10⁻⁴° / 1,0·10⁻⁴° | 4,4·10⁻³° / 1,5·10⁻⁴° | 10,51° / 1,23° |
| S5 | 1,9·10⁻³° / 5,4·10⁻⁵° | –** / 5,2·10⁻⁵° | 170,0° / 21,1° |

S5 (nowy) – 4 s bardzo szybkiego ruchu: do ok. 2150 °/s i przyspieszenia liniowe do ok. 10 g. Przed
poprawką [A1] szkic tracił tu próbki (luki w Δt, 1379 zamiast 1429 wierszy) i obie metody kończyły
z błędem do 180°; po poprawce dane są ciągłe, a metoda M ma błąd maks. 21° (przyspieszenia liniowe,
k_a = 0 w 326 próbkach). Metoda E przy obrotach wokół kilku osi przechodzi przez θ = ±90° i traci
orientację – to wynik do raportu (blokada przegubów przy szybkim ruchu), a nie błąd programu.
\*\* tam obliczenia E są źle uwarunkowane (1/cos θ do 1000), więc różnice zaokrągleń float/double
rosną bez ograniczeń – dla E w S5 sprawdzany jest tylko pojedynczy krok.

\* jeden krok z |∇f| = 2,9·10⁻⁵ – kierunek ∇f/|∇f| [M6] jest wtedy źle uwarunkowany i reaguje na
zaokrąglenia float; 99,9 % kroków < 4·10⁻⁵°. Sprawdzane są też: [I1] bias (0,597/−0,400/0,303 °/s
wobec 0,6/−0,4/0,3), ciągłość próbek przy przepełnieniu `micros()`, zgodność k_a, odrzucanie błędnych
odczytów I2C, komendy `c/z/p/t` i wolny port USB.
