# Orientacja przestrzenna z IMU: kąty Eulera i kwaterniony

Projekt z przedmiotu **Układy nawigacji i orientacji przestrzennej** (UNiOP 2026), studia magisterskie, semestr 2, Wydział MEiL Politechniki Warszawskiej.

Autor: Krystian Gostomski. Prowadzący: prof. Janusz Narkiewicz.

Program na płytce XIAO nRF52840 Sense wyznacza orientację dwiema metodami na tych samych pomiarach co 10 ms:

- **metoda E:** kąty Eulera i filtr komplementarny (α = 0,98),
- **metoda M:** kwaterniony i filtr Madgwicka 6DOF (β = 0,1 rad/s).

![Obie metody przy pochyleniu 89°](obrazy/01_porownanie_S4_89st.png)

## Najważniejsze wyniki

| Największy błąd orientacji (symulacja) | Kąty Eulera | Kwaterniony |
|---|---|---|
| Spokojne obroty | 0,56° | 1,19° |
| Gwałtowny ruch (do 250 °/s i 1 g) | 15,10° | 2,87° |
| Pochylenie do 80°, 89° i 100° | 10,51° | 1,23° |
| Bardzo szybki ruch (do 2150 °/s i 10 g) | 170,0° | 21,1° |

- **Na płytce** metody różniły się w zwykłych ruchach najwyżej o 1,2°, a przy pochyleniu ok. 90° o 105°. Po powrocie do poziomu zostało 7,0° różnicy w odchyleniu.
- **Czas jednego kroku** na mikrokontrolerze: 26,8 µs (kąty Eulera) i 4,9 µs (kwaterniony).
- **Wniosek:** orientację należy liczyć na kwaternionach, a na kąty Eulera przeliczać dopiero wynik, do pokazania człowiekowi.

![Nagranie z płytki](kod/analiza_python/wyniki/rys_pokaz.png)

## Zawartość

```
kod/
  UNiOP_Orientacja/                program na płytkę: odczyt, kalibracja, obie metody
  UNiOP_Kalibracja_Akcelerometru/  kalibracja akcelerometru w 6 pozycjach
  UNiOP_Wizualizacja/              wizualizacja 3D na żywo (Processing 4) i nagranie z płytki
  UNiOP_Algorytmy_26.11.03/        wzorcowe obliczenia w Pythonie, symulator czujnika, testy C++
  analiza_python/                  analiza nagrań z płytki i wyniki
  test_szkicu_na_PC/               test całego programu na komputerze, bez płytki
  README.md                        szczegółowa instrukcja i historia zmian
dokumentacja/
  raport/                          raport końcowy
  notatki/                         notatki do metody i obliczeń, test ABCD
  wyzwania/                        opis problemów i rozwiązań
prezentacja/                       prezentacja końcowa
obrazy/                            zrzuty ekranu programu
```

Foldery w `kod/` muszą leżeć obok siebie i zachować nazwy, bo programy odwołują się do siebie po ścieżkach.

## Uruchomienie

**Płytka:** otwórz `kod/UNiOP_Orientacja/UNiOP_Orientacja.ino` w Arduino IDE 2 (pakiet *Seeed nRF52 Boards*, biblioteka *Seeed Arduino LSM6DS3*) i wgraj. Po starcie płytka musi leżeć nieruchomo ok. 9 s. Współczynniki kalibracji akcelerometru w kodzie dotyczą jednego egzemplarza płytki. Dla innego trzeba je wyznaczyć programem kalibracyjnym.

**Wizualizacja:** otwórz `kod/UNiOP_Wizualizacja/UNiOP_Wizualizacja.pde` w Processing 4. Bez płytki naciśnij `D`, żeby zobaczyć pokaz na danych z symulacji.

**Python:**

```powershell
pip install -r kod/analiza_python/requirements.txt
cd kod/analiza_python
python analizuj_wszystko.py
```

**Test programu na komputerze** (wymaga `g++`):

```powershell
cd kod/test_szkicu_na_PC
python test_szkicu.py
```

## Ograniczenia

- Błędy względem prawdziwej orientacji pochodzą z symulacji, bo na płytce nie było zewnętrznego wzorca.
- Na płytce wykonano jedno nagranie (51,5 s).
- Czujnik nie ma magnetometru, więc odchylenie dryfuje w obu metodach (ok. 1,2° na minutę w symulacji).
