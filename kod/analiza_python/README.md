# Analiza nagrań z płytki – testy z rozdz. 5 (UNiOP 2026)

Skrypty liczą wszystkie miary porównawcze z opisu projektu (rozdz. 2.7 i 5) na **prawdziwych
nagraniach z płytki**. Korzystają z implementacji referencyjnej `orientacja.py` (kopia 1:1
z `UNiOP_Algorytmy_26.11.03/python` – te same wzory co na płytce).

| skrypt | test z rozdz. 5 | co liczy |
|---|---|---|
| `test_spoczynku.py` | test spoczynku (dryf) | dryf odchylenia ψ [°/min] obu metod, dryf przewidywany z resztkowego biasu, szum i stałość φ, θ |
| `test_obrotu.py` | znany obrót i powrót | błąd kąta obrotu w punktach kontrolnych i błąd zamknięcia pętli po powrocie |
| `test_gwaltowny.py` | gwałtowne ruchy i θ ≈ 90° | błąd pionu względem akcelerometru, czas ustalenia, błąd po powrocie, zachowanie przy θ → 90° |
| `kontrola_implementacji.py` | sprawdzenie poprawności | kompletność danych, \|q\| = 1, płytka vs Python, Python vs biblioteka `ahrs`, czas iteracji (DWT) |
| `dobor_parametrow.py` | dobór α i β (rozdz. 2.8) | te same nagrania przeliczone dla 8 wartości α i β, kryterium – błąd w punktach kontrolnych |
| `analizuj_wszystko.py` | wszystko naraz | uruchamia powyższe i składa tabele do raportu w `wyniki/PODSUMOWANIE.txt` |
| `wspolne.py` | – | wczytywanie CSV, wykrywanie odcinków spoczynku, wykresy (używany przez pozostałe) |

Wyniki (raporty `.txt` i wykresy `.png`) trafiają do folderu `wyniki/`.

## Instalacja (raz)

```
pip install -r requirements.txt
```

## Jak nagrać dane

Nagrywaj w programie Processing klawiszem **R** (start/stop) – plik trafia do
`UNiOP_Wizualizacja/nagrania/UNiOP_nagranie_<data>.csv`. Po nagraniu **zmień nazwę pliku**, tak aby
zawierała rodzaj testu: `spoczynek_1.csv`, `obrot_1.csv`, `gwaltowny_1.csv` (po tym rozpoznaje je
`analizuj_wszystko.py`).

Przed każdym nagraniem: płytka po uruchomieniu leży nieruchomo ok. 9 s (kalibracja żyroskopu
i orientacja początkowa). Dobrze jest przed testem nacisnąć **Z** (zerowanie orientacji), żeby
nagranie zaczynało się od świeżego stanu. Każde położenie, w którym coś mierzymy, trzymaj
**nieruchomo co najmniej 2–3 s** – skrypty same wykrywają te odcinki spoczynku.

1. **Spoczynek** – płytka leży na stole 3–5 min. Nikt nie dotyka stołu.
2. **Znany obrót i powrót** – przyłóż płytkę do krawędzi pudełka lub kątownika. Położenie wyjściowe
   (3 s) → obrót o 90° po stole, czyli wokół osi pionowej Z (3 s) → powrót (3 s) → obrót o 90°
   wokół osi X (położenie na boku, 3 s) → powrót (3 s) → obrót o 60° wokół Y, np. oparcie o klin
   (3 s) → powrót (5 s). Kąty zapisz – podajesz je skryptowi jako `--katy 90,90,60`.
3. **Gwałtowne ruchy i θ ≈ 90°** – położenie wyjściowe (3 s) → potrząsanie i szybkie obroty
   (5 s) → nieruchomo (3 s) → powolne pochylenie przodem (złącze USB-C) w dół do pionu, przytrzymanie
   (3 s) → powrót dokładnie do położenia wyjściowego (5 s).

## Uruchomienie

Wszystko naraz (folder z nagraniami domyślnie `../UNiOP_Wizualizacja/nagrania`):

```
python analizuj_wszystko.py
python analizuj_wszystko.py moje_nagrania --katy 90,90,60
```

Pojedyncze testy:

```
python test_spoczynku.py nagrania/spoczynek_1.csv
python test_obrotu.py nagrania/obrot_1.csv --katy 90,90,60
python test_gwaltowny.py nagrania/gwaltowny_1.csv --prog 1.0
python kontrola_implementacji.py nagrania/obrot_1.csv
python dobor_parametrow.py --obrot nagrania/obrot_1.csv --katy 90,90,60 --gwaltowny nagrania/gwaltowny_1.csv --spoczynek nagrania/spoczynek_1.csv
```

## Próba bez płytki

W folderze `nagrania_przykladowe/` są trzy **syntetyczne** nagrania (nie pomiary!): przygotował je
szkic uruchomiony na komputerze z atrapą czujnika (`../test_szkicu_na_PC/generuj_nagrania_testowe.py`).
Mają dodatkowo orientację prawdziwą, więc skrypty podają też błąd względem prawdy:

```
python analizuj_wszystko.py nagrania_przykladowe --katy 90,90,60
```

Wynik tej próby (26.11.17): dryf ψ 1,09/1,10 °/min (przewidywany z biasu 1,08), błąd kąta obrotu
RMS 0,12°/0,11° (E/M), zamknięcie pętli 0,35°/0,26°, płytka vs Python ≤ 1·10⁻³°,
Python vs `ahrs` ≤ 4·10⁻¹³°. W nagraniach syntetycznych nie ma czasu iteracji (kolumny cykli = 0) –
pojawi się on dopiero w nagraniach z płytki.

## Jak czytać wyniki (najważniejsze pojęcia)

* **Błąd kątowy e** – o jaki kąt trzeba obrócić orientację wyznaczoną, żeby pokryła się z prawdziwą.
  Jedna liczba w stopniach, niezależna od zapisu (kąty Eulera czy kwaternion).
* **Kąt obrotu względem położenia wyjściowego** – w teście obrotu nie musimy znać osi; wystarczy,
  że płytkę obrócono o np. 90°. Błąd = |zmierzony kąt − 90°|. Po powrocie powinno być 0°.
* **Błąd pionu** – kąt między kierunkiem „w górę” z filtru a kierunkiem grawitacji z akcelerometru.
  W spoczynku akcelerometr mierzy samą grawitację, więc jest to niezależne odniesienie dla
  przechylenia i pochylenia (nie dla odchylenia – grawitacja nic o nim nie mówi).
* **Czas ustalenia** – po jakim czasie od końca ruchu błąd pionu spada poniżej progu (1°) i już
  nie wraca powyżej.
* **Dryf odchylenia** – o ile stopni na minutę „odpływa” ψ w spoczynku. Bez magnetometru jest
  w obu metodach; wynika z resztkowego biasu żyroskopu.
* **Pojedynczy krok płytka vs Python** – stan z płytki przed krokiem wstawiony do Pythona, jeden krok
  w obu – różnica pokazuje, czy wzory na płytce są takie same jak w implementacji referencyjnej.
  Przy θ ≈ 90° porównanie całego przebiegu metody E rozjeżdża się (złe uwarunkowanie wzmacnia różnice
  zaokrągleń float/double) – to nie błąd, dlatego rozstrzyga test pojedynczego kroku.
