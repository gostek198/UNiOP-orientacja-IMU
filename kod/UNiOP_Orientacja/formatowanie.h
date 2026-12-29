/*
  formatowanie.h - UNiOP 2026: skladanie wierszy tekstu (tabela, CSV, komunikaty)
  ===============================================================================

  Kazdy wiersz wyjscia jest najpierw skladany w buforze (klasa Linia), a potem
  wysylany JEDNYM wywolaniem Serial.write(). Powody:
    - Serial.print(float) wysyla liczbe znak po znaku; w rdzeniu mbed kazdy znak
      to osobna transmisja USB, co spowalnia petle pomiarowa,
    - formatowanie liczb zmiennoprzecinkowych przez printf/snprintf nie jest
      dostepne w kazdym rdzeniu nRF52 (zalezy od konfiguracji biblioteki C),
    - wiersz wyslany w calosci nie miesza sie z innymi komunikatami.

  Plik nie zalezy od Arduino (tylko <stdint.h> i <stddef.h>), dzieki czemu ten sam
  kod formatowania mozna skompilowac i sprawdzic na komputerze.
*/
#ifndef UNIOP_FORMATOWANIE_H
#define UNIOP_FORMATOWANIE_H

#include <stddef.h>
#include <stdint.h>

class Linia {
public:
    // Najdluzszy wiersz programu (CSV) ma ok. 175 znakow. Pojemnosc < 256 B, bo tyle
    // ma bufor nadawczy USB w rdzeniu "Seeed nRF52 Boards" (TinyUSB) - wiersz zawsze
    // miesci sie w nim w calosci.
    static const size_t POJEMNOSC = 240;

    Linia() : n_(0), obcieta_(false) { buf_[0] = '\0'; }

    void wyczysc() { n_ = 0; obcieta_ = false; buf_[0] = '\0'; }
    size_t dlugosc() const { return n_; }
    const char *c_str() const { return buf_; }
    const uint8_t *bajty() const { return reinterpret_cast<const uint8_t *>(buf_); }
    bool obcieta() const { return obcieta_; }   // true - tekst nie zmiescil sie w buforze

    Linia &znak(char c)
    {
        if (n_ < POJEMNOSC) {
            buf_[n_++] = c;
            buf_[n_] = '\0';
        } else {
            obcieta_ = true;
        }
        return *this;
    }

    Linia &tekst(const char *t)
    {
        while (*t) znak(*t++);
        return *this;
    }

    Linia &spacje(int k)
    {
        while (k-- > 0) znak(' ');
        return *this;
    }

    Linia &powtorz(char c, int k)
    {
        while (k-- > 0) znak(c);
        return *this;
    }

    Linia &koniecWiersza() { return znak('\r').znak('\n'); }

    // Tekst wyrownany do lewej w polu o szerokosci szer (dopelniony spacjami).
    Linia &tekstPole(const char *t, int szer)
    {
        int k = 0;
        while (t[k] != '\0') k++;
        tekst(t);
        return spacje(szer - k);
    }

    // Tekst wyrownany do prawej w polu o szerokosci szer.
    Linia &tekstPoleP(const char *t, int szer)
    {
        int k = 0;
        while (t[k] != '\0') k++;
        spacje(szer - k);
        return tekst(t);
    }

    Linia &calkowita(uint64_t v)
    {
        char tmp[21];
        const int k = cyfry(tmp, v);
        for (int i = 0; i < k; i++) znak(tmp[i]);
        return *this;
    }

    Linia &calkowitaPole(uint64_t v, int szer)
    {
        char tmp[21];
        const int k = cyfry(tmp, v);
        spacje(szer - k);
        for (int i = 0; i < k; i++) znak(tmp[i]);
        return *this;
    }

    // Liczba z 'miejsca' cyframi po kropce (0..12), np. liczba(-1.5f, 3) -> "-1.500".
    Linia &liczba(double x, int miejsca)
    {
        char tmp[40];
        const int k = formatuj(tmp, x, miejsca);
        for (int i = 0; i < k; i++) znak(tmp[i]);
        return *this;
    }

    // Liczba wyrownana do prawej w polu o szerokosci szer (kolumny tabeli).
    Linia &liczbaPole(double x, int szer, int miejsca)
    {
        char tmp[40];
        const int k = formatuj(tmp, x, miejsca);
        spacje(szer - k);
        for (int i = 0; i < k; i++) znak(tmp[i]);
        return *this;
    }

    // Czas w sekundach z licznika mikrosekund: "12.345678" (dokladnie, bez float).
    Linia &sekundyZUs(uint64_t us, int miejsca)
    {
        if (miejsca < 0) miejsca = 0;
        if (miejsca > 6) miejsca = 6;
        uint64_t dzielnik = 1;
        for (int i = 0; i < 6 - miejsca; i++) dzielnik *= 10U;
        const uint64_t v = (us + dzielnik / 2U) / dzielnik;   // zaokraglenie
        uint64_t m = 1;
        for (int i = 0; i < miejsca; i++) m *= 10U;
        calkowita(v / m);
        if (miejsca > 0) {
            znak('.');
            char tmp[8];
            uint64_t ul = v % m;
            for (int i = miejsca - 1; i >= 0; i--) {
                tmp[i] = (char)('0' + (int)(ul % 10U));
                ul /= 10U;
            }
            for (int i = 0; i < miejsca; i++) znak(tmp[i]);
        }
        return *this;
    }

private:
    static int cyfry(char *tmp, uint64_t v)
    {
        char odwr[21];
        int k = 0;
        do {
            odwr[k++] = (char)('0' + (int)(v % 10U));
            v /= 10U;
        } while (v > 0U && k < 20);
        for (int i = 0; i < k; i++) tmp[i] = odwr[k - 1 - i];
        return k;
    }

    // Zapis liczby do tmp; zwraca liczbe znakow. Liczby niebedace skonczonymi -> "nan",
    // zbyt duze -> "ovf". Zero po zaokragleniu jest zapisywane bez znaku minus.
    static int formatuj(char *tmp, double x, int miejsca)
    {
        if (miejsca < 0) miejsca = 0;
        if (miejsca > 12) miejsca = 12;
        if (!(x - x == 0.0)) {                       // NaN lub nieskonczonosc
            tmp[0] = 'n'; tmp[1] = 'a'; tmp[2] = 'n';
            return 3;
        }
        uint64_t mnoznik = 1;
        for (int i = 0; i < miejsca; i++) mnoznik *= 10U;
        bool ujemna = x < 0.0;
        const double v = ujemna ? -x : x;
        if (v * (double)mnoznik > 9.0e18) {
            tmp[0] = 'o'; tmp[1] = 'v'; tmp[2] = 'f';
            return 3;
        }
        const uint64_t s = (uint64_t)(v * (double)mnoznik + 0.5);
        if (s == 0U) ujemna = false;
        int k = 0;
        if (ujemna) tmp[k++] = '-';
        k += cyfry(tmp + k, s / mnoznik);
        if (miejsca > 0) {
            tmp[k++] = '.';
            uint64_t ul = s % mnoznik;
            for (int i = miejsca - 1; i >= 0; i--) {
                tmp[k + i] = (char)('0' + (int)(ul % 10U));
                ul /= 10U;
            }
            k += miejsca;
        }
        return k;
    }

    char buf_[POJEMNOSC + 1];
    size_t n_;
    bool obcieta_;
};

#endif  // UNIOP_FORMATOWANIE_H
