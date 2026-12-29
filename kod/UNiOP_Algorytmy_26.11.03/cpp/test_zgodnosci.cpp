/*
  test_zgodnosci.cpp - UNiOP 2026: uruchamia rdzen C++ (uniop_orientacja.h) na danych
  przygotowanych przez python/porownaj_cpp.py i zapisuje wyniki do porownania z Pythonem.

  Kompilacja (robi to automatycznie porownaj_cpp.py):
      g++ -std=c++11 -O2 -Wall -Wextra -Wconversion -Wdouble-promotion -Werror \
          test_zgodnosci.cpp -o test_zgodnosci

  Plik wejsciowy (tekst):
      wiersz 1:  N tryb phi0 theta0 alfa beta brama
                 tryb 0 - caly przebieg (stan przenoszony miedzy krokami w float),
                 tryb 1 - pojedyncze kroki (stan przed krokiem podany z Pythona).
      wiersze 2..N+1:  dt wx wy wz ax ay az  [phi theta psi q0 q1 q2 q3  - tylko tryb 1]
  Plik wyjsciowy - po kazdej probce:
      k_a  phi theta psi  qE0 qE1 qE2 qE3  qM0 qM1 qM2 qM3
*/
#include <stdio.h>

#include "uniop_orientacja.h"

int main(int argc, char** argv) {
    if (argc != 3) {
        fprintf(stderr, "uzycie: %s wejscie.txt wyjscie.txt\n", argv[0]);
        return 2;
    }
    FILE* fi = fopen(argv[1], "r");
    FILE* fo = fopen(argv[2], "w");
    if (!fi || !fo) {
        fprintf(stderr, "nie mozna otworzyc plikow\n");
        return 2;
    }
    int n = 0, tryb = 0, brama = 1;
    float phi0 = 0, theta0 = 0, alfa = 0, beta = 0;
    if (fscanf(fi, "%d %d %f %f %f %f %d", &n, &tryb, &phi0, &theta0, &alfa, &beta, &brama) != 7) {
        fprintf(stderr, "zly naglowek\n");
        return 2;
    }
    const uniop::ParametryWspolne pw(0.01f, 0.05f, 0.8f, 1.2f, brama != 0);
    uniop::FiltrEuler fe{uniop::ParametryEuler(alfa)};
    uniop::FiltrMadgwick fm{uniop::ParametryMadgwick(beta)};
    fe.inicjalizuj(phi0, theta0, 0.0f);                     // [I2]
    fm.inicjalizuj(uniop::eulerDoKw(phi0, theta0, 0.0f));   // [I3]

    for (int k = 0; k < n; ++k) {
        float dt;
        uniop::Probka s;
        if (fscanf(fi, "%f %f %f %f %f %f %f", &dt, &s.wx, &s.wy, &s.wz, &s.ax, &s.ay, &s.az) != 7) {
            fprintf(stderr, "blad danych w wierszu %d\n", k + 2);
            return 2;
        }
        if (tryb == 1) {
            float ph, th, ps;
            uniop::Kwaternion q;
            if (fscanf(fi, "%f %f %f %f %f %f %f", &ph, &th, &ps, &q.q0, &q.q1, &q.q2, &q.q3) != 7) {
                fprintf(stderr, "blad stanu w wierszu %d\n", k + 2);
                return 2;
            }
            fe.inicjalizuj(ph, th, ps);
            fm.inicjalizuj(q);
        }
        const bool ka = uniop::akcelerometrWiarygodny(s, pw);   // [A5]
        const bool okE = fe.krok(s, dt, ka);
        const bool okM = fm.krok(s, dt, ka);
        if (!okE || !okM) fprintf(stderr, "krok %d: wynik nieskonczony (E=%d, M=%d)\n", k, okE, okM);
        const uniop::KatyEulera e = fe.katy();
        const uniop::Kwaternion qe = fe.kwaternion();
        const uniop::Kwaternion qm = fm.kwaternion();
        fprintf(fo, "%d %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g\n", ka ? 1 : 0,
                (double)e.phi, (double)e.theta, (double)e.psi,
                (double)qe.q0, (double)qe.q1, (double)qe.q2, (double)qe.q3,
                (double)qm.q0, (double)qm.q1, (double)qm.q2, (double)qm.q3);
    }
    fclose(fi);
    fclose(fo);
    return 0;
}
