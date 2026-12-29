// uruchom_szkic.cpp - UNiOP 2026: szkic UNiOP_Orientacja.ino uruchomiony na komputerze z atrapa
// czujnika (katalog atrapa/). Uzycie (robi to test_szkicu.py):
//   uruchom_szkic swiat.txt t0_us czas_s "komendy" [co_ile_blad_I2C] [szybkosc_USB_B_na_us]
//   komendy: pary t:znak, np. "0:c,30.5:z" (t - czas swiata [s])
#include "Arduino.h"
#include "Wire.h"
#include "LSM6DS3.h"
#include <vector>
#include <string>
#include <cstdlib>
uint64_t g_czasUs = 0;
AtrapaSerial Serial;
TwoWire Wire, Wire1;
std::vector<ProbkaSwiata> g_swiat;
uint64_t g_t0Us = 0;
uint32_t g_coIleBlad = 0;
uint64_t g_awariaOdUs = 0, g_awariaDoUs = 0;
uint64_t g_okresMicros = 0;
#include "UNiOP_Orientacja.ino"
int main(int argc, char **argv) {
    if (argc < 5) { fprintf(stderr, "uzycie\n"); return 2; }
    FILE *f = fopen(argv[1], "r"); if (!f) return 2;
    ProbkaSwiata p; double t;
    while (fscanf(f, "%lf %lf %lf %lf %lf %lf %lf", &t, &p.a[0], &p.a[1], &p.a[2], &p.w[0], &p.w[1], &p.w[2]) == 7) g_swiat.push_back(p);
    fclose(f);
    g_t0Us = strtoull(argv[2], 0, 10); g_czasUs = g_t0Us;
    const double czas = atof(argv[3]);
    std::vector<std::pair<double, char>> kom;
    std::string s = argv[4]; size_t i = 0;
    while (i < s.size()) { size_t d = s.find(':', i); size_t k = s.find(',', d); if (k == std::string::npos) k = s.size();
        kom.push_back({atof(s.substr(i, d - i).c_str()), s[d + 1]}); i = k + 1; }
    if (argc > 5) g_coIleBlad = (uint32_t)atoi(argv[5]);
    if (argc > 6) Serial.szybkosc = atof(argv[6]);
    if (argc > 9) { g_okresMicros = strtoull(argv[9], 0, 10); okresMicros = (uint32_t)g_okresMicros; }
    if (argc > 8) { g_awariaOdUs = (uint64_t)(atof(argv[7]) * 1e6); g_awariaDoUs = (uint64_t)(atof(argv[8]) * 1e6); }
    size_t ik = 0;
    auto komendy = [&]() { double tw = (double)(g_czasUs - g_t0Us) * 1e-6;
        while (ik < kom.size() && kom[ik].first <= tw) Serial.rx.push_back(kom[ik++].second); };
    komendy();
    setup();
    fprintf(stderr, "t_init_swiata %.6f\n", (double)(uint32_t)(tPoprzedniejUs - (uint32_t)g_t0Us) * 1e-6);
    const uint64_t koniec = g_t0Us + (uint64_t)(czas * 1e6);
    while (g_czasUs < koniec) { komendy(); loop(); }
    fprintf(stderr, "koniec: czas %.3f s, wyslano %llu B, pominiete wiersze %u, czekanie na USB %.1f ms, pominiete okresy %u, dt zastapione %u\n",
            (double)(g_czasUs - g_t0Us) * 1e-6, (unsigned long long)Serial.bajty, lic.pominieteWiersze, Serial.czekanieUs * 1e-3, lic.pominieteOkresy, lic.dtZastapione);
    return 0;
}
