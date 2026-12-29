/*
  UNiOP 2026 - KALIBRACJA AKCELEROMETRU METODA 6 POZYCJI
  ======================================================
  Plytka:     Seeed Studio XIAO nRF52840 Sense (IMU LSM6DS3TR-C, I2C, adres 0x6A)
  Biblioteka: Seeed Arduino LSM6DS3
  Autor:      Krystian Gostomski, wersja 26.11.03

  CEL: wyznaczenie offsetu o i skali k kazdej osi akcelerometru (rozdz. 4.3 opisu projektu):
         o = (a+ + a-) / 2,     k = 2 / (a+ - a-),     a_corr = (a_raw - o) * k     [g]
       gdzie a+ i a- to srednie wskazania osi skierowanej pionowo w gore i w dol.
       Kalibracja jest jednorazowa dla danego egzemplarza plytki. Zyroskop kalibruje
       sie automatycznie przy kazdym uruchomieniu szkicu UNiOP_Orientacja.

  USTAWIENIA CZUJNIKA identyczne jak w UNiOP_Orientacja (+-16 g, 416 Hz, BDU = 1),
  dzieki czemu wyznaczone stale pasuja do szkicu glownego bez przeliczania.

  JAK KALIBROWAC (Serial Monitor 115200, wpisz litere i Enter):
    1. Poloz plytke na plaskim, stabilnym podlozu jedna sciana do dolu (np. os Z w gore).
    2. Zabierz rece i nacisnij Enter -> 1 s przerwy, potem ok. 2 s pomiaru (400 probek).
    3. Powtorz dla 6 polozen: +X, -X, +Y, -Y, +Z, -Z (kazda os raz w gore i raz w dol).
       Program sam rozpoznaje polozenie i odrzuca pomiary z ruchem lub zbyt ukosne.
    4. Po 6 polozeniach program wypisze stale do skopiowania do UNiOP_Orientacja.ino
       i przejdzie do TESTU: w kazdym polozeniu |a| powinno wynosic ok. 1.000 g.
    Komendy: Enter - pomiar | c - cofnij ostatni | r - od nowa | t - test na zywo
*/

#include <Arduino.h>
#include <Wire.h>
#include <LSM6DS3.h>
#include <math.h>

LSM6DS3 imu(I2C_MODE, 0x6A);
#if defined(TARGET_SEEED_XIAO_NRF52840_SENSE) || defined(TARGET_SEEED_XIAO_NRF52840_SENSE_PLUS)
#define IMU_WIRE Wire1
#else
#define IMU_WIRE Wire
#endif

// ---------------------------------------------------------------------------
// Parametry pomiaru i kryteria akceptacji
// ---------------------------------------------------------------------------
const int PROBKI = 400;                  // probek na polozenie
const int ODSTEP_MS = 5;
const float MAX_STD_G = 0.015f;          // plytka nieruchoma
const float MIN_MODUL_G = 0.90f;         // |a| w spoczynku ok. 1 g
const float MAX_MODUL_G = 1.10f;
const float MIN_OS_DOMINUJACA_G = 0.90f; // os prawie pionowa
const float MAX_OS_POPRZECZNA_G = 0.20f;
const float LIMIT_PROBKI_G = 4.0f;       // pojedyncza probka (spoczynek)
const float MIN_SKALA = 0.80f, MAX_SKALA = 1.20f, MAX_OFFSET_G = 0.25f;   // wartosci wiarygodne

const char *NAZWY[6] = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};
float pomiar[6] = {0, 0, 0, 0, 0, 0};    // a+ i a- kazdej osi [g]
bool zebrane[6] = {false, false, false, false, false, false};
int kolejnosc[6];                        // do cofania pomiarow
int liczbaZebranych = 0;

float offset[3] = {0, 0, 0};
float skala[3] = {1, 1, 1};
bool wynikGotowy = false;

// ---------------------------------------------------------------------------
bool uruchomImu();
bool odczytajAcc(float a[3]);
bool zmierzPolozenie(float sr[3], float sd[3]);
void wypiszStan();
void wykonajPomiar();
void obliczKalibracje();
void testNaZywo();
char czekajNaKomende();

// ---------------------------------------------------------------------------
void setup()
{
    Serial.begin(115200);
    while (!Serial) delay(10);          // kalibracja wymaga otwartego Serial Monitora
    delay(200);
    Serial.println();
    Serial.println("=== UNiOP 2026: KALIBRACJA AKCELEROMETRU - 6 POZYCJI ===");
    while (!uruchomImu()) {
        Serial.println("BLAD: LSM6DS3 nie odpowiada (I2C 0x6A). Ponawiam za 1 s...");
        delay(1000);
    }
    Serial.println("Czujnik: +-16 g, 416 Hz, BDU = 1 (jak w UNiOP_Orientacja).");
    Serial.println("Poloz plytke nieruchomo jedna sciana do dolu i nacisnij Enter.");
    Serial.println("Komendy: Enter - pomiar | c - cofnij ostatni | r - od nowa | t - test na zywo");
    wypiszStan();
}

void loop()
{
    const char k = czekajNaKomende();
    if (k == 'r') {
        for (int i = 0; i < 6; i++) zebrane[i] = false;
        liczbaZebranych = 0;
        wynikGotowy = false;
        Serial.println("Od nowa.");
        wypiszStan();
    } else if (k == 'c') {
        if (liczbaZebranych > 0) {
            const int s = kolejnosc[--liczbaZebranych];
            zebrane[s] = false;
            wynikGotowy = false;
            Serial.print("Usunieto pomiar ");
            Serial.println(NAZWY[s]);
        }
        wypiszStan();
    } else if (k == 't') {
        testNaZywo();
    } else {
        wykonajPomiar();
        if (liczbaZebranych == 6 && !wynikGotowy) {
            obliczKalibracje();
            if (wynikGotowy) testNaZywo();
        }
    }
}

// ---------------------------------------------------------------------------
// Czujnik - te same ustawienia co w szkicu glownym
// ---------------------------------------------------------------------------
bool uruchomImu()
{
    imu.settings.accelEnabled = 1;
    imu.settings.accelRange = 16;
    imu.settings.accelSampleRate = 416;
    imu.settings.accelBandWidth = 100;
    imu.settings.gyroEnabled = 1;
    imu.settings.gyroRange = 2000;
    imu.settings.gyroSampleRate = 416;
    if (imu.begin() != 0) return false;
    IMU_WIRE.setClock(400000UL);
    uint8_t ctrl3 = 0;
    if (imu.readRegister(&ctrl3, 0x12) != 0) return false;
    if (imu.writeRegister(0x12, (uint8_t)(ctrl3 | 0x44)) != 0) return false;   // BDU + IF_INC
    delay(100);
    return true;
}

// Odczyt 3 osi [g] z ta sama walidacja co w szkicu glownym
bool odczytajAcc(float a[3])
{
    const uint32_t przed = (uint32_t)imu.nonSuccessCounter + (uint32_t)imu.allOnesCounter;
    a[0] = imu.readFloatAccelX();
    a[1] = imu.readFloatAccelY();
    a[2] = imu.readFloatAccelZ();
    const uint32_t po = (uint32_t)imu.nonSuccessCounter + (uint32_t)imu.allOnesCounter;
    if (po != przed) return false;
    for (int i = 0; i < 3; i++) {
        if (!isfinite(a[i]) || fabsf(a[i]) > LIMIT_PROBKI_G) return false;
    }
    return true;
}

// Srednia i odchylenie standardowe z PROBKI odczytow (sumy w double)
bool zmierzPolozenie(float sr[3], float sd[3])
{
    double s[3] = {0, 0, 0}, s2[3] = {0, 0, 0};
    for (int i = 0; i < PROBKI; i++) {
        float a[3];
        if (!odczytajAcc(a)) return false;
        for (int j = 0; j < 3; j++) {
            s[j] += a[j];
            s2[j] += (double)a[j] * a[j];
        }
        delay(ODSTEP_MS);
    }
    for (int j = 0; j < 3; j++) {
        const double m = s[j] / PROBKI;
        double v = s2[j] / PROBKI - m * m;
        if (v < 0.0) v = 0.0;
        sr[j] = (float)m;
        sd[j] = (float)sqrt(v);
    }
    return true;
}

void wypiszStan()
{
    Serial.print("Zebrane polozenia: ");
    for (int i = 0; i < 6; i++) {
        Serial.print(NAZWY[i]);
        Serial.print(zebrane[i] ? "[OK] " : "[  ] ");
    }
    Serial.println();
}

void wykonajPomiar()
{
    Serial.println("Pomiar za 1 s - nie dotykaj plytki...");
    delay(1000);
    float sr[3], sd[3];
    if (!zmierzPolozenie(sr, sd)) {
        Serial.println("ODRZUCONO: blad odczytu czujnika. Sprobuj ponownie.");
        return;
    }
    Serial.print("Srednia [g] X/Y/Z: ");
    for (int j = 0; j < 3; j++) { Serial.print(sr[j], 5); Serial.print(j < 2 ? " / " : ""); }
    Serial.print("   odch. std [g]: ");
    for (int j = 0; j < 3; j++) { Serial.print(sd[j], 5); Serial.print(j < 2 ? " / " : ""); }
    Serial.println();

    if (sd[0] > MAX_STD_G || sd[1] > MAX_STD_G || sd[2] > MAX_STD_G) {
        Serial.println("ODRZUCONO: plytka sie poruszala. Podeprzyj ja stabilnie i powtorz.");
        return;
    }
    const float modul = sqrtf(sr[0] * sr[0] + sr[1] * sr[1] + sr[2] * sr[2]);
    if (modul < MIN_MODUL_G || modul > MAX_MODUL_G) {
        Serial.println("ODRZUCONO: |a| poza zakresem 0.90-1.10 g.");
        return;
    }
    int os = 0;
    for (int j = 1; j < 3; j++) if (fabsf(sr[j]) > fabsf(sr[os])) os = j;
    bool pionowa = fabsf(sr[os]) >= MIN_OS_DOMINUJACA_G;
    for (int j = 0; j < 3; j++) if (j != os && fabsf(sr[j]) > MAX_OS_POPRZECZNA_G) pionowa = false;
    if (!pionowa) {
        Serial.println("ODRZUCONO: zadna os nie jest wystarczajaco pionowa. Poloz plytke plasko na scianie.");
        return;
    }
    const int slot = 2 * os + (sr[os] < 0.0f ? 1 : 0);
    if (zebrane[slot]) {
        Serial.print("ODRZUCONO: polozenie ");
        Serial.print(NAZWY[slot]);
        Serial.println(" jest juz zebrane - ustaw inna sciane.");
        return;
    }
    pomiar[slot] = sr[os];
    zebrane[slot] = true;
    kolejnosc[liczbaZebranych++] = slot;
    Serial.print("Przyjeto polozenie ");
    Serial.println(NAZWY[slot]);
    wypiszStan();
}

void obliczKalibracje()
{
    bool wiarygodne = true;
    for (int j = 0; j < 3; j++) {
        const float plus = pomiar[2 * j], minus = pomiar[2 * j + 1];
        const float roznica = plus - minus;
        if (roznica < 1.2f) {
            Serial.println("BLAD: roznica wskazan +/- jest za mala - powtorz kalibracje (r).");
            return;
        }
        offset[j] = 0.5f * (plus + minus);     // o = (a+ + a-) / 2
        skala[j] = 2.0f / roznica;             // k = 2 / (a+ - a-)
        if (fabsf(offset[j]) > MAX_OFFSET_G || skala[j] < MIN_SKALA || skala[j] > MAX_SKALA) wiarygodne = false;
    }
    wynikGotowy = true;

    Serial.println();
    Serial.println("=========== WYNIK KALIBRACJI ===========");
    Serial.println("Os |   a+ [g]   |   a- [g]   | offset o [g] |  skala k");
    const char osie[3] = {'X', 'Y', 'Z'};
    for (int j = 0; j < 3; j++) {
        Serial.print(' ');
        Serial.print(osie[j]);
        Serial.print(" | ");
        Serial.print(pomiar[2 * j], 6);
        Serial.print(" | ");
        Serial.print(pomiar[2 * j + 1], 6);
        Serial.print(" | ");
        Serial.print(offset[j], 7);
        Serial.print("   | ");
        Serial.println(skala[j], 7);
    }
    if (!wiarygodne) {
        Serial.println("UWAGA: nietypowy offset lub skala - sprawdz ustawienie plytki i powtorz (r).");
    }
    Serial.println();
    Serial.println("---- SKOPIUJ DO UNiOP_Orientacja.ino (zamien istniejace wiersze) ----");
    Serial.print("const float ACC_OFFSET[3] = {");
    for (int j = 0; j < 3; j++) { Serial.print(offset[j], 7); Serial.print(j < 2 ? "f, " : "f};\n"); }
    Serial.print("const float ACC_SKALA[3] = {");
    for (int j = 0; j < 3; j++) { Serial.print(skala[j], 7); Serial.print(j < 2 ? "f, " : "f};\n"); }
    Serial.println("----------------------------------------------------------------------");
}

// Test: srednia z 50 probek co 0.5 s; po kalibracji |a| ~ 1.000 g w kazdym polozeniu.
void testNaZywo()
{
    Serial.println();
    Serial.println("TEST NA ZYWO (dowolny znak + Enter konczy). Ustawiaj plytke w roznych polozeniach.");
    Serial.println("  a po kalibracji X / Y / Z [g]           |a| po kalibr. [g]   |a| surowe [g]");
    while (Serial.available() > 0) Serial.read();
    while (Serial.available() == 0) {
        double s[3] = {0, 0, 0};
        int n = 0;
        for (int i = 0; i < 50; i++) {
            float a[3];
            if (odczytajAcc(a)) {
                for (int j = 0; j < 3; j++) s[j] += a[j];
                n++;
            }
            delay(10);
        }
        if (n == 0) continue;
        float raw[3], cal[3];
        for (int j = 0; j < 3; j++) {
            raw[j] = (float)(s[j] / n);
            cal[j] = (raw[j] - offset[j]) * skala[j];
        }
        Serial.print("  ");
        for (int j = 0; j < 3; j++) { Serial.print(cal[j], 4); Serial.print(j < 2 ? " / " : ""); }
        Serial.print("        ");
        Serial.print(sqrtf(cal[0] * cal[0] + cal[1] * cal[1] + cal[2] * cal[2]), 4);
        Serial.print("              ");
        Serial.println(sqrtf(raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2]), 4);
    }
    while (Serial.available() > 0) Serial.read();
    Serial.println("Koniec testu. Enter - kolejny pomiar, r - od nowa, t - test.");
}

// Czeka na komende; Enter (lub dowolny inny znak) oznacza pomiar.
char czekajNaKomende()
{
    while (Serial.available() == 0) delay(10);
    delay(30);
    char k = 0;
    while (Serial.available() > 0) {
        const char c = (char)Serial.read();
        if (k == 0 && c != '\r' && c != '\n' && c != ' ') k = (char)tolower(c);
    }
    return k;   // 0 = sam Enter
}
