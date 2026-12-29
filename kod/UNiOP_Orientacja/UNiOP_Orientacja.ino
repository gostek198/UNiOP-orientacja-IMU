/*
  UNiOP 2026 - ORIENTACJA PRZESTRZENNA: KATY EULERA vs KWATERNION
  ================================================================
  Plytka:        Seeed Studio XIAO nRF52840 Sense (IMU LSM6DS3TR-C, I2C, adres 0x6A)
  Biblioteka:    "Seeed Arduino LSM6DS3" (Menedzer bibliotek Arduino IDE)
  Pakiet plytek: "Seeed nRF52 Boards" lub "Seeed nRF52 mbed-enabled Boards",
                 plytka "Seeed XIAO nRF52840 Sense" (szkic dziala z oboma pakietami)
  Autor:         Krystian Gostomski, wersja 26.12.06

  PLIKI SZKICU (zakladki w Arduino IDE)
    UNiOP_Orientacja.ino - odczyt czujnika, kalibracja, inicjalizacja, petla glowna, wyniki
    uniop_orientacja.h   - rdzen obliczeniowy obu metod: ten sam plik (bajt w bajt) co
                           UNiOP_Algorytmy_26.11.03/cpp/uniop_orientacja.h, sprawdzony
                           wzgledem implementacji w Pythonie (porownaj_cpp.py)
    formatowanie.h       - skladanie wierszy tekstu bez printf (tabela, CSV, komunikaty)

  PRZEBIEG OBLICZEN (etykiety krokow jak w opisie algorytmu, rozdz. 3)
    setup():  uruchomienie IMU (+-16 g, +-2000 deg/s, ODR 416 Hz, BDU = 1)
              [I1] bias zyroskopu z N_b = 1000 probek w spoczynku
              [I2] orientacja poczatkowa phi0, theta0 z N_0 = 100 probek, psi0 = 0
              [I3] wspolny stan poczatkowy metod E i M
    loop():   co 10 ms (100 Hz):
              [A1] odczyt i walidacja probki      [A2] kalibracja akcelerometru
              [A3] kalibracja zyroskopu           [A4] krok czasowy dt
              [A5] znacznik k_a (wspolny dla obu metod)
              METODA E [E1]-[E8]: katy Eulera Z-Y-X + filtr komplementarny
              METODA M [M1]-[M10]: kwaternion + filtr Madgwicka (6DOF)
              -> tabela / CSV / Serial Plotter
    Obie metody dostaja TE SAMA probke, ten sam dt i ten sam znacznik k_a.

  KOMENDY (Serial Monitor, 115200, wpisz litere i nacisnij Enter)
    t - tabela 10 Hz (domyslnie): pomiar po kalibracji, katy E, kwaternion M, katy z q
    c - CSV: kazda probka (zapis do analizy w Pythonie; z tego trybu korzysta Processing)
    p - Serial Plotter: katy obu metod i kat miedzy nimi
    z - zerowanie: nowa orientacja poczatkowa [I2]-[I3] (plytka nieruchoma, ok. 1 s)
    k - ponowna kalibracja zyroskopu [I1]-[I3] (plytka nieruchoma, ok. 8 s)
    h - pomoc i legenda tabeli

  KONWENCJE (rozdz. 2.2): uklad odniesienia X - przod, Y - w lewo, Z - w gore,
  g = [0, 0, -9.80665] m/s^2; os X czujnika wskazuje zlacze USB-C. Katy Z-Y-X:
  R = Rz(psi) Ry(theta) Rx(phi). Kwaternion q = [q0 q1 q2 q3], q0 - czesc skalarna,
  obrot z ukladu ciala do ukladu odniesienia. Odchylenie psi liczone wzgledem
  orientacji poczatkowej (brak magnetometru), dlatego dryfuje.
*/

#include <Arduino.h>
#include <Wire.h>
#include <LSM6DS3.h>

#include "uniop_orientacja.h"
#include "formatowanie.h"

// ============================================================================
// KONFIGURACJA
// ============================================================================

// --- Czujnik. Biblioteka LSM6DS3 na XIAO nRF52840 Sense korzysta z wewnetrznej
//     magistrali Wire1 (ten sam warunek co w LSM6DS3.cpp).
LSM6DS3 imu(I2C_MODE, 0x6A);
#if defined(TARGET_SEEED_XIAO_NRF52840_SENSE) || defined(TARGET_SEEED_XIAO_NRF52840_SENSE_PLUS)
#define IMU_WIRE Wire1
#else
#define IMU_WIRE Wire
#endif

const char *const WERSJA = "26.12.06";
const uint32_t I2C_ZEGAR_HZ = 400000UL;
const uint32_t SERIAL_CZEKAJ_MS = 5000UL;

// --- Odzyskiwanie czujnika. Zdarza sie, ze czujnik IMU (albo sterownik I2C ukladu nRF52840)
//     po bledzie na magistrali przestaje odpowiadac i KAZDY kolejny odczyt jest bledny - bez
//     tej procedury pomagal tylko przycisk RESET (plytka "zamierala": brak wierszy danych).
//     Po BLEDY_DO_RESTARTU kolejnych blednych odczytach magistrala jest wylaczana, czujnik
//     odlaczany od zasilania i uruchamiany od nowa (dalej z wolniejszym zegarem I2C).
const uint32_t I2C_ZEGAR_AWARYJNY_HZ = 100000UL;
const uint32_t BLEDY_DO_RESTARTU = 10;               // 10 probek = 0,1 s
const uint32_t RESTART_ODSTEP_MS = 500;              // najczesciej co 0,5 s

// --- [A2] Kalibracja akcelerometru (6 pozycji, szkic UNiOP_Kalibracja_Akcelerometru,
//     tabela 2 raportu):  a_corr = (a_raw - offset) * skala  [g]
const float ACC_OFFSET[3] = {-0.0002655f, -0.0015311f, 0.0544855f};   // o [g]
const float ACC_SKALA[3] = {0.9914756f, 0.9957497f, 0.9990954f};      // k [-]

// --- [I1] Kalibracja zyroskopu (przy kazdym uruchomieniu)
const int ZYRO_PROBKI = 1000;                        // N_b
const int ZYRO_MIN_POPRAWNYCH = (ZYRO_PROBKI * 98) / 100;
const int ZYRO_ODSTEP_MS = 5;
const float ZYRO_MAX_STD_DPS = 1.0f;                 // plytka nieruchoma
const float ZYRO_MAX_SREDNIA_DPS = 5.0f;             // wiarygodna wartosc biasu
const int ZYRO_MAX_PROB = 5;

// --- [I2] Orientacja poczatkowa
const int INIT_PROBKI = 100;                         // N_0 (ok. 1 s)
const int INIT_MIN_PROBEK = 95;
const float INIT_MAX_STD_G = 0.02f;
const float INIT_MAX_OMEGA_DPS = 2.0f;

// --- [A1] Walidacja probki. Granice = zakres przetwornika (+-16 g -> maks. 15,99 g;
//     +-2000 deg/s -> maks. 32767 * 70 mdps = 2293,7 deg/s). Wartosc w tych granicach jest
//     poprawnym pomiarem, takze przy szybkim ruchu - wczesniejsze progi 8 g / 2000 deg/s
//     odrzucaly probki wlasnie przy gwaltownych ruchach (luki w danych, zaciecia obrazu
//     i blad orientacji po ruchu). Odrzucane sa tylko bledy transmisji i wartosci niemozliwe.
const float LIMIT_ACC_G = 16.5f;
const float LIMIT_ZYRO_DPS = 2300.0f;
// Nasycenie przetwornika (probka przyjeta, ale prawdziwa wartosc mogla byc wieksza):
// zliczane osobno - po szybkim obrocie ponad 2000 deg/s blad odchylenia jest nieunikniony.
const float NASYCENIE_ACC_G = 15.9f;
const float NASYCENIE_ZYRO_DPS = 2280.0f;

// --- [A4] Krok czasowy
const uint32_t OKRES_US = 10000UL;                   // odpytywanie 100 Hz
const float DT_NOM = 0.01f;                          // dt_nom [s]
const float DT_MAX = 0.05f;                          // dt_max [s]

// --- [A5] Wiarygodnosc akcelerometru (wspolna dla obu metod)
const float ACC_MIN_G = 0.8f;                        // a_min [g]
const float ACC_MAX_G = 1.2f;                        // a_max [g]

// --- Parametry filtrow (rozdz. 2.8 - wartosci startowe)
const float ALFA = 0.98f;                            // metoda E
const float BETA = 0.10f;                            // metoda M [rad/s]

// --- Wyswietlanie
const uint32_t OKRES_TABELI_US = 100000UL;           // tabela 10 Hz
const uint32_t OKRES_DIAGNOSTYKI_MS = 5000UL;
const int WIERSZE_MIEDZY_NAGLOWKAMI = 25;
const uint32_t PLOTER_CO_ILE = 2;                    // Serial Plotter 50 Hz

const float RAD_NA_DEG = 57.2957795130823f;
const float DEG_NA_RAD = 0.0174532925199433f;

// ============================================================================
// STAN PROGRAMU
// ============================================================================
enum Tryb { TRYB_TABELA, TRYB_CSV, TRYB_PLOTER };
Tryb tryb = TRYB_TABELA;

// Rdzen obliczeniowy (uniop_orientacja.h). Nawiasy klamrowe zamiast okraglych:
// zapis "FiltrEuler f(ParametryEuler(ALFA))" kompilator uznalby za deklaracje funkcji.
uniop::ParametryWspolne parWsp{DT_NOM, DT_MAX, ACC_MIN_G, ACC_MAX_G, true};
uniop::FiltrEuler filtrE{uniop::ParametryEuler(ALFA)};
uniop::FiltrMadgwick filtrM{uniop::ParametryMadgwick(BETA)};

float biasZyro[3] = {0.0f, 0.0f, 0.0f};   // b_g [rad/s], [I1]
float phi0 = 0.0f, theta0 = 0.0f;         // orientacja poczatkowa [rad], [I2]

uint32_t tPoprzedniejUs = 0;              // t_(k-1): czas ostatniej przyjetej probki
uint32_t nastepnyOdczytUs = 0;            // termin kolejnego odczytu (siatka 10 ms)
uint64_t czasOdStartuUs = 0;              // czas od [I3] (64 bity - bez przepelnien)
uint32_t ostatniaTabelaUs = 0;
uint32_t ostatniaDiagnostykaMs = 0;
uint32_t probkiOkna = 0;                  // probki w oknie diagnostyki (czestotliwosc)
uint32_t pominieteZRzedu = 0;             // kolejne niewyslane wiersze danych
uint32_t ostatniSygnalMs = 0;             // ostatni wiersz "# CSV: ..." (sygnal zycia)
int wierszeTabeli = 0;

struct Liczniki {
    uint32_t probki;             // przyjete probki od ostatniej inicjalizacji
    uint32_t odrzuconeOdczyty;   // [A1]
    uint32_t bledyE, bledyM;     // [E7], [M9] - wynik nieskonczony, stan bez zmian
    uint32_t bezKorekcji;        // [A5] k_a = 0
    uint32_t dtZastapione;       // [A4] dt poza (0, dt_max] -> dt_nom
    uint32_t pominieteOkresy;    // spoznienie petli o caly okres
    uint32_t pominieteWiersze;   // wiersz niewyslany (port nie odbiera danych)
    uint32_t nasycone;           // probki z nasyceniem akcelerometru lub zyroskopu
};
Liczniki lic = {0, 0, 0, 0, 0, 0, 0, 0, 0};
uint32_t zegarI2cHz = I2C_ZEGAR_HZ;       // po pierwszym restarcie czujnika: I2C_ZEGAR_AWARYJNY_HZ
uint32_t bledyZRzedu = 0;                 // kolejne nieudane odczyty [A1]
uint32_t restartyImu = 0;                 // ponowne uruchomienia czujnika od wlaczenia plytki
uint32_t ostatniRestartMs = 0;
uint32_t maksPrzerwaOknaUs = 0;           // najdluzsza przerwa miedzy probkami w oknie 5 s
bool nasyconaOstatnia = false;            // [A1] ostatnia odczytana probka byla nasycona

// Srednie pomiaru do tabeli (okno 0,1 s)
float sumaA[3] = {0, 0, 0}, sumaW[3] = {0, 0, 0};
uint32_t nSumy = 0;

// Pomiar czasu obliczen licznikiem cykli DWT (Cortex-M4, zegar 64 MHz)
#if defined(DWT) && defined(CoreDebug) && defined(DWT_CTRL_CYCCNTENA_Msk) && defined(CoreDebug_DEMCR_TRCENA_Msk)
#define UNIOP_DWT 1
#else
#define UNIOP_DWT 0
#endif
bool dwtAktywny = false;
uint32_t okresMicros = 0;                 // okres przepelnienia micros() [us]; 0 - naturalne 2^32
float zegarMHz = 64.0f;
struct StatCykli { uint32_t ostatni, maks, n; uint64_t suma; };
StatCykli cykleE = {0, 0, 0, 0}, cykleM = {0, 0, 0, 0}, cykleKaty = {0, 0, 0, 0};

// ============================================================================
// DEKLARACJE FUNKCJI (jawne - Arduino IDE nie musi ich generowac)
// ============================================================================
void setup();
void loop();
bool uruchomImu();
void wypiszKonfiguracjeImu();
void wypiszPrzyczyneResetu();
bool odczytajSurowe(float aG[3], float wDps[3]);
void restartImu();
void kalibrujProbke(const float aG[3], const float wDps[3], uniop::Probka &s);
bool kalibrujZyroskop();
bool orientacjaPoczatkowa();
void kalibracjaIInicjalizacja(bool zZyroskopem);
void czekajDo(uint32_t &nastepnyUs);
float katMiedzyKw(const uniop::Kwaternion &a, const uniop::Kwaternion &b);
void obsluzKomendy();
bool portPolaczony();
bool moznaWyslac(size_t n);
void wyslij(const Linia &L);
void wyslijDane(const Linia &L);
void wypchnij();
void sygnalZycia();
void komunikat(const char *tekst);
void wypiszPomoc();
void wypiszLegende();
void naglowekTryb();
void naglowekTabeli();
void wierszTabeli(const uniop::KatyEulera &e, const uniop::Kwaternion &q,
                  const uniop::KatyEulera &m, bool ka);
void naglowekCsv();
void wierszCsv(float dt, const uniop::Probka &s, bool ka,
               const uniop::KatyEulera &e, const uniop::Kwaternion &q);
void wierszPlotera(const uniop::KatyEulera &e, const uniop::KatyEulera &m, float eEM);
void diagnostyka();
void uruchomDwt();
uint32_t zegarUs();
uint32_t cykle();
void dodajCykle(StatCykli &st, uint32_t c);
void zerujCykle(StatCykli &st);
float sredniaUs(const StatCykli &st);

// ============================================================================
// SETUP
// ============================================================================
void setup()
{
    Serial.begin(115200);
    const uint32_t start = millis();
    while (!Serial && (millis() - start) < SERIAL_CZEKAJ_MS) delay(10);

    komunikat("");
    Linia L;
    L.tekst("# UNiOP 2026 - katy Eulera (filtr komplementarny) vs kwaternion (filtr Madgwicka), wersja ")
        .tekst(WERSJA).koniecWiersza();
    wyslij(L);
    wypiszPrzyczyneResetu();

    while (!uruchomImu()) {
        komunikat("BLAD: LSM6DS3 nie odpowiada (I2C 0x6A). Ponawiam za 1 s...");
        delay(1000);
    }
    wypiszKonfiguracjeImu();
    uruchomDwt();

    kalibracjaIInicjalizacja(true);
    wypiszPomoc();
    wypiszLegende();
    naglowekTryb();
}

// ============================================================================
// LOOP - jedna probka co 10 ms
// ============================================================================
void loop()
{
    obsluzKomendy();

    const uint32_t teraz = zegarUs();
    if ((int32_t)(teraz - nastepnyOdczytUs) < 0) return;           // jeszcze nie czas
    const uint32_t spoznienie = teraz - nastepnyOdczytUs;
    if (spoznienie >= OKRES_US) {                                   // bez nadrabiania seria odczytow
        lic.pominieteOkresy += spoznienie / OKRES_US;
        nastepnyOdczytUs = teraz + OKRES_US;
    } else {
        nastepnyOdczytUs += OKRES_US;
    }

    // [A1] odczyt probki: a_raw [g], omega_raw [deg/s], t_k [us]
    const uint32_t tK = zegarUs();
    float aG[3], wDps[3];
    if (!odczytajSurowe(aG, wDps)) {
        lic.odrzuconeOdczyty++;
        if (bledyZRzedu >= BLEDY_DO_RESTARTU) restartImu();
        return;        // t_(k-1) bez zmian: przerwa wejdzie do dt nastepnej probki
    }

    // [A2] + [A3] kalibracja akcelerometru i zyroskopu
    uniop::Probka s;
    kalibrujProbke(aG, wDps, s);

    // [A4] krok czasowy (odejmowanie modulo 2^32 - poprawne po przepelnieniu licznika zegarUs())
    bool dtZastapiony = false;
    const float dt = uniop::wyznaczDt(tK, tPoprzedniejUs, parWsp, &dtZastapiony);

    // [A5] czy kierunek a_m mozna uznac za kierunek pionu - ta sama decyzja dla E i M
    const bool ka = uniop::akcelerometrWiarygodny(s, parWsp);

    // METODA E [E1]-[E7] i METODA M [M1]-[M9]: ta sama probka, ten sam dt, ten sam k_a.
    // Kazda metoda przy wyniku nieskonczonym odrzuca iteracje i zachowuje swoj stan.
    const uint32_t c0 = cykle();
    const bool okE = filtrE.krok(s, dt, ka);
    const uint32_t c1 = cykle();
    const bool okM = filtrM.krok(s, dt, ka);
    const uint32_t c2 = cykle();

    // Po krokach E i M: t_(k-1) <- t_k
    const uint32_t przerwaUs = (uint32_t)(tK - tPoprzedniejUs);
    if (przerwaUs > maksPrzerwaOknaUs) maksPrzerwaOknaUs = przerwaUs;
    czasOdStartuUs += przerwaUs;
    tPoprzedniejUs = tK;
    lic.probki++;
    if (nasyconaOstatnia) lic.nasycone++;
    probkiOkna++;
    if (dtZastapiony) lic.dtZastapione++;
    if (!ka) lic.bezKorekcji++;
    if (!okE) lic.bledyE++;
    if (!okM) lic.bledyM++;
    if (dwtAktywny) {
        dodajCykle(cykleE, c1 - c0);
        dodajCykle(cykleM, c2 - c1);
    }

    // [E8] wynik metody E; [M10] katy z q - tylko do prezentacji (koszt mierzony osobno)
    const uniop::KatyEulera e = filtrE.katy();
    const uniop::Kwaternion q = filtrM.kwaternion();
    const uint32_t c3 = cykle();
    const uniop::KatyEulera m = uniop::kwDoEuler(q);
    const uint32_t c4 = cykle();
    if (dwtAktywny) dodajCykle(cykleKaty, c4 - c3);

    // Wyniki
    if (tryb == TRYB_CSV) {
        wierszCsv(dt, s, ka, e, q);
        if ((millis() - ostatniSygnalMs) >= OKRES_DIAGNOSTYKI_MS) {
            ostatniSygnalMs = millis();
            sygnalZycia();
        }
    } else if (tryb == TRYB_PLOTER) {
        if ((lic.probki % PLOTER_CO_ILE) == 0U) {
            wierszPlotera(e, m, katMiedzyKw(filtrE.kwaternion(), q) * RAD_NA_DEG);
        }
    } else {
        sumaA[0] += s.ax; sumaA[1] += s.ay; sumaA[2] += s.az;
        sumaW[0] += s.wx; sumaW[1] += s.wy; sumaW[2] += s.wz;
        nSumy++;
        if ((uint32_t)(tK - ostatniaTabelaUs) >= OKRES_TABELI_US) {
            ostatniaTabelaUs = tK;
            wierszTabeli(e, q, m, ka);
        }
        if ((millis() - ostatniaDiagnostykaMs) >= OKRES_DIAGNOSTYKI_MS) {
            diagnostyka();
            ostatniaDiagnostykaMs = millis();
        }
    }
}

// ============================================================================
// CZUJNIK: URUCHOMIENIE I ODCZYT
// ============================================================================
bool uruchomImu()
{
    // Jawnie te same wartosci co domyslne w bibliotece (z nimi wyznaczono kalibracje):
    imu.settings.accelEnabled = 1;
    imu.settings.accelRange = 16;          // +-16 g
    imu.settings.accelSampleRate = 416;    // ODR akcelerometru [Hz]
    imu.settings.accelBandWidth = 100;     // filtr antyaliasingowy [Hz]
    imu.settings.gyroEnabled = 1;
    imu.settings.gyroRange = 2000;         // +-2000 deg/s
    imu.settings.gyroSampleRate = 416;     // ODR zyroskopu [Hz]

    if (imu.begin() != 0) return false;
    IMU_WIRE.setClock(zegarI2cHz);

    // Rejestr CTRL3_C (0x12): BDU = 1 (bajty L i H jednej osi zawsze z tej samej probki),
    // IF_INC = 1 (odczyt dwoch bajtow jednym transferem). Biblioteka tego nie ustawia.
    uint8_t ctrl3 = 0;
    if (imu.readRegister(&ctrl3, 0x12) != 0) return false;
    ctrl3 |= 0x44;
    if (imu.writeRegister(0x12, ctrl3) != 0) return false;
    uint8_t spr = 0;
    if (imu.readRegister(&spr, 0x12) != 0 || (spr & 0x44) != 0x44) return false;
    delay(100);                            // ustalenie filtrow czujnika
    return true;
}

// Odczyt ustawien z rejestrow CTRL1_XL, CTRL2_G, CTRL3_C (potwierdzenie konfiguracji).
void wypiszKonfiguracjeImu()
{
    static const uint16_t odr[] = {0, 13, 26, 52, 104, 208, 416, 833, 1660, 3330, 6660};
    static const uint8_t zakresAcc[] = {2, 16, 4, 8};
    static const uint16_t zakresZyro[] = {245, 500, 1000, 2000};
    uint8_t r1 = 0, r2 = 0, r3 = 0;
    imu.readRegister(&r1, 0x10);
    imu.readRegister(&r2, 0x11);
    imu.readRegister(&r3, 0x12);
    const uint8_t oA = (uint8_t)(r1 >> 4), oG = (uint8_t)(r2 >> 4);
    Linia L;
    L.tekst("# LSM6DS3: akcelerometr ODR ").calkowita(oA <= 10 ? odr[oA] : 0)
        .tekst(" Hz, +-").calkowita(zakresAcc[(r1 >> 2) & 0x03])
        .tekst(" g | zyroskop ODR ").calkowita(oG <= 10 ? odr[oG] : 0)
        .tekst(" Hz, +-").calkowita((r2 & 0x02) ? 125U : zakresZyro[(r2 >> 2) & 0x03])
        .tekst(" deg/s | BDU=").calkowita((r3 & 0x40) ? 1U : 0U)
        .tekst(" | odpytywanie 100 Hz | I2C ").calkowita(zegarI2cHz / 1000U).tekst(" kHz").koniecWiersza();
    wyslij(L);
    L.wyczysc();
    L.tekst("# Parametry: alfa = ").liczba(ALFA, 3).tekst(", beta = ").liczba(BETA, 3)
        .tekst(" rad/s, k_a: ").liczba(ACC_MIN_G, 1).tekst("-").liczba(ACC_MAX_G, 1)
        .tekst(" g, dt_nom = ").liczba(DT_NOM, 3).tekst(" s, dt_max = ").liczba(DT_MAX, 3)
        .tekst(" s").koniecWiersza();
    wyslij(L);
}

// Przyczyna ostatniego uruchomienia (rejestr RESETREAS ukladu nRF52840). Jesli plytka
// uruchomi sie ponownie w trakcie pracy (np. szarpniecie kabla USB przy szybkim ruchu),
// komunikat pokazuje, czy byl to zanik zasilania - wtedy przyczyna jest kabel/zlacze,
// a nie program. Program Processing wyswietla ten komunikat na ekranie.
// Odczyt nastepuje raz (w setup()); komunikat jest powtarzany w naglowku CSV, bo po
// ponownym uruchomieniu program na komputerze otwiera port dopiero po chwili.
uint32_t rejestrResetu = 0;
const char *opisResetu = nullptr;         // nullptr - rdzen nie udostepnia rejestru

void wypiszPrzyczyneResetu()
{
    static bool odczytano = false;
    if (!odczytano) {
        odczytano = true;
#if defined(ARDUINO_ARCH_MBED) && defined(NRF_POWER)
        rejestrResetu = NRF_POWER->RESETREAS;
        NRF_POWER->RESETREAS = 0xFFFFFFFFUL;  // zapis jedynek kasuje bity
        opisResetu = "";
#elif defined(ARDUINO_NRF52_ADAFRUIT)
        rejestrResetu = readResetReason();    // rdzen Adafruit/Seeed odczytuje i kasuje rejestr przy starcie
        opisResetu = "";
#endif
        if (opisResetu != nullptr) {
            const uint32_t r = rejestrResetu;
            if (r == 0) opisResetu = "wlaczenie zasilania lub chwilowy zanik zasilania (kabel USB?)";
            else if (r & 0x1UL) opisResetu = "przycisk RESET";
            else if (r & 0x2UL) opisResetu = "watchdog";
            else if (r & 0x4UL) opisResetu = "reset programowy (np. po wgraniu programu)";
            else if (r & 0x8UL) opisResetu = "blad procesora (LOCKUP)";
            else if (r & 0x100000UL) opisResetu = "podlaczenie USB (VBUS)";
            else opisResetu = "wybudzenie ze stanu uspienia";
        }
    }
    if (opisResetu == nullptr) return;
    Linia L;
    L.tekst("# Przyczyna uruchomienia: ").tekst(opisResetu).tekst(" [RESETREAS=0x");
    for (int i = 7; i >= 0; i--) L.znak("0123456789ABCDEF"[(rejestrResetu >> (4 * i)) & 0xFUL]);
    L.tekst("]").koniecWiersza();
    wyslij(L);
}

// [A1] Odczyt 6 osi przez biblioteke: akcelerometr [g], zyroskop [deg/s].
// Probka jest odrzucana, gdy w trakcie odczytu wzrosly liczniki bledow biblioteki,
// wartosc nie jest skonczona albo przekracza wiarygodny zakres.
bool odczytajSurowe(float aG[3], float wDps[3])
{
    bledyZRzedu++;                         // zerowane nizej, gdy probka jest poprawna
    (void)zegarUs();                       // zegar sledzi przepelnienia takze w petlach kalibracji
    const uint32_t bledyPrzed = (uint32_t)imu.nonSuccessCounter + (uint32_t)imu.allOnesCounter;
    aG[0] = imu.readFloatAccelX();
    aG[1] = imu.readFloatAccelY();
    aG[2] = imu.readFloatAccelZ();
    wDps[0] = imu.readFloatGyroX();
    wDps[1] = imu.readFloatGyroY();
    wDps[2] = imu.readFloatGyroZ();
    const uint32_t bledyPo = (uint32_t)imu.nonSuccessCounter + (uint32_t)imu.allOnesCounter;
    if (bledyPo != bledyPrzed) return false;
    bool nasycona = false;
    for (int i = 0; i < 3; i++) {
        if (!uniop::skonczona(aG[i]) || !uniop::skonczona(wDps[i])) return false;
        if (fabsf(aG[i]) > LIMIT_ACC_G || fabsf(wDps[i]) > LIMIT_ZYRO_DPS) return false;
        if (fabsf(aG[i]) >= NASYCENIE_ACC_G || fabsf(wDps[i]) >= NASYCENIE_ZYRO_DPS) nasycona = true;
    }
    nasyconaOstatnia = nasycona;
    bledyZRzedu = 0;
    return true;
}

// Ponowne uruchomienie czujnika po serii blednych odczytow (opis przy BLEDY_DO_RESTARTU).
// Stan filtrow i bias zyroskopu zostaja; obrot wykonany w czasie przerwy (ok. 0,2 s)
// nie jest zmierzony - pierwsza probka po przerwie dostaje dt_nom [A4].
void restartImu()
{
    if (restartyImu > 0 && (millis() - ostatniRestartMs) < RESTART_ODSTEP_MS) return;
    ostatniRestartMs = millis();
    restartyImu++;
    Linia L;
    L.tekst("# BLAD: czujnik IMU nie odpowiada (").calkowita(bledyZRzedu)
        .tekst(" blednych odczytow z rzedu) - ponowne uruchomienie czujnika nr ").calkowita(restartyImu)
        .koniecWiersza();
    wyslij(L);
    IMU_WIRE.end();
#if defined(PIN_LSM6DS3TR_C_POWER)
    digitalWrite(PIN_LSM6DS3TR_C_POWER, LOW);   // odlaczenie zasilania czujnika (pin zasilania IMU)
    delay(50);
#endif
    zegarI2cHz = I2C_ZEGAR_AWARYJNY_HZ;
    if (uruchomImu()) {
        bledyZRzedu = 0;
        komunikat("czujnik IMU dziala ponownie (I2C 100 kHz) - pomiar trwa dalej; obrot z ok. 0,2 s przerwy nie zostal zmierzony");
    } else {
        komunikat("czujnik IMU nadal nie odpowiada - kolejna proba za 0,5 s (jesli to nie pomoze: przycisk RESET)");
    }
    nastepnyOdczytUs = zegarUs() + OKRES_US;
}

// [A2] a_m = (a_raw - o) * k * g0  [m/s^2]
// [A3] omega = omega_raw * pi/180 - b_g  [rad/s]
void kalibrujProbke(const float aG[3], const float wDps[3], uniop::Probka &s)
{
    s.ax = (aG[0] - ACC_OFFSET[0]) * ACC_SKALA[0] * uniop::G0;
    s.ay = (aG[1] - ACC_OFFSET[1]) * ACC_SKALA[1] * uniop::G0;
    s.az = (aG[2] - ACC_OFFSET[2]) * ACC_SKALA[2] * uniop::G0;
    s.wx = wDps[0] * DEG_NA_RAD - biasZyro[0];
    s.wy = wDps[1] * DEG_NA_RAD - biasZyro[1];
    s.wz = wDps[2] * DEG_NA_RAD - biasZyro[2];
}

// ============================================================================
// INICJALIZACJA
// ============================================================================
// [I1] Bias zyroskopu: srednia z N_b = 1000 probek w spoczynku. Wynik jest przyjmowany,
// gdy >= 98 % odczytow jest poprawnych, odchylenie standardowe kazdej osi <= 1 deg/s
// i |srednia| <= 5 deg/s; w przeciwnym razie pomiar jest powtarzany (do 5 prob).
bool kalibrujZyroskop()
{
    komunikat("[I1] KALIBRACJA ZYROSKOPU: poloz plytke nieruchomo i nie dotykaj jej. Start za 2 s...");
    delay(2000);
    for (int proba = 1; proba <= ZYRO_MAX_PROB; proba++) {
        komunikat("[I1] pomiar biasu (1000 probek, ok. 6 s)...");
        double suma[3] = {0, 0, 0}, sumaKw[3] = {0, 0, 0};
        int n = 0;
        for (int i = 0; i < ZYRO_PROBKI; i++) {
            float a[3], w[3];
            if (odczytajSurowe(a, w)) {
                for (int j = 0; j < 3; j++) {
                    suma[j] += (double)w[j];
                    sumaKw[j] += (double)w[j] * (double)w[j];
                }
                n++;
            }
            delay(ZYRO_ODSTEP_MS);
        }
        if (n < ZYRO_MIN_POPRAWNYCH) {
            komunikat("[I1] odrzucono: za duzo blednych odczytow czujnika");
            if (bledyZRzedu >= BLEDY_DO_RESTARTU) restartImu();
            continue;
        }
        float sr[3], sd[3];
        bool ok = true;
        for (int j = 0; j < 3; j++) {
            const double m = suma[j] / n;
            double var = sumaKw[j] / n - m * m;
            if (var < 0.0) var = 0.0;
            sr[j] = (float)m;
            sd[j] = (float)sqrt(var);
            if (sd[j] > ZYRO_MAX_STD_DPS || fabsf(sr[j]) > ZYRO_MAX_SREDNIA_DPS) ok = false;
        }
        Linia L;
        L.tekst("# [I1] proba ").calkowita((uint32_t)proba).tekst("/").calkowita((uint32_t)ZYRO_MAX_PROB)
            .tekst(": srednia [deg/s] = ").liczba(sr[0], 4).tekst(" / ").liczba(sr[1], 4)
            .tekst(" / ").liczba(sr[2], 4).tekst(" | odch. std [deg/s] = ").liczba(sd[0], 4)
            .tekst(" / ").liczba(sd[1], 4).tekst(" / ").liczba(sd[2], 4).koniecWiersza();
        wyslij(L);
        if (ok) {
            for (int j = 0; j < 3; j++) biasZyro[j] = sr[j] * DEG_NA_RAD;
            L.wyczysc();
            L.tekst("# [I1] bias przyjety b_g [rad/s] = ").liczba(biasZyro[0], 6).tekst(" / ")
                .liczba(biasZyro[1], 6).tekst(" / ").liczba(biasZyro[2], 6).koniecWiersza();
            wyslij(L);
            return true;
        }
        komunikat("[I1] odrzucono: plytka sie poruszala - nie dotykaj jej");
        delay(1500);
    }
    return false;
}

// [I2] Orientacja poczatkowa: srednia ze 100 probek (ok. 1 s) przygotowanych krokami
// [A1]-[A3]. Do sredniej wchodza probki z 0,8 <= |a_m|/g0 <= 1,2 i |omega| <= 2 deg/s;
// wymagane >= 95 takich probek i odchylenie std kazdej skladowej <= 0,02 g.
// phi0, theta0 z kierunku sredniego wektora; psi0 = 0.
// [I3] Wspolny stan poczatkowy: E <- (phi0, theta0, 0), M <- q(phi0, theta0, 0).
bool orientacjaPoczatkowa()
{
    double suma[3] = {0, 0, 0}, sumaKw[3] = {0, 0, 0};
    int n = 0;
    uint32_t nast = zegarUs() + OKRES_US;
    for (int i = 0; i < INIT_PROBKI; i++) {
        czekajDo(nast);
        float aG[3], wDps[3];
        if (!odczytajSurowe(aG, wDps)) continue;
        uniop::Probka s;
        kalibrujProbke(aG, wDps, s);
        const float nG = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az) / uniop::G0;
        const float wNormaDps = sqrtf(s.wx * s.wx + s.wy * s.wy + s.wz * s.wz) * RAD_NA_DEG;
        if (nG < ACC_MIN_G || nG > ACC_MAX_G || wNormaDps > INIT_MAX_OMEGA_DPS) continue;
        const double a[3] = {(double)(s.ax / uniop::G0), (double)(s.ay / uniop::G0),
                             (double)(s.az / uniop::G0)};
        for (int j = 0; j < 3; j++) {
            suma[j] += a[j];
            sumaKw[j] += a[j] * a[j];
        }
        n++;
    }
    if (n < INIT_MIN_PROBEK) {
        if (bledyZRzedu >= BLEDY_DO_RESTARTU) {
            komunikat("[I2] odrzucono: bledne odczyty czujnika");
            restartImu();
        } else {
            komunikat("[I2] odrzucono: za malo probek w spoczynku - nie ruszaj plytki");
        }
        return false;
    }
    float sr[3];
    for (int j = 0; j < 3; j++) {
        const double m = suma[j] / n;
        double var = sumaKw[j] / n - m * m;
        if (var < 0.0) var = 0.0;
        if (sqrt(var) > (double)INIT_MAX_STD_G) {
            komunikat("[I2] odrzucono: plytka nie byla nieruchoma");
            return false;
        }
        sr[j] = (float)m;
    }
    float phiA, thetaA;
    uniop::katyZAkcelerometru(sr[0], sr[1], sr[2], phiA, thetaA);
    phi0 = phiA;
    theta0 = thetaA;

    // [I3] wspolny punkt startowy obu metod
    filtrE.inicjalizuj(phi0, theta0, 0.0f);
    filtrM.inicjalizuj(uniop::eulerDoKw(phi0, theta0, 0.0f));

    const uniop::Kwaternion q = filtrM.kwaternion();
    Linia L;
    L.tekst("# [I2] orientacja poczatkowa: phi0 = ").liczba(phi0 * RAD_NA_DEG, 3)
        .tekst(" deg, theta0 = ").liczba(theta0 * RAD_NA_DEG, 3)
        .tekst(" deg, psi0 = 0 (odchylenie liczone wzgledem tej pozycji)").koniecWiersza();
    wyslij(L);
    L.wyczysc();
    L.tekst("# [I3] stan poczatkowy: E = (phi0, theta0, 0), M: q0 = [").liczba(q.q0, 6).tekst(", ")
        .liczba(q.q1, 6).tekst(", ").liczba(q.q2, 6).tekst(", ").liczba(q.q3, 6).tekst("]")
        .koniecWiersza();
    wyslij(L);
    return true;
}

void kalibracjaIInicjalizacja(bool zZyroskopem)
{
    if (zZyroskopem) {
        while (!kalibrujZyroskop()) {
            komunikat("BLAD kalibracji zyroskopu - ponawiam za 2 s.");
            delay(2000);
        }
    }
    komunikat("[I2] Orientacja poczatkowa - nie ruszaj plytki (1 s)...");
    while (!orientacjaPoczatkowa()) delay(1000);

    // Liczniki, srednie i zegar od nowa (pierwszy dt ok. 10 ms)
    lic = Liczniki{0, 0, 0, 0, 0, 0, 0, 0, 0};
    maksPrzerwaOknaUs = 0;
    zerujCykle(cykleE);
    zerujCykle(cykleM);
    zerujCykle(cykleKaty);
    for (int j = 0; j < 3; j++) { sumaA[j] = 0.0f; sumaW[j] = 0.0f; }
    nSumy = 0;
    probkiOkna = 0;
    czasOdStartuUs = 0;
    const uint32_t teraz = zegarUs();
    tPoprzedniejUs = teraz;
    nastepnyOdczytUs = teraz + OKRES_US;
    ostatniaTabelaUs = teraz;
    ostatniaDiagnostykaMs = millis();
    komunikat("GOTOWE - obie metody pracuja (100 Hz).");
}

void czekajDo(uint32_t &nastepnyUs)
{
    while ((int32_t)(zegarUs() - nastepnyUs) < 0) delayMicroseconds(50);
    nastepnyUs += OKRES_US;
}

// [P2] Kat obrotu miedzy orientacjami a i b [rad]: q_D = a* (x) b,
// e = 2 atan2(|wektor q_D|, |q_D0|)  (q i -q to ta sama orientacja). Tylko do wyswietlania.
float katMiedzyKw(const uniop::Kwaternion &a, const uniop::Kwaternion &b)
{
    const float d0 = a.q0 * b.q0 + a.q1 * b.q1 + a.q2 * b.q2 + a.q3 * b.q3;
    const float d1 = a.q0 * b.q1 - a.q1 * b.q0 - a.q2 * b.q3 + a.q3 * b.q2;
    const float d2 = a.q0 * b.q2 + a.q1 * b.q3 - a.q2 * b.q0 - a.q3 * b.q1;
    const float d3 = a.q0 * b.q3 - a.q1 * b.q2 + a.q2 * b.q1 - a.q3 * b.q0;
    return 2.0f * atan2f(sqrtf(d1 * d1 + d2 * d2 + d3 * d3), fabsf(d0));
}

// ============================================================================
// KOMENDY Z SERIAL MONITORA (lub z programu Processing)
// ============================================================================
void obsluzKomendy()
{
    while (Serial.available() > 0) {
        const char c = (char)Serial.read();
        switch (c) {
            case 't': case 'T':
                tryb = TRYB_TABELA;
                naglowekTryb();
                break;
            case 'c': case 'C':
                tryb = TRYB_CSV;      // ponowne 'c' w trybie CSV - ponownie naglowek
                naglowekTryb();
                break;
            case 'p': case 'P':
                tryb = TRYB_PLOTER;
                break;
            case 'z': case 'Z':
                kalibracjaIInicjalizacja(false);
                naglowekTryb();
                break;
            case 'k': case 'K':
                kalibracjaIInicjalizacja(true);
                naglowekTryb();
                break;
            case 'h': case 'H': case '?':
                if (tryb == TRYB_PLOTER) tryb = TRYB_TABELA;
                wypiszPomoc();
                wypiszLegende();
                naglowekTryb();
                break;
            default:
                break;     // Enter, spacje i inne znaki sa pomijane
        }
    }
}

// ============================================================================
// WYJSCIE - wspolne
// ============================================================================
// Czy ktos odbiera dane z portu (otwarty Serial Monitor / Processing).
bool portPolaczony()
{
#if defined(ARDUINO_ARCH_MBED) && defined(SERIAL_CDC)
    return Serial.dtr();           // operator bool() w rdzeniu mbed wywoluje delay(1)
#else
    return (bool)Serial;
#endif
}

// Czy wiersz o dlugosci n zmiesci sie w buforze nadawczym bez czekania. Dzieki temu
// petla pomiarowa nie zatrzymuje sie, gdy program na komputerze nie odbiera danych.
bool moznaWyslac(size_t n)
{
    if (!portPolaczony()) return false;
#if defined(ARDUINO_ARCH_MBED)
    (void)n;
    return true;                   // w rdzeniu mbed availableForWrite() zawsze zwraca 0
#else
    // Bufor nadawczy USB moze byc mniejszy niz wiersz CSV (zalezy od wersji pakietu plytek,
    // np. 64 B). Wymagamy wiec tylko, by bufor byl wolny (komputer odbiera dane) - reszte
    // wiersza Serial.write() dosle w ciagu ok. 1-2 ms.
    const int wolne = Serial.availableForWrite();
    const int prog = (int)(n < 64 ? n : 64);
    return wolne >= prog;
#endif
}

// Komunikaty, naglowki i wiersze tabeli (najwyzej 10 Hz): wysylane zawsze, gdy port jest
// otwarty; jesli bufor nadawczy jest pelny, Serial.write() chwile czeka na komputer.
void wyslij(const Linia &L)
{
    if (L.dlugosc() == 0 || !portPolaczony()) return;
    Serial.write(L.bajty(), L.dlugosc());
    wypchnij();
}

// Wiersze danych z petli 100 Hz (CSV, Serial Plotter): wysylane tylko wtedy, gdy zmieszcza
// sie w buforze bez czekania - petla pomiarowa nigdy nie czeka na komputer. Wiersz
// niewyslany jest liczony (lic.pominieteWiersze); w CSV luke widac po kolumnie k.
// Zabezpieczenie: po 20 kolejnych niewyslanych wierszach (0,2 s) wiersz jest wysylany mimo to,
// wiec wysylanie nie moze sie zatrzymac na stale.
void wyslijDane(const Linia &L)
{
    if (L.dlugosc() == 0 || !portPolaczony()) return;
    if (!moznaWyslac(L.dlugosc()) && pominieteZRzedu < 20) {
        lic.pominieteWiersze++;
        pominieteZRzedu++;
        return;
    }
    pominieteZRzedu = 0;
    Serial.write(L.bajty(), L.dlugosc());
    wypchnij();
}

// Rdzen "Seeed nRF52 Boards" (TinyUSB) wysyla dane z bufora dopiero, gdy uzbiera sie paczka
// 64 B; koncowka wiersza moglaby w nim zostac. flush() tylko zleca wyslanie (nie czeka).
// W rdzeniu mbed flush() czeka na zwolnienie portu, wiec nie jest tam wywolywane.
void wypchnij()
{
#if !defined(ARDUINO_ARCH_MBED)
    Serial.flush();
#endif
}

// Co 5 s w trybie CSV: komentarz z licznikami (program Processing widzi, ze plytka pracuje;
// przy imporcie CSV wiersze '#' sa pomijane).
void sygnalZycia()
{
    Linia L;
    L.tekst("# CSV: t = ").sekundyZUs(czasOdStartuUs, 1).tekst(" s, probki ").calkowita(lic.probki)
        .tekst(", niewyslane ").calkowita(lic.pominieteWiersze)
        .tekst(", odrzucone odczyty ").calkowita(lic.odrzuconeOdczyty)
        .tekst(", nasycone ").calkowita(lic.nasycone)
        .tekst(", maks. przerwa ").liczba((float)maksPrzerwaOknaUs * 1.0e-3f, 1).tekst(" ms")
        .tekst(", restarty IMU ").calkowita(restartyImu)
        .koniecWiersza();
    wyslij(L);
    maksPrzerwaOknaUs = 0;
}

// Komunikat zaczynajacy sie od "# " - przy imporcie CSV jest pomijany jako komentarz.
void komunikat(const char *tekst)
{
    Linia L;
    L.tekst("# ").tekst(tekst).koniecWiersza();
    wyslij(L);
}

void wypiszPomoc()
{
    komunikat("KOMENDY: t - tabela | c - CSV (kazda probka) | p - Serial Plotter | h - pomoc");
    komunikat("         z - zerowanie orientacji (plytka nieruchoma, 1 s) | k - kalibracja zyroskopu (8 s)");
}

void wypiszLegende()
{
    Linia L;
    L.tekst("# LEGENDA TABELI (alfa = ").liczba(ALFA, 3).tekst(", beta = ").liczba(BETA, 3)
        .tekst(" rad/s)").koniecWiersza();
    wyslij(L);
    komunikat("  a_m   - przyspieszenie po kalibracji 6-pozycyjnej [A2], srednia z 0,1 s [m/s^2]");
    komunikat("  |a|/g - dlugosc wektora a_m w jednostkach g0 = 9,80665 m/s^2");
    komunikat("  k_a   - tak: korekcja z akcelerometru w obu metodach; NIE: pominieta (|a| poza 0,8-1,2 g) [A5]");
    komunikat("  omega - predkosc katowa po odjeciu biasu [A3], srednia z 0,1 s [deg/s] (filtry licza w rad/s)");
    komunikat("  E     - METODA E: katy Eulera Z-Y-X z filtru komplementarnego [deg] [E8]");
    komunikat("  q     - METODA M: kwaternion jednostkowy z filtru Madgwicka 6DOF, q0 - czesc skalarna [M9]");
    komunikat("  M     - katy Z-Y-X przeliczone z q - tylko do prezentacji, poza petla filtru [M10]");
    komunikat("  E-M   - kat obrotu miedzy orientacjami z obu metod [deg] [P2]");
    komunikat("  phi - przechylenie (wokol X), theta - pochylenie (wokol Y), psi - odchylenie (wokol Z, wzgl. startu)");
}

void naglowekTryb()
{
    if (tryb == TRYB_TABELA) naglowekTabeli();
    else if (tryb == TRYB_CSV) naglowekCsv();
}

// ============================================================================
// WYJSCIE - TABELA (10 Hz)
// ============================================================================
// Szerokosci kolumn (stale - dzieki nim kolumny naglowka i wierszy sa wyrownane)
const int SZ_T = 8, SZ_A = 7, SZ_NA = 7, SZ_KA = 5, SZ_W = 9, SZ_KAT = 8, SZ_Q = 8, SZ_E = 7;

void naglowekTabeli()
{
    Linia L;
    L.koniecWiersza();
    wyslij(L);

    L.wyczysc();
    L.tekstPoleP("czas", SZ_T).tekst(" |")
        .tekstPole(" AKCELEROMETR a_m [m/s^2]", 3 * SZ_A + SZ_NA + SZ_KA).tekst(" |")
        .tekstPole(" ZYROSKOP omega [deg/s]", 3 * SZ_W).tekst(" |")
        .tekstPole(" METODA E: katy [deg]", 3 * SZ_KAT).tekst(" |")
        .tekstPole(" METODA M: kwaternion q", 4 * SZ_Q).tekst(" |")
        .tekstPole(" M: katy z q [deg]", 3 * SZ_KAT).tekst(" |")
        .tekstPoleP("E-M", SZ_E).koniecWiersza();
    wyslij(L);

    L.wyczysc();
    L.tekstPoleP("t [s]", SZ_T).tekst(" |")
        .tekstPoleP("ax", SZ_A).tekstPoleP("ay", SZ_A).tekstPoleP("az", SZ_A)
        .tekstPoleP("|a|/g", SZ_NA).tekstPoleP("k_a", SZ_KA).tekst(" |")
        .tekstPoleP("wx", SZ_W).tekstPoleP("wy", SZ_W).tekstPoleP("wz", SZ_W).tekst(" |")
        .tekstPoleP("phi", SZ_KAT).tekstPoleP("theta", SZ_KAT).tekstPoleP("psi", SZ_KAT).tekst(" |")
        .tekstPoleP("q0", SZ_Q).tekstPoleP("q1", SZ_Q).tekstPoleP("q2", SZ_Q).tekstPoleP("q3", SZ_Q)
        .tekst(" |")
        .tekstPoleP("phi", SZ_KAT).tekstPoleP("theta", SZ_KAT).tekstPoleP("psi", SZ_KAT).tekst(" |")
        .tekstPoleP("[deg]", SZ_E).koniecWiersza();
    wyslij(L);

    L.wyczysc();
    L.powtorz('-', SZ_T + 1).znak('+')
        .powtorz('-', 3 * SZ_A + SZ_NA + SZ_KA + 1).znak('+')
        .powtorz('-', 3 * SZ_W + 1).znak('+')
        .powtorz('-', 3 * SZ_KAT + 1).znak('+')
        .powtorz('-', 4 * SZ_Q + 1).znak('+')
        .powtorz('-', 3 * SZ_KAT + 1).znak('+')
        .powtorz('-', SZ_E).koniecWiersza();
    wyslij(L);
    wierszeTabeli = 0;
}

void wierszTabeli(const uniop::KatyEulera &e, const uniop::Kwaternion &q,
                  const uniop::KatyEulera &m, bool ka)
{
    if (nSumy == 0) return;
    if (!portPolaczony()) {        // nikt nie czyta - tylko wyzeruj srednie
        for (int j = 0; j < 3; j++) { sumaA[j] = 0.0f; sumaW[j] = 0.0f; }
        nSumy = 0;
        return;
    }
    if (wierszeTabeli >= WIERSZE_MIEDZY_NAGLOWKAMI) naglowekTabeli();

    const float k = 1.0f / (float)nSumy;
    const float ax = sumaA[0] * k, ay = sumaA[1] * k, az = sumaA[2] * k;
    const float nG = sqrtf(ax * ax + ay * ay + az * az) / uniop::G0;
    const float eEM = katMiedzyKw(filtrE.kwaternion(), q) * RAD_NA_DEG;

    Linia t;                       // czas wyrownany do prawej w polu SZ_T
    t.sekundyZUs(czasOdStartuUs, 1);
    Linia L;
    L.tekstPoleP(t.c_str(), SZ_T).tekst(" |")
        .liczbaPole(ax, SZ_A, 2).liczbaPole(ay, SZ_A, 2).liczbaPole(az, SZ_A, 2)
        .liczbaPole(nG, SZ_NA, 3).tekstPoleP(ka ? "tak" : "NIE", SZ_KA).tekst(" |")
        .liczbaPole(sumaW[0] * k * RAD_NA_DEG, SZ_W, 2)
        .liczbaPole(sumaW[1] * k * RAD_NA_DEG, SZ_W, 2)
        .liczbaPole(sumaW[2] * k * RAD_NA_DEG, SZ_W, 2).tekst(" |")
        .liczbaPole(e.phi * RAD_NA_DEG, SZ_KAT, 2)
        .liczbaPole(e.theta * RAD_NA_DEG, SZ_KAT, 2)
        .liczbaPole(e.psi * RAD_NA_DEG, SZ_KAT, 2).tekst(" |")
        .liczbaPole(q.q0, SZ_Q, 4).liczbaPole(q.q1, SZ_Q, 4)
        .liczbaPole(q.q2, SZ_Q, 4).liczbaPole(q.q3, SZ_Q, 4).tekst(" |")
        .liczbaPole(m.phi * RAD_NA_DEG, SZ_KAT, 2)
        .liczbaPole(m.theta * RAD_NA_DEG, SZ_KAT, 2)
        .liczbaPole(m.psi * RAD_NA_DEG, SZ_KAT, 2).tekst(" |")
        .liczbaPole(eEM, SZ_E, 2).koniecWiersza();
    wyslij(L);
    wierszeTabeli++;

    for (int j = 0; j < 3; j++) { sumaA[j] = 0.0f; sumaW[j] = 0.0f; }
    nSumy = 0;
}

// Diagnostyka co 5 s (tylko w trybie tabeli): liczniki i czas iteracji z ostatniego okna.
void diagnostyka()
{
    if (!portPolaczony()) return;
    const uint32_t okno = millis() - ostatniaDiagnostykaMs;
    Linia L;
    L.tekst("# t = ").sekundyZUs(czasOdStartuUs, 1).tekst(" s | probki ").calkowita(lic.probki)
        .tekst(" (").liczba(okno > 0 ? 1000.0f * (float)probkiOkna / (float)okno : 0.0f, 1)
        .tekst(" Hz) | odrzucone odczyty ").calkowita(lic.odrzuconeOdczyty)
        .tekst(" | k_a=0: ").calkowita(lic.bezKorekcji)
        .tekst(" | dt zastapione ").calkowita(lic.dtZastapione)
        .tekst(" | pominiete okresy ").calkowita(lic.pominieteOkresy)
        .tekst(" | bledy E/M ").calkowita(lic.bledyE).tekst("/").calkowita(lic.bledyM)
        .tekst(" | niewyslane wiersze ").calkowita(lic.pominieteWiersze)
        .tekst(" | nasycone ").calkowita(lic.nasycone)
        .tekst(" | maks. przerwa ").liczba((float)maksPrzerwaOknaUs * 1.0e-3f, 1).tekst(" ms")
        .tekst(" | restarty IMU ").calkowita(restartyImu)
        .koniecWiersza();
    wyslij(L);
    maksPrzerwaOknaUs = 0;
    if (dwtAktywny && cykleE.n > 0) {
        L.wyczysc();
        L.tekst("#   czas iteracji sred/maks [us]: E [E1-E7] ").liczba(sredniaUs(cykleE), 2).tekst("/")
            .liczba((float)cykleE.maks / zegarMHz, 2)
            .tekst(" | M [M1-M9] ").liczba(sredniaUs(cykleM), 2).tekst("/")
            .liczba((float)cykleM.maks / zegarMHz, 2)
            .tekst(" | q->katy [M10] ").liczba(sredniaUs(cykleKaty), 2).tekst("/")
            .liczba((float)cykleKaty.maks / zegarMHz, 2).koniecWiersza();
        wyslij(L);
    }
    zerujCykle(cykleE);
    zerujCykle(cykleM);
    zerujCykle(cykleKaty);
    probkiOkna = 0;
}

// ============================================================================
// WYJSCIE - CSV (kazda probka) - format zgodny z danymi syntetycznymi z Pythona:
// pierwsze 8 kolumn (t_s, dt_s, omega, a) i wiersz z phi0/theta0 jak w wyniki/dane/S*.csv
// ============================================================================
void naglowekCsv()
{
    Linia L;
    L.tekst("# UNiOP 2026 - zapis z plytki XIAO nRF52840 Sense (UNiOP_Orientacja ").tekst(WERSJA)
        .tekst(")").koniecWiersza();
    wyslij(L);
    wypiszPrzyczyneResetu();
    L.wyczysc();
    L.tekst("# orientacja poczatkowa z akcelerometru [I2]: phi0=").liczba(phi0, 12)
        .tekst(" rad, theta0=").liczba(theta0, 12).tekst(" rad, psi0=0").koniecWiersza();
    wyslij(L);
    L.wyczysc();
    L.tekst("# parametry: alfa=").liczba(ALFA, 4).tekst(", beta=").liczba(BETA, 4)
        .tekst(" rad/s, a_min=").liczba(ACC_MIN_G, 2).tekst(" g, a_max=").liczba(ACC_MAX_G, 2)
        .tekst(" g, dt_nom=").liczba(DT_NOM, 3).tekst(" s, dt_max=").liczba(DT_MAX, 3)
        .tekst(" s, b_g=[").liczba(biasZyro[0], 6).tekst(" ").liczba(biasZyro[1], 6).tekst(" ")
        .liczba(biasZyro[2], 6).tekst("] rad/s").koniecWiersza();
    wyslij(L);
    komunikat("omega po kalibracji [rad/s], a po kalibracji [m/s^2], k_a - korekcja z akcelerometru,");
    komunikat("katy metody E [rad], q metody M (q0 - czesc skalarna), cykle CPU krokow E i M (0 - brak DWT), k - nr probki");
    L.wyczysc();
    L.tekst("t_s,dt_s,wx,wy,wz,ax,ay,az,k_a,phi_E,theta_E,psi_E,q0_M,q1_M,q2_M,q3_M,cykle_E,cykle_M,k")
        .koniecWiersza();
    wyslij(L);
}

void wierszCsv(float dt, const uniop::Probka &s, bool ka,
               const uniop::KatyEulera &e, const uniop::Kwaternion &q)
{
    Linia L;
    L.sekundyZUs(czasOdStartuUs, 6).znak(',')
        .liczba(dt, 6).znak(',')
        .liczba(s.wx, 6).znak(',').liczba(s.wy, 6).znak(',').liczba(s.wz, 6).znak(',')
        .liczba(s.ax, 6).znak(',').liczba(s.ay, 6).znak(',').liczba(s.az, 6).znak(',')
        .znak(ka ? '1' : '0').znak(',')
        .liczba(e.phi, 6).znak(',').liczba(e.theta, 6).znak(',').liczba(e.psi, 6).znak(',')
        .liczba(q.q0, 7).znak(',').liczba(q.q1, 7).znak(',')
        .liczba(q.q2, 7).znak(',').liczba(q.q3, 7).znak(',')
        .calkowita(dwtAktywny ? cykleE.ostatni : 0U).znak(',')
        .calkowita(dwtAktywny ? cykleM.ostatni : 0U).znak(',')
        .calkowita(lic.probki).koniecWiersza();
    wyslijDane(L);
}

// ============================================================================
// WYJSCIE - SERIAL PLOTTER (Arduino IDE 2: etykieta:wartosc, oddzielone przecinkami)
// ============================================================================
void wierszPlotera(const uniop::KatyEulera &e, const uniop::KatyEulera &m, float eEM)
{
    Linia L;
    L.tekst("E_phi:").liczba(e.phi * RAD_NA_DEG, 2)
        .tekst(",E_theta:").liczba(e.theta * RAD_NA_DEG, 2)
        .tekst(",E_psi:").liczba(e.psi * RAD_NA_DEG, 2)
        .tekst(",M_phi:").liczba(m.phi * RAD_NA_DEG, 2)
        .tekst(",M_theta:").liczba(m.theta * RAD_NA_DEG, 2)
        .tekst(",M_psi:").liczba(m.psi * RAD_NA_DEG, 2)
        .tekst(",E_M_deg:").liczba(eEM, 2).koniecWiersza();
    wyslijDane(L);
}

// ============================================================================
// POMIAR CZASU OBLICZEN (licznik cykli DWT)
// ============================================================================
void uruchomDwt()
{
#if UNIOP_DWT
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    dwtAktywny = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0;
    if (SystemCoreClock > 0U) zegarMHz = (float)SystemCoreClock * 1.0e-6f;
#endif
#if defined(ARDUINO_NRF52_ADAFRUIT)
    // W rdzeniu Seeed/Adafruit nRF52 przy wlaczonym DWT micros() = DWT->CYCCNT / 64,
    // wiec przepelnia sie co 2^32 / 64 us = 67,1 s (a nie co 2^32 us = 71,6 min).
    if (dwtAktywny) okresMicros = 67108864UL;
#endif
    if (dwtAktywny) {
        Linia L;
        L.tekst("# Pomiar czasu iteracji: licznik cykli DWT aktywny (").liczba(zegarMHz, 0)
            .tekst(" MHz)").koniecWiersza();
        wyslij(L);
    } else {
        komunikat("Pomiar czasu iteracji: licznik DWT niedostepny (kolumny cykli = 0)");
    }
}

// Ciagly 32-bitowy licznik mikrosekund (przepelnienie dopiero po 2^32 us).
// BLAD ZNALEZIONY 26.12.06: przy wlaczonym liczniku DWT micros() w rdzeniu Seeed nRF52 wraca
// do zera co 67,1 s. Po takim powrocie warunek "(int32_t)(teraz - nastepnyOdczytUs) < 0"
// byl spelniony na zawsze - petla obslugiwala komendy, ale nie wykonywala juz zadnego odczytu
// (plytka "zamierala" ok. 1 min po starcie, w tabeli, CSV i w programie Processing).
// Tu kazdy powrot micros() do zera dodaje okres okresMicros (2^32 jest jego wielokrotnoscia,
// wiec wynik jest zwyklym licznikiem modulo 2^32). Funkcja musi byc wywolywana czesciej niz
// co okresMicros / 2 = 33 s - petla i odczyty czujnika wywoluja ja co kilka milisekund.
uint32_t zegarUs()
{
    static uint32_t poprzedni = 0, przesuniecie = 0;
    const uint32_t r = micros();
    if (okresMicros != 0U && r < poprzedni && (poprzedni - r) > okresMicros / 2U) przesuniecie += okresMicros;
    poprzedni = r;
    return r + przesuniecie;
}

uint32_t cykle()
{
#if UNIOP_DWT
    if (dwtAktywny) return DWT->CYCCNT;
#endif
    return 0;
}

void dodajCykle(StatCykli &st, uint32_t c)
{
    st.ostatni = c;
    st.suma += c;
    if (c > st.maks) st.maks = c;
    st.n++;
}

void zerujCykle(StatCykli &st)
{
    st.maks = 0;
    st.n = 0;
    st.suma = 0;
}

float sredniaUs(const StatCykli &st)
{
    if (st.n == 0) return 0.0f;
    return (float)((double)st.suma / (double)st.n) / zegarMHz;
}
