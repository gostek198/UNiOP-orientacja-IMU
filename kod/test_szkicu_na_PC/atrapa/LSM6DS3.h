// Atrapa biblioteki Seeed Arduino LSM6DS3: zwraca probki z pliku "swiata" (1 kHz)
// dla biezacego czasu atrapy, z kwantyzacja jak w bibliotece (calcAccel / calcGyro).
#pragma once
#include <cstdint>
#include <vector>
#include "Arduino.h"
typedef int status_t;
#define I2C_MODE 0
#define IMU_SUCCESS 0
struct SensorSettings {
    uint8_t gyroEnabled = 1; uint16_t gyroRange = 2000; uint16_t gyroSampleRate = 416;
    uint16_t gyroBandWidth = 400; uint8_t accelEnabled = 1; uint8_t accelODROff = 1;
    uint16_t accelRange = 16; uint16_t accelSampleRate = 416; uint16_t accelBandWidth = 100;
};
struct ProbkaSwiata { double a[3]; double w[3]; };
extern std::vector<ProbkaSwiata> g_swiat;
extern uint64_t g_t0Us;            // czas atrapy odpowiadajacy t = 0 swiata
extern uint32_t g_coIleBlad;       // co ile odczytow symulowac blad I2C (0 - nigdy)
// Zawieszenie czujnika: od chwili g_awariaOdUs (czas swiata) kazdy odczyt jest bledny, az do
// ponownego begin() wykonanego nie wczesniej niz g_awariaDoUs (wczesniejsze begin() tez zawodzi).
extern uint64_t g_awariaOdUs, g_awariaDoUs;
class LSM6DS3 {
public:
    SensorSettings settings;
    uint16_t allOnesCounter = 0, nonSuccessCounter = 0;
    uint8_t rej[128] = {0};
    uint32_t odczyty = 0;
    bool zawieszony = false, bylaAwaria = false;
    uint32_t wywolaniaBegin = 0;
    uint64_t tSwiata() const { return g_czasUs > g_t0Us ? g_czasUs - g_t0Us : 0; }
    void sprawdzAwarie() {
        if (!bylaAwaria && g_awariaDoUs > g_awariaOdUs && tSwiata() >= g_awariaOdUs) { zawieszony = true; bylaAwaria = true; }
    }
    LSM6DS3(uint8_t, uint8_t) {}
    status_t begin() {
        wywolaniaBegin++;
        sprawdzAwarie();
        if (zawieszony) {
            if (tSwiata() < g_awariaDoUs) return 1;      // czujnik dalej nie odpowiada
            zawieszony = false;
        }
        static const uint16_t odr[] = {0, 13, 26, 52, 104, 208, 416, 833, 1660, 3330, 6660};
        uint8_t kod = 6; for (uint8_t i = 0; i < 11; i++) if (odr[i] == settings.accelSampleRate) kod = i;
        rej[0x10] = (uint8_t)((kod << 4) | (0x01 << 2));       // ODR, +-16 g
        rej[0x11] = (uint8_t)((kod << 4) | (0x03 << 2));       // ODR, 2000 dps
        rej[0x12] = 0x04; return 0; }
    status_t readRegister(uint8_t *o, uint8_t a) { *o = rej[a]; g_czasUs += 100; return 0; }
    status_t writeRegister(uint8_t a, uint8_t v) { rej[a] = v; g_czasUs += 100; return 0; }
    const ProbkaSwiata &biezaca() {
        uint64_t t = g_czasUs > g_t0Us ? g_czasUs - g_t0Us : 0;
        size_t i = (size_t)(t / 1000ULL); if (i >= g_swiat.size()) i = g_swiat.size() - 1;
        return g_swiat[i]; }
    float kwantA(double g) { double lsb = 0.061 * (settings.accelRange >> 1) / 1000.0;
        long v = lround(g / lsb); if (v > 32767) v = 32767; if (v < -32768) v = -32768; return (float)v * 0.061f * (float)(settings.accelRange >> 1) / 1000.0f; }
    float kwantG(double d) { double lsb = 4.375 * (settings.gyroRange / 125) / 1000.0;
        long v = lround(d / lsb); if (v > 32767) v = 32767; if (v < -32768) v = -32768; return (float)v * 4.375f * (float)(settings.gyroRange / 125) / 1000.0f; }
    void krokOdczytu() { g_czasUs += 100; odczyty++; sprawdzAwarie();
        if (zawieszony || (g_coIleBlad && odczyty % g_coIleBlad == 0)) nonSuccessCounter++; }
    float readFloatAccelX() { krokOdczytu(); return kwantA(biezaca().a[0]); }
    float readFloatAccelY() { krokOdczytu(); return kwantA(biezaca().a[1]); }
    float readFloatAccelZ() { krokOdczytu(); return kwantA(biezaca().a[2]); }
    float readFloatGyroX() { krokOdczytu(); return kwantG(biezaca().w[0]); }
    float readFloatGyroY() { krokOdczytu(); return kwantG(biezaca().w[1]); }
    float readFloatGyroZ() { krokOdczytu(); return kwantG(biezaca().w[2]); }
};
