// Minimalna atrapa API Arduino (micros, millis, delay, Serial) - do uruchomienia szkicu na komputerze.
// Czas jest symulowany (64 bity); Serial ma bufor nadawczy 256 B oprozniany jak przez USB.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstddef>
#include <deque>
#include <string>
using std::fabs;

extern uint64_t g_czasUs;          // czas atrapy [us] (64 bity)
extern uint64_t g_okresMicros;     // 0 - micros() przepelnia sie po 2^32 us; inaczej co g_okresMicros (jak rdzen nRF52 z DWT)
inline uint32_t micros() { g_czasUs += 1; return g_okresMicros ? (uint32_t)(g_czasUs % g_okresMicros) : (uint32_t)g_czasUs; }
inline uint32_t millis() { return (uint32_t)(g_czasUs / 1000ULL); }
inline void delay(uint32_t ms) { g_czasUs += (uint64_t)ms * 1000ULL; }
inline void delayMicroseconds(uint32_t us) { g_czasUs += us; }

class AtrapaSerial {
public:
    std::deque<char> rx;           // komendy "z klawiatury"
    bool polaczony = true;
    double pojemnosc = 256;        // bufor nadawczy TinyUSB (rdzen Seeed nRF52)
    double zajete = 0;             // bajty czekajace w buforze
    double szybkosc = 0.5;         // oproznianie przez komputer [B/us] (0.5 B/us = 500 kB/s)
    uint64_t tOst = 0;
    uint64_t bajty = 0, czekanieUs = 0;
    FILE *wyjscie = stdout;
    void oproznij() { if (g_czasUs > tOst) { zajete -= (double)(g_czasUs - tOst) * szybkosc; if (zajete < 0) zajete = 0; } tOst = g_czasUs; }
    void begin(unsigned long) {}
    void flush() {}
    int available() { return (int)rx.size(); }
    int read() { if (rx.empty()) return -1; char c = rx.front(); rx.pop_front(); return (unsigned char)c; }
    int availableForWrite() { oproznij(); return (int)(pojemnosc - zajete); }
    bool connected() { return polaczony; }
    bool dtr() { return polaczony; }
    explicit operator bool() { return polaczony; }
    size_t write(const uint8_t *b, size_t n) {          // jak TinyUSB: czeka, az wszystko wejdzie
        fwrite(b, 1, n, wyjscie); bajty += n;
        double reszta = (double)n;
        while (reszta > 0) { oproznij(); double wolne = pojemnosc - zajete;
            double ile = reszta < wolne ? reszta : wolne; zajete += ile; reszta -= ile;
            if (reszta > 0) { g_czasUs += 10; czekanieUs += 10; } }
        g_czasUs += 5; return n; }
};
extern AtrapaSerial Serial;
