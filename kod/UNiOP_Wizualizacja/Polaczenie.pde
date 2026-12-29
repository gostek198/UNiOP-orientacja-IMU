// =============================================================================
// Polaczenie.pde - port szeregowy (USB) i ekran wyboru zrodla danych
// =============================================================================
// Odczyt: w kazdej klatce draw() pobierane sa WSZYSTKIE pelne wiersze z bufora portu.
// (Nie uzywamy serialEvent(): biblioteka Serial wywoluje go tylko wtedy, gdy ostatni
// odebrany bajt to '\n', a dane z USB przychodza paczkami po 64 B - wiersze gromadzilyby
// sie w buforze, obraz by sie opoznial, a program pokazywalby "czekam na dane".)
// Program wysyla do plytki komende 'c' (tryb CSV - kazda probka). Jesli przez 2 s nie
// przychodza wiersze danych (np. plytka jeszcze sie kalibruje albo jest w trybie tabeli),
// komenda jest ponawiana. Z nazwy ostatnio uzytego portu korzysta automatyczne laczenie.

final int ZRODLO_BRAK = 0, ZRODLO_PORT = 1, ZRODLO_PLIK = 2;
int zrodlo = ZRODLO_BRAK;
Serial port = null;
String nazwaPortu = "";
int ostatnieZadanieCsvMs = 0;
int zalegleBajty = 0;
int ostatniePonowneMs = 0;        // ostatnie automatyczne ponowne otwarcie portu
int ponownychOtwarc = 0;            // bajty czekajace w buforze portu po odczycie (diagnostyka)
String[] listaPortow = new String[0];
String ostatniPort = "";

void polacz(String nazwa) {
  rozlacz();
  wyczyscDane();
  try {
    port = new Serial(this, nazwa, 115200);
    nazwaPortu = nazwa;
    zrodlo = ZRODLO_PORT;
    ekran = EKRAN_GLOWNY;
    ostatniPort = nazwa;
    zapiszUstawienia();
    port.write('c');
    ostatnieZadanieCsvMs = millis();
    komunikatEkranowy("Połączono z " + nazwa, 2500);
  }
  catch (Exception e) {
    port = null;
    zrodlo = ZRODLO_BRAK;
    komunikatEkranowy("Nie można otworzyć portu " + nazwa + " (zajęty przez Serial Monitor?)", 6000);
  }
}

// Zamyka i otwiera ten sam port bez czyszczenia historii (sygnal DTR jest wylaczany i wlaczany).
void ponownieOtworzPort(int ciszaMs) {
  ostatniePonowneMs = millis();
  ponownychOtwarc++;
  // Po ponownym otwarciu nie wiadomo, czy plytka pracuje dalej, czy uruchomila sie od nowa
  // (kalibracja trwa ok. 9 s) - do nadejscia danych obowiazuje dluzszy prog ciszy.
  if (stanPlytki == STAN_OK) stanPlytki = STAN_NIEZNANY;
  try {
    if (port != null) port.stop();
  }
  catch (Exception e) {
  }
  port = null;
  try {
    port = new Serial(this, nazwaPortu, 115200);
    port.write('c');
    ostatnieZadanieCsvMs = millis();
    komunikatEkranowy("Brak danych od " + liczba(ciszaMs / 1000.0, 1) + " s – ponownie otwarto port " + nazwaPortu, 3000);
  }
  catch (Exception e) {
    port = null;
    komunikatEkranowy("Port " + nazwaPortu + " niedostępny – ponawiam (sprawdź kabel USB)", 3000);
  }
}

void rozlacz() {
  if (nagrywanie) zatrzymajNagrywanie();
  if (port != null) {
    try {
      port.stop();
    }
    catch (Exception e) {
    }
  }
  port = null;
  if (zrodlo == ZRODLO_PORT) zrodlo = ZRODLO_BRAK;
}


void wyslijDoPlytki(char c) {
  if (zrodlo != ZRODLO_PORT || port == null) {
    komunikatEkranowy("Komenda działa tylko przy połączeniu z płytką", 2500);
    return;
  }
  try {
    port.write(c);
  }
  catch (Exception e) {
  }
}

// Wywolywane w kazdej klatce: wiersze z portu lub z pliku
void przetworzDane(float dtSek) {
  if (zrodlo == ZRODLO_PORT) {
    int limit = 5000;                         // zabezpieczenie: najwyzej 5000 wierszy na klatke
    try {
      String s;
      while (limit-- > 0 && port != null && port.available() > 0 && (s = port.readStringUntil('\n')) != null) {
        przetworzLinie(s);
      }
      zalegleBajty = port != null ? port.available() : 0;
    }
    catch (Exception e) {
    }
    // Brak wierszy: zamkniecie i ponowne otwarcie portu. Pomaga, gdy polaczenie USB chwilowo
    // zniknelo (np. szarpniety kabel przy szybkim ruchu - Windows tworzy port od nowa, a stary
    // uchwyt juz nic nie odbiera) albo plytka czeka na odbior danych.
    // Gdy dane plynely (100 Hz), cisza 2 s jest juz pewnym objawem awarii - port jest otwierany
    // ponownie po 2 s (i co 3 s). W pozostalych stanach (start, kalibracja, tryb tabeli) - po 6 s.
    boolean plynely = stanPlytki == STAN_OK && probkiSesji > 0;
    int prog = plynely ? 2000 : 6000;
    int odstep = plynely ? 3000 : 8000;
    if (millis() - ostatniaLiniaMs > prog && millis() - ostatniaDanaMs > prog
        && stanPlytki != STAN_KALIBRACJA && millis() - ostatniePonowneMs > odstep) {
      ponownieOtworzPort(min(millis() - ostatniaLiniaMs, millis() - ostatniaDanaMs));
    }
    if (millis() - ostatniaDanaMs > 2000 && millis() - ostatnieZadanieCsvMs > 2000) {
      wyslijDoPlytki('c');
      ostatnieZadanieCsvMs = millis();
    }
  } else if (zrodlo == ZRODLO_PLIK) {
    odtw.krok(dtSek);
  }
  obliczCzestotliwosc();
}

String opisZrodla() {
  if (zrodlo == ZRODLO_PORT) return "port " + nazwaPortu;
  if (zrodlo == ZRODLO_PLIK) return (odtw.demo ? "demo " : "plik ") + odtw.nazwa;
  return "brak";
}

void wczytajUstawienia() {
  File f = new File(sketchPath("ustawienia.txt"));
  if (!f.exists()) return;
  String[] u = loadStrings(f.getAbsolutePath());
  if (u == null) return;
  for (String l : u) {
    if (l.startsWith("port=")) ostatniPort = trim(l.substring(5));
    if (l.startsWith("motyw=")) jasny = trim(l.substring(6)).equals("jasny");
  }
}

void zapiszUstawienia() {
  saveStrings(sketchPath("ustawienia.txt"), new String[] {"port=" + ostatniPort, "motyw=" + (jasny ? "jasny" : "ciemny")});
}

void odswiezPorty() {
  try {
    listaPortow = Serial.list();
  }
  catch (Exception e) {
    listaPortow = new String[0];
  }
}

// Start: jesli ostatnio uzywany port jest dostepny - polacz od razu.
void autoPolaczenie() {
  odswiezPorty();
  if (ostatniPort.length() > 0) {
    for (String p : listaPortow) {
      if (p.equals(ostatniPort)) {
        polacz(p);
        return;
      }
    }
  }
  ekran = EKRAN_PORTY;
}

// -----------------------------------------------------------------------------
// Ekran wyboru zrodla
// -----------------------------------------------------------------------------
void rysujEkranPortow() {
  background(motyw.tlo);
  float w = min(760, width - 80);
  float x = (width - w) / 2;
  float y = max(40, height * 0.10);
  textAlign(LEFT, TOP);
  textFont(fDuzy);
  fill(motyw.tekst);
  text("UNiOP 2026 · Orientacja przestrzenna", x, y);
  textFont(fTekst);
  fill(motyw.tekst2);
  text("kąty Eulera + filtr komplementarny  vs  kwaternion + filtr Madgwicka · XIAO nRF52840 Sense", x, y + 34);

  float yk = y + 80;
  float hk = 120 + 34 * max(1, min(listaPortow.length, 9));
  karta(x, yk, w, hk);
  textFont(fNaglowek);
  fill(motyw.tekst);
  text("Wybierz port płytki (naciśnij cyfrę)", x + 24, yk + 20);
  textFont(fMaly);
  fill(motyw.tekst2);
  text("Zamknij Serial Monitor w Arduino IDE – port może mieć otwarty tylko jeden program.", x + 24, yk + 44);
  float yl = yk + 76;
  if (listaPortow.length == 0) {
    textFont(fTekst);
    fill(motyw.uwaga);
    text("Nie znaleziono portów szeregowych. Podłącz płytkę i naciśnij [F5].", x + 24, yl);
  }
  for (int i = 0; i < min(listaPortow.length, 9); i++) {
    boolean ost = listaPortow[i].equals(ostatniPort);
    noStroke();
    fill(ost ? motyw.kartaJasna : motyw.karta);
    rect(x + 16, yl - 6, w - 32, 30, 8);
    textFont(fMono);
    fill(motyw.akcent);
    text("[" + (i + 1) + "]", x + 28, yl);
    fill(motyw.tekst);
    text(listaPortow[i], x + 80, yl);
    if (ost) {
      textFont(fMaly);
      fill(motyw.tekst2);
      text("ostatnio używany", x + w - 140, yl + 2);
    }
    yl += 34;
  }

  float yd = yk + hk + 20;
  karta(x, yd, w, 150);
  textFont(fNaglowek);
  fill(motyw.tekst);
  text("Bez płytki", x + 24, yd + 20);
  textFont(fTekst);
  String[][] op = {{"[D]", "pokaz demonstracyjny (dane syntetyczne: S4 osobliwość, S3 gwałtowny ruch, S2 obroty)"},
                   {"[O]", "odtwórz nagranie CSV (z tego programu lub z trybu 'c' płytki)"},
                   {"[F5]", "odśwież listę portów          [M] motyw jasny / ciemny"}};
  for (int i = 0; i < op.length; i++) {
    fill(motyw.akcent);
    textFont(fMono);
    text(op[i][0], x + 24, yd + 54 + i * 28);
    fill(motyw.tekst);
    textFont(fTekst);
    text(op[i][1], x + 80, yd + 54 + i * 28);
  }
  rysujKomunikatEkranowy();
}
