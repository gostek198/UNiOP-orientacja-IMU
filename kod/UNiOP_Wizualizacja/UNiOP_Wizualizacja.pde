/*
  UNiOP 2026 - WIZUALIZACJA 3D ORIENTACJI: KATY EULERA vs KWATERNION
  ===================================================================
  Program w Processing 4 (tryb Java), autor: Krystian Gostomski, wersja 26.11.17.
  Wspolpracuje ze szkicem UNiOP_Orientacja na plytce XIAO nRF52840 Sense.

  CO POKAZUJE
    [1] KATY EULERA (metoda E): model obracany trzema kolejnymi obrotami
        R = Rz(psi) Ry(theta) Rx(phi), z przegubami kardana - przy theta -> +-90 st.
        widac blokade przegubow (osie phi i psi staja sie rownolegle).
    [2] KWATERNION (metoda M): model obracany jednym obrotem o kat alfa wokol osi n,
        q = [cos(alfa/2), n sin(alfa/2)] - os i luk kata sa narysowane.
    [3] POROWNANIE: oba modele obok siebie, te same dane wejsciowe.
    Panel z prawej: pomiar po kalibracji (a, omega, |a|/g, k_a), katy E, kwaternion M,
    katy z q, kat miedzy orientacjami, uwarunkowanie 1/cos(theta), czas iteracji (DWT).
    Na dole: przebiegi czasowe z ostatnich 20 s.

  JAK URUCHOMIC
    1. Wgraj na plytke szkic UNiOP_Orientacja i ZAMKNIJ Serial Monitor (port moze miec
       otwarty tylko jeden program).
    2. Uruchom ten szkic w Processing 4 (biblioteka Serial jest wbudowana).
    3. Wybierz port cyfra (nastepnym razem polaczenie nastapi samo).
       Program wysyla do plytki komende 'c' (tryb CSV - kazda probka, 100 Hz).
    Bez plytki: [D] - pokaz na danych syntetycznych z orientacja prawdziwa,
                [O] - odtworzenie wlasnego nagrania CSV.
    Klawisze: [H] pomoc, [I] "dlaczego kwaterniony?".

  PLIKI: UNiOP_Wizualizacja.pde (ta zakladka - uklad ekranu, klawisze), Dane.pde (odczyt,
  historia, nagrywanie, odtwarzanie), Polaczenie.pde (port), Matematyka.pde (te same wzory
  co w uniop_orientacja.h), Widok3D.pde (scena 3D), Panel.pde (tabela danych),
  Wykresy.pde, Teksty.pde (pomoc i omowienie), Styl.pde (kolory, czcionki),
  data/ - pliki demonstracyjne.
*/

import processing.serial.*;

final int EKRAN_PORTY = 0, EKRAN_GLOWNY = 1;
int ekran = EKRAN_PORTY;

final int WIDOK_EULER = 0, WIDOK_KWATERNION = 1, WIDOK_POROWNANIE = 2;
int widok = WIDOK_POROWNANIE;

boolean pokazPrzeguby = true, pokazOsKat = true, pokazDucha = false, pokazPrawde = true;
boolean pokazPomoc = false, pokazInfo = false, pokazKonsole = false;
boolean pauza = false;
Probka zamrozona = null;

Widok3D widokA = new Widok3D(), widokB = new Widok3D();
int poprzedniaKlatkaMs = 0;
float[][] przyciski = new float[3][4];     // zakladki widokow: x, y, w, h
float panelX = 0, wysPaska = 58;

void settings() {
  int w = 1600, h = 900;
  if (displayWidth > 0 && displayHeight > 0) {
    w = min(w, displayWidth - 40);
    h = min(h, displayHeight - 90);
  }
  size(max(w, 1100), max(h, 660), P2D);
  smooth(8);
  pixelDensity(displayDensity());
}

void setup() {
  surface.setTitle("UNiOP 2026 – orientacja przestrzenna: kąty Eulera vs kwaterniony");
  surface.setResizable(true);
  wczytajUstawienia();
  przygotujMotywy();
  przygotujCzcionki();
  frameRate(60);
  autoPolaczenie();
  poprzedniaKlatkaMs = millis();
}

void draw() {
  int t = millis();
  float dts = min(0.25, (t - poprzedniaKlatkaMs) / 1000.0);
  poprzedniaKlatkaMs = t;
  przetworzDane(dts);

  if (ekran == EKRAN_PORTY) {
    rysujEkranPortow();
    return;
  }
  background(motyw.tlo);
  float m = 14;
  float wp = constrain(width * 0.31, 400, 540);
  float hp = constrain(height * 0.26, 170, 260);
  float x3 = m, y3 = wysPaska + m, w3 = width - wp - 3 * m, h3 = height - wysPaska - hp - 3 * m;
  panelX = width - wp - m;

  rysujPasekGorny();
  Probka p = widocznaProbka();
  rysujWidoki(x3, y3, w3, h3, p);
  rysujPanel(panelX, y3, wp, height - y3 - m, p);
  rysujWykresy(x3, y3 + h3 + m, w3, hp);
  rysujKomunikatEkranowy();
  if (pokazPomoc) rysujPomoc();
  else if (pokazInfo) rysujInfo();
}

// -----------------------------------------------------------------------------
// Pasek gorny: tytul, zakladki widokow, stan zrodla danych
// -----------------------------------------------------------------------------
void rysujPasekGorny() {
  noStroke();
  fill(motyw.karta);
  rect(0, 0, width, wysPaska);
  stroke(motyw.ramka);
  line(0, wysPaska, width, wysPaska);
  textAlign(LEFT, TOP);
  textFont(fTytul);
  fill(motyw.tekst);
  text("UNiOP 2026 · orientacja przestrzenna", 18, 9);
  textFont(fMaly);
  fill(motyw.tekst2);
  text("XIAO nRF52840 Sense · LSM6DS3 · 100 Hz · metoda E vs metoda M", 18, 34);

  String[] nazwy = {"1  Kąty Eulera", "2  Kwaternion", "3  Porównanie"};
  int[] kol = {motyw.metodaE, motyw.metodaM, motyw.akcent};
  textFont(fNaglowek);
  float suma = 0;
  for (String n : nazwy) suma += textWidth(n) + 26 + 8;
  float x = max(textWidthF(fTytul, "UNiOP 2026 · orientacja przestrzenna") + 40, width * 0.40 - suma / 2);
  x = max(x, 640);
  if (x + suma > width - 360) x = textWidthF(fTytul, "UNiOP 2026 · orientacja przestrzenna") + 40;
  for (int i = 0; i < 3; i++) {
    boolean akt = widok == i;
    float w = pigulka(x, 14, nazwy[i], akt ? kol[i] : motyw.kartaJasna, akt ? color(255) : motyw.tekst2, fNaglowek, !akt, motyw.ramka);
    przyciski[i] = new float[] {x, 14, w, 30};
    x += w + 8;
  }
  rysujStatus();
}

void rysujStatus() {
  float x = width - 16;
  textFont(fMaly);
  textAlign(RIGHT, CENTER);
  fill(motyw.tekst3);
  String pom = "[H] pomoc   [I] dlaczego kwaterniony?";
  text(pom, x, 44);
  String t;
  int kol;
  if (zrodlo == ZRODLO_PORT) {
    boolean dane = millis() - ostatniaDanaMs < 1500;
    kol = dane ? motyw.ok : motyw.uwaga;
    t = nazwaPortu + (dane ? " · " + liczba(czestotliwosc, 1) + " Hz" : " · czekam na dane")
        + " · " + round(frameRate) + " kl/s" + (zalegleBajty > 2000 ? " · zaległe " + zalegleBajty + " B" : "");
  } else if (zrodlo == ZRODLO_PLIK) {
    kol = odtw.demo ? motyw.akcent : motyw.metodaE;
    String st = odtw.koniec ? "koniec" : (odtw.pauza ? "pauza" : liczba(odtw.predkosc, 2) + "×");
    String nz = odtw.nazwa.replace(".csv", "").replace("demo_", "");
    t = (odtw.demo ? "DEMO (symulacja) · " : "plik · ") + nz + " · " + liczba((float) odtw.zegar, 1) + " / "
        + liczba((float) odtw.koniecCzasu, 1) + " s · " + st;
  } else {
    kol = motyw.blad;
    t = "brak źródła danych – [P]";
  }
  textFont(fTekst);
  float xMin = przyciski[2][0] + przyciski[2][2] + 16;        // nie zachodzi na zakladki
  t = obetnij(t, max(120, x - xMin - 34 - (nagrywanie ? 190 : 0) - (pauza ? 80 : 0)));
  float w = textWidth(t) + 34;
  float y = 8;
  noStroke();
  fill(zAlfa(kol, 38));
  rect(x - w, y, w, 26, 13);
  fill(kol);
  ellipse(x - w + 13, y + 13, 8, 8);
  textAlign(LEFT, CENTER);
  text(t, x - w + 24, y + 12);
  float xp = x - w - 8;
  if (nagrywanie) {
    String r = "REC " + nf((millis() - startNagraniaMs) / 60000, 2) + ":" + nf(((millis() - startNagraniaMs) / 1000) % 60, 2) + " · " + wierszeNagrania;
    float wr = textWidth(r) + 34;
    fill(zAlfa(motyw.blad, 45));
    rect(xp - wr, y, wr, 26, 13);
    fill(motyw.blad, (millis() / 500) % 2 == 0 ? 255 : 90);
    ellipse(xp - wr + 13, y + 13, 9, 9);
    fill(motyw.blad);
    text(r, xp - wr + 24, y + 12);
    xp -= wr + 8;
  }
  if (pauza) {
    float wr = textWidth("PAUZA") + 24;
    fill(zAlfa(motyw.uwaga, 45));
    rect(xp - wr, y, wr, 26, 13);
    fill(motyw.uwaga);
    textAlign(CENTER, CENTER);
    text("PAUZA", xp - wr / 2, y + 12);
  }
}

// -----------------------------------------------------------------------------
// Widoki 3D
// -----------------------------------------------------------------------------
void rysujWidoki(float x, float y, float w, float h, Probka p) {
  if (widok == WIDOK_POROWNANIE) {
    float odst = 12, wh = (w - odst) / 2;
    widokA.przygotuj((int) wh, (int) h);
    widokA.rysuj(METODA_E, p, pokazPrzeguby, false, pokazDucha, pokazPrawde);
    widokB.przygotuj((int) wh, (int) h);
    widokB.rysuj(METODA_M, p, false, pokazOsKat, pokazDucha, pokazPrawde);
    obrazWidoku(widokA.g, x, y, wh, h);
    obrazWidoku(widokB.g, x + wh + odst, y, wh, h);
    nakladkaWidoku(x, y, wh, h, METODA_E, p);
    nakladkaWidoku(x + wh + odst, y, wh, h, METODA_M, p);
  } else {
    int met = widok == WIDOK_EULER ? METODA_E : METODA_M;
    widokA.przygotuj((int) w, (int) h);
    widokA.rysuj(met, p, pokazPrzeguby, pokazOsKat, pokazDucha, pokazPrawde);
    obrazWidoku(widokA.g, x, y, w, h);
    nakladkaWidoku(x, y, w, h, met, p);
  }
  rysujStanPlytki(x, y, w, h);
  if (pokazKonsole || (zrodlo == ZRODLO_PORT && (stanPlytki != STAN_OK || millis() - ostatniaDanaMs > 2500))) rysujKonsole(x + 12, y + h - 12, min(w - 24, 640));
}

void obrazWidoku(PGraphics g, float x, float y, float w, float h) {
  image(g, x, y, w, h);
  zaokraglijRogi(x, y, w, h, 10, motyw.tlo);
  noFill();
  stroke(motyw.ramka);
  strokeWeight(1);
  rect(x + 0.5, y + 0.5, w - 1, h - 1, 10);
}

// Zakrywa rogi prostokatnego obrazu kolorem tla (zaokraglone narozniki)
void zaokraglijRogi(float x, float y, float w, float h, float r, int kol) {
  noStroke();
  fill(kol);
  float[][] rogi = {{x, y, 0}, {x + w, y, 1}, {x + w, y + h, 2}, {x, y + h, 3}};
  for (float[] rg : rogi) {
    float cx = rg[0] + (rg[2] == 0 || rg[2] == 3 ? r : -r);
    float cy = rg[1] + (rg[2] < 2 ? r : -r);
    float a0 = PI + HALF_PI * rg[2];
    beginShape();
    vertex(rg[0], rg[1]);
    for (int i = 0; i <= 8; i++) {
      float a = a0 + HALF_PI * i / 8;
      vertex(cx + r * cos(a), cy + r * sin(a));
    }
    endShape(CLOSE);
  }
}

// Opisy na widoku 3D: tytul metody, wzor, biezace wartosci, ostrzezenie o osobliwosci
void nakladkaWidoku(float x, float y, float w, float h, int metoda, Probka p) {
  boolean E = metoda == METODA_E;
  int kol = E ? motyw.metodaE : motyw.metodaM;
  float xx = x + 16, yy = y + 14;
  noStroke();
  fill(kol);
  rect(xx, yy + 2, 4, 36, 2);
  textAlign(LEFT, TOP);
  textFont(fNaglowek);
  fill(kol);
  text(E ? "METODA E · kąty Eulera" : "METODA M · kwaternion", xx + 12, yy);
  textFont(fMaly);
  fill(motyw.tekst2);
  text(E ? "R = Rz(ψ) · Ry(θ) · Rx(φ)  –  trzy kolejne obroty" : "jeden obrót o kąt α wokół osi n", xx + 12, yy + 21);

  textFont(fWartosc);
  float yv = yy + 46;
  if (p != null) {
    if (E) {
      String[] s = {"φ ", "θ ", "ψ "};
      int[] k = {motyw.osX, motyw.osY, motyw.osZ};
      float xv = xx + 12;
      for (int i = 0; i < 3; i++) {
        String t = s[i] + liczbaZnak(p.v[V_PHI_E + i], 1) + "°";
        fill(k[i]);
        text(t, xv, yv);
        xv += textWidth(t) + 16;
      }
    } else {
      fill(motyw.tekst);
      text("q = [" + liczba(p.qM[0], 3) + "; " + liczba(p.qM[1], 3) + "; " + liczba(p.qM[2], 3) + "; " + liczba(p.qM[3], 3) + "]", xx + 12, yv);
      fill(motyw.akcent);
      text("α = " + liczba(p.v[V_ALFA], 1) + "°", xx + 12, yv + 20);
    }
  } else {
    fill(motyw.tekst3);
    text("brak danych", xx + 12, yv);
  }

  // stan przy osobliwosci theta = +-90 st. (pod opisem metody)
  if (p != null) {
    float th = abs(p.v[V_THETA_E]);
    if (th > 65) {
      String t;
      int kk;
      if (E) {
        t = "blisko osobliwości θ = ±90°:  1/cos θ = " + liczba(min(p.v[V_WAMP], 1000), 1);
        kk = th > 80 ? motyw.blad : motyw.uwaga;
      } else {
        t = "kwaternion: brak osobliwości w tej orientacji";
        kk = motyw.ok;
      }
      textFont(fMaly);
      t = obetnij(t, w - 60);
      float tw = textWidth(t) + 24;
      float bx = xx + 8, by = yy + (E ? 70 : 90);
      noStroke();
      fill(zAlfa(kk, 50));
      rect(bx, by, tw, 24, 12);
      fill(kk);
      textAlign(CENTER, CENTER);
      text(t, bx + tw / 2, by + 11);
    }
  }
  // legenda konturow (na dole po lewej)
  textFont(fMaly);
  textAlign(LEFT, BOTTOM);
  float ly = y + h - 12;
  if (!E && pokazOsKat) {
    fill(motyw.akcent);
    text("fioletowy kontur: orientacja odniesienia q = 1", x + 16, ly);
    ly -= 16;
  }
  if (pokazPrawde && p != null && p.qR != null) {
    fill(motyw.prawda);
    text("szary kontur: orientacja prawdziwa", x + 16, ly);
    ly -= 16;
  }
  if (pokazDucha) {
    fill(E ? motyw.metodaM : motyw.metodaE);
    text(E ? "kontur: wynik metody M" : "kontur: wynik metody E", x + 16, ly);
  }
}

// -----------------------------------------------------------------------------
// Klawiatura i mysz
// -----------------------------------------------------------------------------
void keyPressed() {
  if (key == ESC) {
    key = 0;                                   // Esc nie zamyka programu
    if (pokazPomoc || pokazInfo) {
      pokazPomoc = false;
      pokazInfo = false;
    } else if (ekran == EKRAN_PORTY && zrodlo != ZRODLO_BRAK) {
      ekran = EKRAN_GLOWNY;
    }
    return;
  }
  if (key == CODED) {
    if (keyCode == 116) odswiezPorty();        // F5
    if (zrodlo == ZRODLO_PLIK && ekran == EKRAN_GLOWNY) {
      if (keyCode == LEFT) odtw.przewin(odtw.zegar - 5);
      if (keyCode == RIGHT) odtw.przewin(odtw.zegar + 5);
    }
    return;
  }
  char c = Character.toLowerCase(key);
  if (c == 'm') {
    jasny = !jasny;
    motyw = jasny ? motywJasny : motywCiemny;
    zapiszUstawienia();
    return;
  }
  if (c == 'd') { uruchomDemo(); return; }
  if (c == 'o') { selectInput("Wybierz nagranie CSV", "plikWybrany"); return; }
  if (ekran == EKRAN_PORTY) {
    if (c >= '1' && c <= '9') {
      int i = c - '1';
      if (i < listaPortow.length) polacz(listaPortow[i]);
    }
    return;
  }
  if (pokazPomoc && c != 'h') { pokazPomoc = false; }
  switch (c) {
    case '1': widok = WIDOK_EULER; break;
    case '2': widok = WIDOK_KWATERNION; break;
    case '3': widok = WIDOK_POROWNANIE; break;
    case 'g': pokazPrzeguby = !pokazPrzeguby; break;
    case 'n': pokazOsKat = !pokazOsKat; break;
    case 'w': pokazDucha = !pokazDucha; break;
    case 't': pokazPrawde = !pokazPrawde; break;
    case 'l': pokazKonsole = !pokazKonsole; break;
    case 'h': pokazPomoc = !pokazPomoc; pokazInfo = false; break;
    case 'i': pokazInfo = !pokazInfo; pokazPomoc = false; break;
    case 'c': nrWidokuKamery = 0; kamAz = WIDOKI_KAMERY[0][0]; kamEl = WIDOKI_KAMERY[0][1]; kamZoom = 1; break;
    case 'v':
      nrWidokuKamery = (nrWidokuKamery + 1) % WIDOKI_KAMERY.length;
      kamAz = WIDOKI_KAMERY[nrWidokuKamery][0];
      kamEl = WIDOKI_KAMERY[nrWidokuKamery][1];
      komunikatEkranowy("Kamera: " + NAZWY_WIDOKOW[nrWidokuKamery], 2000);
      break;
    case '[': oknoWykresu = oknoWykresu > 20 ? 20 : 10; break;
    case ']': oknoWykresu = oknoWykresu < 20 ? 20 : 40; break;
    case 'z': wyslijDoPlytki('z'); komunikatEkranowy("Zerowanie orientacji – płytka nieruchomo przez 1 s", 3000); break;
    case 'k': wyslijDoPlytki('k'); komunikatEkranowy("Kalibracja żyroskopu – płytka nieruchomo przez ok. 8 s", 4000); break;
    case 'r':
      if (zrodlo == ZRODLO_BRAK) komunikatEkranowy("Brak źródła danych do nagrywania", 2500);
      else przelaczNagrywanie();
      break;
    case 'p': odswiezPorty(); ekran = EKRAN_PORTY; break;
    case 's':
      String plik = "zrzuty/UNiOP_zrzut_" + znacznikCzasu() + ".png";
      saveFrame(plik);
      komunikatEkranowy("Zapisano zrzut ekranu: " + plik, 3000);
      break;
    case ' ':
      if (zrodlo == ZRODLO_PLIK) {
        if (odtw.koniec) odtw.przewin(0); else odtw.pauza = !odtw.pauza;
      } else {
        pauza = !pauza;
        zamrozona = biezaca;
      }
      break;
    case '+': case '=':
      if (zrodlo == ZRODLO_PLIK) odtw.predkosc = min(8, odtw.predkosc * 2);
      break;
    case '-': case '_':
      if (zrodlo == ZRODLO_PLIK) odtw.predkosc = max(0.125, odtw.predkosc / 2);
      break;
    default: break;
  }
}

void mousePressed() {
  if (ekran != EKRAN_GLOWNY) return;
  for (int i = 0; i < 3; i++) {
    float[] b = przyciski[i];
    if (mouseX >= b[0] && mouseX <= b[0] + b[2] && mouseY >= b[1] && mouseY <= b[1] + b[3]) widok = i;
  }
}

void mouseDragged() {
  if (ekran != EKRAN_GLOWNY || mouseX > panelX || mouseY < wysPaska) return;
  kamAz -= (mouseX - pmouseX) * 0.4;
  kamEl = constrain(kamEl + (mouseY - pmouseY) * 0.3, -80, 85);
}

void mouseWheel(MouseEvent e) {
  kamZoom = constrain(kamZoom * pow(0.92, e.getCount()), 0.5, 2.5);
}

public void exit() {
  if (nagrywanie) zatrzymajNagrywanie();
  rozlacz();
  super.exit();
}
