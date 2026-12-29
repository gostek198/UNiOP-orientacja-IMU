// =============================================================================
// Styl.pde - kolory (motyw ciemny i jasny), czcionki i proste elementy rysunku
// =============================================================================
// Kolory metod sa takie same jak na wykresach w raporcie (Python):
// metoda E - niebieski, metoda M - pomaranczowy. Osie: X - czerwony, Y - zielony, Z - niebieski.

class Motyw {
  int tlo, tlo3D, karta, kartaJasna, ramka, tekst, tekst2, tekst3, siatka;
  int metodaE, metodaM, prawda, osX, osY, osZ, ok, uwaga, blad, akcent, pcb, pcbKrawedz;
}

Motyw motyw;
Motyw motywCiemny, motywJasny;
boolean jasny = false;

PFont fTytul, fNaglowek, fTekst, fMaly, fMono, fMonoDuzy, fDuzy, fWartosc, fWartoscMaly;

void przygotujMotywy() {
  motywCiemny = new Motyw();
  Motyw m = motywCiemny;
  m.tlo = color(13, 17, 23);
  m.tlo3D = color(17, 22, 30);
  m.karta = color(22, 27, 34);
  m.kartaJasna = color(30, 36, 45);
  m.ramka = color(48, 54, 61);
  m.tekst = color(230, 237, 243);
  m.tekst2 = color(150, 160, 172);
  m.tekst3 = color(105, 114, 125);
  m.siatka = color(44, 52, 62);
  m.metodaE = color(77, 148, 255);
  m.metodaM = color(255, 140, 66);
  m.prawda = color(210, 215, 222);
  m.osX = color(240, 82, 82);
  m.osY = color(80, 200, 120);
  m.osZ = color(64, 156, 255);
  m.ok = color(63, 185, 80);
  m.uwaga = color(242, 180, 41);
  m.blad = color(248, 81, 73);
  m.akcent = color(176, 132, 255);
  m.pcb = color(28, 44, 70);
  m.pcbKrawedz = color(70, 96, 130);

  motywJasny = new Motyw();
  m = motywJasny;
  m.tlo = color(242, 244, 247);
  m.tlo3D = color(250, 251, 253);
  m.karta = color(255, 255, 255);
  m.kartaJasna = color(246, 248, 250);
  m.ramka = color(208, 215, 222);
  m.tekst = color(31, 35, 40);
  m.tekst2 = color(87, 96, 106);
  m.tekst3 = color(140, 149, 159);
  m.siatka = color(222, 227, 233);
  m.metodaE = color(31, 111, 235);
  m.metodaM = color(232, 89, 12);
  m.prawda = color(110, 118, 129);
  m.osX = color(218, 54, 51);
  m.osY = color(26, 150, 70);
  m.osZ = color(31, 111, 235);
  m.ok = color(26, 127, 55);
  m.uwaga = color(191, 135, 0);
  m.blad = color(207, 34, 46);
  m.akcent = color(130, 80, 223);
  m.pcb = color(36, 58, 92);
  m.pcbKrawedz = color(90, 116, 150);

  motyw = jasny ? motywJasny : motywCiemny;
}

// Pierwsza dostepna czcionka z listy (Windows / macOS / Linux / zastepcza Javy).
String wybierzCzcionke(String[] preferowane, String zastepcza) {
  String[] dostepne = PFont.list();
  for (String p : preferowane) {
    for (String d : dostepne) {
      if (d.equalsIgnoreCase(p)) return d;
    }
  }
  return zastepcza;
}

void przygotujCzcionki() {
  String sans = wybierzCzcionke(new String[] {"Segoe UI", "Helvetica Neue", "Inter", "Arial", "DejaVu Sans", "Liberation Sans"}, "SansSerif");
  String bold = wybierzCzcionke(new String[] {"Segoe UI Semibold", "Segoe UI Bold", "Helvetica Neue Bold", "Arial Bold", "DejaVu Sans Bold", "Liberation Sans Bold"}, "SansSerif.bold");
  String mono = wybierzCzcionke(new String[] {"Consolas", "Menlo", "JetBrains Mono", "DejaVu Sans Mono", "Liberation Mono", "Courier New"}, "Monospaced");
  fTytul = createFont(bold, 19, true);
  fNaglowek = createFont(bold, 14, true);
  fDuzy = createFont(bold, 24, true);
  fTekst = createFont(sans, 14, true);
  fMaly = createFont(sans, 12, true);
  fMono = createFont(mono, 14, true);
  fMonoDuzy = createFont(mono, 20, true);
  fWartosc = createFont(mono, 15, true);
  fWartoscMaly = createFont(mono, 12, true);
}

// --- liczby w polskim zapisie (przecinek dziesietny), bez "-0,00"
java.util.Locale PL = new java.util.Locale("pl", "PL");

String liczba(float v, int miejsca) {
  if (Float.isNaN(v) || Float.isInfinite(v)) return "—";
  String s = String.format(PL, "%." + miejsca + "f", v);
  if (s.startsWith("-")) {
    boolean zero = true;
    for (int i = 1; i < s.length(); i++) {
      char c = s.charAt(i);
      if (c >= '1' && c <= '9') { zero = false; break; }
    }
    if (zero) s = s.substring(1);
  }
  return s;
}

// liczba ze znakiem (+/-), wyrownana: "+12,34" / "-0,50" / " 0,00"
String liczbaZnak(float v, int miejsca) {
  String s = liczba(v, miejsca);
  if (s.startsWith("-") || s.equals("—")) return s;
  boolean zero = true;
  for (int i = 0; i < s.length(); i++) {
    char c = s.charAt(i);
    if (c >= '1' && c <= '9') { zero = false; break; }
  }
  return (zero ? " " : "+") + s;
}

int zAlfa(int c, float a) {
  return color(red(c), green(c), blue(c), constrain(a, 0, 255));
}

int mieszaj(int a, int b, float t) {
  return lerpColor(a, b, constrain(t, 0, 1));
}

// Karta (zaokraglony prostokat z ramka)
void karta(float x, float y, float w, float h) {
  noStroke();
  fill(motyw.karta);
  rect(x, y, w, h, 10);
  noFill();
  stroke(motyw.ramka);
  strokeWeight(1);
  rect(x + 0.5, y + 0.5, w - 1, h - 1, 10);
}

// Pigulka z tekstem (przyciski trybow, stan polaczenia). Zwraca szerokosc.
float pigulka(float x, float y, String t, int kolTla, int kolTekstu, PFont f, boolean obrys, int kolObrysu) {
  textFont(f);
  float w = textWidth(t) + 26;
  float h = 30;
  noStroke();
  fill(kolTla);
  rect(x, y, w, h, 15);
  if (obrys) {
    noFill();
    stroke(kolObrysu);
    strokeWeight(1.5);
    rect(x + 0.75, y + 0.75, w - 1.5, h - 1.5, 15);
  }
  fill(kolTekstu);
  textAlign(CENTER, CENTER);
  text(t, x + w / 2, y + h / 2 - 1);
  return w;
}

// Pasek wartosci wzgledem zera: [min, max], wypelnienie od zera do wartosci.
void pasekWartosci(float x, float y, float w, float h, float v, float vMin, float vMax, int kol) {
  noStroke();
  fill(motyw.kartaJasna);
  rect(x, y, w, h, h / 2);
  float x0 = map(constrain(0, vMin, vMax), vMin, vMax, x, x + w);
  float x1 = map(constrain(v, vMin, vMax), vMin, vMax, x, x + w);
  fill(kol);
  if (abs(x1 - x0) > 0.5) rect(min(x0, x1), y, abs(x1 - x0), h, h / 2);
  stroke(motyw.tekst3);
  strokeWeight(1);
  line(x0, y - 2, x0, y + h + 2);
}

// Skraca tekst (z wielokropkiem) do szerokosci maxW w biezacej czcionce
String obetnij(String t, float maxW) {
  if (textWidth(t) <= maxW) return t;
  while (t.length() > 3 && textWidth(t + "…") > maxW) t = t.substring(0, t.length() - 1);
  return t + "…";
}

// Tekst z mala etykieta nad nim (np. "phi" + wartosc)
void etykietaWartosc(float x, float y, String etyk, String wart, int kolWart, PFont fw) {
  textAlign(LEFT, TOP);
  textFont(fMaly);
  fill(motyw.tekst2);
  text(etyk, x, y);
  textFont(fw);
  fill(kolWart);
  text(wart, x, y + 15);
}
