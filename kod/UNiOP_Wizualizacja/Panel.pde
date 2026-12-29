// =============================================================================
// Panel.pde - tabela danych po prawej stronie: pomiar, metoda E, metoda M, porownanie
// =============================================================================

float rh = 22;                 // wysokosc wiersza (dopasowywana do wysokosci okna)
PFont fPW, fPT;                // czcionki wartosci i opisow w panelu (mniejsze w malym oknie)
final float NAGL = 14;         // stala czesc naglowka sekcji (odstepy)

// Liczba wierszy kazdej sekcji (naglowek = 1 wiersz)
final float W_POMIAR = 1 + 0.6 + 5;
final float W_EULER = 1 + 3 + 3.1;
final float W_KWAT = 1 + 4 + 3.15;
final float W_POROWN = 1 + 1.3 + 3;

void rysujPanel(float x, float y, float w, float h, Probka p) {
  float odst = 10;
  float stale = 4 * (NAGL + 8) + 3 * odst;
  rh = constrain((h - stale) / (W_POMIAR + W_EULER + W_KWAT + W_POROWN), 15, 24);
  boolean ciasno = rh < 19.5 || w < 450;
  fPW = ciasno ? fWartoscMaly : fWartosc;
  fPT = ciasno ? fMaly : fTekst;
  float yy = y;
  yy = sekcjaPomiar(x, yy, w, NAGL + 8 + W_POMIAR * rh, p) + odst;
  yy = sekcjaEuler(x, yy, w, NAGL + 8 + W_EULER * rh, p) + odst;
  yy = sekcjaKwaternion(x, yy, w, NAGL + 8 + W_KWAT * rh, p) + odst;
  sekcjaPorownanie(x, yy, w, max(NAGL + 8 + W_POROWN * rh, y + h - yy), p);
}

// Naglowek sekcji z kolorowym paskiem; zwraca y pierwszego wiersza
float naglowekSekcji(float x, float y, float w, float h, String tytul, String podtytul, int akcent) {
  karta(x, y, w, h);
  noStroke();
  fill(akcent);
  rect(x, y + 10, 4, rh, 2);
  textAlign(LEFT, CENTER);
  textFont(fNaglowek);
  fill(motyw.tekst);
  text(tytul, x + 16, y + 10 + rh / 2 - 1);
  float tw = textWidth(tytul);
  if (podtytul.length() > 0) {
    textFont(fMaly);
    fill(motyw.tekst2);
    text(obetnij(podtytul, w - tw - 40), x + 16 + tw + 10, y + 10 + rh / 2);
  }
  return y + NAGL + rh;
}

float textWidthF(PFont f, String t) {
  textFont(f);
  return textWidth(t);
}

// Wiersz: etykieta, 3 wartosci w kolumnach, jednostka
void wierszTrzy(float x, float y, float w, String etyk, float[] v, int miejsca, String jedn, int kol) {
  textAlign(LEFT, CENTER);
  textFont(fPT);
  fill(motyw.tekst2);
  text(etyk, x + 16, y + rh / 2);
  float kx = x + w * 0.36, kw = (w * 0.64 - 64) / 3;
  textFont(fPW);
  textAlign(RIGHT, CENTER);
  fill(kol);
  for (int i = 0; i < 3; i++) text(v == null ? "—" : liczbaZnak(v[i], miejsca), kx + kw * (i + 1), y + rh / 2);
  textFont(fMaly);
  textAlign(LEFT, CENTER);
  fill(motyw.tekst3);
  text(jedn, x + w - 52, y + rh / 2);
}

float sekcjaPomiar(float x, float y, float w, float h, Probka p) {
  float yy = naglowekSekcji(x, y, w, h, "POMIAR PO KALIBRACJI", "wejście obu metod [A2]–[A5]", motyw.tekst2);
  textFont(fMaly);
  textAlign(RIGHT, CENTER);
  fill(motyw.tekst3);
  float kx = x + w * 0.36, kw = (w * 0.64 - 64) / 3;
  String[] ko = {"x", "y", "z"};
  for (int i = 0; i < 3; i++) text(ko[i], kx + kw * (i + 1), yy + rh * 0.3);
  yy += rh * 0.6;
  wierszTrzy(x, yy, w, "przyspieszenie a", p != null ? p.a : null, 2, "m/s²", motyw.tekst);
  yy += rh;
  float[] wd = null, wr = null;
  if (p != null) {
    wd = new float[] {degrees(p.w[0]), degrees(p.w[1]), degrees(p.w[2])};
    wr = p.w;
  }
  wierszTrzy(x, yy, w, "prędkość kątowa ω", wd, 2, "°/s", motyw.tekst);
  yy += rh;
  wierszTrzy(x, yy, w, "", wr, 4, "rad/s", motyw.tekst2);
  yy += rh;
  // |a|/g i znacznik k_a
  textAlign(LEFT, CENTER);
  textFont(fPT);
  fill(motyw.tekst2);
  text("|a| / g0", x + 16, yy + rh / 2);
  textFont(fPW);
  fill(motyw.tekst);
  text(p != null ? liczba(p.v[V_NA], 3) : "—", x + 90, yy + rh / 2);
  if (p != null) {
    String t = p.ka ? "k_a = 1: korekcja z akcelerometru" : "k_a = 0: korekcja pominięta (|a| poza 0,8–1,2 g)";
    int kol = p.ka ? motyw.ok : motyw.uwaga;
    textFont(fMaly);
    t = obetnij(t, w - 180);
    float tw = textWidth(t) + 16;
    noStroke();
    fill(zAlfa(kol, 40));
    rect(x + w - tw - 14, yy + 2, tw, rh - 4, (rh - 4) / 2);
    fill(kol);
    textAlign(CENTER, CENTER);
    text(t, x + w - tw / 2 - 14, yy + rh / 2 - 1);
  }
  yy += rh;
  textAlign(LEFT, CENTER);
  textFont(fMaly);
  fill(motyw.tekst2);
  String info = "Δt = " + (p != null ? liczba(p.dt * 1000, 2) + " ms" : "—")
    + "    f = " + liczba(czestotliwosc, 1) + " Hz"
    + "    próbki: " + probkiSesji
    + (luki > 0 ? "    utracone wiersze: " + luki : "")
    + (nasyconePlytki > 0 ? "    nasycenia czujnika: " + (long) nasyconePlytki : "")
    + (maksPrzerwaPlytki > 30 ? "    maks. przerwa: " + liczba(maksPrzerwaPlytki, 0) + " ms" : "")
    + (restartyImuPlytki > 0 ? "    restarty IMU: " + restartyImuPlytki : "");
  text(obetnij(info, w - 32), x + 16, yy + rh / 2);
  return y + h;
}

float sekcjaEuler(float x, float y, float w, float h, Probka p) {
  String a = Float.isNaN(alfaPlytki) ? "filtr komplementarny" : "filtr komplementarny · α = " + liczba(alfaPlytki, 2);
  float yy = naglowekSekcji(x, y, w, h, "METODA E · kąty Eulera Z-Y-X", a, motyw.metodaE);
  String[] sym = {"φ", "θ", "ψ"};
  String[] naz = {"przechylenie", "pochylenie", "odchylenie"};
  int[] kol = {motyw.osX, motyw.osY, motyw.osZ};
  float[] zakres = {180, 90, 180};
  for (int i = 0; i < 3; i++) {
    float v = p != null ? p.v[V_PHI_E + i] : Float.NaN;
    textAlign(LEFT, CENTER);
    textFont(fNaglowek);
    fill(kol[i]);
    text(sym[i], x + 16, yy + rh / 2);
    textFont(fPT);
    fill(motyw.tekst2);
    text(naz[i], x + 36, yy + rh / 2);
    textFont(fPW);
    textAlign(RIGHT, CENTER);
    fill(motyw.tekst);
    text(Float.isNaN(v) ? "—" : liczbaZnak(v, 2) + "°", x + w * 0.58, yy + rh / 2);
    if (!Float.isNaN(v)) pasekWartosci(x + w * 0.62, yy + rh / 2 - 3, w * 0.38 - 18, 6, v, -zakres[i], zakres[i], zAlfa(kol[i], 210));
    yy += rh;
  }
  // uwarunkowanie kinematyki: tg(theta) i 1/cos(theta) mnoza bledy pomiaru w dphi/dt i dpsi/dt
  float wz = p != null ? min(p.v[V_WAMP], 1000) : 1;
  float tg = p != null ? min(abs(tan(p.eE[1])), 1000) : 0;
  int kolW = wz < 2 ? motyw.ok : (wz < 10 ? motyw.uwaga : motyw.blad);
  yy += rh * 0.1;
  textAlign(LEFT, CENTER);
  textFont(fMaly);
  fill(motyw.tekst2);
  String ue = "uwarunkowanie [E3]:  1/cos θ =";
  text(ue, x + 16, yy + rh / 2);
  float xu = x + 16 + textWidth(ue) + 6;
  textFont(fPW);
  fill(kolW);
  text(p != null ? liczba(wz, 2) : "—", xu, yy + rh / 2);
  textFont(fMaly);
  fill(motyw.tekst2);
  textAlign(RIGHT, CENTER);
  text("|tg θ| = " + (p != null ? liczba(tg, 2) : "—"), x + w - 16, yy + rh / 2);
  yy += rh;
  // skala logarytmiczna 1 ... 1000
  float gx = x + 16, gw = w - 32, gy = yy + rh * 0.3;
  noStroke();
  fill(motyw.kartaJasna);
  rect(gx, gy, gw, 7, 3.5);
  float t = constrain(log(max(wz, 1)) / log(1000), 0, 1);
  fill(kolW);
  rect(gx, gy, max(7, gw * t), 7, 3.5);
  textFont(fMaly);
  fill(motyw.tekst3);
  String[] et = {"×1", "×10", "×100", "×1000"};
  for (int i = 0; i < 4; i++) {
    textAlign(i == 0 ? LEFT : (i == 3 ? RIGHT : CENTER), TOP);
    text(et[i], gx + gw * i / 3.0, gy + 9);
  }
  yy += rh;
  textFont(fMaly);
  fill(wz >= 10 ? motyw.blad : motyw.tekst3);
  textAlign(LEFT, CENTER);
  String opis = wz >= 10 ? "θ ≈ ±90°: błędy żyroskopu ×" + liczba(wz, 0) + " w dφ/dt i dψ/dt – blokada przegubów"
              : "czynniki tg θ (w dφ/dt) i 1/cos θ (w dψ/dt) rosną przy θ → ±90°";
  text(obetnij(opis, w - 32), x + 16, yy + rh * 0.55);
  return y + h;
}

float sekcjaKwaternion(float x, float y, float w, float h, Probka p) {
  String b = Float.isNaN(betaPlytki) ? "filtr Madgwicka 6DOF" : "filtr Madgwicka 6DOF · β = " + liczba(betaPlytki, 2) + " rad/s";
  float yy = naglowekSekcji(x, y, w, h, "METODA M · kwaternion", b, motyw.metodaM);
  String[] naz = {"q0", "q1", "q2", "q3"};
  String[] opis = {"część skalarna", "i", "j", "k"};
  for (int i = 0; i < 4; i++) {
    float v = p != null ? p.qM[i] : Float.NaN;
    textAlign(LEFT, CENTER);
    textFont(fNaglowek);
    fill(motyw.metodaM);
    text(naz[i], x + 16, yy + rh / 2);
    textFont(fPT);
    fill(motyw.tekst2);
    text(opis[i], x + 44, yy + rh / 2);
    textFont(fPW);
    textAlign(RIGHT, CENTER);
    fill(motyw.tekst);
    text(Float.isNaN(v) ? "—" : liczbaZnak(v, 5), x + w * 0.58, yy + rh / 2);
    if (!Float.isNaN(v)) pasekWartosci(x + w * 0.62, yy + rh / 2 - 3, w * 0.38 - 18, 6, v, -1, 1, zAlfa(motyw.metodaM, 210));
    yy += rh;
  }
  yy += rh * 0.15;
  textAlign(LEFT, CENTER);
  textFont(fMaly);
  fill(motyw.tekst2);
  text(obetnij("|q| = " + (p != null ? liczba(normaKw(p.qM), 6) : "—") + "   (normalizacja po każdym kroku [M9])", w - 32), x + 16, yy + rh / 2);
  yy += rh;
  float[] oa = p != null ? kwOsKat(p.qM) : null;
  textFont(fMaly);
  fill(motyw.tekst2);
  text("jeden obrót:", x + 16, yy + rh / 2);
  float xo = x + 16 + textWidth("jeden obrót:") + 8;
  textFont(fPT);
  fill(motyw.akcent);
  String osk = oa == null ? "—" : "α = " + liczba(degrees(oa[0]), 1) + "° wokół n = [" + liczba(oa[1], 2) + "; " + liczba(oa[2], 2) + "; " + liczba(oa[3], 2) + "]";
  text(obetnij(osk, x + w - 16 - xo), xo, yy + rh / 2);
  yy += rh;
  textFont(fMaly);
  fill(motyw.tekst2);
  textAlign(LEFT, CENTER);
  text("kąty z q [M10]:", x + 16, yy + rh / 2);
  textFont(fPW);
  textAlign(RIGHT, CENTER);
  String[] sym = {"φ ", "θ ", "ψ "};
  int[] kol = {motyw.osX, motyw.osY, motyw.osZ};
  float kx = x + 16 + textWidthF(fMaly, "kąty z q [M10]:") + 4, kw = (x + w - 16 - kx) / 3;
  textFont(fPW);
  for (int i = 0; i < 3; i++) {
    fill(kol[i]);
    text(p != null ? sym[i] + liczbaZnak(p.v[V_PHI_M + i], 1) + "°" : "—", kx + kw * (i + 1), yy + rh / 2);
  }
  return y + h;
}

void sekcjaPorownanie(float x, float y, float w, float h, Probka p) {
  float yy = naglowekSekcji(x, y, w, h, "PORÓWNANIE E ↔ M", "te same dane, Δt i k_a", motyw.akcent);
  float e = p != null ? p.v[V_E_EM] : Float.NaN;
  int kolE = Float.isNaN(e) ? motyw.tekst2 : (e < 1 ? motyw.ok : (e < 5 ? motyw.uwaga : motyw.blad));
  textAlign(LEFT, CENTER);
  textFont(fPT);
  fill(motyw.tekst2);
  String et = "kąt między orientacjami E i M:";
  text(et, x + 16, yy + rh * 0.65);
  float xe = x + 16 + textWidth(et) + 10;
  textFont(fMonoDuzy);
  fill(kolE);
  text(Float.isNaN(e) ? "—" : liczba(e, 2) + "°", xe, yy + rh * 0.62);
  yy += rh * 1.3;
  textFont(fMaly);
  textAlign(LEFT, CENTER);
  if (p != null && p.qR != null) {
    fill(motyw.tekst2);
    String eb = "błąd względem prawdy (symulacja):";
    text(eb, x + 16, yy + rh / 2);
    float bx = x + 16 + textWidth(eb) + 10;
    textFont(fPW);
    fill(motyw.metodaE);
    String sE = "E " + liczba(p.v[V_ERR_E], 2) + "°";
    text(sE, bx, yy + rh / 2);
    fill(motyw.metodaM);
    text("M " + liczba(p.v[V_ERR_M], 2) + "°", bx + textWidth(sE) + 18, yy + rh / 2);
    yy += rh;
  }
  textFont(fMaly);
  fill(motyw.tekst2);
  String czas;
  if (p != null && p.cE > 0 && p.cM > 0) {
    float[] sr = sredniCzasIteracji();
    czas = "czas iteracji (DWT, średnia 100 próbek):  E " + liczba(sr[0], 1) + " µs   M " + liczba(sr[1], 1) + " µs";
  } else {
    czas = "czas iteracji: brak w danych (licznik DWT działa tylko na płytce)";
  }
  text(obetnij(czas, w - 32), x + 16, yy + rh / 2);
  yy += rh;
  float procKa = udzialBezKorekcji();
  text(obetnij("próbki z k_a = 0 w oknie wykresu: " + liczba(procKa, 1) + " %", w - 32), x + 16, yy + rh / 2);
}

// Srednie cykle z ostatnich 100 probek -> mikrosekundy (zegar 64 MHz)
float[] sredniCzasIteracji() {
  int n = 0;
  float sE = 0, sM = 0;
  for (int i = hist.n - 1; i >= 0 && n < 100; i--, n++) {
    Probka q = hist.get(i);
    sE += q.cE;
    sM += q.cM;
  }
  if (n == 0) return new float[] {0, 0};
  return new float[] {sE / n / 64.0, sM / n / 64.0};
}

float udzialBezKorekcji() {
  Probka ost = widocznaProbka();
  if (hist.n == 0 || ost == null) return 0;
  int i0 = hist.indeksOd(ost.t - oknoWykresu), i1 = hist.indeksOd(ost.t + 1e-6);
  int n = 0, b = 0;
  for (int i = i0; i < i1; i++, n++) if (!hist.get(i).ka) b++;
  return n > 0 ? 100.0 * b / n : 0;
}
