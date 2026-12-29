// =============================================================================
// Wykresy.pde - przebiegi czasowe (ostatnie 10/20/40 s)
// =============================================================================
// Szare pasy - probki, w ktorych korekcja z akcelerometru byla pominieta (k_a = 0),
// tak jak na wykresach w raporcie. Katy phi i psi sa zawijane do (-180, 180] -
// skoki o 360 st. to zawiniecie, a nie blad (linia jest wtedy przerywana).

float oknoWykresu = 20;   // [s]

class Seria {
  String nazwa;
  int pole, kol;
  boolean zawijanie, przerywana;
  Seria(String nazwa, int pole, int kol, boolean zawijanie, boolean przerywana) {
    this.nazwa = nazwa; this.pole = pole; this.kol = kol; this.zawijanie = zawijanie; this.przerywana = przerywana;
  }
}

Probka widocznaProbka() {
  return pauza && zamrozona != null ? zamrozona : biezaca;
}

// Wykres jednej lub kilku wielkosci. yMin == yMax -> zakres automatyczny od 0.
void wykres(float x, float y, float w, float h, String tytul, String jedn, float yMin, float yMax, float krokY, Seria[] serie) {
  karta(x, y, w, h);
  // legenda (od prawej), potem tytul skrocony do wolnego miejsca
  textFont(fMaly);
  float lx = x + w - 12;
  for (int i = serie.length - 1; i >= 0; i--) {
    float tw = textWidth(serie[i].nazwa);
    lx -= tw;
    fill(motyw.tekst2);
    textAlign(LEFT, TOP);
    text(serie[i].nazwa, lx, y + 11);
    lx -= 20;
    stroke(serie[i].kol);
    strokeWeight(2.5);
    line(lx, y + 19, lx + 14, y + 19);
    lx -= 12;
  }
  textAlign(LEFT, TOP);
  textFont(fNaglowek);
  fill(motyw.tekst);
  text(obetnij(tytul + (jedn.length() > 0 ? "  [" + jedn + "]" : ""), lx - x - 20), x + 14, y + 9);
  float px = x + 46, py = y + 34, pw = w - 58, ph = h - 56;
  Probka ost = widocznaProbka();
  if (ost == null || ph < 20) {
    textAlign(CENTER, CENTER);
    textFont(fMaly);
    fill(motyw.tekst3);
    text("brak danych", x + w / 2, y + h / 2 + 8);
    return;
  }
  double tK = ost.t, tP = tK - oknoWykresu;
  int i0 = max(0, hist.indeksOd(tP) - 1), i1 = hist.indeksOd(tK + 1e-6);

  // zakres automatyczny (bledy, kat E-M)
  if (yMax <= yMin) {
    float m = 0;
    for (int i = i0; i < i1; i++) for (Seria s : serie) {
      float v = hist.get(i).v[s.pole];
      if (!Float.isNaN(v)) m = max(m, v);
    }
    yMin = 0;
    float[] skale = {1, 2, 5, 10, 20, 50, 100, 200};
    float[] kroki = {0.25, 0.5, 1, 2, 5, 10, 25, 50};
    yMax = 200;
    krokY = 50;
    for (int i = 0; i < skale.length; i++) if (m * 1.15 <= skale[i]) { yMax = skale[i]; krokY = kroki[i]; break; }
  }

  // pasy k_a = 0
  noStroke();
  fill(zAlfa(motyw.tekst3, jasny ? 40 : 45));
  int start = -1;
  for (int i = i0; i <= i1; i++) {
    boolean bez = i < i1 && !hist.get(i).ka;
    if (bez && start < 0) start = i;
    if (!bez && start >= 0) {
      float xa = map((float) (hist.get(start).t - tP), 0, oknoWykresu, px, px + pw);
      float xb = map((float) (hist.get(i - 1).t - tP), 0, oknoWykresu, px, px + pw);
      xa = constrain(xa, px, px + pw);
      rect(xa, py, max(1, xb - xa), ph);
      start = -1;
    }
  }

  // siatka i opisy osi
  textFont(fMaly);
  strokeWeight(1);
  for (float v = yMin; v <= yMax + 1e-4; v += krokY) {
    float yy = map(v, yMin, yMax, py + ph, py);
    stroke(abs(v) < 1e-6 ? motyw.ramka : motyw.siatka);
    line(px, yy, px + pw, yy);
    fill(motyw.tekst3);
    textAlign(RIGHT, CENTER);
    text(liczba(v, krokY < 0.3 ? 2 : (krokY < 1 ? 1 : 0)), px - 6, yy);
  }
  textAlign(CENTER, TOP);
  for (int s = 0; s <= (int) oknoWykresu; s += (oknoWykresu > 20 ? 10 : 5)) {
    float xx = map(s, 0, oknoWykresu, px + pw, px);
    stroke(motyw.siatka);
    line(xx, py + ph, xx, py + ph + 4);
    fill(motyw.tekst3);
    text(s == 0 ? "teraz" : "−" + s + " s", xx, py + ph + 6);
  }

  // przebiegi
  noFill();
  int krok = max(1, (i1 - i0) / max(1, (int) (pw * 1.5)));
  for (Seria s : serie) {
    stroke(s.kol);
    strokeWeight(s.przerywana ? 1.4 : 1.8);
    boolean otwarty = false;
    float pv = Float.NaN;
    int licz = 0;
    for (int i = i0; i < i1; i += krok) {
      Probka q = hist.get(i);
      float v = q.v[s.pole];
      boolean przerwa = Float.isNaN(v) || (s.zawijanie && !Float.isNaN(pv) && abs(v - pv) > 180);
      if (otwarty && przerwa) { endShape(); otwarty = false; }
      if (!Float.isNaN(v)) {
        if (s.przerywana && (licz++ / 3) % 2 == 1) {
          if (otwarty) { endShape(); otwarty = false; }
        } else {
          if (!otwarty) { beginShape(); otwarty = true; }
          float xx = map((float) (q.t - tP), 0, oknoWykresu, px, px + pw);
          float yy = map(constrain(v, yMin - (yMax - yMin) * 0.02, yMax + (yMax - yMin) * 0.02), yMin, yMax, py + ph, py);
          vertex(constrain(xx, px, px + pw), yy);
        }
      }
      pv = v;
    }
    if (otwarty) endShape();
  }
}

// Zestaw wykresow zaleznie od widoku
void rysujWykresy(float x, float y, float w, float h) {
  float odst = 12;
  if (widok == WIDOK_EULER) {
    float ww = (w - 2 * odst) / 3;
    wykres(x, y, ww, h, "przechylenie φ", "°", -180, 180, 90, new Seria[] {
      new Seria("E", V_PHI_E, motyw.metodaE, true, false), new Seria("M (z q)", V_PHI_M, motyw.metodaM, true, true)});
    wykres(x + ww + odst, y, ww, h, "pochylenie θ", "°", -90, 90, 45, new Seria[] {
      new Seria("E", V_THETA_E, motyw.metodaE, false, false), new Seria("M (z q)", V_THETA_M, motyw.metodaM, false, true)});
    wykres(x + 2 * (ww + odst), y, ww, h, "odchylenie ψ", "°", -180, 180, 90, new Seria[] {
      new Seria("E", V_PSI_E, motyw.metodaE, true, false), new Seria("M (z q)", V_PSI_M, motyw.metodaM, true, true)});
  } else if (widok == WIDOK_KWATERNION) {
    float w1 = (w - odst) * 0.64, w2 = w - odst - w1;
    wykres(x, y, w1, h, "składowe q metody M – płynne w każdej orientacji", "", -1, 1, 0.5, new Seria[] {
      new Seria("q0", V_Q0, motyw.tekst, false, false), new Seria("q1", V_Q1, motyw.osX, false, false),
      new Seria("q2", V_Q2, motyw.osY, false, false), new Seria("q3", V_Q3, motyw.osZ, false, false)});
    rysujWykresBledu(x + w1 + odst, y, w2, h);
  } else {
    float ww = (w - 2 * odst) / 3;
    wykres(x, y, ww, h, "pochylenie θ", "°", -90, 90, 45, new Seria[] {
      new Seria("E", V_THETA_E, motyw.metodaE, false, false), new Seria("M (z q)", V_THETA_M, motyw.metodaM, false, true)});
    wykres(x + ww + odst, y, ww, h, "odchylenie ψ", "°", -180, 180, 90, new Seria[] {
      new Seria("E", V_PSI_E, motyw.metodaE, true, false), new Seria("M (z q)", V_PSI_M, motyw.metodaM, true, true)});
    rysujWykresBledu(x + 2 * (ww + odst), y, ww, h);
  }
}

void rysujWykresBledu(float x, float y, float w, float h) {
  Probka p = widocznaProbka();
  if (p != null && p.qR != null) {
    wykres(x, y, w, h, "błąd względem prawdy", "°", 0, 0, 1, new Seria[] {
      new Seria("E", V_ERR_E, motyw.metodaE, false, false), new Seria("M", V_ERR_M, motyw.metodaM, false, false)});
  } else {
    wykres(x, y, w, h, "kąt między E i M", "°", 0, 0, 1, new Seria[] {
      new Seria("e(E, M)", V_E_EM, motyw.akcent, false, false)});
  }
}
