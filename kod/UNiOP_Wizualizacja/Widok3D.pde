// =============================================================================
// Widok3D.pde - scena 3D: model plytki, przeguby kardana (katy Eulera),
// os i kat obrotu (kwaternion), duchy innych orientacji
// =============================================================================
// Geometria w milimetrach. Model plytki rysowany jest w ukladzie ciala (x - w strone USB-C,
// y - w lewo, z - w gore, rys. 2 raportu), a nastepnie przeksztalcany macierza
//     M = V * R,
// gdzie R - macierz obrotu cialo -> uklad odniesienia (z metody E lub M),
//       V - stale przejscie: uklad odniesienia (X przod, Y lewo, Z gora) -> ekran Processing,
//           zalezne tylko od polozenia kamery (azymut, elewacja - przeciaganie mysza).
// Dzieki temu obroty na ekranie sa dokladnie obrotami z obliczen (bez zamiany osi).

final int METODA_E = 0, METODA_M = 1;

// Kamera: azymut liczony od osi X w strone Y. Domyslnie widok "zza plytki" (od strony
// przeciwnej do USB-C) - tak, jak zwykle trzyma sie plytke z kablem skierowanym od siebie.
// Klawisz V przelacza widoki ustawione na stale, mysz - dowolny.
float kamAz = -142, kamEl = 22, kamZoom = 1.0;
final float[][] WIDOKI_KAMERY = {{-142, 22}, {-38, 22}, {90, 18}, {-90, 18}, {-142, 80}};
final String[] NAZWY_WIDOKOW = {"zza płytki (USB-C od Ciebie)", "z przodu (USB-C do Ciebie)",
                                "z lewego boku", "z prawego boku", "z góry"};
int nrWidokuKamery = 0;

// V: wiersze = kierunki ekranu (w prawo, w dol, do widza) w ukladzie odniesienia
float[] macierzWidoku() {
  float az = radians(kamAz), el = radians(kamEl);
  float[] d = {cos(el) * cos(az), cos(el) * sin(az), sin(el)};        // do widza
  float nr = sqrt(d[0] * d[0] + d[1] * d[1]);
  float[] r = {-d[1] / nr, d[0] / nr, 0};                              // w prawo = Z x d
  float[] u = {d[1] * r[2] - d[2] * r[1], d[2] * r[0] - d[0] * r[2], d[0] * r[1] - d[1] * r[0]};
  return new float[] {r[0], r[1], r[2], -u[0], -u[1], -u[2], d[0], d[1], d[2]};
}

class Etykieta {
  float x, y;
  String t;
  int kol;
  boolean duza;
  Etykieta(float x, float y, String t, int kol, boolean duza) {
    this.x = x; this.y = y; this.t = t; this.kol = kol; this.duza = duza;
  }
}

class Widok3D {
  PGraphics g;
  ArrayList<Etykieta> etykiety = new ArrayList<Etykieta>();
  float[] V;
  final float R_WEW = 17, R_SROD = 21, R_ZEWN = 25, R_RURKA = 0.55, Z_PODLOGI = -31;

  void przygotuj(int w, int h) {
    if (g == null || g.width != w || g.height != h) {
      g = createGraphics(max(w, 50), max(h, 50), P3D);
      g.smooth(4);                      // 4x MSAA - obslugiwane przez wiekszosc kart (8x nie zawsze)
    }
  }

  // ---------------------------------------------------------------------------
  void rysuj(int metoda, Probka p, boolean pierscienie, boolean osKat, boolean duchInnej, boolean pokazPrawde) {
    g.beginDraw();
    g.background(motyw.tlo3D);
    etykiety.clear();
    g.camera();
    g.perspective();
    g.ambientLight(jasny ? 120 : 85, jasny ? 120 : 88, jasny ? 125 : 98);
    g.directionalLight(jasny ? 140 : 175, jasny ? 140 : 172, jasny ? 135 : 165, -0.35, 0.75, -0.55);
    g.directionalLight(55, 60, 75, 0.6, -0.2, -0.5);
    g.translate(g.width / 2.0, g.height / 2.0 + g.height * 0.06, 0);
    float skala = min(g.width, g.height) / 96.0 * kamZoom;
    g.scale(skala);
    V = macierzWidoku();

    // --- uklad odniesienia: podloga z siatka i osie X, Y, Z
    g.pushMatrix();
    zastosuj(V);
    rysujPodloge(metoda == METODA_E && pierscienie);
    g.popMatrix();

    float[] qE = p != null ? p.qE : new float[] {1, 0, 0, 0};
    float[] qM = p != null ? p.qM : new float[] {1, 0, 0, 0};
    float[] RE = p != null ? mnoz3(mnoz3(rotZ(p.eE[2]), rotY(p.eE[1])), rotX(p.eE[0])) : jednostkowa();
    float[] RM = kwDoMacierz(qM);

    if (metoda == METODA_E) {
      float phi = p != null ? p.eE[0] : 0, theta = p != null ? p.eE[1] : 0, psi = p != null ? p.eE[2] : 0;
      if (pierscienie) rysujPrzeguby(phi, theta, psi);
      g.pushMatrix();
      zastosuj(mnoz3(V, RE));
      rysujPlytke(false, 0);
      rysujOsieCiala(true);
      g.popMatrix();
    } else {
      g.pushMatrix();
      zastosuj(mnoz3(V, RM));
      rysujPlytke(false, 0);
      rysujOsieCiala(true);
      g.popMatrix();
      if (osKat) rysujOsKat(qM);
    }

    // --- elementy polprzezroczyste (na koncu, bez zapisu glebokosci)
    g.hint(DISABLE_DEPTH_MASK);
    if (metoda == METODA_M && osKat) {
      g.pushMatrix();
      zastosuj(V);
      rysujPlytke(true, motyw.akcent);              // orientacja odniesienia (q = 1)
      g.popMatrix();
    }
    if (duchInnej && p != null) {
      g.pushMatrix();
      zastosuj(mnoz3(V, metoda == METODA_E ? RM : RE));
      rysujPlytke(true, metoda == METODA_E ? motyw.metodaM : motyw.metodaE);
      g.popMatrix();
    }
    if (pokazPrawde && p != null && p.qR != null) {
      g.pushMatrix();
      zastosuj(mnoz3(V, kwDoMacierz(p.qR)));
      rysujPlytke(true, motyw.prawda);
      dodajEtykiete(0, 0, 9, "prawda", motyw.prawda, false);
      g.popMatrix();
    }
    g.hint(ENABLE_DEPTH_MASK);

    // --- osie ukladu odniesienia w rogu widoku (obracaja sie razem z kamera)
    rysujGizmo();

    // --- etykiety 2D
    g.hint(DISABLE_DEPTH_TEST);
    g.noLights();
    g.camera();
    g.perspective();
    for (Etykieta e : etykiety) {
      g.textFont(e.duza ? fNaglowek : fMaly);
      g.textAlign(CENTER, CENTER);
      float tw = g.textWidth(e.t) + 10;
      g.noStroke();
      g.fill(zAlfa(motyw.tlo3D, 200));
      g.rect(e.x - tw / 2, e.y - 9, tw, 18, 5);
      g.fill(e.kol);
      g.text(e.t, e.x, e.y - 1);
    }
    g.hint(ENABLE_DEPTH_TEST);
    g.endDraw();
  }

  // Maly uklad X (przod), Y (lewo), Z (gora) w prawym dolnym rogu widoku
  void rysujGizmo() {
    g.hint(DISABLE_DEPTH_TEST);
    g.pushMatrix();
    g.resetMatrix();
    g.camera();
    g.translate(g.width - 78, g.height - 84, 0);
    g.scale(2.3);
    zastosuj(V);
    g.noStroke();
    strzalka(new float[] {0, 0, 0}, new float[] {17, 0, 0}, 1.1, motyw.osX);
    strzalka(new float[] {0, 0, 0}, new float[] {0, 17, 0}, 1.1, motyw.osY);
    strzalka(new float[] {0, 0, 0}, new float[] {0, 0, 17}, 1.1, motyw.osZ);
    dodajEtykiete(23, 0, 0, "X", motyw.osX, true);
    dodajEtykiete(0, 23, 0, "Y", motyw.osY, true);
    dodajEtykiete(0, 0, 23, "Z", motyw.osZ, true);
    g.popMatrix();
    if (g.width > 560) etykiety.add(new Etykieta(g.width - 78, g.height - 20, "X przód · Y lewo · Z góra", motyw.tekst2, false));
    g.hint(ENABLE_DEPTH_TEST);
  }

  void zastosuj(float[] M) {
    g.applyMatrix(M[0], M[1], M[2], 0, M[3], M[4], M[5], 0, M[6], M[7], M[8], 0, 0, 0, 0, 1);
  }

  void dodajEtykiete(float x, float y, float z, String t, int kol, boolean duza) {
    etykiety.add(new Etykieta(g.screenX(x, y, z), g.screenY(x, y, z), t, kol, duza));
  }

  // ---------------------------------------------------------------------------
  // Podloga z siatka (plaszczyzna XY ukladu odniesienia) i osie X, Y, Z
  void rysujPodloge(boolean podstawa) {
    float zf = Z_PODLOGI, L = 36;
    g.strokeWeight(1);
    g.stroke(motyw.siatka);
    for (float s = -L; s <= L + 0.01; s += 8) {
      g.line(s, -L, zf, s, L, zf);
      g.line(-L, s, zf, L, s, zf);
    }
    g.noStroke();
    if (podstawa) {                     // statyw przegubow kardana
      g.fill(jasny ? color(200, 205, 212) : color(70, 78, 90));
      cylinderAB(new float[] {0, 0, zf}, new float[] {0, 0, -R_ZEWN - 4.5}, 1.1, 16);
      g.pushMatrix();
      g.translate(0, 0, zf + 0.6);
      g.box(16, 16, 1.2);
      g.popMatrix();
    }
  }

  // ---------------------------------------------------------------------------
  // Przeguby kardana dla katow Z-Y-X: pierscien psi (wokol Z), theta (wokol y'),
  // phi (wokol x''). Przy |theta| -> 90 st. osie pierscieni phi i psi staja sie
  // rownolegle - blokada przegubow (gimbal lock): jeden stopien swobody znika.
  void rysujPrzeguby(float phi, float theta, float psi) {
    float[] Rz = rotZ(psi), Rzy = mnoz3(Rz, rotY(theta)), Rzyx = mnoz3(Rzy, rotX(phi));
    int kolStal = jasny ? color(185, 190, 198) : color(110, 118, 130);
    g.noStroke();

    // osie przegubu psi (stale, wzdluz Z ukladu odniesienia)
    g.pushMatrix();
    zastosuj(V);
    g.fill(kolStal);
    cylinderAB(new float[] {0, 0, R_ZEWN - 0.5}, new float[] {0, 0, R_ZEWN + 4.5}, 0.9, 12);
    cylinderAB(new float[] {0, 0, -R_ZEWN + 0.5}, new float[] {0, 0, -R_ZEWN - 4.5}, 0.9, 12);
    g.popMatrix();

    // pierscien zewnetrzny - odchylenie psi (obrot wokol Z)
    g.pushMatrix();
    zastosuj(mnoz3(V, Rz));
    g.fill(motyw.osZ);
    g.pushMatrix();
    g.rotateY(HALF_PI);                         // plaszczyzna yz
    torus(R_ZEWN, R_RURKA * 1.15, 72, 10);
    g.popMatrix();
    g.fill(kolStal);                            // osie przegubu theta (wzdluz y')
    cylinderAB(new float[] {0, R_SROD, 0}, new float[] {0, R_ZEWN, 0}, 0.75, 12);
    cylinderAB(new float[] {0, -R_SROD, 0}, new float[] {0, -R_ZEWN, 0}, 0.75, 12);
    dodajEtykiete(0, 0, R_ZEWN + 7.5, "ψ  (wokół Z)", motyw.osZ, false);
    g.popMatrix();

    // pierscien srodkowy - pochylenie theta (obrot wokol y')
    g.pushMatrix();
    zastosuj(mnoz3(V, Rzy));
    g.fill(motyw.osY);
    torus(R_SROD, R_RURKA, 64, 10);             // plaszczyzna x'y'
    g.fill(kolStal);                            // osie przegubu phi (wzdluz x'')
    cylinderAB(new float[] {R_WEW, 0, 0}, new float[] {R_SROD, 0, 0}, 0.65, 12);
    cylinderAB(new float[] {-R_WEW, 0, 0}, new float[] {-R_SROD, 0, 0}, 0.65, 12);
    dodajEtykiete(0, -R_SROD - 5, 0, "θ  (wokół y')", motyw.osY, false);
    g.popMatrix();

    // pierscien wewnetrzny - przechylenie phi (obrot wokol x'')
    g.pushMatrix();
    zastosuj(mnoz3(V, Rzyx));
    g.fill(motyw.osX);
    g.pushMatrix();
    g.rotateX(HALF_PI);                         // plaszczyzna x''z''
    torus(R_WEW, R_RURKA * 0.9, 56, 10);
    g.popMatrix();
    dodajEtykiete(0, 0, -R_WEW - 4, "φ  (wokół x'')", motyw.osX, false);
    g.popMatrix();

    // blokada przegubow: os x'' (obrot phi) prawie rownolegla do osi Z (obrot psi)
    float s = abs(sin(theta));
    if (s > sin(radians(65))) {
      float puls = 0.55 + 0.45 * sin(millis() * 0.008);
      float sila = map(s, sin(radians(65)), 1, 0.25, 1);
      int kol = zAlfa(motyw.uwaga, 255 * sila * puls);
      float[] ox = mnozWek(Rzyx, new float[] {1, 0, 0});
      g.pushMatrix();
      zastosuj(V);
      g.fill(kol);
      cylinderAB(new float[] {0, 0, -R_ZEWN - 8}, new float[] {0, 0, R_ZEWN + 8}, 0.35, 10);
      cylinderAB(new float[] {-ox[0] * (R_ZEWN + 8), -ox[1] * (R_ZEWN + 8), -ox[2] * (R_ZEWN + 8)},
                 new float[] {ox[0] * (R_ZEWN + 8), ox[1] * (R_ZEWN + 8), ox[2] * (R_ZEWN + 8)}, 0.35, 10);
      float kat = degrees(acos(constrain(s, 0, 1)));
      dodajEtykiete(0, 0, -R_ZEWN - 11, "oś φ ≈ oś ψ  (kąt " + liczba(kat, 1) + "°)", motyw.uwaga, true);
      g.popMatrix();
    }
  }

  // ---------------------------------------------------------------------------
  // Kwaternion jako jeden obrot: os n i kat alfa (q = [cos(a/2), n sin(a/2)])
  void rysujOsKat(float[] q) {
    float[] oa = kwOsKat(q);
    float alfa = oa[0];
    float[] n = {oa[1], oa[2], oa[3]};
    int kolOs = motyw.akcent;
    g.pushMatrix();
    zastosuj(V);
    g.noStroke();
    float L = 31;
    if (alfa > radians(0.8)) {
      g.fill(kolOs);
      cylinderAB(new float[] {-n[0] * L, -n[1] * L, -n[2] * L}, new float[] {n[0] * L, n[1] * L, n[2] * L}, 0.32, 10);
      stozekAB(new float[] {n[0] * L, n[1] * L, n[2] * L}, new float[] {n[0] * (L + 4), n[1] * (L + 4), n[2] * (L + 4)}, 1.3, 14);
      dodajEtykiete(n[0] * (L + 7), n[1] * (L + 7), n[2] * (L + 7), "oś obrotu n", kolOs, false);

      // luk: koniec osi ciala najbardziej prostopadlej do n, obracany o kat 0..alfa
      float[][] osie = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
      int najl = 0;
      float minD = 2;
      for (int i = 0; i < 3; i++) {
        float d = abs(osie[i][0] * n[0] + osie[i][1] * n[1] + osie[i][2] * n[2]);
        if (d < minD) { minD = d; najl = i; }
      }
      float dl = najl == 0 ? 27 : (najl == 1 ? 22 : 20);   // dlugosci osi ciala jak w rysujOsieCiala
      float[] p0 = {osie[najl][0] * dl, osie[najl][1] * dl, osie[najl][2] * dl};
      int kroki = max(6, (int) (degrees(alfa) / 3));
      g.fill(kolOs);
      float[] poprz = p0;
      for (int i = 1; i <= kroki; i++) {
        float[] pk = mnozWek(obrotOsKat(n, alfa * i / kroki), p0);
        if (i < kroki) cylinderAB(poprz, pk, 0.28, 8);
        else stozekAB(poprz, pk, 1.0, 12);
        poprz = pk;
      }
      float[] srodek = mnozWek(obrotOsKat(n, alfa / 2), p0);
      float k = 1.18;
      dodajEtykiete(srodek[0] * k, srodek[1] * k, srodek[2] * k, "α = " + liczba(degrees(alfa), 1) + "°", kolOs, true);
    } else {
      dodajEtykiete(0, 0, 14, "α ≈ 0 – orientacja odniesienia", kolOs, false);
    }
    g.popMatrix();
  }

  // ---------------------------------------------------------------------------
  // Model plytki XIAO nRF52840 Sense (21 x 17,5 mm). duch = polprzezroczysty kontur.
  void rysujPlytke(boolean duch, int kolDucha) {
    if (duch) {
      g.fill(zAlfa(kolDucha, 38));
      g.stroke(zAlfa(kolDucha, 210));
      g.strokeWeight(1.3);
      g.box(21, 17.5, 1.2);
      g.pushMatrix();
      g.translate(7.9, 0, 2.2);
      g.box(7.3, 8.9, 3.2);
      g.popMatrix();
      g.stroke(zAlfa(kolDucha, 160));
      g.line(0, 0, 0.7, 14, 0, 0.7);             // kierunek x (do USB)
      g.noStroke();
      return;
    }
    g.noStroke();
    // plytka drukowana
    g.fill(motyw.pcb);
    g.stroke(motyw.pcbKrawedz);
    g.strokeWeight(1);
    g.box(21, 17.5, 1.2);
    g.noStroke();
    // pola lutownicze (po 7 na dluzszych krawedziach)
    g.fill(214, 172, 74);
    for (int i = 0; i < 7; i++) {
      float x = -7.62 + i * 2.54;
      for (int s = -1; s <= 1; s += 2) {
        g.pushMatrix();
        g.translate(x, s * 8.3, 0);
        g.box(1.25, 1.1, 1.3);
        g.popMatrix();
      }
    }
    // ekran (oslona) modulu nRF52840
    g.fill(jasny ? color(196, 201, 208) : color(168, 175, 186));
    g.pushMatrix();
    g.translate(-4.4, 0, 1.4);
    g.box(10.5, 12.5, 1.6);
    g.popMatrix();
    g.fill(jasny ? color(176, 182, 190) : color(140, 147, 158));
    g.pushMatrix();
    g.translate(-4.4, 0, 2.25);
    g.box(9.5, 11.5, 0.1);
    g.popMatrix();
    // zlacze USB-C (strona +x)
    g.fill(jasny ? color(206, 210, 216) : color(190, 196, 205));
    g.pushMatrix();
    g.translate(7.9, 0, 2.2);
    g.box(7.3, 8.9, 3.2);
    g.popMatrix();
    g.fill(25, 28, 33);
    g.pushMatrix();
    g.translate(11.56, 0, 2.2);
    g.box(0.1, 7.2, 1.9);
    g.popMatrix();
    // IMU LSM6DS3TR-C
    g.fill(30, 32, 36);
    g.pushMatrix();
    g.translate(2.6, -4.2, 0.95);
    g.box(2.5, 3.0, 0.7);
    g.popMatrix();
    // dioda LED i przycisk RESET przy USB
    g.fill(80, 220, 120);
    g.pushMatrix();
    g.translate(3.4, 5.8, 0.85);
    g.box(1.0, 0.6, 0.5);
    g.popMatrix();
    g.fill(60, 64, 72);
    g.pushMatrix();
    g.translate(2.6, 2.6, 0.95);
    g.box(1.6, 2.2, 0.7);
    g.popMatrix();
  }

  void rysujOsieCiala(boolean etykiety) {
    g.noStroke();
    strzalka(new float[] {0, 0, 0}, new float[] {27, 0, 0}, 0.42, motyw.osX);
    strzalka(new float[] {0, 0, 0}, new float[] {0, 22, 0}, 0.42, motyw.osY);
    strzalka(new float[] {0, 0, 0}, new float[] {0, 0, 20}, 0.42, motyw.osZ);
    if (etykiety) {
      dodajEtykiete(30.5, 0, 0, "x", motyw.osX, true);
      dodajEtykiete(0, 25.5, 0, "y", motyw.osY, true);
      dodajEtykiete(0, 0, 23.5, "z", motyw.osZ, true);
    }
  }

  // ---------------------------------------------------------------------------
  // Bryly z normalnymi (poprawne oswietlenie)
  void strzalka(float[] a, float[] b, float r, int kol) {
    float dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
    float L = sqrt(dx * dx + dy * dy + dz * dz);
    if (L < 1e-6) return;
    float glowa = min(4.0, L * 0.3);
    float[] c = {b[0] - dx / L * glowa, b[1] - dy / L * glowa, b[2] - dz / L * glowa};
    g.fill(kol);
    cylinderAB(a, c, r, 12);
    stozekAB(c, b, r * 3.0, 16);
  }

  // Baza ortonormalna (e1, e2) prostopadla do kierunku d
  float[][] baza(float[] d) {
    float[] t = abs(d[2]) < 0.9 ? new float[] {0, 0, 1} : new float[] {1, 0, 0};
    float[] e1 = {d[1] * t[2] - d[2] * t[1], d[2] * t[0] - d[0] * t[2], d[0] * t[1] - d[1] * t[0]};
    float n1 = sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
    e1[0] /= n1; e1[1] /= n1; e1[2] /= n1;
    float[] e2 = {d[1] * e1[2] - d[2] * e1[1], d[2] * e1[0] - d[0] * e1[2], d[0] * e1[1] - d[1] * e1[0]};
    return new float[][] {e1, e2};
  }

  void cylinderAB(float[] a, float[] b, float r, int n) {
    float dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
    float L = sqrt(dx * dx + dy * dy + dz * dz);
    if (L < 1e-6) return;
    float[] d = {dx / L, dy / L, dz / L};
    float[][] e = baza(d);
    g.beginShape(QUAD_STRIP);
    for (int i = 0; i <= n; i++) {
      float u = TWO_PI * i / n;
      float cu = cos(u), su = sin(u);
      float nx = e[0][0] * cu + e[1][0] * su, ny = e[0][1] * cu + e[1][1] * su, nz = e[0][2] * cu + e[1][2] * su;
      g.normal(nx, ny, nz);
      g.vertex(a[0] + r * nx, a[1] + r * ny, a[2] + r * nz);
      g.vertex(b[0] + r * nx, b[1] + r * ny, b[2] + r * nz);
    }
    g.endShape();
  }

  void stozekAB(float[] a, float[] b, float r, int n) {
    float dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
    float L = sqrt(dx * dx + dy * dy + dz * dz);
    if (L < 1e-6) return;
    float[] d = {dx / L, dy / L, dz / L};
    float[][] e = baza(d);
    float k = r / L;                              // nachylenie normalnej
    g.beginShape(TRIANGLES);
    for (int i = 0; i < n; i++) {
      float u0 = TWO_PI * i / n, u1 = TWO_PI * (i + 1) / n;
      float[] p0 = new float[3], p1 = new float[3], n0 = new float[3], n1 = new float[3];
      for (int j = 0; j < 3; j++) {
        float r0 = e[0][j] * cos(u0) + e[1][j] * sin(u0);
        float r1 = e[0][j] * cos(u1) + e[1][j] * sin(u1);
        p0[j] = a[j] + r * r0;
        p1[j] = a[j] + r * r1;
        n0[j] = r0 + k * d[j];
        n1[j] = r1 + k * d[j];
      }
      g.normal(n0[0], n0[1], n0[2]);
      g.vertex(p0[0], p0[1], p0[2]);
      g.normal(n1[0], n1[1], n1[2]);
      g.vertex(p1[0], p1[1], p1[2]);
      g.normal(d[0], d[1], d[2]);
      g.vertex(b[0], b[1], b[2]);
      // podstawa
      g.normal(-d[0], -d[1], -d[2]);
      g.vertex(p1[0], p1[1], p1[2]);
      g.vertex(p0[0], p0[1], p0[2]);
      g.vertex(a[0], a[1], a[2]);
    }
    g.endShape();
  }

  // Torus w plaszczyznie xy (normalna z), promien R, grubosc r
  void torus(float R, float r, int nU, int nV) {
    for (int i = 0; i < nU; i++) {
      float u0 = TWO_PI * i / nU, u1 = TWO_PI * (i + 1) / nU;
      g.beginShape(QUAD_STRIP);
      for (int j = 0; j <= nV; j++) {
        float v = TWO_PI * j / nV;
        float cv = cos(v), sv = sin(v);
        g.normal(cv * cos(u0), cv * sin(u0), sv);
        g.vertex((R + r * cv) * cos(u0), (R + r * cv) * sin(u0), r * sv);
        g.normal(cv * cos(u1), cv * sin(u1), sv);
        g.vertex((R + r * cv) * cos(u1), (R + r * cv) * sin(u1), r * sv);
      }
      g.endShape();
    }
  }
}
