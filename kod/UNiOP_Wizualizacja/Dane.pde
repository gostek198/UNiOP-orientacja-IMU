// =============================================================================
// Dane.pde - probka, historia, odczyt wierszy CSV, nagrywanie i odtwarzanie
// =============================================================================
// Format danych = tryb CSV szkicu UNiOP_Orientacja (komenda 'c'):
//   t_s,dt_s,wx,wy,wz,ax,ay,az,k_a,phi_E,theta_E,psi_E,q0_M,q1_M,q2_M,q3_M,cykle_E,cykle_M,k
// (opcjonalnie q0_ref..q3_ref - orientacja prawdziwa w plikach demonstracyjnych).
// Wiersze zaczynajace sie od '#' to komunikaty plytki (kalibracja, parametry).

// Indeksy wielkosci pochodnych (tablica v[]) - uzywane przez panel i wykresy
final int V_PHI_E = 0, V_THETA_E = 1, V_PSI_E = 2;      // metoda E [deg]
final int V_PHI_M = 3, V_THETA_M = 4, V_PSI_M = 5;      // katy z q metody M [deg]
final int V_Q0 = 6, V_Q1 = 7, V_Q2 = 8, V_Q3 = 9;       // kwaternion M
final int V_E_EM = 10;                                   // kat miedzy E i M [deg]
final int V_ERR_E = 11, V_ERR_M = 12;                    // blad wzgledem prawdy [deg] (demo)
final int V_NA = 13;                                     // |a|/g0
final int V_ALFA = 14;                                   // kat obrotu z q [deg]
final int V_WAMP = 15;                                   // 1/cos(theta_E) - wzmocnienie
final int V_LICZBA = 16;

final float G0 = 9.80665;

class Probka {
  double t;                 // [s] od startu filtrow
  float dt;                 // [s]
  float[] w = new float[3]; // [rad/s] po kalibracji
  float[] a = new float[3]; // [m/s^2] po kalibracji
  boolean ka;               // korekcja z akcelerometru
  float[] eE = new float[3];// katy metody E [rad]
  float[] qE;               // wynik E jako kwaternion
  float[] qM = new float[4];// kwaternion metody M
  float[] qR = null;        // prawda (tylko demo)
  float cE, cM;             // cykle CPU
  long k;                   // numer probki
  float[] v = new float[V_LICZBA];

  void obliczPochodne() {
    qE = eulerDoKw(eE[0], eE[1], eE[2]);
    qM = kwNormalizuj(qM);
    float[] m = kwDoEuler(qM);
    v[V_PHI_E] = degrees(eE[0]);
    v[V_THETA_E] = degrees(eE[1]);
    v[V_PSI_E] = degrees(eE[2]);
    v[V_PHI_M] = degrees(m[0]);
    v[V_THETA_M] = degrees(m[1]);
    v[V_PSI_M] = degrees(m[2]);
    for (int i = 0; i < 4; i++) v[V_Q0 + i] = qM[i];
    v[V_E_EM] = degrees(katMiedzyKw(qE, qM));
    if (qR != null) {
      qR = kwNormalizuj(qR);
      v[V_ERR_E] = degrees(katMiedzyKw(qE, qR));
      v[V_ERR_M] = degrees(katMiedzyKw(qM, qR));
    } else {
      v[V_ERR_E] = Float.NaN;
      v[V_ERR_M] = Float.NaN;
    }
    v[V_NA] = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) / G0;
    v[V_ALFA] = degrees(kwOsKat(qM)[0]);
    v[V_WAMP] = 1.0 / max(cos(eE[1]), 1e-3);
  }
}

// Bufor cykliczny ostatnich probek (60 s przy 100 Hz)
class Historia {
  Probka[] buf;
  int poczatek = 0, n = 0;
  Historia(int pojemnosc) { buf = new Probka[pojemnosc]; }
  void dodaj(Probka p) {
    if (n < buf.length) {
      buf[(poczatek + n) % buf.length] = p;
      n++;
    } else {
      buf[poczatek] = p;
      poczatek = (poczatek + 1) % buf.length;
    }
  }
  Probka get(int i) { return buf[(poczatek + i) % buf.length]; }
  Probka ostatnia() { return n > 0 ? get(n - 1) : null; }
  void wyczysc() { poczatek = 0; n = 0; }
  // indeks pierwszej probki o czasie >= t (wyszukiwanie binarne)
  int indeksOd(double t) {
    int lo = 0, hi = n;
    while (lo < hi) {
      int mid = (lo + hi) >>> 1;
      if (get(mid).t < t) lo = mid + 1; else hi = mid;
    }
    return lo;
  }
}

class ParserCSV {
  String[] nazwy = {"t_s", "dt_s", "wx", "wy", "wz", "ax", "ay", "az", "k_a",
                    "phi_E", "theta_E", "psi_E", "q0_M", "q1_M", "q2_M", "q3_M",
                    "cykle_E", "cykle_M", "k", "q0_ref", "q1_ref", "q2_ref", "q3_ref"};
  int[] ind = new int[nazwy.length];
  int minKolumn = 16;

  ParserCSV() { domyslne(); }

  void domyslne() {                       // kolejnosc ze szkicu (gdy naglowek nie dotarl)
    for (int i = 0; i < ind.length; i++) ind[i] = i < 19 ? i : -1;
  }

  void naglowek(String linia) {
    String[] k = split(trim(linia), ',');
    for (int i = 0; i < nazwy.length; i++) {
      ind[i] = -1;
      for (int j = 0; j < k.length; j++) if (trim(k[j]).equals(nazwy[i])) ind[i] = j;
    }
    minKolumn = 0;
    for (int i = 0; i < 16; i++) minKolumn = max(minKolumn, ind[i] + 1);
  }

  boolean maPrawde() { return ind[19] >= 0 && ind[22] >= 0; }

  float pole(String[] p, int nr) {
    int i = ind[nr];
    if (i < 0 || i >= p.length) return Float.NaN;
    return Float.parseFloat(p[i]);
  }

  Probka parsuj(String linia) {
    String[] p = split(linia, ',');
    if (p.length < minKolumn) return null;
    char c0 = p[0].length() > 0 ? p[0].charAt(0) : ' ';
    if (!(c0 >= '0' && c0 <= '9') && c0 != '-') return null;
    try {
      Probka s = new Probka();
      s.t = Double.parseDouble(p[ind[0]]);
      s.dt = pole(p, 1);
      for (int i = 0; i < 3; i++) {
        s.w[i] = pole(p, 2 + i);
        s.a[i] = pole(p, 5 + i);
        s.eE[i] = pole(p, 9 + i);
      }
      s.ka = pole(p, 8) > 0.5;
      for (int i = 0; i < 4; i++) s.qM[i] = pole(p, 12 + i);
      s.cE = pole(p, 16);
      s.cM = pole(p, 17);
      float kk = pole(p, 18);
      s.k = Float.isNaN(kk) ? -1 : (long) kk;
      if (maPrawde() && p.length > ind[22]) {
        s.qR = new float[] {pole(p, 19), pole(p, 20), pole(p, 21), pole(p, 22)};
      }
      for (int i = 0; i < 3; i++) if (Float.isNaN(s.eE[i])) return null;
      for (int i = 0; i < 4; i++) if (Float.isNaN(s.qM[i])) return null;
      s.obliczPochodne();
      return s;
    }
    catch (Exception e) {
      return null;                         // wiersz uszkodzony (np. polowa linii po podlaczeniu)
    }
  }
}

// -----------------------------------------------------------------------------
// Wspolna obsluga wierszy (z portu lub z pliku)
// -----------------------------------------------------------------------------
ParserCSV parser = new ParserCSV();
Historia hist = new Historia(6000);
Probka biezaca = null;
long luki = 0, probkiSesji = 0, odrzuconeWiersze = 0;
int ostatniaDanaMs = -100000, ostatniaLiniaMs = -100000;
float czestotliwosc = 0;

final int STAN_NIEZNANY = 0, STAN_KALIBRACJA = 1, STAN_INICJALIZACJA = 2, STAN_OK = 3;
int stanPlytki = STAN_NIEZNANY;
ArrayList<String> konsola = new ArrayList<String>();
float alfaPlytki = Float.NaN, betaPlytki = Float.NaN, phi0Plytki = Float.NaN, theta0Plytki = Float.NaN;
float nasyconePlytki = Float.NaN, maksPrzerwaPlytki = Float.NaN;   // z sygnalu zycia "# CSV: ..."
String przyczynaUruchomienia = "";
int restartyImuPlytki = 0;                  // komunikaty "BLAD: czujnik IMU ..." w tej sesji
String liniaZapis = "", liniaPhi0 = "", liniaParametry = "", liniaNaglowka = "";
ArrayList<String> liniaOpisu = new ArrayList<String>();
String opisDemo = "";

void przetworzLinie(String s) {
  if (s == null) return;
  s = trim(s);
  if (s.length() == 0) return;
  ostatniaLiniaMs = millis();
  if (s.charAt(0) == '#') {
    if (nagrywanie) zapiszLinie(s);
    komentarz(s);
    return;
  }
  if (s.startsWith("t_s,")) {
    if (nagrywanie) zapiszLinie(s);
    parser.naglowek(s);
    liniaNaglowka = s;
    return;
  }
  Probka p = parser.parsuj(s);
  if (p == null) {
    if (s.indexOf(',') >= 0) odrzuconeWiersze++;
    return;                                // np. wiersz tabeli 't' - pomijamy
  }
  if (nagrywanie) zapiszLinie(s);
  ostatniaDanaMs = millis();
  if (stanPlytki != STAN_OK) stanPlytki = STAN_OK;
  Probka ost = hist.ostatnia();
  if (ost != null && p.t < ost.t - 0.5) {  // nowa sesja (zerowanie 'z', kalibracja 'k')
    hist.wyczysc();
    luki = 0;
    probkiSesji = 0;
    ost = null;
  }
  if (ost != null && p.k > ost.k + 1 && ost.k >= 0) luki += p.k - ost.k - 1;
  hist.dodaj(p);
  probkiSesji++;
  biezaca = p;
}

void komentarz(String s) {
  String t = trim(s.substring(1));
  if (t.length() == 0) return;
  konsola.add(t);
  while (konsola.size() > 14) konsola.remove(0);
  // Baner startowy szkicu w trakcie sesji = plytka uruchomila sie od nowa (reset, zanik
  // zasilania przy szarpnieciu kabla). Kalibracja zajmie ok. 9 s - plytka musi lezec nieruchomo.
  if (t.startsWith("UNiOP 2026 - katy Eulera") && probkiSesji > 0) {
    komunikatEkranowy("Płytka uruchomiła się od nowa – połóż ją nieruchomo (kalibracja ok. 9 s)", 8000);
  }
  if (t.startsWith("Przyczyna uruchomienia:")) {
    przyczynaUruchomienia = trim(t.substring(t.indexOf(':') + 1));
    if (przyczynaUruchomienia.indexOf("zanik zasilania") >= 0 && probkiSesji > 0) {
      komunikatEkranowy("Płytka zrestartowała się po zaniku zasilania – sprawdź kabel / złącze USB-C", 8000);
    }
  }
  // Czujnik IMU przestal odpowiadac (blad I2C) - plytka sama go uruchamia ponownie
  if (t.startsWith("BLAD: czujnik IMU")) {
    restartyImuPlytki++;
    komunikatEkranowy("Czujnik IMU przestał odpowiadać – płytka uruchamia go ponownie", 4000);
  }
  if (t.startsWith("czujnik IMU dziala ponownie")) {
    komunikatEkranowy("Czujnik IMU działa ponownie (restart nr " + restartyImuPlytki + ") – pomiar trwa dalej", 4000);
  }
  if (t.startsWith("czujnik IMU nadal nie odpowiada")) {
    komunikatEkranowy("Czujnik IMU nadal nie odpowiada – płytka ponawia próby (w ostateczności przycisk RESET)", 4000);
  }
  if (t.startsWith("CSV:")) {                 // sygnal zycia plytki co 5 s (tryb CSV)
    nasyconePlytki = wartoscPo(t, "nasycone ");
    maksPrzerwaPlytki = wartoscPo(t, "maks. przerwa ");
  }
  if (t.startsWith("[I1]")) stanPlytki = STAN_KALIBRACJA;
  else if (t.startsWith("[I2]") || t.startsWith("[I3]")) stanPlytki = STAN_INICJALIZACJA;
  else if (t.startsWith("GOTOWE")) stanPlytki = STAN_OK;
  if (t.startsWith("UNiOP 2026 - zapis")) {
    liniaZapis = s;
    liniaOpisu.clear();
  }
  if (t.startsWith("UNiOP 2026 - DEMO")) opisDemo = t.substring(t.indexOf(':') + 1).trim();
  if (t.startsWith("omega po kalibracji") || t.startsWith("katy metody E")) liniaOpisu.add(s);
  if (t.startsWith("orientacja poczatkowa z akcelerometru")) {
    liniaPhi0 = s;
    phi0Plytki = wartoscPo(t, "phi0=");
    theta0Plytki = wartoscPo(t, "theta0=");
  }
  if (t.startsWith("parametry:")) {
    liniaParametry = s;
    alfaPlytki = wartoscPo(t, "alfa=");
    betaPlytki = wartoscPo(t, "beta=");
  }
}

float wartoscPo(String t, String klucz) {
  int i = t.indexOf(klucz);
  if (i < 0) return Float.NaN;
  i += klucz.length();
  int j = i;
  while (j < t.length() && "0123456789.-+eE".indexOf(t.charAt(j)) >= 0) j++;
  try {
    return Float.parseFloat(t.substring(i, j));
  }
  catch (Exception e) {
    return Float.NaN;
  }
}

void wyczyscDane() {
  hist.wyczysc();
  biezaca = null;
  luki = 0;
  probkiSesji = 0;
  odrzuconeWiersze = 0;
  parser.domyslne();
  konsola.clear();
  stanPlytki = STAN_NIEZNANY;
  opisDemo = "";
  alfaPlytki = betaPlytki = phi0Plytki = theta0Plytki = Float.NaN;
  nasyconePlytki = maksPrzerwaPlytki = Float.NaN;
  przyczynaUruchomienia = "";
  restartyImuPlytki = 0;
}

// Czestotliwosc probek z czasu t (ostatnia sekunda danych)
void obliczCzestotliwosc() {
  if (hist.n < 3) { czestotliwosc = 0; return; }
  Probka ost = hist.ostatnia();
  int i0 = hist.indeksOd(ost.t - 1.0);
  int n = hist.n - 1 - i0;
  double dtt = ost.t - hist.get(i0).t;
  czestotliwosc = (n > 0 && dtt > 0) ? (float) (n / dtt) : 0;
}

// -----------------------------------------------------------------------------
// Nagrywanie (klawisz R) - ten sam format co CSV z plytki, do analizy w Pythonie
// -----------------------------------------------------------------------------
boolean nagrywanie = false;
PrintWriter zapis = null;
String plikNagrania = "";
int startNagraniaMs = 0;
long wierszeNagrania = 0;

void przelaczNagrywanie() {
  if (nagrywanie) {
    zatrzymajNagrywanie();
    return;
  }
  String nazwa = "nagrania/UNiOP_nagranie_" + znacznikCzasu() + ".csv";
  zapis = createWriter(sketchPath(nazwa));
  plikNagrania = nazwa;
  nagrywanie = true;
  startNagraniaMs = millis();
  wierszeNagrania = 0;
  zapis.println("# UNiOP 2026 - nagranie z programu UNiOP_Wizualizacja (" + znacznikCzasu() + "), zrodlo: " + opisZrodla());
  if (liniaZapis.length() > 0) zapis.println(liniaZapis);
  if (liniaPhi0.length() > 0) zapis.println(liniaPhi0);
  if (liniaParametry.length() > 0) zapis.println(liniaParametry);
  for (String l : liniaOpisu) zapis.println(l);
  zapis.println(liniaNaglowka.length() > 0 ? liniaNaglowka
                : "t_s,dt_s,wx,wy,wz,ax,ay,az,k_a,phi_E,theta_E,psi_E,q0_M,q1_M,q2_M,q3_M,cykle_E,cykle_M,k");
}

void zapiszLinie(String s) {
  if (zapis == null) return;
  zapis.println(s);
  if (s.charAt(0) != '#') wierszeNagrania++;
  if (wierszeNagrania % 200 == 0) zapis.flush();
}

void zatrzymajNagrywanie() {
  nagrywanie = false;
  if (zapis != null) {
    zapis.flush();
    zapis.close();
    zapis = null;
  }
  komunikatEkranowy("Zapisano " + wierszeNagrania + " próbek: " + plikNagrania, 5000);
}

String znacznikCzasu() {
  return nf(year() % 100, 2) + "." + nf(month(), 2) + "." + nf(day(), 2) + "_" + nf(hour(), 2) + "-" + nf(minute(), 2) + "-" + nf(second(), 2);
}

// -----------------------------------------------------------------------------
// Odtwarzanie nagrania / pliku demonstracyjnego (klawisze O, D)
// -----------------------------------------------------------------------------
class Odtwarzacz {
  String[] linie = new String[0];
  double[] czas;        // czas odtwarzania wiersza danych (NaN - komentarz/naglowek)
  int indeks = 0;
  double zegar = 0;
  double koniecCzasu = 0;
  float predkosc = 1;
  boolean pauza = false, koniec = false, demo = false;
  String nazwa = "";

  boolean wczytaj(String sciezka, boolean czyDemo) {
    String[] l = loadStrings(sciezka);
    if (l == null || l.length == 0) return false;
    linie = l;
    czas = new double[l.length];
    double przes = 0, ostT = -1;
    for (int i = 0; i < l.length; i++) {
      czas[i] = Double.NaN;
      String s = trim(l[i]);
      if (s.length() == 0 || s.charAt(0) == '#' || s.startsWith("t_s")) continue;
      int p = s.indexOf(',');
      if (p <= 0) continue;
      try {
        double t = Double.parseDouble(s.substring(0, p));
        if (ostT >= 0 && t < ostT - 0.5) przes += ostT;      // kolejna sesja w pliku
        ostT = t;
        czas[i] = t + przes;
        koniecCzasu = czas[i];
      }
      catch (Exception e) {
      }
    }
    nazwa = new File(sciezka).getName();
    demo = czyDemo;
    indeks = 0;
    zegar = 0;
    pauza = false;
    koniec = false;
    predkosc = 1;
    return true;
  }

  void krok(float dtSek) {
    if (linie.length == 0 || koniec) return;
    if (!pauza) zegar += dtSek * predkosc;
    while (indeks < linie.length && (Double.isNaN(czas[indeks]) || czas[indeks] <= zegar)) {
      przetworzLinie(linie[indeks]);
      indeks++;
    }
    if (indeks >= linie.length) koniec = true;
  }

  void przewin(double t) {
    t = Math.max(0, Math.min(t, koniecCzasu));
    hist.wyczysc();
    biezaca = null;
    indeks = 0;
    koniec = false;
    zegar = t;
    krok(0);
  }
}

Odtwarzacz odtw = new Odtwarzacz();
String[] plikiDemo = {"demo_S4_osobliwosc.csv", "demo_S3_gwaltowny_ruch.csv", "demo_S2_obroty.csv"};
int nrDemo = -1;

void uruchomDemo() {
  nrDemo = (nrDemo + 1) % plikiDemo.length;
  otworzPlik(dataPath(plikiDemo[nrDemo]), true);
}

void otworzPlik(String sciezka, boolean demo) {
  rozlacz();
  wyczyscDane();
  if (odtw.wczytaj(sciezka, demo)) {
    zrodlo = ZRODLO_PLIK;
    ekran = EKRAN_GLOWNY;
    komunikatEkranowy((demo ? "DEMO: " : "Odtwarzanie: ") + odtw.nazwa, 3000);
  } else {
    komunikatEkranowy("Nie można wczytać pliku: " + sciezka, 5000);
  }
}

void plikWybrany(File f) {          // wywolywane przez selectInput()
  if (f == null) return;
  otworzPlik(f.getAbsolutePath(), false);
}
