// =============================================================================
// Teksty.pde - pomoc [H], "Dlaczego kwaterniony?" [I], komunikaty i konsola plytki
// =============================================================================

String komunikatTekst = "";
int komunikatDoMs = 0;

void komunikatEkranowy(String t, int czasMs) {
  komunikatTekst = t;
  komunikatDoMs = millis() + czasMs;
}

void rysujKomunikatEkranowy() {
  if (millis() > komunikatDoMs || komunikatTekst.length() == 0) return;
  textFont(fTekst);
  float w = textWidth(komunikatTekst) + 36;
  float x = (width - w) / 2, y = height - 64;
  noStroke();
  fill(zAlfa(motyw.kartaJasna, 245));
  rect(x, y, w, 38, 19);
  stroke(motyw.ramka);
  noFill();
  rect(x + 0.5, y + 0.5, w - 1, 37, 19);
  fill(motyw.tekst);
  textAlign(CENTER, CENTER);
  text(komunikatTekst, width / 2, y + 18);
}

// Ostatnie komunikaty plytki (kalibracja, inicjalizacja) - w rogu widoku 3D
void rysujKonsole(float x, float y, float w) {
  if (konsola.size() == 0) return;
  int n = min(konsola.size(), stanPlytki == STAN_OK ? 6 : 9);
  float h = 34 + n * 17;
  noStroke();
  fill(zAlfa(motyw.karta, 235));
  rect(x, y - h, w, h, 8);
  textAlign(LEFT, TOP);
  textFont(fNaglowek);
  fill(motyw.tekst);
  text("Komunikaty płytki", x + 12, y - h + 8);
  textFont(fMaly);
  for (int i = 0; i < n; i++) {
    String t = konsola.get(konsola.size() - n + i);
    fill(t.startsWith("BLAD") || t.indexOf("odrzucono") >= 0 ? motyw.blad : motyw.tekst2);
    while (textWidth(t) > w - 24 && t.length() > 10) t = t.substring(0, t.length() - 2);
    text(t, x + 12, y - h + 30 + i * 17);
  }
}

// Zaslona z informacja, gdy plytka sie kalibruje
void rysujStanPlytki(float x, float y, float w, float h) {
  if (zrodlo != ZRODLO_PORT) return;
  String t = "", t2 = "";
  if (stanPlytki == STAN_KALIBRACJA) {
    t = "KALIBRACJA ŻYROSKOPU [I1]";
    t2 = "połóż płytkę nieruchomo – pomiar biasu trwa ok. 8 s";
  } else if (stanPlytki == STAN_INICJALIZACJA) {
    t = "ORIENTACJA POCZĄTKOWA [I2]";
    t2 = "nie ruszaj płytki – 1 s pomiaru akcelerometru, ψ0 = 0";
  } else if (millis() - ostatniaDanaMs > 2500) {
    t = "CZEKAM NA DANE Z PŁYTKI";
    int bez = (millis() - max(ostatniaDanaMs, 0)) / 1000;
    t2 = millis() - ostatniaLiniaMs > 3000
         ? "brak odpowiedzi od " + bez + " s – port jest automatycznie otwierany ponownie (otwarć: " + ponownychOtwarc + ")"
         : "płytka odpowiada, ale bez danych – wysłano komendę 'c' (tryb CSV)…";
  } else {
    return;
  }
  noStroke();
  fill(zAlfa(motyw.tlo3D, 200));
  rect(x, y, w, h, 10);
  textAlign(CENTER, CENTER);
  textFont(fDuzy);
  fill(motyw.uwaga);
  text(t, x + w / 2, y + h / 2 - 18);
  textFont(fTekst);
  fill(motyw.tekst);
  text(t2, x + w / 2, y + h / 2 + 14);
  // wskaznik aktywnosci
  float a = millis() * 0.006;
  noFill();
  stroke(motyw.uwaga);
  strokeWeight(3);
  arc(x + w / 2, y + h / 2 + 56, 26, 26, a, a + PI * 1.4);
}

// -----------------------------------------------------------------------------
void nakladka(float w, float h) {
  noStroke();
  fill(zAlfa(motyw.tlo, 215));
  rect(0, 0, width, height);
  karta((width - w) / 2, (height - h) / 2, w, h);
}

void rysujPomoc() {
  float w = min(900, width - 80), h = min(600, height - 80);
  nakladka(w, h);
  float x = (width - w) / 2 + 30, y = (height - h) / 2 + 24;
  textAlign(LEFT, TOP);
  textFont(fTytul);
  fill(motyw.tekst);
  text("Sterowanie", x, y);
  String[][] k = {
    {"1  2  3", "widok: kąty Eulera / kwaternion / porównanie obok siebie"},
    {"G", "przeguby kardana (pierścienie φ, θ, ψ) w widoku kątów Eulera"},
    {"N", "oś i kąt obrotu kwaternionu w widoku kwaternionu"},
    {"W", "duch drugiej metody (półprzezroczysty model)"},
    {"T", "duch orientacji prawdziwej (tylko pliki demo z symulacji)"},
    {"mysz", "przeciąganie – obrót kamery, kółko – przybliżenie, [C] – kamera od nowa"},
    {"V", "kamera: zza płytki / z przodu / z boków / z góry (ustaw jak trzymasz płytkę)"},
    {"[  ]", "okno wykresów 10 / 20 / 40 s"},
    {"spacja", "pauza (zatrzymanie obrazu; w odtwarzaniu – zatrzymanie nagrania)"},
    {"Z", "płytka: zerowanie orientacji (nieruchomo 1 s, ψ = 0)"},
    {"K", "płytka: ponowna kalibracja żyroskopu (nieruchomo ok. 8 s)"},
    {"R", "nagrywanie CSV do folderu nagrania/ (ten sam format co z płytki)"},
    {"D  /  O", "pokaz demonstracyjny (kolejne pliki) / otwórz nagranie CSV"},
    {"+  −  ←  →", "odtwarzanie: prędkość, przewijanie o 5 s"},
    {"P", "wybór portu / źródła danych"},
    {"S", "zrzut ekranu PNG do folderu zrzuty/ (np. do raportu)"},
    {"M  /  L", "motyw jasny / ciemny  ·  konsola komunikatów płytki"},
    {"I", "dlaczego kwaterniony? – omówienie różnic"},
    {"H, Esc", "zamknięcie tej pomocy"}};
  float yy = y + 44;
  float dy = min(29, (h - 80) / k.length);
  for (String[] r : k) {
    textFont(fMono);
    fill(motyw.akcent);
    text(r[0], x, yy);
    textFont(fTekst);
    fill(motyw.tekst);
    text(r[1], x + 150, yy);
    yy += dy;
  }
}

void rysujInfo() {
  float w = min(1180, width - 60), h = min(720, height - 60);
  nakladka(w, h);
  float x0 = (width - w) / 2, y0 = (height - h) / 2;
  float x = x0 + 30, y = y0 + 22;
  textAlign(LEFT, TOP);
  textFont(fTytul);
  fill(motyw.tekst);
  text("Dlaczego kwaterniony? – co pokazuje ten program", x, y);
  textFont(fMaly);
  fill(motyw.tekst2);
  text("Obie metody dostają tę samą próbkę, ten sam Δt i ten sam znacznik k_a. Różnią się zapisem orientacji ORAZ algorytmem korekcji – część różnic wynika z algorytmu.", x, y + 28);

  float kw = (w - 90) / 2;
  float yk = y + 58;
  kolumnaInfo(x, yk, kw, motyw.metodaE, "KĄTY EULERA  (metoda E)", "R = Rz(ψ) · Ry(θ) · Rx(φ)  –  trzy kolejne obroty", new String[] {
    "+ trzy kąty czytelne wprost: przechylenie, pochylenie, odchylenie",
    "+ w spoczynku gładki przebieg (korekcja proporcjonalna, α = 0,98)",
    "− osobliwość przy θ = ±90° (blokada przegubów): oś obrotu φ pokrywa się",
    "   z osią obrotu ψ, znika jeden stopień swobody – zobacz pierścienie [G]",
    "− kinematyka nieliniowa: dφ/dt zawiera tg θ, dψ/dt dzieli przez cos θ –",
    "   błędy żyroskopu są wzmacniane nawet ×1000 (zabezpieczenie cos θ ≥ 0,001)",
    "− korekcja proporcjonalna do rozbieżności – przy przyspieszeniu liniowym",
    "   szybko przesuwa estymatę w złą stronę",
    "− zawijanie kątów przy ±180°; φ i ψ „skaczą” po przejściu przez θ = 90°"});
  kolumnaInfo(x + kw + 30, yk, kw, motyw.metodaM, "KWATERNION  (metoda M)", "q = cos(α/2) + sin(α/2)·(nx i + ny j + nz k)  –  jeden obrót", new String[] {
    "+ brak osobliwości: dq/dt = ½·q·(0, ω) jest liniowe w q, bez dzielenia",
    "   i bez funkcji trygonometrycznych – działa tak samo w każdej orientacji",
    "+ cała orientacja korygowana naraz (krok gradientu, prędkość ≈ 2β)",
    "+ ograniczona prędkość korekcji – odporność na przyspieszenia liniowe",
    "+ płynne składowe (wykres q0…q3), łatwe składanie obrotów i interpolacja",
    "− cztery liczby zamiast trzech, bez prostej interpretacji pojedynczej",
    "   składowej – do prezentacji przeliczane na kąty [M10]",
    "− wymaga normalizacji |q| = 1 po każdym kroku; q i −q to ten sam obrót",
    "− w spoczynku nieco większy szum kątów (stały krok korekcji)"});

  float yo = yk + 300;
  noStroke();
  fill(motyw.kartaJasna);
  rect(x - 10, yo - 8, w - 40, min(h - (yo - y0) - 18, 40 + 7 * 24), 8);
  textFont(fNaglowek);
  fill(motyw.tekst);
  text("Co pokazać na żywo", x, yo);
  textFont(fTekst);
  String[] co = {
    "1.  Widok [3] porównanie, płytka leży płasko – oba modele zgodne (e < 1°).",
    "2.  Powoli pochylaj płytkę przodem w dół do pionu (θ → 90°): w panelu rośnie 1/cos θ, w widoku [1]",
    "     pierścienie φ i ψ ustawiają się w jednej osi, model E zaczyna „pływać”, model M pozostaje stabilny.",
    "3.  Wróć do poziomu: w metodzie E może zostać trwały błąd odchylenia ψ (różnica E–M nie znika).",
    "4.  Potrząśnij płytką: k_a = 0 (szare pasy na wykresach), błąd E rośnie szybciej niż M.",
    "5.  Zostaw płytkę w spoczynku: ψ dryfuje w obu metodach – bez magnetometru odchylenia nie da się korygować.",
    "Bez płytki: [D] – dane syntetyczne z orientacją prawdziwą (S4: θ do 80°, 89°, 100°; S3: gwałtowny ruch)."};
  float yy = yo + 28;
  float dy = min(24, (h - (yo - y0) - 70) / co.length);
  for (String s : co) {
    fill(s.startsWith("Bez") ? motyw.akcent : motyw.tekst);
    text(s, x, yy);
    yy += dy;
  }
}

void kolumnaInfo(float x, float y, float w, int kol, String tytul, String wzor, String[] punkty) {
  noStroke();
  fill(kol);
  rect(x, y + 2, 4, 20, 2);
  textAlign(LEFT, TOP);
  textFont(fNaglowek);
  fill(kol);
  text(tytul, x + 14, y + 3);
  textFont(fMono);
  fill(motyw.tekst2);
  text(wzor, x + 14, y + 28);
  textFont(fTekst);
  float yy = y + 58;
  for (String p : punkty) {
    fill(p.startsWith("+") ? motyw.ok : (p.startsWith("−") ? motyw.blad : motyw.tekst2));
    text(p.substring(0, min(1, p.length())), x + 14, yy);
    fill(motyw.tekst);
    text(p.length() > 1 ? p.substring(1) : "", x + 26, yy);
    yy += 25;
  }
}
