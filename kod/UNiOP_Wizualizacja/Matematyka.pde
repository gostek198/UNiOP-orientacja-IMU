// =============================================================================
// Matematyka.pde - przeliczenia orientacji (te same wzory co w uniop_orientacja.h)
// =============================================================================
// Konwencje (rozdz. 2.2 raportu): uklad odniesienia X - przod, Y - w lewo, Z - w gore;
// katy Z-Y-X: R = Rz(psi) Ry(theta) Rx(phi); q = [q0 q1 q2 q3], q0 - czesc skalarna,
// R(q) - obrot z ukladu ciala do ukladu odniesienia. Macierze 3x3 zapisane wierszami.

// [I3]/[P1] katy Z-Y-X -> kwaternion: q = qz(psi) (x) qy(theta) (x) qx(phi)
float[] eulerDoKw(float phi, float theta, float psi) {
  float cf = cos(0.5 * phi), sf = sin(0.5 * phi);
  float ct = cos(0.5 * theta), st = sin(0.5 * theta);
  float cp = cos(0.5 * psi), sp = sin(0.5 * psi);
  float[] q = {cp * ct * cf + sp * st * sf,
               cp * ct * sf - sp * st * cf,
               cp * st * cf + sp * ct * sf,
               sp * ct * cf - cp * st * sf};
  return kwNormalizuj(q);
}

// [M10] kwaternion -> katy Z-Y-X [rad] (argument asin obciety do [-1, 1])
float[] kwDoEuler(float[] q) {
  float phi = atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
  float theta = asin(constrain(2 * (q[0] * q[2] - q[3] * q[1]), -1, 1));
  float psi = atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
  return new float[] {phi, theta, psi};
}

float[] kwNormalizuj(float[] q) {
  float n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (n < 1e-9) return new float[] {1, 0, 0, 0};
  return new float[] {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
}

// [P2] kat obrotu miedzy orientacjami a i b [rad]: e = 2 atan2(|wektor(a* (x) b)|, |skalar|)
float katMiedzyKw(float[] a, float[] b) {
  float d0 = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  float d1 = a[0] * b[1] - a[1] * b[0] - a[2] * b[3] + a[3] * b[2];
  float d2 = a[0] * b[2] + a[1] * b[3] - a[2] * b[0] - a[3] * b[1];
  float d3 = a[0] * b[3] - a[1] * b[2] + a[2] * b[1] - a[3] * b[0];
  return 2 * atan2(sqrt(d1 * d1 + d2 * d2 + d3 * d3), abs(d0));
}

// R(q) - macierz obrotu z ukladu ciala do ukladu odniesienia
float[] kwDoMacierz(float[] q) {
  float w = q[0], x = q[1], y = q[2], z = q[3];
  return new float[] {
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)};
}

float[] rotX(float a) {
  float c = cos(a), s = sin(a);
  return new float[] {1, 0, 0, 0, c, -s, 0, s, c};
}

float[] rotY(float a) {
  float c = cos(a), s = sin(a);
  return new float[] {c, 0, s, 0, 1, 0, -s, 0, c};
}

float[] rotZ(float a) {
  float c = cos(a), s = sin(a);
  return new float[] {c, -s, 0, s, c, 0, 0, 0, 1};
}

float[] mnoz3(float[] A, float[] B) {
  float[] C = new float[9];
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      C[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
    }
  }
  return C;
}

float[] mnozWek(float[] M, float[] v) {
  return new float[] {M[0] * v[0] + M[1] * v[1] + M[2] * v[2],
                      M[3] * v[0] + M[4] * v[1] + M[5] * v[2],
                      M[6] * v[0] + M[7] * v[1] + M[8] * v[2]};
}

float[] jednostkowa() {
  return new float[] {1, 0, 0, 0, 1, 0, 0, 0, 1};
}

// Obrot o kat a wokol osi n (wzor Rodriguesa)
float[] obrotOsKat(float[] n, float a) {
  float c = cos(a), s = sin(a), t = 1 - c;
  float x = n[0], y = n[1], z = n[2];
  return new float[] {
    t * x * x + c, t * x * y - s * z, t * x * z + s * y,
    t * x * y + s * z, t * y * y + c, t * y * z - s * x,
    t * x * z - s * y, t * y * z + s * x, t * z * z + c};
}

// Kwaternion jako jeden obrot: {alfa [rad], nx, ny, nz}. q i -q to ten sam obrot,
// wiec wybieramy q0 >= 0, dzieki czemu alfa jest w przedziale [0, 180 st.].
float[] kwOsKat(float[] q) {
  float s = q[0] >= 0 ? 1 : -1;
  float w = s * q[0], x = s * q[1], y = s * q[2], z = s * q[3];
  float nv = sqrt(x * x + y * y + z * z);
  float alfa = 2 * atan2(nv, w);
  if (nv < 1e-6) return new float[] {0, 0, 0, 1};
  return new float[] {alfa, x / nv, y / nv, z / nv};
}

float normaKw(float[] q) {
  return sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
}

float zawinDeg(float d) {
  while (d > 180) d -= 360;
  while (d <= -180) d += 360;
  return d;
}
