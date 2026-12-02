// =====================================================================================================
//  Auto 2026 - Regler (Fahrlogik) v4, unabhaengig von der Hardware (keine Arduino-Teile).
//  1:1 die Logik der Simulation arbeit/sim_lidar/core.js (createController). Nur LiDAR: die Fahrtrichtung kommt aus dem LiDAR-Bild
//  (Vergleich zweier Umdrehungen + Wandrichtung des Raums), es gibt keinen Kreisel und keinen Beschleunigungssensor.
//  Laeuft auch auf dem PC (arbeit/sim_lidar/sil), dort gegen die Simulation geprueft.
//  Hier normalerweise NICHTS aendern: die Einstellungen stehen oben in Auto2026_Programm_v4.ino.
// =====================================================================================================
#pragma once
#include <math.h>
#include <cmath>
#include <string.h>
#include <stdint.h>

// Zahlentyp: float (ESP32 hat nur Float-Hardware). Im PC-Test mit -DREGLER_DOUBLE auch double moeglich.
#ifdef REGLER_DOUBLE
typedef double real;
#else
typedef float real;
#endif
// Zahlen-Literale als real (sonst rechnet der ESP32 langsam in double): 2.4_r
static constexpr real operator""_r(long double v) { return (real)v; }

static inline real clampr(real v, real a, real b) { return v < a ? a : (v > b ? b : v); }
static inline real wrap180r(real a) { return (real)fmod(fmod((double)a + 180.0, 360.0) + 360.0, 360.0) - 180.0_r; }
static inline real signr(real v) { return v > 0 ? 1.0_r : (v < 0 ? -1.0_r : 0.0_r); }
static inline real minr(real a, real b) { return a < b ? a : b; }
static inline real maxr(real a, real b) { return a > b ? a : b; }
static inline real absr(real a) { return a < 0 ? -a : a; }

// ---- Datentypen fuer die Strecke (Spalten siehe Auto2026_Programm_v4.ino) ----
enum Follow { F_NONE = 0, F_CENTER, F_LEFT, F_RIGHT };
enum EndType { E_FRONT = 0, E_PILLAR, E_DOOR, E_OPENING };

struct Leg {
  const char *name;
  real hdg;         // Soll-Richtung in Grad (Start = 0, links = +)  <- wird vom Regler benutzt
  real speed;       // Tempo m/s (Info; der Regler hat das Tempo je Etappe fest eingebaut, wie core.js)
  int follow;       // Follow (Info)
  real wall;        // Sollabstand Wand (Info)
  real minDist, maxDist;  // Weg-Fenster in m (Info)
  int end;          // EndType (Info)
  real frontStop;   // Ende vorne bei diesem Abstand (Info)
  int fuse;         // Info
  real pass;        // Info
  real noAvoid;     // Info
  int openReq;      // 2 = erst wenn beide Seitenwaende weg sind (Info)
  int wideFollow;   // Info
  real wideWall;    // Info
  int wallCheck;    // Info
  int side;         // Info
  real thresh;      // Info
  real after;       // Info
  int center;       // Info
  real slowFromD, slowFromV, slowFirstD, slowFirstV;   // Info
  int relToLeg0;    // Info
};

// Regelwerte (in der Simulation getestet; nur aendern, wenn du weisst warum)
struct Gains {
  real corrW;       // Gangbreite m (Startwert, wird beim Start gemessen)
  real accel;       // Tempo-Rampe m/s^2
  real kpHdg, kdHdg, kiHdg, iMax;   // Richtungsregler (schwach, weil die Drehung nur 10 mal pro Sekunde gemessen wird)
  // Drehen auf der Stelle: fahren, anhalten, warten, messen, wiederholen
  real turnDbig;    // PWM ueber der Haftreibung bei grossen Drehungen
  real turnDfine;   // PWM ueber der Haftreibung bei kurzen Stoessen
  real turnTol;     // fertig, wenn die Richtung weniger als so viele Grad daneben liegt
  real turnSettle;  // Wartezeit nach einem Stoss in s, bis die Richtung ruhig gemessen ist
  real turnGe;      // Startwert Grad pro Sekunde Stosslaenge
  real turnD0;      // Anlaufzeit in s, die ein Stoss braucht, bevor das Auto sich dreht
  real turnBig;     // Grad: darueber wird durchgehend gedreht, darunter mit kurzen Stoessen
  real turnDmin;    // kuerzester Stoss in s
};

// Ein LiDAR-Punkt: Winkel in Grad (0 = vorne, gegen den Uhrzeigersinn +; -180..360 erlaubt), Abstand in m (0 = kein Echo)
struct ReglerPunkt { float a; float d; };
struct ReglerOut { real pwmL, pwmR; };

enum Phase { PH_CALIB = 0, PH_TTEST, PH_PAUSE, PH_TURN, PH_DRIVE, PH_BRAKE, PH_DONE, PH_FAULT };
static const char *PHASE_NAME[] = {"KALIBRIEREN", "DREHTEST", "PAUSE", "DREHEN", "FAHRT", "BREMSEN", "ZIEL", "STOERUNG"};

struct Wall { bool valid; int n; real span, d, angle; };
struct Feat {
  real leftDist, rightDist, leftAngle, rightAngle, frontFree, width, offset, leftNear, rightNear;
  int doorValid; real doorX, frameLat, frameX;
  real gapWallRef, gapBehind, gapAhead;
};
struct Wechsel { int leg; real t; real odo; const char *why; };

class Regler {
public:
  static const int WECHSEL_N = 16;

  void init(const Leg *r, int n, const Gains &g, real lidarX, real lidarY, real u0, real kV) {
    route = r; routeN = n; G0 = g; mx = lidarX; my = lidarY; U0 = u0; KV = kV; reset();
  }
  void reset() {
    C = G0; phase = PH_CALIB; legIdx = 0; hdg = 0; rate = 0; timer = 0;
    yawBase = 0; yawRate = 0; yawSlope = 0; yawT = -1; yawPer = 0.1_r; yawQ = 0; yawOk = 0; lastA = -1; hT = 0; hQ = 0; vEst = 0;
    tkMode = 3; tkT = 0; tkDir = 1; tkDur = 0; tkExp = 0; tkH0 = 0; tkAim = 0; tkFix = 0; tkGe = C.turnGe; tkD = C.turnDfine; tkLast = -9; turnDone = 0; tNow = 0;
    for (int i = 0; i < 360; i++) { yPrev[i] = 0; yWarp[i] = 0; yCur[i] = 0; }
    turnFric = 0.25_r; speedCmd = 0; iHdg = 0; odo = 0; lat = 0; shift = 0; mode = 0; gapPhase = 0;
    info = "LiDAR kalibrieren"; trigger = ""; swCount = 0;
    for (int i = 0; i < 360; i++) { scan[i] = 0; scanAge[i] = -99; px[i] = 0; py[i] = 0; valid[i] = 0; }
    memset(&f, 0, sizeof f); f.frontFree = 12; memset(&wl, 0, sizeof wl); memset(&wr, 0, sizeof wr); memset(&wf, 0, sizeof wf);
    lastL = lastR = 0; kV = KV; u0 = U0; stillT = 0; hdgErr = 0; cmdHdg = 0;
    featureT = -1; openCount = 0; hallSeen = 0; pillarSeen = 0; pillarCount = 0; gapWallRef = 3.3_r; gapRefReady = 0; frameX = 99;
    doorSeen = 0; ttStep = 0; ttP = 0.1_r; ttWait = 0; ttH = 0; moveN = 0; waitT = 0; prevFront = 0; passClear = 0; doorArmT = 0; curT = 0;
  }
  // Aussenstoerung (z. B. LiDAR liefert nichts): Motoren aus, Phase STOERUNG
  void fault(const char *why) { phase = PH_FAULT; info = why; }

  ReglerOut step(real dt, real t, const ReglerPunkt *pts, int npts) {
    curT = t; tNow = t; timer += dt;
    for (int k = 0; k < npts; k++) {
      real a = fmodf(pts[k].a + 360.0f, 360.0f);
      int i = (int)floor(a + 0.5f) % 360; if (i < 0) i += 360;
      if (lastA >= 0 && absr(a - lastA) > 180) yawRev(t);   // eine Umdrehung fertig: Drehung gegen die letzte messen
      lastA = a;
      // Der echte A3 liefert mehrere Punkte pro Grad: ein Punkt ohne Echo (0) loescht keinen frischen guten Wert im gleichen Grad
      if (pts[k].d <= 0 && scan[i] > 0 && t - scanAge[i] < (real)0.15) continue;
      scan[i] = pts[k].d; scanAge[i] = t;
    }
    yawNow(t);
    // Tempo aus dem Motorbefehl geschaetzt: nur fuer die Verschiebung des alten Bildes beim Drehvergleich (und als Weg-Anzeige)
    { real um = (lastL + lastR) / 2, vmod = maxr(0, um - u0) * kV; vEst += clampr((vmod - vEst) * dt / 0.4_r, -0.1_r, 0.1_r); if (phase == PH_DRIVE) odo += maxr(0, vEst) * dt; }
    bool fresh = (t - featureT >= 0.05_r) || featureT < 0;
    if (fresh) features(t);
    Wall &l = wl, &r = wr, &b = wf;
    if (phase == PH_DONE || phase == PH_FAULT) return output(0, 0, dt);
    // Letzte Wegmarke beendet die Fahrt; das Auto rollt noch aus, bevor es als "fertig" gilt.
    if (phase == PH_BRAKE) { if (timer > 0.7_r && absr(rate) < 4) phase = PH_DONE; return output(0, 0, dt); }
    if (phase == PH_CALIB) {
      if (timer > 1.5_r) {
        real ang = 0; int n = 0; if (l.valid) { ang += l.angle; n++; } if (r.valid) { ang += r.angle; n++; }
        if (n) { yawBase -= hdg + ang / n; hdg = -ang / n; }
        if (l.valid && r.valid) C.corrW = l.d + r.d;
        phase = PH_TTEST; timer = 0; ttH = hdg; calInfo = "LiDAR-Wandwinkel und Gangbreite gemessen"; info = calInfo;
      }
      return output(0, 0, dt);
    }
    if (phase == PH_TTEST) {
      if (ttStep == 0) {
        ttP += 0.25_r * dt; moveN = absr(rate) > 4 ? moveN + 1 : 0;
        if (moveN >= 2 || ttP >= 0.95_r) { turnFric = clampr(ttP - 0.05_r, 0.15_r, 0.9_r); ttStep = 1; ttWait = 0; ttPB = ttP; return output(0, 0, dt); }
        return output(-ttP, ttP, dt);
      }
      if (ttStep == 1) { ttWait += dt; if (ttWait > 0.5_r) { ttStep = 2; ttWait = 0; } return output(0, 0, dt); }
      real p = turnTo(ttH, dt);
      if (turnDone) { ttWait += dt; if (ttWait > 0.1_r) startLeg(0); } else ttWait = 0;
      return output(-p, p, dt);
    }
    if (phase == PH_PAUSE) {
      if (timer > 0.8_r && !tkFix) { tkFix = 1; yawFix(t, 1); }
      if (timer > 1.2_r) { phase = PH_TURN; timer = 0; tkFix = 0; }
      return output(0, 0, dt);
    }
    if (phase == PH_TURN) {
      real p = turnTo(route[legIdx + 1].hdg, dt);
      if (!turnDone) timer = 0; else if (timer > 0.1_r) startLeg(legIdx + 1);
      return output(-p, p, dt);
    }
    // ---------------- Fahrt ----------------
    const int idx = legIdx; const Leg &L = route[idx]; real e = wrap180r(hdg - L.hdg); hdgErr = e;
    if (timer > 130) { phase = PH_FAULT; info = "Sicherheitsstopp: Wegmarke fehlt"; return output(0, 0, dt); }
    // Die Richtung mit den Seitenwaenden nachfuehren (Wand ist in Etappen-Koordinaten waagrecht).
    real wa = 0; int wn = 0;
    if (absr(e) < 12 && absr(rate) < 12 && mode == 0) {
      if (l.valid && l.d < 6) { wa += l.angle; wn++; }
      if (r.valid && r.d < 6) { wa += r.angle; wn++; }
      if (wn) { real cw = clampr(wa / wn, -3, 3) * dt * 1.2_r; hdg -= cw; yawBase -= cw; }
    }
    // Zusaetzlich alle 0,4 s die Richtung des ganzen Raums (Wandrichtung modulo 90 Grad) einrechnen
    if (t - hT > 0.4_r && absr(rate) < 20 && mode != 2) { hT = t; yawFix(t, 0.6_r); }
    real lateral = 0;
    if (idx == 0 || idx == 6) {
      if (l.valid && r.valid && absr(l.d + r.d - C.corrW) < 0.7_r) lateral = (r.d - l.d) / 2;
      else if (l.valid && l.d < C.corrW) lateral = C.corrW / 2 - l.d;
      else if (r.valid && r.d < C.corrW) lateral = r.d - C.corrW / 2;
    }
    if (idx == 2 && l.valid) lateral = 1.25_r - l.d;
    if (idx == 3 && l.valid) lateral = 1.6_r - l.d;
    if (idx == 4 && l.valid && l.d > 4.5_r) lateral = 6.4_r - l.d;
    lat += clampr(lateral - lat, -dt * 1.5_r, dt * 1.5_r);
    if (fresh && absr(e) < 12) {
      if (idx == 0) {
        trigger = "Beide Gangwaende enden, danach Stirnwand";
        if (f.leftNear > C.corrW / 2 + 0.8_r && f.rightNear > C.corrW / 2 + 0.8_r) openCount++; else openCount = 0;
        if (openCount >= 3) hallSeen = 1;
        if (hallSeen && b.valid && b.d < 1.9_r) { endLeg("Halle offen und Stirnwand erreicht"); return output(0, 0, dt); }
      }
      if (idx == 1) { trigger = "Nordwand 1,2 m"; if (b.valid && b.d < 1.2_r) { endLeg("Nordwand erreicht"); return output(0, 0, dt); } }
      if (idx == 2) { trigger = "Ostwand 1,6 m"; if (b.valid && b.d < 1.6_r) { endLeg("Ostwand erreicht"); return output(0, 0, dt); } }
      if (idx == 3) {
        trigger = "Pfeiler rechts, danach Suedwand-Abstand 6,4 m";
        if (f.rightNear < 3.3_r) pillarCount++; else pillarCount = 0;
        if (pillarCount >= 3) pillarSeen = 1;
        if (pillarSeen && b.valid && b.d < 6.4_r && b.d > 4) { endLeg("Pfeilerreihe passiert, Suedwand-Abstand erreicht"); return output(0, 0, dt); }
      }
      if (idx == 4) { trigger = "Westwand 3,3 m"; if (b.valid && b.d < 3.3_r) { endLeg("Westwand erreicht"); return output(0, 0, dt); } }
      if (idx == 5) {
        trigger = "Gangoeffnung: Mitte zwischen den Wandkanten";
        // Wandabstand nach dem Bremsen/Drehen lernen, unabhaengig vom geschaetzten Weg.
        if (l.valid && l.d > 2 && l.d < 4.5_r && absr(l.angle) < 8) {
          gapWallRef = gapRefReady ? gapWallRef + 0.1_r * (l.d - gapWallRef) : l.d; gapRefReady = 1;
        }
        f.gapWallRef = gapWallRef;
        // Die zwei Kanten der Oeffnung in der Westwand suchen.
        real behind = -99, ahead = 99;
        memset(hist, 0, sizeof hist);
        for (int i = 0; i < 360; i++) {
          if (!valid[i] || absr(py[i] - gapWallRef) > 0.23_r) continue;
          int bin = (int)floor((px[i] + 8) / 0.15_r); if (bin >= 0 && bin < 108) hist[bin]++;
        }
        // Einzelne Pfostenechos wegfiltern: die Oeffnung liegt zwischen zusammenhaengenden Wandstuecken.
        for (int j = 2; j < 106; j++) {
          int occupied = 0; for (int k = -2; k <= 2; k++) if (hist[j + k] > 0) occupied++;
          if (occupied < 4) continue;
          real x = (j + 0.5_r) * 0.15_r - 8; if (x < 0 && x > behind) behind = x; if (x >= 0 && x < ahead) ahead = x;
        }
        f.gapBehind = behind; f.gapAhead = ahead;
        real gw = ahead - behind;
        if (behind > -5 && ahead < 5 && absr(gw - C.corrW) < 0.9_r && absr((ahead + behind) / 2) < 0.20_r) openCount++; else openCount = 0;
        if (openCount >= 2) { endLeg("Mitte der Gangoeffnung aus Wandkanten"); return output(0, 0, dt); }
      }
      if (idx == 6) {
        trigger = "Tuerpfosten erkannt, 0,6 m hinter dem Rahmen";
        if (f.doorValid) {
          frameX = f.doorX; f.frameX = frameX;
          if (doorSeen == 1 && frameX > 0.2_r && absr(e) < 20 && absr(f.frameLat) < 0.65_r) { openCount++; if (openCount >= 2) doorSeen = 2; }
        }
        if (doorSeen == 0) {
          if (!f.doorValid && l.valid && r.valid && absr(l.d + r.d - C.corrW) < 0.5_r && absr(f.leftNear - C.corrW / 2) < 0.5_r && absr(f.rightNear - C.corrW / 2) < 0.5_r) doorArmT += 0.05_r; else doorArmT = 0;
          if (doorArmT > 0.5_r) doorSeen = 1;
        }
        if (doorSeen == 2 && f.doorValid && absr(e) < 20 && absr(f.frameLat) < 0.65_r && frameX < -0.58_r) { endLeg("Start-Tuerrahmen 0,6 m hinter dem Auto"); return output(0, 0, dt); }
        // Die Treppenstufe (Aufgang) sieht man, auch wenn der Abgang daneben nicht sichtbar ist.
        if (doorSeen >= 1 && !f.doorValid && b.n > 12 && b.span > 0.9_r && absr(b.angle) < 12 && b.d > 0.15_r && b.d < 0.8_r) {
          memset(hist, 0, sizeof hist);
          for (int i = 0; i < 360; i++) if (valid[i] && absr(px[i] - b.d) < 0.1_r && absr(py[i]) < 2.5_r) { int bin = (int)floor((py[i] + 3) / 0.15_r); if (bin >= 0 && bin < 240) hist[bin]++; }
          int riser = 0;
          for (int j = 0; j < 34; j++) { int occupied = 0; for (int k = 0; k < 7; k++) if (hist[j + k] > 0) occupied++; if (occupied >= 6) riser = 1; }
          if (riser) { phase = PH_FAULT; info = "Sicherheitsstopp: Treppenstufe vor dem Auto, Zielrahmen nicht bestaetigt"; return output(0, 0, dt); }
        }
      }
    }
    real speed = (idx == 0 || idx == 6) ? 1.36_r : (idx == 2 ? 1.12_r : (idx == 5 ? 0.55_r : 0.95_r));
    if (idx == 0 && timer < 4) speed = 0.65_r;
    if (idx == 6 && doorSeen == 2) speed = 0.55_r;
    if (b.valid && (idx == 1 || idx == 2 || idx == 4 || (idx == 0 && hallSeen))) {
      real stop = idx == 1 ? 1.2_r : (idx == 2 ? 1.6_r : (idx == 4 ? 3.3_r : 1.9_r));
      speed = minr(speed, 0.25_r + sqrt(maxr(0, b.d - stop) * 1.2_r));
    }
    // Hindernispruefung (Schlauch vor dem Auto) und feste Suche nach einer Ausweichspur; keine Spur = warten.
    bool isEndWall = b.valid && absr(f.frontFree - b.d) < 0.45_r && (idx == 1 || idx == 2 || idx == 4 || (idx == 0 && hallSeen) || idx == 3);
    real range = 1.6_r + speedCmd * 0.9_r;
    bool doorGuard = (idx == 0 || idx == 6) && f.doorValid && f.doorX > -1.5_r && f.doorX < 3.5_r;
    if (doorGuard && mode == 2) shift = clampr(shift, -0.35_r, 0.35_r);
    if (mode == 2) {
      // Gewaehlte Seite halten, bis das Hindernis hinter der alten Mittellinie liegt.
      int stillAlong = 0;
      for (int i = 0; i < 360; i++) if (valid[i] && px[i] > -0.9_r && px[i] < 2 && absr(py[i] + lat) < 0.55_r) stillAlong++;
      if (stillAlong > 1) passClear = 0; else passClear += dt;
      if (gapPhase == 1 && passClear > 0.7_r) { mode = 0; shift = 0; passClear = 0; waitT = 0; }
    }
    if (!isEndWall && f.frontFree < range && mode != 2) {
      waitT += dt; speed = minr(speed, maxr(0, (f.frontFree - 0.85_r) * 0.65_r));
      if (waitT > 5) {
        real best = 99, bestCost = 99; bool found = false;
        for (int k = -5; k <= 5; k++) {
          real target = doorGuard ? k * 0.07_r : lat + k * 0.25_r, o = target - lat;
          if (absr(o) < (doorGuard ? 0.21_r : 0.75_r)) continue;
          if (o > f.leftDist - 0.4_r || -o > f.rightDist - 0.4_r) continue;
          if ((idx == 2 || idx == 3 || idx == 4) && o < -0.4_r) continue;
          bool clear = true;
          for (int i = 0; i < 360; i++) {
            if (!valid[i] || px[i] < 0.08_r || px[i] > 2.8_r) continue;
            real yy = o * minr(1, px[i] / minr(0.7_r, maxr(0.23_r, f.frontFree * 0.9_r)));
            if (absr(py[i] - yy) < (doorGuard ? 0.22_r : 0.43_r)) { clear = false; break; }
          }
          real cost = absr(o) + (shift * o < 0 ? 0.5_r : 0);
          if (clear && cost < bestCost) { best = o; bestCost = cost; found = true; }
        }
        if (found) { shift = lat + best; mode = 2; gapPhase = 0; passClear = 0; }
        else { mode = 1; speed = 0; }
      }
    } else if (mode != 2) { waitT = 0; if (mode == 1) mode = 0; }
    real off = clampr((shift - lat) * 32, -35, 35);
    if (mode == 2) {
      if (absr(shift - lat) < 0.08_r) gapPhase = 1;
      off = gapPhase == 0 ? signr(shift - lat) * 85 : clampr(atan2(shift - lat, 0.5_r) * R2D, -35, 35);
      real turnErr = wrap180r(L.hdg + off - hdg);
      if (absr(turnErr) > 3 && f.frontFree < 1.4_r) { real p = turnTo(L.hdg + off, dt); speedCmd = 0; return output(-p, p, dt); }
      // Der Schlauch folgt der echten Nase, solange die gewaehlte Spur gefahren wird.
      real noseFree = 12; real he = (hdg - L.hdg) * D2R, co = cos(he), si = sin(he);
      for (int i = 0; i < 360; i++) {
        if (!valid[i]) continue;
        real x = px[i] * co + py[i] * si, y = -px[i] * si + py[i] * co;
        if (x > 0 && absr(y) < 0.19_r) { real fr = x - sqrt(0.19_r * 0.19_r - y * y); if (fr < noseFree) noseFree = fr; }
      }
      speed = minr(0.6_r, maxr(0, (noseFree - 0.04_r) * 0.9_r));
      if (noseFree < 0.12_r && speedCmd < 0.05_r) { waitT += dt; if (waitT > 1) { mode = 0; shift = 0; waitT = 0.2_r; } } else waitT = 0;
    }
    if (mode != 2) { if (f.leftNear < 0.3_r) off -= 25; if (f.rightNear < 0.3_r) off += 25; }
    // Die Suedwand begrenzt die nicht sichtbare Pflanzgrube: rechtzeitig nach Sueden lenken.
    if (idx == 4 && l.valid && l.d > 7.1_r) off = maxr(off, 30);
    f.offset = shift; cmdHdg = L.hdg + off;
    real err = wrap180r(cmdHdg - hdg);
    if (absr(err) > 25) speed = minr(speed, 0.25_r);
    speed = minr(speed, speedCmd + C.accel * dt); speedCmd = speed;
    if (speed < 0.01_r) return output(0, 0, dt);
    iHdg = clampr(iHdg + err * C.kiHdg * dt, -C.iMax, C.iMax);
    real turn = clampr(err * C.kpHdg - rate * C.kdHdg + iHdg, -0.45_r, 0.45_r);
    // Beide Seiten werden gemeinsam nach unten verschoben, wenn eine ueber 1 kaeme: so bleibt immer Reserve zum Lenken.
    real base = minr(1, u0 + speed / kV); real pl = base - turn, pr = base + turn; real over = maxr(pl, pr) - 1;
    if (over > 0) { pl -= over; pr -= over; }
    return output(clampr(pl, -1, 1), clampr(pr, -1, 1), dt);
  }

  // ---- Zustand (lesbar fuer Anzeige/Protokoll) ----
  int phase = PH_CALIB, legIdx = 0, mode = 0, gapPhase = 0;
  real hdg = 0, rate = 0, timer = 0, speedCmd = 0, odo = 0, lat = 0, shift = 0, vEst = 0, cmdHdg = 0, hdgErr = 0;
  real turnFric = 0.25_r, iHdg = 0, lastL = 0, lastR = 0, kV = 1.45_r, u0 = 0.14_r, stillT = 0, ttPB = 0;
  real yawBase = 0, yawRate = 0, yawSlope = 0, yawT = -1, yawPer = 0.1_r, yawQ = 0, hQ = 0;   // Richtung aus dem LiDAR
  int yawOk = 0, turnDone = 0;
  const char *info = "", *trigger = "", *calInfo = "";
  Feat f; Wall wl, wr, wf;
  Wechsel sw[WECHSEL_N]; int swCount = 0;   // Etappenwechsel (die ersten 16)
  Gains C;

private:
  const Leg *route = nullptr; int routeN = 0; Gains G0; real mx = 0, my = 0, U0 = 0.14_r, KV = 1.45_r;
  real scan[360], scanAge[360], px[360], py[360]; uint8_t valid[360]; int16_t hist[240];
  real yPrev[360], yWarp[360], yCur[360], hx[360], hy[360], hS[90]; int16_t hCnt[640], hCnt2[640];
  real featureT = -1, curT = 0, tNow = 0, lastA = -1, hT = 0, tkT = 0, tkDur = 0, tkExp = 0, tkH0 = 0, tkGe = 40, tkD = 0.04_r, tkLast = -9, gapWallRef = 3.3_r, frameX = 99, ttP = 0.1_r, ttWait = 0, ttH = 0, waitT = 0, prevFront = 0, passClear = 0, doorArmT = 0;
  int tkMode = 3, tkDir = 1, tkAim = 0, tkFix = 0, openCount = 0, hallSeen = 0, pillarSeen = 0, pillarCount = 0, gapRefReady = 0, doorSeen = 0, ttStep = 0, moveN = 0;
  static constexpr real D2R = 0.017453292519943295_r, R2D = 57.29577951308232_r;
  static const int YS = 30;   // Suchbereich der Drehung pro Umdrehung in Grad

  // ---- Richtung nur aus dem LiDAR ----
  // Bei jeder fertigen Umdrehung wird das 360-Grad-Abstandsbild mit dem der letzten Umdrehung verglichen: um wie viele
  // Grad muss man es schieben, damit es passt? Das ist die Drehung des Autos. Das alte Bild wird vorher um den geschaetzten
  // Fahrweg und die Verschiebung des LiDAR (sitzt vor der Drehachse) verschoben.
  real yawCost(real sh) {   // mittlere begrenzte quadratische Abweichung, wenn das alte Bild um sh Grad geschoben wird
    int f0 = (int)floor(sh); real fr = sh - f0, c = 0; int n = 0;
    for (int i = 0; i < 360; i++) {
      real cc = yCur[i]; if (cc <= 0) continue;
      int j = i + f0; if (j < 0) j += 360; else if (j >= 360) j -= 360;
      real pp = yWarp[j]; if (pp <= 0) continue;
      if (fr > 0) { int k = j + 1; if (k >= 360) k -= 360; real p2 = yWarp[k]; if (p2 <= 0 || absr(p2 - pp) > 0.3_r) continue; pp += fr * (p2 - pp); }
      real d = cc - pp, q = d * d; c += q < 0.04_r ? q : 0.04_r; n++;
    }
    return n >= 100 ? c / n : 1;
  }
  void yawWarp(real dx, real dy) {   // altes Bild, gesehen von einem LiDAR, der um dx nach vorne und dy nach links gewandert ist
    if (dx * dx + dy * dy < 1e-4_r) { for (int j = 0; j < 360; j++) yWarp[j] = yPrev[j]; return; }
    for (int j = 0; j < 360; j++) yWarp[j] = 0;
    for (int j = 0; j < 360; j++) {
      real r = yPrev[j]; if (r <= 0) continue;
      real x = r * cos(j * D2R) - dx, y = r * sin(j * D2R) - dy;
      int b = (int)floor(atan2(y, x) * R2D + 0.5_r); if (b < 0) b += 360; if (b >= 360) b -= 360;
      real r2 = sqrt(x * x + y * y); if (yWarp[b] <= 0 || r2 < yWarp[b]) yWarp[b] = r2;
    }
  }
  real yawGN(real sh) {   // Gauss-Newton: cur(i) = prev(i + sh); 99 = zu wenig Struktur im Bild
    for (int it = 0; it < 2; it++) {
      int f0 = (int)floor(sh); real fr = sh - f0, srg = 0, sgg = 0;
      for (int i = 0; i < 360; i++) {
        real cc = yCur[i]; if (cc <= 0) continue;
        int j = i + f0; if (j < 0) j += 360; else if (j >= 360) j -= 360;
        int jm = j > 0 ? j - 1 : 359, j1 = j < 359 ? j + 1 : 0, j2 = j1 < 359 ? j1 + 1 : 0;
        real pm = yWarp[jm], p0 = yWarp[j], p1 = yWarp[j1], p2 = yWarp[j2];
        if (pm <= 0 || p0 <= 0 || p1 <= 0 || p2 <= 0 || absr(p2 - pm) > 0.5_r) continue;
        real pp = p0 + fr * (p1 - p0), g = (1 - fr) * (p1 - pm) * 0.5_r + fr * (p2 - p0) * 0.5_r, r = cc - pp;
        if (r > 0.2_r || r < -0.2_r) continue;
        srg += r * g; sgg += g * g;
      }
      if (sgg < 1e-4_r) return 99;
      sh += clampr(srg / sgg, -1, 1);
    }
    return sh;
  }
  void yawRev(real t) {
    int nc = 0;
    for (int i = 0; i < 360; i++) { yCur[i] = (scan[i] > 0 && t - scanAge[i] < 0.14_r) ? scan[i] : 0; if (yCur[i] > 0) nc++; }
    real T = t - yawT;
    if (yawT >= 0 && T > 0.05_r && T < 0.3_r && nc > 120) {
      real dx = vEst * T;
      yawWarp(dx, 0);
      real best = 1e9_r; int bs = 0;
      for (int s = -YS; s <= YS; s++) { real m = yawCost((real)s); if (m < best) { best = m; bs = s; } }
      real dlt = 0; int ok = 0;
      if (best < 0.03_r && bs > -YS && bs < YS) {
        real sh = yawGN((real)bs);
        // Der LiDAR sitzt mx vor der Drehachse: eine Drehung schiebt ihn auch zur Seite. Nochmal mit dieser Verschiebung.
        if (sh != 99 && absr(sh) > 0.5_r) { yawWarp(dx - my * sh * D2R, mx * sh * D2R); sh = yawGN(sh); }
        if (sh != 99 && absr(sh - bs) <= 1.5_r) { dlt = sh; ok = 1; }
      }
      yawQ = best; yawOk = ok;
      real rateM = ok ? dlt / T : yawRate * 0.5_r; if (!ok) dlt = rateM * T;
      real sl = ok ? clampr((rateM - yawRate) / T, -200, 200) : 0;
      yawSlope = 0.5_r * yawSlope + 0.5_r * sl; yawRate = rateM; yawBase += dlt;
    } else { yawRate = 0; yawSlope = 0; }
    yawT = t; yawPer = (T > 0.05_r && T < 0.3_r) ? T : 0.1_r;
    for (int i = 0; i < 360; i++) yPrev[i] = yCur[i];
  }
  // Absolute Richtung aus dem Raum: die Waende liegen entlang der Etappen-Achsen. Die schaerfste Linienschar des Bildes
  // (Hough ueber -45..45 Grad, beide Wandrichtungen) gibt die Richtung modulo 90 Grad. Ergebnis nahe bei hdg, oder 99.
  real wallHeading(real t) {
    int n = 0;
    for (int i = 0; i < 360; i++) { real d = scan[i]; if (d <= 0.15_r || t - scanAge[i] > 0.25_r) continue; hx[n] = d * cos(i * D2R) + mx; hy[n] = d * sin(i * D2R) + my; n++; }
    if (n < 120) return 99;
    real best = -1, sum = 0; int bi = 0;
    for (int k = 0; k < 90; k++) {
      real th = (k - 45) * D2R, c = cos(th), sn = sin(th);
      memset(hCnt, 0, sizeof hCnt); memset(hCnt2, 0, sizeof hCnt2);
      for (int i = 0; i < n; i++) {
        int a = (int)floor((hx[i] * c + hy[i] * sn) * 25 + 320), b = (int)floor((-hx[i] * sn + hy[i] * c) * 25 + 320);
        if (a >= 0 && a < 640) hCnt[a]++; if (b >= 0 && b < 640) hCnt2[b]++;
      }
      real sc = 0; for (int j = 0; j < 640; j++) sc += (real)hCnt[j] * hCnt[j] + (real)hCnt2[j] * hCnt2[j];
      hS[k] = sc; sum += sc; if (sc > best) { best = sc; bi = k; }
    }
    hQ = best / (sum / 90);
    if (hQ < 1.25_r || bi == 0 || bi == 89) return 99;
    real a = hS[bi - 1], b = hS[bi], c = hS[bi + 1], den = a - 2 * b + c, th = (real)(bi - 45);
    if (den < -1e-9_r) th += clampr(0.5_r * (a - c) / den, -0.5_r, 0.5_r);
    real h = -th; while (h - hdg > 45) h -= 90; while (h - hdg < -45) h += 90;
    return h;
  }
  void yawFix(real t, real gain) {   // die gezaehlte Richtung zur Wandrichtung ziehen
    real h = wallHeading(t); if (h == 99 || absr(h - hdg) > 30) return;
    real d = gain * (h - hdg); yawBase += d; hdg += d;
  }
  void yawNow(real t) {   // Richtung und Drehrate jetzt = letzte Messung + Fortschreibung bis jetzt
    real T = yawPer, u = minr(t - (yawT - T), 0.5_r), u0h = T / 2, sl = yawSlope;
    rate = yawRate + sl * u;
    hdg = yawBase + yawRate * (u - u0h) + sl * (u * u - u0h * u0h) / 2;
  }
  ReglerOut output(real l, real r, real dt) {
    lastL = l; lastR = r; stillT = (absr(l) + absr(r) < 0.01_r) ? stillT + dt : 0;
    ReglerOut o; o.pwmL = l; o.pwmR = r; return o;
  }
  void fit(int side, Wall &dest) {
    memset(hist, 0, sizeof hist); int maxN = 0, mode_ = 0;
    for (int i = 0; i < 360; i++) {
      if (!valid[i]) continue;
      real x = side == 0 ? py[i] : px[i], y = side == 0 ? px[i] : py[i];
      if (side == 0 ? (absr(x) > 2.4_r || y < 0.3_r || y > 11.8_r) : (x < -2.8_r || x > 3.4_r || y * side < 0.3_r || y * side > 11.8_r)) continue;
      int b = (int)floor((side == 0 ? y : side * y) * 10); if (b >= 0 && b < 240) hist[b]++;
    }
    for (int b = 3; b < 119; b++) { int n = hist[b - 1] + hist[b] + hist[b + 1]; if (n > maxN) { maxN = n; mode_ = b; } }
    int n = 0, nc = 0, coverage = 0; real sx = 0, sy = 0, sxx = 0, sxy = 0, mn = 99, mxv = -99;
    for (int i = 0; i < 360; i++) {
      if (!valid[i]) continue;
      real x = side == 0 ? py[i] : px[i], y = side == 0 ? px[i] : py[i];
      if (side == 0 ? absr(x) > 2.4_r : (x < -2.8_r || x > 3.4_r)) continue;
      if (absr((side == 0 ? y : side * y) - (mode_ + 0.5_r) / 10) > 0.18_r) continue;
      n++; if (absr(x) < 0.5_r) nc++;
      if (side == 0 && x >= -1 && x < 1) coverage |= 1 << (int)floor((x + 1) * 4);
      sx += x; sy += y; sxx += x * x; sxy += x * y; if (x < mn) mn = x; if (x > mxv) mxv = x;
    }
    int bins = 0; for (int j = 0; j < 8; j++) if (coverage & (1 << j)) bins++;
    real den = n * sxx - sx * sx, slope = den > 1e-6_r ? (n * sxy - sx * sy) / den : 0;
    dest.n = n; dest.span = mxv - mn; dest.d = n ? absr((sy - slope * sx) / n) : 0; dest.angle = atan(slope) * R2D;
    dest.valid = n > 10 && mxv - mn > (side == 0 ? 1.35_r : 1.7_r) && absr(slope) < 0.18_r && (side != 0 || (mn < -0.5_r && mxv > 0.5_r && nc >= 5 && bins >= 6));
  }
  void features(real t) {
    real e = wrap180r(hdg - route[legIdx].hdg) * D2R;
    real front = 12, leftNear = 12, rightNear = 12;
    real ce = cos(e), se = sin(e);
    for (int i = 0; i < 360; i++) {
      valid[i] = 0; if (scan[i] <= 0 || t - scanAge[i] > 0.23_r) continue;
      real a = i * D2R + e, d = scan[i];
      real x = d * cos(a) + mx * ce - my * se, y = d * sin(a) + mx * se + my * ce;
      px[i] = x; py[i] = y; valid[i] = 1;
      if (x > 0 && absr(y) < 0.29_r && x < front) front = x;
      if (absr(x) < 0.45_r && y > 0 && y < leftNear) leftNear = y;
      if (absr(x) < 0.45_r && y < 0 && -y < rightNear) rightNear = -y;
    }
    fit(1, wl); fit(-1, wr); fit(0, wf);
    Wall &l = wl, &r = wr;
    f.leftDist = l.valid ? l.d : leftNear; f.rightDist = r.valid ? r.d : rightNear; f.leftAngle = l.angle; f.rightAngle = r.angle;
    f.frontFree = front; f.width = (l.valid && r.valid) ? l.d + r.d : 0; f.leftNear = leftNear; f.rightNear = rightNear;
    // Ein Rahmen = Paar Tuerpfosten, bezogen auf die gemessene Gangmitte.
    f.doorValid = 0; f.doorX = 99;
    if ((legIdx == 0 || legIdx == 6) && absr(rate) < 18) {
      real frameLat = (l.valid && r.valid && absr(l.d + r.d - C.corrW) < 0.6_r) ? (r.d - l.d) / 2 : lat;
      f.frameLat = frameLat;
      if (absr(frameLat) < 0.75_r) {
        real best = 99; int pairs = 0;
        for (int i = 0; i < 360; i++) {
          if (!valid[i] || absr(py[i] + frameLat - 0.9_r) > 0.12_r || px[i] < -1.5_r || px[i] > 3.5_r) continue;
          for (int j = 0; j < 360; j++) {
            if (!valid[j] || absr(py[j] + frameLat + 0.9_r) > 0.12_r || absr(px[i] - px[j]) > 0.15_r) continue;
            real fx = (px[i] + px[j]) / 2;
            if (absr(fx) < absr(best)) best = fx;
            pairs++;
          }
        }
        if (pairs > 0) { f.doorValid = 1; f.doorX = best; }
      }
    }
    featureT = t;
  }
  // Drehen auf der Stelle mit einem Drehsignal, das nur 10 mal pro Sekunde kommt und etwa 0,1 s spaet ist:
  // fahren, anhalten, warten bis die Richtung ruhig ist, messen, wiederholen. Weit vom Ziel: durchgehend drehen und frueh
  // anhalten (die Reibung bremst das Auto sofort). Nah am Ziel: kurze Stoesse, deren Laenge das Auto selbst lernt.
  real turnTo(real target, real dt) {
    if (tNow - tkLast > 0.3_r) { tkMode = 3; tkT = 0; tkAim = 0; tkFix = 0; }
    real err = wrap180r(target - hdg), ae = absr(err), dir = err >= 0 ? 1.0_r : -1.0_r;
    tkLast = tNow; tkT += dt; turnDone = 0;
    if (tkMode == 1) {
      if (dir != (real)tkDir || ae < 4 + 0.1_r * absr(rate)) { tkMode = 3; tkT = 0; return 0; }
      if (tkT > 0.5_r && absr(rate) < 6) { turnFric = clampr(turnFric + 0.02_r, 0.15_r, 0.9_r); tkT = 0.2_r; }
      return tkDir * (turnFric + C.turnDbig);
    }
    if (tkMode == 2) {
      if (tkT >= tkDur) { tkMode = 3; tkT = 0; return 0; }
      return tkDir * (turnFric + tkD);
    }
    if (tkT < C.turnSettle) return 0;
    if (!tkFix) { tkFix = 1; yawFix(tNow, 1); }
    err = wrap180r(target - hdg); ae = absr(err); dir = err >= 0 ? 1.0_r : -1.0_r;
    if (tkAim) {   // den letzten Stoss beurteilen
      real got = wrap180r(hdg - tkH0) * tkDir;
      if (got > 1.6_r * tkExp + 1.5_r) tkD = maxr(0.01_r, tkD * 0.7_r);          // zu weit: naechstes Mal sanfter stossen
      else if (got < 0.4_r * tkExp) tkD = minr(0.08_r, tkD + 0.01_r);            // kaum bewegt: haerter stossen
      if (tkDur > 0.15_r && got > 1) tkGe += 0.5_r * (clampr(got / (tkDur - C.turnD0), 15, 120) - tkGe);
      tkAim = 0;
    }
    if (ae < C.turnTol) { turnDone = 1; return 0; }
    tkDir = (int)dir; tkT = 0; tkFix = 0;
    if (ae > C.turnBig) { tkMode = 1; return dir * (turnFric + C.turnDbig); }
    tkMode = 2; tkDur = clampr(C.turnD0 + ae / tkGe, C.turnDmin, 0.6_r); tkExp = ae; tkH0 = hdg; tkAim = 1;
    return dir * (turnFric + tkD);
  }
  void startLeg(int i) {
    legIdx = i; phase = PH_DRIVE; timer = 0; odo = 0; speedCmd = 0; lat = 0; shift = 0; mode = 0; waitT = 0; passClear = 0; openCount = 0;
    hallSeen = 0; pillarSeen = 0; pillarCount = 0; gapWallRef = 3.3_r; gapRefReady = 0; doorSeen = 0; frameX = 99; iHdg = 0; prevFront = 0; tkMode = 3; tkT = 0;
    featureT = -1; for (int k = 0; k < 360; k++) scanAge[k] = -99;
  }
  void endLeg(const char *why) {
    if (swCount < WECHSEL_N) { Wechsel &w = sw[swCount]; w.leg = legIdx; w.t = curT; w.odo = odo; w.why = why; }
    swCount++;
    info = why; speedCmd = 0;
    if (legIdx == 6) { phase = PH_BRAKE; timer = 0; return; }
    phase = PH_PAUSE; timer = 0; tkMode = 3; tkT = 0; tkFix = 0;
  }
};
