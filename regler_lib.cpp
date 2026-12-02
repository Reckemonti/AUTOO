// regler_lib.cpp - der getestete Regler (regler.h, unveraendert wie im ESP32-Programm v4) als Bibliothek fuer Python.
// Wird von auto2026.py automatisch gebaut: g++ -O2 -shared -fPIC -o regler_lib.so regler_lib.cpp
// Python ruft die Funktionen ueber ctypes auf (siehe regler_py.py).
#include "regler.h"
#include "einstellungen.h"

static Regler ctl;
static ReglerPunkt pts[8192];

struct HwEinst {   // Hardware-Werte aus einstellungen.h fuer Python
  int pinLIn1, pinLIn2, pinRIn1, pinRIn2, invertL, invertR, pwmFreq, pinTaste, pinLed, pinSummer;
  float motorPwmMax, lidarWinkel, fahrzeitMax, lidarTimeout, lidarHz, u0, kV;
  float handPwmMax, handDreh, navTempo, navDrehPwm, stopAbstand, flaggeRadius;
};

extern "C" {

void r_init() { ctl.init(ROUTE, ROUTE_N, REGEL, LIDAR_X, LIDAR_Y, U0, KV); }
void r_reset() { ctl.reset(); }
void r_fault(const char *why) { static char b[160]; strncpy(b, why, 159); b[159] = 0; ctl.fault(b); }

// ein Regelschritt: n Punkte (Winkel Grad 0..360, 0 = vorne, links +; Distanz m, 0 = kein Echo) -> pwm[0] links, pwm[1] rechts
void r_step(double dt, double t, const float *a, const float *d, int n, double *pwm) {
  if (n > 8192) n = 8192;
  for (int i = 0; i < n; i++) { pts[i].a = a[i]; pts[i].d = d[i]; }
  ReglerOut o = ctl.step((real)dt, (real)t, pts, n);
  pwm[0] = o.pwmL; pwm[1] = o.pwmR;
}

// Zustand: z[0..] = phase, legIdx, mode, hdg, cmdHdg, rate, odo, lat, shift, frontFree, leftDist, rightDist, swCount, speedCmd
void r_state(double *z) {
  z[0] = ctl.phase; z[1] = ctl.legIdx; z[2] = ctl.mode; z[3] = ctl.hdg; z[4] = ctl.cmdHdg; z[5] = ctl.rate; z[6] = ctl.odo;
  z[7] = ctl.lat; z[8] = ctl.shift; z[9] = ctl.f.frontFree; z[10] = ctl.f.leftDist; z[11] = ctl.f.rightDist; z[12] = ctl.swCount;
  z[13] = ctl.speedCmd;
}
const char *r_info() { return ctl.info ? ctl.info : ""; }
const char *r_phase_name(int p) { return (p >= 0 && p <= PH_FAULT) ? PHASE_NAME[p] : "?"; }

// Etappenwechsel i: w[0] leg, w[1] t, w[2] odo; Rueckgabe = Grund
const char *r_wechsel(int i, double *w) {
  if (i < 0 || i >= Regler::WECHSEL_N || i >= ctl.swCount) return "";
  w[0] = ctl.sw[i].leg; w[1] = ctl.sw[i].t; w[2] = ctl.sw[i].odo; return ctl.sw[i].why ? ctl.sw[i].why : "";
}

// Strecke: Anzahl, Name, Fenster min/max
int r_route_n() { return ROUTE_N; }
const char *r_route_name(int i) { return (i >= 0 && i < ROUTE_N) ? ROUTE[i].name : ""; }
void r_route_win(int i, double *w) { if (i >= 0 && i < ROUTE_N) { w[0] = ROUTE[i].minDist; w[1] = ROUTE[i].maxDist; w[2] = ROUTE[i].hdg; } }

void r_hw(HwEinst *h) {
  h->pinLIn1 = PIN_L_IN1; h->pinLIn2 = PIN_L_IN2; h->pinRIn1 = PIN_R_IN1; h->pinRIn2 = PIN_R_IN2;
  h->invertL = INVERT_L; h->invertR = INVERT_R; h->pwmFreq = PWM_FREQ; h->pinTaste = PIN_TASTE; h->pinLed = PIN_LED;
  h->pinSummer = PIN_SUMMER; h->motorPwmMax = MOTOR_PWM_MAX; h->lidarWinkel = LIDAR_WINKEL; h->fahrzeitMax = FAHRZEIT_MAX;
  h->lidarTimeout = LIDAR_TIMEOUT; h->lidarHz = LIDAR_HZ; h->u0 = U0; h->kV = KV;
  h->handPwmMax = HAND_PWM_MAX; h->handDreh = HAND_DREH; h->navTempo = NAV_TEMPO; h->navDrehPwm = NAV_DREH_PWM;
  h->stopAbstand = STOP_ABSTAND; h->flaggeRadius = FLAGGE_RADIUS;
}

}
