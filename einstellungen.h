// =====================================================================================================
//  Auto 2026 - Raspberry Pi 4 - EINSTELLUNGEN (alles, was du anpassen darfst, steht in dieser Datei)
// =====================================================================================================
//  Nach jeder Aenderung: Programm neu starten (sudo systemctl restart auto2026). Der Regler wird dabei
//  automatisch neu uebersetzt (g++, ca. 20 s). Fehlermeldungen: journalctl -u auto2026 -n 50
//  Die Regelwerte und die Strecke sind dieselben wie im ESP32-Programm v4 (in der Simulation getestet).
// =====================================================================================================
// ===== EINSTELLUNGEN START =====   (diese Zeile nicht loeschen: der PC-Test liest den Block hier heraus)

// ---------- Motoren ----------
static const float MOTOR_PWM_MAX = 1.0f;   // hoechste PWM (0..1). 1.0 = Motoren an der vollen 12-V-Batterie (Entscheid Nico).
                                           // Der Regler schiebt beide Seiten gemeinsam nach unten, wenn eine ueber 1 kaeme: Lenk-Reserve bleibt.
static const float U0 = 0.40f;             // kleinste PWM, bei der das Auto gerade losrollt (0..1). Test 02.12.2026: unter 0,40 bewegt sich nichts.
static const float KV = 1.45f;             // Tempo-Faktor: Tempo (m/s) = (PWM - U0) * KV. Nur fuer die Weg-Schaetzung und die PWM-Berechnung.

// ---------- LiDAR (RPLIDAR A3) ----------
static const float LIDAR_X = 0.065f;       // m: der LiDAR sitzt 6,5 cm VOR der Fahrzeugmitte (Drehachse)
static const float LIDAR_Y = 0.0f;         // m: seitlich (links = +)
static const float LIDAR_WINKEL = -90.0f;  // Grad: Winkel der A3-Null-Richtung im Fahrzeug (links = +). Euer Einbau (Nico 02.12.2026):
                                           // A3-Null zeigt nach RECHTS, Kabel geht links hinaus -> -90. In der Simulation gegengeprueft.

// ---------- Regelwerte (in der Simulation getestet; nur aendern, wenn du weisst warum) ----------
static const float GANG_BREITE = 4.5f;     // Gangbreite in m. Wird beim Start mit dem LiDAR gemessen, das hier ist nur der Startwert.
// Die Drehung wird nur 10 mal pro Sekunde und etwa 0,1 s spaet gemessen: darum ist der Richtungsregler schwach und das Auto
// dreht auf der Stelle in Stoessen (fahren, anhalten, warten, messen).
//                             Gangbreite, Rampe, kp,    kd,     ki,    iMax, PWM gross, PWM fein, Toleranz Grad, Wartezeit s, Stoss Grad/s, Anlauf s, gross ab Grad, kuerzester Stoss s
static const Gains REGEL = {GANG_BREITE, 0.55f, 0.004f, 0.0012f, 0.004f, 0.35f, 0.07f, 0.04f, 2.5f, 0.3f, 40.0f, 0.1f, 15.0f, 0.08f};

// ---------- Strecke ----------
// Der Regler benutzt je Etappe die Richtung (hdg) und den Namen. Tempo, Wandabstand und Endbedingungen sind
// im Regler (regler.h) wie in der Simulation fest eingebaut; die anderen Spalten sind zur Kontrolle (gleiche Werte wie core.js ROUTE).
// Spalten: name | Richtung Grad (links +) | Tempo m/s | Wand folgen | Wandabstand m | min m | max m | Ende | vorne m | Richtungs-Korr. |
//          Ausweichen (+1 links/-1 rechts) | ohne Ausweichen erste m | Halle noetig (2) | breiter Gang: Wand | Abstand | Wand pruefen |
//          Seite | Grenze m | danach m | Tuermitte | langsam ab m | Tempo | langsam erste m | Tempo | Rueckweg rel.
static Leg ROUTE[] = {
  {"Gang hin bis in die Halle (Gangmitte)",            0,   1.20f, F_CENTER, 0,     30.0f, 85.0f, E_FRONT,   1.9f, 1,  0,  3.0f, 2, F_LEFT,  2.5f, 0, 0,  0,    0,    0, 0,     0,    0,    0,    0},
  {"Links hoch zu 4",                                  90,  0.80f, F_NONE,   0,     1.5f,  7.0f,  E_FRONT,   1.2f, 0,  0,  0,    0, 0,       0,    0, 0,  0,    0,    0, 0,     0,    0,    0,    0},
  {"Oben 4 -> 4,5 (links halten)",                     0,   1.10f, F_LEFT,   1.25f, 9.0f,  21.0f, E_FRONT,   1.6f, 1,  -1, 0,    0, 0,       0,    1, 0,  0,    0,    0, 0,     0,    0,    0,    0},
  {"Runter 4,5 -> 5 (Ostwand 1,6 m, Pfeiler rechts)",  -90, 0.80f, F_LEFT,   1.6f,  4.3f,  13.0f, E_PILLAR,  0,    1,  1,  0,    0, 0,       0,    0, -1, 3.3f, 1.4f, 0, 0,     0,    0,    0,    0},
  {"Unten 5 -> 5,5 (rechts halten)",                   180, 0.80f, F_NONE,   0,     12.0f, 23.0f, E_FRONT,   2.0f, 0,  0,  0,    0, 0,       0,    1, 0,  0,    0,    0, 0,     0,    0,    0,    0},
  {"Hoch 5,5 -> Gang",                                 90,  0.45f, F_NONE,   0,     1.0f,  8.0f,  E_OPENING, 0,    0,  0,  0,    0, 0,       0,    0, 1,  3.0f, 0.9f, 1, 0,     0,    0,    0,    0},
  {"Gang zurueck bis durch die Glastuere (Gangmitte)", 180, 1.20f, F_CENTER, 0,     30.0f, 85.0f, E_DOOR,    0,    1,  0,  3.5f, 0, F_RIGHT, 2.5f, 0, 0,  0,    0.4f, 0, -16.0f, 0.8f, 3.5f, 0.6f, 1},
};
static const int ROUTE_N = sizeof(ROUTE) / sizeof(ROUTE[0]);
// Bedeutung (wie Simulation):
//  Etappe 0: Gang hin. Ende: beide Seitenwaende weg (Halle), dann Stirnwand naeher als 1,9 m.
//  Etappe 1: hoch zu Punkt 4. Ende: Nordwand 1,2 m.
//  Etappe 2: Punkt 4 -> 4,5, links halten (1,25 m). Ende: Ostwand 1,6 m.
//  Etappe 3: runter zu Punkt 5. Ende: Pfeilerreihe rechts (naeher als 3,3 m) passiert, Suedwand-Abstand 6,4 m.
//  Etappe 4: Punkt 5 -> 5,5. Ende: Westwand 3,3 m.
//  Etappe 5: hoch zum Gang. Ende: Mitte der Gangoeffnung aus den beiden Wandkanten.
//  Etappe 6: Gang zurueck. Ende: Start-Tuerrahmen 0,6 m hinter dem Auto.


// ---------- Hardware Raspberry Pi 4 (BCM-Nummern der GPIOs, nicht die Stiftnummern) ----------
// Motortest am echten Auto (02.12.2026): Seiten waren vertauscht und beide falsch herum.
// Darum: linker Motor haengt an IN3/IN4, rechter an IN1/IN2, je mit vertauschter Richtung (Verdrahtung bleibt).
static const int PIN_L_IN1 = 19, PIN_L_IN2 = 18;   // linke Seite: L298N IN4 / IN3 (Stift 35 / 12)
static const int PIN_R_IN1 = 13, PIN_R_IN2 = 12;   // rechte Seite: L298N IN2 / IN1 (Stift 33 / 32)
static const int INVERT_L = 0, INVERT_R = 0;       // dreht eine Seite rueckwaerts statt vorwaerts: 1
static const int PWM_FREQ = 1000;                  // Hz fuer den L298N
static const int PIN_TASTE = 17;                   // Start/Stop-Taster gegen GND (Stift 11), interner Pull-up
static const int PIN_LED = 27;                     // LED mit 330 Ohm gegen GND (Stift 13)
static const int PIN_SUMMER = 22;                  // aktiver Summer (Stift 15), optional
static const float FAHRZEIT_MAX = 300.0f;          // s: nach 5 Minuten immer anhalten
static const float LIDAR_TIMEOUT = 0.5f;           // s: so lange keine Umdrehung = STOERUNG
static const float LIDAR_HZ = 10.0f;               // Soll-Drehzahl des A3 (Umdrehungen pro Sekunde)
// ---------- Handy-App: von Hand fahren (Karte scannen) und Flaggen abfahren ----------
static const float HAND_PWM_MAX = 1.00f;           // hoechste PWM beim Fahren von Hand (0..1), Joystick ganz aussen
static const float HAND_DREH = 0.55f;              // Anteil Lenken beim Joystick (0..1): mehr = dreht schneller
static const float NAV_TEMPO = 0.35f;              // m/s beim Abfahren der Flaggen
static const float NAV_DREH_PWM = 1.00f;           // PWM beim Drehen auf der Stelle. Test 02.12.2026: braucht volle Kraft.
static const float STOP_ABSTAND = 0.30f;           // m: Hindernis vorne naeher -> nicht weiter vorwaerts (Hand und Flaggen)
static const float FLAGGE_RADIUS = 0.30f;          // m: so nah = Flagge erreicht
// LIDAR_PORT steht in auto2026.py nicht hier: Standard /dev/ttyUSB0 (USB-Adapter des A3)

// ===== EINSTELLUNGEN ENDE =====
