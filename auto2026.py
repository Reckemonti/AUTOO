#!/usr/bin/env python3
"""Auto 2026 - Raspberry Pi 4 - Hauptprogramm (Version 5)

Gleiche Fahrlogik wie das ESP32-Programm v4 (regler.h unveraendert, in der Simulation getestet), neu auf dem Pi:
- RPLIDAR A3 ueber den USB-Adapter (/dev/ttyUSB0)
- L298N an den GPIOs des Pi (Pins in einstellungen.h)
- Karte (SLAM) und Live-Anzeige im Browser: http://<Pi>:8080
- Start/Stop: Taster an GPIO 17, Knopf im Browser, oder Befehl im Terminal

Aufruf: python3 auto2026.py [--port /dev/ttyUSB0] [--web 8080]
Befehle im Terminal: go, stop, s, sensor, mot, log  (oder im Browser)
Alle Einstellungen: einstellungen.h
"""
import argparse
import math
import multiprocessing as mp
import os
import queue
import signal
import sys
import threading
import time

import numpy as np

HIER = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HIER)

from regler_py import Regler          # noqa: E402
from hardware import Hardware         # noqa: E402
from lidar_a3 import LidarA3          # noqa: E402
import karte                          # noqa: E402
import navi                           # noqa: E402
from fahrtenschreiber import Fahrtenschreiber, KURZ as SCHREIBER_MODI   # noqa: E402
import kalibrieren                    # noqa: E402

MODI = ["bereit", "Countdown", "Fahrt", "Motortest", "Sensoranzeige", "Karte scannen (von Hand)", "Flaggen abfahren",
        "Standort pruefen (dreht 4x)", "Boden kalibrieren"]
# Auto-Masse ab LiDAR-Mitte (Nico, 02.12.2026): vorne 55 mm, hinten 190 mm, links/rechts 66 mm
VORNE_LIDAR, HINTEN_LIDAR, SEITE = 0.055, 0.190, 0.066
LIDAR_VOR_DREHPUNKT = 0.065                       # LiDAR sitzt so weit vor dem Drehpunkt (Bezugspunkt der Karte)
ECKE_RADIUS = math.hypot(HINTEN_LIDAR - LIDAR_VOR_DREHPUNKT, SEITE)   # weiteste Ecke vom Drehpunkt (0,141 m)
KRAFT_ANPASSEN = False   # Kraft beim Flaggen-Abfahren automatisch nachstellen (Nico 03.12.: aus, machte mehr Probleme
                         # als es half, z. B. Hochschaukeln bis PWM 3; die Bodenkalibrierung liefert die Werte). True = wieder an
RAMPE = 0.5           # PWM pro Sekunde: so schnell darf die Kraft beim Anfahren steigen (Nico 03.12.: sanfter, war 1,5;
                      # weniger Zickzack, mehr Zeit zum Rechnen). Bremsen bleibt sofort.
NAV_TEMPO_MAX = 1.0   # m/s, hoechstes Tempo beim Flaggen-Abfahren (Regler in der App)
JOY_TIMEOUT = 0.5   # s: kommt so lange kein Joystick-Signal vom Handy, bleibt das Auto stehen (Totmann)
TEST = [(0.4, 0, 0.7), (0, 0, 0.3), (-0.4, 0, 0.7), (0, 0, 0.3), (0, 0.4, 0.7), (0, 0, 0.3), (0, -0.4, 0.7), (0, 0, 0.3)]
TAKT = 0.02   # 50 Hz wie auf dem ESP32
# Drehen auf der Stelle, Schalter «Fluessig drehen» (Test, sonst Stoesse wie bisher). Kurzer Anstoss mit voller
# Kraft (Haftreibung), dann durchgehend mit geregelter Kraft, sodass das Auto gleichmaessig ~70 Grad/s dreht (7 Grad pro
# LiDAR-Umdrehung: die Karte verliert sich nicht). Bleibt es stehen, kommt ein neuer Anstoss.
DREH_RATE = math.radians(70)       # rad/s, Soll-Drehtempo
DREH_RATE_MIN = math.radians(25)   # rad/s, langsamstes Drehtempo kurz vor dem Ziel-Winkel
DREH_ANSTOSS = 0.07                # s, Anstoss mit voller Kraft (NAV_DREH_PWM) beim Losdrehen und wenn es stehen bleibt
DREH_HALTE_START = 0.45            # Kraft nach dem Anstoss beim allerersten Drehen (danach gelernt)
DREH_HALTE_MIN = 0.20              # tiefste Halte-Kraft (unter U0 erlaubt: in Bewegung braucht es weniger)
# Standard (bewaehrt, Nico): Stoesse im LiDAR-Takt
DREH_GRAD_PRO_SCAN = 10.0   # Drehen auf der Stelle: so viel Grad pro LiDAR-Umdrehung (0,1 s), Karte verliert sich nicht
DREH_STOSS_START = 0.04     # s, erster Stoss mit voller Kraft nach jeder neuen Lage (wird nachgestellt)
DREH_STOSS_MAX = 0.09       # s, laengster Stoss (fast durchgehend)
DREH_STOSS_PWM = 0.45       # Kraft der Stoesse am Anfang (Wunsch 03.12.: langsam, ~40 % statt 100 %); steigt von selbst in
                            # 5-%-Schritten, wenn das Auto damit nicht dreht (Test 02.12.: unter 40 % bewegt sich nichts)
DREH_STOSS_PWM_MIN = 0.40   # weniger nie
VERBESSERN_ABSTAND = 10.0          # m: «Karte verbessern» haelt nach so viel Weg an und scannt einmal rundum


def aus(*a):
    print(*a, flush=True)


_pi_cache = [0.0, None]


def entsaettigen(pl, pr, u0=0.40):
    """Hoechstens PWM 1, die Kurve bleibt gleich eng. Das Tempo eines Rades ist (PWM - U0) * kV: darum wird der Anteil
    ueber U0 bei beiden Seiten im gleichen Verhaeltnis verkleinert (gleiches Tempo-Verhaeltnis = gleiche Kurve).
    Frueher wurden beide Seiten um gleich viel PWM zurueckgenommen: das innere Rad fiel fast auf U0 (steht), die Kurve
    wurde etwa doppelt so eng wie geplant (Fahrten 03.12.: Schlenker nach jedem Anfahren)."""
    m = max(abs(pl), abs(pr))
    if m <= 1.0:
        return pl, pr
    if pl * pr > 0 and m > u0 + 1e-6:
        f = (1.0 - u0) / (m - u0)
        g = lambda p: p if abs(p) <= u0 else math.copysign(u0 + (abs(p) - u0) * f, p)
        return g(pl), g(pr)
    return pl / m, pr / m


def pi_zustand():
    """Zustand des Pi fuer die App (alle 2 s neu gelesen): Temperatur, Auslastung, Unterspannung (Nico 03.12.2026).
    Unterspannung = Powerbank/Akku liefert zu wenig: genau das liess den Pi vorher abstuerzen."""
    jetzt = time.monotonic()
    if _pi_cache[1] is not None and jetzt - _pi_cache[0] < 2.0:
        return _pi_cache[1]
    z = {"temp": None, "last": None, "unter": False, "war_unter": False, "drossel": False}
    try:
        z["temp"] = round(int(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000.0, 1)
    except (OSError, ValueError):
        pass
    try:
        z["last"] = round(min(100.0, os.getloadavg()[0] / (os.cpu_count() or 1) * 100.0))
    except (OSError, AttributeError):
        pass
    t = None
    try:
        t = int(open("/sys/devices/platform/soc/soc:firmware/get_throttled").read().strip(), 16)
    except (OSError, ValueError):
        try:
            import subprocess
            r = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=1)
            t = int(r.stdout.strip().split("=")[1], 16)
        except Exception:
            pass
    if t is not None:   # Bit 0 = jetzt zu wenig Spannung, 16 = seit dem Einschalten schon mal, 2/3 = jetzt gebremst
        z["unter"], z["war_unter"], z["drossel"] = bool(t & 1), bool(t & 0x10000), bool(t & 0xC)
    _pi_cache[0], _pi_cache[1] = jetzt, z
    return z


def scan_min(a, d, mitte, halb):
    """kleinster gueltiger Abstand im Bereich mitte +- halb (Grad), 0 = nichts"""
    if a is None or len(a) == 0:
        return 0.0
    w = np.abs((a - mitte + 180.0) % 360.0 - 180.0)
    m = (w <= halb) & (d > 0)
    return float(d[m].min()) if m.any() else 0.0


class Auto:
    def __init__(self, port, web):
        self.ctl = Regler()
        hw = self.ctl.hw
        self.hw = Hardware(hw)
        self.nav_tempo = hw.navTempo
        try:
            self.nav_tempo = max(0.1, min(NAV_TEMPO_MAX, float(open(os.path.join(HIER, "navtempo.txt")).read())))
        except (OSError, ValueError):
            pass
        if not self.hw.echt:
            aus("!!! ACHTUNG: python3-lgpio fehlt -> Motoren sind nur eine ATTRAPPE, das Auto faehrt NICHT. "
                "Abhilfe: sudo apt install -y python3-lgpio && sudo systemctl restart auto2026")
        else:
            aus("Motoren: lgpio ok (L298N an GPIO %d/%d und %d/%d)." % (hw.pinLIn1, hw.pinLIn2, hw.pinRIn1, hw.pinRIn2))
        self.lid = LidarA3(port, hw.lidarWinkel, hw.lidarHz)
        self.befehle = mp.Queue()
        self.zur_karte = mp.Queue(maxsize=30)
        self.zur_steuerung = mp.Queue(maxsize=5)
        self.karte = mp.Process(target=karte.prozess, args=(self.zur_karte, self.befehle, 0.065, web, self.zur_steuerung,
                                                           hw.flaggeRadius), daemon=True)
        self.joy = (0.0, 0.0, 0.0)      # v, w, Zeit des letzten Joystick-Signals
        self.odo_modell = 0.0           # Weg aus der PWM (fuer die Karte beim Fahren von Hand / Flaggen)
        self.nav = None                 # letzte Lage + Weg vom Karten-Prozess
        self.app_info = ""
        self.mode = 0
        self.mode_t = 0.0
        self.test_i = 0
        self.t_start = 0.0
        self.pwm = (0.0, 0.0)
        self.sw_gesehen = 0
        self.info_alt = ""
        self.summer_bis = 0.0
        self.taste_t = 0.0
        self.log = []
        self.wechsel_txt = []
        self.ordner = ""
        self.protokoll = None
        self.protokoll_pfad = ""
        self.umdr_alt = 0
        self.t_status = 0.0
        self.t_sensor = 0.0
        self.letzter_grund = ""
        self.schreiber = Fahrtenschreiber()   # jede Fahrt als CSV (50 Hz)
        try:   # Programmversion: die App laedt sich neu, wenn sie sich aendert (nach «Update holen»)
            import subprocess
            self.version = subprocess.run(["git", "-C", HIER, "rev-parse", "--short", "HEAD"], capture_output=True,
                                          text=True, timeout=5).stdout.strip()
        except Exception:   # noqa: BLE001
            self.version = ""
        self.version = self.version or "%d" % os.path.getmtime(os.path.join(HIER, "anzeige.html"))
        self.lage = None                      # letzte Lage aus der Karte: (x, y, Richtung rad, Zeitpunkt)
        # Boden-Kalibrierung: Standardwerte merken (fuer «Standard»), aktive Kalibrierung laden
        self.kal, self.kalib_aktiv, self.kalib_text = None, "", ""
        # Nachlernen waehrend der Fahrt (Schalter in der App): standardmaessig AUS. Es zeigt nur Vorschlaege; uebernommen wird
        # erst mit «Gelerntes speichern" (Nico 03.12.: live verstellte Werte machten das Fahren schlechter)
        self.lernen_an, self.lerner = False, None
        try:   # Schalter «Fluessig drehen» (Test), Standard aus = Stoesse
            self.dreh_fluessig = open(os.path.join(HIER, "drehart.txt")).read().strip() == "fluessig"
        except OSError:
            self.dreh_fluessig = False
        self.kalib_standard = {"u0": hw.u0, "kV": hw.kV, "spur": navi.SPUR, "dreh_pwm": hw.navDrehPwm, "trim": self.hw.trim}
        e = kalibrieren.laden()
        if e:
            self.kalib_anwenden(e, open(os.path.join(kalibrieren.ORDNER, "aktiv.txt"), encoding="utf-8").read().strip())
        else:
            self.lerner = kalibrieren.Nachlerner(hw.u0, hw.kV, navi.SPUR, self.hw.trim)

    # ---------------- Hilfen ----------------
    def an_karte(self, m):
        try:
            self.zur_karte.put_nowait(m)
        except queue.Full:
            pass

    def zeit(self):
        return time.monotonic() - self.t_start if self.mode == 2 else 0.0

    def ausgabe(self, txt):
        aus(txt)
        if self.protokoll:
            self.protokoll.write(txt + "\n")
            self.protokoll.flush()

    def status(self):
        z = self.ctl.zustand()
        sc = self.lid.letzter_scan
        a, d = sc if sc else (None, None)
        leg = z["leg"]
        return {
            "modus": MODI[self.mode], "phase": z["phaseName"], "etappe": leg,
            "etappe_name": self.ctl.route[leg]["name"] if 0 <= leg < len(self.ctl.route) else "",
            "info": z["info"] if self.mode == 2 else (self.app_info or self.letzter_grund or "bereit"),
            "zeit": self.zeit(), "lidar_ok": self.lid.lebt(self.ctl.hw.lidarTimeout), "lidar_hz": self.lid.hz,
            "lidar_punkte": self.lid.punkte_pro_umdrehung, "vorne": scan_min(a, d, 0, 15), "links": scan_min(a, d, 90, 5),
            "rechts": scan_min(a, d, 270, 5), "hdg": z["hdg"], "soll": z["cmdHdg"], "pwm": list(self.pwm),
            "wechsel": self.wechsel_txt[-10:], "protokoll_datei": self.protokoll_pfad,
            "fahrt_ordner": self.ordner, "trim": self.hw.trim, "nav_tempo": self.nav_tempo, "nav_tempo_max": NAV_TEMPO_MAX,
            "version": self.version, "pi": pi_zustand(), "dreh_fluessig": getattr(self, "dreh_fluessig", False),
            "kalib": {"aktiv": self.kalib_aktiv, "boeden": kalibrieren.boeden(), "text": self.kalib_text,
                      "lernen_an": self.lernen_an, "gelernt": self.lerner.text() if self.lerner else "",
                      "gelernt_letzte": self.lerner.letzte if self.lerner else ""},
        }

    def nachlernen(self, jetzt, pl, pr):
        """Waehrend Fahren von Hand / Flaggen: PWM-Modell mit der Karte vergleichen und Werte langsam nachstellen"""
        if not self.lernen_an or self.lerner is None:
            return
        # Nur messen und vorschlagen, NICHT waehrend der Fahrt umstellen: sonst aendert sich das Fahrverhalten unter der
        # Hand (Trim, Tempo, Kurven). Uebernehmen nur mit «Gelerntes speichern».
        if self.lerner.schritt(jetzt, pl, pr, self.lage, trim_lernen=self.mode == 5):   # Trim nur von Hand lernen
            aus("Nachgelernt (Vorschlag): " + self.lerner.letzte)

    def gelerntes_speichern(self):
        """Nachgelernte Werte in den aktiven Boden schreiben (ohne Boden: neuer Boden «Nachgelernt»)"""
        if self.lerner is None:
            return
        e = kalibrieren.laden(self.kalib_aktiv) if self.kalib_aktiv else None
        e = dict(e) if e else {"boden": "Nachgelernt", "hinweise": [], "drehrate": {}, "dreh_pwm": self.ctl.hw.navDrehPwm}
        w = self.lerner.werte()
        e.update({k: round(v, 3) for k, v in w.items()})
        e.setdefault("hinweise", []).append("nachgelernt %s" % time.strftime("%d.%m. %H:%M"))
        e["hinweise"] = e["hinweise"][-5:]
        name = kalibrieren.speichern(e)
        self.kalib_anwenden(e, name)
        self.hw.setze_trim(w["trim"])
        aus("Gelerntes gespeichert in Boden «%s»" % e["boden"])

    # ---------------- Boden-Kalibrierung ----------------
    def kalib_anwenden(self, e, name):
        """Werte einer Kalibrierung (oder die Standardwerte) fuer Fahren von Hand und Flaggen einsetzen"""
        hw = self.ctl.hw
        hw.u0 = max(0.25, min(0.75, float(e["u0"])))
        hw.kV = max(0.3, min(4.0, float(e["kV"])))
        hw.navDrehPwm = max(hw.u0, min(1.0, float(e["dreh_pwm"])))
        navi.SPUR = max(0.15, min(1.5, float(e["spur"])))
        # Trim NICHT ueberschreiben: der Geradeauslauf-Regler von Hand (trim.txt) gilt (Nico 03.12.: von Hand stimmt er)
        self.kalib_aktiv = name
        self.kalib_text = kalibrieren.text(e) if "boden" in e else "Standardwerte (ohne Kalibrierung)"
        self.lerner = kalibrieren.Nachlerner(hw.u0, hw.kV, navi.SPUR, self.hw.trim)   # Nachlernen startet hier neu
        aus("Boden %s: u0 %.2f, kV %.2f, Spur %.2f m, Drehen %.2f, Trim %+.2f" % (
            name or "Standard", hw.u0, hw.kV, navi.SPUR, hw.navDrehPwm, self.hw.trim))

    def kalib_schritt(self, jetzt):
        if not self.lid.lebt(self.ctl.hw.lidarTimeout):
            self.stop("STOERUNG: LiDAR liefert keine Umdrehung")
            return
        try:
            while True:
                m = self.zur_steuerung.get_nowait()
                if m[0] == "pose":
                    self.lage = (m[3], m[4], m[1], m[2])
        except queue.Empty:
            pass
        pl, pr, info, fertig = self.kal.schritt(jetzt, self.lage, self.freiraum())
        self.hw.motoren(pl, pr, trim=False, roh=True)   # ohne Trim (sonst misst man den alten mit), Rampe ab 30 %
        self.pwm = (pl, pr)
        self.app_info = info
        if fertig:
            alt = {"u0": self.ctl.hw.u0, "kV": self.ctl.hw.kV, "spur": navi.SPUR, "trim": self.hw.trim}
            e = self.kal.auswerten(alt)
            name = kalibrieren.speichern(e)
            self.kalib_anwenden(e, name)
            self.stop("Kalibrieren fertig: Boden «%s» gespeichert und aktiv" % e["boden"])

    def sensor_zeile(self):
        s = self.status()
        z = self.ctl.zustand()
        return ("LiDAR %.1f Hz | Punkte/Umdr. %d | verloren %d | vorne %.2f | links %.2f | rechts %.2f m | Drehrate %.2f Grad/s | "
                "Richtung %.1f Grad" % (self.lid.hz, self.lid.punkte_pro_umdrehung, self.lid.verloren, s["vorne"], s["links"],
                                       s["rechts"], z["rate"], z["hdg"]))

    # ---------------- Befehle ----------------
    def befehl(self, c):
        if isinstance(c, tuple):        # Joystick vom Handy
            if c[0] == "fahr" and self.mode == 5:
                self.joy = (max(-1.0, min(1.0, c[1])), max(-1.0, min(1.0, c[2])), time.monotonic())
            elif c[0] == "navtempo":
                self.nav_tempo = max(0.1, min(NAV_TEMPO_MAX, float(c[1])))
                try:
                    open(os.path.join(HIER, "navtempo.txt"), "w").write("%.2f\n" % self.nav_tempo)
                except OSError:
                    pass
                aus("Tempo Flaggen: %.2f m/s" % self.nav_tempo)
            elif c[0] == "trim":
                self.hw.setze_trim(c[1])
                if self.lerner:
                    self.lerner.trim = self.hw.trim   # von Hand gesetzt: Nachlernen geht von hier aus weiter
                aus("Geradeauslauf: %+.0f %%" % (self.hw.trim * 100))
            elif c[0] == "drehart":         # Fluessig drehen ein/aus (Test)
                self.dreh_fluessig, self.dreh_st = bool(c[1]), None
                try:
                    open(os.path.join(HIER, "drehart.txt"), "w").write("fluessig\n" if self.dreh_fluessig else "stoesse\n")
                except OSError:
                    pass
                aus("Drehen: %s" % ("fluessig (Test)" if self.dreh_fluessig else "Stoesse"))
            elif c[0] == "lernen":          # Nachlernen ein/aus
                self.lernen_an = bool(c[1])
                aus("Nachlernen %s" % ("ein" if self.lernen_an else "aus"))
            elif c[0] == "lernen_speichern":
                if self.mode in (0, 4):
                    self.gelerntes_speichern()
            elif c[0] == "kalib":           # Boden kalibrieren starten, c[1] = Name des Bodens
                if self.mode not in (0, 4):
                    aus("Erst STOP, dann kalibrieren.")
                    return
                if not self.lid.lebt(self.ctl.hw.lidarTimeout):
                    self.letzter_grund = "LiDAR liefert keine Daten"
                    return
                self.kal = kalibrieren.Kalibrierung(str(c[1]).strip() or "Boden")
                self.mode, self.lage, self.app_info = 8, None, "Kalibrieren: startet"
                aus("Kalibrieren gestartet: Boden «%s»" % self.kal.boden)
            elif c[0] == "kalib_wahl":      # gespeicherten Boden aktiv setzen ("" = Standardwerte)
                if self.mode not in (0, 4):
                    return
                if not c[1]:
                    self.kalib_anwenden(self.kalib_standard, "")
                    try:
                        os.remove(os.path.join(kalibrieren.ORDNER, "aktiv.txt"))
                    except OSError:
                        pass
                else:
                    e = kalibrieren.laden(c[1])
                    if e:
                        kalibrieren.aktiv_setzen(c[1])
                        self.kalib_anwenden(e, c[1])
            return
        c = c.strip().lower()
        if not c:
            return
        if c == "go":
            self.start()
        elif c == "stop":
            self.stop("Befehl")
        elif c == "s":
            z = self.ctl.zustand()
            aus("Modus %s | Phase %s | Etappe %d | LiDAR %s %.1f Hz | Richtung %.1f | %s" % (
                MODI[self.mode], z["phaseName"], z["leg"], "ok" if self.lid.lebt(self.ctl.hw.lidarTimeout) else "KEINE DATEN",
                self.lid.hz, z["hdg"], z["info"]))
        elif c == "sensor":
            self.mode = 4
        elif c == "mot":
            if self.mode in (1, 2):
                aus("Motortest nicht waehrend der Fahrt.")
                return
            self.mode, self.test_i, self.mode_t = 3, 0, time.monotonic()
            aus("Motortest: links vor, links zurueck, rechts vor, rechts zurueck ...")
        elif c == "log":
            self.log_ausgeben()
        elif c == "hand":
            if self.mode not in (0, 4):
                aus("Erst STOP, dann Karte scannen.")
                return
            if not self.lid.lebt(self.ctl.hw.lidarTimeout):
                self.letzter_grund = "LiDAR liefert keine Daten"
                return
            self.mode, self.joy, self.app_info = 5, (0.0, 0.0, 0.0), "Karte scannen: mit dem Joystick fahren"
            self.halte_th = self.hand_th = None
            aus(self.app_info)
        elif c in ("orten", "rundum"):
            if self.mode not in (0, 4):
                aus("Erst STOP, dann Standort pruefen.")
                return
            if not self.lid.lebt(self.ctl.hw.lidarTimeout):
                self.letzter_grund = "LiDAR liefert keine Daten"
                return
            self.mode, self.mode_t, self.orten_winkel, self.orten_th = 7, time.monotonic(), 0.0, None
            self.orten_scan = c == "rundum"
            self.orten_ziel = 1.2 if self.orten_scan else 4.0
            # langsam drehen (Nico 03.12.: mit 100 % viel zu schnell): Dreh-PWM vom kalibrierten Boden, sonst 50 %.
            # Dreht er damit nicht (Dreck), wird pro Sekunde ohne Drehung 5 % mehr gegeben.
            self.orten_pwm = self.dreh_start()
            self.orten_pruef = (time.monotonic(), 0.0)
            self.app_info = "Umgebung scannen: dreht 1 mal" if self.orten_scan else "Standort pruefen: dreht 4 mal auf der Stelle"
            aus(self.app_info)
        elif c in ("flaggen", "erkunden", "verbessern"):
            if self.mode not in (0, 4):
                aus("Erst STOP, dann Flaggen abfahren.")
                return
            if not self.lid.lebt(self.ctl.hw.lidarTimeout):
                self.letzter_grund = "LiDAR liefert keine Daten"
                return
            self.erkunden = c == "erkunden"
            self.verbessern = c == "verbessern"
            # Karte verbessern: Weg seit dem letzten Rundum-Scan, laufender Rundum-Scan (None = faehrt), Ende-Scan
            self.vb = {"weg": 0.0, "xy": None, "dreh": None, "th": None, "t": 0.0, "ende": False}
            self.mode, self.nav = 6, None
            self.app_info = "Erkunden: sucht unbekannte Stellen" if self.erkunden else \
                ("Karte verbessern: Weg wird geplant" if self.verbessern else "Flaggen abfahren: Weg wird geplant")
            self.an_karte(("nav", True, c) if c != "flaggen" else ("nav", True))
            aus(self.app_info)
        else:
            aus("Befehle: go (Start), stop, s (Zustand), sensor (LiDAR laufend, stop beendet), mot (Motortest, aufbocken!), log")

    def start(self):
        if not self.lid.lebt(self.ctl.hw.lidarTimeout):
            aus("START ABGELEHNT: LiDAR liefert keine Daten (mit 'sensor' pruefen).")
            self.letzter_grund = "START ABGELEHNT: LiDAR liefert keine Daten"
            return
        self.mode, self.mode_t = 1, time.monotonic()
        self.log, self.wechsel_txt, self.sw_gesehen, self.letzter_grund = [], [], 0, ""
        self.ordner = os.path.join(HIER, "fahrten", time.strftime("%Y-%m-%d_%H%M%S"))
        os.makedirs(self.ordner, exist_ok=True)
        self.protokoll_pfad = os.path.join(self.ordner, "protokoll.txt")
        self.protokoll = open(self.protokoll_pfad, "w")
        self.an_karte(("reset",))
        self.ausgabe("Start in 3 s. Auto nicht beruehren!")

    def stop(self, why):
        war_fahrt = self.mode == 2
        if self.mode == 6:
            self.an_karte(("nav", False))
        if self.mode == 7:
            self.an_karte(("orten_fertig", why))
        self.mode = 0
        self.app_info = ""
        self.extra = 0.0
        self.hw.motoren(0, 0)
        self.pwm = (0.0, 0.0)
        self.pwm_alt = (0.0, 0.0)
        self.hw.led(False)
        self.letzter_grund = "STOP: " + why
        self.ausgabe("STOP: %s" % why)
        if war_fahrt:
            self.fahrt_ende()

    def fahrt_ende(self):
        self.log_ausgeben(datei_only=True)
        self.an_karte(("speichern", self.ordner))
        if self.protokoll:
            self.protokoll.close()
            self.protokoll = None
        aus("Protokoll und Karte gespeichert in %s" % self.ordner)

    def log_ausgeben(self, datei_only=False):
        zeilen = ["--- Protokoll: %d Eintraege, Etappenwechsel %d ---" % (len(self.log), len(self.wechsel_txt))]
        zeilen += self.wechsel_txt
        zeilen.append("   Zeit Phase       E M | Richtung  soll | quer | PWM L  PWM R | vorne  links rechts")
        for r in self.log:
            zeilen.append("%7.1f %-11s %d %d | %7.1f %6.1f | %5.2f | %5.2f %5.2f | %5.2f %5.2f %5.2f" % r)
        zeilen.append("--- Ende Protokoll ---")
        if datei_only and self.ordner:
            with open(os.path.join(self.ordner, "fahrtlog.txt"), "w") as f:
                f.write("\n".join(zeilen) + "\n")
        else:
            for z in zeilen:
                aus(z)

    # ---------------- Hauptschleife ----------------
    def schritt(self):
        jetzt = time.monotonic()
        try:
            self._schritt(jetzt)
        finally:
            self.schreiben(jetzt)

    def schreiben(self, jetzt):
        """Fahrtenschreiber: startet und stoppt mit dem Modus, schreibt jeden Takt eine Zeile"""
        if self.mode in SCHREIBER_MODI:
            if self.schreiber.modus != self.mode:
                self.schreiber.start(self.mode, jetzt)
            sc = self.lid.letzter_scan
            vorne = scan_min(sc[0], sc[1], 0, 15) if sc else None
            if self.mode == 2:   # Wettbewerb: Lage aus dem Regler (x = geschaetzter Weg, y = quer)
                z = self.ctl.zustand()
                lage, info = (z["odo"], z["lat"], math.radians(z["hdg"]), jetzt), z["info"]
            else:
                lage, info = self.lage, self.app_info
            self.schreiber.zeile(jetzt, self.mode, self.pwm[0], self.pwm[1], lage, vorne, info)
        elif self.schreiber.laeuft():
            self.schreiber.stop()

    def _schritt(self, jetzt):
        a, d = self.lid.holen()   # immer abholen, damit sich nichts staut
        # Taster (gegen GND): Start bzw. Stop, 1 s entprellt
        if self.hw.taste() and jetzt - self.taste_t > 1.0:
            self.taste_t = jetzt
            if self.mode in (1, 2, 3, 5, 6, 7, 8):
                self.stop("Taste")
            else:
                self.start()
        self.hw.summer(jetzt < self.summer_bis)
        # neue Umdrehung -> an die Karte
        if self.lid.umdrehungen != self.umdr_alt and self.lid.letzter_scan is not None:
            self.umdr_alt = self.lid.umdrehungen
            sa, sd = self.lid.letzter_scan
            z = self.ctl.zustand()
            modus = {2: "wettbewerb", 5: "hand", 6: "erkunden" if getattr(self, "erkunden", False) else ("verbessern" if getattr(self, "verbessern", False) else "flaggen"), 7: "hand" if getattr(self, "orten_scan", False) else "orten",
                     8: "kalib"}.get(self.mode, "bereit")
            if modus == "wettbewerb":
                hdg, odo = z["hdg"], z["odo"]
            elif modus in ("hand", "flaggen", "erkunden", "verbessern"):
                hdg, odo = None, self.odo_modell
            else:
                hdg, odo = None, None
            self.an_karte(("scan", sa, sd, hdg, odo, modus))
        if jetzt - self.t_status > 0.2:
            self.t_status = jetzt
            self.an_karte(("status", self.status()))

        if self.mode == 1:   # Countdown 3 s, LED blinkt
            self.hw.led(int(jetzt / 0.15) % 2 == 0)
            if jetzt - self.mode_t > 3.0:
                self.mode = 2
                self.t_start = jetzt
                self.t_letzt = jetzt
                self.lid.t_umdrehung = max(self.lid.t_umdrehung, jetzt - 0.2)
                self.ctl.reset()
                self.hw.led(True)
            return
        if self.mode == 3:
            l, r, dauer = TEST[self.test_i]
            self.hw.motoren(l, r, trim=False)
            self.pwm = (l, r)
            if jetzt - self.mode_t > dauer:
                self.mode_t = jetzt
                self.test_i += 1
                if self.test_i >= len(TEST):
                    self.hw.motoren(0, 0)
                    self.pwm = (0.0, 0.0)
                    self.mode = 0
                    aus("Motortest fertig.")
            return
        if self.mode == 4:
            if jetzt - self.t_sensor > 0.3:
                self.t_sensor = jetzt
                aus(self.sensor_zeile())
            return
        if self.mode in (5, 6, 7):
            self.app_schritt(jetzt)
            return
        if self.mode == 8:
            self.kalib_schritt(jetzt)
            return
        if self.mode != 2:
            self.hw.motoren(0, 0)
            return

        # ---- Fahrt ----
        if not self.lid.lebt(self.ctl.hw.lidarTimeout):
            self.ctl.fault("LiDAR liefert keine Umdrehung")
            self.stop("STOERUNG: LiDAR liefert keine Umdrehung (> %.1f s)" % self.ctl.hw.lidarTimeout)
            return
        t = jetzt - self.t_start
        dt = min(0.1, jetzt - self.t_letzt)
        self.t_letzt = jetzt
        pl, pr = self.ctl.step(dt, t, a, d)
        self.hw.motoren(pl, pr)
        self.pwm = (pl, pr)
        z = self.ctl.zustand()
        while self.sw_gesehen < min(z["swCount"], 16):   # Etappenwechsel: wichtigste Zeile fuer die Probefahrt
            w = self.ctl.wechsel(self.sw_gesehen)
            self.sw_gesehen += 1
            r = self.ctl.route[w["leg"]]
            txt = ">>> %6.1fs Etappe %d fertig (geschaetzter Weg %.1f m, Fenster %.1f .. %.1f m): %s" % (
                w["t"], w["leg"], w["odo"], r["min"], r["max"], w["why"])
            self.wechsel_txt.append(txt)
            self.ausgabe(txt)
        if z["info"] != self.info_alt:
            self.info_alt = z["info"]
            self.ausgabe("%6.1fs %s" % (t, z["info"]))
            self.summer_bis = jetzt + 0.03
        if not self.log or t - self.log[-1][0] >= 0.6:
            self.log.append((t, z["phaseName"], z["leg"], z["mode"], z["hdg"], z["cmdHdg"], z["lat"], pl, pr,
                             z["front"], z["links"], z["rechts"]))
        if z["phaseName"] == "STOERUNG":
            self.stop(z["info"])
        elif z["phaseName"] == "ZIEL":
            self.hw.motoren(0, 0)
            self.pwm = (0.0, 0.0)
            self.mode = 0
            self.hw.led(False)
            self.letzter_grund = "ZIEL nach %.1f s" % t
            self.ausgabe("ZIEL nach %.1f s" % t)
            self.fahrt_ende()
        elif t > self.ctl.hw.fahrzeitMax:
            self.stop("5 Minuten vorbei")

    # ---------------- Handy-App: von Hand fahren, Flaggen abfahren ----------------
    def vorne_frei(self):
        """Kleinster Abstand vorne (+-25 Grad) in m. Naeher als 0,15 m misst der A3 nichts: war vorne eben noch etwas
        nah (< 0,5 m) und ist jetzt nichts mehr zu sehen, gilt es als blockiert (sonst wuerde das Auto weiterfahren)."""
        sc = self.lid.letzter_scan
        frei = scan_min(sc[0], sc[1], 0, 25) if sc else 0.0
        letzt = getattr(self, "vorne_letzt", 0.0)
        if frei == 0.0 and 0 < letzt < 0.5:
            frei = 0.01
        else:
            self.vorne_letzt = frei
        return frei

    def freiraum(self):
        """Luecke zum naechsten Hindernis (m) mit den Auto-Massen, aus dem letzten Scan (LiDAR-Koordinaten, x vorne, y links):
        vorne = Stossstange vorne bis Hindernis in der Fahrspur, hinten = Heck bis Hindernis, dreh = Abstand der
        Auto-Ecken zum naechsten Punkt beim Drehen auf der Stelle. 9.9 = nichts gesehen. Der A3 sieht unter 15 cm nichts."""
        sc = self.lid.letzter_scan
        if not sc or len(sc[0]) == 0:
            return 9.9, 9.9, 9.9
        a, d = np.radians(np.asarray(sc[0], np.float64)), np.asarray(sc[1], np.float64)
        ok = d > 0.05
        x, y = d[ok] * np.cos(a[ok]), d[ok] * np.sin(a[ok])
        # Punkte im eigenen Auto (+3 cm: Kabel, Halter, Raeder) sind kein Hindernis
        eigen = (x > -HINTEN_LIDAR - 0.03) & (x < VORNE_LIDAR + 0.03) & (np.abs(y) < SEITE + 0.03)
        x, y = x[~eigen], y[~eigen]
        spur = np.abs(y) < SEITE + 0.03
        vo = x[spur & (x > VORNE_LIDAR)] - VORNE_LIDAR
        hi = -HINTEN_LIDAR - x[spur & (x < -HINTEN_LIDAR)]
        r = np.hypot(x + LIDAR_VOR_DREHPUNKT, y) - ECKE_RADIUS
        return (float(vo.min()) if len(vo) else 9.9, float(hi.min()) if len(hi) else 9.9, float(r.min()) if len(r) else 9.9)

    def bahn_frei(self, k, laenge=1.0, rand=0.04, rueck=False):
        """Wie weit (m) kann das Auto auf dem Bogen mit Kruemmung k (1/m, + = links) fahren, bis irgendein Teil des Autos
        (echte Masse + rand) einen LiDAR-Punkt beruehrt? Prueft das ganze Auto, nicht nur vorne: beim Kurvenschneiden
        stossen sonst die vordere Ecke oder die Seite an. 9.9 = frei bis laenge. Punkte im eigenen Auto zaehlen nicht."""
        sc = self.lid.letzter_scan
        if not sc or len(sc[0]) == 0:
            return 9.9
        a, d = np.radians(np.asarray(sc[0], np.float64)), np.asarray(sc[1], np.float64)
        ok = (d > 0.05) & (d < laenge + 0.6)
        x, y = d[ok] * np.cos(a[ok]), d[ok] * np.sin(a[ok])
        eigen = (x > -HINTEN_LIDAR - 0.03) & (x < VORNE_LIDAR + 0.03) & (np.abs(y) < SEITE + 0.03)
        px, py = x[~eigen] + LIDAR_VOR_DREHPUNKT, y[~eigen]          # Bezug: Drehpunkt des Autos
        if len(px) == 0:
            return 9.9
        vo, hi, se = LIDAR_VOR_DREHPUNKT + VORNE_LIDAR + rand, HINTEN_LIDAR - LIDAR_VOR_DREHPUNKT + rand, SEITE + rand
        s = np.arange(0.0, laenge + 1e-9, 0.03)
        if rueck:   # gerade rueckwaerts: ganzes Auto (Heck, Ecken, Seiten) nach hinten schieben
            sx, sy, sth = -s, np.zeros_like(s), np.zeros_like(s)
        elif abs(k) < 1e-3:
            sx, sy, sth = s, np.zeros_like(s), np.zeros_like(s)
        else:
            sth = k * s
            sx, sy = np.sin(sth) / k, (1 - np.cos(sth)) / k
        dx, dy = px[None, :] - sx[:, None], py[None, :] - sy[:, None]
        c, sn = np.cos(sth)[:, None], np.sin(sth)[:, None]
        cx, cy = c * dx + sn * dy, -sn * dx + c * dy               # Punkte im Auto-System an jeder Stelle des Bogens
        treffer = ((cx > -hi) & (cx < vo) & (np.abs(cy) < se)).any(axis=1)
        if not treffer.any():
            return 9.9
        return float(s[int(np.argmax(treffer))])

    # ---------------- Karte verbessern ----------------
    def verbessern_schritt(self, jetzt, idx, n):
        """Karte verbessern (Wunsch 03.12.): zum Ziel fahren, nach je VERBESSERN_ABSTAND m anhalten und einmal rundum
        drehen (die Karte traegt dabei alles ein, was der LiDAR sieht), am Ziel nochmals rundum, dann Karte speichern.
        Rueckgabe: None = normal weiterfahren, (pl, pr, info) = dreht rundum, "fertig" = gespeichert und gestoppt."""
        vb, lage = self.vb, self.lage
        if lage[3] > vb["t"]:   # neue Lage: Weg bzw. Drehung zaehlen
            if vb["dreh"] is not None:
                if vb["th"] is not None:
                    vb["dreh"] += abs((lage[2] - vb["th"] + math.pi) % (2 * math.pi) - math.pi)
                vb["th"] = lage[2]
            else:
                # Weg in Stuecken von >= 0,3 m zaehlen: das Zittern der Ortung (1-2 cm pro Lage) zaehlt so nicht mit
                s = math.hypot(lage[0] - vb["xy"][0], lage[1] - vb["xy"][1]) if vb["xy"] is not None else 0.0
                if vb["xy"] is None or s > 1.5:   # Start oder Sprung der Ortung: neu ansetzen
                    vb["xy"] = (lage[0], lage[1])
                elif s >= 0.3:
                    vb["weg"] += s
                    vb["xy"] = (lage[0], lage[1])
            vb["t"] = lage[3]
        if vb["dreh"] is None:   # faehrt: Zeit fuer einen Rundum-Scan?
            if idx >= n:
                vb["ende"] = True
            elif vb["weg"] < VERBESSERN_ABSTAND:
                return None
            vb["dreh"], vb["th"], self.dreh_st = 0.0, lage[2], None
            aus("Karte verbessern: Rundum-Scan%s" % (" am Ziel" if vb["ende"] else " nach %.1f m" % vb["weg"]))
        zu_eng = self.freiraum()[2] < 0.03
        if vb["dreh"] >= 2 * math.pi or zu_eng:   # einmal rundum (oder zu eng zum Drehen): weiter bzw. fertig
            if zu_eng:
                aus("Karte verbessern: zu eng zum Drehen, Rundum-Scan ausgelassen")
            vb["dreh"], vb["weg"], vb["xy"], self.dreh_st = None, 0.0, (lage[0], lage[1]), None
            if vb["ende"]:
                self.an_karte(("karte_speichern",))
                self.stop("Karte verbessert und gespeichert")
                self.letzter_grund = "ZIEL: Karte verbessert und gespeichert"
                return "fertig"
            return None
        pl, pr = self.dreh_regeln(-1.0, 1.0, jetzt)
        return pl, pr, "Karte verbessern: scannt rundum %.0f %%%s" % (
            min(100.0, vb["dreh"] / (2 * math.pi) * 100), " (am Ziel, danach speichern)" if vb["ende"] else "")

    # ---------------- Tempo und Drehen mit der Karte nachregeln ----------------
    # Echte Fahrten 03.12.: das PWM-Modell stimmt bei wenig Kraft nicht (Flaggen: 0,3-0,4 m/s statt 0,20) und auf der
    # Stelle dreht er mit 0,8 schon 200-350 Grad/s (LiDAR sieht nur 10 mal pro Sekunde). Darum: messen und nachstellen.
    def dreh_start(self):
        """Kraft fuer Drehen auf der Stelle: gelernter Wert, sonst Boden-U0 + 5 % (kalibriert) bzw. 50 %"""
        if getattr(self, "dreh_pwm_ad", None) is None:
            self.dreh_pwm_ad = (self.ctl.hw.u0 + 0.05) if self.kalib_aktiv else 0.50
        return self.dreh_pwm_ad

    def dreh_regeln(self, pl, pr, jetzt, rest=None, staerke=1.0):
        """Drehen auf der Stelle. Standard: Stoesse im LiDAR-Takt (Nico, bewaehrt). Schalter in der App «Fluessig drehen»
        (Test): durchgehend mit geregelter Kraft. Fahrten 03.12. 20:12: die erste fluessige Version drehte 200-280 Grad/s
        und pendelte hin und her -> darum wieder Stoesse als Standard."""
        if getattr(self, "dreh_fluessig", False):
            return self._dreh_fluessig(pl, pr, jetzt, rest, staerke)
        return self._dreh_stoesse(pl, pr, jetzt, rest, staerke)

    def _dreh_stoesse(self, pl, pr, jetzt, rest=None, staerke=1.0):
        """Drehen auf der Stelle in Stoessen, im Takt des LiDAR (Nico 03.12. abends: schnelles Drehen -> Karte verloren).
        Die Motoren brauchen zum Drehen volle Kraft (langsam bleiben sie stehen). Darum: nach jeder neuen Lage aus der Karte
        einen kurzen Stoss mit voller Kraft, dann warten bis zur naechsten Lage. Die Stosslaenge wird nachgestellt, sodass
        pro LiDAR-Umdrehung nur ~10 Grad gedreht wird (Karte sieht das Auto fast still -> sichere Ortung).
        Anfahren: Stoesse beginnen kurz und werden laenger (aufbauend); zum Schluss (rest klein) weniger Grad pro Stoss.
        rest = noch zu drehender Winkel (rad) oder None, staerke 0..1 (Joystick)."""
        if pl * pr >= 0:
            self.dreh_st = None
            return pl, pr
        st = getattr(self, "dreh_st", None)
        lage = self.lage
        if st is None or "stoss" not in st:
            st = self.dreh_st = {"t": lage[3] if lage else 0.0, "th": lage[2] if lage else None,
                                 "stoss": getattr(self, "dreh_stoss", DREH_STOSS_START), "start": jetzt}
        soll = math.radians(DREH_GRAD_PRO_SCAN) * max(0.4, min(1.0, staerke))
        if rest is not None:   # zum Schluss sanft: hoechstens die Haelfte des Rests pro Umdrehung
            soll = max(math.radians(3), min(soll, 0.5 * rest))
        if lage and lage[3] > st["t"]:   # neue Lage: Drehung seit der letzten messen, Stoss nachstellen
            if st["th"] is not None and jetzt - st["start"] > 0.15:
                d = abs((lage[2] - st["th"] + math.pi) % (2 * math.pi) - math.pi)
                if d > 1.4 * soll:
                    st["stoss"] *= 0.7
                elif d < 0.6 * soll:
                    st["stoss"] = st["stoss"] * 1.2 + 0.005
                st["stoss"] = max(0.015, min(DREH_STOSS_MAX, st["stoss"]))
                self.dreh_stoss = st["stoss"]   # gemerkt fuer das naechste Drehen (Boden)
                # Kraft der Stoesse (Wunsch 03.12. 20:17: langsamer, kontrollierter, ~40 % statt 100 %):
                # dreht er auch mit dem laengsten Stoss kaum (3 Lagen < 1/4 Soll) -> 5 % mehr; dreht er mit dem kuerzesten
                # Stoss noch zu weit -> 3 % weniger. Gemerkt fuer das naechste Drehen.
                kraft = getattr(self, "dreh_kraft", DREH_STOSS_PWM)
                if d < 0.25 * soll and st["stoss"] >= DREH_STOSS_MAX * 0.99:
                    st["schwach"] = st.get("schwach", 0) + 1
                    if st["schwach"] >= 3:
                        kraft, st["schwach"] = kraft + 0.05, 0
                        aus("Drehen: zu wenig Kraft, jetzt %.0f %%" % (min(1.0, kraft) * 100))
                else:
                    st["schwach"] = 0
                    if d > 2.0 * soll and st["stoss"] <= 0.016:
                        kraft -= 0.03
                self.dreh_kraft = max(DREH_STOSS_PWM_MIN, min(self.ctl.hw.navDrehPwm, kraft))
            st["t"], st["th"] = lage[3], lage[2]
        if not lage or jetzt - lage[3] > 0.25:   # keine frische Lage: nicht blind drehen
            return 0.0, 0.0
        if jetzt - lage[3] < st["stoss"]:
            p = getattr(self, "dreh_kraft", DREH_STOSS_PWM)
            return math.copysign(p, pl), math.copysign(p, pr)
        return 0.0, 0.0

    def _dreh_fluessig(self, pl, pr, jetzt, rest=None, staerke=1.0):
        """Test: fluessig drehen. Kurzer Anstoss mit voller Kraft, danach durchgehend mit der Halte-Kraft, die je Lage
        nachgestellt wird (Ziel DREH_RATE). Die Halte-Kraft darf UNTER U0 gehen (Fahrten 03.12.: schon bei 0,44 drehte
        das Auto 200-280 Grad/s; einmal in Bewegung braucht es viel weniger Kraft als zum Losbrechen).
        Vorausschauend anhalten: ist der Rest kleiner als das, was in 0,15 s noch gedreht wird, Motoren aus (Totzeit).
        Richtungswechsel = neuer Anstoss. Stehen bleiben (3 Lagen kaum Drehung) = neuer Anstoss, etwas mehr Kraft."""
        if pl * pr >= 0:
            self.dreh_st = None
            return pl, pr
        hw = self.ctl.hw
        lage = self.lage
        richtung = 1 if pr > 0 else -1
        st = getattr(self, "dreh_st", None)
        if st is None or st.get("richtung") != richtung:
            st = self.dreh_st = {"t": lage[3] if lage else 0.0, "th": lage[2] if lage else None, "rate": None,
                                 "p": getattr(self, "dreh_halte", DREH_HALTE_START), "anstoss_bis": jetzt + DREH_ANSTOSS,
                                 "steht": 0, "pause": False, "richtung": richtung}
        soll = DREH_RATE * max(0.4, min(1.0, staerke))
        if rest is not None:   # zum Schluss sanft: Tempo nimmt mit dem Rest-Winkel ab
            soll = max(DREH_RATE_MIN, min(soll, 2.5 * rest))
        if lage and lage[3] > st["t"]:   # neue Lage: Drehtempo messen, Halte-Kraft nachstellen
            dt = lage[3] - st["t"]
            if st["th"] is not None and 0.03 < dt < 0.5 and not st["pause"]:
                ist = abs((lage[2] - st["th"] + math.pi) % (2 * math.pi) - math.pi) / dt
                st["rate"] = ist if st["rate"] is None else 0.5 * st["rate"] + 0.5 * ist
                if jetzt > st["anstoss_bis"] + 0.15:
                    v = st["rate"] / soll
                    schritt = -0.05 if v > 2.0 else (-0.02 if v > 1.2 else (0.02 if v < 0.7 else 0.0))
                    boden = max(DREH_HALTE_MIN, getattr(self, "dreh_boden", DREH_HALTE_MIN))
                    st["p"] = max(boden, min(hw.navDrehPwm, st["p"] + schritt))
                    self.dreh_halte = st["p"]
                    st["steht"] = st["steht"] + 1 if ist < 0.25 * soll else 0
                    if st["steht"] >= 3:   # bleibt stehen: neu anstossen; diese Kraft reicht nicht -> Untergrenze merken
                        self.dreh_boden = min(hw.navDrehPwm, st["p"] + 0.03)
                        st["anstoss_bis"], st["steht"], st["rate"] = jetzt + DREH_ANSTOSS, 0, None
                        st["p"] = self.dreh_halte = max(self.dreh_boden, st["p"])
            st["t"], st["th"], st["pause"] = lage[3], lage[2], False
        if not lage or jetzt - lage[3] > 0.25:   # keine frische Lage: anhalten; beim Weiterdrehen neu anstossen
            st["pause"], st["anstoss_bis"], st["rate"] = True, 0.0, None
            return 0.0, 0.0
        if rest is not None and st["rate"] and rest < st["rate"] * 0.15:   # vorausschauend aus (dreht noch nach)
            return 0.0, 0.0
        if st["anstoss_bis"] == 0.0:             # nach einer Pause: Anstoss jetzt beginnen
            st["anstoss_bis"] = jetzt + DREH_ANSTOSS
        p = hw.navDrehPwm if jetzt < st["anstoss_bis"] else st["p"]
        return math.copysign(p, pl), math.copysign(p, pr)

    def dreh_anpassen(self, p, rate):
        """rate = gemessene Drehung rad/s. Zu langsam (< 35 Grad/s): mehr Kraft, zu schnell (> 100 Grad/s): weniger."""
        if rate < math.radians(35):
            p += 0.04
        elif rate > math.radians(100):
            p -= 0.03
        p = max(0.25, min(1.0, p))
        self.dreh_pwm_ad = p
        return p

    def tempo_regeln(self, pl, pr, jetzt):
        """Flaggen: wirkliches Tempo (Karte) mit dem gewollten (Modell) vergleichen und die Kraft ueber U0 mit einem
        Faktor nachstellen. Beim Drehen auf der Stelle: Drehtempo messen und die Dreh-Kraft nachstellen."""
        hw = self.ctl.hw
        if not hasattr(self, "v_faktor"):
            self.v_faktor, self.v_hist, self.v_t = 1.0, [], 0.0
        if self.lage and (not self.v_hist or self.lage[3] > self.v_hist[-1][0]):
            self.v_hist.append((self.lage[3], self.lage[0], self.lage[1], self.lage[2], pl * pr < 0))
        while self.v_hist and self.lage and self.lage[3] - self.v_hist[0][0] > 0.7:
            self.v_hist.pop(0)
        h = self.v_hist
        if len(h) >= 4 and h[-1][0] - h[0][0] > 0.45 and jetzt - self.v_t > 0.25:
            self.v_t = jetzt
            dt = h[-1][0] - h[0][0]
            if all(e[4] for e in h):          # die ganze Zeit auf der Stelle gedreht
                dth = sum(abs((b[3] - a[3] + math.pi) % (2 * math.pi) - math.pi) for a, b in zip(h, h[1:]))
                self.dreh_anpassen(self.dreh_pwm_ad, dth / dt)
            elif KRAFT_ANPASSEN and pl * pr > 0 and not any(e[4] for e in h):
                soll = ((abs(pl) - hw.u0) + (abs(pr) - hw.u0)) / 2 * hw.kV
                ist = math.hypot(h[-1][1] - h[0][1], h[-1][2] - h[0][2]) / dt
                pm = (abs(self.pwm[0]) + abs(self.pwm[1])) / 2   # wirklich ausgegebene Kraft (nach dem Faktor)
                if ist > 0.05:   # tiefste Kraft, bei der er sicher gefahren ist (Untergrenze fuer U0)
                    self.u0_gesehen = min(getattr(self, "u0_gesehen", 1.0), pm)
                # Kein Hochschaukeln (Fahrten 03.12.: Faktor lief bis 2, PWM 2-3, beim Abschneiden auf 1 ging das Lenken
                # verloren): nur nachstellen, wenn die Rampe nicht mehr bremst und die Kraft nicht schon am Anschlag ist
                frei_regeln = not getattr(self, "rampe_aktiv", False) and max(abs(self.pwm[0]), abs(self.pwm[1])) < 0.97
                if soll > 0.04 and frei_regeln:
                    f = (soll / max(ist, 0.02)) ** 0.5
                    self.v_faktor = max(0.25, min(1.5, self.v_faktor * max(0.75, min(1.25, f))))
                    if self.v_faktor <= 0.3 and ist > 1.5 * soll and hw.u0 > max(0.25, getattr(self, "u0_gesehen", 0.28) - 0.03):
                        # schon bei der Untergrenze zu schnell: er faehrt also schon mit weniger Kraft -> U0 tiefer
                        hw.u0 = max(0.25, getattr(self, "u0_gesehen", 0.28) - 0.03, hw.u0 - 0.02)
                        self.v_faktor = min(1.0, self.v_faktor * 1.1)
        if KRAFT_ANPASSEN and pl * pr > 0 and self.v_faktor != 1.0:
            g = lambda p: p if abs(p) <= hw.u0 else math.copysign(hw.u0 + (abs(p) - hw.u0) * self.v_faktor, p)
            pl, pr = g(pl), g(pr)
        pl, pr = entsaettigen(pl, pr, hw.u0)
        return pl, pr

    def griff_regler(self, pl, pr, dt, jetzt):
        """Gegen Durchrutschen (Teppich): 1. sanft anfahren (PWM steigt hoechstens RAMPE pro Sekunde, Bremsen sofort),
        2. Rutschen erkennen: laut PWM muesste das Auto in 1 s mehr als 12 cm fahren, laut Karte (LiDAR) faehrt es
        weniger als 35 % davon -> Kraft ueber U0 schrittweise bis 55 % zuruecknehmen, danach langsam wieder hoch."""
        hw = self.ctl.hw
        if not hasattr(self, "griff"):
            self.griff, self.griff_hist, self.rutscht, self.pwm_alt = 1.0, [], False, (0.0, 0.0)
        gp = getattr(self, "gem_pose", None)
        if gp and jetzt - gp[2] < 0.5:
            if not self.griff_hist or jetzt - self.griff_hist[-1][0] > 0.1:
                self.griff_hist.append((jetzt, self.odo_modell, gp[0], gp[1]))
            while self.griff_hist and jetzt - self.griff_hist[0][0] > 1.2:
                self.griff_hist.pop(0)
            if len(self.griff_hist) > 6 and jetzt - self.griff_hist[0][0] > 0.9:
                t0, o0, x0, y0 = self.griff_hist[0]
                soll, ist = abs(self.odo_modell - o0), math.hypot(gp[0] - x0, gp[1] - y0)
                self.rutscht = soll > 0.12 and ist < 0.35 * soll
                self.steckt = soll > 0.15 and ist < 0.04   # dreht durch und kommt gar nicht vom Fleck
                self.laeuft = soll > 0.08 and ist > 0.7 * soll   # faehrt so schnell, wie die PWM verspricht
        else:
            self.griff_hist, self.rutscht, self.steckt = [], False, False
        self.griff = 1.0   # keine automatische Kraftreduktion mehr (Nico: nicht noetig, bremste faelschlich)
        # Umfahren: steht ein Hindernis laenger als 1 s vorne im Weg oder steckt das Auto fest -> kurz zurueck und die
        # Karte plant einen neuen Weg, der das Gesehene meidet. Rueckwaerts nur, wenn hinten Platz ist.
        if self.mode == 6:
            if "Hindernis vorne" in self.app_info:
                self.block_t = getattr(self, "block_t", None) or jetzt
            else:
                self.block_t = None
            # Steckt fest, aber nichts in der Naehe (Boden rutschig / zu wenig Kraft): NICHT zurueck, sondern mehr Kraft.
            # Zurueck + neu planen nur, wenn wirklich etwas im Weg ist.
            hindernis_nah = self.bahn_frei(0.0, laenge=0.4) < 0.25 or self.freiraum()[0] < 0.25
            steckt = getattr(self, "steckt", False) and pl * pr > 0
            if steckt and not hindernis_nah:
                self.extra = min(0.30, getattr(self, "extra", 0.0) + 0.05)
                self.griff_hist, self.steckt = [], False   # erst wieder nach ~1 s neu beurteilen
                aus("steckt ohne Hindernis: mehr Kraft (+%.0f %%)" % (self.extra * 100))
            # Zusatzkraft bleibt, solange er sie braucht; faehrt er so schnell wie erwartet, langsam weniger (1 %/s)
            elif getattr(self, "laeuft", False):
                self.extra = max(0.0, getattr(self, "extra", 0.0) - 0.0002)
            # Rueckwaerts nie anstossen (Nico 03.12.): ganzes Auto mit 5 cm Rand nach hinten pruefen, nicht nur die Spur
            hinten = self.bahn_frei(0.0, laenge=0.5, rand=0.05, rueck=True)
            if getattr(self, "zone_hinten", False):   # hinten Sperrzone (Treppe): nie rueckwaerts
                hinten = 0.0
            hinten_frei = hinten > 0.20
            if ((steckt and hindernis_nah) or (self.block_t and jetzt - self.block_t > 1.0)) \
                    and jetzt > getattr(self, "befreien_bis", 0.0) + 1.5:
                # Nie aufgeben (Nico 03.12.): gleiche Stelle schon mehrmals? Dann alles im Umkreis von 2,5 m meiden,
                # damit die Karte einen deutlich anderen Weg sucht statt immer denselben
                lp = self.lage[:2] if self.lage else (0.0, 0.0)
                self.versuche = [v for v in getattr(self, "versuche", []) if jetzt - v[0] < 30.0
                                 and math.hypot(v[1] - lp[0], v[2] - lp[1]) < 0.5] + [(jetzt, lp[0], lp[1])]
                weit = len(self.versuche) >= 3
                self.befreien_ab, self.befreien_bis, self.griff_hist, self.block_t = jetzt, jetzt + (1.0 if hinten_frei else 0.3), [], None
                self.an_karte(("blockiert", "weit") if weit else ("blockiert",))
                aus("Hindernis: zurueck und neu planen (Versuch %d%s)" % (len(self.versuche), ", sucht anderen Weg" if weit else ""))
            if jetzt < getattr(self, "befreien_bis", 0.0):
                # jeden Takt neu pruefen: nur zurueck, solange hinten >= 10 cm frei sind (mit 5 cm Rand ums Auto);
                # naeher als 25 cm nur noch mit Kriechkraft
                p = 0.0 if jetzt - self.befreien_ab < 0.3 or hinten < 0.10 \
                    else -(hw.u0 + (0.1 if hinten > 0.25 else 0.03))
                self.pwm_alt = (p, p)
                self.app_info = "weicht aus: zurueck, neuer Weg"
                return p, p
            ex = getattr(self, "extra", 0.0)
            if ex > 0 and pl * pr > 0:   # Zusatzkraft (Boden rutschig): beide Seiten gleich viel mehr
                pl, pr = math.copysign(min(1.0, abs(pl) + ex), pl), math.copysign(min(1.0, abs(pr) + ex), pr)

        if pl * pr < 0:   # Drehen auf der Stelle: volle Kraft sofort, ohne Rampe und ohne Griff-Abzug
            self.pwm_alt = (pl, pr)
            return pl, pr

        pl, pr = entsaettigen(pl, pr, hw.u0)
        self.rampe_aktiv = False

        # Rampe: Anhalten / langsamer sofort. Schneller werden beide Seiten GEMEINSAM (gleicher Anteil des Wegs zum Ziel):
        # frueher stieg jede Seite einzeln, die schwaechere war zuerst am Ziel -> beim Anfahren eine ungewollte Kurve.
        def ab(p, alt):          # Startwert: beim Anfahren / Richtungswechsel ab U0 (darunter steht er)
            return math.copysign(hw.u0, p) if (p != 0.0 and alt * p <= 0) else alt

        def mehr(p, alt):        # wie viel PWM noch zugelegt werden muss (0 = anhalten, langsamer oder schon da)
            return 0.0 if p == 0.0 or (abs(p) <= abs(alt) and p * alt >= 0) else abs(p - alt)
        al, ar = ab(pl, self.pwm_alt[0]), ab(pr, self.pwm_alt[1])
        gross = max(mehr(pl, al), mehr(pr, ar))
        if gross > RAMPE * dt:
            self.rampe_aktiv = True
            f = RAMPE * dt / gross
            pl = pl if mehr(pl, al) == 0.0 else al + (pl - al) * f
            pr = pr if mehr(pr, ar) == 0.0 else ar + (pr - ar) * f
        self.pwm_alt = (pl, pr)
        return pl, pr

    def modell_weg(self, pl, pr, dt):
        """Weg aus der PWM schaetzen (wie der Regler: Tempo = (PWM - U0) * KV), mit Vorzeichen."""
        hw = self.ctl.hw
        v = lambda p: (1 if p >= 0 else -1) * max(0.0, abs(p) - hw.u0) * hw.kV
        self.odo_modell += (v(pl) + v(pr)) / 2 * dt

    def app_schritt(self, jetzt):
        hw = self.ctl.hw
        dt = min(0.1, jetzt - getattr(self, "t_app", jetzt))
        self.t_app = jetzt
        if not self.lid.lebt(hw.lidarTimeout):
            self.stop("STOERUNG: LiDAR liefert keine Umdrehung")
            return
        frei = self.vorne_frei()
        if self.mode == 5:   # Joystick: v vorwaerts, w nach links
            v, w, t = self.joy
            if jetzt - t > JOY_TIMEOUT:
                v, w = 0.0, 0.0
            # Kollisionsvermeidung mit den echten Auto-Massen: vorwaerts, rueckwaerts und Drehen getrennt pruefen
            vo, hi, dr = self.freiraum()
            stop_v = max(0.05, hw.stopAbstand - VORNE_LIDAR)   # Abstand Stossstange - Hindernis, ab dem nicht mehr vorwaerts
            info = []
            if v > 0:
                vmax = 1.0 if vo > stop_v + 0.5 else max(0.0, (vo - stop_v) / 0.5)
                if vmax < v:
                    v = vmax
                    info.append("vorne %.2f m" % vo)
            elif v < 0:
                vmax = 1.0 if hi > 0.10 + 0.4 else max(0.0, (hi - 0.10) / 0.4)
                if vmax < -v:
                    v = -vmax
                    info.append("hinten %.2f m" % hi)
            if w != 0 and dr < 0.03:
                w = 0.0
                info.append("zum Drehen zu eng (%.2f m)" % max(0.0, dr))
            self.app_info = ("Hindernis: " + ", ".join(info) + " (Joystick: andere Richtung)") if info \
                else "Karte scannen: mit dem Joystick fahren"
            # Geradeaus-Halten: Joystick (fast) gerade nach vorne/hinten -> Richtung aus der Karte festhalten und nachregeln
            th = None
            try:
                while True:
                    m = self.zur_steuerung.get_nowait()
                    if m[0] == "pose":
                        th = m[1]
                        self.gem_pose = (m[3], m[4], m[2])
                        self.lage = (m[3], m[4], m[1], m[2])
            except queue.Empty:
                pass
            if th is not None:
                self.hand_th = th
            if abs(self.joy[1]) < 0.03 and abs(v) > 0.03 and getattr(self, "hand_th", None) is not None:
                if getattr(self, "halte_th", None) is None:
                    self.halte_th = self.hand_th
                fehl = (self.halte_th - self.hand_th + math.pi) % (2 * math.pi) - math.pi
                w = max(-0.25, min(0.25, 2.0 * fehl)) * (1 if v > 0 else -1)
            else:
                self.halte_th = None
            L, R = v - w * hw.handDreh, v + w * hw.handDreh
            m = max(1.0, abs(L), abs(R))
            def pwm(x):
                x /= m
                return 0.0 if abs(x) < 0.02 else (1 if x > 0 else -1) * (hw.u0 + abs(x) * (hw.handPwmMax - hw.u0))
            pl, pr = pwm(L), pwm(R)
            if pl * pr < 0:   # Raeder gegeneinander = Drehen auf der Stelle: in Stoessen im LiDAR-Takt (Karte bleibt sicher)
                pl, pr = self.dreh_regeln(pl, pr, jetzt, staerke=abs(self.joy[1]))
        elif self.mode == 7:   # Standort pruefen: 4 Umdrehungen auf der Stelle, die Karte ortet dabei mit
            try:
                while True:
                    m = self.zur_steuerung.get_nowait()
                    if m[0] == "pose":
                        th = m[1]
                        if self.orten_th is not None:
                            d = (th - self.orten_th + math.pi) % (2 * math.pi) - math.pi
                            self.orten_winkel += abs(d)
                        self.orten_th = th
                        self.lage = (m[3], m[4], m[1], m[2])
            except queue.Empty:
                pass
            umdr = self.orten_winkel / (2 * math.pi)
            if umdr >= self.orten_ziel:
                self.stop("Umgebung gescannt" if self.orten_scan else "Standort geprueft (4 Umdrehungen)")
                return
            if jetzt - self.mode_t > 60.0:
                self.stop("Standort pruefen: nach 90 s abgebrochen (dreht das Auto?)")
                return
            t_p, w_p = self.orten_pruef
            if jetzt - t_p > 0.5:   # Drehtempo aus der Karte messen und die Kraft nachstellen (Ziel 35-100 Grad/s)
                self.orten_pwm = self.dreh_anpassen(self.orten_pwm, (self.orten_winkel - w_p) / (jetzt - t_p))
                self.orten_pruef = (jetzt, self.orten_winkel)
            pl, pr = self.dreh_regeln(-1.0, 1.0, jetzt)
            self.app_info = ("Umgebung scannen: %.0f %%" % (umdr / self.orten_ziel * 100)) if self.orten_scan \
                else "Standort pruefen: %.1f von 4 Umdrehungen" % umdr
        else:                # Flaggen abfahren
            try:
                while True:
                    m = self.zur_steuerung.get_nowait()
                    if m[0] == "nav":   # alte "pose"-Meldungen (vom Standort pruefen) ueberspringen
                        self.nav = m
            except queue.Empty:
                pass
            # Lage hoechstens 0,35 s alt (sonst dreht/faehrt er blind weiter, Fahrten 03.12. abends: Lage verloren)
            if self.nav is None or jetzt - self.nav[5] > 0.35:
                pl, pr, self.app_info = 0.0, 0.0, "wartet auf die Ortung in der Karte"
            else:
                _, pose, pfad, idx, n, _ = self.nav[:6]
                erk = getattr(self, "erkunden", False)
                sperr = self.nav[6] if len(self.nav) > 6 else {}
                self.zone_hinten = sperr.get("hinten", False)
                if sperr.get("fertig"):
                    self.stop("Erkunden fertig, Karte gespeichert")
                    self.letzter_grund = "ZIEL: alles erkundet, Karte gespeichert"
                    return
                self.gem_pose = (pose[0], pose[1], self.nav[5])
                self.lage = (pose[0], pose[1], pose[2], self.nav[5])
                if n == 0:
                    self.stop("Keine Flaggen gesetzt")
                    return
                vb = self.verbessern_schritt(jetzt, idx, n) if getattr(self, "verbessern", False) else None
                if vb == "fertig":
                    return
                if vb is None and idx >= n:
                    self.stop("Alle %d Flaggen erreicht" % n)
                    self.letzter_grund = "ZIEL: alle %d Flaggen erreicht" % n
                    return
                if vb is not None:   # Karte verbessern: dreht gerade rundum (Fahren pausiert)
                    pl, pr, info = vb
                elif not pfad:
                    pl, pr, info = 0.0, 0.0, "sucht naechste unbekannte Stelle" if erk else \
                        ("plant den Weg zur Flagge %d" % (idx + 1) if sperr.get("plant") else "kein Weg zur Flagge %d" % (idx + 1))
                else:
                    pl, pr, info = navi.folgen(pose, pfad, {"u0": hw.u0, "kV": hw.kV, "tempo": self.nav_tempo,
                                                           "dreh_pwm": self.dreh_start(), "stop": hw.stopAbstand,
                                                           "dreh_frei": self.freiraum()[2]}, self.bahn_frei)
                if vb is None:
                    pl, pr = self.tempo_regeln(pl, pr, jetzt)
                if pl * pr < 0 and vb is None:
                    pl, pr = self.dreh_regeln(pl, pr, jetzt, rest=navi.dreh_rest)
                if sperr.get("vorne") and pl + pr > 0 and pl * pr >= 0:   # nie vorwaerts in eine Sperrzone (Treppe)
                    pl, pr, info = 0.0, 0.0, "Hindernis vorne: Sperrzone"
                if vb is not None:
                    self.app_info = info
                elif getattr(self, "verbessern", False):
                    self.app_info = "Karte verbessern: %s (Rundum in %.0f m)" % (
                        info.replace("zur Flagge", "zum Ziel").replace("Flagge 1", "Ziel"),
                        max(0.0, VERBESSERN_ABSTAND - self.vb["weg"]))
                else:
                    self.app_info = ("Erkunden: %s" % info.replace("zur Flagge", "zum naechsten Ziel")) if erk else "Flagge %d von %d: %s" % (idx + 1, n, info)
        if self.mode in (5, 6):
            pl, pr = self.griff_regler(pl, pr, dt, jetzt)
            self.nachlernen(jetzt, pl, pr)
        # fluessig drehen: Halte-Kraft darf unter U0 liegen (roh = ohne Untergrenze), sonst wie immer
        self.hw.motoren(pl, pr, roh=pl * pr < 0 and getattr(self, "dreh_fluessig", False))
        self.pwm = (pl, pr)
        self.modell_weg(pl, pr, dt)

    def lauf(self):
        self.karte.start()
        if not self._lidar_starten(melden=True):
            # ohne LiDAR trotzdem weiterlaufen: die Handy-App zeigt "KEINE DATEN", Fahren ist gesperrt
            threading.Thread(target=self._lidar_wiederholen, daemon=True).start()
        aus("Auto2026 v5 (Raspberry Pi) bereit. Taster = Start. Anzeige: http://<Pi>:8080  ('hilfe' fuer Befehle)")
        if sys.stdin and sys.stdin.isatty():
            threading.Thread(target=self._stdin, daemon=True).start()
        naechst = time.monotonic()
        while True:
            try:
                while True:
                    self.befehl(self.befehle.get_nowait())
            except queue.Empty:
                pass
            try:
                self.schritt()
            except Exception:
                import traceback
                self.hw.motoren(0, 0)
                aus("FEHLER im Programm (Auto angehalten, Programm laeuft weiter):\n" + traceback.format_exc())
                try:
                    self.stop("Programmfehler, siehe journalctl")
                except Exception:
                    self.mode = 0
            if time.monotonic() - getattr(self, "karte_check", 0.0) > 2.0:
                self.karte_check = time.monotonic()
                if not self.karte.is_alive():   # Karten-Prozess (App, Karte) abgestuerzt: ganz neu starten, systemd startet wieder
                    self.hw.motoren(0, 0)
                    aus("Karten-Prozess beendet: Programm startet neu (systemd)")
                    os._exit(1)
            naechst += TAKT
            warte = naechst - time.monotonic()
            if warte > 0:
                time.sleep(warte)
            else:
                naechst = time.monotonic()   # zu langsam: nicht aufholen

    def _lidar_ports(self):
        import glob
        ports = [self.lid.port] + sorted(glob.glob("/dev/serial/by-id/*")) + sorted(glob.glob("/dev/ttyUSB*")) \
            + sorted(glob.glob("/dev/ttyACM*"))
        return list(dict.fromkeys(p for p in ports if p))

    def _lidar_starten(self, melden=False):
        fehler = "kein USB-Seriell-Geraet gefunden"
        if self.lid.ser is not None and not getattr(self, "_lid_versucht", False):   # Schnittstelle schon da (Test)
            self._lid_versucht = True
            try:
                self.lid.start()
                return True
            except Exception as e:
                fehler = str(e)
        self._lid_versucht = True
        for port in self._lidar_ports():
            if not os.path.exists(port):
                fehler = "%s gibt es nicht" % port
                continue
            try:
                if self.lid.ser is not None:
                    try:
                        self.lid.ser.close()
                    except Exception:
                        pass
                    self.lid.ser = None
                self.lid.port = port
                self.lid.start()
                aus("LiDAR an %s gestartet." % port)
                return True
            except Exception as e:
                fehler = "%s: %s" % (port, e)
        if melden:
            aus("LiDAR startet nicht (%s). USB-Adapter eingesteckt? 'ls /dev/ttyUSB*' pruefen. "
                "Handy-App laeuft trotzdem, neuer Versuch alle 3 s." % fehler)
        return False

    def _lidar_wiederholen(self):
        n = 0
        while True:
            time.sleep(3.0)
            n += 1
            if self._lidar_starten(melden=(n % 10 == 0)):
                return

    def _stdin(self):
        for zeile in sys.stdin:
            self.befehle.put(zeile)

    def beenden(self):
        self.schreiber.stop()
        try:
            self.hw.aus()
        finally:
            self.lid.stop()
            try:
                self.zur_karte.put(("ende",), timeout=0.5)
            except Exception:
                pass
            if self.karte.is_alive():
                self.karte.join(1.0)
                if self.karte.is_alive():
                    self.karte.terminate()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--web", type=int, default=8080)
    arg = p.parse_args()
    auto = Auto(arg.port, arg.web)
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        auto.lauf()
    except KeyboardInterrupt:
        aus("Programm beendet.")
    finally:
        auto.beenden()


if __name__ == "__main__":
    main()
