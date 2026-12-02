"""Fahrtenschreiber: jede Fahrt (Wettbewerb, Motortest, Karte scannen, Flaggen, Standort pruefen) als CSV-Datei.

Eine Zeile pro Regeltakt (50 Hz): Zeit, Modus, PWM links/rechts, Lage aus der Karte (x, y, Richtung),
Alter dieser Lage, Abstand vorne, Info-Text. Dateien: fahrten/schreiber/<Datum>_<Uhrzeit>_<modus>.csv
Herunterladen in der App: Reiter «Update», Kasten «Fahrtenschreiber». Es bleiben die neusten MAX_DATEIEN Dateien.
"""
import math
import os
import time

HIER = os.path.dirname(os.path.abspath(__file__))
ORDNER = os.path.join(HIER, "fahrten", "schreiber")
MAX_DATEIEN = 40
KOPF = "t_s;modus;pwm_l;pwm_r;x_m;y_m;richtung_grad;lage_alter_s;vorne_m;info\n"
KURZ = {2: "wettbewerb", 3: "motortest", 5: "hand", 6: "flaggen", 7: "orten"}


def _zahl(v, fmt):
    return "" if v is None else fmt % v


class Fahrtenschreiber:
    def __init__(self, ordner=None):
        self.ordner = ordner or ORDNER
        self.f = None
        self.pfad = ""
        self.modus = None
        self.t0 = 0.0
        self.t_flush = 0.0
        self.zeilen = 0

    def laeuft(self):
        return self.f is not None

    def start(self, modus, jetzt):
        self.stop()
        self.modus = modus   # auch bei Fehler setzen, sonst versucht er es jeden Takt neu
        try:
            os.makedirs(self.ordner, exist_ok=True)
            name = "%s_%s.csv" % (time.strftime("%Y-%m-%d_%H%M%S"), KURZ.get(modus, "modus%d" % modus))
            self.pfad = os.path.join(self.ordner, name)
            self.f = open(self.pfad, "w", buffering=65536)
            self.f.write(KOPF)
        except OSError:
            self.f = None
            return
        self.t0, self.t_flush, self.zeilen = jetzt, jetzt, 0
        self._aufraeumen()

    def zeile(self, jetzt, modus, pl, pr, lage, vorne, info):
        """lage = (x, y, richtung_rad, zeitpunkt) oder None"""
        if self.f is None:
            return
        if lage:
            x, y, th, tl = lage
            xs, ys = _zahl(x, "%.3f"), _zahl(y, "%.3f")
            ths = _zahl(None if th is None else math.degrees(th), "%.1f")
            alt = "%.2f" % max(0.0, jetzt - tl)
        else:
            xs = ys = ths = alt = ""
        info = (info or "").replace(";", ",").replace("\n", " ")
        try:
            self.f.write("%.3f;%d;%.3f;%.3f;%s;%s;%s;%s;%s;%s\n" % (
                jetzt - self.t0, modus, pl, pr, xs, ys, ths, alt, _zahl(vorne, "%.2f"), info))
            self.zeilen += 1
            if jetzt - self.t_flush > 1.0:
                self.t_flush = jetzt
                self.f.flush()
        except (OSError, ValueError):
            self.stop()

    def stop(self):
        if self.f is not None:
            try:
                self.f.close()
            except OSError:
                pass
        self.f = None
        self.modus = None

    def _aufraeumen(self):
        try:
            alle = sorted(n for n in os.listdir(self.ordner) if n.endswith(".csv"))
            for n in alle[:-MAX_DATEIEN]:
                os.remove(os.path.join(self.ordner, n))
        except OSError:
            pass


def liste(ordner=None):
    """[(name, groesse_bytes)], neuste zuerst"""
    ordner = ordner or ORDNER
    try:
        namen = sorted((n for n in os.listdir(ordner) if n.endswith(".csv")), reverse=True)
        return [(n, os.path.getsize(os.path.join(ordner, n))) for n in namen]
    except OSError:
        return []


def datei(name, ordner=None):
    """Pfad einer Aufzeichnung oder None (nur einfache Dateinamen aus dem Ordner, kein ../)"""
    ordner = ordner or ORDNER
    if not name or "/" in name or "\\" in name or name.startswith(".") or not name.endswith(".csv"):
        return None
    p = os.path.join(ordner, name)
    return p if os.path.isfile(p) else None
