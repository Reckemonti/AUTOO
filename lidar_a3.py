"""RPLIDAR A3 am Raspberry Pi ueber den USB-Adapter (CP2102, /dev/ttyUSB0), 256000 Baud, Standard-SCAN.

Gleiche Logik wie lidar.h im ESP32-Programm v4:
- Winkel werden in Fahrzeug-Grad umgerechnet: 0 = vorne, GEGEN den Uhrzeigersinn positiv (links +), Bereich 0..360.
- Distanz in m, 0 = kein Echo (Qualitaet 0 oder naeher als 0,15 m).
- Motor: DTR aus = Motor an (USB-Adapter), Drehzahl ueber den Befehl MOTOR_PWM (0xF0) auf LIDAR_HZ geregelt.
Ein eigener Thread liest die Schnittstelle, der Regler holt die Punkte mit holen().
"""
import threading
import time

import numpy as np

KOPF = bytes([0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81])


def parse(buf, winkel_versatz):
    """Zerlegt eine Folge von 5-Byte-Messpunkten (ab Anfang synchron). Gibt (ok, a, d, start, rest_index) zurueck.

    ok = False, wenn ein Pruefbit falsch ist (dann ab rest_index neu synchronisieren).
    """
    n = len(buf) // 5
    if n == 0:
        return True, None, None, None, 0
    r = np.frombuffer(bytes(buf[:n * 5]), dtype=np.uint8).reshape(n, 5)
    s = r[:, 0] & 1
    ns = (r[:, 0] >> 1) & 1
    c = r[:, 1] & 1
    gut = (s != ns) & (c == 1)
    if not gut.all():
        k = int(np.argmin(gut))   # erster schlechter Punkt
        if k == 0:
            return False, None, None, None, 1
        r = r[:k]
        n = k
    qual = r[:, 0] >> 2
    w = ((r[:, 1].astype(np.uint16) >> 1) | (r[:, 2].astype(np.uint16) << 7)) / 64.0
    d = (r[:, 3].astype(np.uint16) | (r[:, 4].astype(np.uint16) << 8)) / 4000.0
    d = np.where((qual == 0) | (d < 0.15), 0.0, d)
    a = np.mod(winkel_versatz - w, 360.0)
    return True, a.astype(np.float32), d.astype(np.float32), s[:n].astype(bool), n * 5


class LidarA3:
    def __init__(self, port="/dev/ttyUSB0", winkel_versatz=0.0, ziel_hz=10.0, ser=None):
        self.port, self.off, self.ziel_hz = port, winkel_versatz, ziel_hz
        self.ser = ser
        self.lock = threading.Lock()
        self._a, self._d = [], []
        self.hz = 0.0
        self.umdrehungen = 0
        self.t_umdrehung = 0.0
        self.verloren = 0
        self.punkte_pro_umdrehung = 0
        self._zaehler = 0
        self.pwm = 660
        self._t_start = 0.0
        self._lauf = False
        self.letzter_scan = None   # (a, d) der letzten vollen Umdrehung (fuer Karte/Anzeige)
        self._scan_a, self._scan_d = [], []
        self.fehler = ""

    # ---- Schnittstelle ----
    def _sende(self, cmd, daten=b""):
        if daten:
            p = bytes([0xA5, cmd, len(daten)]) + daten
            ck = 0
            for b in p:
                ck ^= b
            p += bytes([ck])
        else:
            p = bytes([0xA5, cmd])
        self.ser.write(p)

    def motor_pwm(self, pwm):
        self.pwm = int(max(200, min(1023, pwm)))
        self._sende(0xF0, bytes([self.pwm & 0xFF, self.pwm >> 8]))

    def start(self):
        if self.ser is None:
            import serial   # python3-serial
            self.ser = serial.Serial(self.port, 256000, timeout=0.05)
        self.ser.dtr = False          # USB-Adapter: DTR aus = Motor an
        self.motor_pwm(self.pwm)
        time.sleep(0.8)
        self._sende(0x25)             # STOP (falls noch ein Scan laeuft)
        time.sleep(0.05)
        self.ser.reset_input_buffer()
        self._sende(0x20)             # SCAN
        self._lauf = True
        self.thread = threading.Thread(target=self._lesen, daemon=True)
        self.thread.start()

    def stop(self):
        self._lauf = False
        try:
            self._sende(0x25)
            self.motor_pwm(0)
            self.ser.dtr = True
        except Exception:
            pass

    # ---- Lesen (eigener Thread) ----
    def _lesen(self):
        buf = bytearray()
        sync = False
        while self._lauf:
            try:
                neu = self.ser.read(4096)
            except Exception as e:   # USB ausgesteckt o. ae.
                self.fehler = str(e)
                time.sleep(0.1)
                continue
            if not neu:
                continue
            buf += neu
            if not sync:
                i = buf.find(KOPF)
                if i < 0:
                    del buf[:max(0, len(buf) - 6)]
                    continue
                del buf[:i + 7]
                sync = True
            self.verarbeiten(buf)

    def verarbeiten(self, buf):
        """Zerlegt buf (synchron auf Punktgrenze), entfernt die verarbeiteten Bytes."""
        while len(buf) >= 5:
            ok, a, d, s, n = parse(buf, self.off)
            if not ok:
                del buf[:n]        # ein Byte weiter, neu versuchen
                continue
            if n == 0:
                break
            del buf[:n]
            self._neu(a, d, s)

    def _neu(self, a, d, s):
        starts = np.flatnonzero(s)
        teile = np.split(np.arange(len(a)), starts) if len(starts) else [np.arange(len(a))]
        with self.lock:
            for j, idx in enumerate(teile):
                if j > 0:   # Teil beginnt mit einem Startpunkt = neue Umdrehung
                    jetzt = time.monotonic()
                    if self._t_start:
                        self.hz = 1.0 / max(1e-3, jetzt - self._t_start)
                        if self.ser is not None and self._lauf:
                            try:
                                self.motor_pwm(self.pwm + 4.0 * (self.ziel_hz - self.hz))
                            except Exception:
                                pass
                    self._t_start = jetzt
                    self.umdrehungen += 1
                    self.t_umdrehung = jetzt
                    self.punkte_pro_umdrehung = self._zaehler
                    self._zaehler = 0
                    if self._scan_a:
                        self.letzter_scan = (np.concatenate(self._scan_a), np.concatenate(self._scan_d))
                    self._scan_a, self._scan_d = [], []
                if len(idx) == 0:
                    continue
                self._a.append(a[idx])
                self._d.append(d[idx])
                self._scan_a.append(a[idx])
                self._scan_d.append(d[idx])
                self._zaehler += len(idx)
            if sum(len(x) for x in self._a) > 20000:   # niemand holt ab: alte Punkte verwerfen
                self.verloren += len(self._a[0])
                self._a.pop(0)
                self._d.pop(0)

    def holen(self):
        """Alle Punkte seit dem letzten Aufruf: (a, d) als numpy float32."""
        with self.lock:
            if not self._a:
                return np.zeros(0, np.float32), np.zeros(0, np.float32)
            a, d = np.concatenate(self._a), np.concatenate(self._d)
            self._a, self._d = [], []
        return a, d

    def lebt(self, timeout):
        return time.monotonic() - self.t_umdrehung < timeout
