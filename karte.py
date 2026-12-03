"""Karte (SLAM) und Live-Anzeige im Browser. Laeuft als eigener Prozess, damit der Regler nie warten muss.

SLAM: Raster 5 cm. Jede LiDAR-Umdrehung wird an die bisherige Karte angepasst (Suche ueber Verschiebung und Drehung,
grob und dann fein), danach eingetragen (Treffer = belegt, Strahl davor = frei).
Die Karte dient nur zum Ansehen und Speichern: der Regler faehrt weiter nur mit dem LiDAR-Bild (wie getestet).

Anzeige: http://<Pi>:8080  (Handy im gleichen WLAN, oder WLAN «Auto2026» vom Pi selbst, siehe Anleitung).
"""
import base64
import json
import math
import os
import subprocess
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

HIER = os.path.dirname(os.path.abspath(__file__))


class Slam:
    # Raster: x (Startrichtung) von -60 bis +110 m, y (quer) von -60 bis +60 m (03.12.: vorher -10..100 / +-35 m, die
    # Fahrten kamen bis x -9,9 und y 34,8 -> Waende dahinter wurden abgeschnitten). Speicher etwa 140 MB.
    def __init__(self, x_min=-60.0, x_max=110.0, y_halb=60.0, res=0.05, lidar_x=0.065):
        self.res = res
        self.nx = int((x_max - x_min) / res)
        self.ny = int(2 * y_halb / res)
        self.cx = int(-x_min / res)          # Spalte von x = 0
        self.cy = self.ny // 2               # Zeile von y = 0
        # Feine Wandschicht nur fuer die Anzeige (LiDAR misst auf ca. 1-2 cm genau): FEIN Zellen pro Kartenzelle und Richtung.
        # Die Ortung arbeitet weiter auf dem 5-cm-Raster (erprobt); die feine Schicht zeigt die Waende so scharf, wie gemessen.
        self.fein = 3
        self.lidar_x = lidar_x
        self.reset()

    def reset(self):
        self.L = np.zeros((self.ny, self.nx), np.float32)     # log-odds: >0 belegt, <0 frei
        self.S = np.zeros((self.ny, self.nx), np.float32)     # Treffer-Bild (weich) fuer die Anpassung
        self.F = np.zeros((self.ny * self.fein, self.nx * self.fein), np.uint8)   # feine Treffer-Zaehler (nur Anzeige)
        self.pose = np.zeros(3)                              # x, y (m), theta (rad); Start = 0, 0, 0
        self.v = np.zeros(3)                                 # letzte Bewegung pro Umdrehung
        self.pfad = [(0.0, 0.0)]
        self.weg = [(0.0, 0.0)]   # alle befahrenen Punkte (bleibt bei Standort setzen, wird mitgespeichert): dort ist sicher frei
        self.scans = 0
        self.guete = 0.0
        self.box = [self.cy, self.cy, self.cx, self.cx]   # benutzter Bereich (i0, i1, j0, j1)
        self.letzte_punkte = np.zeros((0, 2), np.float32)
        self.hdg_alt = None
        self.odo_alt = None
        self.t_scan = 0.0
        self.flaggen = []
        self.zonen = []    # Sperrzonen (x0, y0, x1, y1) in m: fuer die Wegplanung wie Waende

    # ---- Hilfen ----
    def _zelle(self, x, y):
        return (np.floor(y / self.res).astype(np.int64) + self.cy, np.floor(x / self.res).astype(np.int64) + self.cx)

    @staticmethod
    def punkte(a, d, max_n=360, dmax=25.0):
        """LiDAR-Punkte (Grad, m) -> hoechstens 1 Punkt pro Grad, nur gueltige."""
        ok = (d > 0.15) & (d < dmax)
        a, d = a[ok], d[ok]
        if len(a) == 0:
            return a, d
        k = np.floor(a).astype(np.int64) % 360
        _, i = np.unique(k, return_index=True)
        return a[i], d[i]

    def _welt(self, pose, px, py):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return pose[0] + c * px - s * py, pose[1] + s * px + c * py

    def _wert(self, pose, px, py):
        x, y = self._welt(pose, px, py)
        i, j = self._zelle(x, y)
        ok = (i >= 0) & (i < self.ny) & (j >= 0) & (j < self.nx)
        return float(self.S[i[ok], j[ok]].sum()) / max(1, len(px))

    def _suche(self, pose, px, py, dxy, sxy, dth, sth, th_sigma=math.radians(2), xy_sigma=0.1):
        # Bei Gleichstand (z. B. langer Gang, der ueberall gleich aussieht) gewinnt die Vorhersage: Abzug je Abstand.
        # 10 cm weg von der Vorhersage kosten 2 % der Punkte: nur deutliche Wandhinweise verschieben die Lage.
        best, bp = -1e9, pose
        strafe = 0.02 * len(px)
        xs = np.arange(-dxy, dxy + 1e-9, sxy)
        ths = np.arange(-dth, dth + 1e-9, sth)
        for th in ths:
            c, s = math.cos(pose[2] + th), math.sin(pose[2] + th)
            wx, wy = c * px - s * py, s * px + c * py
            # alle Verschiebungen auf einmal
            X = (pose[0] + xs)[:, None, None] + wx[None, None, :]
            Y = (pose[1] + xs)[None, :, None] + wy[None, None, :]
            i = np.floor(Y / self.res).astype(np.int64) + self.cy
            j = np.floor(X / self.res).astype(np.int64) + self.cx
            np.clip(i, 0, self.ny - 1, out=i)
            np.clip(j, 0, self.nx - 1, out=j)
            sc = self.S[i, j].sum(axis=2) - strafe * ((xs[:, None] ** 2 + xs[None, :] ** 2) / xy_sigma ** 2 + (th / th_sigma) ** 2)
            k = np.unravel_index(int(np.argmax(sc)), sc.shape)
            if sc[k] > best:
                best = float(sc[k])
                bp = np.array([pose[0] + xs[k[0]], pose[1] + xs[k[1]], pose[2] + th])
        return bp, self._wert(bp, px, py)

    # ---- eine Umdrehung ----
    def scan(self, a, d, hdg_deg=None, odo=None, eintragen=True):
        """Eine Umdrehung eintragen. hdg_deg = Richtung vom Regler (Grad), odo = gefahrener Weg vom Regler (m, geschaetzt
        aus der PWM). Beide sind nur Startwerte fuer die Suche; ohne sie wird die letzte Bewegung fortgeschrieben."""
        a, d = self.punkte(np.asarray(a, np.float64), np.asarray(d, np.float64))
        if len(a) < 30:
            return False
        ar = np.radians(a)
        px = self.lidar_x + d * np.cos(ar)
        py = d * np.sin(ar)
        jetzt = time.monotonic()
        luecke = jetzt - self.t_scan if getattr(self, "t_scan", 0.0) else 0.0   # Zeit seit der letzten Umdrehung (normal 0,1 s)
        self.t_scan = jetzt
        if self.scans == 0:
            neu = self.pose.copy()
        else:
            vor = self.pose + self.v
            if hdg_deg is not None and self.hdg_alt is not None:   # Drehung vom Regler als Startwert
                vor[2] = self.pose[2] + math.radians(hdg_deg - self.hdg_alt)
            if odo is not None and self.odo_alt is not None:       # Weg vom Regler: unabhaengig von der Karte
                s = odo - self.odo_alt            # beim Fahren von Hand auch rueckwaerts
                vor[0] = self.pose[0] + s * math.cos(vor[2])
                vor[1] = self.pose[1] + s * math.sin(vor[2])
            # Fuer die Suche vorne nur Punkte bis 12 m (weiter vorne ist die Karte noch leer: das wuerde das Auto nach hinten
            # ziehen), hinten alle; davon jeden 2. (schneller). Eingetragen werden alle Punkte.
            nah = (d < 12.0) | (px < 0)   # hinter dem Auto: schon aus der Naehe gesehen, also in der Karte
            if nah.sum() < 30:
                nah = d < 25.0
            sx, sy = px[nah][::2], py[nah][::2]
            breit = hdg_deg is None or self.hdg_alt is None   # ohne Richtung vom Regler: Drehung weiter suchen
            # ohne Richtung vom Regler (von Hand, Flaggen, bereit): Drehung kaum vorhersagbar -> weit suchen, Drehung kaum bestrafen
            sig = math.radians(20 if breit else 2)
            if luecke > 0.35:
                # Fahrten 03.12. abends: Ortung bekam 1-4 s keine Umdrehung (Rechner ausgelastet), das Auto drehte weiter ->
                # Vorhersage falsch, Suche zu eng -> Lage verloren. Nach einer Luecke weit suchen (Drehung +-70 Grad, 0,6 m).
                # Startwert: letzte Drehung weiter, hoechstens 0,5 s lang (die Steuerung haelt nach 0,35 s ohne Lage an)
                breit = True
                sig = math.radians(60)
                vor = self.pose.copy()
                vor[2] += self.v[2] * min(luecke, 0.5) / 0.1
                g1, _ = self._suche(vor, sx[::2], sy[::2], 0.6, 0.1, math.radians(70), math.radians(3), sig, 0.5)
                p1, _ = self._suche(g1, sx, sy, 0.15, 0.05, math.radians(6), math.radians(1.5), sig, 0.5)
            else:
                p1, _ = self._suche(vor, sx, sy, 0.25, 0.05, math.radians(25 if breit else 4), math.radians(1.5 if breit else 1), sig)
            p2, g = self._suche(p1, sx, sy, 0.05, 0.0125, math.radians(1), math.radians(0.25), sig)
            if g < 0.5 and not breit:   # passt schlecht: der Richtung vom Regler nicht trauen, weit suchen
                w = self.pose + self.v
                q1, _ = self._suche(w, sx, sy, 0.25, 0.05, math.radians(25), math.radians(1.5), math.radians(20))
                q2, gq = self._suche(q1, sx, sy, 0.05, 0.0125, math.radians(1), math.radians(0.25), math.radians(20))
                if gq > g + 0.1:
                    p2, g = q2, gq
            self.guete = g
            neu = p2 if g > 0.15 else vor   # schlechte Anpassung: Vorhersage nehmen
            step = neu - self.pose
            erlaubt = 0.6 if luecke <= 0.35 else min(1.2, 0.6 + 0.4 * luecke)
            if abs(step[0]) > erlaubt or abs(step[1]) > erlaubt:   # Sprung: unplausibel, Vorhersage nehmen
                neu = vor
            self.v = 0.5 * self.v + 0.5 * (neu - self.pose) if luecke <= 0.35 else np.zeros(3)
        if hdg_deg is not None:
            self.hdg_alt = hdg_deg
        self.odo_alt = odo
        self.pose = neu
        if eintragen == "wenn_gut":   # Karte verbessern: nur eintragen, wenn die Ortung sicher passt (sonst verschmiert sie)
            eintragen = self.guete >= 0.4
        if eintragen:   # beim Flaggen-Abfahren nur orten, die gespeicherte Karte bleibt wie sie ist
            self._eintragen(px, py)
        self.scans += 1
        self.pfad.append((float(self.pose[0]), float(self.pose[1])))
        if not self.weg or math.hypot(self.pose[0] - self.weg[-1][0], self.pose[1] - self.weg[-1][1]) > 0.05:
            self.weg.append((float(self.pose[0]), float(self.pose[1])))
        wx, wy = self._welt(self.pose, px, py)
        self.letzte_punkte = np.stack([wx, wy], 1).astype(np.float32)
        return True

    def _eintragen(self, px, py):
        wx, wy = self._welt(self.pose, px, py)
        ox, oy = self._welt(self.pose, np.array([self.lidar_x]), np.array([0.0]))
        # freie Zellen entlang der Strahlen (Abtastung alle 5 cm, das letzte Stueck vor dem Treffer bleibt frei von Abzug)
        dist = np.hypot(wx - ox[0], wy - oy[0])
        m = int(np.ceil(dist.max() / self.res))
        t = np.arange(m)[None, :] * self.res / np.maximum(dist[:, None], 1e-6)
        gueltig = t < (1.0 - self.res * 1.5 / np.maximum(dist[:, None], 1e-6))
        fx = ox[0] + (wx - ox[0])[:, None] * t
        fy = oy[0] + (wy - oy[0])[:, None] * t
        fi, fj = self._zelle(fx[gueltig], fy[gueltig])
        ok = (fi >= 0) & (fi < self.ny) & (fj >= 0) & (fj < self.nx)
        fi, fj = fi[ok], fj[ok]
        idx = np.unique(fi * self.nx + fj)
        Lf = self.L.reshape(-1)
        Lf[idx] = np.maximum(Lf[idx] - 0.3, -4.0)
        hi, hj = self._zelle(wx, wy)
        ok = (hi >= 1) & (hi < self.ny - 1) & (hj >= 1) & (hj < self.nx - 1)
        hi, hj = hi[ok], hj[ok]
        h = np.unique(hi * self.nx + hj)
        Lf[h] = np.minimum(Lf[h] + 0.9, 4.0)
        hi, hj = h // self.nx, h % self.nx
        # feine Schicht: jede getroffene feine Zelle einmal pro Umdrehung zaehlen
        rf = self.res / self.fein
        gi = np.floor(wy / rf).astype(np.int64) + self.cy * self.fein
        gj = np.floor(wx / rf).astype(np.int64) + self.cx * self.fein
        ok = (gi >= 0) & (gi < self.F.shape[0]) & (gj >= 0) & (gj < self.F.shape[1])
        g = np.unique(gi[ok] * self.F.shape[1] + gj[ok])
        Ff = self.F.reshape(-1)
        Ff[g] = np.minimum(Ff[g], 254) + 1
        # weiches Treffer-Bild: Treffer 1, Nachbarn 0,5 (nur wo die Zelle belegt ist)
        beleg = self.L[hi, hj] > 0
        hi, hj = hi[beleg], hj[beleg]
        self.S[hi, hj] = 1.0
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            np.maximum.at(self.S, (hi + di, hj + dj), 0.5)
        if len(fi):
            self.box = [min(self.box[0], int(fi.min())), max(self.box[1], int(fi.max())),
                        min(self.box[2], int(fj.min())), max(self.box[3], int(fj.max()))]

    # ---- Ausgabe ----
    def bild(self, max_px=500):
        """Karte als Bytes: 0 = unbekannt, 1 = frei, 2 = belegt. Ausschnitt auf den benutzten Bereich, verkleinert."""
        i0, i1, j0, j1 = self.box
        i0, j0 = max(0, i0 - 10), max(0, j0 - 10)
        i1, j1 = min(self.ny, i1 + 11), min(self.nx, j1 + 11)
        L = self.L[i0:i1, j0:j1]
        f = max(1, int(math.ceil(max(L.shape) / max_px)))
        if f > 1:
            h, w = (L.shape[0] // f) * f, (L.shape[1] // f) * f
            Lb = L[:h, :w].reshape(h // f, f, w // f, f)
            L = np.where(Lb.max(axis=(1, 3)) > 0.5, 2.0, np.where(Lb.min(axis=(1, 3)) < -0.5, -2.0, 0.0))
        b = np.zeros(L.shape, np.uint8)
        b[L < -0.5] = 1
        b[L > 0.5] = 2
        # feine Wandpunkte: mindestens 2 x gesehen und die Kartenzelle ist (noch) Wand -> Liste (Zeile, Spalte) ab Bildecke
        n = self.fein
        Fb = self.F[i0 * n:i1 * n, j0 * n:j1 * n]
        fi, fj = np.nonzero(Fb >= 2)
        wand = self.L[i0 + fi // n, j0 + fj // n] > 0.5
        fi, fj = fi[wand], fj[wand]
        if len(fi) > 30000:   # sehr grosse Karte: nicht zu viele Punkte schicken
            k = np.argsort(-Fb[fi, fj])[:30000]; fi, fj = fi[k], fj[k]
        fein = np.stack([fi, fj], 1).astype(np.uint16).tobytes()
        return {"w": int(b.shape[1]), "h": int(b.shape[0]), "res": self.res * f,
                "x0": (j0 - self.cx) * self.res, "y0": (i0 - self.cy) * self.res,
                "daten": base64.b64encode(b.tobytes()).decode(),
                "fein_res": self.res / n, "fein": base64.b64encode(fein).decode()}

    def setze_pose(self, x, y, th):
        """Standort von Hand setzen (Handy): das Auto steht hier, schaut in Richtung th (rad)."""
        self.pose = np.array([x, y, th], float)
        self.v = np.zeros(3)
        self.hdg_alt = None
        self.odo_alt = None
        self.t_scan = 0.0
        self.pfad = [(float(x), float(y))]

    def als_datei(self, pfad):
        """Nur den benutzten Ausschnitt speichern (kleine Datei, schnell); Lage des Ausschnitts in «ausschnitt»."""
        i0, i1, j0, j1 = self.box
        i0, j0 = max(0, i0 - 20), max(0, j0 - 20)
        i1, j1 = min(self.ny, i1 + 21), min(self.nx, j1 + 21)
        n = self.fein
        np.savez_compressed(pfad, L=self.L[i0:i1, j0:j1], S=self.S[i0:i1, j0:j1], F=self.F[i0 * n:i1 * n, j0 * n:j1 * n],
                            ausschnitt=np.array([i0, j0]), fein=n, box=np.array(self.box),
                            flaggen=np.array(self.flaggen, float).reshape(-1, 2), zonen=np.array(self.zonen, float).reshape(-1, 4),
                            weg=np.array(self.weg, float).reshape(-1, 2), pose=self.pose, res=self.res, nx=self.nx, ny=self.ny,
                            cx=self.cx, cy=self.cy)

    def aus_datei(self, pfad):
        """Laedt neue (Ausschnitt) und alte Karten (ganzes Raster, auch mit anderer Rastergroesse): der Inhalt wird so
        eingesetzt, dass jeder Punkt dieselben Meter-Koordinaten behaelt (Flaggen, Wege, Sperrzonen passen weiter)."""
        z = np.load(pfad)
        if abs(float(z["res"]) - self.res) > 1e-9:
            raise ValueError("Karte hat eine andere Zellgroesse")
        self.reset()
        di, dj = self.cy - int(z["cy"]), self.cx - int(z["cx"])   # Verschiebung alte -> neue Zellen
        a0, b0 = (int(v) for v in z["ausschnitt"]) if "ausschnitt" in z.files else (0, 0)

        def einsetzen(ziel, quelle, oi, oj):   # quelle mit linker oberer Ecke (oi, oj) in ziel, Raender abschneiden
            h, w = quelle.shape
            zi0, zj0 = max(0, oi), max(0, oj)
            zi1, zj1 = min(ziel.shape[0], oi + h), min(ziel.shape[1], oj + w)
            if zi1 > zi0 and zj1 > zj0:
                ziel[zi0:zi1, zj0:zj1] = quelle[zi0 - oi:zi1 - oi, zj0 - oj:zj1 - oj]
        einsetzen(self.L, z["L"], a0 + di, b0 + dj)
        einsetzen(self.S, z["S"], a0 + di, b0 + dj)
        n = self.fein
        if "F" in z.files and int(z["fein"] if "fein" in z.files else n) == n:   # aeltere Karten ohne feine Schicht: fuellt sich
            einsetzen(self.F, z["F"], (a0 + di) * n, (b0 + dj) * n)
        b = [int(v) for v in z["box"]]
        self.box = [max(0, b[0] + di), min(self.ny - 1, b[1] + di), max(0, b[2] + dj), min(self.nx - 1, b[3] + dj)]
        self.flaggen = [tuple(map(float, f)) for f in z["flaggen"]]
        self.zonen = [tuple(map(float, f)) for f in z["zonen"]] if "zonen" in z.files else []
        self.weg = [tuple(map(float, f)) for f in z["weg"]] if "weg" in z.files else []   # aeltere Karten: ohne Fahrweg
        self.scans = 1000   # Karte hat Inhalt: im Bereit-Modus nur orten, nie mit falscher Lage hineinschreiben

    def speichern(self, ordner):
        os.makedirs(ordner, exist_ok=True)
        i0, i1, j0, j1 = self.box
        L = self.L[max(0, i0 - 10):i1 + 11, max(0, j0 - 10):j1 + 11][::-1]   # Norden oben
        g = np.full(L.shape, 205, np.uint8)
        g[L < -0.5] = 254
        g[L > 0.5] = 0
        with open(os.path.join(ordner, "karte.pgm"), "wb") as f:
            f.write(b"P5\n%d %d\n255\n" % (g.shape[1], g.shape[0]))
            f.write(g.tobytes())
        try:
            from PIL import Image
            Image.fromarray(g).save(os.path.join(ordner, "karte.png"))
        except Exception:
            pass
        with open(os.path.join(ordner, "pfad.csv"), "w") as f:
            f.write("x_m;y_m\n")
            for x, y in self.pfad:
                f.write("%.3f;%.3f\n" % (x, y))
        with open(os.path.join(ordner, "karte_info.txt"), "w") as f:
            f.write("Raster %.2f m, Bild %d x %d Zellen, Start (0/0) bei Zelle x=%d, y=%d von links unten\n" % (
                self.res, g.shape[1], g.shape[0], self.cx - max(0, j0 - 10), self.cy - max(0, i0 - 10)))


# ===================================================================== Prozess mit Webserver
class Zustand:
    def __init__(self):
        self.lock = threading.Lock()
        self.status = {}
        self.karte = None
        self.pose = [0, 0, 0]
        self.pfad = []
        self.punkte = []
        self.guete = 0.0
        self.scans = 0
        self.flaggen = []
        self.nav_pfad = []
        self.zonen = []
        self.nav_idx = -1
        self.meldung = ""


def _handler(z, befehle, intern):
    seite = open(os.path.join(HIER, "anzeige.html"), "rb").read()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, typ, body):
            self.send_response(code)
            self.send_header("Content-Type", typ)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                return self._send(200, "text/html; charset=utf-8", seite)
            if self.path.startswith("/daten"):
                with z.lock:
                    d = {"status": z.status, "pose": z.pose, "pfad": z.pfad[-3000:], "punkte": z.punkte,
                         "guete": z.guete, "scans": z.scans, "flaggen": z.flaggen, "zonen": z.zonen, "nav_pfad": z.nav_pfad,
                         "nav_idx": z.nav_idx, "meldung": z.meldung}
                    if "karte=1" in self.path:
                        d["karte"] = z.karte
                return self._send(200, "application/json", json.dumps(d).encode())
            if self.path.startswith("/protokoll"):
                p = z.status.get("protokoll_datei", "")
                if p and os.path.exists(p):
                    return self._send(200, "text/plain; charset=utf-8", open(p, "rb").read())
                return self._send(404, "text/plain", b"noch kein Protokoll")
            if self.path.startswith("/fahrten"):   # Fahrtenschreiber: Liste der Aufzeichnungen
                import fahrtenschreiber
                return self._send(200, "application/json",
                                  json.dumps([{"name": n, "kb": round(g / 1024)} for n, g in fahrtenschreiber.liste()]).encode())
            if self.path.startswith("/fahrt/"):    # eine Aufzeichnung herunterladen
                import fahrtenschreiber
                from urllib.parse import unquote
                name = unquote(self.path.split("/fahrt/", 1)[1].split("?")[0])
                p = fahrtenschreiber.datei(name)
                if not p:
                    return self._send(404, "text/plain", b"Aufzeichnung nicht gefunden")
                body = open(p, "rb").read()
                self.send_response(200)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Disposition", 'attachment; filename="%s"' % name)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path.split("?")[0] in ("/gespeichert/karte.npz", "/gespeichert/karte.png"):   # gespeicherte Karte herunterladen
                name = self.path.split("?")[0].rsplit("/", 1)[1]
                f = os.path.join(KARTEN, name)
                if not os.path.exists(f):
                    return self._send(404, "text/plain; charset=utf-8", "noch keine Karte gespeichert".encode())
                body = open(f, "rb").read()
                self.send_response(200)
                self.send_header("Content-Type", "image/png" if name.endswith(".png") else "application/octet-stream")
                self.send_header("Content-Disposition", 'attachment; filename="%s_%s"' % (time.strftime("%Y-%m-%d_%H%M", time.localtime(os.path.getmtime(f))), name))
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path.startswith("/karte.pgm"):
                p = z.status.get("fahrt_ordner", "")
                f = os.path.join(p, "karte.pgm")
                if p and os.path.exists(f):
                    return self._send(200, "image/x-portable-graymap", open(f, "rb").read())
                return self._send(404, "text/plain", b"noch keine Karte gespeichert")
            self._send(404, "text/plain", b"?")

        def do_POST(self):
            from urllib.parse import urlparse, parse_qs
            u = urlparse(self.path)
            q = {k: v[0] for k, v in parse_qs(u.query).items()}
            try:
                if u.path.startswith("/system/"):
                    return self._system(u.path.split("/system/", 1)[1], q)
                if u.path.startswith("/befehl/"):
                    c = u.path.split("/befehl/", 1)[1].strip().lower()
                    if c in ("go", "stop", "mot", "s", "hand", "flaggen", "orten", "rundum", "erkunden", "verbessern"):
                        befehle.put(c)                        # an das Hauptprogramm (Motoren)
                        return self._send(200, "text/plain", b"ok")
                    if c in ("karte_neu", "karte_speichern", "karte_laden", "flagge_weg", "flaggen_weg", "zone_weg", "zonen_weg", "wege_weg"):
                        intern.put((c,))                      # an die Karte
                        return self._send(200, "text/plain", b"ok")
                if u.path == "/navtempo":                     # Tempo Flaggen-Abfahren (m/s)
                    befehle.put(("navtempo", float(q.get("v", 0.35))))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/kalib":                        # Boden kalibrieren starten (Name des Bodens)
                    befehle.put(("kalib", q.get("boden", "Boden")[:30]))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/kalib_wahl":                   # gespeicherten Boden verwenden ("" = Standardwerte)
                    befehle.put(("kalib_wahl", q.get("boden", "")[:30]))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/drehart":                      # Fluessig drehen (Test) ein (1) / aus (0)
                    befehle.put(("drehart", q.get("an", "0") == "1"))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/lernen":                       # Nachlernen waehrend der Fahrt ein (1) / aus (0)
                    befehle.put(("lernen", q.get("an", "1") == "1"))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/lernen_speichern":             # nachgelernte Werte in den aktiven Boden schreiben
                    befehle.put(("lernen_speichern",))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/trim":                         # Geradeauslauf -0.4..0.4
                    befehle.put(("trim", float(q.get("t", 0))))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/fahr":                         # Joystick: v vorwaerts, w links (-1..1)
                    befehle.put(("fahr", float(q.get("v", 0)), float(q.get("w", 0))))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/flagge":
                    intern.put(("flagge", float(q["x"]), float(q["y"])))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/zone":                         # Sperrzone (Rechteck aus zwei Ecken)
                    intern.put(("zone", float(q["x0"]), float(q["y0"]), float(q["x1"]), float(q["y1"])))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/ziel":                         # einmal zu diesem Punkt fahren (Flaggen bleiben)
                    intern.put(("ziel", float(q["x"]), float(q["y"])))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/flagge_setzen":                # Flagge mit dem Finger verschoben
                    intern.put(("flagge_setzen", int(q["i"]), float(q["x"]), float(q["y"])))
                    return self._send(200, "text/plain", b"ok")
                if u.path == "/standort":
                    intern.put(("standort", float(q["x"]), float(q["y"]), float(q["th"])))
                    return self._send(200, "text/plain", b"ok")
            except (KeyError, ValueError):
                pass
            self._send(400, "text/plain", b"?")

        def _system(self, was, q):
            """Update von GitHub, Neustart, WLAN hinzufuegen. Nur im Stand (nicht waehrend einer Fahrt)."""
            with z.lock:
                modus = str(z.status.get("modus", ""))
            if modus in ("Countdown", "Fahrt", "Flaggen abfahren", "Karte scannen (von Hand)", "Motortest", "Boden kalibrieren",
                         "Standort pruefen (dreht 4x)"):
                return self._send(409, "text/plain; charset=utf-8", ("Zuerst STOP (Modus: %s)" % modus).encode())
            txt = _system_befehl(was, q)
            return self._send(200, "text/plain; charset=utf-8", txt.encode())

    return H


def _lauf(cmd, timeout=90):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).strip()
    except Exception as e:
        return 1, str(e)


def _neustart_spaeter(sek=3):
    def f():
        time.sleep(sek)
        rc, out = _lauf(["sudo", "-n", "/sbin/reboot"], 20)
        if rc:   # sudo will ein Passwort: wenigstens das Programm neu starten (systemd startet es wieder)
            print("Neustart nicht erlaubt (%s), starte nur das Programm neu." % out, flush=True)
            import signal
            os.kill(os.getppid(), signal.SIGKILL)   # Motoren stehen (nur im Stand erlaubt); systemd startet neu
    threading.Thread(target=f, daemon=True).start()


def _system_befehl(was, q):
    if was == "update":
        if not os.path.isdir(os.path.join(HIER, ".git")):
            return ("Kein Git-Ordner (per USB-Stick kopiert). Einmal am Pi:\n"
                    "mv ~/Auto2026_Pi ~/Auto2026_Pi_alt && git clone https://github.com/Reckemonti/AUTOO ~/Auto2026_Pi")
        alt = _lauf(["git", "-C", HIER, "rev-parse", "--short", "HEAD"])[1]
        rc, out = _lauf(["git", "-C", HIER, "pull", "--ff-only", "--autostash"])
        neu = _lauf(["git", "-C", HIER, "rev-parse", "--short", "HEAD"])[1]
        if rc:
            return "Update FEHLGESCHLAGEN (Internet? Hotspot?):\n" + out
        if alt == neu:
            return "Schon die neuste Version (%s). Kein Neustart noetig." % neu
        _neustart_spaeter()
        return "Update %s -> %s geholt. Pi startet in 3 s neu, App in ca. 1 Minute neu laden.\n\n%s" % (alt, neu, out)
    if was == "neustart":
        _neustart_spaeter()
        return "Pi startet in 3 s neu. App in ca. 1 Minute neu laden."
    if was == "wlan":
        ssid, pw = q.get("ssid", "").strip(), q.get("pw", "")
        if not ssid or len(pw) < 8:
            return "WLAN-Name fehlt oder Passwort kuerzer als 8 Zeichen."
        name = "auto2026-" + "".join(ch if ch.isalnum() else "-" for ch in ssid)[:30]
        _lauf(["sudo", "-n", "nmcli", "connection", "delete", name], 20)
        rc, out = _lauf(["sudo", "-n", "nmcli", "connection", "add", "type", "wifi", "ifname", "wlan0", "con-name", name,
                         "ssid", ssid, "wifi-sec.key-mgmt", "wpa-psk", "wifi-sec.psk", pw,
                         "connection.autoconnect", "yes", "connection.autoconnect-priority", "40"], 30)
        if rc:
            return "WLAN nicht gespeichert: " + out
        return "WLAN «%s» gespeichert. Der Pi verbindet sich damit, wenn der aktuelle Hotspot weg ist." % ssid
    if was == "wlan_liste":
        rc, out = _lauf(["nmcli", "-t", "-f", "NAME,TYPE,AUTOCONNECT-PRIORITY", "connection", "show"], 20)
        aktiv = _lauf(["nmcli", "-t", "-f", "NAME", "connection", "show", "--active"], 20)[1]
        zeilen = [z.split(":") for z in out.splitlines() if ":802-11-wireless:" in z]
        return "\n".join("%s%s (Prioritaet %s)" % ("● " if x[0] in aktiv.splitlines() else "  ", x[0], x[2]) for x in zeilen) \
            or "keine WLANs gespeichert"
    if was == "fahrten_hoch":   # Fahrtenschreiber: alle Aufzeichnungen in den Branch «fahrten» auf GitHub
        import fahrtenschreiber
        return fahrtenschreiber.hochladen()
    if was == "fahrten_loeschen":   # alle Aufzeichnungen auf dem Pi loeschen (GitHub beim naechsten Hochladen)
        import fahrtenschreiber
        return fahrtenschreiber.loeschen()
    if was == "schluessel":     # GitHub-Schluessel des Pi erzeugen/anzeigen (nur der oeffentliche Teil)
        import fahrtenschreiber
        return fahrtenschreiber.schluessel()
    if was == "version":
        return _lauf(["git", "-C", HIER, "log", "-1", "--format=%h %cd %s", "--date=format:%d.%m. %H:%M"])[1]
    return "?"


KARTEN = os.path.join(HIER, "karten")
KARTE_DATEI = os.path.join(KARTEN, "karte.npz")


def _plan_starten(slam, start, ziel, idx, temp, live, live3):
    """Weg im Hintergrund planen (eigener Faden). Ergebnis in faden.ergebnis (Liste oder None)."""
    def arbeit():
        from navi import planen
        try:
            extra = np.vstack([temp, live]) if len(temp) + len(live) else None
            p = planen(slam, start, ziel, extra=extra)
            if p is None and len(live) and len(temp):   # mit allem kein Weg: nur was ihn blockiert hat + was er jetzt sieht
                p = planen(slam, start, ziel, extra=np.vstack([temp, live3]))
            if p is None and extra is not None:   # immer noch kein Weg: nur die Karte (evtl. stand nur kurz ein Mensch da)
                p = planen(slam, start, ziel, extra=None)
        except Exception as e:
            print("Planen:", e, flush=True)
            p = None
        faden.ergebnis = p
    faden = threading.Thread(target=arbeit, daemon=True)
    faden.ergebnis, faden.fuer_idx = None, idx
    faden.start()
    return faden


def prozess(eingang, befehle, lidar_x, port_web=8080, zur_steuerung=None, flagge_radius=0.3):
    """Eigener Prozess: Scans aus `eingang` in die Karte, Webserver auf port_web, Befehle nach `befehle`,
    beim Flaggen-Abfahren Lage + Weg nach `zur_steuerung`."""
    slam = Slam(lidar_x=lidar_x)
    z = Zustand()
    intern = queue.Queue()
    if os.path.exists(KARTE_DATEI):   # letzte gespeicherte Karte laden (Auto steht am Startpunkt der Karte)
        try:
            slam.aus_datei(KARTE_DATEI)
            z.meldung = "Gespeicherte Karte geladen. Auto am Startpunkt der Karte hinstellen oder Standort setzen."
        except Exception as e:
            z.meldung = "Gespeicherte Karte nicht lesbar: %s" % e
    try:
        srv = ThreadingHTTPServer(("0.0.0.0", port_web), _handler(z, befehle, intern))
        threading.Thread(target=srv.serve_forever, daemon=True).start()
    except OSError as e:
        print("Webserver startet nicht:", e, flush=True)
    nav = {"aktiv": False, "idx": 0, "pfad": [], "t_plan": 0.0, "plan_idx": -1}

    def melde(txt):
        z.meldung = txt
        print(txt, flush=True)

    def intern_befehl(m):
        c = m[0]
        if c == "karte_neu":
            slam.reset(); melde("Neue Karte: das Auto steht am Startpunkt (0/0).")
        elif c == "karte_speichern":
            os.makedirs(KARTEN, exist_ok=True)
            slam.als_datei(KARTE_DATEI)
            kopie = os.path.join(KARTEN, time.strftime("karte_%Y-%m-%d_%H%M%S.npz"))
            slam.als_datei(kopie)
            slam.speichern(KARTEN)   # Bild karte.png / karte.pgm zum Ansehen
            melde("Karte gespeichert (%d Flaggen)." % len(slam.flaggen))
        elif c == "karte_laden":
            if os.path.exists(KARTE_DATEI):
                slam.aus_datei(KARTE_DATEI); melde("Karte geladen. Standort setzen, wenn das Auto nicht am Startpunkt steht.")
            else:
                melde("Noch keine Karte gespeichert.")
        elif c == "flagge":
            slam.flaggen.append((m[1], m[2])); melde("Flagge %d gesetzt." % len(slam.flaggen))
        elif c == "ziel":
            nav["ziele"] = [(m[1], m[2])]; nav["plan_idx"] = -1
            melde("Fahre zum Punkt %.1f / %.1f m." % (m[1], m[2]))
        elif c == "flagge_setzen":
            if 0 <= m[1] < len(slam.flaggen):
                slam.flaggen[m[1]] = (m[2], m[3]); nav["plan_idx"] = -1   # neu planen
                melde("Flagge %d verschoben." % (m[1] + 1))
        elif c == "flagge_weg":
            if slam.flaggen:
                slam.flaggen.pop()
            melde("Letzte Flagge entfernt.")
        elif c == "flaggen_weg":
            slam.flaggen = []; melde("Alle Flaggen entfernt.")
        elif c == "zone":
            x0, x1 = sorted((m[1], m[3])); y0, y1 = sorted((m[2], m[4]))
            if x1 - x0 >= 0.05 and y1 - y0 >= 0.05:
                slam.zonen.append((x0, y0, x1, y1)); nav["plan_idx"] = -1
                melde("Sperrzone %d gesetzt (%.1f x %.1f m). Wird beim Planen wie eine Wand behandelt." % (len(slam.zonen), x1 - x0, y1 - y0))
        elif c == "zone_weg":
            if slam.zonen:
                slam.zonen.pop(); nav["plan_idx"] = -1
            melde("Letzte Sperrzone entfernt.")
        elif c == "zonen_weg":
            slam.zonen = []; nav["plan_idx"] = -1; melde("Alle Sperrzonen entfernt.")
        elif c == "wege_weg":   # blaue Linien (befahrene Wege) loeschen, z. B. um danach die beste Route neu vorzufahren
            slam.weg = []; slam.pfad = [(float(slam.pose[0]), float(slam.pose[1]))]; nav["plan_idx"] = -1
            melde("Blaue Linien gelöscht. Jetzt die gewünschte Route von Hand fahren und «Karte speichern».")
        elif c == "standort":
            slam.setze_pose(m[1], m[2], m[3]); melde("Standort gesetzt.")
        with z.lock:
            z.flaggen = [list(f) for f in slam.flaggen]
            z.zonen = [[round(v, 2) for v in f] for f in slam.zonen]
            z.pose = [float(slam.pose[0]), float(slam.pose[1]), float(math.degrees(slam.pose[2]))]
            z.karte = slam.bild()

    def live_hindernisse():
        """Flaggen abfahren: was der LiDAR jetzt in der Naehe sieht (auch Neues, das nicht in der Karte ist), 60 s lang
        beim Planen meiden. Liegt etwas Neues auf dem Weg vor dem Auto: sofort neu planen."""
        pts = slam.letzte_punkte
        if pts is None or not len(pts):
            return
        jetzt = time.monotonic()
        d = np.hypot(pts[:, 0] - slam.pose[0], pts[:, 1] - slam.pose[1])
        nah = pts[(d > 0.15) & (d < 1.5)]
        alt = nav.get("live")
        if alt is not None and len(alt):
            alt = alt[jetzt - alt[:, 2] < 60.0]
        else:
            alt = np.zeros((0, 3))
        if len(nah):
            neu = np.column_stack([nah, np.full(len(nah), jetzt)])
            alles = np.vstack([alt, neu])
            # auf 5-cm-Raster ausduennen (neuster Punkt pro Zelle bleibt)
            _, idx = np.unique(np.round(alles[::-1, :2] / 0.05).astype(np.int32), axis=0, return_index=True)
            nav["live"] = alles[::-1][idx]
            pf = nav.get("pfad")
            if pf and len(pf) > 1:
                P = np.asarray(pf[:12])   # Weg der naechsten ~1-2 m
                dd = np.hypot(nah[::3, None, 0] - P[None, :, 0], nah[::3, None, 1] - P[None, :, 1])
                if dd.size and dd.min() < 0.13 and jetzt - nav.get("t_plan", 0.0) > 0.5:
                    nav["plan_idx"] = -1   # etwas Neues auf dem Weg: neu planen
        else:
            nav["live"] = alt

    def erkunden():
        """Selbst erkunden: Ziel = naechste Grenze bekannt/unbekannt. False = fertig (alles erkundet)."""
        from navi import erkunden_ziel
        x, y = float(slam.pose[0]), float(slam.pose[1])
        jetzt = time.monotonic()
        ziel = nav.get("erk_ziel")
        if ziel and nav["plan_idx"] == 0 and not nav["pfad"]:   # kein Weg dorthin: dieses Ziel meiden
            nav.setdefault("erk_meiden", []).append(ziel)
            ziel = None
        if ziel and math.hypot(ziel[0] - x, ziel[1] - y) < 0.5:   # dort gewesen: nicht nochmals hin (sonst hin und her)
            nav.setdefault("erk_meiden", []).append(ziel)
            ziel = None
        if ziel is None or jetzt - nav.get("erk_t", 0.0) > 4.0:
            neu = erkunden_ziel(slam, (x, y), nav.get("erk_meiden", []))
            nav["erk_t"] = jetzt
            if neu is None:
                if slam.scans < 5 or jetzt - nav.get("erk_start", jetzt) < 4.0:
                    return True   # Karte ist noch fast leer: erst ein paar Umdrehungen sammeln
                return False
            if ziel is None or math.hypot(neu[0] - ziel[0], neu[1] - ziel[1]) > 0.2:
                nav["plan_idx"] = -1
            ziel = neu
        nav["erk_ziel"] = ziel
        nav["ziele"], nav["idx"] = [ziel], 0
        if jetzt - nav.get("erk_start", jetzt) > 900.0:   # nach 15 min aufhoeren
            return False
        return True

    def navigation():
        if not nav["aktiv"]:
            return
        if nav.get("erkunden"):
            if not erkunden():
                intern_befehl(("karte_speichern",))
                melde("Erkunden fertig: alles erreichbare ist erkundet, Karte gespeichert.")
                nav.update(aktiv=False, pfad=[])
                if zur_steuerung is not None:
                    try:
                        zur_steuerung.put_nowait(("nav", (float(slam.pose[0]), float(slam.pose[1]), float(slam.pose[2])),
                                                  [], 1, 1, time.monotonic(), {"fertig": True}))
                    except queue.Full:
                        pass
                return
        fl = nav.get("ziele") or slam.flaggen
        x, y = float(slam.pose[0]), float(slam.pose[1])
        while not nav.get("erkunden") and nav["idx"] < len(fl) and math.hypot(fl[nav["idx"]][0] - x, fl[nav["idx"]][1] - y) < flagge_radius:
            melde("Punkt erreicht." if nav.get("ziele") else "Flagge %d erreicht." % (nav["idx"] + 1))
            nav["idx"] += 1
        jetzt = time.monotonic()
        # Neu planen: neue Flagge, kein Weg, etwas Neues im Weg (plan_idx = -1) oder das Auto ist > 0,25 m neben dem Weg.
        # Nicht mehr einfach alle 3 s (Fahrten 03.12.: jeder neue Weg beginnt etwas anders -> Zickzack vor dem Ziel)
        ab = 0.0
        if nav["pfad"] and jetzt - nav["t_plan"] > 3.0:
            P_ = np.asarray(nav["pfad"]); ab = float(np.hypot(P_[:, 0] - x, P_[:, 1] - y).min())
        # Planen laeuft im Hintergrund (Fahrten 03.12. abends: ein 43-m-Weg brauchte auf dem Pi 2-4 s; so lange bekam die
        # Ortung keine Umdrehung, das Auto drehte weiter -> Lage verloren). Die Ortung laeuft jetzt immer weiter.
        job = nav.get("job")
        if job is not None and not job.is_alive():
            nav["job"] = None
            p, fuer_idx = job.ergebnis, job.fuer_idx
            nav["t_plan"], nav["t_versuch"] = time.monotonic(), time.monotonic()
            if fuer_idx == nav["idx"] and nav["aktiv"]:
                nav["plan_idx"] = fuer_idx
                if p is None and nav.get("erkunden"):
                    nav["pfad"] = []
                elif p is None:
                    melde("Kein Weg zu Flagge %d gefunden (Karte dort unbekannt oder zu eng)." % (nav["idx"] + 1))
                    nav["pfad"] = []
                else:
                    nav["pfad"] = p
        neu_noetig = nav["idx"] < len(fl) and (nav["plan_idx"] != nav["idx"] or ab > 0.25 or not nav["pfad"])
        # ohne Weg (kein Weg gefunden) hoechstens alle 3 s neu versuchen, sonst plant er pausenlos
        if neu_noetig and nav.get("job") is None and (nav["plan_idx"] != nav["idx"] or jetzt - nav.get("t_versuch", 0.0) > 3.0):
            temp = nav["temp"][1] if nav.get("temp") and jetzt - nav["temp"][0] < 60.0 else np.zeros((0, 2))
            live = nav.get("live")
            live3 = live[jetzt - live[:, 2] < 3.0][:, :2] if live is not None and len(live) else np.zeros((0, 2))
            live = live[:, :2].copy() if live is not None and len(live) else np.zeros((0, 2))
            nav["t_versuch"] = jetzt
            nav["job"] = _plan_starten(slam, (x, y), tuple(fl[nav["idx"]]), nav["idx"], temp, live, live3)
        if zur_steuerung is not None:
            try:
                # Harte Sicherung Sperrzonen (Treppen!): darf er vorwaerts / rueckwaerts? (Auto vorne 0,12, hinten 0,125 m)
                th = float(slam.pose[2])
                def drin(d, rand):
                    px, py = x + d * math.cos(th), y + d * math.sin(th)
                    return any(zx0 - rand <= px <= zx1 + rand and zy0 - rand <= py <= zy1 + rand for zx0, zy0, zx1, zy1 in slam.zonen)
                sperr = {"vorne": any(drin(d, 0.03) for d in (0.15, 0.22)),
                         "hinten": any(drin(-d, 0.05) for d in (0.15, 0.25, 0.35, 0.45))}
                sperr["plant"] = nav.get("job") is not None
                zur_steuerung.put_nowait(("nav", (x, y, th), nav["pfad"], nav["idx"], len(fl), time.monotonic(), sperr))
            except queue.Full:
                pass
        with z.lock:
            z.nav_pfad = [[round(a, 2), round(b, 2)] for a, b in nav["pfad"]]
            z.nav_idx = nav["idx"]

    with z.lock:
        z.flaggen = [list(f) for f in slam.flaggen]
        z.zonen = [[round(v, 2) for v in f] for f in slam.zonen]
        z.karte = slam.bild()
    t_bild = 0.0
    eltern = os.getppid()
    while True:
        if os.getppid() != eltern:   # Hauptprogramm ist weg (abgestuerzt): mitgehen
            break
        while not intern.empty():
            try:
                intern_befehl(intern.get_nowait())
            except Exception as e:
                melde("Fehler: %s" % e)
        try:
            m = eingang.get(timeout=0.2)
        except queue.Empty:
            continue
        art = m[0]
        if art == "ende":
            break
        if art == "reset":
            slam.reset()
        elif art == "nav":
            nav.update(aktiv=m[1], idx=0, pfad=[], plan_idx=-1, live=None, job=None, t_versuch=0.0,
                       erkunden=len(m) > 2 and m[2] == "erkunden", erk_ziel=None, erk_meiden=[],
                       erk_start=time.monotonic(), erk_t=0.0)
            if nav["erkunden"]:
                nav["ziele"] = None
                melde("Erkunden: faehrt selbst zu allen unbekannten Stellen (Sperrzonen werden gemieden).")
            if len(m) > 2 and m[2] == "verbessern":
                fl = nav.get("ziele") or []
                melde("Karte verbessern: faehrt zu %s, scannt unterwegs alle paar Meter rundum." % (
                    "%.1f / %.1f m" % tuple(fl[0]) if fl else "?"))
            if not m[1]:
                nav["ziele"] = None
                nav["temp"] = None
            with z.lock:
                z.nav_pfad, z.nav_idx = [], (0 if m[1] else -1)
        elif art == "blockiert":   # Steuerung kommt nicht weiter: was der LiDAR jetzt nahe sieht, als Hindernis einplanen
            pts = slam.letzte_punkte
            if pts is not None and len(pts):
                d = np.hypot(pts[:, 0] - slam.pose[0], pts[:, 1] - slam.pose[1])
                nah = pts[d < (2.5 if len(m) > 1 and m[1] == "weit" else 1.2)]   # «weit»: schon oft hier, mehr meiden
                alt = nav["temp"][1] if nav.get("temp") and time.monotonic() - nav["temp"][0] < 60.0 else np.zeros((0, 2))
                nav["temp"] = (time.monotonic(), np.vstack([alt, nah]) if len(nah) else alt)
            nav["plan_idx"] = -1
            melde("Hindernis: fahre zurueck und plane einen Weg darum herum.")
        elif art == "orten_fertig":
            g = slam.guete
            if "gescannt" in m[1]:
                melde("Umgebung gescannt (%d Scans)." % slam.scans)
            elif "geprueft" in m[1]:
                melde("Standort geprueft: Passung %d %%. %s" % (g * 100, "Gut, Flaggen koennen abgefahren werden." if g >= 0.5
                      else "Schlecht: Standort stimmt wohl nicht, nochmals setzen (Stelle und Richtung)."))
            else:
                melde("Standort pruefen beendet: %s (Passung %d %%)" % (m[1], g * 100))
        elif art == "status":
            with z.lock:
                z.status = m[1]
        elif art == "karte_speichern":   # vom Hauptprogramm (Karte verbessern fertig)
            intern_befehl(("karte_speichern",))
        elif art == "speichern":
            try:
                slam.speichern(m[1])
            except Exception as e:
                print("Karte speichern:", e, flush=True)
        elif art == "scan":
            # nur den neusten Scan nehmen, wenn sich welche stauen (Karte darf hinterherhinken, nie den Regler bremsen)
            try:
                while True:
                    m2 = eingang.get_nowait()
                    if m2[0] != "scan":
                        eingang.put(m2)
                        break
                    m = m2
            except queue.Empty:
                pass
            _, a, d, hdg, odo, modus = m
            # eintragen: Wettbewerb und Karte scannen immer; Flaggen nie (nur orten); bereit nur, solange die Karte leer ist
            # kalib (Boden kalibrieren) wie Karte scannen, aber ohne Weg aus der PWM (odo None): sonst misst man das Modell mit
            eintragen = modus in ("wettbewerb", "hand", "kalib", "erkunden") or (modus == "bereit" and slam.scans < 3)
            if modus == "verbessern":   # Karte verbessern: eintragen, aber nur bei sicherer Ortung
                eintragen = "wenn_gut"
            slam.scan(a, d, hdg, odo, eintragen)
            if modus in ("flaggen", "erkunden", "verbessern") and nav["aktiv"]:
                live_hindernisse()
            if modus in ("flaggen", "erkunden", "verbessern"):   # sonst (z. B. von Hand nach dem Flaggen-Abfahren) nicht planen
                navigation()
            if modus in ("orten", "hand", "kalib") and zur_steuerung is not None:
                try:
                    zur_steuerung.put_nowait(("pose", float(slam.pose[2]), time.monotonic(), float(slam.pose[0]), float(slam.pose[1])))
                except queue.Full:
                    pass
            jetzt = time.monotonic()
            with z.lock:
                z.pose = [float(slam.pose[0]), float(slam.pose[1]), float(math.degrees(slam.pose[2]))]
                z.pfad = [[round(x, 2), round(y, 2)] for x, y in slam.pfad[::2]]
                z.punkte = np.round(slam.letzte_punkte[::2], 2).tolist()
                z.guete = round(slam.guete, 3)
                z.scans = slam.scans
            if jetzt - t_bild > 1.0:
                t_bild = jetzt
                k = slam.bild()
                with z.lock:
                    z.karte = k
