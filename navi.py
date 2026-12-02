"""Flaggen abfahren: Wegplanung auf der Karte (A*) und Wegverfolgung.

planen(): laeuft im Karten-Prozess. Raster 10 cm aus der Karte, Waende um den Auto-Radius verbreitert, unbekannte Flaechen
          teuer (lieber im Bekannten fahren, aber um schlecht gescannte Ecken herum geht es trotzdem), Naehe zu Waenden kostet extra (Weg bleibt in der Mitte).
folgen(): laeuft im Hauptprogramm, 50 mal pro Sekunde. Zielpunkt 0,45 m voraus auf dem Weg: ist er mehr als 40 Grad
          neben der Fahrtrichtung, dreht das Auto auf der Stelle, sonst faehrt es mit Lenken.
"""
import heapq
import math

import numpy as np

ZELLE = 0.10          # m, Planungsraster
# Auto ab Bezugspunkt: vorne 0,12 m, hinten 0,125 m, seitlich 0,066 m (LiDAR 0,065 m vor dem Bezugspunkt, Masse Nico
# 02.12.2026) -> weiteste Ecke 0,141 m. Schutzzone = Ecke + 1 cm (dreht das Auto, ueberstreicht es diesen Kreis).
AUTO_RADIUS = 0.151   # m, Waende werden so weit verbreitert
NAH = 0.45            # m, naeher an einer Wand kostet extra
UNBEKANNT_KOSTEN = 6.0   # unbekannte Zelle kostet so viel mehr wie freie (Weg bleibt lieber im Bekannten)


def _verbreitern(belegt, r_zellen):
    """r_zellen darf krumm sein (z. B. 1,51): genommen werden alle Zellen mit Mittelpunkt-Abstand <= r_zellen."""
    out = belegt.copy()
    h, w = belegt.shape
    n = int(math.ceil(r_zellen))
    for di in range(-n, n + 1):
        for dj in range(-n, n + 1):
            if di * di + dj * dj > r_zellen * r_zellen or (di == 0 and dj == 0):
                continue
            src = belegt[max(0, -di):h - max(0, di), max(0, -dj):w - max(0, dj)]
            out[max(0, di):h - max(0, -di), max(0, dj):w - max(0, -dj)] |= src
    return out


def raster(slam):
    """Planungsraster aus der Karte: (sperre, kosten, x0, y0). Index [i, j] = Zeile (y), Spalte (x)."""
    i0, i1, j0, j1 = slam.box
    i0, j0 = max(0, i0 - 4), max(0, j0 - 4)
    i1, j1 = min(slam.ny, i1 + 5), min(slam.nx, j1 + 5)
    f = int(round(ZELLE / slam.res))
    L = slam.L[i0:i1, j0:j1]
    h, w = (L.shape[0] // f) * f, (L.shape[1] // f) * f
    Lb = L[:h, :w].reshape(h // f, f, w // f, f)
    belegt = Lb.max(axis=(1, 3)) > 0.5
    frei = Lb.mean(axis=(1, 3)) < -0.2
    # Unbekannt (grau) ist nicht gesperrt, nur teuer: um Ecken sieht der LiDAR beim Scannen oft nur streifend hin,
    # dort ist die Karte nicht sicher "frei". Waende bleiben gesperrt, vor Unerwartetem haelt das Auto (STOP_ABSTAND).
    sperre = _verbreitern(belegt, AUTO_RADIUS / ZELLE)
    nah = _verbreitern(belegt, int(math.ceil(NAH / ZELLE)))
    kosten = np.where(nah, 3.0, 1.0) + np.where(frei, 0.0, UNBEKANNT_KOSTEN)
    x0 = (j0 - slam.cx) * slam.res
    y0 = (i0 - slam.cy) * slam.res
    return sperre, kosten, x0, y0


def _naechste_freie(sperre, i, j, r):
    h, w = sperre.shape
    best = None
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            a, b = i + di, j + dj
            if 0 <= a < h and 0 <= b < w and not sperre[a, b]:
                d = di * di + dj * dj
                if best is None or d < best[0]:
                    best = (d, a, b)
    return (best[1], best[2]) if best else None


def planen(slam, start_xy, ziel_xy, max_knoten=250000):
    """Weg von start nach ziel als Liste [(x, y), ...] in m, oder None (kein Weg)."""
    sperre, kosten, x0, y0 = raster(slam)
    h, w = sperre.shape
    zelle = lambda x, y: (int((y - y0) / ZELLE), int((x - x0) / ZELLE))
    si, sj = zelle(*start_xy)
    gi, gj = zelle(*ziel_xy)
    if not (0 <= si < h and 0 <= sj < w and 0 <= gi < h and 0 <= gj < w):
        return None
    sperre = sperre.copy()
    # Start: das Auto steht oft nahe an einer Wand -> kleinen Bereich um den Start freigeben
    r = int(math.ceil(AUTO_RADIUS / ZELLE))
    sperre[max(0, si - r):si + r + 1, max(0, sj - r):sj + r + 1] &= False
    if sperre[gi, gj]:
        q = _naechste_freie(sperre, gi, gj, 5)
        if q is None:
            return None
        gi, gj = q
    nb = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    g = {(si, sj): 0.0}
    vor = {}
    offen = [(0.0, si, sj)]
    zu = set()
    n = 0
    while offen:
        _, i, j = heapq.heappop(offen)
        if (i, j) in zu:
            continue
        if (i, j) == (gi, gj):
            break
        zu.add((i, j))
        n += 1
        if n > max_knoten:
            return None
        gij = g[(i, j)]
        for di, dj, c in nb:
            a, b = i + di, j + dj
            if a < 0 or a >= h or b < 0 or b >= w or sperre[a, b] or (a, b) in zu:
                continue
            if di and dj and (sperre[i, b] or sperre[a, j]):   # nicht durch Ecken schneiden
                continue
            ng = gij + c * kosten[a, b]
            if ng < g.get((a, b), 1e18):
                g[(a, b)] = ng
                vor[(a, b)] = (i, j)
                heapq.heappush(offen, (ng + math.hypot(a - gi, b - gj), a, b))
    else:
        return None
    if (gi, gj) not in g:
        return None
    zellen = [(gi, gj)]
    while zellen[-1] != (si, sj):
        zellen.append(vor[zellen[-1]])
    zellen.reverse()
    pfad = [(x0 + (b + 0.5) * ZELLE, y0 + (a + 0.5) * ZELLE) for a, b in zellen]
    return pfad[::3] + ([pfad[-1]] if (len(pfad) - 1) % 3 else [])


def folgen(pose, pfad, einst, vorne_frei):
    """Ein Regelschritt der Wegverfolgung. pose = (x, y, theta rad), pfad = [(x, y), ...].
    einst: dict mit u0, kV, tempo, dreh_pwm, stop. vorne_frei: kleinster Abstand vorne (m, 0 = nichts).
    Rueckgabe: (pwmL, pwmR, info)."""
    if not pfad or len(pfad) < 1:
        return 0.0, 0.0, "kein Weg"
    x, y, th = pose
    P = np.asarray(pfad)
    d = np.hypot(P[:, 0] - x, P[:, 1] - y)
    k = int(np.argmin(d))
    # Zielpunkt: erster Punkt nach dem naechsten, der mindestens 0,45 m entfernt ist (sonst das Ende)
    ziel = P[-1]
    for m in range(k, len(P)):
        if d[m] >= 0.45:
            ziel = P[m]
            break
    rest = float(np.hypot(P[-1, 0] - x, P[-1, 1] - y))
    fehler = math.atan2(ziel[1] - y, ziel[0] - x) - th
    fehler = (fehler + math.pi) % (2 * math.pi) - math.pi
    if abs(fehler) > math.radians(40):   # auf der Stelle drehen
        p = einst["dreh_pwm"] * (1 if fehler > 0 else -1)
        return -p, p, "dreht zum Weg (%.0f Grad)" % math.degrees(fehler)
    if 0 < vorne_frei < einst["stop"]:
        return 0.0, 0.0, "Hindernis vorne (%.2f m), wartet" % vorne_frei
    tempo = einst["tempo"] * min(1.0, 0.4 + rest / 1.0)   # vor der Flagge langsamer
    if 0 < vorne_frei < einst["stop"] + 0.5:                # vor Hindernissen langsamer
        tempo *= max(0.3, (vorne_frei - einst["stop"]) / 0.5)
    basis = einst["u0"] + tempo / einst["kV"]
    lenk = max(-0.30, min(0.30, 0.9 * fehler))
    return basis - lenk, basis + lenk, "faehrt zur Flagge (noch %.1f m)" % rest
