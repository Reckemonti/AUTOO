"""Flaggen abfahren: Wegplanung auf der Karte (A*) und Wegverfolgung.

planen(): laeuft im Karten-Prozess. Raster 10 cm aus der Karte, Waende um den Auto-Radius verbreitert, unbekannte Flaechen
          gesperrt (nur durch bekanntes Gebiet fahren, Nico 03.12.), schon befahrene Wege sind frei und billig (der Weg
          folgt gern der blauen Linie), Naehe zu Waenden kostet extra (Weg bleibt in der Mitte).
folgen(): laeuft im Hauptprogramm, 50 mal pro Sekunde. Zielpunkt 0,45 m voraus auf dem Weg: ist er mehr als 40 Grad
          neben der Fahrtrichtung, dreht das Auto auf der Stelle, sonst faehrt es mit Lenken.
"""
import heapq
import math
import time

import numpy as np

ZELLE = 0.10          # m, Planungsraster
SPUR = 0.30           # m, wirksame Spur: Panzerlenkung rutscht in Kurven, braucht mehr Unterschied als die echten 13 cm
_dreht = False        # Wegverfolgung dreht gerade auf der Stelle (Hysterese)
dreh_rest = None      # Rest-Drehwinkel (rad) beim Drehen auf der Stelle, fuer die Steuerung
_k_alt = 0.0          # geglaettete Lenkung (Kruemmung) vom letzten Schritt
# Auto ab Bezugspunkt: vorne 0,12 m, hinten 0,125 m, seitlich 0,066 m (LiDAR 0,065 m vor dem Bezugspunkt, Masse Nico
# 02.12.2026) -> weiteste Ecke 0,141 m. Schutzzone = Ecke + 1 cm (dreht das Auto, ueberstreicht es diesen Kreis).
AUTO_RADIUS = 0.151   # m, Waende werden so weit verbreitert
NAH = 0.45            # m, naeher an einer Wand kostet extra
WAND_ABSTAND = 0.07  # m: so viel Luft zwischen Auto und Wand plant der Weg mindestens (Nico 03.12.: 5-10 cm).
                     # Geht es nur enger (schmale Tuere), plant er ohne diese Reserve (nie aufgeben).
KURVE_INNEN = 0.30   # m, Automitte bis Wand beim Kurve-innen-Nehmen (Auto-Ecke 0,14 -> ~15 cm Luft)
GLATT_RESERVE = 0.06  # m: eine Abkuerzung (gerade Linie) muss so viel mehr Abstand zur Wand haben als die Schutzzone
BEFAHREN_R = 0.10   # m: um jeden schon befahrenen Punkt gilt die Karte als sicher frei (das Auto war ja dort)
WEG_FAKTOR = 0.5    # Kosten pro Zelle auf schon befahrenem Weg (freier Boden: 1 bis 6,5) -> Weg folgt der blauen Linie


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


def raster(slam, extra=None, rand=WAND_ABSTAND):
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
    if extra is not None and len(extra):   # Hindernisse, die der LiDAR gerade sieht (nicht in der Karte): auch meiden
        ex = np.asarray(extra, np.float64)
        jj = ((ex[:, 0] - (j0 - slam.cx) * slam.res) / ZELLE).astype(int)
        ii = ((ex[:, 1] - (i0 - slam.cy) * slam.res) / ZELLE).astype(int)
        ok = (ii >= 0) & (ii < belegt.shape[0]) & (jj >= 0) & (jj < belegt.shape[1])
        belegt[ii[ok], jj[ok]] = True
    x0 = (j0 - slam.cx) * slam.res
    y0 = (i0 - slam.cy) * slam.res
    # Sperrzonen (in der App eingezeichnet): fuer die Wegplanung wie Waende, die Ortung sieht sie nicht
    zonen = getattr(slam, "zonen", None)
    if zonen:
        yy = y0 + (np.arange(belegt.shape[0]) + 0.5) * ZELLE
        xx = x0 + (np.arange(belegt.shape[1]) + 0.5) * ZELLE
        for zx0, zy0, zx1, zy1 in zonen:
            belegt |= ((yy[:, None] >= zy0) & (yy[:, None] <= zy1)) & ((xx[None, :] >= zx0) & (xx[None, :] <= zx1))
        frei &= ~belegt
    # Schon befahrener Weg (blaue Linie, auch aus frueheren Fahrten): dort war das Auto, also frei
    befahren = np.zeros(belegt.shape, bool)
    weg = getattr(slam, "weg", None)
    if weg is not None and len(weg):
        w_ = np.asarray(weg, np.float64)
        teile = [w_]
        if len(w_) > 1:   # Luecken bis 0,3 m fuellen (Spruenge vom Standort-Setzen nicht verbinden)
            d = np.hypot(*(w_[1:] - w_[:-1]).T)
            for t in (0.25, 0.5, 0.75):
                m = d < 0.3
                teile.append(w_[:-1][m] + (w_[1:][m] - w_[:-1][m]) * t)
        w_ = np.vstack(teile)
        jj = ((w_[:, 0] - x0) / ZELLE).astype(int)
        ii = ((w_[:, 1] - y0) / ZELLE).astype(int)
        ok = (ii >= 0) & (ii < belegt.shape[0]) & (jj >= 0) & (jj < belegt.shape[1])
        befahren[ii[ok], jj[ok]] = True
        befahren = _verbreitern(befahren, BEFAHREN_R / ZELLE) & ~belegt
    frei |= befahren
    # Unbekannt (grau) ist gesperrt (Nico 03.12.: keine Annahmen, nur wo die Karte sicher frei ist oder schon befahren).
    # Waende sind verbreitert gesperrt, vor Unerwartetem haelt das Auto (STOP_ABSTAND).
    sperre = _verbreitern(belegt, (AUTO_RADIUS + rand) / ZELLE) | ~frei
    # Moeglichst mittig fahren (Nico 03.12.): je naeher an einer Wand, desto teurer, in Stufen bis 0,9 m Abstand.
    # Direkt an der Wand kostet ein Meter 6,5 mal so viel wie in der Mitte des Raums.
    kosten = np.ones(belegt.shape)
    for r, c in ((0.25, 2.0), (0.35, 1.5), (NAH + 0.05, 1.0), (0.70, 0.6), (0.90, 0.4)):
        kosten += np.where(_verbreitern(belegt, r / ZELLE), c, 0.0)
    kosten = np.where(befahren, WEG_FAKTOR, kosten)   # befahrener Weg: billig, auch nahe an Waenden (dort fuhr das Auto ja)
    raster.frei, raster.belegt = frei, belegt
    # Abkuerzungen (gerade Linien) nur mit genug Abstand, sonst wuerden sie den mittigen Weg wieder an die Wand ziehen
    raster.glatt_frei = ~_verbreitern(belegt, (AUTO_RADIUS + rand + GLATT_RESERVE) / ZELLE) & frei
    # Kurven innen nehmen (Nico 03.12.: Linkskurve eher links, Rechtskurve eher rechts, spart Zeit): Abkuerzungen duerfen
    # bis KURVE_INNEN an eine Wand heran. Auf Geraden bleibt der Weg mittig (gerade Abkuerzung = Mittellinie).
    raster.glatt_mitte = ~_verbreitern(belegt, max(KURVE_INNEN, AUTO_RADIUS + rand + 0.05) / ZELLE) & frei
    raster.befahren = befahren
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


def planen(slam, start_xy, ziel_xy, max_knoten=250000, extra=None):
    """Weg von start nach ziel als Liste [(x, y), ...] in m, oder None (kein Weg). extra = zusaetzliche Hindernis-Punkte.
    Zuerst mit WAND_ABSTAND Luft zur Wand; nur wenn es so keinen Weg gibt, ohne diese Reserve."""
    p = _planen(slam, start_xy, ziel_xy, max_knoten, extra, WAND_ABSTAND)
    return p if p is not None else _planen(slam, start_xy, ziel_xy, max_knoten, extra, 0.0)


def _planen(slam, start_xy, ziel_xy, max_knoten, extra, rand):
    sperre, kosten, x0, y0 = raster(slam, extra, rand)
    h, w = sperre.shape
    zelle = lambda x, y: (int((y - y0) / ZELLE), int((x - x0) / ZELLE))
    si, sj = zelle(*start_xy)
    gi, gj = zelle(*ziel_xy)
    if not (0 <= si < h and 0 <= sj < w and 0 <= gi < h and 0 <= gj < w):
        return None
    sperre = sperre.copy()
    # Start: das Auto steht oft nahe an einer Wand -> kleinen Bereich um den Start freigeben
    r = int(math.ceil((AUTO_RADIUS + rand) / ZELLE))
    sperre[max(0, si - r):si + r + 1, max(0, sj - r):sj + r + 1] &= False
    if sperre[gi, gj]:
        q = _naechste_freie(sperre, gi, gj, 5)
        if q is None:
            return None
        gi, gj = q
    hf = float(kosten.min())   # Schaetzung nie zu hoch (sonst nimmt A* den direkten Weg statt der billigen blauen Linie)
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
                heapq.heappush(offen, (ng + hf * math.hypot(a - gi, b - gj), a, b))
    else:
        return None
    if (gi, gj) not in g:
        return None
    zellen = [(gi, gj)]
    while zellen[-1] != (si, sj):
        zellen.append(vor[zellen[-1]])
    zellen.reverse()
    ok = raster.glatt_mitte
    if raster.befahren.any():   # nahe der blauen Linie nur Abkuerzungen auf ihr (sonst schneidet er Bogen der Linie ab)
        ok = ok & (raster.befahren | ~_verbreitern(raster.befahren, 0.6 / ZELLE))
    zellen = _glaetten(zellen, ok)   # Abkuerzungen: in Kurven innen, mit >= KURVE_INNEN Wandabstand
    pfad = [(x0 + (b + 0.5) * ZELLE, y0 + (a + 0.5) * ZELLE) for a, b in zellen]
    return _verdichten(pfad, 0.10)


def erkunden_ziel(slam, start_xy, meiden=(), min_weg=0.6):
    """Selbstaendig erkunden (wie ein Staubsaugroboter): naechste erreichbare Grenze zwischen bekannt-frei und unbekannt.
    Gibt (x, y) in m zurueck oder None (alles erkundet). meiden = Ziele, zu denen es keinen Weg gab."""
    sperre, _, x0, y0 = raster(slam, None, WAND_ABSTAND)
    frei, belegt = raster.frei, raster.belegt
    h, w = sperre.shape
    unbek = ~frei & ~belegt
    nb_unbek = np.zeros_like(unbek)
    nb_unbek[1:, :] |= unbek[:-1, :]; nb_unbek[:-1, :] |= unbek[1:, :]
    nb_unbek[:, 1:] |= unbek[:, :-1]; nb_unbek[:, :-1] |= unbek[:, 1:]
    nb_unbek[0, :] = nb_unbek[-1, :] = True   # Rand des Rasters: dahinter ist auch unbekannt
    nb_unbek[:, 0] = nb_unbek[:, -1] = True
    grenze = frei & nb_unbek   # darf nahe an einer Wand liegen (Ecken hinter Waenden): Ziel ist dann ein Punkt davor
    # nur echte Luecken (mind. 3 Grenzzellen beieinander), keine einzelnen Rauschpunkte
    pad = np.pad(grenze.astype(np.int32), 1)
    nachbarn = sum(pad[1 + di:h + 1 + di, 1 + dj:w + 1 + dj] for di in (-1, 0, 1) for dj in (-1, 0, 1))
    grenze &= nachbarn >= 3
    if not grenze.any():
        return None
    si, sj = int((start_xy[1] - y0) / ZELLE), int((start_xy[0] - x0) / ZELLE)
    if not (0 <= si < h and 0 <= sj < w):
        return None
    geht = ~sperre & frei
    r = int(math.ceil((AUTO_RADIUS + WAND_ABSTAND) / ZELLE))
    geht[max(0, si - r):si + r + 1, max(0, sj - r):sj + r + 1] = True   # Auto steht evtl. nahe an der Wand
    from collections import deque
    dist = np.full((h, w), -1, np.int32)
    # Ziel: erreichbare Stelle (ausserhalb der Schutzzone) hoechstens 0,4 m von einer Grenze: von dort sieht der LiDAR hin
    ziel = _verbreitern(grenze, 0.4 / ZELLE) & ~sperre
    dist[si, sj] = 0
    q = deque([(si, sj)])
    besten = []
    while q:
        i, j = q.popleft()
        if ziel[i, j]:
            x, y = x0 + (j + 0.5) * ZELLE, y0 + (i + 0.5) * ZELLE
            if math.hypot(x - start_xy[0], y - start_xy[1]) >= min_weg and \
                    all(math.hypot(x - mx, y - my) > 0.5 for mx, my in meiden):
                besten.append((x, y))
                if len(besten) >= 1:
                    break
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            a, b = i + di, j + dj
            if 0 <= a < h and 0 <= b < w and dist[a, b] < 0 and geht[a, b]:
                dist[a, b] = dist[i, j] + 1
                q.append((a, b))
    return besten[0] if besten else None


def _glaetten(zellen, ok):
    """Gitterweg (Treppen, 45-Grad-Knicke) zu wenigen geraden Stuecken: von jedem Punkt so weit wie moeglich geradeaus,
    solange die Linie nur durch sicher freie Zellen (Schutzzone + Reserve) oder den urspruenglichen Weg geht."""
    if len(zellen) < 3:
        return zellen
    eigen = set(zellen)
    h, w = ok.shape

    def sicht(p, q):
        n = int(max(abs(q[0] - p[0]), abs(q[1] - p[1])) * 2) + 1
        for k in range(n + 1):
            a = int(round(p[0] + (q[0] - p[0]) * k / n))
            b = int(round(p[1] + (q[1] - p[1]) * k / n))
            if (a, b) not in eigen and not (0 <= a < h and 0 <= b < w and ok[a, b]):
                return False
        return True

    aus, i = [zellen[0]], 0
    while i < len(zellen) - 1:
        j = len(zellen) - 1
        while j > i + 1 and not sicht(zellen[i], zellen[j]):
            j -= 1
        aus.append(zellen[j])
        i = j
    return aus


def _verdichten(pfad, abstand):
    """Punkte alle `abstand` m auf den geraden Stuecken (fuer die Wegverfolgung)."""
    aus = [pfad[0]]
    for (xa, ya), (xb, yb) in zip(pfad, pfad[1:]):
        n = max(1, int(math.hypot(xb - xa, yb - ya) / abstand))
        aus += [(xa + (xb - xa) * k / n, ya + (yb - ya) * k / n) for k in range(1, n + 1)]
    return aus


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
    # Knick im Weg vor dem Auto? Richtung jetzt vs. Richtung ca. 1 m weiter auf dem Weg
    def _richtung(i):
        j = min(len(P) - 1, i + 3)
        return math.atan2(P[j, 1] - P[i, 1], P[j, 0] - P[i, 0]) if j > i else None
    lauf, knick = 0.0, 0.0
    r0 = _richtung(k)
    for m in range(k + 1, len(P)):
        lauf += float(np.hypot(P[m, 0] - P[m - 1, 0], P[m, 1] - P[m - 1, 1]))
        if lauf > 1.0:
            break
        r1 = _richtung(m)
        if r0 is not None and r1 is not None:
            knick = max(knick, abs((r1 - r0 + math.pi) % (2 * math.pi) - math.pi))
    # Zielpunkt: auf geraden Stuecken 0,80 m voraus (ruhig, kein Uebersteuern), vor Kurven naeher (0,45 m), damit das
    # Auto die Kurve nicht abschneidet
    vorschau = 0.80 - 0.35 * min(1.0, knick / math.radians(45))
    ziel = P[-1]
    for m in range(k, len(P)):
        if d[m] >= vorschau:
            ziel = P[m]
            break
    rest = float(np.hypot(P[-1, 0] - x, P[-1, 1] - y))
    fehler = math.atan2(ziel[1] - y, ziel[0] - x) - th
    fehler = (fehler + math.pi) % (2 * math.pi) - math.pi
    # Auf der Stelle drehen ab 55 Grad, weiterfahren erst unter 20 Grad (sonst wechselt es dauernd: ruckelt)
    # Auf der Stelle drehen ab 60 Grad, bis unter 30 Grad (den Rest macht die Kurve). Volle Kraft dreht schnell, der LiDAR
    # sieht aber nur 10 mal pro Sekunde: unter 90 Grad darum in Stoessen (0,12 s drehen, 0,2 s warten) -> kein Ueberdrehen
    global _dreht, _k_alt
    # Kurz vor der Flagge (Nico 03.12.: «fing kurz vor dem Ziel an herumzudrehen»): dort springt der Winkel zum Ziel schon
    # bei kleinem seitlichem Versatz stark -> erst ab 110 Grad auf der Stelle drehen, sonst sanft im Bogen hinfahren
    # Fahrten 03.12. abends: mit «bis 30 Grad» fuhr das Auto mit 30 Grad Fehler los und machte einen Bogen (Ecken 6-7,
    # 7-8, 8-9). Das Drehen ist jetzt fluessig geregelt und wird zum Schluss langsamer: darum bis unter 8 Grad drehen.
    an, bis = (110, 60) if rest < 0.6 else (50, 8)
    if abs(fehler) > math.radians(an) or (_dreht and abs(fehler) > math.radians(bis)):
        if einst.get("dreh_frei", 9.9) < 0.03:
            return 0.0, 0.0, "Hindernis vorne: zum Drehen zu eng"   # -> zurueck und neu planen
        _dreht = True
        _k_alt = 0.0
        global dreh_rest
        dreh_rest = abs(fehler) - math.radians(bis)   # so viel muss noch gedreht werden (Steuerung: langsamer zum Schluss)
        p = einst["dreh_pwm"] * (1 if fehler > 0 else -1)
        # (frueher in Stoessen, weil 100 % zu schnell drehte; jetzt regelt die Steuerung das Drehtempo auf 35-100 Grad/s)
        return -p, p, "dreht zum Weg (%.0f Grad)" % math.degrees(fehler)
    _dreht = False
    # Pure Pursuit: Kreisbogen zum Zielpunkt, Kruemmung k = 2 sin(fehler) / Abstand; Raeder innen/aussen mit v -+ w*Spur/2
    # Kurz vor der Flagge nicht so scharf lenken (Fahrten 03.12.: Zickzack kurz vor dem Ziel)
    ld = max(0.45 if rest < 0.8 else 0.3, float(math.hypot(ziel[0] - x, ziel[1] - y)))
    k = max(-2.5, min(2.5, 2.0 * math.sin(fehler) / ld))
    # Lenkung glaetten (50 mal pro Sekunde, ~0,1 s): die Lage kommt nur 10 mal pro Sekunde und springt etwas
    k = _k_alt + 0.35 * (k - _k_alt)
    _k_alt = k
    # Frei? vorne_frei ist entweder eine Funktion(k): Weg bis das GANZE Auto auf diesem Bogen etwas beruehrt (m),
    # oder (alt) der kleinste LiDAR-Abstand vorne
    if callable(vorne_frei):
        frei, halt, bremsen = vorne_frei(k), 0.12, 0.55
        frei = max(frei, 1e-3)             # 0 heisst hier «beruehrt sofort», nicht «nichts gesehen»
    else:
        frei, halt, bremsen = vorne_frei, einst["stop"], 0.5
    if 0 < frei < halt:
        return 0.0, 0.0, "Hindernis vorne (%.2f m), wartet" % frei
    tempo = einst["tempo"] * min(1.0, 0.4 + rest / 1.0)   # vor der Flagge langsamer
    tempo *= max(0.45, 1.0 - abs(fehler) / math.radians(70))   # in Kurven langsamer
    tempo *= 1.0 - 0.45 * min(1.0, knick / math.radians(60))   # vor einem Knick im Weg langsamer
    if 0 < frei < halt + bremsen:                           # vor Hindernissen langsamer
        tempo *= max(0.3, (frei - halt) / bremsen)
    vl, vr = tempo * (1 - k * SPUR / 2), tempo * (1 + k * SPUR / 2)
    pwm = lambda v: 0.0 if abs(v) < 0.01 else (1 if v > 0 else -1) * (einst["u0"] + abs(v) / einst["kV"])
    return pwm(vl), pwm(vr), "faehrt zur Flagge (noch %.1f m)" % rest
