"""Boden kalibrieren: das Auto faehrt ein festes Testprogramm und misst mit der Karte (LiDAR), wie es sich wirklich bewegt.

Ergebnis pro Boden (kalib/<boden>.json), das aktive gilt fuer Fahren von Hand und Flaggen:
- u0        ab dieser PWM bewegt sich das Auto (Mittel aus vorwaerts und rueckwaerts)
- kV        m/s pro PWM ueber u0 (Tempo = (PWM - u0) * kV)
- trim      Geradeauslauf (wie der Schieber in der App: + = rechte Seite schwaecher machen, weil es nach links zieht)
- spur      wirksame Spur in m fuer Kurven (Panzerlenkung rutscht: viel groesser als die echten 16,5 cm)
- dreh_pwm  PWM zum Drehen auf der Stelle
Die Motoren laufen dabei OHNE Trim (sonst misst man den alten Trim mit).

Braucht etwa 3 x 3 m Platz. Dauer etwa 45 s. Faehrt abwechselnd vor und zurueck, bleibt also ungefaehr am Ort.
"""
import json
import math
import os

HIER = os.path.dirname(os.path.abspath(__file__))
ORDNER = os.path.join(HIER, "kalib")
SPUR_ECHT = 0.165

# (Art, PWM links, PWM rechts, Dauer s). Art: rampe = PWM langsam steigern bis das Auto faehrt
PROGRAMM = [
    ("rampe", 1, 1, 6.0), ("rampe", -1, -1, 6.0),
    ("gerade", 0.55, 0.55, 1.5), ("gerade", -0.55, -0.55, 1.5),
    ("gerade", 0.70, 0.70, 1.2), ("gerade", -0.70, -0.70, 1.2),
    ("gerade", 1.00, 1.00, 1.0), ("gerade", -1.00, -1.00, 1.0),
    ("bogen", 1.00, 0.60, 1.5), ("bogen", -1.00, -0.60, 1.5),
    ("bogen", 0.60, 1.00, 1.5), ("bogen", -0.60, -1.00, 1.5),
    ("drehen", -0.80, 0.80, 1.5), ("drehen", 0.80, -0.80, 1.5),
    ("drehen", -1.00, 1.00, 1.2), ("drehen", 1.00, -1.00, 1.2),
]
PAUSE = 0.8           # s Stillstand zwischen den Schritten (Karte holt auf)
RAMPE_START = 0.30
RAMPE_STEIGT = 0.12   # PWM pro Sekunde
RAMPE_WEG = 0.12      # m: so weit bewegt = Rampe fertig (Auswertung: Beginn der Bewegung aus dem Wegverlauf)
VERZUG = 0.35         # s: Motor + Karte melden die Bewegung so viel spaeter
EINSCHWINGEN = 0.45   # s am Anfang eines Schritts nicht auswerten (Anfahren)


def _winkel(d):
    return (d + math.pi) % (2 * math.pi) - math.pi


class Kalibrierung:
    """Ablauf. schritt() bekommt die Zeit, die neuste Lage aus der Karte und den Freiraum (vorne, hinten, drehen)
    und gibt (pwm_l, pwm_r, info, fertig) zurueck."""

    def __init__(self, boden, programm=None):
        self.boden = boden
        self.programm = programm or PROGRAMM
        self.i = 0
        self.t0 = None
        self.pause_bis = 0.0
        self.daten = [[] for _ in self.programm]     # pro Schritt: (t seit Schrittbeginn, x, y, th, pwm)
        self.rampe_pwm = [None] * len(self.programm)
        self.ende_grund = [""] * len(self.programm)
        self.lage_alt = None
        self.pwm = 0.0

    def schritt(self, jetzt, lage, frei):
        if self.i >= len(self.programm):
            return 0.0, 0.0, "fertig", True
        art, l, r, dauer = self.programm[self.i]
        if jetzt < self.pause_bis:
            return 0.0, 0.0, self._info("Pause"), False
        if self.t0 is None:
            self.t0, self.start_lagen, self.ueber, self.pwm = jetzt, [], 0, RAMPE_START
        t = jetzt - self.t0
        neu = lage is not None and lage != self.lage_alt
        if neu:
            self.lage_alt = lage
            self.daten[self.i].append((t, lage[0], lage[1], lage[2], self.pwm if art == "rampe" else abs(l)))
            if art == "rampe":
                if len(self.start_lagen) < 4:          # Startpunkt = Mittel der ersten 4 Lagen (Rauschen ~1 cm)
                    self.start_lagen.append(lage)
                else:
                    sx = sum(p[0] for p in self.start_lagen) / 4
                    sy = sum(p[1] for p in self.start_lagen) / 4
                    self.ueber = self.ueber + 1 if math.hypot(lage[0] - sx, lage[1] - sy) > RAMPE_WEG else 0
        vo, hi, dr = frei
        vor = (l + r) > 0
        rueck = (l + r) < 0
        grund = ""
        if t >= dauer:
            grund = "Zeit"
        elif vor and vo < 0.25:
            grund = "vorne nur %.2f m frei" % vo
        elif rueck and hi < 0.15:
            grund = "hinten nur %.2f m frei" % hi
        elif art == "drehen" and dr < 0.03:
            grund = "zum Drehen zu eng"
        if art == "rampe" and not grund:
            self.pwm = min(0.95, RAMPE_START + RAMPE_STEIGT * t)
            if self.ueber >= 2:   # zweimal hintereinander weiter als RAMPE_WEG vom Start: faehrt wirklich
                # Bewegung gemeldet: die PWM von vor VERZUG Sekunden (+ 1 Lage-Takt) hat gereicht
                self.rampe_pwm[self.i] = max(RAMPE_START, RAMPE_START + RAMPE_STEIGT * (t - VERZUG - 0.1))
                grund = "faehrt ab %.2f" % self.rampe_pwm[self.i]
        if grund:
            self.ende_grund[self.i] = grund
            self.i += 1
            self.t0 = None
            self.pause_bis = jetzt + PAUSE
            return 0.0, 0.0, self._info(grund), self.i >= len(self.programm)
        if art == "rampe":
            return self.pwm * l, self.pwm * r, self._info("PWM %.2f" % self.pwm), False
        return l, r, self._info(""), False

    def _info(self, zusatz):
        n = len(self.programm)
        if self.i >= n:
            return "Kalibrieren: fertig"
        art = self.programm[self.i][0]
        name = {"rampe": "Anfahren testen", "gerade": "geradeaus", "bogen": "Kurve", "drehen": "drehen"}[art]
        return "Kalibrieren %d/%d: %s%s" % (self.i + 1, n, name, (" (" + zusatz + ")") if zusatz else "")

    def auswerten(self, alt=None):
        return auswerten(self.programm, self.daten, self.rampe_pwm, self.boden, alt)


def _bewegung(daten):
    """Tempo (m/s, + = vorwaerts in Fahrtrichtung) und Drehrate (rad/s, + = links) im eingeschwungenen Teil"""
    d = [p for p in daten if p[0] >= EINSCHWINGEN]
    if len(d) < 4:
        return None
    t0, x0, y0, th0 = d[0][:4]
    t1, x1, y1, _ = d[-1][:4]
    if t1 - t0 < 0.3:
        return None
    weg = 0.0
    dth = 0.0
    for a, b in zip(d, d[1:]):
        th_m = a[3] + _winkel(b[3] - a[3]) / 2
        weg += (b[1] - a[1]) * math.cos(th_m) + (b[2] - a[2]) * math.sin(th_m)   # vorwaerts positiv
        dth += _winkel(b[3] - a[3])
    return weg / (t1 - t0), dth / (t1 - t0)


def _rampe_start(daten):
    """PWM, bei der die Bewegung in einer Rampe begann. Weg ab Bewegungsbeginn: s = a/2 (t - tb)^2, also ist Wurzel(s)
    linear in t; die Gerade durch die Punkte mit 1,5 .. 15 cm Weg schneidet Null bei tb. tb enthaelt Motor- und
    Kartenverzug (zusammen ca. 0,25 s), der abgezogen wird."""
    if len(daten) < 8:
        return None
    sx = sum(p[1] for p in daten[:4]) / 4
    sy = sum(p[2] for p in daten[:4]) / 4
    pts = [(p[0], math.sqrt(math.hypot(p[1] - sx, p[2] - sy))) for p in daten[4:]]
    pts = [(t, w) for t, w in pts if 0.015 ** 0.5 <= w <= 0.15 ** 0.5]
    if len(pts) < 3:
        return None
    n = len(pts)
    mt, mw = sum(t for t, _ in pts) / n, sum(w for _, w in pts) / n
    a = sum((t - mt) * (w - mw) for t, w in pts) / max(1e-9, sum((t - mt) ** 2 for t, _ in pts))
    if a <= 0:
        return None
    tb = mt - mw / a - 0.25
    return max(RAMPE_START, RAMPE_START + RAMPE_STEIGT * tb)


def auswerten(programm, daten, rampe_pwm, boden="", alt=None):
    """Kennwerte aus den Messungen. alt = bisherige Werte (u0, kV, spur, dreh_pwm) als Rueckfall."""
    alt = alt or {}
    e = {"boden": boden, "hinweise": [], "messungen": []}
    mess = {}
    for i, (art, l, rr, _) in enumerate(programm):
        b = _bewegung(daten[i]) if art != "rampe" else None
        mess[i] = b
        if b:
            e["messungen"].append({"art": art, "l": l, "r": rr, "v": round(b[0], 3), "w_grad": round(math.degrees(b[1]), 1)})
    # 1. u0: a) Anfahr-Rampen: Beginn der Bewegung (Weg waechst danach quadratisch -> Wurzel(Weg) linear in der Zeit)
    r = [x for x in (_rampe_start(daten[i]) for i, p in enumerate(programm) if p[0] == "rampe") if x is not None]
    e["u0_rampe"] = round(sum(r) / len(r), 3) if r else None
    #    b) Geradeaus-Fahrten: Gerade durch (PWM, Tempo), Schnitt mit Tempo 0
    pv = [(abs(l), abs(mess[i][0])) for i, (art, l, rr, _) in enumerate(programm)
          if art == "gerade" and mess[i] and mess[i][0] * l > 0 and abs(mess[i][0]) > 0.03]
    e["u0_fahrt"] = None
    if len(set(p for p, _ in pv)) >= 2:
        n = len(pv)
        mp_, mv = sum(p for p, _ in pv) / n, sum(v for _, v in pv) / n
        a = sum((p - mp_) * (v - mv) for p, v in pv) / max(1e-9, sum((p - mp_) ** 2 for p, _ in pv))
        if a > 0.05:
            e["u0_fahrt"] = round(mp_ - mv / a, 3)
    kand = [x for x in (e["u0_rampe"], e["u0_fahrt"]) if x is not None]
    if kand:   # das groessere: darunter faehrt das Auto nicht sicher an
        e["u0"] = round(min(0.75, max(0.25, max(kand))), 3)
        if len(kand) == 2 and abs(kand[0] - kand[1]) > 0.08:
            e["hinweise"].append("Anfahren ab %.2f, beim Fahren ab %.2f: Haftreibung gross" % tuple(kand))
    else:
        e["u0"] = alt.get("u0", 0.40)
        e["hinweise"].append("Anfahren nicht erkannt: u0 bleibt %.2f" % e["u0"])
    u0 = e["u0"]
    # 2. kV aus geradeaus: v = kV * (|p| - u0)
    sxy = sxx = 0.0
    drift = []
    for i, (art, l, rr, _) in enumerate(programm):
        if art == "gerade" and mess[i] and abs(l) - u0 > 0.05:
            v, w = mess[i]
            if v * l <= 0:   # faehrt nicht in die befohlene Richtung (rutscht durch / steht)
                continue
            q = abs(l) - u0
            sxy += abs(v) * q
            sxx += q * q
            drift.append((w * (1 if l > 0 else -1), abs(v)))   # Drehrate vorwaerts gerechnet
    if sxx > 0:
        e["kV"] = round(min(4.0, max(0.3, sxy / sxx)), 3)
    else:
        e["kV"] = alt.get("kV", 1.45)
        e["hinweise"].append("geradeaus keine brauchbare Messung: kV bleibt %.2f" % e["kV"])
    kV = e["kV"]
    # 3. wirksame Spur aus den Kurven: w = (vR - vL) / spur (Modell-Tempo der Seiten)
    # Drift geradeaus in rad pro m (eine schwaechere Seite dreht vorwaerts und rueckwaerts entgegengesetzt: w = kappa * v)
    k = [w / v for w, v in drift if v > 0.05]
    kappa = sum(k) / len(k) if k else 0.0
    vs = lambda p: math.copysign(max(0.0, abs(p) - u0) * kV, p)
    spuren = []
    for i, (art, l, rr, _) in enumerate(programm):
        if art == "bogen" and mess[i]:
            v, w = mess[i]
            w -= kappa * v   # eigene Drift abziehen
            dv = vs(rr) - vs(l)
            if abs(w) > math.radians(3) and dv * w > 0:
                spuren.append(dv / w)
    if spuren:
        e["spur"] = round(min(1.5, max(0.15, sum(spuren) / len(spuren))), 3)
    else:
        e["spur"] = alt.get("spur", 0.30)
        e["hinweise"].append("Kurven nicht messbar: Spur bleibt %.2f m" % e["spur"])
    # 4. Trim: faehrt es geradeaus eine Kurve, ist eine Seite schneller. w = (vR - vL) / spur, vR + vL = 2 v
    tr = []
    for w, v in drift:
        if v > 0.05:
            dv = w * e["spur"]
            vl, vr = v - dv / 2, v + dv / 2
            if vl > 0 and vr > 0:
                tr.append(1 - vl / vr if vr > vl else -(1 - vr / vl))
    if tr:
        e["trim"] = round(min(0.4, max(-0.4, sum(tr) / len(tr))), 3)
        e["drift_grad_pro_m"] = round(math.degrees(sum(w / v for w, v in drift if v > 0.05) / len(tr)), 1)
    else:
        e["trim"] = alt.get("trim", 0.0)
        e["hinweise"].append("Geradeauslauf nicht messbar: Trim bleibt %+.0f %%" % (e["trim"] * 100))
    # 5. Drehen auf der Stelle
    dreh = {}
    for i, (art, l, rr, _) in enumerate(programm):
        if art == "drehen" and mess[i]:
            dreh.setdefault(abs(l), []).append(abs(math.degrees(mess[i][1])))
    e["drehrate"] = {("%.2f" % k): round(sum(v) / len(v), 1) for k, v in dreh.items()}
    gut = sorted(k for k, v in dreh.items() if sum(v) / len(v) >= 45.0)
    if gut:
        e["dreh_pwm"] = gut[0]
    else:
        e["dreh_pwm"] = 1.0
        if dreh:
            e["hinweise"].append("dreht auch mit voller Kraft nur %.0f Grad/s" % max(sum(v) / len(v) for v in dreh.values()))
    return e


def text(e):
    """Kurze Zusammenfassung fuer die App"""
    z = ["Boden «%s»:" % e.get("boden", ""),
         "faehrt ab %.0f %% PWM" % (e["u0"] * 100),
         "Tempo %.2f m/s pro PWM (bei 100 %%: %.2f m/s)" % (e["kV"], (1 - e["u0"]) * e["kV"]),
         "Kurven-Spur %.2f m" % e["spur"],
         "Geradeauslauf %+.0f %%%s" % (e["trim"] * 100, (" (zog %.1f Grad/m)" % e["drift_grad_pro_m"]) if "drift_grad_pro_m" in e else ""),
         "Drehen mit %.0f %% (%s)" % (e["dreh_pwm"] * 100, ", ".join("%s: %.0f Grad/s" % (k, v) for k, v in sorted(e["drehrate"].items())) or "nicht gemessen")]
    z += ["Hinweis: " + h for h in e.get("hinweise", [])]
    return "\n".join(z)


# ---------------- Nachlernen waehrend der Fahrt ----------------
class Nachlerner:
    """Vergleicht laufend, wie das Auto laut PWM-Modell fahren muesste und wie es laut Karte wirklich faehrt, und
    stellt die Werte langsam nach (z. B. Wechsel von glattem Boden auf Teppich, Akku wird schwaecher):
    - kV   (Tempo pro PWM):    gemessenes / erwartetes Tempo, ruhige Geradeaus- und Kurvenfahrt
    - trim (Geradeauslauf):    dreht das Auto anders als befohlen (fast gerade) -> eine Seite ist schneller
    - spur (Kurven):           gemessene / erwartete Drehung in Kurven
    - u0   (Anfahren):         nur nach OBEN: Motor bekommt Strom, Auto steht aber -> u0 + 0,02
    Gelernt wird nur in ruhigen Fenstern von 1 s (beide Seiten gleiche Richtung, PWM fast konstant, Lage frisch).
    Jeder Schritt ist klein und begrenzt; die Grenzen um den Startwert verhindern, dass ein Messfehler alles verstellt."""
    FENSTER = 1.0
    VERZUG = 0.2          # s: die Karte meldet die Bewegung so viel spaeter, als die PWM anliegt
    RATE = 0.25           # wie stark ein Fenster nachstellt (0..1)

    def __init__(self, u0, kV, spur, trim):
        self.basis = {"u0": u0, "kV": kV, "spur": spur, "trim": trim}
        self.u0, self.kV, self.spur, self.trim = u0, kV, spur, trim
        self.pwm = []     # (t, l, r) mit dem Trim, den die Hardware anwendet, NICHT eingerechnet
        self.lagen = []   # (t, x, y, th)
        self.t_fenster = None
        self.steht = 0
        self.fenster_ok = 0
        self.letzte = ""

    def werte(self):
        return {"u0": self.u0, "kV": self.kV, "spur": self.spur, "trim": self.trim}

    def schritt(self, jetzt, pl, pr, lage, trim_lernen=True):
        """jeden Regeltakt aufrufen. Gibt True zurueck, wenn sich ein Wert geaendert hat.
        trim_lernen=False: Geradeauslauf nicht anfassen (Flaggen: der Weg ist fast nie gerade, Trim wuerde verfaelscht)."""
        self.trim_lernen = trim_lernen
        self.pwm.append((jetzt, pl, pr))
        if lage and (not self.lagen or lage[3] != self.lagen[-1][0]):
            self.lagen.append((lage[3], lage[0], lage[1], lage[2]))
        if self.t_fenster is None:
            self.t_fenster = jetzt
        if jetzt - self.t_fenster < self.FENSTER:
            return False
        t0, t1 = self.t_fenster, jetzt
        self.t_fenster = jetzt
        p = [x for x in self.pwm if t0 - self.VERZUG <= x[0] < t1 - self.VERZUG]
        g = [x for x in self.lagen if t0 <= x[0] <= t1]
        self.pwm = [x for x in self.pwm if x[0] >= t1 - self.VERZUG - 0.1]
        self.lagen = self.lagen[-1:]
        return self._lernen(p, g)

    def _lernen(self, p, g):
        if len(p) < 30 or len(g) < 6 or g[-1][0] - g[0][0] < 0.6:
            return False
        ls, rs = [x[1] for x in p], [x[2] for x in p]
        if any(l * r <= 0 for l, r in zip(ls, rs)):          # Drehen auf der Stelle / Stillstand: nichts lernen
            return False
        schwankt = max(max(ls) - min(ls), max(rs) - min(rs))
        if schwankt > 0.35:                                     # PWM springt zu stark: nichts lernen
            return False
        unruhig = schwankt > 0.12   # Flaggen: Lenkung arbeitet dauernd -> nur das Tempo lernen (Mittelwert stimmt trotzdem)
        vor = 1 if ls[0] > 0 else -1
        vs = lambda q: math.copysign(max(0.0, abs(q) - self.u0) * self.kV, q)
        # befohlenes Tempo der Seiten OHNE Trim: der Trim soll ja genau das herstellen, was befohlen ist
        vl_m, vr_m = sum(vs(x) for x in ls) / len(ls), sum(vs(x) for x in rs) / len(rs)
        v_m, w_m = (vl_m + vr_m) / 2, (vr_m - vl_m) / self.spur
        kurve = abs(vr_m - vl_m) / max(1e-6, abs(v_m))          # 0 = gerade, 0.5 = deutliche Kurve
        weg = dth = 0.0
        for a, b in zip(g, g[1:]):
            dtt = max(1e-3, b[0] - a[0])
            if math.hypot(b[1] - a[1], b[2] - a[2]) / dtt > 2.5 or abs(_winkel(b[3] - a[3])) / dtt > 8.0:
                return False                                     # Kartensprung: dieses Fenster nicht lernen
            th_m = a[3] + _winkel(b[3] - a[3]) / 2
            weg += (b[1] - a[1]) * math.cos(th_m) + (b[2] - a[2]) * math.sin(th_m)
            dth += _winkel(b[3] - a[3])
        dt = g[-1][0] - g[0][0]
        v, w = weg / dt, dth / dt
        alt = self.werte()
        # 1. Auto steht, obwohl knapp ueber u0 Strom anliegt -> u0 hoeher (nur nach oben)
        if abs(v) < 0.02 and abs(v_m) > 0.02 and min(abs(x) for x in ls + rs) < self.u0 + 0.15:
            self.steht += 1
            if self.steht >= 2:
                self.u0 = min(0.75, self.u0 + 0.02)
                self.steht = 0
                self.letzte = "steht trotz Strom: Anfahren ab %.0f %%" % (self.u0 * 100)
            return self.werte() != alt
        self.steht = 0
        if v * vor <= 0.03 or abs(v_m) < 0.08:
            return False
        self.fenster_ok += 1
        # 2. Tempo
        q = max(0.6, min(1.6, abs(v) / abs(v_m)))
        self.kV = max(0.3, min(4.0, self.kV * (1 + self.RATE * (0.5 if unruhig else 1.0) * (q - 1))))
        self.kV = max(self.basis["kV"] * 0.4, min(self.basis["kV"] * 2.0, self.kV))
        if unruhig:
            pass
        # 3. Kurven: gemessene / befohlene Drehung (nur deutliche Kurven)
        elif kurve >= 0.3:
            if w * w_m > 0 and abs(w) > 0.15:
                qs = max(0.6, min(1.6, w_m / w))   # dreht weniger als befohlen -> wirksame Spur groesser
                self.spur = max(0.15, min(1.5, self.spur * (1 + self.RATE * (qs - 1))))
        # 4. Geradeauslauf: (fast) gerade befohlen (auch wenn «Richtung halten» schon gegensteuert), dreht anders als
        #    befohlen -> Seiten noch ungleich -> Trim nachstellen; je mehr gelenkt wird, desto schwaecher gewichtet
        elif getattr(self, "trim_lernen", True):
            r = (w - w_m) * vor                 # rueckwaerts dreht eine schwache Seite andersherum
            dv = r * self.spur
            a = abs(v)
            vl, vr = a - dv / 2, a + dv / 2
            if vl > 0 and vr > 0:
                rest = 1 - vl / vr if vr > vl else -(1 - vr / vl)
                if abs(rest) > 0.015:           # kleine Reste sind Messrauschen
                    k = self.RATE * (1 - kurve / 0.3)
                    self.trim = max(-0.4, min(0.4, self.trim + max(-0.02, min(0.02, k * rest))))
        if self.werte() != alt:
            self.letzte = "Tempo %+.0f %%, Spur %.2f m, Trim %+.0f %%" % (
                (self.kV / self.basis["kV"] - 1) * 100, self.spur, self.trim * 100)
            return True
        return False

    def text(self):
        b = self.basis
        return ("Nachgelernt (%d ruhige Fenster): Tempo %.2f (Start %.2f), Spur %.2f m (%.2f), Trim %+.0f %% (%+.0f %%), "
                "Anfahren %.0f %% (%.0f %%)" % (self.fenster_ok, self.kV, b["kV"], self.spur, b["spur"], self.trim * 100,
                                                 b["trim"] * 100, self.u0 * 100, b["u0"] * 100))


# ---------------- Speichern / Laden ----------------
def _name(boden):
    n = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in (boden or "").strip())[:30]
    return n or "boden"


def speichern(e, ordner=None):
    ordner = ordner or ORDNER
    os.makedirs(ordner, exist_ok=True)
    n = _name(e.get("boden"))
    with open(os.path.join(ordner, n + ".json"), "w", encoding="utf-8") as f:
        json.dump(e, f, ensure_ascii=False, indent=1)
    aktiv_setzen(n, ordner)
    return n


def aktiv_setzen(n, ordner=None):
    ordner = ordner or ORDNER
    with open(os.path.join(ordner, "aktiv.txt"), "w", encoding="utf-8") as f:
        f.write(n)


def laden(n=None, ordner=None):
    ordner = ordner or ORDNER
    try:
        if n is None:
            n = open(os.path.join(ordner, "aktiv.txt"), encoding="utf-8").read().strip()
        if not n:
            return None
        with open(os.path.join(ordner, _name(n) + ".json"), encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def boeden(ordner=None):
    ordner = ordner or ORDNER
    try:
        return sorted(n[:-5] for n in os.listdir(ordner) if n.endswith(".json"))
    except OSError:
        return []
