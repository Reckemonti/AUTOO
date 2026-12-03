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
KURZ = {2: "wettbewerb", 3: "motortest", 5: "hand", 6: "flaggen", 7: "orten", 8: "kalib"}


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


# ---------------- Hochladen auf GitHub (Branch «fahrten» im Repo AUTOO) ----------------
# Der Pi schreibt mit einem eigenen SSH-Schluessel (Deploy-Key). Der Schluessel liegt NUR auf dem Pi, nie im Repo.
REMOTE = "git@github.com:Reckemonti/AUTOO.git"
BRANCH = "fahrten"
SCHLUESSEL = os.path.expanduser("~/.ssh/auto2026_fahrten")
ARBEIT = os.path.expanduser("~/auto2026_fahrten")       # eigener Git-Ordner, ausserhalb des Programm-Ordners
WEB_LISTE = "https://github.com/Reckemonti/AUTOO/tree/fahrten/fahrten"
KEY_SEITE = "https://github.com/Reckemonti/AUTOO/settings/keys/new"


def _git(arbeit, *args, env=None, timeout=60):
    import subprocess
    try:
        r = subprocess.run(["git", "-C", arbeit] + list(args), capture_output=True, text=True, timeout=timeout, env=env)
        return r.returncode, (r.stdout + r.stderr).strip()
    except Exception as e:   # noqa: BLE001
        return 1, str(e)


def schluessel(pfad=None):
    """SSH-Schluessel fuer GitHub erzeugen (falls noch keiner da ist) und den oeffentlichen Teil zurueckgeben."""
    import subprocess
    pfad = pfad or SCHLUESSEL
    if not os.path.exists(pfad + ".pub"):
        os.makedirs(os.path.dirname(pfad), exist_ok=True)
        try:
            subprocess.run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", "auto2026-pi-fahrten", "-f", pfad],
                           capture_output=True, text=True, timeout=30, check=True)
        except Exception as e:   # noqa: BLE001
            return "Schluessel konnte nicht erzeugt werden: %s" % e
    pub = open(pfad + ".pub").read().strip()
    return ("Einmal einrichten (2 Minuten, am Handy oder Laptop):\n"
            "1. %s oeffnen (bei GitHub angemeldet)\n"
            "2. Title: Auto2026 Pi\n"
            "3. Key: die Zeile unten komplett kopieren und einfuegen\n"
            "4. Haken bei «Allow write access» setzen, «Add key»\n"
            "Danach «Fahrten hochladen» druecken.\n\n%s" % (KEY_SEITE, pub))


def hochladen(remote=None, schluessel_pfad=None, arbeit=None, quelle=None):
    """Alle Aufzeichnungen in den Branch «fahrten» hochladen. Gibt einen Text fuer die App zurueck."""
    import shutil
    remote, schluessel_pfad = remote or REMOTE, schluessel_pfad or SCHLUESSEL
    arbeit, quelle = arbeit or ARBEIT, quelle or ORDNER
    dateien = liste(quelle)
    if not dateien and not os.path.exists(os.path.join(quelle, LEEREN)):
        return "Noch keine Aufzeichnung zum Hochladen."
    env = dict(os.environ)
    if remote.startswith("git@"):
        if not os.path.exists(schluessel_pfad):
            return "Noch kein GitHub-Schluessel. Zuerst «Schluessel fuer GitHub» druecken und einrichten."
        env["GIT_SSH_COMMAND"] = "ssh -i %s -o IdentitiesOnly=yes -o StrictHostKeyChecking=accept-new" % schluessel_pfad
    os.makedirs(arbeit, exist_ok=True)
    if not os.path.isdir(os.path.join(arbeit, ".git")):
        _git(arbeit, "init", "-q")
        _git(arbeit, "remote", "add", "origin", remote)
    _git(arbeit, "remote", "set-url", "origin", remote)
    _git(arbeit, "config", "user.name", "Auto2026 Pi")
    _git(arbeit, "config", "user.email", "auto2026-pi@users.noreply.github.com")
    rc, out = _git(arbeit, "ls-remote", "--heads", "origin", BRANCH, env=env)
    if rc:
        if "Permission denied" in out or "publickey" in out:
            return "GitHub kennt den Schluessel noch nicht (oder ohne Schreibrecht). «Schluessel fuer GitHub» druecken " \
                   "und einrichten.\n\n" + out[-400:]
        return "Keine Verbindung zu GitHub (Internet am Hotspot?):\n" + out[-400:]
    if out.strip():   # Branch gibt es schon: neusten Stand holen
        rc, out = _git(arbeit, "fetch", "-q", "origin", BRANCH, env=env)
        if rc:
            return "Holen fehlgeschlagen:\n" + out[-400:]
        _git(arbeit, "checkout", "-q", "-B", BRANCH, "FETCH_HEAD")
        _git(arbeit, "reset", "-q", "--hard", "FETCH_HEAD")
    else:             # erster Upload: leerer Branch
        _git(arbeit, "symbolic-ref", "HEAD", "refs/heads/" + BRANCH)
    ziel = os.path.join(arbeit, "fahrten")
    os.makedirs(ziel, exist_ok=True)
    neu = weg = 0
    marke = os.path.join(quelle, LEEREN)
    if os.path.exists(marke):   # nach «Alte Fahrten loeschen»: was auf dem Pi fehlt, auch auf GitHub weg
        lokal = set(n for n, _ in dateien)
        for n in os.listdir(ziel):
            if n.endswith(".csv") and n not in lokal:
                os.remove(os.path.join(ziel, n))
                weg += 1
    for name, groesse in dateien:
        p = os.path.join(ziel, name)
        if not os.path.exists(p) or os.path.getsize(p) != groesse:
            shutil.copy2(os.path.join(quelle, name), p)
            neu += 1
    if neu + weg == 0:
        if os.path.exists(marke):
            os.remove(marke)
        return "Schon alles oben (%d Fahrten). %s" % (len(dateien), WEB_LISTE)
    _git(arbeit, "add", "-A")
    rc, out = _git(arbeit, "commit", "-q", "-m", "Fahrten vom %s: %d neu/geaendert" % (time.strftime("%d.%m.%Y %H:%M"), neu))
    if rc:
        return "Speichern (commit) fehlgeschlagen:\n" + out[-400:]
    rc, out = _git(arbeit, "push", "-q", "origin", "HEAD:refs/heads/" + BRANCH, env=env, timeout=120)
    if rc:
        return "Hochladen fehlgeschlagen:\n" + out[-400:]
    if os.path.exists(marke):
        os.remove(marke)
    if weg:
        return "✓ %d Fahrt(en) hochgeladen, %d alte auf GitHub geloescht.%s" % (neu, weg, chr(10) + WEB_LISTE)
    return "✓ %d Fahrt(en) hochgeladen. Claude kann sie jetzt holen.\n%s" % (neu, WEB_LISTE)


LEEREN = "leeren.marke"   # gesetzt von loeschen(): naechstes Hochladen raeumt GitHub auf


def loeschen(ordner=None, schonzeit=10.0):
    """Alle Aufzeichnungen auf dem Pi loeschen (ausser der, die gerade geschrieben wird).
    Beim naechsten «Fahrten hochladen» verschwinden sie auch auf GitHub (in der Git-Geschichte bleiben sie)."""
    ordner = ordner or ORDNER
    weg = 0
    jetzt = time.time()
    for n, _ in liste(ordner):
        p = os.path.join(ordner, n)
        try:
            if jetzt - os.path.getmtime(p) > schonzeit:
                os.remove(p)
                weg += 1
        except OSError:
            pass
    os.makedirs(ordner, exist_ok=True)
    open(os.path.join(ordner, LEEREN), "w").close()
    return "✓ %d Fahrt(en) auf dem Pi geloescht. Beim naechsten «Fahrten hochladen» sind sie auch auf GitHub weg." % weg


def datei(name, ordner=None):
    """Pfad einer Aufzeichnung oder None (nur einfache Dateinamen aus dem Ordner, kein ../)"""
    ordner = ordner or ORDNER
    if not name or "/" in name or "\\" in name or name.startswith(".") or not name.endswith(".csv"):
        return None
    p = os.path.join(ordner, name)
    return p if os.path.isfile(p) else None
