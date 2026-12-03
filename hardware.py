"""Motoren (L298N), Taster, LED und Summer am Raspberry Pi 4 ueber lgpio (python3-lgpio, bei Raspberry Pi OS dabei).

Ohne lgpio (z. B. am PC) laeuft eine Attrappe: dann wird nur gemerkt, was gesetzt wurde.
PWM direkt auf die IN-Pins des L298N, ENA/ENB-Jumper bleiben gesteckt (wie beim ESP32).
"""
import os

try:
    import lgpio
except ImportError:   # am PC
    lgpio = None


TRIM_DATEI = os.path.join(os.path.dirname(os.path.abspath(__file__)), "trim.txt")
# PWM-Frequenz fuer die Motoren (Nico 03.12.2026): tief = mehr Kraft bei langsamer Fahrt (TT-Motoren am L298N / DRV8833).
# Ersetzt PWM_FREQ aus einstellungen.h (1000 Hz), ohne den C++-Regler neu zu bauen. Zurueck auf 1000 = alter Stand.
PWM_FREQ = 200
TRIM_START = 0.10   # Auto zog beim Test (02.12.2026) nach links: rechte Seite etwas schwaecher


class Hardware:
    def __init__(self, hw):
        self.hw = hw
        self.trim = TRIM_START
        try:
            self.trim = max(-0.4, min(0.4, float(open(TRIM_DATEI).read().strip())))
        except (OSError, ValueError):
            pass
        self.echt = lgpio is not None
        self.letzte = (0.0, 0.0)
        self.h = None
        if self.echt:
            self.h = lgpio.gpiochip_open(0)
            for p in (hw.pinLIn1, hw.pinLIn2, hw.pinRIn1, hw.pinRIn2, hw.pinLed, hw.pinSummer):
                lgpio.gpio_claim_output(self.h, p, 0)
            lgpio.gpio_claim_input(self.h, hw.pinTaste, lgpio.SET_PULL_UP)
        self.motoren(0, 0)

    def _seite(self, in1, in2, p, inv, roh=False):
        if inv:
            p = -p
        p = max(-1.0, min(1.0, p))
        # Untergrenze fuer ALLE Befehle: darunter bewegen sich die Motoren nicht (Test 02.12.2026: 40 %)
        # roh = ohne Untergrenze (nur Kalibrieren: Anfahr-Rampe beginnt unter U0)
        if abs(p) < 0.02:
            p = 0.0
        elif abs(p) < self.hw.u0 and not roh:
            p = self.hw.u0 if p > 0 else -self.hw.u0
        duty = abs(p) * 100.0
        if not self.echt:
            return
        if p >= 0:
            lgpio.tx_pwm(self.h, in2, PWM_FREQ, 0)
            lgpio.tx_pwm(self.h, in1, PWM_FREQ, duty)
        else:
            lgpio.tx_pwm(self.h, in1, PWM_FREQ, 0)
            lgpio.tx_pwm(self.h, in2, PWM_FREQ, duty)

    def setze_trim(self, t):
        """Geradeauslauf: t > 0 = rechte Seite schwaecher (Auto zieht sonst nach links), t < 0 = linke Seite schwaecher."""
        self.trim = max(-0.4, min(0.4, float(t)))
        self.letzte = None
        try:
            with open(TRIM_DATEI, "w") as f:
                f.write("%.3f\n" % self.trim)
        except OSError:
            pass

    def motoren(self, l, r, trim=True, roh=False):
        """l, r: -1..1 (Regler-Ausgang), wird mit MOTOR_PWM_MAX skaliert. trim: Geradeauslauf-Korrektur anwenden.
        roh: keine Untergrenze U0 (nur fuer die Anfahr-Rampe beim Kalibrieren)."""
        m = self.hw.motorPwmMax
        # Trim nur auf den Anteil ueber U0 (darunter steht der Motor): sonst wuerde eine Seite bei langsamer Fahrt ganz stehen
        u0 = self.hw.u0
        # Bei langsamer Fahrt (Flaggen, PWM knapp ueber U0) wirkte der Trim fast nicht (Nico 03.12.: «Korrektur von Hand
        # beachtet er beim Flaggen nicht»). Darum wirkt er mindestens so stark wie bei halber Kraft, die Seite bleibt >= U0.
        def ueber(p, f):
            if abs(p) <= u0:
                return p
            ab = (1.0 - f) * max(abs(p) - u0, 0.5 * (1.0 - u0))
            return (1 if p > 0 else -1) * max(u0, abs(p) - ab)
        if trim and self.trim > 0:
            r = ueber(r, 1.0 - self.trim)
        elif trim and self.trim < 0:
            l = ueber(l, 1.0 + self.trim)
        l, r = round(float(l), 3), round(float(r), 3)
        if self.letzte is not None and (l, r) == self.letzte:   # lgpio nicht unnoetig neu setzen (PWM wuerde neu starten)
            return
        self.letzte = (l, r)
        self._seite(self.hw.pinLIn1, self.hw.pinLIn2, l * m, self.hw.invertL, roh)
        self._seite(self.hw.pinRIn1, self.hw.pinRIn2, r * m, self.hw.invertR, roh)

    def taste(self):
        """True, solange der Taster gedrueckt ist (gegen GND)."""
        return self.echt and lgpio.gpio_read(self.h, self.hw.pinTaste) == 0

    def led(self, an):
        if self.echt:
            lgpio.gpio_write(self.h, self.hw.pinLed, 1 if an else 0)

    def summer(self, an):
        if self.echt:
            lgpio.gpio_write(self.h, self.hw.pinSummer, 1 if an else 0)

    def aus(self):
        self.letzte = None
        self.motoren(0, 0)
        self.led(False)
        self.summer(False)
