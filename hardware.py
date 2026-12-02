"""Motoren (L298N), Taster, LED und Summer am Raspberry Pi 4 ueber lgpio (python3-lgpio, bei Raspberry Pi OS dabei).

Ohne lgpio (z. B. am PC) laeuft eine Attrappe: dann wird nur gemerkt, was gesetzt wurde.
PWM direkt auf die IN-Pins des L298N, ENA/ENB-Jumper bleiben gesteckt (wie beim ESP32).
"""
try:
    import lgpio
except ImportError:   # am PC
    lgpio = None


class Hardware:
    def __init__(self, hw):
        self.hw = hw
        self.echt = lgpio is not None
        self.letzte = (0.0, 0.0)
        self.h = None
        if self.echt:
            self.h = lgpio.gpiochip_open(0)
            for p in (hw.pinLIn1, hw.pinLIn2, hw.pinRIn1, hw.pinRIn2, hw.pinLed, hw.pinSummer):
                lgpio.gpio_claim_output(self.h, p, 0)
            lgpio.gpio_claim_input(self.h, hw.pinTaste, lgpio.SET_PULL_UP)
        self.motoren(0, 0)

    def _seite(self, in1, in2, p, inv):
        if inv:
            p = -p
        p = max(-1.0, min(1.0, p))
        duty = abs(p) * 100.0
        if not self.echt:
            return
        if p >= 0:
            lgpio.tx_pwm(self.h, in2, self.hw.pwmFreq, 0)
            lgpio.tx_pwm(self.h, in1, self.hw.pwmFreq, duty)
        else:
            lgpio.tx_pwm(self.h, in1, self.hw.pwmFreq, 0)
            lgpio.tx_pwm(self.h, in2, self.hw.pwmFreq, duty)

    def motoren(self, l, r):
        """l, r: -1..1 (Regler-Ausgang), wird mit MOTOR_PWM_MAX skaliert."""
        m = self.hw.motorPwmMax
        l, r = round(float(l), 3), round(float(r), 3)
        if (l, r) == self.letzte:   # lgpio nicht unnoetig neu setzen (PWM wuerde neu starten)
            return
        self.letzte = (l, r)
        self._seite(self.hw.pinLIn1, self.hw.pinLIn2, l * m, self.hw.invertL)
        self._seite(self.hw.pinRIn1, self.hw.pinRIn2, r * m, self.hw.invertR)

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
