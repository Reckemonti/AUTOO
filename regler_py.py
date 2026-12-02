"""Python-Anschluss an den getesteten C++-Regler (regler.h ueber regler_lib.cpp).

Baut regler_lib.so automatisch neu, wenn regler.h, regler_lib.cpp oder einstellungen.h neuer sind.
"""
import ctypes
import os
import subprocess
import sys

import numpy as np

HIER = os.path.dirname(os.path.abspath(__file__))
QUELLEN = ["regler.h", "regler_lib.cpp", "einstellungen.h"]


class HwEinst(ctypes.Structure):
    _fields_ = [(n, ctypes.c_int) for n in (
        "pinLIn1", "pinLIn2", "pinRIn1", "pinRIn2", "invertL", "invertR", "pwmFreq", "pinTaste", "pinLed", "pinSummer")] + \
        [(n, ctypes.c_float) for n in ("motorPwmMax", "lidarWinkel", "fahrzeitMax", "lidarTimeout", "lidarHz", "u0", "kV",
                                             "handPwmMax", "handDreh", "navTempo", "navDrehPwm", "stopAbstand", "flaggeRadius")]


def bauen(ziel=None):
    """regler_lib.so bauen, wenn noetig. Gibt den Pfad zurueck."""
    so = ziel or os.path.join(HIER, "regler_lib.so")
    neu = max(os.path.getmtime(os.path.join(HIER, q)) for q in QUELLEN)
    if not os.path.exists(so) or os.path.getmtime(so) < neu:
        print("Regler wird uebersetzt (g++) ...", file=sys.stderr, flush=True)
        r = subprocess.run(["g++", "-O2", "-shared", "-fPIC", "-o", so, os.path.join(HIER, "regler_lib.cpp")],
                           capture_output=True, text=True)
        if r.returncode != 0:
            raise RuntimeError("Fehler beim Uebersetzen (meist ein Tippfehler in einstellungen.h):\n" + r.stderr)
    return so


ZUSTAND = ["phase", "leg", "mode", "hdg", "cmdHdg", "rate", "odo", "lat", "shift", "front", "links", "rechts", "swCount", "speed"]


class Regler:
    def __init__(self, so=None):
        lib = ctypes.CDLL(bauen(so))
        D = ctypes.POINTER(ctypes.c_double)
        F = ctypes.POINTER(ctypes.c_float)
        lib.r_step.argtypes = [ctypes.c_double, ctypes.c_double, F, F, ctypes.c_int, D]
        lib.r_state.argtypes = [D]
        lib.r_info.restype = ctypes.c_char_p
        lib.r_phase_name.restype = ctypes.c_char_p
        lib.r_phase_name.argtypes = [ctypes.c_int]
        lib.r_wechsel.restype = ctypes.c_char_p
        lib.r_wechsel.argtypes = [ctypes.c_int, D]
        lib.r_route_name.restype = ctypes.c_char_p
        lib.r_route_name.argtypes = [ctypes.c_int]
        lib.r_route_win.argtypes = [ctypes.c_int, D]
        lib.r_fault.argtypes = [ctypes.c_char_p]
        lib.r_hw.argtypes = [ctypes.POINTER(HwEinst)]
        self.lib = lib
        self._pwm = (ctypes.c_double * 2)()
        self._z = (ctypes.c_double * 16)()
        self._w = (ctypes.c_double * 3)()
        lib.r_init()
        self.hw = HwEinst()
        lib.r_hw(ctypes.byref(self.hw))
        self.route = []
        for i in range(lib.r_route_n()):
            lib.r_route_win(i, self._w)
            self.route.append({"name": lib.r_route_name(i).decode("latin-1"), "min": self._w[0], "max": self._w[1],
                               "hdg": self._w[2]})

    def reset(self):
        self.lib.r_reset()

    def fault(self, why):
        self.lib.r_fault(why.encode("latin-1", "replace"))

    def step(self, dt, t, a, d):
        """a, d: numpy float32 (Winkel Grad 0..360, links +; Distanz m). Gibt (pwmL, pwmR) zurueck."""
        a = np.ascontiguousarray(a, dtype=np.float32)
        d = np.ascontiguousarray(d, dtype=np.float32)
        F = ctypes.POINTER(ctypes.c_float)
        self.lib.r_step(dt, t, a.ctypes.data_as(F), d.ctypes.data_as(F), len(a), self._pwm)
        return self._pwm[0], self._pwm[1]

    def zustand(self):
        self.lib.r_state(self._z)
        z = {k: self._z[i] for i, k in enumerate(ZUSTAND)}
        for k in ("phase", "leg", "mode", "swCount"):
            z[k] = int(z[k])
        z["info"] = self.lib.r_info().decode("latin-1")
        z["phaseName"] = self.lib.r_phase_name(z["phase"]).decode("latin-1")
        return z

    def wechsel(self, i):
        why = self.lib.r_wechsel(i, self._w).decode("latin-1")
        return {"leg": int(self._w[0]), "t": self._w[1], "odo": self._w[2], "why": why}
