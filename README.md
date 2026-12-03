# Auto 2026 – LiDAR-Auto mit Raspberry Pi

Programm für das selbst gebaute LiDAR-Auto (Raspberry Pi 4 B, RPLIDAR A3, L298N).
Wettbewerb: Freitag 04.12.2026, 14:00.

## Auf den Pi holen (statt USB-Stick)

Pi ist im Internet (iPhone-Hotspot), dann:

```
sudo apt install -y git
git clone https://github.com/Reckemonti/AUTOO ~/Auto2026_Pi
cd ~/Auto2026_Pi
bash installieren.sh
sudo reboot
```

## App öffnen

Gerät (Handy oder Laptop) mit dem Hotspot «IPhone von Roman» verbinden, am Pi `hostname -I`,
dann im Browser `http://172.20.10.x:8080`.
**Klappt es nicht: [doku/App_verbinden.md](doku/App_verbinden.md)** (Schritt für Schritt mit Fehlersuche).

## Boden kalibrieren

App → Reiter **🕹️ Karte scannen** → Kasten **📏 Boden kalibrieren**: Namen eingeben (z. B. «Schule Gang»),
zweimal auf **Kalibrieren starten** tippen. Das Auto fährt ca. 40 s ein Testprogramm (langsam anfahren,
geradeaus 55/70/100 % vor und zurück, Kurven, auf der Stelle drehen) und misst mit dem LiDAR, wie es auf diesem
Boden wirklich fährt. Braucht ca. 3 × 3 m frei; vor Hindernissen bricht es den Schritt ab.
Ergebnis: ab welcher PWM es fährt (u0), Tempo pro PWM (kV), Kurven-Spur, Geradeauslauf (Trim), Dreh-PWM.
Die Werte gelten sofort für «Von Hand fahren» und «Flaggen» und bleiben nach dem Neustart aktiv
(`kalib/<boden>.json`). Unter dem Knopf lässt sich ein anderer gespeicherter Boden oder «Standardwerte» wählen.
Während der Fahrt lernt das Auto selbst nach (Tempo, Kurven, Geradeauslauf; Haken im selben Kasten).
**Ausführliche Anleitung: [doku/Kalibrieren.md](doku/Kalibrieren.md)**.

## Karte verbessern

App → Reiter **Karte** → **📍 Karte verbessern: Ziel antippen**, dann auf die Karte tippen (im weissen, bekannten Bereich).
Das Auto fährt dorthin, hält alle 10 m an und dreht sich einmal rundum (scannt), am Ziel nochmals, dann wird die Karte
gespeichert. Eingetragen wird nur, wenn die Ortung sicher passt (Passung ≥ 40 %). Füllt Lücken, wo der LiDAR beim
ersten Scannen kein Echo bekam (weit weg, dunkel, Glas).

## Fahrtenschreiber

Jede Fahrt (Karte scannen, Flaggen, Standort prüfen, Motortest, Wettbewerb) wird automatisch als CSV-Datei
gespeichert: 50 Zeilen pro Sekunde mit Zeit, PWM links/rechts, Lage aus der Karte (x, y, Richtung), Abstand vorne
und Info. Herunterladen: App → Reiter **⚙️ Update** → Kasten **Fahrtenschreiber** → Datei antippen.
Auf dem Pi liegen sie in `fahrten/schreiber/` (die neusten 40 bleiben).

**Hochladen statt herunterladen:** Knopf **⬆️ Fahrten hochladen** schickt alle Aufzeichnungen in den Branch
[`fahrten`](https://github.com/Reckemonti/AUTOO/tree/fahrten/fahrten). Einmalig vorher: **Schlüssel für GitHub**
drücken und den angezeigten Schlüssel unter *Settings → Deploy keys → Add deploy key* mit **Allow write access**
eintragen. Der private Schlüssel bleibt auf dem Pi (`~/.ssh/auto2026_fahrten`), nie im Repo.

## Neue Version holen

```
cd ~/Auto2026_Pi && git pull && sudo systemctl restart auto2026
```

Wurde `einstellungen.h` auf dem Pi geändert und `git pull` meldet einen Konflikt:
`git stash && git pull && git stash pop`.

## Doku (Ordner `doku/`)

| Datei | Inhalt |
|---|---|
| `Kalibrieren.md` | Boden kalibrieren und Nachlernen: Vorbereitung, Ablauf, Werte lesen, Fehlersuche |
| `Motoren_pruefen.md` | Auto fährt nicht: Software, direkter Motortest, Verdrahtung |
| `App_verbinden.md` | Handy/Laptop mit der App verbinden, was tun wenn es nicht klappt |
| `Pi_einrichten.pdf` | Pi einrichten, Schritt für Schritt |
| `KI_Info_Pi_Einrichten.md` / `.pdf` | Infos für eine KI, die beim Einrichten hilft (als Ganzes in den Chat geben) |
| `Auto2026_Anleitung_v5.pdf` | Inbetriebnahme, Wettbewerb, Karte scannen, Flaggen |
| `Auto2026_v5_Pi_Anschlussplan.pdf` / `.png` | Verdrahtung |
| `Auto2026_Simulation_v5.html` | Simulation im Browser |

## Programm

| Datei | Inhalt |
|---|---|
| `auto2026.py` | Hauptprogramm, Webserver Port 8080 (Handy-App) |
| `einstellungen.h` | alle Einstellungen |
| `regler.h`, `regler_lib.cpp`, `regler_py.py` | Fahrregler (C++, wird automatisch übersetzt) |
| `lidar_a3.py` | Treiber RPLIDAR A3 |
| `hardware.py` | Motoren und Taster (lgpio) |
| `karte.py`, `navi.py` | Karte scannen und Flaggen abfahren |
| `anzeige.html` | Handy-App |
| `installieren.sh` | installiert alles, Autostart-Dienst `auto2026` |

Fehler bitte mit der Ausgabe von `journalctl -u auto2026 -n 80` an Nico.
