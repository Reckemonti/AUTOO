---
title: "Auto 2026 – Infos für deine KI"
subtitle: "Diese Datei als Ganzes in den KI-Chat geben (ChatGPT, Gemini …), dann Fragen stellen"
---

# Auftrag an die KI

Du hilfst beim **Einrichten eines Raspberry Pi 4 B (2 GB)** für ein selbst gebautes LiDAR-Fahrzeug (Schulwettbewerb, **Freitag 04.12.2026, 14:00**). Das Programm ist fertig und am PC getestet (ohne echte Hardware). Deine Aufgabe ist nur: **Einrichten, Inbetriebnahme, Fehlersuche**. Antworte einfach, Schritt für Schritt, mit genauen Befehlen.

Regeln für dich:

- **Keine Regelwerte, keine Strecke (`ROUTE`) und nicht `LIDAR_WINKEL` ändern.** Sie sind in einer Simulation getestet.
- Erlaubt zu ändern (in `einstellungen.h`): `INVERT_L`, `INVERT_R`, `MOTOR_PWM_MAX`, `U0`, `HAND_PWM_MAX`, `HAND_DREH`, `NAV_TEMPO`, `NAV_DREH_PWM`, `STOP_ABSTAND`. Danach immer `sudo systemctl restart auto2026`.
- Python-Dateien nicht umschreiben. Sieht etwas nach einem Programmfehler aus: Ausgabe von `journalctl -u auto2026 -n 80` sammeln, der Entwickler (Nico, mit Claude) korrigiert es.
- Keine zusätzlichen Pakete mit `pip` installieren, kein `sudo pip`. Alles Nötige installiert `installieren.sh` über `apt`.
- Bei jedem Problem zuerst nach der **genauen Fehlermeldung** oder einem Foto vom Bildschirm fragen.

# Hardware

| Teil | Anschluss |
|---|---|
| Raspberry Pi 4 B 2 GB | Strom über USB-C von einem **5-V-Wandler mit mind. 5 A** (12 V → 5 V). Der LM2596 reicht **nicht**. |
| RPLIDAR A3 | über seinen **USB-Adapter** an einen USB-Port des Pi → erscheint als `/dev/ttyUSB0` |
| L298N Motortreiber | IN1 → GPIO 12 (Stift 32), IN2 → GPIO 13 (Stift 33), IN3 → GPIO 18 (Stift 12), IN4 → GPIO 19 (Stift 35), GND → Stift 34. ENA/ENB-Jumper gesteckt lassen. |
| Start/Stop-Taster (optional) | zwischen GPIO 17 (Stift 11) und GND (Stift 9) |
| Bildschirm | Micro-HDMI (Buchse direkt neben USB-C) |

Einbau LiDAR: die 0°-Richtung des A3 zeigt **nach rechts**, das Kabel geht links hinaus. Im Programm schon eingetragen (`LIDAR_WINKEL = -90`).

# Netz

- **Standard-WLAN: Hotspot von Romans iPhone, Name «IPhone von Roman»** (genaue Schreibweise auf dem iPhone unter Einstellungen > Allgemein > Info > Name prüfen, meist «iPhone» mit kleinem i). Das Passwort steht in keiner Datei, Roman kennt es.
- iPhone: Einstellungen > Persönlicher Hotspot > «Zugriff für andere erlauben» **ein**, **«Kompatibilität maximieren» ein**, Seite offen lassen.
- Im iPhone-Hotspot hat der Pi eine Adresse `172.20.10.x` (`hostname -I` zeigt sie).
- Handy-App: auf dem iPhone in Safari **`http://auto2026.local:8080`** oder `http://172.20.10.x:8080`.
- Notlösung ohne iPhone: `bash installieren.sh hotspot` → Pi macht eigenes WLAN «Auto2026», Passwort `auto2026go`, App unter `http://10.42.0.1:8080`.

# Einrichten (Kurzfassung, Details in `Pi_einrichten.pdf`)

1. **Pi Imager** am PC: Gerät Raspberry Pi 4, **Raspberry Pi OS Lite (64-bit)**. Im Zahnrad-Menü: Hostname `auto2026`, Benutzer `auto` + Passwort, WLAN = iPhone-Hotspot (Land `CH`), Zeitzone `Europe/Zurich`, **Tastatur `ch`**, SSH ein.
2. Am PC `Auto2026_v5_Pi.zip` entpacken, Ordner **`Auto2026_Pi`** oben auf einen USB-Stick.
3. Pi mit Bildschirm, Tastatur, Stick starten, anmelden, dann:

```
lsblk
sudo mount /dev/sda1 /mnt
cp -r /mnt/Auto2026_Pi ~/
sudo umount /mnt
```

4. Internet prüfen: `hostname -I` zeigt `172.20.10.x`. Sonst: `sudo nmcli device wifi connect "iPhone von Roman" password "<Passwort>"`.
5. Installieren:

```
cd ~/Auto2026_Pi
bash installieren.sh
sudo reboot
```

`installieren.sh` macht: `apt install g++ python3-numpy python3-serial python3-lgpio python3-pil`, Benutzer in Gruppen `dialout` und `gpio`, übersetzt den Regler (C++ → `regler_lib.so`), richtet den Dienst **`auto2026`** (systemd, Autostart) ein und fragt das Hotspot-Passwort ab (unsichtbare Eingabe, Enter = überspringen).

# Programm (Ordner `~/Auto2026_Pi`)

| Datei | Inhalt |
|---|---|
| `auto2026.py` | Hauptprogramm, Webserver Port 8080, Modi Wettbewerb / Von Hand / Flaggen |
| `einstellungen.h` | alle Einstellungen (wird auch vom C++-Regler gelesen) |
| `regler.h`, `regler_lib.cpp`, `regler_py.py` | Fahrregler (gleich wie ESP32-Programm v4), wird beim Start automatisch mit g++ übersetzt |
| `lidar_a3.py` | Treiber RPLIDAR A3 (USB, 256000 Baud) |
| `hardware.py` | Motoren (lgpio, Software-PWM 1 kHz), Taster |
| `karte.py`, `navi.py` | Karte scannen (SLAM) und Flaggen abfahren (Wegplanung) |
| `anzeige.html` | Handy-App |
| `fahrten/` | Protokoll und Karte jeder Fahrt |

# Inbetriebnahme (Auto aufgebockt, Räder frei)

1. App öffnen, unter «LiDAR» muss **ok, ca. 10 Hz** stehen.
2. Schachtel 30 cm **vor** das Auto: «Abstand vorne» ≈ 0,30 m. Dann **links** daneben: «links» wird kleiner. Stimmt das nicht: melden, nicht selber `LIDAR_WINKEL` ändern.
3. Reiter «Wettbewerb» → **Motortest** (zweimal tippen): links vor, links zurück, rechts vor, rechts zurück. Falsch herum → `INVERT_L` / `INVERT_R = 1`.
4. `vcgencmd get_throttled` muss `0x0` sein (sonst Strom zu schwach).
5. Probefahrt im Reiter Wettbewerb → **Start**. Danach das **Fahrtprotokoll** aus der App an Nico schicken.

# Nützliche Befehle

| Befehl | Was |
|---|---|
| `journalctl -u auto2026 -f` | Meldungen live |
| `journalctl -u auto2026 -n 80` | letzte 80 Meldungen (bei Fehlern schicken) |
| `sudo systemctl restart auto2026` | neu starten (nach Änderung in `einstellungen.h`) |
| `sudo systemctl stop auto2026` | anhalten, z. B. um von Hand zu starten |
| `cd ~/Auto2026_Pi && python3 auto2026.py` | von Hand starten; Befehle eintippen: `sensor`, `mot`, `go`, `stop`, `log` |
| `ls /dev/ttyUSB*` | LiDAR-Adapter erkannt? (`/dev/ttyUSB0`) |
| `hostname -I` | IP-Adresse des Pi |
| `nmcli connection show` | gespeicherte WLANs |
| `vcgencmd get_throttled` | `0x0` = Strom gut |

# Häufige Probleme

| Problem | Lösung |
|---|---|
| `apt` findet nichts / keine Verbindung | Pi nicht im Internet: Hotspot an? `hostname -I`; Name genau wie auf dem iPhone |
| `mount: ... does not exist` | `lsblk` ansehen, richtigen Namen nehmen (z. B. `/dev/sdb1`) |
| Stick wird nicht eingebunden (exFAT/NTFS) | Stick am PC als **FAT32** formatieren und nochmals kopieren |
| `Permission denied` bei `/dev/ttyUSB0` oder GPIO | nach `installieren.sh` wurde nicht neu gestartet: `sudo reboot` |
| App-Seite lädt nicht | `systemctl status auto2026`; `journalctl -u auto2026 -n 80`; IP statt `.local` |
| LiDAR: KEINE DATEN | USB-Kabel, `ls /dev/ttyUSB*`, dreht der A3? Strom |
| Pi startet neu, sobald Motoren laufen | Strom: 5-A-Wandler, Akku laden, gemeinsames GND |
| Tastatur vertippt (y/z, Sonderzeichen) | `sudo raspi-config` → Localisation Options → Keyboard → Schweizer Layout |
