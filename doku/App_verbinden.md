# App öffnen: Handy oder Laptop mit dem Pi verbinden

Die «App» ist eine Webseite, die der Pi selbst anbietet (Port **8080**).
Jedes Gerät mit Browser geht: iPhone, Android, Laptop.
Bedingung: **Pi und Gerät sind im gleichen WLAN.**

## 1. So geht es normal

1. **Hotspot einschalten** (Romans iPhone): Einstellungen > Persönlicher Hotspot >
   «Zugriff für andere erlauben» **ein**, **«Kompatibilität maximieren» ein**.
   **Diese Seite offen lassen**, sonst schaltet das iPhone den Hotspot nach einer Weile aus.
2. **Pi einschalten**, 1–2 Minuten warten. Er verbindet sich von selbst mit dem Hotspot.
   Oben auf dem iPhone steht dann «1 Verbindung» (bzw. 2 mit Handy/Laptop).
3. **Gerät mit dem Hotspot verbinden** (WLAN «IPhone von Roman»).
   Romans iPhone selbst ist schon drin.
4. **Adresse des Pi** herausfinden. Am Pi (Bildschirm + Tastatur oder SSH):

   ```
   hostname -I
   ```

   Zeigt z. B. `172.20.10.9`.
5. Im Browser **genau so** eintippen (mit `http://` und `:8080`):

   ```
   http://172.20.10.9:8080
   ```

   Auf iPhone und Laptop geht oft auch `http://auto2026.local:8080`, auf Android meist nicht.

## 1b. Anderer Hotspot, IP unbekannt (Laptop)

Hat sich das Netz geändert (anderer Hotspot), ist die IP anders. Am einfachsten am Laptop im Browser:

```
http://auto2026.local:8080
```

Geht das nicht, in PowerShell:

```
ping -4 auto2026.local
```

Die Antwort zeigt die IP (`Antwort von 192.168.x.y`). Sonst `ipconfig` (eigene IP, die ersten drei Zahlen merken)
und `arp -a`: der Eintrag mit den gleichen ersten drei Zahlen (nicht `.1`, nicht `.255`) ist meist der Pi.

## 2. Laptop (empfohlen zum Testen)

1. Laptop mit WLAN «IPhone von Roman» verbinden.
2. Browser (Chrome, Edge, Firefox): `http://172.20.10.9:8080` (Zahl aus `hostname -I`).
3. Für Befehle auf dem Pi vom Laptop aus (Windows: PowerShell):

   ```
   ssh <Benutzer>@172.20.10.9
   ```

## 3. Wenn es nicht klappt

Immer **zuerst am Pi** prüfen, dann am Gerät.

### Schritt A: Läuft das Programm?

```
systemctl status auto2026
```

Muss **active (running)** zeigen (Ende mit `q`). Dann:

```
curl -s http://localhost:8080 | head -3
```

Muss HTML zeigen (`<!doctype html>`). **Kommt nichts:** das Programm läuft nicht richtig →

```
journalctl -u auto2026 -n 80
```

Foto davon an Nico. Neu starten: `sudo systemctl restart auto2026`.

### Schritt B: Hört der Pi auf das Netz?

```
sudo ss -tlnp | grep 8080
```

Muss `0.0.0.0:8080` zeigen. Und `hostname -I` muss eine Adresse `172.20.10.x` zeigen.
Zeigt es keine: Pi ist nicht im Hotspot →

```
sudo nmcli device wifi connect "IPhone von Roman" password "<Passwort>"
```

(Name genau wie auf dem iPhone unter Einstellungen > Allgemein > Info > Name.)

### Schritt C: Was sagt der Browser?

| Meldung | Bedeutung | Was tun |
|---|---|---|
| **Verbindung verweigert** (`ERR_CONNECTION_REFUSED`) | Gerät erreicht den Pi, aber die App läuft nicht | Schritt A |
| **Zeitüberschreitung** / lädt ewig (`ERR_CONNECTION_TIMED_OUT`) | Gerät erreicht den Pi nicht | Gerät im falschen WLAN, falsche IP, Hotspot aus → Punkte unten |
| **Server nicht gefunden** bei `auto2026.local` | Name wird nicht aufgelöst | IP-Adresse statt `auto2026.local` nehmen |
| Seite kommt, aber LiDAR «KEINE DATEN» | App läuft, LiDAR fehlt | LiDAR per USB-Adapter an den Pi, `ls /dev/ttyUSB*` muss `/dev/ttyUSB0` zeigen |

### Schritt D: Am Gerät

- **Richtiges WLAN?** Gerät muss mit «IPhone von Roman» verbunden sein. Hotspot-Seite auf dem iPhone offen lassen.
- **IP neu prüfen:** nach jedem Neustart kann sie anders sein (`hostname -I`).
- **Android:**
  - Meldung «WLAN ohne Internet» → **«Verbunden bleiben»** wählen.
  - **Mobile Daten ausschalten**, sonst schickt Android die Anfrage übers Handynetz.
  - Chrome: Einstellungen > Datenschutz > **«Immer sichere Verbindungen verwenden» aus**, oder Firefox nehmen.
  - «Privates DNS» und VPN aus.
- **iPhone:** «Privat-Relay» und VPN aus. Am besten Safari.
- **Gegentest:** gleiche Adresse auf einem anderen Gerät (Laptop oder Romans iPhone). Geht es dort, liegt es nur am ersten Gerät.

### Notlösung: eigenes WLAN vom Pi

Geht mit dem Hotspot gar nichts, macht der Pi sein eigenes WLAN:

```
cd ~/Auto2026_Pi && bash installieren.sh hotspot
```

Dann Gerät mit WLAN **«Auto2026»** verbinden (Passwort `auto2026go`) und `http://10.42.0.1:8080` öffnen.
Achtung: der Pi hat dann kein Internet mehr (kein `git pull`).

## 4. Was an Nico schicken, wenn es nicht geht

- Foto von `systemctl status auto2026` und `journalctl -u auto2026 -n 80`
- Ausgabe von `hostname -I` und `sudo ss -tlnp | grep 8080`
- Screenshot der Browser-Meldung, welches Gerät (iPhone / Android / Laptop)

## 5. Update, Neustart, weiteres WLAN (in der App)

Ganz unten in der App: **«System: Update, Neustart, WLAN»** antippen.

- **Update holen + Neustart** (zweimal tippen): holt die neuste Version von GitHub und startet den Pi neu, wenn es etwas Neues gab. Der Pi braucht dafür Internet (Hotspot). Nach ca. 1 Minute die App neu laden.
- **Pi neu starten** (zweimal tippen).
- **WLAN hinzufügen**: Name und Passwort eintippen, «WLAN speichern». Der Pi merkt es sich und verbindet sich damit, wenn der aktuelle Hotspot nicht da ist. «Gespeicherte WLANs» zeigt alle, ● = gerade verbunden.

Alles nur im Stand (nach STOP), nicht während einer Fahrt oder dem Motortest.

**Einmalig nötig, wenn der Ordner per USB-Stick kopiert wurde** (kein Git-Ordner):

```
mv ~/Auto2026_Pi ~/Auto2026_Pi_alt && git clone https://github.com/Reckemonti/AUTOO ~/Auto2026_Pi
cd ~/Auto2026_Pi && bash installieren.sh && sudo reboot
```
