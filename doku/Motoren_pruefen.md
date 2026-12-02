# Auto fährt nicht: Motoren prüfen

Auto **aufbocken** (Räder frei), bevor ihr testet.

## 1. Programm-Meldung ansehen

```
journalctl -u auto2026 -n 40 | grep -i -E "motor|lgpio|attrappe|fehler|error"
```

- `Motoren: lgpio ok` → Software in Ordnung, weiter bei 3.
- `ACHTUNG ... ATTRAPPE` → `sudo apt install -y python3-lgpio && sudo systemctl restart auto2026`
- `Permission denied` / `gpio` → `sudo reboot` (Gruppe `gpio` gilt erst nach Neustart)

## 2. Was in der App drücken?

- **Motortest** (Reiter «Wettbewerb», **zweimal** tippen): links vor, links zurück, rechts vor, rechts zurück, je ca. 1 s.
- **Start** fährt nur, wenn LiDAR «ok» ist. Nach Start 3 s Countdown.
- **Von Hand fahren** (Reiter «Karte scannen»): erst **«Von Hand fahren»** drücken, dann Joystick. Unter 30 cm vor einem Hindernis fährt es nicht vorwärts.

## 3. Direkter Test ohne Programm

Programm anhalten und linke Seite 2 s mit voller Kraft vorwärts:

```
sudo systemctl stop auto2026
python3 -c "import lgpio,time;h=lgpio.gpiochip_open(0);[lgpio.gpio_claim_output(h,p,0) for p in (12,13,18,19)];lgpio.gpio_write(h,12,1);time.sleep(2);lgpio.gpio_write(h,12,0);lgpio.gpio_write(h,18,1);time.sleep(2);lgpio.gpio_write(h,18,0);print('fertig')"
sudo systemctl start auto2026
```

Erst muss die **linke**, dann die **rechte** Seite 2 s drehen.

- **Dreht** → Hardware ok, Problem im Programm/Bedienung → Nico melden.
- **Dreht nicht** → Verdrahtung/Strom, siehe 4.

## 4. Hardware (häufigste Ursachen)

| Prüfen | Soll |
|---|---|
| **Motorstrom am L298N** | 12-V-Akku an **+12V** und **GND** der L298N-Schraubklemme, Akku geladen, Schalter ein |
| **Gemeinsames GND** | GND vom L298N **auch** an den Pi (Stift 34). Ohne das geht nichts! |
| **ENA / ENB** | Jumper (Steckbrücken) auf ENA und ENB **gesteckt** |
| **Signalkabel** | IN1 → Stift 32, IN2 → Stift 33, IN3 → Stift 12, IN4 → Stift 35 (Stift-Nummer, nicht GPIO-Nummer!) |
| **Motorkabel** | an OUT1/OUT2 (links) und OUT3/OUT4 (rechts), Schrauben fest |
| **LED auf dem L298N** | leuchtet, wenn Strom da ist |

Mit Multimeter: während Test 3 an OUT1/OUT2 muss etwa die Akkuspannung (ca. 10–12 V) messbar sein.

## 5. An Nico schicken

- Ausgabe von Schritt 1
- Was bei Schritt 3 passiert ist
- Foto der Verdrahtung am L298N und am Pi

## 6. Motoren zucken beim Aufstarten

Beim Einschalten sind die Pi-Pins kurz «offen», bis das Programm läuft; der L298N sieht dann Zufallssignale.
`installieren.sh` trägt deshalb in `/boot/firmware/config.txt` ein, dass die 4 Motor-Pins sofort auf AUS gehen:

```
gpio=12,13,18,19=op,dl
```

Hilft das nicht ganz: je einen **10-kΩ-Widerstand** von IN1, IN2, IN3, IN4 nach GND (am L298N).

## 7. Auto zieht beim Geradeausfahren zur Seite

In der App, Reiter «Karte scannen»: Regler **Geradeauslauf**.
Zieht das Auto nach **links** → Regler nach **rechts** (+), zieht es nach rechts → nach links (−).
Start: +10 %. Der Wert wird auf dem Pi gespeichert (`trim.txt`) und gilt für alle Fahrarten (nicht für den Motortest).
Einstellen: von Hand mit Joystick ganz gerade nach vorne fahren, Regler verschieben, bis das Auto gerade fährt.
