#!/bin/bash
# Auto 2026 - Raspberry Pi 4: einmal installieren.  Aufruf im Ordner Auto2026_Pi:  bash installieren.sh
# - installiert die noetigen Pakete (g++, numpy, pyserial, lgpio)
# - erlaubt dem Benutzer den Zugriff auf USB-Schnittstelle und GPIO
# - baut den Regler und richtet den Autostart ein (Dienst auto2026: startet beim Einschalten von selbst)
# - Standard-WLAN: Hotspot «IPhone von Roman» (Passwort wird beim Installieren abgefragt, steht nirgends in den Dateien)
# Optional:  bash installieren.sh hotspot   -> der Pi macht sein eigenes WLAN «Auto2026» (Passwort auto2026go)
set -e
cd "$(dirname "$0")"
ORDNER="$(pwd)"
BENUTZER="$(whoami)"

echo "== Pakete installieren =="
sudo apt-get update
sudo apt-get install -y g++ python3-numpy python3-serial python3-lgpio python3-pil

echo "== Rechte: USB-Schnittstelle (dialout) und GPIO (gpio) =="
sudo usermod -aG dialout,gpio "$BENUTZER"

echo "== Regler uebersetzen und kurz pruefen =="
python3 -c "import regler_py; r = regler_py.Regler(); print('Regler ok, Etappen:', len(r.route))"

echo "== Autostart einrichten =="
sudo tee /etc/systemd/system/auto2026.service > /dev/null <<EOF
[Unit]
Description=Auto 2026 (LiDAR-Fahrzeug)
After=network.target

[Service]
User=$BENUTZER
WorkingDirectory=$ORDNER
ExecStart=/usr/bin/python3 $ORDNER/auto2026.py
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable auto2026

echo "== Motor-Pins beim Aufstarten auf AUS (gegen Zucken der Motoren) =="
CFG=/boot/firmware/config.txt; [ -f "$CFG" ] || CFG=/boot/config.txt
if ! grep -q "^gpio=12,13,18,19=op,dl" "$CFG"; then
  printf '\n# Auto 2026: L298N-Eingaenge gleich beim Einschalten auf 0 (Motoren zucken sonst)\ngpio=12,13,18,19=op,dl\n' | sudo tee -a "$CFG" > /dev/null
  echo "  in $CFG eingetragen (wirkt nach dem Neustart)"
else
  echo "  schon eingetragen"
fi

echo "== Standard-WLAN: iPhone-Hotspot =="
HOTSPOT_NAME="IPhone von Roman"
# gleiche Schreibweise wie das iPhone sie sendet (z. B. «iPhone» statt «IPhone») suchen
sudo nmcli device wifi rescan 2>/dev/null || true
GEFUNDEN="$(nmcli -t -f SSID device wifi list 2>/dev/null | grep -ix "$HOTSPOT_NAME" | head -n1 || true)"
[ -n "$GEFUNDEN" ] && HOTSPOT_NAME="$GEFUNDEN"
read -r -s -p "Passwort fuer den Hotspot «$HOTSPOT_NAME» (leer = ueberspringen): " HOTSPOT_PW < /dev/tty || HOTSPOT_PW=""
echo
if [ -n "$HOTSPOT_PW" ]; then
  sudo nmcli connection delete auto2026-iphone > /dev/null 2>&1 || true
  sudo nmcli connection add type wifi ifname wlan0 con-name auto2026-iphone ssid "$HOTSPOT_NAME" \
       wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$HOTSPOT_PW" \
       connection.autoconnect yes connection.autoconnect-priority 50 > /dev/null
  echo "Gespeichert: der Pi verbindet sich ab jetzt zuerst mit «$HOTSPOT_NAME»."
  [ -z "$GEFUNDEN" ] && echo "Hinweis: Hotspot gerade nicht sichtbar. Name muss genau stimmen (iPhone: Einstellungen > Allgemein > Info > Name)."
else
  echo "uebersprungen (spaeter nochmals: bash installieren.sh)"
fi

if [ "$1" = "hotspot" ]; then
  echo "== eigenes WLAN Auto2026 =="
  sudo nmcli device wifi hotspot ifname wlan0 ssid Auto2026 password auto2026go
  sudo nmcli connection modify Hotspot connection.autoconnect yes connection.autoconnect-priority 100
  echo "WLAN «Auto2026», Passwort auto2026go. Anzeige im Handy: http://10.42.0.1:8080"
fi

echo
echo "Fertig. Jetzt einmal neu starten:  sudo reboot"
echo "Danach laeuft das Programm von selbst. Anzeige im Browser: http://$(hostname).local:8080  oder  http://<IP des Pi>:8080"
echo "Meldungen ansehen:  journalctl -u auto2026 -f"
