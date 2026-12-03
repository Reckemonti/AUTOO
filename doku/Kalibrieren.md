# Boden kalibrieren und Nachlernen – Anleitung

Das Auto fährt auf jedem Boden anders: Auf glattem Boden rollt es leicht, auf Teppich oder Dreck rutschen die
Räder, und mit leerem Akku sind die Motoren schwächer. Damit es trotzdem sauber fährt, misst es sich selbst aus.

Es gibt zwei Teile:

| | **Kalibrieren** | **Nachlernen** |
|---|---|---|
| Wann | einmal pro Boden, auf Knopfdruck | immer während «Von Hand fahren» und «Flaggen» |
| Was | festes Testprogramm, ca. 40 s | vergleicht laufend «so müsste es fahren» mit «so fährt es laut Karte» |
| Ergebnis | Startwerte für diesen Boden | stellt diese Werte langsam nach (z. B. Wechsel auf Teppich, Akku wird leer) |

---

## 1. Kalibrieren

### Vorbereitung
1. **Akku voll laden.** Mit leerem Akku misst man schwache Motoren, und das stimmt dann nicht mehr, sobald der Akku wieder voll ist.
2. **Auto auf den Boden stellen, auf dem es fahren soll** (z. B. Gang in der Schule). Nicht auf dem Tisch kalibrieren.
3. **Ca. 3 × 3 m frei** um das Auto, in alle Richtungen. Es fährt vor und zurück, Kurven und dreht sich.
4. **Wände in der Nähe** (2–6 m) helfen: Der LiDAR braucht etwas zum Sehen, sonst weiss die Karte nicht, wo das Auto ist.
   Eine offene Halle ohne Wände in der Nähe ist schlecht.
5. App öffnen, oben muss «verbunden» stehen, LiDAR «ok».

### Ablauf
1. Reiter **🕹️ Karte scannen** → Kasten **📏 Boden kalibrieren** öffnen.
2. Namen eingeben, z. B. `Schule Gang` oder `Teppich Zimmer`.
3. **Kalibrieren starten** antippen → Knopf zeigt «Sicher? Nochmals» → nochmals antippen.
4. Finger weg, nur zuschauen. Das Auto macht:
   - langsam anfahren (vorwärts, dann rückwärts) → ab wie viel Prozent es losfährt
   - geradeaus mit 55 %, 70 %, 100 % je vor und zurück → wie schnell es ist und ob es zieht
   - Kurven links und rechts, vor und zurück → wie gut es lenkt
   - auf der Stelle drehen mit 80 % und 100 %
5. Nach ca. 40 s steht es still, unter dem Knopf steht das Ergebnis. Die Werte gelten **sofort** und auch nach dem Neustart.

**Abbrechen:** jederzeit **STOP** (App) oder Taster am Auto. Kommt es einem Hindernis näher als 25 cm, beendet es den Schritt von selbst.

### Ergebnis lesen

| Zeile | Bedeutung | Normal |
|---|---|---|
| fährt ab … % PWM | darunter bewegt sich das Auto nicht; wird die neue «0 %» | 35–55 % |
| Tempo … m/s pro PWM | wie schnell es pro Prozent über der Startschwelle fährt; klein = rutscht oder Motoren schwach | 0.8–1.6 |
| Kurven-Spur … m | wie schwer es lenkt; gross = rutscht in Kurven (echt 0.165 m, Panzerlenkung braucht mehr) | 0.4–1.0 |
| Geradeauslauf … % | Vorschlag: so viel die stärkere Seite bremsen; + = rechts gebremst (zog nach links). Wird NICHT automatisch übernommen, der Regler «Geradeauslauf» von Hand gilt | −15 … +15 % |
| Drehen mit … % | Kraft für Drehen auf der Stelle (Messung). Beim Fahren regelt das Auto das Drehtempo selbst auf 35–100 Grad/s | 80 oder 100 % |
| Hinweis: … | etwas war nicht messbar, der alte Wert bleibt | – |

### Wann neu kalibrieren?
- anderer Boden (Teppich ↔ Fliesen ↔ Holz), oder der Boden ist viel dreckiger/sauberer
- nach Umbauten am Auto (Räder, Motoren, Gewicht, anderer Akku)
- wenn das Auto deutlich anders fährt als sonst

### Boden wechseln ohne neu zu kalibrieren
Unten im Kasten den gespeicherten Boden auswählen → **Diesen Boden verwenden**.
«Standardwerte» = die Werte aus `einstellungen.h` (ohne Kalibrierung).

---

## 2. Nachlernen während der Fahrt (nur Vorschlag)

Seit 03.12. ist der Haken **«Während der Fahrt messen»** standardmässig **aus**. Ist er an, vergleicht das Auto bei
ruhiger Fahrt die PWM mit der Bewegung, die der LiDAR misst, und zeigt einen **Vorschlag** (Tempo, Kurven-Spur, beim
Fahren von Hand auch Geradeauslauf). Während der Fahrt wird **nichts** umgestellt – das hatte das Fahrverhalten
verschlechtert.

- **Gelerntes im Boden speichern** (zweimal tippen): übernimmt den Vorschlag und schreibt ihn in den aktiven Boden.
- Haken weg = keine Vorschläge mehr.

### Was das Auto beim Flaggen-Abfahren immer selber regelt (ohne Haken)
- **Tempo:** misst mit dem LiDAR, wie schnell es wirklich fährt, und gibt weniger/mehr Kraft, bis das eingestellte
  Tempo stimmt (die echten Fahrten zeigten: bei wenig Kraft war es 2–3 mal schneller als gedacht).
- **Drehen auf der Stelle:** 35–100 Grad pro Sekunde (vorher bis 350). Gilt auch für «Standort prüfen» (4 Umdrehungen).
- **Steckt fest ohne Hindernis:** etwas mehr Kraft statt rückwärts.
- **Hindernis:** was der LiDAR sieht, plant er 60 s lang mit ein und sucht einen anderen Weg; er gibt nicht auf.
- **Weg:** möglichst mittig zwischen den Wänden.

---

## 3. Wenn es trotzdem schlecht fährt

| Problem | Ursache | Abhilfe |
|---|---|---|
| Kalibrieren: «Anfahren nicht erkannt» | Auto bewegt sich bis 95 % nicht, oder LiDAR sieht keine Wände | Akku? Räder frei? Näher an Wände |
| Kalibrieren: «Kurven nicht messbar» | Platz zu klein, Schritte wurden abgebrochen | mehr Platz, nochmals |
| fährt ab 60 % oder mehr | Boden sehr rutschig/dreckig oder Akku schwach | Akku laden, Räder putzen; 60 % ist auf Dreck möglich |
| Werte springen bei jeder Kalibrierung stark | Karte ortet schlecht (wenig Wände, viele Leute) | anderer Ort, Leute weg |
| zieht trotz Kalibrierung zur Seite | ein Motor setzt bei wenig Strom aus (zwei Motoren parallel pro Seite) | Tempo höher; Kabel/Motor prüfen (`doku/Motoren_pruefen.md`) |
| pendelt hin und her bei Flaggen | Kurven-Spur zu klein | neu kalibrieren; oder Tempo-Regler kleiner |
| Vorschlag sieht falsch aus | z. B. Auto wurde von Hand geschoben | nicht speichern, Haken weg |

**Grenzen (ehrlich):** Treppen und Kanten nach unten sieht der LiDAR nicht. Näher als 15 cm misst er nichts. Glas
und sehr dunkle Flächen sind schwierig. Die Lage kommt nur 10 × pro Sekunde, auf sehr rutschigem Boden kann das Auto
deshalb etwas pendeln. Immer in der Nähe bleiben, STOP griffbereit.

---

## Für Fehlersuche: Daten schicken
Reiter **⚙️ Update** → **⬆️ Fahrten hochladen**. Jede Kalibrierung und jede Fahrt ist als CSV dabei
(`…_kalib.csv`, `…_hand.csv`, `…_flaggen.csv`). Claude holt sie mit `python arbeit/auswertung/auswertung.py --holen`.
Gespeicherte Böden auf dem Pi: `~/Auto2026_Pi/kalib/<boden>.json`.
