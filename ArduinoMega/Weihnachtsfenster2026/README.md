# Weihnachtsfenster 2026

Eigenstaendiger Sketch fuer **Arduino Mega 2560**, zwei **TMC5160** mit
internem Rampengenerator und **TMCStepper 0.7.3**. Kein Adafruit-MotorShield,
keine STEP/DIR-Pulse. Die vertikale Achse heisst im gesamten Projekt **Z**
(entspricht dem im Auftrag ebenfalls genannten Y).

## Arduino IDE und Verkabelung

`Weihnachtsfenster2026.ino` in diesem Ordner oeffnen. Die Arduino IDE zeigt
`Config.h` und `Motion.h` als weitere Tabs. Board **Arduino Mega or Mega 2560**,
Prozessor **ATmega2560** waehlen und **TMCStepper** im Bibliotheksverwalter
installieren. Alle mechanischen Einstellungen stehen direkt in `Config.h`.

| Funktion | Mega-Pin |
| --- | --- |
| SPI MISO / MOSI / SCK | 50 / 51 / 52 (alternativ ICSP) |
| Hardware-SS (als Ausgang reserviert) | 53 |
| TMC5160 CS X / Z | 49 / 48 |
| Joystick hoch / runter / rechts / links | 27 / 28 / 29 / 30 |
| Oberer Z-Referenztaster | 31 |
| Magnetrelais | 23 |
| Gemeinsames Relais fuer beide Schneekugeln | 22 |
| Starttaster / Standby-LED | 11 / 12 |
| Haube 1, PWM A / B | 2 / 3 |
| Haube 2, PWM A / B | 4 / 5 |
| Haube 3, PWM A / B | 6 / 7 |
| Haube 4, PWM A / B | 8 / 9 |

Taster gegen GND, interne Pull-ups. Relaispolaritaet ist konfigurierbar.
Lichtkanaele brauchen geeignete MOSFET-/LED-Treiber; Magnet und Relais geeignete
Leistungsstufen mit Freilaufbeschaltung. Keine Last direkt am Mega betreiben.
Gemeinsame Masse, Motorversorgung und Logikpegel passend zum **konkreten Modul**
verdrahten; nicht jedes Modul erlaubt 5-V-SPI. **SD_MODE muss physisch LOW sein**,
ebenso SPI-Modus nach Moduldokumentation einstellen. STEP/DIR bleiben unbenutzt.
DRV_ENN muss nach Moduldokumentation aktiviert sein; der Sketch schaltet den
Chopper ueber SPI (`toff`) ein/aus. Ein Modul muss den internen Rampenmodus und
einen passenden internen/externen Takt unterstuetzen.

## Ablauf

| Zustand / Phase | Verhalten |
| --- | --- |
| Start / Referenzfahrt | Z zuerst nach oben: ggf. Taster freifahren, schnelle Suche, Rueckfahrt, langsame Suche, Nullpunkt. Dann Z auf sichere Hoehe und X zum linken StallGuard-Anschlag, nullen und zurueckfahren. |
| Parken | Ohne Magnet zuerst Z hoch, X zur konfigurierten Parkhaube, Z bis zum mechanisch entlasteten Aufsetzpunkt. |
| Standby | Licht und Magnet aus, Motorstrom aus, beide Schneekugeln an, LED dauerhaft an. Nur ein neuer Druck auf Start aktiviert den Kran. |
| Aktivierung | Schneekugeln aus, Motorstrom an, Haken auf sichere Hoehe. Joystick zuerst loslassen. |
| Freies Bewegen | Joystick bewegt X/Z innerhalb der Grenzen; eine Achse je kleinem Jog-Segment, Z hat Vorrang. X bleibt gesperrt, solange der Haken unterhalb der freien Fahrhoehe ist. |
| Greifen | DOWN an der freien unteren Grenze ist nur innerhalb eines Eisenplatten-X-Fensters erlaubt. X richtet sich exakt auf die Plattenmitte aus, dann geht Z automatisch ganz herunter. |
| Heben / Anzeigen | Magnet an, kurze Anzugszeit, Z automatisch hoch. Nur die zwei PWM-Kanaele der angehobenen Haube gehen nach der konfigurierten Abhebestrecke an. Oben standardmaessig 5 Sekunden warten. |
| Absetzen / Freigeben | Z automatisch zur gleichen Platte zurueck, Licht aus, Magnet aus, Abfallzeit abwarten, Haken ein kleines Stueck hoch. Joystick loslassen, dann wieder frei bedienen. |
| Inaktivitaet | Nach 180000 ms ohne Positionsaenderung im manuellen Betrieb automatisch sicher parken. Ein gehaltenes, blockiertes Joystick-Signal verhindert Standby nicht. Automatik und Referenzfahrt werden nicht unterbrochen. |
| Fehler / Konfigurationssperre | LED blinkt, serielle Meldung. Kein automatischer Neustart und kein Ausschalt-Signal. |

Nach dem Freigeben kann der Haken noch unterhalb der freien Fahrhoehe stehen:
erst mit UP hochfahren, dann ist X wieder freigegeben. Loslassen stoppt einen
bereits begonnenen Jog nicht sofort: hoechstens `JOG_STEPS` Restweg. Gegenlaeufige
Taster derselben Achse heben sich auf. Start wird nur in Standby ausgewertet;
Joystick weckt den Kran nicht. Alle Wartezeiten verwenden `millis()`, ohne
`delay()` oder blockierende Referenzschleifen.

## Unbedingt vor Inbetriebnahme kalibrieren

**Der ausgelieferte Sketch ist gesperrt (`CONFIGURATION_CONFIRMED = false`).**
Die Zahlen in `Config.h` sind nur Beispiele, keine ermittelten Anlagenwerte.
Auch eine erfolgreiche Plausibilitaetspruefung bestaetigt keine reale Geometrie.

1. Anlage ohne Zuschauer und ohne schwebende Haube testen. Haken sichern,
   Not-Aus und mechanische Absturzsicherung bereitstellen. Vor Reset muss die
   Last mechanisch abgestuetzt und der Haken frei sein.
2. Sense-Widerstaende am Modul pruefen, Strom und Polaritaet einstellen.
   Standard 600 mA RMS; der Sketch begrenzt auf 707 mA RMS (ca. 1 A Spitze).
   Haltestrom Z entspricht dem Fahrstrom: die Achse darf nicht ungewollt absinken.
3. Richtungen pruefen: X negativ zum linken Anschlag, Z negativ nach oben.
   Microschritte und Takt muessen feststehen. Positionen sind Rampengenerator-
   Einheiten bei dieser Einstellung, nicht Millimeter.
4. Referenzgeschwindigkeiten, Beschleunigung, Rueckfahrwege, Zeit- und Weglimits
   einstellen. X-StallGuard ist geschwindigkeits-, strom- und lastabhaengig:
   `X_STALL_THRESHOLD`, `X_STALL_TCOOLTHRS` und Anlaufzeit experimentell abstimmen.
   SpreadCycle ist aktiv; CoolStep aus. StallGuard wird erst nach Anlauf und
   Erreichen der Referenzgeschwindigkeit zum Stoppen aktiviert.
5. `X_MIN/MAX`, `Z_MIN/MAX`, `Z_LIFT`, `Z_FREE_LIMIT` und `JOG_STEPS` so einstellen,
   dass Sicherheitsabstaende und reale Brems-/Restwege passen.
6. Fuer jede Haube X-Mitte, Plattenfenster, `bottomZ`, Lichtpins und Helligkeiten
   messen. `bottomZ` muss den Haken **mechanisch entlasten**, ohne durch weiteren
   Seilablauf Verwicklung zu verursachen. `PARK_HOOD` waehlt eine der vier Hauben.
   Auch `RELEASE_LIFT`, Licht-Abhebestrecke und Magnetzeiten abstimmen.
7. Erst fuer diese kontrollierten Versuche die Konfiguration bestaetigen, neu
   hochladen und alle vier Greifablaeufe sowie Parken vor echter Nutzung pruefen.
   Die Referenzfahrt startet nach jedem Einschalten/Reset automatisch.

Serieller Monitor: **115200 Baud**. Zustandsnummern entsprechen der Reihenfolge
in `State` in `Motion.h`. Positionswerte sind ueber SPI `XACTUAL()` auslesbar.

## Grenzen der Abschaltsicherheit

Die vier Eisenplatten werden ausschliesslich anhand kalibrierter X-Positionen
erkannt. Es gibt **keinen unteren Kontakt-, Last-, Magnet- oder Haubensensor**.
Der Sketch erkennt Zielpositionen des TMC, nicht eine physisch korrekt
abgesetzte Haube. Schrittverluste, Schlupf, Seildehnung oder eine verschobene
Haube koennen deshalb die Positionsannahme ungueltig machen. Standby darf erst
nach mechanischer Pruefung der Aufsetzpunkte als ausschaltbereit gelten.
Fuer eine unabhaengig bestaetigte Ablage ist ein weiterer Kontakt-/Lastsensor
erforderlich.

Bei Laufzeitfehlern werden Rampen sofort eingefroren, der Haltestrom und ein
bereits eingeschalteter Magnet bleiben erhalten. Ein SPI-/Treiberfehler kann
dennoch nicht softwareseitig das Halten garantieren. **Fehler ist nicht Standby**:
Last zuerst sichern, Ursache beheben, erst dann Reset/Ausschalten.
Ein Reset initialisiert den Magnet aus und den Chopper aus; bei schwebender Last
ist das gefaehrlich. Mechanische Sicherung und eine geeignete hardwareseitige
Not-Aus-/Bremsloesung sind zwingend, besonders weil Z stromlos absinkt.
Auch in Standby Motor- oder Seilposition nicht von Hand veraendern; sonst vor
dem naechsten Betrieb erneut kontrolliert referenzieren.

## Entwicklertests

Die Tests unter `ArduinoMega/tests/Weihnachtsfenster2026` fuehren den echten
Sketch mit einem kleinen Arduino-/TMC-Registermodell aus. Sie pruefen die vier
Greifablaeufe, Platten-/Fahrhoehen-Sperren, Licht-/Magnetreihenfolge, Referenzfahrt,
Standby/Start, Fehlerbehandlung und den `millis()`-Ueberlauf. Sie ersetzen keine
mechanische Pruefung und simulieren weder StallGuard-Physik noch Bremswege.

Mit einem C++11-Compiler im Repository-Stamm, beispielsweise in PowerShell:

```powershell
clang++ -std=c++11 -Wall -Wextra -Werror -I .\ArduinoMega\tests\Weihnachtsfenster2026\fakes .\ArduinoMega\tests\Weihnachtsfenster2026\crane_test.cpp -o "$env:TEMP\crane-test.exe"
if ($LASTEXITCODE -eq 0) { & "$env:TEMP\crane-test.exe" }
arduino-cli compile --fqbn arduino:avr:mega .\ArduinoMega\Weihnachtsfenster2026
```
