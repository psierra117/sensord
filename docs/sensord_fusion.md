# sensord_fusion – Einführung und Anleitung

Stand: 2026-12-09 · Branch `sensord-fusion` (github.com/psierra117/sensord,
auf `master`) · meta-openvario Branch `sensord-fusion` (auf `scarthgap`)

> **Status:** Entwickelt und im Simulator geprüft, **nicht im Flug
> erprobt**. Der klassische sensord bleibt im Image und ist ab Werk aktiv.
> Die Rückkehr zum klassischen sensord ist jederzeit in XCSoar möglich.

Begleitdokument: [`sensord_fusion_technik.md`](sensord_fusion_technik.md)
beschreibt Datenpfade, Algorithmen und die Herkunft der Verfahren.

## 1. Zweck

sensord_fusion ist ein **Upgrade für das OpenVario**. Es setzt auf Hardware
auf, die im OpenVario-Sensorboard und in gängigen Konfigurationen (z. B.
SteFly OpenVario mit FLARM) bereits vorhanden ist; neue Hardware ist nicht
erforderlich:

| vorhanden | Nutzung durch sensord_fusion |
|---|---|
| Sensorboard: zwei MS5611 (statisch, TEK), AMS5915 (Staudruck) | wie im klassischen sensord, zusätzlich als Messungen der Fusion |
| Sensorboard: **IMU** InvenSense MPU-9150 (Gyroskop, Beschleunigungssensor, Magnetometer) | Lage, Vario, Steuerkurs; der klassische sensord wertet sie nicht aus |
| FLARM mit GPS, über den NMEA-Ausgang von XCSoar | Geschwindigkeit über Grund für Steuerkurs und Wind (FLARM-GNSS) |

Optionale Erweiterungen: ein GNSS-Empfänger am USB (Single- oder
Dual-GNSS, 5.4) und ein Außentemperatursensor (7.5).

Ziele, nach Priorität:

1. **Genaueres und schnelleres Variometer** (wählbar: Classic, Fusion,
   Larus; Abschnitt 2.1).
2. **Genauer Wind**, auch im Geradeausflug, nicht nur im Kreis- oder
   Zickzackflug (Abschnitt 2.3).

Außerdem: Lage und Steuerkurs an XCSoar, mit eigenem USB-Empfänger eine glattere
und schneller folgende Flugspur (Snail Trail) in XCSoar, Kalibrierverfahren nach der
Larus-Firmware.

sensord_fusion spricht mit XCSoar das **Protokoll des Larus-Flugsensors**:
XCSoar behandelt es als Gerät mit dem Treiber „Larus“. Eine Larus-Hardware
ist nicht erforderlich. Für jede Größe verwendet sensord_fusion das
Verfahren, das mit den vorhandenen Sensoren im Simulator am genauesten war:
Lage, Steuerkurs und Wind kommen aus den Filtern von sensord_fusion, mit
eigenem USB-Empfänger von diesem gestützt. Der Steuerkurs wird laufend gegen die
GNSS-Geschwindigkeitsvektoren geprüft (5.5). Beim Vario ist im Simulator
kein Verfahren überall am genauesten; deshalb ist es wählbar: Classic,
Fusion oder, mit eigenem Empfänger, Larus (Verfahren der Larus-Firmware),
siehe 2.1 und 5.4.

sensord_fusion wird **zusammen mit dem klassischen sensord** gebaut und
installiert, aus demselben Repository und demselben Rezept. Der klassische
sensord bleibt unverändert und ist ab Werk aktiv. Die Auswahl erfolgt in
XCSoar.

## 2. Überblick

```
          Sensorboard (I2C)
  ┌──────────────────────────────┐
  │ 2× MS5611 (statisch, TEK)    │
  │ AMS5915 (Staudruck)          │──┐
  │ MPU-9150 (Gyro, Accel, Mag)  │  │      USB-GNSS (u-blox, optional)
  │ Außentemperatur (optional)   │  │            │
  └──────────────────────────────┘  ▼            ▼
                         ┌─────────────────────┐   Port 8880: Vario, Höhe, Fahrt, Lage,
                         │   sensord_fusion    │──────────────▶ Steuerkurs, Wind, Temperatur, Position
                         │  Vario wählbar      │◀────────────── XCSoar Gerät A (Larus):
                         │  Lage, Steuerkurs,  │                MC, Ballast, Mücken, QNH ($PLARS)
                         │  Wind               │   Port 8881: GPS-Sätze des FLARM
                         └─────────────────────┘◀────────────── XCSoar Gerät D (NMEA output)
```

XCSoar lauscht auf den Ports, sensord_fusion verbindet sich als Client. Fehlt
eine Verbindung, folgt alle 2 s ein neuer Versuch. Die Messung läuft davon
unabhängig weiter (auch `raw_log`).

### 2.1 GNSS-Quelle und Vario-Auswahl

Der Funktionsumfang hängt von der **GNSS-Quelle** ab:

| GNSS-Quelle | Hardware | Rate |
|---|---|---|
| **Dual-GNSS** | 2× u-blox ZED-F9P (Moving Base), Antennen auf der Längsachse, mindestens 1 m Abstand | 10 Hz und Steuerkurs aus zwei Antennen |
| **Single-GNSS** | ein u-blox-Empfänger am USB (ab Generation 7, z. B. u-blox 7, M8, M9, M10) | 10 Hz |
| **FLARM-GNSS** | FLARM, PowerFLARM, PowerMouse über den NMEA-Ausgang von XCSoar | 1 Hz |
| **kein GNSS** | – | – |

Das **Vario** für XCSoar (und das Audio-Vario) ist im Schnellmenü wählbar,
auch im Flug (6.2). So lässt sich im Flugversuch vergleichen, welches der
Realität am nächsten kommt:

| Vario | Quellen | Verfahren | bereit, wenn |
|---|---|---|---|
| **Classic** | Drücke | wie im klassischen sensord | immer |
| **Fusion** | IMU, Drücke; mit eigenem Empfänger Lage von diesem gestützt | Kalman-Vario von sensord_fusion | Fusion ausgerichtet und freigegeben (stimmt mit dem klassischen Vario überein) |
| **Larus** | Single- oder Dual-GNSS, IMU, Drücke | GNSS/INS-Vario des Larus-Navigators | eigener Empfänger in Gebrauch, Larus freigegeben (5.4) |

Ist das gewählte Vario nicht bereit, geht **Classic** hinaus, nie das
jeweils andere; die Statuszeile `Vario` nennt den Grund. XCSoar zeigt also
immer entweder das gewählte oder das klassische Vario. Lage, Steuerkurs und
Wind kommen unabhängig von dieser Wahl aus sensord_fusion (5.4).

Im Simulator lag Fusion nach dem Windenstart, im gemischten Flug und im
Streckenflug näher am wahren Steigen, Larus bei starken waagerechten Böen
(Abschnitt 11). Im Flug ist das noch nicht geprüft.

Das FLARM-GPS (1 Hz, ohne Steigwert) verbessert das Vario nicht; es
verbessert Steuerkurs und Wind. Ohne eigenen Empfänger ist Larus nicht
bereit.

### 2.2 Ausgabe an XCSoar

Alle Daten gehen über Gerät A (Larus-Treiber, Port 8880):

| Satz | Inhalt | Rate | Bedingung |
|---|---|---|---|
| `$PLARV` | gewähltes Vario (sonst Classic), Mittelwert, Druckhöhe, wahre Fahrt (TAS), Lastvielfaches | 20 Hz | immer (ohne gültigen TEK-Druck ohne Vario) |
| `$PLARA` | Quer- und Längsneigung, Steuerkurs | 10 Hz | Lage freigegeben, Beschleunigungssensor kalibriert |
| `$PLARW` | Wind (Mittel) | 1 Hz | Wind bekannt |
| `$PLARB` | Bordspannung, Außentemperatur und Feuchte (falls Sensor vorhanden) | 1 Hz | immer |
| `$PLARD` | Luftdichte (gemessen oder geschätzt) | 1 Hz | immer |
| `$GPRMC`, `$GPGGA` | Position des eigenen Empfängers | 10 Hz | Single-/Dual-GNSS in Gebrauch |

Zurück kommt `$PLARS,H,…`: MacCready, Wasserballast (Anteil 0–1), Mücken,
QNH. XCSoar sendet die Werte beim Start und bei jeder Änderung. sensord_fusion
verwendet den **Ballast** für die Anstellwinkel-Schätzung (erfordert
`fusion_mass` und `fusion_ballast_max`, Abschnitt 9) und zeigt die übrigen
Werte im Status.

Nicht verfügbare Größen werden weggelassen. XCSoar bezieht sie dann von einem
anderen Gerät (Position vom FLARM) oder berechnet sie selbst (Wind im
Kreisflug).

### 2.3 Wind: Sensoren und Güte

Begriffe (alle Richtungen **rechtweisend**, also gegen geografisch Nord):

| Begriff | Englisch | Bedeutung | Quelle | an XCSoar |
|---|---|---|---|---|
| **Steuerkurs** (rechtweisend, rwSK) | true heading | Richtung der Rumpflängsachse | Steuerkursfilter von sensord_fusion: zwei Antennen oder Magnetometer, Kreisel und GNSS | `$PLARA`, 3. Feld |
| **Kurs über Grund** (rechtweisend, rwKüG) | track, course over ground | Richtung der Bewegung über Grund | GNSS-Geschwindigkeit | `$GPRMC` (eigener Empfänger) oder FLARM |
| **Schiebewinkel** | sideslip angle | Winkel zwischen Rumpflängsachse und Anströmung; ungleich null, wenn nicht koordiniert geflogen wird (Faden nicht mittig) | nicht gemessen | – |
| **GNSS-Steuerkurs** | – | Steuerkurs, den das Steuerkursfilter allein aus GNSS-Geschwindigkeit und Fahrt im Kurvenflug bestimmt; Bezug für Magnetometer und Prüfung | Steuerkursfilter | – |
| **Luvwinkel** | wind correction angle | Kurs über Grund minus Steuerkurs; entsteht durch Seitenwind | ergibt sich aus Steuerkurs, Fahrt und Wind | – |

Wind = Geschwindigkeit über Grund (Betrag und Kurs über Grund, GNSS) −
Fahrt durch die Luft als Vektor (wahre Fahrt in Richtung des Steuerkurses).
Steuerkurs und Kurs über Grund werden getrennt gemessen und getrennt an
XCSoar gesendet. Erforderlich sind also GNSS-Geschwindigkeit, Staudruck mit
Luftdichte und vor allem der **Steuerkurs**: 1° Steuerkursfehler ergibt bei
100 km/h etwa 0,5 m/s Querwindfehler.

Die Rechnung nimmt an, dass die Luft entlang der Rumpflängsachse anströmt
(Schiebewinkel null). Wird mit schiebendem Flugzeug geflogen, erscheint der
Schiebewinkel als Querwindfehler: 1° Schiebewinkel wirkt wie 1°
Steuerkursfehler.

| Quellen | Wind im Geradeausflug | Güte (Simulator, dieselben neun Flüge, Steuerkurs / Wind) |
|---|---|---|
| Dual-GNSS + IMU | ja, sofort | am besten: 0,05–0,1° / 0,25–0,6 m/s |
| Single-GNSS + IMU + kalibriertes Magnetometer | ja | 0,6–2,9° / 0,3–1,5 m/s |
| FLARM-GNSS + IMU + kalibriertes Magnetometer | ja | 0,5–5,1° / 0,3–2,4 m/s |
| GNSS + IMU ohne Magnetometer | nur einige Minuten nach Kurven | Steuerkurs driftet ohne Kurven weg |
| nur GNSS | nein | Kreiswind berechnet XCSoar selbst |
| Staurohr blockiert | kein Wind | – |

Die drei Zeilen gelten für dieselben neun Flüge (Standardausstattung,
Gerät mit großem Sensorfehler, Streckenflug, gemischter Flug, starke
Turbulenz, Windenstart). Steuerkursfilter und Wind erhalten in allen drei
Fällen die GNSS-Geschwindigkeit einmal pro Sekunde; der eigene Empfänger
stützt mit 10 Hz die Lage. Der Gewinn von Single- gegenüber FLARM-GNSS
liegt deshalb vor allem in Turbulenz (Steuerkurs 1,0–2,9° gegen
2,6–5,1°, Wind 0,9–1,5 gegen 1,6–2,4 m/s). In ruhiger Luft
(Streckenflug, Windenstart) sind beide etwa gleich (Unterschiede bis 0,08°
bzw. 0,07 m/s in beide Richtungen, einmal 0,7 gegen 1,1° für Single-GNSS),
im gemischten Flug einmal Single-GNSS (1,0 gegen 1,6°), einmal FLARM-GNSS
(1,3 gegen 1,4°) genauer.

Die **Magnetometer-Bodenkalibrierung** (7.4) macht den Steuerkurs von Beginn an
brauchbar: im Simulator 3–4° statt 7–20° in den ersten zwei Minuten.

### 2.4 Verwendung der Lage (AHRS)

- **Intern erforderlich:** Das Trägheitsvario dreht die Beschleunigung mit
  der Lage in die Senkrechte; die Windberechnung benötigt Lage und Steuerkurs.
- **An XCSoar (`$PLARA`):** Zusatzinformation, z. B. für den künstlichen
  Horizont. Nicht zugelassen, nicht für den Wolkenflug.
- **Zwei Antennen** liefern vor allem einen genauen Steuerkurs und damit Wind im
  Geradeausflug; für das Vario bringen sie wenig.

### 2.5 Aufbau des Quelltexts

Die Module und ihre Aufgaben beschreibt das Technik-Dokument (Abschnitt 2.1
dort). Für die Einordnung genügt:

- Die **Quelldateien im Hauptordner** sind der klassische sensord,
  unverändert wie im offiziellen `master` (gleicher Objektcode). Ergänzt sind
  dort nur `Makefile`, `sensord.conf`, `README.md`, `AUTHORS` und
  `.gitignore`.
- sensord_fusion hat eigene Fassungen von `main.c`, `nmea.c`, `24c16.c`,
  `cmdline_parser.c` und `configfile_parser.c` in `fusion/` und nutzt die
  Treiber der Drucksensoren gemeinsam mit dem klassischen sensord, ohne sie
  zu ändern.
- `larus/` enthält die Quellen des Larus-Navigators, **unverändert** aus
  sw_algorithms_lib (siehe `larus/README.md`).
- `openvario/` enthält Startskript, Umschalter, Kalibrierskripte,
  XCSoar-Werkzeuge und `Fusion.xci`; `tools/` Simulator, Replay und
  Auswertung (Abschnitt 10).

## 3. Funktionen im Vergleich

| Funktion | sensord (Original) | sensord_fusion |
|---|---|---|
| Vario | Kalman-Filter auf TEK-Druck | **Classic** (wie Original), **Fusion** oder **Larus** (2.1), umschaltbar im Flug |
| XCSoar-Gerät | OpenVario, Port 4353 | Larus, Port 8880 |
| Höhe, Fahrt | Drücke (`$POV`) | Druckhöhe und TAS (`$PLARV`) |
| Temperatur, Spannung | ja | ja (`$PLARB`); Temperatur auch für die Luftdichte |
| Lage, Steuerkurs | – | ja (`$PLARA`) |
| Wind | – | ja (`$PLARW`), in allen Flugphasen |
| Position | – | mit eigenem USB-Empfänger 10 Hz (`$GPRMC`/`$GPGGA`) |
| Ballast aus XCSoar | – | ja (`$PLARS`), für die Anstellwinkel-Schätzung |
| Rohdaten-Log | – | optional (`raw_log`) |

Ergebnisse im Simulator (Mittel über mehrere Flüge, Vario Fusion):
- **Vario-Verzögerung:** im Aufwind etwa 0,5 s statt 1,5 s.
- **Fehler in Turbulenz:** etwa ein Drittel kleiner.
- **Steuerkursfehler:** 0,5–5° (FLARM-GNSS, mit Turbulenz), 0,6–2,9° (Single-GNSS), mit zwei Antennen 0,1°.
- **Windfehler:** etwa 0,5 m/s.

### 3.1 Ausbaustufen

| Ausbau | Aufwand | Gewinn |
|---|---|---|
| nur OpenVario mit IMU | – | Vario Fusion, Lage; Wind nur mit GNSS |
| + FLARM über NMEA output | Konfiguration (Gerät D) | Steuerkurs und Wind auch im Geradeausflug |
| + Magnetometer-Bodenkalibrierung | Flugzeug einmal auf dem Hauptrad drehen | Steuerkurs und Wind von Beginn an |
| + Single-GNSS am USB | ca. 20–40 €, Antenne mit freier Sicht | Lage, Steuerkurs und Wind vom Empfänger gestützt, Vario Larus wählbar, glattere und schneller folgende Flugspur, Erdfeld-Modell |
| + Dual-GNSS | ca. 400–500 €, zwei Antennen ≥ 1 m auf der Längsachse | Steuerkurs ohne Magnetometer, bester Wind |
| + Außentemperatur | ca. 10 €, Kabel zum Lufteinlass | etwas genauere Dichte und TAS (7.5) |

## 4. Installation

Das Rezept `sensord-fusion_0.1.0.bb` von meta-openvario (Paket
`sensord-fusion`, ersetzt im Image das Paket `sensord`) baut beide Programme
(`make`) und installiert sie mit `make install-openvario`. Es gibt **einen
Dienst** (`sensord.service`) und **eine Konfiguration**
(`/opt/conf/sensord.conf`):

| | klassischer sensord | sensord_fusion |
|---|---|---|
| Programm | `/opt/bin/sensord_classic` | `/opt/bin/sensord_fusion` |
| Auswahl in `sensord.conf` | `sensord_variant classic` (ab Werk) | `sensord_variant fusion` |
| Dienst | `sensord.service` | `sensord.service` |
| XCSoar-Gerät | Port 4353, OpenVario (Gerät B) | Port 8880, Larus (Gerät A) |
| Kalibrierung Drucksensoren | `sensorcal` | `sensorcal` |

`/opt/bin/sensord` ist ein Startskript: Es liest `sensord_variant` aus der
Konfiguration und startet das passende Programm mit denselben Argumenten.
Fehlt die Zeile, startet der klassische sensord. Dieser liest die Zeilen von
sensord_fusion nicht; er sieht in der Konfiguration genau dieselben
Einstellungen wie bisher.

Weil es nur einen Dienst gibt, wirkt alles, was das System mit
`sensord.service` ausführt, auf beide gleich: *System Services* in XCSoar,
die Sensor-Kalibrierung unter *System Tools* (stoppt sensord vorher) und die
Sicherung des Dienstzustands bei einem Systemupdate. `sensord.conf` liegt
auf der Datenpartition; die Auswahl und die IMU-Kalibrierung (`sensord.cal`
daneben) bleiben damit auch über ein Systemupdate erhalten.

Zum Paket gehören:
- `/usr/bin/sensord-variant classic|fusion|status`: wählt das Programm und
  startet sensord neu.
- `/usr/bin/sensord-fusion-vario-mode`: schaltet das Vario von
  sensord_fusion um (6.2).
- `/usr/bin/sensord-fusion-imucal`: IMU-Kalibrierung (7.1, 7.2, 7.4).
- sieben Einträge in den XCSoar *System Tools*
  (`/usr/libexec/xcsoar/system-tools`): Auswahl des sensord und
  IMU-Kalibrierung.
- `/usr/bin/sensord-fusion-xcsoar status|toggle` und zwei Lua-Skripte in
  `/usr/share/sensord-fusion` für das Schnellmenü (6.2).
- die udev-Regel `/etc/udev/rules.d/99-sensord-gnss.rules` für einen
  u-blox-Empfänger am USB (5.4).
- die XCSoar-Menüdatei `Fusion.xci` mit den Einträgen Vario source
  und Fusion Status (6.2). Das OpenVario-Menü kopiert sie beim nächsten
  Start nach `data/XCSoarData/input/`.

Das XCSoar-Profil, das OpenVario-Menü, `sensord.service` und XCSoar selbst
bleiben unverändert.

**variod:** sensord_fusion ist nicht für variod ausgelegt. `sensord-variant
fusion` schaltet variod ab (wie das OpenVario-Menü, wenn XCSoar gewählt
ist). Für OpenSoar bleibt alles wie bisher: der klassische sensord mit
variod. `sensord-variant classic` schaltet variod deshalb wieder ein, wenn
OpenSoar die gewählte Anwendung ist. sensord_fusion zusammen mit OpenSoar
wird nicht unterstützt.

**Ältere Konfiguration:** Eine `sensord.conf` aus der Zeit vor
sensord_fusion enthält keine IMU-Zeilen. `sensord-variant fusion` ergänzt
dann die Standardwerte (`imu_sensor`, `vario_fusion on`, Ports
4353/8880/8881).

## 5. Einrichtung in XCSoar

### 5.1 Geräte

Die Geräte werden **von Hand** unter *Konfiguration → Geräte* eingetragen,
jeweils mit Port-Typ **„TCP port“**. Das Paket ändert das XCSoar-Profil
nicht.

| Gerät | Port | Treiber | Zweck |
|---|---|---|---|
| A | 8880 | Larus | sensord_fusion: alle Daten (Hauptquelle), Rückkanal MC/Ballast/Mücken/QNH |
| B | 4353 | OpenVario | **nur für den klassischen sensord erforderlich** |
| C | – | FLARM | das FLARM, wie bisher (serielle Schnittstelle); Rückfall für die Position |
| D | 8881 | NMEA output | leitet die FLARM-Daten (GPS) an sensord_fusion weiter |

XCSoar übernimmt jeden Wert vom ersten Gerät der Liste, das ihn gültig
liefert. Läuft sensord_fusion, liefert A; läuft der klassische sensord,
liefert B. Alle Geräte können dauerhaft eingetragen bleiben; das jeweils
andere bleibt ohne Verbindung.

**Gerät B prüfen:** Das OpenVario-Standardprofil trägt für den sensord-Port
**4352** ein, den Port, an den variod weiterleitet. Ist XCSoar als Programm
gewählt, schaltet das OpenVario-Menü variod ab, und der klassische sensord
sendet direkt an **4353**. Für den klassischen sensord ist daher 4353
einzutragen.

XCSoar bietet für „TCP port“ nur feste Portnummern an (4353, 4352, 10110,
2000, 4000, 23, 8880, 8881, 8882). Port 4352 bleibt frei; ihn benötigt
variod unter OpenSoar.

Kurzfassung:

1. *Konfiguration → Geräte*, Gerät **A**: „TCP port“, Port 8880, Treiber
   Larus.
2. Gerät **B** (nur für den klassischen sensord): „TCP port“, Port 4353,
   Treiber OpenVario.
3. Gerät **C** (FLARM) bleibt unverändert.
4. Gerät **D**: „TCP port“, Port 8881, Treiber NMEA output.

### 5.2 Wind

Unter *Konfiguration → Glide Computer → Wind* muss **„External wind“**
eingeschaltet sein (XCSoar-Standard). Dann verwendet XCSoar den Wind von
sensord_fusion.

### 5.3 Menüdatei

Unter *Konfiguration → System → Language, Input → Events* wird
**`Fusion.xci`** gewählt. Das Feld erscheint nur im Experten-Modus. Mit
`openvario.xci` gilt wieder das Original-Menü.

### 5.4 Eigenes GNSS über USB: Single- und Dual-GNSS (optional)

Ein u-blox-Empfänger am USB des OpenVario ersetzt das GPS des FLARM,
solange er die folgenden Bedingungen erfüllt:

| Bedingung | Wert |
|---|---|
| Fix | 3D, gnssFixOK |
| Satelliten | mindestens 6 |
| Genauigkeit | Geschwindigkeit ≤ 0,5 m/s, Position ≤ 10 m |
| Rate | mindestens 8 Hz |
| Uhrzeit | UTC sicher (Schaltsekunden bekannt) |
| Dauer | 10 s ununterbrochen erfüllt |

Nach einem Kaltstart kennt der Empfänger die Schaltsekunden noch nicht und
sendet eine falsche Uhrzeit (VK-162 am PC gemessen: 2 s, nach 4 min richtig;
bis zu 12,5 min möglich). So lange zeigt der Status „waiting for UTC (leap
seconds)“, und XCSoar verwendet das FLARM.

**Startdaten für den Empfänger:** Einfache Empfänger wie der VK-162 haben
weder Flash noch Pufferbatterie und starten nach jedem Anstecken kalt.
sensord_fusion hält deshalb Almanach, UTC-Parameter (Schaltsekunden) und die
letzte Position in `sensord.gnss` neben `sensord.conf`. Die Daten werden
alle 10 min vom Empfänger gelesen, solange sein Fix gut ist; die Datei wird
nur geschrieben, wenn sich etwas geändert hat. Beim Anstecken bekommt der
Empfänger sie zurück, zusammen mit Uhrzeit und Position des FLARM, sobald
dieses einen gültigen `$GPRMC` sendet. Ephemeriden werden nicht gespeichert
(sie gelten nur wenige Stunden). Erwartet wird vor allem, dass das Warten
auf die Schaltsekunden entfällt und der Empfänger die sichtbaren Satelliten
gleich kennt; die Ephemeriden muss er weiterhin empfangen (etwa 30 s).
u-blox 8 und neuer bekommen Position, Uhrzeit und Schaltsekunden. Am PC
misst `gnss_live` (`make gnss_live`) den Start mit und ohne diese Daten.
Ist die Datei älter als 180 Tage, wird der Almanach nicht verwendet; Löschen
der Datei ist unbedenklich.

- In Gebrauch sendet sensord_fusion die Position als `$GPRMC` und `$GPGGA`
  (10 Hz) über Gerät A. XCSoar übernimmt die Position vom ersten Gerät der
  Liste mit gültiger Position; A steht vor dem FLARM (C). Das FLARM bleibt
  eingetragen und dient als Rückfall. Die Flugspur (Snail Trail) in XCSoar wird
  dadurch glatter und folgt schneller.
- Ist der Empfänger 1 s lang ungenügend, liefert er 0,5 s nichts oder wird
  er abgezogen, sendet sensord_fusion einmal „kein Fix“. XCSoar wechselt
  dann sofort zum FLARM, sensord_fusion ebenfalls (FLARM-GNSS).
- Der „NMEA output“ von XCSoar (Gerät D) gibt dabei auch die Position aus
  Gerät A an sensord_fusion zurück. sensord_fusion verwirft deshalb Port
  8881, solange der USB-Empfänger in Gebrauch ist, und noch 3 s danach.

**Empfänger:** u-blox ab Generation 7 (NAV-PVT), z. B. VK-162 (u-blox 7),
M10, ZED-F9P. sensord_fusion richtet den Empfänger bei jedem Anstecken ein,
nur im RAM, nie in seinem Flash: 10 Hz, NAV-PVT, Dynamikmodell „Airborne
< 4 g“, NMEA aus. Ein Empfänger mit eigenem USB (Hersteller-ID 1546)
erscheint über eine udev-Regel als `/dev/gnss-ublox` und wird ohne
Einstellung gefunden (`gnss_usb auto`). Hinter einem USB-UART-Adapter
(CH340, CP2102) ist das Gerät in `sensord.conf` anzugeben, z. B.
`gnss_usb /dev/ttyUSB0`; sensord_fusion sucht dann die Baudrate (115200,
38400, 9600) und stellt den Empfänger auf 115200. Achtung: nicht das Gerät
des FLARM-Kabels eintragen.

Erprobung: Ein VK-162 (u-blox 7) wurde am PC mit `fusion/usb_gnss.c`
betrieben: Einrichtung angenommen, 10,0 Hz NAV-PVT, keine fehlerhaften
Rahmen; Einzelheiten in `notes/` des OpenVario-Arbeitsverzeichnisses. Am
OpenVario steht der Test aus.

**Dual-GNSS (2× ZED-F9P, Moving Base):** Sendet der Empfänger
NAV-RELPOSNED, wird der Steuerkurs aus beiden Antennen verwendet. Die Empfänger
müssen dafür vorher eingerichtet sein (wie bei Larus). Die zweite Antenne
muss auf der Längsachse sitzen (vor oder hinter der ersten), mindestens 1 m
entfernt; ein Versatz nach rechts oder unten ist nicht einstellbar.

**Verfahren je Größe.** Mit eigenem Empfänger laufen zwei Rechenwege
nebeneinander: die Filter von sensord_fusion, vom Empfänger gestützt, und
der Larus-Navigator (Verfahren der Larus-Firmware, Quellen unverändert in
`larus/`). Gesendet wird je Größe der Weg, der im Simulator genauer war
(`tools/sim/README.md`, „Best algorithm per quantity on the device“):

| Größe | Verfahren | Simulator, Single- / Dual-GNSS (sensord_fusion gegen Larus) |
|---|---|---|
| Lage | sensord_fusion: Lagefilter, Schwerkraft aus der Geschwindigkeitsänderung des Empfängers (10 Hz) | Rollen 0,2–0,4° / 0,1–0,2° gegen 0,1–1,2° |
| Steuerkurs | sensord_fusion: Steuerkursfilter mit GNSS-Geschwindigkeit und Magnetometer, bei Dual-GNSS zusätzlich der Steuerkurs aus zwei Antennen (10 Hz) | 0,6–2,9° / 0,05–0,1° gegen 1,8–3,5° / 0,1–1,8° (Single-GNSS, starke Turbulenz: 1,0–2,9° gegen 1,9–2,7°) |
| Wind | sensord_fusion: aus dem Steuerkursfilter | 0,3–1,5 / 0,25–0,6 m/s gegen 0,6–2,1 / 0,5–0,7 m/s (Single-GNSS, starke Turbulenz: 0,9–1,5 gegen 0,9–1,4 m/s) |
| Vario | wählbar (2.1): Fusion, Kalman-Vario mit IMU und Drücken; Larus, GNSS/INS-Vario (3D-Geschwindigkeit des Empfängers, Beschleunigung, Druckhöhe) | air1s Single-GNSS: Windenstart 0,21–0,24 gegen 0,30–0,32 m/s, gemischt 0,34–0,36 gegen 0,67, Strecke 0,32–0,34 gegen 0,35–0,36; starke Böen 0,68–0,82 gegen 0,31–0,38 m/s |

Nur wenn die Filter von sensord_fusion noch nicht freigegeben sind, gehen
Lage, Steuerkurs und Wind von Larus hinaus (solange Larus in Gebrauch ist).
Das Vario von Larus geht nur hinaus, wenn es gewählt ist.

- **Start:** Am Boden startet Larus wie in der Firmware (Lage aus
  Beschleunigung und Magnetometer, mit zwei Antennen Steuerkurs aus D-GNSS). Im
  Flug (Empfänger eingesteckt oder wieder in Gebrauch) übernimmt Larus die
  Lage der Fusion von sensord_fusion, sobald diese freigegeben ist, und den
  Steuerkurs aus zwei Antennen oder aus dem Steuerkursfilter von sensord_fusion. Ist die
  Fusion noch nicht freigegeben, wartet Larus auf ruhigen Geradeausflug. Ein
  Start nach Art der Firmware im Kreis oder in Turbulenz würde eine falsche
  Lage übernehmen.
- **Freigabe:** Das Vario von Larus wird erst verwendet, wenn 5 s lang sein Vario mit dem
  klassischen Vario **und** seine Lage mit der Fusion übereinstimmen
  (3-s-Mittel unter 1 m/s bzw. 5°).
- **Zusätzlich bei Single-GNSS:** Das Vario von Larus wird nur verwendet, solange sein
  Steuerkurs mit dem Steuerkursfilter von sensord_fusion übereinstimmt (3-s-Mittel
  unter 3° für 5 s; über 6° sofort wieder die Werte von sensord_fusion).
  Grund: Das GNSS/INS-Vario rechnet mit dem Larus-Wind; ein Steuerkursfehler
  verfälscht Wind **und** Vario. Im Simulator lag der Larus-Steuerkurs mit einer
  Antenne im ersten Flug 4–5° daneben, und das Vario war schlechter als
  das Vario von sensord_fusion. Ohne Magnetometer-Kalibrierung wird Larus
  mit einer Antenne nicht verwendet.
- **Überwachung:** Weicht die Lage im 3-s-Mittel um mehr als 8° ab, wird
  Larus sofort nicht mehr verwendet (Vario Larus sendet dann Classic), bis
  es 5 s lang übereinstimmt. Dauerhafte Abweichung (30-s-Mittel: Vario über 3 m/s oder
  Lage über 10°) startet Larus neu; nach drei Neustarts bleibt Larus aus,
  bis der Empfänger das nächste Mal in Gebrauch kommt.
- **An- und Abstecken im Flug** ist damit vorgesehen. Abziehen: sofort
  „kein Fix“ an XCSoar; sensord_fusion rechnet ohne Empfänger weiter
  (FLARM-GNSS), Vario Larus sendet Classic. Lage und Wind können dabei geringfügig springen.
- Lage, Steuerkurs und Wind gehen wie immer nur mit kalibriertem
  Beschleunigungssensor hinaus, das Vario von Larus nur, wenn **Larus**
  gewählt ist.
- Die Filter von sensord_fusion erhalten vom Empfänger mit 10 Hz die
  Geschwindigkeit für die Lage und bei Dual-GNSS den Steuerkurs aus zwei
  Antennen; das Steuerkursfilter erhält die Geschwindigkeit einmal pro Sekunde
  (mit 10 Hz wurden Steuerkurs und Wind im Simulator schlechter).
- **Magnetometer (nur Single-GNSS):** Larus lernt die 3D-Kalibrierung beim
  Kreisen in beide Richtungen. Startwert ist die 3D-Kalibrierung des
  Steuerkursfilters von sensord_fusion, sonst die Bodenkalibrierung (7.4),
  sonst dessen Magnetometer-Modell, sobald dieses eingeschaltet ist. Das Ergebnis wird nach jeder neuen Berechnung in
  `<config>.larus` neben `sensord.conf` gespeichert und beim nächsten Start
  geladen.
- Abschalten (USB-Empfänger nur für XCSoar und die Filter von
  sensord_fusion): `larus_nav off`.

Simulator-Ergebnisse und Unterschiede zur Larus-Firmware: Abschnitt 11,
Technik-Dokument Abschnitt 11 und `tools/sim/README.md`.

### 5.5 Steuerkursprüfung mit den GNSS-Vektoren

Der Steuerkurs kommt je nach Ausstattung aus zwei Antennen (Dual-GNSS) oder aus
Kreisel, GNSS-Geschwindigkeit und Magnetometer (Single- und FLARM-GNSS).
In beiden Fällen prüft sensord_fusion ihn unabhängig vom Steuerkursfilter gegen
die Geschwindigkeitsvektoren des GNSS: Die Geschwindigkeit über Grund ist
die Fahrt durch die Luft in Richtung des Steuerkurses plus Wind
(Winddreieck). Beim Kreisen ändert sich der Steuerkurs, der Wind nicht; daraus lassen sich
Wind, ein Steuerkursversatz und ein Fahrtfaktor getrennt bestimmen (Ausgleich
über die letzten etwa 30 s, Technik-Dokument 8.8).

Geprüft werden zwei Steuerkurse:

| Steuerkurs | Grenze | Folge bei Abweichung |
|---|---|---|
| zwei Antennen (nur Dual-GNSS) | über 5° (und über dem Dreifachen der Unsicherheit) für 10 s | wird nicht mehr verwendet, auch nicht von Larus, bis er 10 s lang unter 3° liegt; das Steuerkursfilter rechnet mit GNSS-Geschwindigkeit, Kreisel und Magnetometer weiter |
| Steuerkurs von sensord_fusion (der gesendete) | über 8° für 10 s | Steuerkurs und Wind werden nicht gesendet, bis er 10 s lang unter 4° liegt |

Der Magnetometer-Steuerkurs wird zusätzlich wie bisher vom Steuerkursfilter gegen den
GNSS-Steuerkurs überwacht und bei Abweichung abgeschaltet (7.4).

Im Geradeausflug sind Steuerkursversatz und Wind nicht zu trennen; dort gilt das
Ergebnis der letzten Kreise. Die Statuszeilen `Heading check` und
`Two antennas` (6.2) zeigen Ergebnis und Alter.

Simulator (je neun Flüge Single- und Dual-GNSS): Abweichung ohne Fehler
höchstens 1,6°, kein Fehlalarm. Zwei Antennen mit 10° Fehler: erkannt beim
nächsten Kreisen (Windenstart 39 s nach Fehlerbeginn, Streckenflug erst
beim nächsten Bart nach 380 s; im gemischten Flug endete das Kreisen 20 s
nach Fehlerbeginn bei geschätzten 5,7°, noch ohne Entscheidung). Der
gesendete Steuerkurs blieb dabei auf 0,5° genau, weil das Steuerkursfilter die Werte schon einzeln verworfen hat.
Larus übernahm den falschen Steuerkurs (Fehler 4–9°) und ist für
Steuerkurs und Wind deshalb nur Rückfall.

## 6. Bedienung

### 6.1 Auswahl des sensord (nur am Boden)

Umgeschaltet wird nur unter *Konfiguration → Setup → System Tools*:

| Eintrag | Wirkung |
|---|---|
| **Sensor daemon: sensord fusion** | startet sensord als sensord_fusion neu, schaltet variod ab |
| **Sensor daemon: classic sensord** | startet sensord als klassischen sensord neu; mit OpenSoar wieder mit variod |

- Im Flug sperrt XCSoar die System Tools. Im Schnellmenü gibt es bewusst
  keinen Eintrag dafür, damit der Dienst im Flug nicht versehentlich
  gewechselt wird.
- Beim Umschalten fehlt das Vario 1–2 s.
- Die Auswahl steht in `sensord.conf` und bleibt nach dem Ausschalten und
  nach einem Systemupdate erhalten.
- Der klassische sensord benötigt Gerät B (5.1).

### 6.2 Schnellmenü: Vario-Auswahl und Fusion Status (auch im Flug)

Mit `Fusion.xci` enthält das Schnellmenü, das **F1** öffnet (auch die Taste
F1 des Knüppels), am Ende zwei zusätzliche Einträge. Die Auswahl erfolgt mit
den Cursortasten und Enter, wie bei den übrigen Einträgen dort; im
Vario-Untermenü liegt nichts von sensord_fusion.

| Eintrag | Wirkung |
|---|---|
| **Vario source** | wählt das nächste Vario (Classic → Fusion → Larus → Classic) und zeigt danach in einem Fenster das gewählte Vario und den Status |
| **Fusion Status** | zeigt, was sensord_fusion gerade verwendet und sendet |

Das Fenster wird mit Enter (OK) geschlossen.

**Vario-Auswahl** (2.1):

| Auswahl | XCSoar erhält |
|---|---|
| **Classic** | das Vario wie vom klassischen sensord (nur Drücke) |
| **Fusion** | das Vario von sensord_fusion (IMU und Drücke); bis zur Freigabe Classic |
| **Larus** | das GNSS/INS-Vario von Larus (eigener Empfänger); solange Larus nicht in Gebrauch ist, Classic |

- Jede Betätigung wählt das nächste Vario, sofort und ohne Neustart, auch
  im Flug. Lage, Steuerkurs und Wind laufen unabhängig davon weiter.
- Für den Vergleich im Flug: in ruhiger Luft, im Bart und in Turbulenz
  nacheinander alle drei wählen; `raw_log` zeichnet alle drei auf, sodass
  sie später auch nebeneinander ausgewertet werden können.
- Ab Werk ist **Classic** eingestellt.
- Läuft der klassische sensord, hat der Eintrag keine Funktion; das Fenster
  weist darauf hin.

**Fusion Status** zeigt zeilenweise den Zustand der Fusion:

| Zeile | Mögliche Werte |
|---|---|
| `XCSoar device A` | Port 8880 verbunden · nicht verbunden |
| `GNSS source` | Dual-GNSS (USB) · Single-GNSS (USB) · FLARM-GNSS · none |
| `Vario` | Classic (selected) · Fusion (selected) · Larus (selected) · „Fusion/Larus selected, sending Classic“ mit Grund (IMU ohne Daten, wartet auf ruhigen Flug, Vergleich mit dem klassischen Vario läuft, wich ab – bis zum Neustart klassisch; kein eigener Empfänger, Larus noch nicht freigegeben, `larus_nav off`) |
| `IMU` | ok · keine Daten · Lage im Panel noch nicht erkannt |
| `Accelerometer` | kalibriert (6 Seiten) · nicht kalibriert |
| `Mounting` | Bodenmessung · nicht gemessen (Brett als waagerecht angenommen) |
| `XCSoar` | MC, Ballast, Mücken, QNH, wie von XCSoar gesendet |
| `Outside air` | Außentemperatur (nur mit Sensor) |
| `Attitude` | gesendet (IMU, vom eigenen GNSS gestützt) · gesendet · gesendet (Larus) · nicht gesendet (Gerät A nicht verbunden, nicht kalibriert, wartet …) |
| `Larus` | nur mit USB-Empfänger: in Gebrauch (Vario gewählt) · bereit · in Gebrauch für Lage, Steuerkurs und Wind, solange sensord_fusion nicht freigegeben ist (Steuerkurs aus zwei Antennen oder GNSS + Magnetometer; Magnetometer: nicht kalibriert · aus dem Modell von sensord_fusion · gespeichert · in diesem Flug kalibriert) · läuft, Vergleich mit dem klassischen Vario und der Lage der Fusion · nicht verwendet: eine Antenne und Steuerkurs weicht ab · wartet auf Geradeausflug oder Freigabe der Fusion · wartet auf IMU · aus (`larus_nav off` oder dreimal abgewichen) |
| `Heading` | GPS + IMU (+ Magnetometer) (+ zwei Antennen) · Larus (nur solange die Filter von sensord_fusion nicht freigegeben sind) · nicht gesendet (weicht von den GNSS-Vektoren ab) · noch nicht (benötigt GPS und Fahrt) |
| `Magnetometer` | Zustand im Steuerkursfilter (learning · in use · off) und 3D-Kalibrierung (in use · not yet (circles both ways) · off), mit letzter Meldung |
| `Heading check` | Prüfung des Steuerkurses gegen die GNSS-Vektoren (5.5): stimmt überein / weicht ab, mit Abweichung in Grad und Alter der letzten Prüfung · noch nicht (benötigt einen Kreis) |
| `Two antennas` | nur mit Dual-GNSS: stimmen mit den GNSS-Vektoren überein · weichen ab, nicht verwendet · noch nicht geprüft |
| `Wind` | gesendet · Larus (Mittel, wie bei `Heading`) · nicht gesendet (Steuerkurs weicht von den GNSS-Vektoren ab) · nicht gesendet |
| `USB GNSS` | Empfänger, Fix, Satelliten, Rate, Geschwindigkeitsgenauigkeit; „in use (Single-GNSS)“ / „(Dual-GNSS)“ · „good, waiting 10 s“ · „waiting for UTC (leap seconds)“ · „not good enough“ (nur mit `gnss_usb`) |
| `GPS` | eigener Empfänger an XCSoar über Gerät A · FLARM-RMC über XCSoar-Port 8881 mit Alter in s · Port nicht verbunden · noch kein RMC |

sensord_fusion schreibt diese Zusammenfassung jede Sekunde nach
`/run/sensord-fusion-status`. Auf der Shell zeigt sie
`sensord-fusion-xcsoar status`.

**Technik:** Die Einträge starten Lua-Skripte aus
`/usr/share/sensord-fusion`. XCSoar selbst bleibt unverändert. Ein Skript
ruft `sensord-fusion-xcsoar` auf und zeigt dessen Ausgabe mit `alert()`. Da
das Lua von XCSoar keine Dateien lesen kann, liest es die Ausgabe über
seinen HTTP-Client (`file://`).

### 6.3 Notfall

Verhält sich das Vario mit IMU im Flug nicht wie erwartet: im Schnellmenü
**Vario source** wählen, bis das Fenster CLASSIC meldet. Am Boden
schaltet *System Tools* > „Sensor daemon: classic sensord“ zurück auf den
unveränderten klassischen sensord (Gerät B erforderlich). Ein neues Flashen
ist dafür nicht nötig.

## 7. Erster Test am Boden

1. **sensord fusion** wählen (*System Tools* > „Sensor daemon: sensord
   fusion“).
2. Einige Sekunden **stillhalten**: sensord_fusion bestimmt den
   Gyro-Nullpunkt und erkennt die Einbaurichtung. Eine Fläche am Boden oder
   ein tiefes Heck stören nicht. Lage, Steuerkurs und Wind gehen erst an XCSoar,
   wenn der Beschleunigungssensor kalibriert ist; beim ersten Mal ist also
   zuerst Abschnitt 7.1 durchzuführen.
3. **Nase anheben:** Der Längsneigungswinkel muss positiv werden. Prüfbar
   im XCSoar-Gerätemonitor von Gerät A in `$PLARA,<roll>,<pitch>,…`.
4. **Rechte Fläche absenken:** Der Querneigungswinkel muss positiv werden.
5. **Vario und Höhe:** Im Gerätemonitor von Gerät A erscheint `$PLARV` mit
   20 Hz; XCSoar zeigt Vario und Druckhöhe.
6. **Rückkanal:** Ballast oder MacCready in XCSoar ändern; im Fusion Status
   erscheint die Zeile `XCSoar: MC …, ballast …`.
7. **GPS-Empfang abwarten** und das Flugzeug drehen oder schieben: Das
   Steuerkursfeld in `$PLARA` wird gefüllt. Ohne Bodenkalibrierung (7.4) sind GPS
   und Fahrt erforderlich, am Boden also eventuell erst im Flug.
8. **Log ansehen** (nur mit Shell-Zugang):
   ```
   journalctl -u sensord -b
   ```
   Dort stehen erkannte Einbaurichtung, Gyro-Nullpunkt, „Vario fusion:
   aligned“, Verbindungen, Einstellungen aus XCSoar und Magnetometer-Status.

### 7.1 Einmalig: Beschleunigungssensor kalibrieren

Der Beschleunigungssensor des MPU-9150 darf laut Datenblatt ab Werk bis zu
0,08 g (X, Y) bzw. 0,15 g (Z) Nullpunktfehler haben. Das entspricht mehreren
Grad Lagefehler, die Steuerkurs und Wind deutlich verschlechtern; im Simulator war
der Windfehler damit drei- bis sechsmal so groß. Deshalb gilt:

- **Ohne Kalibrierung** sendet sensord_fusion **keine Lage und keinen Wind**
  an XCSoar (`imu_require_cal`). Das Vario arbeitet trotzdem.
- Die Kalibrierung ist **einmal pro Gerät** erforderlich, nicht pro
  Flugzeug. Sie gilt sofort, ein Neustart ist nicht nötig.

**Bedienung:**

- In **XCSoar** unter *Konfiguration → Setup → System Tools* stehen fünf
  Einträge:
  - **IMU calibration: status**: zeigt den Stand.
  - **IMU calibration: six sides**: startet die sechs Seiten und zeigt den
    Fortschritt, bis alle gemessen sind.
  - **IMU calibration: mounting**: misst die Einbaulage am Boden (7.2).
  - **IMU calibration: magnetometer**: kompensiert den Kompass am Boden
    (7.4).
  - **IMU calibration: reset**: löscht die Kalibrierung.

  Jeder Eintrag fragt vorher nach und zeigt dabei die Anleitung. Im Flug
  sperrt XCSoar die System Tools. Die Anzeige endet von selbst, wenn die
  Messung fertig ist; „Cancel“ bricht nur die Anzeige ab, nicht die Messung.
- Auf der Shell steht dasselbe zur Verfügung:
  `sensord-fusion-imucal status|watch|start|mount|compass|reset|menu`.

**Ablauf** (Verfahren aus der Larus-Firmware):

1. **sensord fusion** muss laufen. Das Gerät ausbauen; die Kabel können
   angeschlossen bleiben. Ein Tisch genügt, er muss nicht exakt waagerecht
   sein.
2. In XCSoar *System Tools* > **IMU calibration: six sides** wählen. Die
   Anzeige bleibt offen, bis alle Seiten gemessen sind.
3. Das Gerät nacheinander auf **alle sechs Seiten** legen und jeweils **5 s
   still** liegen lassen. Die Reihenfolge ist beliebig, bis 10° Schräglage
   ist zulässig. Die Anzeige zeigt die erledigten Seiten, die aktuelle Lage
   und die noch fehlenden Seiten:
   ```
   Six sides: 4 of 6 measured
     [OK] on the display (face down, use a soft cloth)
     [OK] on its back (display up)
     [OK] on its left edge
     [  ] on its right edge
     [  ] on its top edge (upside down)
     [OK] on its bottom edge (upright)
     now: on its right edge - measuring, hold still (2 of 3 s)
   ```
   „now: … done, turn to a missing side“ bedeutet: Diese Seite ist fertig,
   die nächste folgt. Liegt das Gerät auf dem Display, ist der Bildschirm
   nicht sichtbar; dann 5 s abwarten.
4. Nach der sechsten Seite wird gerechnet. **Erfolgreich** ist die
   Kalibrierung bei folgender Anzeige:
   ```
   Accelerometer: CALIBRATED (just now)
     offset +0.312 -0.540 +0.871 m/s2, gain 0.9981 1.0023 0.9968
   Six sides: complete, calibration in use
   ```
   Plausibel sind Offsets unter 2 m/s² und Verstärkungen zwischen 0,95 und
   1,05. Werte außerhalb von 0,2 g bzw. 0,9–1,1 lehnt sensord_fusion selbst
   ab („implausible, discarded“). War eine Seite zu schräg, steht unter
   „Last message“ „… was tilted by … deg, please repeat it“, und diese Seite
   ist wieder ohne Haken.

   Im Simulator lag die Genauigkeit bei 3 mm/s².
5. Die Werte stehen im EEPROM des Sensorboards und zusätzlich in
   `sensord.cal` neben `sensord.conf` (Zeile `acc`), siehe 7.3.

**Zurücksetzen:** *System Tools* > **IMU calibration: reset** oder
`sensord-fusion-imucal reset`. Das löscht die `.cal`-Datei und den Block im
EEPROM des Sensorboards (Beschleunigungssensor und Einbaulage), die
Magnetometer-Kalibrierung von Larus (`sensord.larus`) und startet
sensord_fusion neu. **Six sides** dagegen beginnt nur die sechs Seiten von
vorn; die bisherige Kalibrierung bleibt aktiv, bis die neue fertig ist.

Die Kalibrierung läuft auch ohne Startbefehl, sobald das Gerät am Boden
ruhig auf einer Seite liegt (`imu_autocal`). Der Befehl setzt nur die bisher
gesammelten Seiten zurück.

### 7.2 Einbaulage

Ist das Instrumentenbrett geneigt, misst die IMU die Lage des Bretts statt
der des Flugzeugs. Bei 10° Neigung stünde der Horizont in XCSoar dauerhaft
10° nase-hoch, und der Steuerkurs wäre im Kreis um mehrere Grad falsch (im
Simulator 4–5° statt 1,5°). Wind und Vario beeinflusst das kaum. Die Messung
setzt den kalibrierten Beschleunigungssensor voraus (7.1).

**Am Boden messen (einmal pro Einbau):**

1. Gerät eingebaut, sensord fusion läuft.
2. **Flächen waagerecht** stellen, am einfachsten auf ebenem Boden beide
   Flächenspitzen auf gleiche Höhe. Bei 15 m Spannweite entspricht 1 cm
   Höhenunterschied 0,08°; 5 cm ergeben 0,4°.
3. **Heck anheben**, bis das Flugzeug in Fluglage steht: Die Bezugslinie aus
   dem Wägebericht bzw. Flughandbuch soll waagerecht sein (z. B. Keil auf dem
   Rumpfrücken). In dieser Lage soll der Horizont später 0° zeigen.
4. *System Tools* > **IMU calibration: mounting** wählen. Danach 10 s
   niemand anfassen und keine Bewegung im Cockpit. Bewegung startet die
   10 s neu; nach 60 s ohne Ruhe bricht die Messung ab.
5. Ergebnis: `Mounting: roll +0.4 pitch +11.2 deg (ground measurement)`. Es
   gilt sofort und wird gespeichert. Werte über 30° werden abgelehnt.

**Ohne Bodenmessung** gilt das Instrumentenbrett als waagerecht; der Status
meldet „not measured (panel taken as level)“. Lage und Wind gehen trotzdem
hinaus, mit dem Fehler der Brettneigung.

**Im Flug** wird nur ein **Roll-Versatz von höchstens ±2°** gelernt, und nur
auf eine Bodenmessung: Nicht jedes Flugzeug fliegt geradeaus exakt
flächeneben (Seitenwind am Boden bei der Messung, Trimmung, Schiebeflug).
Gezählt wird ruhiger Geradeausflug (unter 2°/s Drehrate, ±10 % Last, jedes
Stück erst nach 5 s Ruhe); nach insgesamt 120 s wird der Versatz gespeichert
und gilt ab dem nächsten Start. Die Längsneigung bleibt wie gemessen, denn
die Rumpflage im Geradeausflug hängt von der Fahrt ab und ist kein guter
Bezug. Erreicht der Versatz 2°, meldet der Status „repeat the ground
measurement“. Eine neue Bodenmessung verwirft den Versatz.

### 7.3 Speicherort

Die Datei heißt `sensord.cal` und liegt neben `sensord.conf`. Auf dem
OpenVario ist `/opt/conf/sensord.conf` ein Link auf die Datenpartition;
sensord_fusion legt die Datei neben das Ziel des Links. Sie bleibt damit
über ein Systemupdate erhalten.

| Inhalt | EEPROM Sensorboard | `sensord.cal` |
|---|---|---|
| Beschleunigungssensor (sechs Seiten) | ja | ja |
| Einbaulage, Bodenmessung | ja | ja |
| Roll-Versatz aus dem Flug | nein | ja |
| Magnetometer-Bodenkalibrierung (7.4) | nein | ja |
| 1-g-Referenz (ohne Kalibrierung) | nein | ja |

- Ins EEPROM wird **nur geschrieben, wenn die sechs Seiten oder eine
  Bodenmessung abgeschlossen sind**, also am Boden und auf Befehl. Im Flug
  Gelerntes steht nur in der Datei.
- Der Block liegt hinter den Daten des klassischen sensord (ab Adresse
  0x80, 64 Byte, mit Prüfsumme). `sensorcal` (Drucksensoren, auch `-i`)
  ändert ihn nicht; der klassische sensord liest ihn nicht.
- **Neue SD-Karte:** Beschleunigungssensor und Bodenmessung kommen aus dem
  EEPROM. Der Roll-Versatz wird neu gelernt; die Magnetometer-Kalibrierung
  ist zu wiederholen.
- Die Magnetometer-Kalibrierung gehört zum Flugzeug (Eisen und Kabel im
  Cockpit) und zum Sensorboard (Nullpunkt des Magnetometer-Chips). Sie steht
  deshalb nur in der Datei; nach einem Umbau in ein anderes Flugzeug oder
  einem Tausch des Sensorboards ist sie zu wiederholen.
- Was das Steuerkursfilter von sensord_fusion im Flug über das Magnetometer
  lernt (Cockpitfeld, Erdfeldstärke, Steuerkursversatz, 3D-Kalibrierung),
  steht als `magflight` und `mag3d` in `sensord.cal`: alle 5 min, solange es
  gut bestimmt ist, und sofort nach einer neuen 3D-Kalibrierung. Beim
  nächsten Start gilt es vor der Bodenkalibrierung; eine neue
  Bodenkalibrierung ersetzt es.
- Startdaten des USB-Empfängers (Almanach, UTC-Parameter, letzte Position)
  stehen in `sensord.gnss` (5.4).
- Die 3D-Magnetometer-Kalibrierung, die Larus im Flug lernt, steht in einer
  eigenen Datei `sensord.larus` daneben. Sie wird während des Flugs
  geschrieben; eine gemeinsame Datei hätte zwei Schreiber.
- **Sensorboard getauscht:** Die Datei nennt die Kennung des Boards, zu dem
  sie gehört. Hat das neue Board keine Kalibrierung, wird die Datei nicht
  verwendet; Status und Log fordern die sechs Seiten neu an. Hat es eine,
  gilt diese; im Flug gelernte Werte und die Magnetometer-Bodenkalibrierung
  der Datei werden dann nicht verwendet.
- **Erster Start mit dieser Version:** Eine vorhandene Datei wird einmal ins
  EEPROM übernommen.
- Schlägt das Schreiben fehl, bleibt die Datei maßgeblich (sie trägt einen
  Schreibzähler) und wird beim nächsten Start ins EEPROM kopiert.
- Der Status zeigt die Zeile `Storage: sensorboard EEPROM (board …) and
  file`.

### 7.4 Magnetometer am Boden kalibrieren (Kompass kompensieren)

Das Magnetometer im OpenVario misst neben dem Erdfeld das Feld des Cockpits:
Instrumente, Kabel, Lautsprecher, Stahlteile. Ohne Kalibrierung lernt
sensord_fusion dieses Feld im Flug gegen den GNSS-Steuerkurs, benötigt dafür aber
einen Vollkreis; bis dahin ist der Steuerkurs im Geradeausflug ungenau (im
Simulator in den ersten zwei Minuten 7–20° falsch). Mit Bodenkalibrierung
sind es von Beginn an 3–4°, nach etwa einer Minute 2°.

**Ablauf** (wie das Kompensieren eines Kompasses):

1. sensord fusion läuft, der Beschleunigungssensor ist kalibriert (7.1).
2. Flugzeug **abseits von Hallen, Fahrzeugen und Stahl** aufstellen. Alle
   Geräte wie im Flug einschalten, auch das Funkgerät (nicht senden).
3. Auf eine **GPS-Position** warten (FLARM über Gerät D oder USB-Empfänger).
   Aus ihr folgen Inklination und Deklination des Erdfelds (Erdfeld-Modell
   der Larus-Quellen). Ohne Position wird nur der waagerechte Anteil
   gemessen.
4. *System Tools* > **IMU calibration: magnetometer** wählen (Shell:
   `sensord-fusion-imucal compass`).
5. Das Flugzeug **langsam auf dem Hauptrad drehen** (Sporn oder Heckrad am
   Boden, eine Fläche führen), etwas mehr als eine volle Drehung (380°), in
   etwa einer Minute. Die Drehrichtung ist beliebig. So werden die Felder des
   Flugzeugs (Instrumente, Kabel, Stahl) mitkalibriert. Die Anzeige zeigt die
   bisher gedrehten Grad.
6. Ergebnis, z. B.:
   ```
   Magnetometer: ground calibration, cockpit field 5.7 -8.6 14.3 uT
   ```
   Ohne Position steht dahinter „(vertical learned in flight)“: Der
   senkrechte Anteil wird dann im Flug gelernt. Fehlgeschlagen ist die
   Kalibrierung, wenn das Feld auf dem Kreis zu ungleichmäßig war (Eisen in
   der Nähe, Gerät bewegt), nach 400 s keine volle Drehung erreicht war oder
   Fahrt gemessen wurde. Dann an anderer Stelle wiederholen.

Wirkung:
- Das Steuerkursfilter von sensord_fusion startet mit diesem Cockpitfeld und dem
  Erdfeld der Position und verwendet das Magnetometer ab dem Start. Weicht
  es mehr als 15° vom GNSS-Steuerkurs ab, schaltet es sich ab und lernt im Flug neu
  (wie ohne Bodenkalibrierung).
- Larus (Single-GNSS) startet seine 3D-Kalibrierung damit.
- Ersetzt, was das Steuerkursfilter in früheren Flügen gelernt hat (7.3).
- Gespeichert in `sensord.cal` (7.3). Neu messen nach Änderungen im Cockpit
  (neues Gerät, andere Kabel), nach einem Tausch des Sensorboards oder einem
  Umbau in ein anderes Flugzeug.

### 7.5 Außentemperatur (optional)

Ist ein Temperatursensor angeschlossen, den der klassische sensord
unterstützt (`temp_sensor_type` in `sensord.conf`: DS18B20, AM2321,
SI7021/HTU21D …), verwendet sensord_fusion ihn:

- Die **Luftdichte** wird aus statischem Druck und Außentemperatur berechnet
  statt aus der Normatmosphäre. Damit werden wahre Fahrt (TAS), Wind und die
  Anstellwinkel-Schätzung genauer; bei 15 °C Abweichung von der
  Normatmosphäre sind es etwa 5 % Dichte, also 2,5 % TAS.
- Temperatur und Feuchte gehen mit `$PLARB` an XCSoar.

Ohne Sensor wird mit der Larus-Dichte (eigener Empfänger) oder der Normatmosphäre
gerechnet. Der Sensor muss die Außenluft messen (Lufteinlass, Schatten),
nicht das Cockpit.

## 8. Verhalten in besonderen Situationen

| Situation | Verhalten |
|---|---|
| **Start im Flug** (Dienstwechsel, Neustart) | Gyro-Kalibrierung nur bei etwa 1 g und ruhiger Drehrate, sonst gilt der zuletzt am Boden gespeicherte Gyro-Nullpunkt (`sensord.gyro` neben `sensord.conf`). Die Lage richtet sich erst bei 3 s ruhigem Geradeausflug aus; bis dahin sendet Vario Fusion das klassische Vario. |
| **Unplausible Werte** | Die Fusion startet sich selbst neu; Vario Fusion sendet bis dahin das klassische Vario. |
| **Freigabe** | Vario Fusion, Lage und Wind werden erst gesendet, wenn das neue Vario 5 s lang mit dem klassischen übereinstimmt (im Mittel auf 1 m/s). Am Boden dauert das etwa 5 s, nach einem Start im Flug 10 bis 30 s. Vario Larus wie in 5.4. |
| **Dauerüberwachung** | Weicht das neue Vario im 30-s-Mittel um mehr als 3 m/s vom klassischen ab, startet die Fusion neu. Nach dem dritten Mal sendet Vario Fusion bis zum nächsten Programmstart das klassische Vario. |
| **IMU liefert nichts oder hängt** | Nach 0,5 s ohne Daten oder 0,25 s mit immer gleichen Werten sendet Vario Fusion das klassische Vario. sensord_fusion versucht nach 5 s, 30 s und 2 min, den Chip neu einzurichten. |
| **USB-Empfänger fällt aus oder wird abgezogen** | sofort FLARM-GNSS; Vario Fusion läuft weiter, Larus hält an (Vario Larus sendet das klassische Vario); XCSoar übernimmt die Position vom FLARM. |
| **Steuerkurs weicht von den GNSS-Vektoren ab** | Zwei Antennen: deren Steuerkurs wird nicht mehr verwendet, bis er wieder übereinstimmt. Steuerkurs von sensord_fusion: Steuerkurs und Wind werden nicht gesendet, bis er wieder übereinstimmt (5.5). |
| **Windenstart** | Die Fusion läuft durch (im Simulator bis 22 m/s Steigen geprüft). Beim Anrollen entsteht ein Lagefehler von etwa 4°, der im Steigflug wieder verschwindet. |
| **FLARM/GPS fällt aus** | Vario und Lage laufen unverändert weiter. Der Steuerkurs hält sich mit Magnetometer; ohne Magnetometer gilt er nach etwa 2 min als ungültig. Wind wird nach 30 s nicht mehr gesendet; XCSoar zeigt den letzten Wind noch 10 min. Kehrt das GPS zurück, ist alles sofort wieder verfügbar. |
| **Magnetometer** | Mit Bodenkalibrierung (7.4) oder mit dem in einem früheren Flug Gelernten ab dem Start in Gebrauch, sonst kalibriert es sich im Kreisflug gegen den GNSS-Steuerkurs und schaltet sich nach einem Vollkreis ein. Die Richtung des Erdfelds kommt aus dem Erdfeldmodell (nach dem World Magnetic Model) an der GNSS-Position. Nach Kreisen in beide Richtungen kommt die 3D-Kalibrierung hinzu (Verzerrung durch Eisen nahe am Board, `mag_3d`); unplausible Ergebnisse werden verworfen. Bei mehr als 15° Abweichung oder 25 % Feldstärkeänderung schaltet es sich ab, nach 30 s ohne Auffälligkeiten wieder ein. Nach 120 s im abgeschalteten Zustand wird es neu gelernt. |
| **Ballast** | XCSoar sendet den Wasserballast als Anteil (0–1). Mit `fusion_mass` und `fusion_ballast_max` passt sensord_fusion die Anstellwinkel-Schätzung an; ohne beide gilt `fusion_aoa_coeff`. |
| **GPS-Verzögerung** | wird im Kreisflug automatisch gelernt (im Simulator geprüft für 0–1,2 s) |
| **Beschleunigungssensor nicht kalibriert** | Vario läuft (am Boden lernt die Fusion, was der Sensor als 1 g anzeigt). Lage und Wind gehen nicht an XCSoar; das Log nennt die Abhilfe (Abschnitt 7.1). |
| **Gyro-Nullpunkt im Flug** | wird nur im Geradeausflug nachgeführt; nach dem Kreisen erst 10 s später wieder (Kreisflug-Erkennung nach Larus: Beginn über 4°/s, Ende unter 0,5°/s) |

## 9. Konfiguration (`/opt/conf/sensord.conf`)

sensord_fusion liest dieselbe Datei wie der klassische sensord, mit allen
klassischen Einstellungen (Drucksensoren, Kompensation, Temperatursensor).
Die Schlüssel von sensord_fusion stehen im unteren Teil; der klassische
sensord überspringt sie. Für den Normalfall ist keine Änderung nötig. Die
wichtigsten Schlüssel:

| Schlüssel | Standard | Bedeutung |
|---|---|---|
| `sensord_variant classic\|fusion` | `classic` | welches Programm `/opt/bin/sensord` startet; `sensord-variant` setzt diesen Wert |
| `imu_sensor 0x68 1` | an | IMU einschalten (Adresse, I2C-Bus) |
| `vario_fusion classic\|fusion\|larus` | `classic` | gewähltes Vario (2.1); das Menü setzt diesen Wert (`on` = classic, `te` = fusion werden weiter verstanden) |
| `larus_output [port]` | 8880 | Gerät A: alle Daten an XCSoar und der Rückkanal |
| `gnss_input [port]` | 8881 | FLARM-GNSS von XCSoar (Gerät D) |
| `gnss_usb auto\|off\|<gerät>` | `auto` | eigener u-blox-Empfänger (5.4); `auto` = `/dev/gnss-ublox` |
| `larus_nav on\|off` | `on` | mit Single-/Dual-GNSS den Larus-Navigator rechnen lassen (Vario Larus, Rückfall für Lage, Steuerkurs und Wind) |
| `imu_mag on\|off` | on | Magnetometer verwenden |
| `mag_3d on\|off` | `on` | 3D-Kalibrierung des Magnetometers im Steuerkursfilter von sensord_fusion, im Kreisflug in beide Richtungen gelernt |
| `imu_autocal on\|off` | on | Selbstkalibrierung ohne Befehl (sechs Seiten, Roll-Versatz im Flug); die Befehle aus 7.1/7.2/7.4 wirken immer |
| `imu_require_cal on\|off` | on | Lage und Wind erst nach der Kalibrierung des Beschleunigungssensors senden |
| `fusion_aoa_coeff` | 6.0 | Flugzeugmasse / (Flügelfläche · 5,5) in kg/m², ohne Wasser; ±25 % Fehler sind tolerierbar |
| `fusion_mass`, `fusion_ballast_max` | aus | Masse ohne Wasser und Wasser bei 100 % in kg; damit wird der Ballast aus XCSoar verwendet |
| `fusion_tek 1.0\|off` | 1.0 | TEK-Düsen-Kompensationsfaktor, `off` = ohne TEK-Druck |
| `fusion_output_tau` | 0.5 | Glättung des Varios in s |
| `gnss_latency` | 0.3 | Startwert der GPS-Verzögerung in s (wird gelernt) |
| `raw_log [verzeichnis]` | aus | Rohdaten-Log, etwa 35 MB/h; mit eigenem Empfänger zusätzlich `….gnss.csv` (etwa 5 MB/h), damit `fusion_replay -G` auch Larus nachrechnet |
| `imu_orientation`, `imu_rotation` | automatisch | nur für abweichend zusammengebaute Geräte |
| `imu_gyro_bias x y z` | gemessen | fester Gyro-Nullpunkt in °/s |

`xcsoar_port` (4353) gilt nur für den klassischen sensord; sensord_fusion
verbindet sich nicht dorthin.

Nach Änderungen: `systemctl restart sensord`. Nur `vario_fusion` wird auch
ohne Neustart übernommen (`systemctl kill -s HUP sensord`).

## 10. Entwicklung und Auswertung

Unter `tools/` liegen Werkzeuge, mit denen sich Änderungen ohne Hardware
prüfen lassen:

| Werkzeug | Zweck |
|---|---|
| `tools/sim/simulate.py` | Segelflug-Simulator; schreibt Daten im `raw_log`-Format und eine Datei mit den wahren Werten |
| `fusion_replay` (`make fusion_replay`) | rechnet Vario, Lage, Steuerkurs und Wind auf einem Log nach, auch auf echten Flug-Logs |
| `tools/sim/evaluate.py` | Vario-Vergleich klassisch/neu gegen die wahren Werte |
| `tools/sim/evaluate_wind.py` | Steuerkurs, Wind und Magnetometer gegen die wahren Werte |
| `tools/sim/sixpos.py` | Werkstatt-Log: Gerät auf sechs Seiten (Kalibrierung des Beschleunigungssensors) |
| `simulate.py winch` | Windenstart vom Boden (20 s Stand, Anrollen, Steigflug 42°, Ausklinken) und anschließender Flug |
| `simulate.py swing` | am Boden: Flugzeug zweimal im Kreis geschoben (Heck tief, Fläche am Boden), dann Windenstart; für die Magnetometer-Bodenkalibrierung |
| `simulate.py groundcal` | Bodensitzung des Standardablaufs: Fluglage für die Einbaulage, dann Drehung auf dem Hauptrad |
| `simulate.py --gnss10 [--dgnss]` | zusätzlich eigener Empfänger mit 10 Hz (`<prefix>.gnss.csv`), mit `--dgnss` Steuerkurs aus zwei Antennen |
| `fusion_replay -m [-P lat,lon]` | Magnetometer-Bodenkalibrierung am Anfang des Logs; `-P` gibt die Position für das Erdfeld-Modell |
| `fusion_replay -G <prefix>.gnss.csv [-M datei] [-S] [-g t] [-u t]` | rechnet zusätzlich den Larus-Navigator mit Start, Freigabe und Überwachung wie im Gerät (Spalten `l_…`); `-M` lädt und speichert die Magnetometer-Kalibrierung, `-S` ohne Start aus dem Modell von sensord_fusion, `-g`/`-u` Empfänger zur Zeit t ein- bzw. ausstecken |
| `tools/sim/evaluate_larus.py` | Lage, Steuerkurs, Vario und Wind: Larus (10 Hz) gegen die Fusion von sensord_fusion (1 Hz); Zeile „sent“: was XCSoar erhält |
| `test_usb_gnss` (`make test_usb_gnss`) | UBX-Protokoll, Gebrauchsentscheidung und Startdaten des USB-Empfängers über ein Pseudo-Terminal |
| `gnss_live` (`make gnss_live`) | USB-Empfänger am PC: Zeit bis zum ersten Fix, zur sicheren UTC und zum Gebrauch, mit und ohne Startdaten (`-a datei -t`) |

Ein Gerät mit festem Sensorfehler über mehrere Flüge: `simulate.py --device N
--acc-bias 1.0`. `fusion_replay -c datei` wendet eine Kalibrierung an wie
sensord_fusion beim Start; `-C datei` speichert, was im Log gelernt wurde;
`-L` schaltet das Lernen ab.

```
make fusion_replay
python3 tools/sim/sixpos.py /tmp/ws --device 7 --acc-bias 1.0     # Werkstatt
./fusion_replay -C /tmp/cal /tmp/ws.csv > /dev/null
python3 tools/sim/simulate.py swing /tmp/sw --seed 1 --device 7 --acc-bias 1.0
./fusion_replay -m -P 50,8.5 -c /tmp/cal -C /tmp/cal /tmp/sw.csv > /tmp/sw.r.csv   # Bodenkalibrierung
python3 tools/sim/simulate.py xc /tmp/xc --seed 1 --device 7 --acc-bias 1.0
./fusion_replay -c /tmp/cal -P 50,8.5 /tmp/xc.csv > /tmp/xc.r.csv
python3 tools/sim/evaluate_wind.py /tmp/xc.truth.csv /tmp/xc.r.csv --plot /tmp/xc.png
./fusion_replay sensord-raw-<datum>.csv > r.csv     # echter Flug
```

Der Simulator und die sw_tools der Larus-Firmware werden nicht benötigt: Der
Navigator läuft unverändert im Replay, mit denselben Logs wie die Filter von
sensord_fusion.

Algorithmen: [`sensord_fusion_technik.md`](sensord_fusion_technik.md);
Versuchsprotokolle und Ergebnisse: `tools/sim/README.md`.

## 11. Grenzen und offene Punkte

- **Erprobung:** bisher nur im Simulator. Die ersten Flüge sind mit
  `raw_log` und zunächst **Vario Classic** vorgesehen, danach die Auswertung
  der Logs.
- **Vario mit eigenem Empfänger – kein Verfahren überall am besten:** Im
  Simulator (Single-GNSS, air1s) ist das Vario von sensord_fusion nach dem
  Windenstart (0,21–0,24 gegen 0,30–0,32 m/s), im gemischten Flug
  (0,34–0,36 gegen 0,67 m/s) und im Streckenflug (0,32–0,34 gegen
  0,35–0,36 m/s) näher am wahren Steigen, das GNSS/INS-Vario von Larus bei
  starken waagerechten Böen (0,31–0,38 gegen 0,68–0,82 m/s). Drei
  Verfahren für eine selbsttätige Gewichtung beider Varios wurden
  untersucht und verworfen (`tools/sim/README.md`). Deshalb ist das Vario
  wählbar (2.1, 6.2); welches real am besten ist, zeigt der Flugversuch.
- **Steuerkursprüfung (5.5):** Sie braucht Kreisflug; im Geradeausflug lässt
  sich ein Steuerkursfehler nicht vom Wind trennen, es gilt die letzte Prüfung.
  Ein Fehler der zwei Antennen zwischen etwa 1° und 4° wird nicht erkannt
  (darüber verwirft das Steuerkursfilter die Werte ohnehin einzeln). Im
  Simulator gibt es keinen Schiebewinkel; im Flug verschiebt ein
  Schiebewinkel im Kreis das Ergebnis. Die Grenzen (5° Antennen, 8° Filter)
  sind deshalb im Flugversuch zu prüfen.
- **Magnetometer:** Das Steuerkursfilter von sensord_fusion lernt Verschiebung und
  Steuerkursversatz, aber keine richtungsabhängige Verzerrung durch Eisen direkt
  am Board. Die 3D-Magnetometer-Kalibrierung von Larus ist für FLARM-GNSS
  **nicht** übernommen: Sie benötigt einen genauen Steuerkurs als Bezug; mit dem
  1-Hz-GPS wurden Steuerkurs und Wind damit im Simulator schlechter. Wechselnde
  Ströme in der Nähe (Funkgerät beim Senden) können stören; dann schaltet
  sich das Magnetometer ab.
- **Start im Kreis:** Bis zum nächsten ruhigen Geradeausflug sendet Vario Fusion das klassische Vario.
  Ohne Bodenkalibrierung benötigt das Magnetometer nach jedem Start wieder
  einen Vollkreis.
- **GPS-Rate:** FLARM, PowerFLARM und LX PowerMouse geben GPS mit 1 Hz aus
  (FLARM Data Port Specification FTD-012: „Sent once per second“, nicht
  einstellbar). Die schnellen Larus-Algorithmen laufen deshalb nur mit
  eigenem Empfänger.
- **Erdfeld-Modell:** Das Modell der Larus-Quellen deckt acht Gebiete ab;
  außerhalb liefert es keinen Wert. Die Magnetometer-Bodenkalibrierung misst
  dann nur den waagerechten Anteil.
- **XCSoar-Treiber Larus (7.46):** verwendet von `$PLARW` nur den Mittelwind
  (`A`), den Momentanwind nicht; sensord_fusion sendet deshalb nur `A`.
  Ballast kommt als Anteil, nicht als Überladung; deshalb die Schlüssel
  `fusion_mass` und `fusion_ballast_max`.
- **Bekannte Schwächen:** 3–5° Nickfehler beim Anrollen (verschwindet im
  Steigflug); ein blockiertes Staurohr macht Vario Fusion unkompensiert; ein
  Sprung im Gyro-Nullpunkt wird erst nach etwa 95 s erkannt.

## 12. Herkunft und Lizenzen

Die vollständige Zuordnung jedes Verfahrens zu seiner Herkunft und das
Literaturverzeichnis stehen im Technik-Dokument, Abschnitt 15. Kurzfassung:

- **sensord_fusion** ist eine Erweiterung von Openvario/sensord und steht wie
  dieses unter der **GPL-3.0-or-later**. Alle Dateien tragen einen Lizenzkopf
  (C-Dateien den sensord-Kopf, Skripte eine SPDX-Kennung).
- **Larus-Protokoll:** sensord_fusion gibt Daten im **NMEA-Format des
  Larus-Protokolls** (`$PLARV`, `$PLARA`, `$PLARW`, `$PLARB`, `$PLARD`) aus
  und liest `$PLARS`, damit der vorhandene XCSoar-Treiber „Larus“ sie lesen
  kann. Feldinhalte und Bedeutung sind aus dem Larus-Treiber von XCSoar
  abgeleitet (`src/Device/Driver/Larus.cpp`, GPL-2.0-or-later); die
  Protokollbeschreibung ist
  [doc_larus/Larus_NMEA_Protocol.md](https://github.com/larus-breeze/doc_larus/blob/master/documentation/Larus_NMEA_Protocol.md)
  (CC-BY-SA-4.0). Aus dem XCSoar-Treiber ist kein Code übernommen.
- **Larus-Firmware (übertragene Verfahren):** Aus
  [larus-breeze/sw_algorithms_lib](https://github.com/larus-breeze/sw_algorithms_lib)
  (Stand ff3db42), **Copyright Dr. Klaus Schaefer, GPL-3.0-or-later**, sind
  folgende Teile nach C übertragen und angepasst:

  | sensord_fusion | Larus-Vorlage |
  |---|---|
  | `fusion/imu_cal.c`: Kalibrierung des Beschleunigungssensors in 6 Lagen | `NAV_Algorithms/organizer.cpp` `manage_acceleration_calibration`, `organizer.h` `set_acceleration_calibration`, Grenzwerte aus `NAV_tuning_parameters.h` |
  | `fusion/imu_cal.c`: Roll-Versatz im Geradeausflug | `NAV_Algorithms/organizer.cpp` `fine_tune_sensor_orientation` |
  | `fusion/vario_fusion.c`: Kreisflug-Erkennung (4°/s, 0,5°/s, 10 s), Gyro-Nullpunkt nur im Geradeausflug | `NAV_Algorithms/AHRS.cpp` `update_circling_state`, Integrator nur in `STRAIGHT_FLIGHT`; Werte aus `NAV_tuning_parameters.h` |
  | `fusion/larus_nav.cpp`: Aufruf des Navigators | `NAV_Algorithms/organizer.h/.cpp` (`organizer_t`) |

  Die Dateien tragen den Hinweis auf Herkunft und Urheber. Beide Projekte
  stehen unter GPL-3.0-or-later; die übernommenen Teile bleiben unter dieser
  Lizenz. Änderungen gegenüber Larus: automatische Auslösung statt
  Menübefehl, weiteres Fangband und Schräglagenkorrektur bei den sechs
  Lagen, Speicherung in einer Datei, Plausibilitätsprüfungen.
- **Larus-Navigator (Vario Larus, Single-/Dual-GNSS):** Die Quellen in `larus/`
  stammen **unverändert** aus sw_algorithms_lib (Stand ff3db42, Copyright
  Dr. Klaus Schaefer und Larus-Mitwirkende, GPL-3.0-or-later; Liste in
  `larus/README.md`). Enthalten sind Matrixfunktionen aus ARM CMSIS-DSP
  (Copyright ARM Limited, **Apache-2.0**, Lizenztext in
  `larus/ARM_math/LICENSE-Apache-2.0`). `fusion/larus_nav.cpp` ruft sie so auf
  wie `organizer_t` der Larus-Firmware; die Unterschiede zur Firmware stehen
  im Kopf dieser Datei. Das Erdfeld-Modell der Larus-Quellen
  (`earth_induction_model`, nach dem Quelltextkommentar aus dem Modell der
  NOAA abgeleitet) liefert auch die Inklination für die
  Magnetometer-Bodenkalibrierung.
- **Übrige Verfahren** (komplementäres Lagefilter nach Mahony, Kalman-Filter
  für Vertikalkanal, Steuerkurs und Wind, Kreisausgleich der
  Magnetometer-Bodenkalibrierung, Überwachung gegen das klassische Vario)
  sind eigenständige Umsetzungen von Standardverfahren der Fachliteratur;
  Quellen im Technik-Dokument, Abschnitt 15.
- **Paket:** Das Yocto-Rezept deklariert `LICENSE = "GPL-3.0-or-later &
  Apache-2.0"`.
- „Larus“ ist der Name eines Produkts des larus-breeze-Projekts.
  sensord_fusion ist **kein Larus-Produkt** und steht in keiner Verbindung
  zum larus-breeze-Projekt.
- **OpenVario-Protokoll** `$POV`: nur der klassische sensord sendet es.
