# sensord_fusion – Einführung und Anleitung

Stand: 2026-12-08 · Branch `sensord-fusion` (github.com/psierra117/sensord,
auf `master`) · meta-openvario Branch `sensord-fusion` (auf `scarthgap`)

> **Status:** Entwickelt und im Simulator getestet, **noch nicht im Flug
> erprobt**. Das klassische sensord bleibt im Image und ist ab Werk aktiv.
> Man kann jederzeit in XCSoar zurückschalten.

## 1. Worum geht es?

sensord_fusion nutzt Hardware, die im Flugzeug ohnehin vorhanden ist. Das
OpenVario-Sensorboard hat neben den Drucksensoren eine **IMU** (InvenSense
MPU-9150 mit Gyro, Beschleunigungssensor und Magnetometer); das klassische
sensord nutzt sie nicht. Dazu kommen das GPS des FLARM und, als günstige
Erweiterung, ein eigener GPS-Empfänger am USB.

Ziele, nach Priorität:

1. **Ein genaueres und schnelleres Variometer** (Vario Enhanced, in Stufen,
   Abschnitt 2.1).
2. **Genauer Wind**, auch im Geradeausflug, nicht nur im Kreis oder Zickzack
   (Abschnitt 2.3).

Dazu: Lage und Kurs an XCSoar, ein glatterer und schnellerer Track in XCSoar
mit eigenem USB-GPS, Selbstkalibrierung nach Larus.

sensord_fusion spricht mit XCSoar das **Protokoll des Larus-Flugsensors**:
XCSoar sieht es als Gerät mit dem Treiber „Larus“. Eine Larus-Hardware ist
nicht nötig. Mit eigenem USB-GPS rechnet sensord_fusion mit den Verfahren
der Larus-Firmware (Larus-Navigator); sonst mit eigenen Filtern.

sensord_fusion wird **zusammen mit dem klassischen sensord** gebaut und
installiert, aus demselben Repository und demselben Rezept. Der klassische
sensord bleibt unverändert und ist ab Werk aktiv. Welcher von beiden läuft,
wählt man in XCSoar.

## 2. Überblick

```
          Sensorboard (I2C)
  ┌──────────────────────────────┐
  │ 2× MS5611 (statisch, TEK)    │
  │ AMS5915 (Staudruck)          │──┐
  │ MPU-9150 (Gyro, Accel, Mag)  │  │      USB-GPS (u-blox, optional)
  │ Außentemperatur (optional)   │  │            │
  └──────────────────────────────┘  ▼            ▼
                         ┌─────────────────────┐   Port 8880: Vario, Höhe, Fahrt, Lage,
                         │   sensord_fusion    │──────────────▶ Kurs, Wind, Temperatur, Position
                         │                     │◀────────────── XCSoar Gerät A (Larus):
                         │  Vario in Stufen    │                MC, Ballast, Mücken, QNH ($PLARS)
                         │  Lage, Kurs, Wind   │   Port 8881: GPS-Sätze des FLARM
                         └─────────────────────┘◀────────────── XCSoar Gerät D (NMEA output)
```

XCSoar lauscht auf den Ports, sensord_fusion verbindet sich als Client. Fehlt
eine Verbindung, versucht sensord_fusion es alle 2 s erneut. Die Messung
läuft unabhängig davon weiter (auch `raw_log`).

### 2.1 GNSS-Quelle und Vario-Stufen

Was sensord_fusion kann, hängt von der **GNSS-Quelle** ab:

| GNSS-Quelle | Hardware | Rate |
|---|---|---|
| **Dual-GNSS** | 2× u-blox ZED-F9P (Moving Base), Antennen auf der Längsachse, mindestens 1 m auseinander | 10 Hz und Kurs aus zwei Antennen |
| **Single-GNSS** | ein u-blox-Empfänger am USB (ab Generation 7, z. B. M8/M9/M10) | 10 Hz |
| **FLARM-GNSS** | FLARM, PowerFLARM, PowerMouse über den NMEA-Ausgang von XCSoar | 1 Hz |
| **kein GNSS** | – | – |

**Vario Enhanced** arbeitet in drei Stufen. Fehlt die Voraussetzung einer
Stufe, nimmt sensord_fusion automatisch die nächste:

| Stufe | Quellen | Verfahren | Voraussetzung |
|---|---|---|---|
| **1 GNSS/INS** | Single- oder Dual-GNSS, IMU, Drücke | Larus-Navigator: GNSS/INS-Vario | eigener Empfänger in Gebrauch, Larus freigegeben (5.4) |
| **2 IMU/Druck** | IMU, Drücke | unser Kalman-Vario mit IMU | IMU liefert, Fusion stimmt mit dem klassischen Vario überein |
| **3 Classic** | Drücke | wie im klassischen sensord | – |

Das FLARM-GPS (1 Hz, ohne Steigwert) macht das Vario nicht besser; es
verbessert in Stufe 2 Kurs und Wind. Deshalb gibt es dafür keine eigene
Vario-Stufe. **Vario Classic** (im Schnellmenü wählbar) sendet immer
Stufe 3.

### 2.2 Was an XCSoar geht

Alles über Gerät A (Larus-Treiber, Port 8880):

| Satz | Inhalt | Rate | wann |
|---|---|---|---|
| `$PLARV` | Vario der aktiven Stufe, Mittelwert, Druckhöhe, wahre Fahrt (TAS), Lastvielfaches | 20 Hz | immer (ohne TEK-Sensor ohne Vario) |
| `$PLARA` | Quer- und Längsneigung, Kurs | 10 Hz | Lage freigegeben, Beschleunigungssensor kalibriert |
| `$PLARW` | Wind (Mittel) | 1 Hz | Wind bekannt |
| `$PLARB` | Bordspannung, Außentemperatur und Feuchte (falls Sensor) | 1 Hz | immer |
| `$PLARD` | Luftdichte (gemessen oder geschätzt) | 1 Hz | immer |
| `$GPRMC`, `$GPGGA` | Position des eigenen Empfängers | 10 Hz | Single-/Dual-GNSS in Gebrauch |

Zurück kommt `$PLARS,H,…`: MacCready, Wasserballast (Anteil 0–1), Mücken,
QNH. XCSoar sendet sie beim Start und bei jeder Änderung. sensord_fusion nutzt
den **Ballast** für die Anstellwinkel-Schätzung (braucht `fusion_mass` und
`fusion_ballast_max`, Abschnitt 9) und zeigt die übrigen im Status.

Fehlt etwas (Rückfallstufe), wird es weggelassen: XCSoar nimmt es dann von
einem anderen Gerät (Position vom FLARM) oder rechnet selbst (Wind im
Kreisflug).

### 2.3 Wind: welche Sensoren, welche Güte

Wind = Geschwindigkeit über Grund (GNSS) − Fahrt durch die Luft als Vektor
(wahre Fahrt in Richtung des Rumpfkurses). Gebraucht werden also
GNSS-Geschwindigkeit, Staudruck mit Dichte und vor allem der **Kurs**:
1° Kursfehler ergibt bei 100 km/h etwa 0,5 m/s Querwindfehler.

| Quellen | Wind im Geradeausflug | Güte (Simulator) |
|---|---|---|
| Dual-GNSS + IMU | ja, sofort | am besten in Turbulenz (Kurs 0,1–0,2°) |
| FLARM- oder Single-GNSS + IMU + kalibriertes Magnetometer | ja | Kurs etwa 1°, Wind etwa 0,5 m/s |
| GNSS + IMU ohne Magnetometer | nur einige Minuten nach Kurven | Kurs driftet ohne Kurven weg |
| nur GNSS | nein | Kreiswind macht XCSoar selbst |
| Staurohr blockiert | kein Wind | – |

Die **Magnetometer-Bodenkalibrierung** (7.4) macht den Kurs von Anfang an
brauchbar: im Simulator 3–4° statt 7–20° in den ersten zwei Minuten.

### 2.4 Wofür die Lage (AHRS)?

- **Intern unverzichtbar:** Das Trägheitsvario dreht die Beschleunigung mit
  der Lage in die Senkrechte; der Wind braucht Lage und Kurs.
- **An XCSoar (`$PLARA`):** Zusatz, z. B. für den künstlichen Horizont.
  Nicht zugelassen, nicht für Wolkenflug.
- **Zwei Antennen** bringen vor allem genauen Kurs und damit Wind im
  Geradeausflug; für das Vario bringen sie wenig.

### 2.5 Bausteine im Code

| Datei | Aufgabe |
|---|---|
| `fusion/mpu9150.c` | IMU-Treiber, Einbaulage, Gyro-Kalibrierung, Magnetometer (AK8975) |
| `fusion/vario_fusion.c` | Lage (Mahony-Filter) und Kalman-Filter für Höhe, Steigen, Fahrt und Anstellwinkel; daraus das TE-Vario (Stufe 2) |
| `fusion/heading_wind.c` | erweitertes Kalman-Filter (12 Zustände) für Kurs, Wind, Magnetometer-Modell und GPS-Verzögerung |
| `fusion/imu_cal.c` | Selbstkalibrierung nach Larus: Beschleunigungssensor (6 Lagen), Einbaulage; Speicherung in `<config>.cal` |
| `fusion/mag_ground.c` | Magnetometer-Bodenkalibrierung (Kompass kompensieren, 7.4) |
| `fusion/imu_eeprom.c` | Kalibrierung im EEPROM des Sensorboards |
| `fusion/usb_gnss.c` | eigener u-blox-Empfänger am USB (5.4) |
| `fusion/larus_nav.cpp` | bindet den Larus-Navigator an (Stufe 1, 5.4) |
| `fusion/larus_guard.c` | Start, Freigabe und Überwachung des Larus-Navigators |
| `larus/` | Quellen des Larus-Navigators, **unverändert** aus sw_algorithms_lib (siehe `larus/README.md`) |
| `fusion/xcsoar_link.c` | nicht blockierende TCP-Verbindungen zu XCSoar |
| `fusion/nmea.c` | Larus-Sätze (`$PLARV`, `$PLARA`, `$PLARW`, `$PLARB`, `$PLARD`); liest `$GPRMC` und `$PLARS` |
| `fusion/main.c` | Messschleife (12,5 ms), Stufenwahl, Konfiguration, Logs, Signale |
| `tools/` | Simulator, Replay und Auswertung (siehe Abschnitt 10) |
| `openvario/` | Startskript, Umschalter, Kalibrierskripte, XCSoar-Werkzeuge, `Fusion.xci` |

Die Dateien im Hauptordner sind der **klassische sensord, unverändert**
wie im offiziellen `master`. sensord_fusion hat eigene Fassungen von
`main.c`, `nmea.c`, `24c16.c`, `cmdline_parser.c` und `configfile_parser.c`
in `fusion/` und nutzt die Treiber der Drucksensoren gemeinsam mit dem
klassischen sensord, ohne sie zu ändern.

## 3. Funktionen im Vergleich

| Funktion | sensord (Original) | sensord_fusion |
|---|---|---|
| Vario | Kalman-Filter auf TEK-Druck | **Classic** (wie Original) oder **Enhanced** in Stufen (2.1), umschaltbar im Flug |
| XCSoar-Gerät | OpenVario, Port 4353 | Larus, Port 8880 |
| Höhe, Fahrt | Drücke (`$POV`) | Druckhöhe und TAS (`$PLARV`) |
| Temperatur, Spannung | ja | ja (`$PLARB`); Temperatur auch für die Luftdichte |
| Lage, Kurs | – | ja (`$PLARA`) |
| Wind | – | ja (`$PLARW`), in allen Flugphasen |
| Position | – | mit eigenem USB-GPS 10 Hz (`$GPRMC`/`$GPGGA`) |
| Ballast aus XCSoar | – | ja (`$PLARS`), für die Anstellwinkel-Schätzung |
| Rohdaten-Log | – | optional (`raw_log`) |

Ergebnisse im Simulator (Mittel über mehrere Flüge, Stufe 2):
- **Vario-Verzögerung:** im Bart etwa 0,5 s statt 1,5 s.
- **Fehler in Turbulenz:** etwa ein Drittel kleiner.
- **Kursfehler:** etwa 1° (FLARM-GNSS), mit zwei Antennen in Turbulenz 0,1°.
- **Windfehler:** etwa 0,5 m/s.

### 3.1 Ausbaustufen

| Ausbau | Aufwand | Gewinn |
|---|---|---|
| nur OpenVario mit IMU | – | Vario Stufe 2, Lage; Wind nur mit GNSS |
| + FLARM über NMEA output | Konfiguration (Gerät D) | Kurs und Wind auch im Geradeausflug |
| + Magnetometer-Bodenkalibrierung | Flugzeug einmal auf dem Hauptrad drehen | Kurs und Wind von Anfang an |
| + Single-GNSS am USB | ca. 20–40 €, Antenne mit freier Sicht | Vario Stufe 1, glatterer und schnellerer Track, Erdfeld-Modell |
| + Dual-GNSS | ca. 400–500 €, zwei Antennen ≥ 1 m auf der Längsachse | Kurs ohne Magnetometer, bester Wind |
| + Außentemperatur | ca. 10 €, Kabel zum Lufteinlass | etwas genauere Dichte und TAS (7.5) |

## 4. Installation

Das Rezept `sensord-fusion_0.1.0.bb` von meta-openvario (Paket
`sensord-fusion`, ersetzt im Image das Paket `sensord`) baut beide Programme
(`make`) und installiert sie mit `make install-openvario`. Es gibt **einen Dienst**
(`sensord.service`) und **eine Konfiguration** (`/opt/conf/sensord.conf`):

| | klassischer sensord | sensord_fusion |
|---|---|---|
| Programm | `/opt/bin/sensord_classic` | `/opt/bin/sensord_fusion` |
| Auswahl in `sensord.conf` | `sensord_variant classic` (ab Werk) | `sensord_variant fusion` |
| Dienst | `sensord.service` | `sensord.service` |
| XCSoar-Gerät | Port 4353, OpenVario (Gerät B) | Port 8880, Larus (Gerät A) |
| Kalibrierung Drucksensoren | `sensorcal` | `sensorcal` |

`/opt/bin/sensord` ist ein kleines Startskript: Es liest `sensord_variant`
aus der Konfiguration und startet das passende Programm mit denselben
Argumenten. Fehlt die Zeile, läuft der klassische sensord. Der klassische
sensord liest die Zeilen von sensord_fusion nicht; er sieht in der
Konfiguration genau dieselben Einstellungen wie bisher.

Weil es nur einen Dienst gibt, funktioniert alles, was das System mit
`sensord.service` macht, für beide gleich: *System Services* in XCSoar, die
Sensor-Kalibrierung unter *System Tools* (stoppt sensord vorher) und die
Sicherung des Dienstzustands bei einem Systemupdate. `sensord.conf` liegt
auf der Datenpartition; die Wahl und die IMU-Kalibrierung (`sensord.cal`
daneben) überstehen damit auch ein Systemupdate.

Dazu gehören:
- `/usr/bin/sensord-variant classic|fusion|status`: wählt das Programm
  und startet sensord neu.
- `/usr/bin/sensord-fusion-vario-mode`: schaltet das Vario von
  sensord_fusion um (6.2).
- `/usr/bin/sensord-fusion-imucal`: IMU-Kalibrierung (7.1, 7.2, 7.4).
- sieben Einträge in den XCSoar *System Tools*
  (`/usr/libexec/xcsoar/system-tools`): sensord wählen und
  IMU-Kalibrierung.
- `/usr/bin/sensord-fusion-xcsoar status|toggle` und zwei Lua-Skripte in
  `/usr/share/sensord-fusion` für das Schnellmenü (6.2).
- die udev-Regel `/etc/udev/rules.d/99-sensord-gnss.rules` für einen
  u-blox-Empfänger am USB (5.4).
- die XCSoar-Menüdatei `Fusion.xci` mit den Einträgen Vario Classic/Enh.
  und Fusion Status (6.2).
  Das OpenVario-Menü kopiert sie beim nächsten Start nach
  `data/XCSoarData/input/`.

Das XCSoar-Profil, das OpenVario-Menü, `sensord.service` und XCSoar selbst
bleiben unverändert.

**variod:** sensord_fusion ist nicht für variod gemacht. `sensord-variant
fusion` schaltet variod ab (wie das OpenVario-Menü es tut, wenn XCSoar
gewählt ist). Für OpenSoar bleibt alles wie bisher: der klassische sensord
mit variod. `sensord-variant classic` schaltet variod deshalb wieder ein,
wenn OpenSoar die gewählte Anwendung ist. sensord_fusion zusammen mit
OpenSoar wird nicht unterstützt.

**Alte Konfiguration:** Eine `sensord.conf` von vor sensord_fusion hat keine
IMU-Zeilen. `sensord-variant fusion` ergänzt dann die Standardwerte
(`imu_sensor`, `vario_fusion on`, Ports 4353/8880/8881).

## 5. Einrichtung in XCSoar

### 5.1 Geräte

Die Geräte werden **von Hand** unter *Konfiguration → Geräte* eingetragen,
jeweils mit Port-Typ **„TCP port“**. Das Paket ändert das XCSoar-Profil
nicht.

| Gerät | Port | Treiber | Zweck |
|---|---|---|---|
| A | 8880 | Larus | sensord_fusion: alles (Hauptquelle), Rückkanal MC/Ballast/Mücken/QNH |
| B | 4353 | OpenVario | **nur nötig, wenn auf den klassischen sensord umgeschaltet wird** |
| C | – | FLARM | das FLARM, wie bisher (serielle Schnittstelle); Rückfall für die Position |
| D | 8881 | NMEA output | leitet die FLARM-Daten (GPS) an sensord_fusion weiter |

XCSoar nimmt jeden Wert vom ersten Gerät der Liste, das ihn gültig liefert.
Läuft sensord_fusion, liefert A; läuft der klassische sensord, liefert B.
Alle Geräte können dauerhaft eingetragen bleiben; das jeweils andere bleibt
ohne Verbindung.

**Gerät B prüfen:** Das OpenVario-Standardprofil trägt für den sensord-Port
**4352** ein. Das ist der Port, an den variod weiterleitet. Ist XCSoar als
Programm gewählt, schaltet das OpenVario-Menü variod ab, und der klassische
sensord sendet direkt an **4353**. Für den klassischen sensord also 4353
eintragen.

XCSoar bietet für „TCP port“ nur feste Portnummern an (4353, 4352, 10110,
2000, 4000, 23, 8880, 8881, 8882). 4352 bleibt frei, den braucht variod
unter OpenSoar.

Kurz zum Eintragen:

1. *Konfiguration → Geräte*, Gerät **A**: „TCP port“, Port 8880, Treiber
   Larus.
2. Gerät **B** (nur für den klassischen sensord): „TCP port“, Port 4353,
   Treiber OpenVario.
3. Gerät **C** (FLARM) bleibt, wie es ist.
4. Gerät **D**: „TCP port“, Port 8881, Treiber NMEA output.

### 5.2 Wind

Unter *Konfiguration → Glide Computer → Wind* muss **„External wind“** an
sein. Das ist der XCSoar-Standard. Dann verwendet XCSoar den Wind von
sensord_fusion.

### 5.3 Menüdatei

Unter *Konfiguration → System → Language, Input → Events* wählt man
**`Fusion.xci`**. Das Feld erscheint nur im Experten-Modus. Mit
`openvario.xci` hat man wieder das Original-Menü.

### 5.4 Eigenes GPS über USB: Single- und Dual-GNSS (optional)

Ein u-blox-Empfänger am USB des OpenVario ersetzt das GPS des FLARM,
solange er gut genug ist:

| Bedingung | Wert |
|---|---|
| Fix | 3D, gnssFixOK |
| Satelliten | mindestens 6 |
| Genauigkeit | Geschwindigkeit ≤ 0,5 m/s, Position ≤ 10 m |
| Rate | mindestens 8 Hz |
| Uhrzeit | UTC sicher (Schaltsekunden bekannt) |
| Dauer | 10 s ununterbrochen gut |

Nach einem Kaltstart kennt der Empfänger die Schaltsekunden noch nicht und
sendet eine falsche Uhrzeit (VK-162 am PC gemessen: 2 s, nach 4 min
richtig; bis zu 12,5 min möglich). So lange zeigt der Status „waiting for
UTC (leap seconds)“ und XCSoar nutzt das FLARM.

- Dann sendet sensord_fusion die Position als `$GPRMC` und `$GPGGA`
  (10 Hz) über Gerät A. XCSoar nimmt die Position vom ersten Gerät der
  Liste, das eine gültige hat; A steht vor dem FLARM (C). Das FLARM bleibt
  eingetragen und ist der Rückfall. Der Track in XCSoar wird dadurch
  glatter und folgt schneller.
- Wird der Empfänger 1 s lang schlecht, liefert 0,5 s nichts oder wird
  abgezogen, sendet sensord_fusion einmal „kein Fix“. XCSoar nimmt dann
  sofort wieder das FLARM, und sensord_fusion auch (FLARM-GNSS).
- XCSoars „NMEA output“ (Gerät D) schickt dabei auch unsere eigene
  Position an sensord_fusion zurück. sensord_fusion verwirft deshalb Port
  8881, solange der USB-Empfänger genutzt wird, und noch 3 s danach.

**Empfänger:** u-blox ab Generation 7 (NAV-PVT), z. B. VK-162 (u-blox 7),
M10, ZED-F9P. sensord_fusion stellt den Empfänger bei jedem Anstecken ein,
nur im RAM, nie in seinem Flash: 10 Hz, NAV-PVT, Dynamikmodell „Airborne
< 4 g“, NMEA aus. Ein Empfänger mit eigenem USB (Hersteller-ID 1546)
erscheint über eine udev-Regel als `/dev/gnss-ublox` und wird ohne
Einstellung gefunden (`gnss_usb auto`). Hinter einem USB-UART-Adapter
(CH340, CP2102) das Gerät in `sensord.conf` angeben, z. B.
`gnss_usb /dev/ttyUSB0`; sensord_fusion sucht dann die Baudrate (115200,
38400, 9600) und stellt den Empfänger auf 115200. Achtung: nicht das
Gerät des FLARM-Kabels eintragen.

**Dual-GNSS (2× ZED-F9P, Moving Base):** Sendet der Empfänger
NAV-RELPOSNED, wird der Kurs aus beiden Antennen genutzt. Die Empfänger
müssen dafür vorher eingerichtet sein (wie bei Larus). Die zweite Antenne
muss auf der Längsachse sitzen (vor oder hinter der ersten), mindestens
1 m entfernt; Versatz nach rechts oder unten ist noch nicht einstellbar.

**Verfahren: der Larus-Navigator (Vario-Stufe 1).** Mit dem eigenen
Empfänger rechnet sensord_fusion mit den Verfahren der Larus-Firmware. Die
Quellen liegen unverändert in `larus/`:

| Größe | Verfahren (Larus) |
|---|---|
| Lage | AHRS mit GNSS-Beschleunigung (10 Hz); mit zwei Antennen zusätzlich der Kurs aus D-GNSS |
| Kurs | Dual-GNSS: aus zwei Antennen; Single-GNSS: Magnetometer mit 3D-Kalibrierung und Erdfeld-Modell (Deklination und Inklination aus der Position) |
| Vario | GNSS/INS-Vario (3D-Geschwindigkeit des Empfängers, Beschleunigung, Druckhöhe), fahrtkompensiert |
| Wind | Larus-Windbeobachter (Mittel an XCSoar) |

- **Start:** Am Boden startet Larus wie in der Firmware (Lage aus
  Beschleunigung und Magnetometer, mit zwei Antennen Kurs aus D-GNSS). Im
  Flug (Empfänger eingesteckt oder wieder gut) übernimmt es die Lage unserer
  Fusion, sobald diese freigegeben ist, und den Kurs aus zwei Antennen oder
  aus unserem Filter. Ist unsere Fusion noch nicht freigegeben, wartet Larus
  auf ruhigen Geradeausflug. Der Firmware-Start im Kreis oder in Turbulenz
  würde eine falsche Lage übernehmen.
- **Freigabe:** Larus wird erst genutzt, wenn 5 s lang sein Vario mit dem
  klassischen **und** seine Lage mit unserer Fusion übereinstimmen
  (3-s-Mittel unter 1 m/s bzw. 5°).
- **Single-GNSS zusätzlich:** Larus wird nur genutzt, solange sein Kurs mit
  unserem übereinstimmt (3-s-Mittel unter 3° für 5 s; über 6° sofort wieder
  unsere Werte). Grund: Das GNSS/INS-Vario rechnet mit dem Larus-Wind; ein
  Kursfehler verdirbt Wind **und** Vario. Im Simulator war der Larus-Kurs
  mit einer Antenne im ersten Flug 4–5° falsch und das Vario schlechter als
  unseres. Ohne Magnetometer-Kalibrierung wird Larus mit einer Antenne nicht
  genutzt.
- **Überwachung:** Weicht die Lage im 3-s-Mittel um mehr als 8° ab, gehen
  sofort wieder unsere Werte hinaus, bis Larus 5 s lang übereinstimmt.
  Dauerhafte Abweichung (30-s-Mittel: Vario über 3 m/s oder Lage über 10°)
  startet Larus neu; nach drei Neustarts ist es aus, bis der Empfänger das
  nächste Mal in Gebrauch kommt.
- **An- und Abstecken im Flug** ist damit vorgesehen. Abziehen: sofort
  „kein Fix“ an XCSoar, unsere Werte übernehmen (Stufe 2); Vario, Lage und
  Wind können dabei ein wenig springen.
- Lage, Kurs und Wind gehen wie immer nur mit kalibriertem
  Beschleunigungssensor hinaus. Das Vario von Larus nur mit **Vario
  Enhanced**.
- Unsere Filter laufen daneben weiter und bekommen die USB-Geschwindigkeit
  einmal pro Sekunde.
- **Magnetometer (nur Single-GNSS):** Larus lernt die 3D-Kalibrierung beim
  Kreisen in beide Richtungen. Startwert ist die Bodenkalibrierung (7.4),
  sonst unser Magnetometer-Modell, sobald dieses eingeschaltet ist. Das
  Ergebnis wird nach jeder neuen Berechnung in `<config>.larus` neben
  `sensord.conf` gespeichert und beim nächsten Start geladen.
- Abschalten (nur USB-GPS für XCSoar, unsere Filter): `larus_nav off`.

Simulator-Ergebnisse und Unterschiede zur Larus-Firmware: Abschnitt 11 und
`tools/sim/README.md`.

## 6. Bedienung

### 6.1 Welcher sensord läuft (nur am Boden)

Umgeschaltet wird nur unter *Konfiguration → Setup → System Tools*:

| Eintrag | Wirkung |
|---|---|
| **Sensor daemon: sensord fusion** | startet sensord als sensord_fusion neu, schaltet variod ab |
| **Sensor daemon: classic sensord** | startet sensord als klassischen sensord neu; mit OpenSoar wieder mit variod |

- Im Flug sperrt XCSoar die System Tools. Absichtlich gibt es dafür keinen
  Eintrag im Schnellmenü, damit niemand im Flug aus Versehen den Dienst wechselt.
- Beim Umschalten fehlt das Vario 1–2 s.
- Die Wahl steht in `sensord.conf` und bleibt nach dem Ausschalten und nach
  einem Systemupdate erhalten.
- Der klassische sensord braucht Gerät B (5.1).

### 6.2 Schnellmenü: Vario Classic/Enhanced und Fusion Status (auch im Flug)

Mit `Fusion.xci` hat das Schnellmenü, das **F1** öffnet (auch die Taste F1
des Knüppels), am Ende zwei eigene Einträge. Man wählt sie mit den
Cursortasten und Enter, wie die übrigen Einträge dort; im Vario-Untermenü
liegt nichts von sensord_fusion.

| Eintrag | Wirkung |
|---|---|
| **Vario Classic/Enh.** | schaltet das Vario von sensord_fusion um und zeigt danach in einem Fenster, welches Vario gewählt ist, und den Status |
| **Fusion Status** | zeigt, was sensord_fusion gerade nutzt und sendet |

Das Fenster schließt man mit Enter (OK).

**Vario-Modi:**

| Modus | XCSoar bekommt |
|---|---|
| **Classic** | immer Stufe 3: das Vario wie vom klassischen sensord (nur Drücke) |
| **Enhanced** | die beste bereite Stufe (2.1) |

- Jeder Druck wechselt den Modus, sofort und ohne Neustart; das geht auch
  im Flug. Lage, Kurs und Wind laufen in beiden Modi weiter.
- Ab Werk ist **Classic** eingestellt.
- Läuft der klassische sensord, hat der Eintrag keine Funktion; das Fenster
  sagt das.

**Fusion Status** zeigt Zeile für Zeile, wie weit die Fusion arbeitet:

| Zeile | Mögliche Werte |
|---|---|
| `XCSoar device A` | Port 8880 verbunden · nicht verbunden |
| `GNSS source` | Dual-GNSS (USB) · Single-GNSS (USB) · FLARM-GNSS · none |
| `Vario` | Classic (gewählt) · Enhanced, Stufe 1 GNSS/INS (Larus) · Stufe 2 IMU/pressure · Stufe 3 Classic (mit Grund: IMU ohne Daten, wartet auf ruhigen Flug, Vergleich mit dem klassischen Vario läuft, wich ab – bis zum Neustart klassisch) |
| `IMU` | ok · keine Daten · Lage im Panel noch nicht erkannt |
| `Accelerometer` | kalibriert (6 Seiten) · nicht kalibriert |
| `Mounting` | Bodenmessung · nicht gemessen (Brett als waagerecht angenommen) |
| `XCSoar` | MC, Ballast, Mücken, QNH, wie XCSoar sie gesendet hat |
| `Outside air` | Außentemperatur (nur mit Sensor) |
| `Attitude` | gesendet · nicht gesendet (Gerät A nicht verbunden, nicht kalibriert, wartet …) |
| `Larus` | nur mit USB-GPS: in Gebrauch (Kurs aus zwei Antennen oder GNSS + Magnetometer; Magnetometer: nicht kalibriert · aus unserem Modell · gespeichert · in diesem Flug kalibriert) · läuft, Vergleich mit dem klassischen Vario und unserer Lage · nicht genutzt: eine Antenne und Kurs weicht von unserem ab · wartet auf Geradeausflug oder unsere Freigabe · wartet auf IMU · aus (`larus_nav off` oder dreimal abgewichen) |
| `Heading` | Larus (zwei Antennen / GNSS + Magnetometer) · GPS + IMU (+ Magnetometer) · noch nicht (braucht GPS und Fahrt) |
| `Wind` | Larus (Mittel) · gesendet · nicht gesendet |
| `USB GNSS` | Empfänger, Fix, Satelliten, Rate, Geschwindigkeitsgenauigkeit; „in use (Single-GNSS)“ / „(Dual-GNSS)“ · „good, waiting 10 s“ · „not good enough“ (nur mit `gnss_usb`) |
| `GPS` | eigener Empfänger an XCSoar über Gerät A · FLARM-RMC über XCSoar-Port 8881 mit Alter in s · Port nicht verbunden · noch kein RMC |

sensord_fusion schreibt diese Zusammenfassung jede Sekunde nach
`/run/sensord-fusion-status`. Auf der Shell zeigt sie
`sensord-fusion-xcsoar status`.

**Technik:** Die Einträge starten Lua-Skripte aus
`/usr/share/sensord-fusion`. XCSoar selbst bleibt unverändert. Ein Skript
ruft `sensord-fusion-xcsoar` auf und zeigt dessen Ausgabe mit `alert()`.
Weil das Lua von XCSoar keine Dateien lesen kann, liest es die Ausgabe über
seinen HTTP-Client (`file://`).

### 6.3 Notfall

Verhält sich das Vario mit IMU im Flug nicht wie erwartet: im Schnellmenü
**Vario Classic/Enh.** wählen, bis das Fenster CLASSIC meldet. Am Boden
schaltet *System Tools* > „Sensor daemon: classic sensord“ zurück auf das
unveränderte klassische sensord (Gerät B nötig). Neu flashen ist dafür
nicht nötig.

## 7. Erster Test am Boden

1. **sensord fusion** wählen (*System Tools* > „Sensor daemon: sensord
   fusion“).
2. Ein paar Sekunden **stillhalten**: sensord_fusion kalibriert den Gyro und
   erkennt die Einbaulage. Eine Fläche am Boden oder ein tiefes Heck stören
   nicht.
   Lage, Kurs und Wind gehen erst an XCSoar, wenn der Beschleunigungssensor
   kalibriert ist. Beim ersten Mal also zuerst Abschnitt 7.1 durchführen.
3. **Nase anheben:** Der Längsneigungswinkel muss positiv werden. Prüfen lässt
   sich das im XCSoar-Gerätemonitor von Gerät A in `$PLARA,<roll>,<pitch>,…`.
4. **Rechte Fläche absenken:** Der Querneigungswinkel muss positiv werden.
5. **Vario und Höhe:** Im Gerätemonitor von Gerät A kommt `$PLARV` mit
   20 Hz; XCSoar zeigt Vario und Druckhöhe.
6. **Rückkanal:** Ballast oder MacCready in XCSoar ändern; im Fusion Status
   erscheint die Zeile `XCSoar: MC …, ballast …`.
7. **GPS-Empfang abwarten** und das Flugzeug drehen oder schieben: Das
   Kursfeld in `$PLARA` wird gefüllt. Ohne Bodenkalibrierung (7.4) braucht
   es GPS und Fahrt, am Boden also eventuell erst im Flug.
8. **Log ansehen** (nur mit Shell-Zugang):
   ```
   journalctl -u sensord -b
   ```
   Dort stehen erkannte Einbaulage, Gyro-Nullpunkt, „Vario fusion: aligned“,
   Verbindungen, Einstellungen aus XCSoar und Magnetometer-Status.

### 7.1 Einmalig: Beschleunigungssensor kalibrieren

Der Beschleunigungssensor des MPU-9150 darf laut Datenblatt ab Werk bis zu
0,08 g (X, Y) bzw. 0,15 g (Z) Nullpunktfehler haben. Das sind mehrere Grad
Lagefehler, die Kurs und Wind deutlich verschlechtern. Im Simulator war der
Windfehler damit 3- bis 6-mal so groß. Deshalb gilt:

- **Ohne Kalibrierung** sendet sensord_fusion **keine Lage und keinen Wind**
  an XCSoar (`imu_require_cal`). Das Vario funktioniert trotzdem.
- Die Kalibrierung braucht man **einmal pro Gerät**, nicht pro Flugzeug. Sie
  gilt sofort, ein Neustart ist nicht nötig.

**Bedienung:**

- In **XCSoar** unter *Konfiguration → Setup → System Tools*. Dort stehen
  fünf Einträge:
  - **IMU calibration: status**: zeigt den Stand.
  - **IMU calibration: six sides**: startet die sechs Seiten und zeigt den
    Fortschritt, bis alle gemessen sind.
  - **IMU calibration: mounting**: misst die Einbaulage am Boden (7.2).
  - **IMU calibration: magnetometer**: Kompass am Boden kompensieren (7.4).
  - **IMU calibration: reset**: löscht die Kalibrierung.

  Jeder Eintrag fragt vorher nach und zeigt dabei die Anleitung. Im Flug
  sperrt XCSoar die System Tools. Die Anzeige endet von selbst, wenn die
  Messung fertig ist; „Cancel“ bricht nur die Anzeige ab, nicht die Messung.
- Auf der Shell geht dasselbe mit
  `sensord-fusion-imucal status|watch|start|mount|compass|reset|menu`.

**Ablauf** (Verfahren aus der Larus-Firmware):

1. **sensord fusion** muss laufen. Das Gerät ausbauen, die Kabel können
   dranbleiben. Ein Tisch genügt, er muss nicht exakt waagerecht sein.
2. In XCSoar *System Tools* > **IMU calibration: six sides** wählen. Die
   Anzeige bleibt offen, bis alle Seiten gemessen sind.
3. Das Gerät nacheinander auf **alle sechs Seiten** legen und jeweils **5 s
   still** liegen lassen. Die Reihenfolge ist egal, bis 10° schief ist in
   Ordnung. Die Anzeige zeigt, was erledigt ist, wie das Gerät gerade liegt
   und welche Seite noch fehlt:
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
   „now: … done, turn to a missing side“ heißt: Diese Seite ist fertig, die
   nächste nehmen. Wenn das Gerät auf dem Display liegt, ist der Bildschirm
   nicht zu sehen. Dann einfach 5 s zählen.
4. Nach der sechsten Seite wird gerechnet. **Gut war es**, wenn dasteht:
   ```
   Accelerometer: CALIBRATED (just now)
     offset +0.312 -0.540 +0.871 m/s2, gain 0.9981 1.0023 0.9968
   Six sides: complete, calibration in use
   ```
   Plausibel sind Offsets unter 2 m/s² und Verstärkungen zwischen 0,95 und
   1,05. Werte außerhalb von 0,2 g bzw. 0,9–1,1 lehnt sensord_fusion selbst ab
   („implausible, discarded“). War eine Seite zu schief, steht unter
   „Last message“ „… was tilted by … deg, please repeat it“, und diese Seite
   ist wieder ohne Haken.

   Im Simulator lag die Genauigkeit bei 3 mm/s².
5. Die Werte stehen im EEPROM des Sensorboards und zusätzlich in
   `sensord.cal` neben `sensord.conf` (Zeile `acc`), siehe 7.3.

**Zurücksetzen:** *System Tools* > **IMU calibration: reset**, oder
`sensord-fusion-imucal reset`. Das löscht die `.cal`-Datei und den Block im
EEPROM des Sensorboards (Beschleunigungssensor und Einbaulage), die
Magnetometer-Kalibrierung von Larus (`sensord.larus`) und startet
sensord_fusion neu.
**Six sides** dagegen beginnt nur die sechs Seiten von vorn; die alte
Kalibrierung bleibt aktiv, bis die neue fertig ist.

Die Kalibrierung läuft auch ohne Start-Befehl, sobald das Gerät am Boden
ruhig auf einer Seite liegt (`imu_autocal`). Der Befehl setzt nur die bisher
gesammelten Seiten zurück.

### 7.2 Einbaulage

Ist das Instrumentenbrett geneigt, zeigt die IMU die Lage des Bretts statt
der des Flugzeugs. Bei 10° Neigung stünde der Horizont in XCSoar dauerhaft
10° nase-hoch, und der Kurs wäre im Kreis um mehrere Grad falsch (im
Simulator 4–5° statt 1,5°). Wind und Vario stört das kaum. Die Messung
setzt den kalibrierten Beschleunigungssensor voraus (7.1).

**Am Boden messen (einmal pro Einbau):**

1. Gerät eingebaut, sensord fusion läuft.
2. **Flächen waagerecht** stellen. Am einfachsten auf ebenem Boden beide
   Flächenspitzen auf gleiche Höhe bringen. Bei 15 m Spannweite entspricht
   1 cm Höhenunterschied 0,08°; 5 cm ergeben also 0,4°.
3. **Heck anheben**, bis das Flugzeug in Fluglage steht: Die Bezugslinie aus
   dem Wägebericht bzw. Flughandbuch soll waagerecht sein (z. B. Keil auf dem
   Rumpfrücken). Das ist die Lage, in der der Horizont später 0° zeigen soll.
4. *System Tools* > **IMU calibration: mounting** wählen.
   Danach 10 s niemand anfassen und nicht im Cockpit bewegen. Bewegung
   startet die 10 s neu; nach 60 s ohne Ruhe bricht die Messung ab.
5. Ergebnis: `Mounting: roll +0.4 pitch +11.2 deg (ground measurement)`. Es
   gilt sofort und wird gespeichert. Ist der Wert über 30°, wird die Messung
   abgelehnt.

**Ohne Bodenmessung** gilt das Instrumentenbrett als waagerecht; der Status
sagt „not measured (panel taken as level)“. Lage und Wind gehen trotzdem
hinaus, nur mit dem Fehler der Brettneigung.

**Im Flug** wird nur ein **Roll-Offset von höchstens ±2°** gelernt, und nur
auf eine Bodenmessung: Nicht jedes Flugzeug fliegt geradeaus genau
flächeneben (Seitenwind am Boden bei der Messung, Trimmung, Schiebeflug).
Gezählt wird ruhiger Geradeausflug (unter 2°/s Drehrate, ±10 % Last, jedes
Stück erst nach 5 s Ruhe); nach insgesamt 120 s wird der Offset gespeichert
und gilt ab dem nächsten Start. Die Längsneigung bleibt wie gemessen, denn
die Rumpflage im Geradeausflug hängt von der Fahrt ab und ist kein guter
Bezug. Erreicht der Offset 2°, meldet der Status „repeat the ground
measurement“. Eine neue Bodenmessung verwirft den Offset.

### 7.3 Speicherort

Die Datei heißt `sensord.cal` und liegt neben `sensord.conf`. Auf dem
OpenVario ist `/opt/conf/sensord.conf` ein Link auf die Datenpartition;
sensord_fusion legt die Datei neben das Ziel des Links. Sie übersteht damit
ein Systemupdate.

| Was | EEPROM Sensorboard | `sensord.cal` |
|---|---|---|
| Beschleunigungssensor (sechs Seiten) | ja | ja |
| Einbaulage, Bodenmessung | ja | ja |
| Roll-Offset aus dem Flug | nein | ja |
| Magnetometer-Bodenkalibrierung (7.4) | nein | ja |
| 1-g-Referenz (ohne Kalibrierung) | nein | ja |

- Ins EEPROM wird **nur geschrieben, wenn die sechs Seiten oder eine
  Bodenmessung fertig sind**, also am Boden und auf Befehl. Was im Flug
  gelernt wird, landet nur in der Datei.
- Der Block liegt hinter den Daten des klassischen sensord (ab Adresse
  0x80, 64 Byte, mit Prüfsumme). `sensorcal` (Drucksensoren, auch `-i`)
  ändert ihn nicht; der klassische sensord liest ihn nicht.
- **Neue SD-Karte:** Beschleunigungssensor und Bodenmessung kommen aus dem
  EEPROM. Der Roll-Offset wird neu gelernt, die Magnetometer-Kalibrierung
  muss wiederholt werden.
- Die Magnetometer-Kalibrierung gehört zum Flugzeug (Eisen und Kabel im
  Cockpit), nicht zum Sensorboard. Sie steht deshalb nur in der Datei; nach
  dem Umbau in ein anderes Flugzeug neu messen.
- Die 3D-Magnetometer-Kalibrierung, die Larus im Flug lernt, steht in einer
  eigenen Datei `sensord.larus` daneben. Sie wird während des Flugs
  geschrieben; eine gemeinsame Datei hätte zwei Schreiber.
- **Sensorboard getauscht:** Die Datei nennt die Nummer des Boards, zu dem
  sie gehört. Hat das neue Board keine Kalibrierung, wird die Datei nicht
  verwendet; Status und Log fordern die sechs Seiten neu an.
- **Erster Start mit dieser Version:** Eine vorhandene Datei wird einmal ins
  EEPROM übernommen.
- Schlägt das Schreiben fehl, bleibt die Datei maßgeblich (sie trägt einen
  Schreibzähler) und wird beim nächsten Start ins EEPROM kopiert.
- Der Status zeigt die Zeile `Storage: sensorboard EEPROM (board …) and file`.

### 7.4 Magnetometer am Boden kalibrieren (Kompass kompensieren)

Das Magnetometer im OpenVario sieht neben dem Erdfeld das Feld des Cockpits:
Instrumente, Kabel, Lautsprecher, Stahlteile. Ohne Kalibrierung lernt
sensord_fusion es im Flug gegen den GPS-Kurs, braucht dafür aber einen
Vollkreis; bis dahin ist der Kurs im Geradeausflug ungenau (im Simulator in
den ersten zwei Minuten 7–20° falsch). Mit Bodenkalibrierung sind es von
Anfang an 3–4°, nach etwa einer Minute 2°.

**Ablauf** (wie das Kompensieren eines Kompasses):

1. sensord fusion läuft, der Beschleunigungssensor ist kalibriert (7.1).
2. Flugzeug **abseits von Hallen, Autos und Stahl** aufstellen. Alle Geräte
   wie im Flug einschalten, auch das Funkgerät (nicht senden).
3. Auf eine **GPS-Position** warten (FLARM über Gerät D oder USB-GPS). Aus
   ihr kommen Inklination und Deklination des Erdfelds (Erdfeld-Modell der
   Larus-Quellen). Ohne Position wird nur der waagerechte Teil gemessen.
4. *System Tools* > **IMU calibration: magnetometer** wählen (Shell:
   `sensord-fusion-imucal compass`).
5. Das Flugzeug **langsam auf dem Hauptrad drehen** (Sporn oder Heckrad
   am Boden, eine Fläche führen), etwas mehr als eine volle Drehung (380°),
   in etwa einer Minute. Ob links oder rechts herum, ist egal. So kalibriert
   das Magnetometer die Felder des Flugzeugs (Instrumente, Kabel, Stahl)
   mit. Die Anzeige zeigt die bisher gedrehten Grad.
6. Ergebnis, z. B.:
   ```
   Magnetometer: ground calibration, cockpit field 5.7 -8.6 14.3 uT
   ```
   Ohne Position steht dahinter „(vertical learned in flight)“: Der
   senkrechte Teil wird dann im Flug gelernt.
   Fehlgeschlagen ist sie, wenn das Feld auf dem Kreis zu ungleichmäßig war
   (Eisen in der Nähe, Gerät bewegt), nach 400 s noch keine Drehung erreicht
   war oder das Flugzeug dabei bewegt wurde wie im Flug. Dann woanders
   wiederholen.

Wirkung:
- Unser Kursfilter startet mit diesem Cockpitfeld und dem Erdfeld der
  Position und nutzt das Magnetometer ab dem Start. Weicht es mehr als 15°
  vom GPS-Kurs ab, schaltet es sich ab und lernt im Flug neu (wie ohne
  Bodenkalibrierung).
- Larus (Single-GNSS) startet seine 3D-Kalibrierung damit.
- Gespeichert in `sensord.cal` (7.3). Neu messen nach Änderungen im Cockpit
  (neues Gerät, andere Kabel) oder Umbau in ein anderes Flugzeug.

### 7.5 Außentemperatur (optional)

Ist ein Temperatursensor angeschlossen, den der klassische sensord
unterstützt (`temp_sensor_type` in `sensord.conf`: DS18B20, AM2321,
SI7021/HTU21D …), nutzt sensord_fusion ihn:

- Die **Luftdichte** wird aus statischem Druck und Außentemperatur
  berechnet statt aus der Normatmosphäre. Damit werden wahre Fahrt (TAS),
  Wind und die Anstellwinkel-Schätzung genauer; bei 15 °C Abweichung von
  der Normatmosphäre sind es etwa 5 % Dichte, also 2,5 % TAS.
- Temperatur und Feuchte gehen mit `$PLARB` an XCSoar.

Ohne Sensor wird mit der Larus-Dichte (Stufe 1) oder der Normatmosphäre
gerechnet. Der Sensor muss die Außenluft messen (Lufteinlass, Schatten),
nicht das Cockpit.

## 8. Verhalten in besonderen Situationen

| Situation | Verhalten |
|---|---|
| **Start im Flug** (Dienstwechsel, Neustart) | Kalibrierung nur bei etwa 1 g und ruhiger Drehrate. Sonst wird der zuletzt am Boden gespeicherte Gyro-Nullpunkt verwendet (`/opt/conf/sensord_fusion.gyro`). Die Lage richtet sich erst bei 3 s ruhigem Geradeausflug aus; bis dahin wird Stufe 3 gesendet. |
| **Unplausible Werte** | Die Fusion startet sich selbst neu und sendet bis dahin Stufe 3. |
| **Freigabe** | Stufe 2, Lage und Wind werden erst gesendet, wenn das neue Vario 5 s lang mit dem klassischen übereinstimmt (im Mittel auf 1 m/s). Am Boden dauert das etwa 5 s, nach einem Start im Flug 10 bis 30 s. Stufe 1 zusätzlich wie in 5.4. |
| **Dauerüberwachung** | Weicht das neue Vario im 30-s-Mittel um mehr als 3 m/s vom klassischen ab, startet die Fusion neu. Nach dem dritten Mal bleibt bis zum nächsten Start Stufe 3. |
| **IMU liefert nichts oder hängt** | Nach 0,5 s ohne Daten oder 0,25 s mit immer gleichen Werten kommt Stufe 3. sensord_fusion versucht nach 5 s, 30 s und 2 min, den Chip neu einzurichten. |
| **USB-GPS fällt aus oder wird abgezogen** | sofort Stufe 2 und FLARM-GNSS; XCSoar nimmt die Position vom FLARM. |
| **Windenstart** | Die Fusion läuft durch (im Simulator bis 22 m/s Steigen geprüft). Beim Anrollen entsteht ein Lagefehler von etwa 4°, der im Steigflug wieder verschwindet. |
| **FLARM/GPS fällt aus** | Vario und Lage laufen unverändert weiter. Der Kurs hält sich mit Magnetometer, ohne Magnetometer gilt er nach etwa 2 min als ungültig. Wind wird nach 30 s nicht mehr gesendet; XCSoar zeigt den letzten Wind noch 10 min. Kommt das GPS zurück, ist alles sofort wieder da. |
| **Magnetometer** | Mit Bodenkalibrierung (7.4) ab dem Start in Gebrauch, sonst kalibriert es sich im Kreisflug gegen den GPS-Kurs und schaltet sich nach einem Vollkreis ein. Bei mehr als 15° Abweichung oder 25 % Feldstärke-Änderung geht es aus; nach 30 s ohne Auffälligkeiten wieder an. Nach 120 s im Aus-Zustand lernt es neu. |
| **Ballast** | XCSoar sendet den Wasserballast als Anteil (0–1). Mit `fusion_mass` und `fusion_ballast_max` passt sensord_fusion die Anstellwinkel-Schätzung an; ohne die beiden bleibt `fusion_aoa_coeff`. |
| **GPS-Verzögerung** | wird im Kreisflug automatisch gelernt (getestet 0–1,2 s) |
| **Beschleunigungssensor nicht kalibriert** | Vario läuft (am Boden lernt die Fusion, was der Sensor als 1 g zeigt). Lage und Wind gehen nicht an XCSoar, das Log nennt die Abhilfe (Abschnitt 7.1). |
| **Gyro-Nullpunkt im Flug** | wird nur im Geradeausflug nachgeführt; nach dem Kreisen erst 10 s später wieder (Kreisflug-Erkennung nach Larus: ein über 4°/s, aus unter 0,5°/s) |

## 9. Konfiguration (`/opt/conf/sensord.conf`)

sensord_fusion liest dieselbe Datei wie der klassische sensord, mit allen
klassischen Einstellungen (Drucksensoren, Kompensation, Temperatursensor).
Die Schlüssel von sensord_fusion stehen im unteren Teil; der klassische
sensord überspringt sie. Für den Normalfall muss nichts geändert werden. Die
wichtigsten Schlüssel:

| Schlüssel | Standard | Bedeutung |
|---|---|---|
| `sensord_variant classic\|fusion` | `classic` | welches Programm `/opt/bin/sensord` startet; `sensord-variant` setzt diesen Wert |
| `imu_sensor 0x68 1` | an | IMU einschalten (Adresse, I2C-Bus) |
| `vario_fusion on\|te` | `on` | `on` = Vario Classic, `te` = Vario Enhanced; das Menü setzt diesen Wert |
| `larus_output [port]` | 8880 | Gerät A: alle Daten an XCSoar und der Rückkanal |
| `gnss_input [port]` | 8881 | FLARM-GNSS von XCSoar (Gerät D) |
| `gnss_usb auto\|off\|<gerät>` | `auto` | eigener u-blox-Empfänger (5.4); `auto` = `/dev/gnss-ublox` |
| `larus_nav on\|off` | `on` | mit Single-/Dual-GNSS den Larus-Navigator nutzen (Stufe 1) |
| `imu_mag on\|off` | on | Magnetometer verwenden |
| `imu_autocal on\|off` | on | Selbstkalibrierung ohne Befehl (sechs Seiten, Roll-Offset im Flug); die Befehle aus 7.1/7.2/7.4 gehen immer |
| `imu_require_cal on\|off` | on | Lage und Wind erst nach der Kalibrierung des Beschleunigungssensors senden |
| `fusion_aoa_coeff` | 6.0 | Flugzeugmasse / (Flügelfläche · 5,5) in kg/m², ohne Wasser; ±25 % Fehler sind tolerierbar |
| `fusion_mass`, `fusion_ballast_max` | aus | Masse ohne Wasser und Wasser bei 100 % in kg; damit wird der Ballast aus XCSoar genutzt |
| `fusion_tek 1.0\|off` | 1.0 | TEK-Düsen-Kompensationsfaktor, `off` = ohne TEK-Druck |
| `fusion_output_tau` | 0.5 | Glättung des Varios in s |
| `gnss_latency` | 0.3 | Startwert der GPS-Verzögerung in s (wird gelernt) |
| `raw_log [verzeichnis]` | aus | Rohdaten-Log, etwa 35 MB/h |
| `imu_orientation`, `imu_rotation` | automatisch | nur für abweichend zusammengebaute Geräte |
| `imu_gyro_bias x y z` | gemessen | fester Gyro-Nullpunkt in °/s |

`xcsoar_port` (4353) gilt nur für den klassischen sensord; sensord_fusion
verbindet sich nicht mehr dorthin.

Nach Änderungen: `systemctl restart sensord`. Nur `vario_fusion` wird
auch ohne Neustart übernommen (`systemctl kill -s HUP sensord`).

## 10. Entwicklung und Auswertung

Unter `tools/` liegen Werkzeuge, mit denen sich Änderungen ohne Hardware
prüfen lassen:

| Werkzeug | Zweck |
|---|---|
| `tools/sim/simulate.py` | Segelflug-Simulator; schreibt Daten im `raw_log`-Format plus „Wahrheit“ |
| `fusion_replay` (`make fusion_replay`) | rechnet Vario, Lage, Kurs und Wind auf einem Log nach, auch auf echten Flug-Logs |
| `tools/sim/evaluate.py` | Vario-Vergleich alt/neu gegen die Wahrheit |
| `tools/sim/evaluate_wind.py` | Kurs, Wind und Magnetometer gegen die Wahrheit |
| `tools/sim/sixpos.py` | Werkstatt-Log: Gerät auf sechs Seiten (Kalibrierung des Beschleunigungssensors) |
| `simulate.py winch` | Windenstart vom Boden (20 s Stand, Anrollen, Steigflug 42°, Ausklinken) und anschließender Flug |
| `simulate.py swing` | am Boden: Flugzeug zweimal im Kreis geschoben (Heck tief, Fläche am Boden), dann Windenstart; für die Magnetometer-Bodenkalibrierung |
| `simulate.py --gnss10 [--dgnss]` | zusätzlich eigener Empfänger mit 10 Hz (`<prefix>.gnss.csv`), mit `--dgnss` Kurs aus zwei Antennen |
| `fusion_replay -m [-P lat,lon]` | Magnetometer-Bodenkalibrierung am Anfang des Logs; `-P` gibt die Position für das Erdfeld-Modell |
| `fusion_replay -G <prefix>.gnss.csv [-M datei] [-S] [-g t] [-u t]` | rechnet zusätzlich den Larus-Navigator mit Start, Freigabe und Überwachung wie im Gerät (Spalten `l_…`); `-M` lädt und speichert die Magnetometer-Kalibrierung, `-S` ohne Start aus unserem Modell, `-g`/`-u` Empfänger zur Zeit t ein- bzw. ausstecken |
| `tools/sim/evaluate_larus.py` | Lage, Kurs, Vario und Wind: Larus (10 Hz) gegen unsere Fusion (1 Hz); Zeile „sent“: was XCSoar bekommt |

Ein Gerät mit festem Sensorfehler über mehrere Flüge: `simulate.py --device N
--acc-bias 1.0`. `fusion_replay -c datei` wendet eine Kalibrierung an, wie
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

Larus' eigener Simulator und die sw_tools werden nicht gebraucht: Der
Navigator läuft unverändert im Replay, mit denselben Logs wie unsere Filter.

Einzelheiten zu Algorithmen und Ergebnissen stehen in `tools/sim/README.md`.

## 11. Grenzen und offene Punkte

- **Erprobung:** bisher nur im Simulator. Die ersten Flüge mit `raw_log` und
  zunächst **Vario Classic** machen, dann Logs auswerten.
- **Stufe 1 ist nicht überall besser:** Im Simulator war das Larus-Vario
  (Dual-GNSS) im Streckenflug und in Turbulenz besser als Stufe 2, im
  Freiflug nach dem Windenstart (ab 5 s nach dem Ausklinken, Steigflug an
  der Winde nicht gewertet) und in einem gemischten Flug aber schlechter
  (air1s 0,29–0,39 gegen 0,23–0,29 und 0,64 gegen 0,40 m/s). Das muss der Flugtest klären;
  bis dahin ist die Reihenfolge der Stufen eine Annahme.
- **Single-GNSS mit Larus:** Wegen der Kursprüfung (5.4) wird Larus im
  Simulator nur 12–100 % der Flugzeit genutzt; Kurs und Wind sind dann mit
  1,3–3° und 0,7–1,7 m/s etwas schlechter als unsere Filter mit dem
  FLARM-GPS (0,7–1,2°, 0,4–0,7 m/s). Der Gewinn des USB-GPS liegt vor allem
  im Track in XCSoar und in Stufe 1, solange Larus genutzt wird.
- **Magnetometer:** Unser Filter lernt Verschiebung und Kursversatz, aber
  keine richtungsabhängige Verzerrung durch Eisen direkt am Board. Die
  3D-Magnetometer-Kalibrierung von Larus ist für FLARM-GNSS **nicht**
  übernommen: Sie braucht einen genauen Kurs als Bezug. Mit dem 1-Hz-GPS
  wurden Kurs und Wind damit im Simulator schlechter. Wechselnde Ströme in
  der Nähe (Funkgerät beim Senden) können stören; dann schaltet es sich ab.
- **Start im Kreis:** Bis zum nächsten ruhigen Geradeausflug kommt Stufe 3.
  Ohne Bodenkalibrierung braucht das Magnetometer nach jedem Start wieder
  einen Vollkreis.
- **GPS-Rate:** FLARM, PowerFLARM und LX PowerMouse geben GPS mit 1 Hz aus
  (FLARM Data Port ICD FTD-012: „Sent once per second“, nicht einstellbar).
  Die schnellen Larus-Algorithmen laufen deshalb nur mit eigenem Empfänger.
- **XCSoar-Treiber Larus (7.46):** nutzt von `$PLARW` nur den Mittelwind
  (`A`), den Momentanwind nicht; sensord_fusion sendet deshalb nur `A`.
  Ballast kommt als Anteil, nicht als Überladung; deshalb die Schlüssel
  `fusion_mass` und `fusion_ballast_max`.
- **Bekannte Schwächen:** 3–5° Nickfehler beim Anrollen (verschwindet im
  Steigflug); ein blockiertes Staurohr macht Stufe 2 unkompensiert; ein
  Sprung im Gyro-Nullpunkt wird erst nach etwa 95 s erkannt.

## 12. Herkunft und Lizenzen

- **sensord_fusion** ist ein Fork von Openvario/sensord und steht wie dieses
  unter der **GPL-3.0-or-later**. Alle neuen Dateien tragen den sensord-Kopf.
- **Larus-Protokoll:** sensord_fusion gibt Daten im **NMEA-Format des
  Larus-Protokolls** (`$PLARV`, `$PLARA`, `$PLARW`, `$PLARB`, `$PLARD`)
  aus und liest `$PLARS`, damit der vorhandene
  XCSoar-Treiber „Larus“ sie lesen kann. Feldinhalte und Bedeutung wurden aus
  dem Larus-Treiber von XCSoar abgeleitet (`src/Device/Driver/Larus.cpp`,
  GPL-2.0-or-later); die Protokollbeschreibung ist
  [doc_larus/Larus_NMEA_Protocol.md](https://github.com/larus-breeze/doc_larus/blob/master/documentation/Larus_NMEA_Protocol.md)
  (CC-BY-SA-4.0). Aus dem XCSoar-Treiber wurde kein Code übernommen.
- **Larus-Firmware (übernommene Verfahren):** Aus
  [larus-breeze/sw_algorithms_lib](https://github.com/larus-breeze/sw_algorithms_lib)
  (Stand ff3db42), **Copyright Dr. Klaus Schaefer, GPL-3.0-or-later**, wurden
  folgende Teile nach C übertragen und angepasst:

  | sensord_fusion | Larus-Vorlage |
  |---|---|
  | `fusion/imu_cal.c`: Kalibrierung des Beschleunigungssensors in 6 Lagen | `NAV_Algorithms/organizer.cpp` `manage_acceleration_calibration`, `organizer.h` `set_acceleration_calibration`, Grenzwerte aus `NAV_tuning_parameters.h` |
  | `fusion/imu_cal.c`: Einbaulage im Geradeausflug | `NAV_Algorithms/organizer.cpp` `fine_tune_sensor_orientation` |
  | `fusion/vario_fusion.c`: Kreisflug-Erkennung (4°/s, 0,5°/s, 10 s), Gyro-Nullpunkt nur im Geradeausflug | `NAV_Algorithms/AHRS.cpp` `update_circling_state`, Integrator nur in `STRAIGHT_FLIGHT`; Werte aus `NAV_tuning_parameters.h` |

  Die Dateien tragen den Hinweis auf Herkunft und Urheber. Beide Projekte
  stehen unter GPL-3.0-or-later; die übernommenen Teile bleiben unter dieser
  Lizenz. Änderungen gegenüber Larus: automatische Auslösung statt
  Menübefehl, weiteres Fangband und Schräglagen-Korrektur bei den sechs
  Lagen, Speicherung in einer Datei, Plausibilitätsprüfungen.
  Die übrigen Algorithmen (Mahony-Filter, Kalman-Filter für Vario, Kurs und
  Wind) sind eigene Implementierungen.
- **Larus-Navigator (Stufe 1, Single-/Dual-GNSS):** Die Quellen in `larus/` stammen
  **unverändert** aus sw_algorithms_lib (Stand ff3db42, Copyright Dr. Klaus
  Schaefer und Larus-Mitwirkende, GPL-3.0-or-later; Liste in
  `larus/README.md`). Darin enthalten sind Matrixfunktionen aus ARM
  CMSIS-DSP (Copyright ARM Limited, **Apache-2.0**, Lizenztext in
  `larus/ARM_math/LICENSE-Apache-2.0`). `fusion/larus_nav.cpp` ruft sie so
  auf wie `organizer_t` der Larus-Firmware. Die Unterschiede zur Firmware
  stehen im Kopf dieser Datei (Magnetometer-Speicherung in einer Datei,
  Start der Kalibrierung aus der Bodenkalibrierung oder unserem Modell,
  Berechnung im 10-Hz-Schritt, Larus-Standardwerte als Konfiguration). Das
  Erdfeld-Modell der Larus-Quellen (`earth_induction_model`) liefert auch
  die Inklination für die Magnetometer-Bodenkalibrierung.
- „Larus“ ist der Name eines Produkts des larus-breeze-Projekts.
  sensord_fusion ist **kein Larus** und steht in keiner Verbindung dazu.
- **OpenVario-Protokoll** `$POV`: nur der klassische sensord sendet es.
