# sensord_fusion – Einführung und Anleitung

Stand: 2026-12-07 · Branch `sensord-fusion` (github.com/psierra117/sensord,
auf `master`) · meta-openvario Branch `sensord-fusion` (auf `scarthgap`)

> **Status:** Entwickelt und im Simulator getestet, **noch nicht im Flug
> erprobt**. Das klassische sensord bleibt im Image und ist ab Werk aktiv.
> Man kann jederzeit in XCSoar zurückschalten.

## 1. Worum geht es?

Das OpenVario-Sensorboard hat neben den Drucksensoren eine **IMU**
(InvenSense MPU-9150 mit Gyro, Beschleunigungssensor und Magnetometer). Das
klassische sensord nutzt sie nicht. Es rechnet das Vario allein aus dem
TEK-Druck.

**sensord_fusion** ist eine Weiterentwicklung von sensord, die die IMU
nutzt:

- **Vario Enhanced:** Das Vario kombiniert Drücke und IMU. Es reagiert
  schneller und ist in Turbulenz ruhiger als das klassische.
- **Lage:** Quer- und Längsneigung gehen an XCSoar.
- **Kurs und Wind:** sensord_fusion berechnet sie aus IMU, Fahrt und den
  GPS-Daten des FLARM. Der Wind wird in jeder Flugphase geschätzt, nicht nur
  im Kreisflug.
- **Larus-kompatible Ausgabe:** Lage, Kurs und Wind gehen im Format des
  XCSoar-Treibers „Larus“ an XCSoar. Eine eigene Larus-Hardware ist nicht
  nötig.
- **Selbstkalibrierung nach Larus:** Beschleunigungssensor (einmal am Boden,
  Gerät auf alle sechs Seiten legen) und Einbaulage im Instrumentenbrett
  (automatisch im Geradeausflug). Die Verfahren stammen aus der
  Larus-Firmware (siehe Abschnitt 12).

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
  │ MPU-9150 (Gyro, Accel, Mag)  │  │
  └──────────────────────────────┘  │
                                    ▼
                         ┌─────────────────────┐   Port 4353  $POV (Vario, Drücke)
                         │   sensord_fusion    │──────────────▶ XCSoar Gerät A (OpenVario)
                         │                     │◀────────────── MC, Ballast, Mücken ($POV,C)
                         │  - Vario-Fusion     │   Port 8880  $PLARA Lage/Kurs, $PLARW Wind
                         │  - Lage (AHRS)      │──────────────▶ XCSoar Gerät B (Larus)
                         │  - Kurs/Wind (EKF)  │   Port 8881  GPS-Sätze (RMC) des FLARM
                         └─────────────────────┘◀────────────── XCSoar Gerät D (NMEA output)
```

XCSoar lauscht auf den Ports, sensord_fusion verbindet sich als Client. Fehlt
eine Verbindung, versucht sensord_fusion es alle 2 s erneut, ohne den Rest zu
stören.

### Bausteine im Code

| Datei | Aufgabe |
|---|---|
| `fusion/mpu9150.c` | IMU-Treiber, Einbaulage, Gyro-Kalibrierung, Magnetometer (AK8975) |
| `fusion/vario_fusion.c` | Lage (Mahony-Filter) und Kalman-Filter für Höhe, Steigen, Fahrt und Anstellwinkel; daraus das TE-Vario |
| `fusion/heading_wind.c` | erweitertes Kalman-Filter (12 Zustände) für Kurs, Wind, Magnetometer-Kalibrierung und GPS-Verzögerung |
| `fusion/imu_cal.c` | Selbstkalibrierung nach Larus: Beschleunigungssensor (6 Lagen), Einbaulage, Speicherung in `<config>.cal` |
| `fusion/imu_eeprom.c` | Kalibrierung im EEPROM des Sensorboards |
| `fusion/usb_gnss.c` | eigener u-blox-Empfänger am USB, 10-Hz-Modus (5.4) |
| `fusion/larus_nav.cpp` | bindet den Larus-Navigator für den 10-Hz-Modus an (5.4) |
| `larus/` | Quellen des Larus-Navigators, **unverändert** aus sw_algorithms_lib (siehe `larus/README.md`) |
| `fusion/xcsoar_link.c` | nicht blockierende TCP-Verbindungen zu XCSoar |
| `fusion/nmea.c` | `$POV`-, `$PLARA`- und `$PLARW`-Sätze; liest `$GPRMC` und `$POV,C` |
| `fusion/main.c` | Messschleife (12,5 ms), Konfiguration, Logs, Umschaltung per SIGHUP |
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
| Vario | Kalman-Filter auf TEK-Druck | wählbar: **Classic** (wie Original) oder **Enhanced** (mit IMU), umschaltbar im Flug |
| Höhe, Fahrt, Temperatur, Spannung (`$POV`) | ja | ja |
| Lage an XCSoar | – | ja (`$PLARA`) |
| Kurs an XCSoar | – | ja, mit GPS und optional Magnetometer |
| Wind an XCSoar | – | ja (`$PLARW`), in allen Flugphasen |
| Ballast aus XCSoar | – | ja, verbessert die Anstellwinkel-Schätzung |
| Einbaulage | – | automatisch aus der Schwerkraft beim Start |
| Rohdaten-Log | – | optional (`raw_log`) |
| XCSoar-Port | 4353 | 4353 (+ 8880, 8881) |

Ergebnisse im Simulator (Mittel über mehrere Flüge):
- **Vario-Verzögerung:** im Bart etwa 0,5 s statt 1,5 s.
- **Fehler in Turbulenz:** etwa ein Drittel kleiner.
- **Kursfehler:** etwa 1°.
- **Windfehler:** etwa 0,5 m/s.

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
- `/usr/bin/sensord-fusion-imucal`: IMU-Kalibrierung (7.1, 7.2).
- sechs Einträge in den XCSoar *System Tools*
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
nicht. Alle können dauerhaft eingetragen bleiben; B und D bleiben beim
klassischen sensord einfach ohne Verbindung.

| Gerät | Port | Treiber | Zweck |
|---|---|---|---|
| A | 4353 | OpenVario | Vario, Drücke, Rückkanal MC/Ballast/Mücken; für sensord und sensord_fusion |
| B | 8880 | Larus | sensord_fusion: Lage, Kurs, Wind |
| C | – | FLARM | das FLARM, wie bisher (serielle Schnittstelle) |
| D | 8881 | NMEA output | leitet die FLARM-Daten (GPS) an sensord_fusion weiter |

**Gerät A prüfen:** Das OpenVario-Standardprofil trägt für Gerät A den
Port **4352** ein. Das ist der Port, an den variod weiterleitet. Ist XCSoar
als Programm gewählt, schaltet das OpenVario-Menü variod ab, und sensord
sendet direkt an **4353**. Steht Gerät A auf 4352, kommen in XCSoar keine
Vario- und Druckwerte an. Gerät A also auf 4353 stellen. Das gilt für den
klassischen sensord genauso.

XCSoar bietet für „TCP port“ nur feste Portnummern an (4353, 4352, 10110,
2000, 4000, 23, 8880, 8881, 8882). Beide Programme senden an 4353; es läuft
ohnehin immer nur eines. 4352 bleibt frei, den braucht variod unter OpenSoar.

Kurz zum Eintragen:

1. *Konfiguration → Geräte*, Gerät **A**: Port „TCP port“, Port 4353,
   Treiber OpenVario.
2. Gerät **B**: „TCP port“, Port 8880, Treiber Larus.
3. Gerät **D**: „TCP port“, Port 8881, Treiber NMEA output.
4. Gerät C (FLARM) bleibt, wie es ist.

### 5.2 Wind

Unter *Konfiguration → Glide Computer → Wind* muss **„External wind“** an
sein. Das ist der XCSoar-Standard. Dann verwendet XCSoar den Wind von
sensord_fusion.

### 5.3 Menüdatei

Unter *Konfiguration → System → Language, Input → Events* wählt man
**`Fusion.xci`**. Das Feld erscheint nur im Experten-Modus. Mit
`openvario.xci` hat man wieder das Original-Menü.

### 5.4 Eigenes GPS über USB (optional)

Ein u-blox-Empfänger am USB des OpenVario ersetzt das GPS des FLARM,
solange er gut genug ist (**10-Hz-Modus**):

| Bedingung | Wert |
|---|---|
| Fix | 3D, gnssFixOK |
| Satelliten | mindestens 6 |
| Genauigkeit | Geschwindigkeit ≤ 0,5 m/s, Position ≤ 10 m |
| Rate | mindestens 8 Hz |
| Dauer | 10 s ununterbrochen gut |

- Im 10-Hz-Modus sendet sensord_fusion die Position wie ein Larus als
  `$GPRMC` und `$GPGGA` (10 Hz) über die Larus-Verbindung (Gerät B, Port
  8880). XCSoar nimmt die Position vom ersten Gerät der Liste, das eine
  gültige hat; B steht vor dem FLARM (C). Das FLARM bleibt eingetragen und
  ist der Rückfall.
- Wird der Empfänger 1 s lang schlecht, liefert 0,5 s nichts oder wird
  abgezogen, sendet sensord_fusion einmal „kein Fix“. XCSoar nimmt dann
  sofort wieder das FLARM, und sensord_fusion auch.
- Ohne guten USB-Empfänger nutzen XCSoar und sensord_fusion das GPS des
  FLARM wie bisher.
- XCSoars „NMEA output“ (Gerät D) schickt im 10-Hz-Modus auch unsere eigene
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

**Zwei Antennen (2× ZED-F9P, Moving Base):** Sendet der Empfänger
NAV-RELPOSNED, zeigt der Status den Kurs aus beiden Antennen an. Die
Empfänger müssen dafür vorher eingerichtet sein (wie bei Larus).

**Algorithmen im 10-Hz-Modus: der Larus-Navigator.** Mit dem eigenen
Empfänger rechnet sensord_fusion mit den Verfahren der Larus-Firmware. Die
Quellen liegen unverändert in `larus/`:

| Größe | Verfahren (Larus) |
|---|---|
| Lage | AHRS mit GNSS-Beschleunigung (10 Hz); mit zwei Antennen zusätzlich der Kurs aus D-GNSS |
| Kurs | zwei Antennen: D-GNSS; eine Antenne: Magnetometer mit 3D-Kalibrierung und Erdfeld-Modell (Deklination und Inklination aus der Position) |
| Vario | GNSS/INS-Vario (3D-Geschwindigkeit des Empfängers, Beschleunigung, Druckhöhe), fahrtkompensiert |
| Wind | Larus-Windbeobachter, Momentanwert und Mittel |

- **Start:** Am Boden startet Larus wie in der Firmware (Lage aus
  Beschleunigung und Magnetometer, mit zwei Antennen Kurs aus D-GNSS). Im
  Flug (Empfänger eingesteckt oder 10-Hz-Modus kommt wieder) übernimmt es
  die Lage unserer Fusion, sobald diese freigegeben ist, und den Kurs aus
  zwei Antennen oder aus unserem Filter. Ist unsere Fusion noch nicht
  freigegeben, wartet Larus auf ruhigen Geradeausflug. Der Firmware-Start
  im Kreis oder in Turbulenz würde eine falsche Lage übernehmen.
- **Freigabe:** Larus wird erst genutzt, wenn 5 s lang sein Vario mit dem
  klassischen **und** seine Lage mit unserer Fusion übereinstimmen
  (3-s-Mittel unter 1 m/s bzw. 5°). Mit einer Antenne zusätzlich erst mit
  Magnetometer-Kalibrierung.
- **Überwachung:** Weicht die Lage im 3-s-Mittel um mehr als 8° ab, gehen
  sofort wieder unsere Werte hinaus, bis Larus 5 s lang übereinstimmt.
  Dauerhafte Abweichung (30-s-Mittel: Vario über 3 m/s oder Lage über 10°)
  startet Larus neu; nach drei Neustarts ist es bis zum nächsten
  10-Hz-Modus aus.
- **An- und Abstecken im Flug** ist damit vorgesehen. Abziehen: sofort
  „kein Fix“ an XCSoar, unsere Werte übernehmen; Vario, Lage und Wind
  können dabei ein wenig springen.
- Dann gehen Lage, Kurs und Wind (Mittel und Momentanwert, `$PLARW` mit
  `A` und `I`) von Larus an XCSoar. Ist **Vario Enhanced** gewählt, kommt
  auch das Vario von Larus. Lage und Wind gehen wie immer nur mit
  kalibriertem Beschleunigungssensor hinaus.
- Unsere Filter laufen daneben weiter. Endet der 10-Hz-Modus, übernehmen
  sie sofort, mit dem FLARM-GPS (1 Hz).
- **Magnetometer (nur mit einer Antenne wichtig):** Larus lernt die
  3D-Kalibrierung beim Kreisen. Die erste Kalibrierung braucht Kreise in
  beide Richtungen und startet von unserem Magnetometer-Modell, sobald
  dieses eingeschaltet ist. Das Ergebnis wird nach jeder neuen Berechnung
  in `<config>.larus` neben `sensord.conf` gespeichert und beim nächsten
  Start geladen. Bis dahin meldet die Kurszeile von Larus „nicht
  kalibriert“, und der Kurs geht ohne Gültig-Kennung hinaus.
- **Zwei Antennen:** Die zweite Antenne muss auf der Längsachse sitzen (vor
  oder hinter der ersten); Versatz nach rechts oder unten ist noch nicht
  einstellbar.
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
| **Classic** | das Vario wie vom klassischen sensord (nur Drücke) |
| **Enhanced** | das Vario mit IMU (schneller, ruhiger in Turbulenz) |

- Jeder Druck wechselt den Modus, sofort und ohne Neustart; das geht auch
  im Flug. Lage, Kurs und Wind laufen in beiden Modi weiter.
- Ab Werk ist **Classic** eingestellt.
- Läuft der klassische sensord, hat der Eintrag keine Funktion; das Fenster
  sagt das.

**Fusion Status** zeigt Zeile für Zeile, wie weit die Fusion arbeitet:

| Zeile | Mögliche Werte |
|---|---|
| `Vario` | Classic · Enhanced (im 10-Hz-Modus „Larus GNSS/INS“) · Enhanced gewählt, aber Classic gesendet (mit Grund: IMU ohne Daten, wartet auf ruhigen Flug, Vergleich mit dem klassischen Vario läuft, wich ab – bis zum Neustart klassisch) |
| `IMU` | ok · keine Daten · Lage im Panel noch nicht erkannt |
| `Accelerometer` | kalibriert (6 Seiten) · nicht kalibriert |
| `Mounting` | Bodenmessung · im Flug gelernt · nicht gemessen |
| `Attitude` | gesendet · nicht gesendet (Port 8880 nicht verbunden, nicht kalibriert, wartet …) |
| `Heading` | GPS + IMU (+ Magnetometer) · noch nicht (braucht GPS und Fahrt) |
| `Wind` | gesendet · nicht gesendet; im 10-Hz-Modus „Larus, average and instant“ |
| `Larus` | nur im 10-Hz-Modus: in Gebrauch (Kurs aus zwei Antennen oder GNSS + Magnetometer; Magnetometer nicht kalibriert · aus unserem Modell · gespeichert · in diesem Flug kalibriert) · läuft, Vergleich mit dem klassischen Vario und unserer Lage (ggf. „restarted“) · wartet auf Geradeausflug oder unsere Freigabe · wartet auf IMU · aus (`larus_nav off` oder dreimal abgewichen) |
| `USB GNSS` | Empfänger, Fix, Satelliten, Rate, Geschwindigkeitsgenauigkeit; „in use (10 Hz mode)“ · „good, waiting 10 s“ · „not good enough“ · nicht angeschlossen (nur mit `gnss_usb`) |
| `GPS` | USB-Empfänger mit 10 Hz an XCSoar (Port 8880) · FLARM-RMC über XCSoar-Port 8881 mit Alter in s · Port nicht verbunden · noch kein RMC |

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
unveränderte klassische sensord. Neu flashen ist dafür nicht nötig.

## 7. Erster Test am Boden

1. **sensord fusion** wählen (*System Tools* > „Sensor daemon: sensord
   fusion“).
2. Ein paar Sekunden **stillhalten**: sensord_fusion kalibriert den Gyro und
   erkennt die Einbaulage. Eine Fläche am Boden oder ein tiefes Heck stören
   nicht.
   Lage, Kurs und Wind gehen erst an XCSoar, wenn der Beschleunigungssensor
   kalibriert ist. Beim ersten Mal also zuerst Abschnitt 7.1 durchführen.
3. **Nase anheben:** Der Längsneigungswinkel muss positiv werden. Prüfen lässt
   sich das im XCSoar-Gerätemonitor von Gerät B in `$PLARA,<roll>,<pitch>,…`.
4. **Rechte Fläche absenken:** Der Querneigungswinkel muss positiv werden.
5. **GPS-Empfang abwarten** und das Flugzeug drehen oder schieben: Im
   Gerätemonitor von Gerät B sollte das Kursfeld in `$PLARA` gefüllt werden.
   Dafür braucht es GPS und Fahrt, am Boden also eventuell erst im Flug.
6. **Log ansehen** (nur mit Shell-Zugang):
   ```
   journalctl -u sensord -b
   ```
   Dort stehen erkannte Einbaulage, Gyro-Nullpunkt, „Vario fusion: aligned“,
   Verbindungen und Magnetometer-Status.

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
  vier Einträge:
  - **IMU calibration: status**: zeigt den Stand.
  - **IMU calibration: six sides**: startet die sechs Seiten und zeigt den
    Fortschritt, bis alle gemessen sind.
  - **IMU calibration: mounting**: misst die Einbaulage am Boden (7.2).
  - **IMU calibration: reset**: löscht die Kalibrierung.

  Jeder Eintrag fragt vorher nach und zeigt dabei die Anleitung. Im Flug
  sperrt XCSoar die System Tools. Die Anzeige endet von selbst, wenn die
  Messung fertig ist; „Cancel“ bricht nur die Anzeige ab, nicht die Messung.
- Auf der Shell geht dasselbe mit
  `sensord-fusion-imucal status|watch|start|mount|reset|menu`.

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
EEPROM des Sensorboards (Beschleunigungssensor und Einbaulage) und startet
sensord_fusion neu.
**Six sides** dagegen beginnt nur die sechs Seiten von vorn; die alte
Kalibrierung bleibt aktiv, bis die neue fertig ist.

Die Kalibrierung läuft auch ohne Start-Befehl, sobald das Gerät am Boden
ruhig auf einer Seite liegt (`imu_autocal`). Der Befehl setzt nur die bisher
gesammelten Seiten zurück.

### 7.2 Einbaulage

Ist das Instrumentenbrett geneigt, zeigt die IMU die Lage des Bretts statt
der des Flugzeugs. Bei 10° Neigung stünde der Horizont in XCSoar dauerhaft
10° nase-hoch, und der Kurs wäre im Kreis um mehrere Grad falsch. Wind und
Vario stört das kaum. Beide Wege setzen den kalibrierten
Beschleunigungssensor voraus (7.1).

**a) Am Boden messen (empfohlen, auch für Windenstart-Flugplätze):**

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

Eine Bodenmessung ist der Bezug. Im Flug wird darauf nur noch ein
**Roll-Offset von höchstens ±2°** gelernt (wie in b, ab dem nächsten Start).
Die Längsneigung bleibt wie gemessen, denn die Rumpflage im Geradeausflug
hängt von der Fahrt ab und ist kein guter Bezug. Erreicht der Offset 2°,
meldet der Status „repeat the ground measurement“: Dann stimmte bei der
Messung die Querlage nicht. Eine neue Bodenmessung verwirft den Offset. Wer
neu messen will, startet einfach noch einmal die Messung der Einbaulage.

**b) Automatisch im Flug** (wenn nicht am Boden gemessen wurde): sensord_fusion
lernt die Neigung im **ruhigen Geradeausflug**, wie das Larus-Menü
„straight flight“, nur ohne Knopfdruck. Bezug ist wie bei Larus: Im
Geradeausflug gelten Längs- und Querneigung als 0°.

- Gezählt wird ruhiger Geradeausflug: unter 2°/s Drehrate und ±10 % Last.
  Jedes Stück zählt erst nach 5 s Ruhe.
- Die Zeit wird über den Flug **aufsummiert**. Nach insgesamt **120 s** wird
  das Ergebnis gespeichert und gilt ab dem nächsten Start. Danach wird alle
  300 s nachgelernt.
- Die Summe gilt **nur für einen Flug** und wird bei einem Neustart nicht
  gespeichert. Eine einzelne Platzrunde nach dem Windenstart reicht oft
  nicht; dafür ist die Bodenmessung (a) gedacht.
- Eine Geschwindigkeit ist nicht vorgeschrieben. Die Längsneigung des Rumpfs
  hängt aber von der Fahrt ab, zwischen 80 und 120 km/h um mehrere Grad. Der
  gelernte Wert ist der Mittelwert über die geflogenen Geschwindigkeiten.
  Deshalb am besten mit der üblichen Reisefahrt in ruhiger Luft fliegen.

### 7.3 Speicherort

Die Datei heißt `sensord.cal` und liegt neben `sensord.conf`. Auf dem
OpenVario ist `/opt/conf/sensord.conf` ein Link auf die Datenpartition;
sensord_fusion legt die Datei neben das Ziel des Links. Sie übersteht damit
ein Systemupdate.

| Was | EEPROM Sensorboard | `sensord.cal` |
|---|---|---|
| Beschleunigungssensor (sechs Seiten) | ja | ja |
| Einbaulage, Bodenmessung | ja | ja |
| Roll-Offset aus dem Flug, Einbaulage im Flug gelernt | nein | ja |
| 1-g-Referenz (ohne Kalibrierung) | nein | ja |

- Ins EEPROM wird **nur geschrieben, wenn die sechs Seiten oder eine
  Bodenmessung fertig sind**, also am Boden und auf Befehl. Was im Flug
  gelernt wird, landet nur in der Datei.
- Der Block liegt hinter den Daten des klassischen sensord (ab Adresse
  0x80, 64 Byte, mit Prüfsumme). `sensorcal` (Drucksensoren, auch `-i`)
  ändert ihn nicht; der klassische sensord liest ihn nicht.
- **Neue SD-Karte:** Beschleunigungssensor und Bodenmessung kommen aus dem
  EEPROM, nur der Roll-Offset wird neu gelernt.
- **Sensorboard getauscht:** Die Datei nennt die Nummer des Boards, zu dem
  sie gehört. Hat das neue Board keine Kalibrierung, wird die Datei nicht
  verwendet; Status und Log fordern die sechs Seiten neu an.
- **Erster Start mit dieser Version:** Eine vorhandene Datei wird einmal ins
  EEPROM übernommen.
- Schlägt das Schreiben fehl, bleibt die Datei maßgeblich (sie trägt einen
  Schreibzähler) und wird beim nächsten Start ins EEPROM kopiert.
- Der Status zeigt die Zeile `Storage: sensorboard EEPROM (board …) and file`.

## 8. Verhalten in besonderen Situationen

| Situation | Verhalten |
|---|---|
| **Start im Flug** (Dienstwechsel, Neustart) | Kalibrierung nur bei etwa 1 g und ruhiger Drehrate. Sonst wird der zuletzt am Boden gespeicherte Gyro-Nullpunkt verwendet (`/opt/conf/sensord_fusion.gyro`). Die Lage richtet sich erst bei 3 s ruhigem Geradeausflug aus; bis dahin wird das **klassische Vario** gesendet. |
| **Unplausible Werte** | Die Fusion startet sich selbst neu und sendet bis dahin das klassische Vario. |
| **Freigabe** | Das neue Vario, Lage und Wind werden erst gesendet, wenn das neue Vario 5 s lang mit dem klassischen übereinstimmt (im Mittel auf 1 m/s). Am Boden dauert das etwa 5 s, nach einem Start im Flug 10 bis 30 s. Bis dahin kommt das klassische Vario. |
| **Dauerüberwachung** | Weicht das neue Vario im 30-s-Mittel um mehr als 3 m/s vom klassischen ab, startet die Fusion neu. Nach dem dritten Mal bleibt bis zum nächsten Start das klassische Vario. |
| **IMU liefert nichts oder hängt** | Nach 0,5 s ohne Daten oder 0,25 s mit immer gleichen Werten kommt das klassische Vario. sensord_fusion versucht nach 5 s, 30 s und 2 min, den Chip neu einzurichten. |
| **Windenstart** | Die Fusion läuft durch (im Simulator bis 22 m/s Steigen geprüft). Beim Anrollen entsteht ein Lagefehler von etwa 4°, der im Steigflug wieder verschwindet. |
| **FLARM/GPS fällt aus** | Vario und Lage laufen unverändert weiter. Der Kurs hält sich mit Magnetometer, ohne Magnetometer gilt er nach etwa 2 min als ungültig. Wind wird nach 30 s nicht mehr gesendet; XCSoar zeigt den letzten Wind noch 10 min. Kommt das GPS zurück, ist alles sofort wieder da. |
| **Magnetometer** | Es kalibriert sich im Kreisflug gegen den GPS-Kurs und schaltet sich nach einem Vollkreis ein. Bei mehr als 15° Abweichung oder 25 % Feldstärke-Änderung geht es aus; nach 30 s ohne Auffälligkeiten wieder an. Nach 120 s im Aus-Zustand lernt es neu. |
| **Ballast** | XCSoar sendet die Überladung; sensord_fusion passt die Anstellwinkel-Schätzung an. |
| **GPS-Verzögerung** | wird im Kreisflug automatisch gelernt (getestet 0–1,2 s) |
| **Beschleunigungssensor nicht kalibriert** | Vario läuft (am Boden lernt die Fusion, was der Sensor als 1 g zeigt). Lage und Wind gehen nicht an XCSoar, das Log nennt die Abhilfe (Abschnitt 7.1). |
| **Gyro-Nullpunkt im Flug** | wird nur im Geradeausflug nachgeführt; nach dem Kreisen erst 10 s später wieder (Kreisflug-Erkennung nach Larus: ein über 4°/s, aus unter 0,5°/s) |

## 9. Konfiguration (`/opt/conf/sensord.conf`)

sensord_fusion liest dieselbe Datei wie der klassische sensord, mit allen
klassischen Einstellungen (Drucksensoren, Kompensation). Die Schlüssel von
sensord_fusion stehen im unteren Teil; der klassische sensord überspringt
sie. Für den Normalfall muss nichts geändert werden. Die wichtigsten
Schlüssel:

| Schlüssel | Standard | Bedeutung |
|---|---|---|
| `sensord_variant classic\|fusion` | `classic` | welches Programm `/opt/bin/sensord` startet; `sensord-variant` setzt diesen Wert |
| `imu_sensor 0x68 1` | an | IMU einschalten (Adresse, I2C-Bus) |
| `vario_fusion on\|te` | `on` | `on` = Vario Classic, `te` = Vario Enhanced; das Menü setzt diesen Wert |
| `xcsoar_port` | 4353 | Hauptverbindung zu XCSoar |
| `larus_output [port]` | 8880 | Lage, Kurs und Wind im Larus-Format |
| `gnss_input [port]` | 8881 | GPS-Daten von XCSoar |
| `gnss_usb auto\|off\|<gerät>` | `auto` | eigener u-blox-Empfänger (5.4); `auto` = `/dev/gnss-ublox` |
| `larus_nav on\|off` | `on` | im 10-Hz-Modus den Larus-Navigator nutzen (5.4) |
| `imu_mag on\|off` | on | Magnetometer verwenden |
| `imu_autocal on\|off` | on | Selbstkalibrierung ohne Befehl (sechs Seiten, Einbaulage im Flug); die Befehle aus 7.1/7.2 gehen immer |
| `imu_require_cal on\|off` | on | Lage und Wind erst nach der Kalibrierung des Beschleunigungssensors senden |
| `fusion_aoa_coeff` | 6.0 | Flugzeugmasse / (Flügelfläche · 5,5) in kg/m²; ±25 % Fehler sind tolerierbar |
| `fusion_tek 1.0\|off` | 1.0 | TEK-Düsen-Kompensationsfaktor, `off` = ohne TEK-Druck |
| `fusion_output_tau` | 0.5 | Glättung des Varios in s |
| `gnss_latency` | 0.3 | Startwert der GPS-Verzögerung in s (wird gelernt) |
| `raw_log [verzeichnis]` | aus | Rohdaten-Log, etwa 35 MB/h |
| `imu_orientation`, `imu_rotation` | automatisch | nur für abweichend zusammengebaute Geräte |
| `imu_gyro_bias x y z` | gemessen | fester Gyro-Nullpunkt in °/s |
| `output_POV_A_G` | aus | `$POV,A`/`$POV,G` (Beschleunigung, Drehrate) an XCSoar |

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
| `simulate.py --gnss10 [--dgnss]` | zusätzlich eigener Empfänger mit 10 Hz (`<prefix>.gnss.csv`), mit `--dgnss` Kurs aus zwei Antennen |
| `fusion_replay -G <prefix>.gnss.csv [-M datei] [-S] [-g t] [-u t]` | rechnet zusätzlich den Larus-Navigator mit Start, Freigabe und Überwachung wie im Gerät (Spalten `l_…`); `-M` lädt und speichert die Magnetometer-Kalibrierung, `-S` ohne Start aus unserem Modell, `-g`/`-u` Empfänger zur Zeit t ein- bzw. ausstecken |
| `tools/sim/evaluate_larus.py` | Lage, Kurs, Vario und Wind: Larus (10 Hz) gegen unsere Fusion (1 Hz) |

Ein Gerät mit festem Sensorfehler über mehrere Flüge: `simulate.py --device N
--acc-bias 1.0`. `fusion_replay -c datei` wendet eine Kalibrierung an, wie
sensord_fusion beim Start; `-C datei` speichert, was im Log gelernt wurde;
`-L` schaltet das Lernen ab.

```
make fusion_replay
python3 tools/sim/sixpos.py /tmp/ws --device 7 --acc-bias 1.0     # Werkstatt
./fusion_replay -C /tmp/cal /tmp/ws.csv > /dev/null
python3 tools/sim/simulate.py xc /tmp/xc --seed 1 --device 7 --acc-bias 1.0
./fusion_replay -c /tmp/cal -C /tmp/cal /tmp/xc.csv > /tmp/xc.r.csv  # Flug 1 lernt die Einbaulage
python3 tools/sim/simulate.py xc /tmp/xc --seed 1
./fusion_replay /tmp/xc.csv > /tmp/xc.r.csv
python3 tools/sim/evaluate_wind.py /tmp/xc.truth.csv /tmp/xc.r.csv --plot /tmp/xc.png
./fusion_replay sensord-raw-<datum>.csv > r.csv     # echter Flug
```

Einzelheiten zu Algorithmen und Ergebnissen stehen in `tools/sim/README.md`.

## 11. Grenzen und offene Punkte

- **Erprobung:** bisher nur im Simulator. Die ersten Flüge mit `raw_log` und
  zunächst **Vario Classic** machen, dann Logs auswerten.
- **Magnetometer:** Das Filter lernt Verschiebung und Kursversatz, aber keine
  richtungsabhängige Verzerrung durch Eisen direkt am Board. Die
  3D-Magnetometer-Kalibrierung von Larus ist für den 1-Hz-Modus **nicht**
  übernommen: Sie braucht einen genauen Kurs als Bezug (Larus: eigenes GPS mit
  10 Hz oder zwei Antennen). Mit dem 1-Hz-GPS des FLARM wurden Kurs und Wind
  damit im Simulator schlechter. Im 10-Hz-Modus nutzt sensord_fusion sie
  über den Larus-Navigator (5.4). Wechselnde Ströme
  in der Nähe (Funkgerät beim Senden) können stören; dann schaltet es sich ab.
  Prüfen lässt sich das am Boden mit `raw_log` (Spalten `mx_ut…`): 360°
  drehen, die Feldstärke sollte konstant bleiben.
- **Start im Kreis:** Bis zum nächsten ruhigen Geradeausflug kommt das
  klassische Vario. Das Magnetometer braucht nach jedem Start wieder einen
  Vollkreis.
- **GPS-Rate:** FLARM, PowerFLARM und LX PowerMouse geben GPS mit 1 Hz aus
  (FLARM Data Port ICD FTD-012: „Sent once per second“, nicht einstellbar).
  Die schnellen Larus-Algorithmen (Lage aus GPS-Beschleunigung, GNSS/INS-Vario)
  laufen deshalb nur mit eigenem Empfänger im 10-Hz-Modus (5.4).
- **10-Hz-Modus mit Larus:** nur im Simulator geprüft. Mit zwei Antennen ist
  Larus dort etwa so gut wie unsere Fusion, in Turbulenz beim Kurs deutlich
  besser. Mit einer Antenne hängt alles an der Magnetometer-Kalibrierung:
  Im ersten Flug (ohne gespeicherte Kalibrierung) sind Kurs und Lage
  anfangs mehrere Grad falsch, in sehr gleichmäßigen Kreisen auch viel mehr.
  Mit gespeicherter Kalibrierung ist Larus ähnlich gut wie unsere Fusion.
  Ob XCSoar den Momentanwind (`$PLARW,…,I`) anzeigt, ist nicht geprüft.

## 12. Herkunft und Lizenzen

- **sensord_fusion** ist ein Fork von Openvario/sensord und steht wie dieses
  unter der **GPL-3.0-or-later**. Alle neuen Dateien tragen den sensord-Kopf.
- **Larus-Protokoll:** sensord_fusion gibt Daten im **NMEA-Format des
  Larus-Protokolls** (`$PLARA`, `$PLARW`) aus, damit der vorhandene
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
- **Larus-Navigator (10-Hz-Modus):** Die Quellen in `larus/` stammen
  **unverändert** aus sw_algorithms_lib (Stand ff3db42, Copyright Dr. Klaus
  Schaefer und Larus-Mitwirkende, GPL-3.0-or-later; Liste in
  `larus/README.md`). Darin enthalten sind Matrixfunktionen aus ARM
  CMSIS-DSP (Copyright ARM Limited, **Apache-2.0**, Lizenztext in
  `larus/ARM_math/LICENSE-Apache-2.0`). `fusion/larus_nav.cpp` ruft sie so
  auf wie `organizer_t` der Larus-Firmware. Die Unterschiede zur Firmware
  stehen im Kopf dieser Datei (Magnetometer-Speicherung in einer Datei,
  Start der Kalibrierung aus unserem Modell, Berechnung im 10-Hz-Schritt,
  Larus-Standardwerte als Konfiguration).
- „Larus“ ist der Name eines Produkts des larus-breeze-Projekts.
  sensord_fusion ist **kein Larus** und steht in keiner Verbindung dazu.
- **OpenVario-Protokoll** `$POV` und der Rückkanal `$POV,C`: wie im
  XCSoar-Treiber „OpenVario“ definiert.
