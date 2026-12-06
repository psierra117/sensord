# sensord_fusion – Einführung und Anleitung

Stand: 2026-12-06 · Branch `imu-mpu9150` (github.com/psierra117/sensord) ·
meta-openvario Branch `sensord-imu`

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

sensord_fusion ist ein **eigenes Paket neben dem klassischen sensord**. Es
läuft immer nur einer von beiden; welcher, wählt man in XCSoar.

## 2. Überblick

```
          Sensorboard (I2C)
  ┌──────────────────────────────┐
  │ 2× MS5611 (statisch, TEK)    │
  │ AMS5915 (Staudruck)          │──┐
  │ MPU-9150 (Gyro, Accel, Mag)  │  │
  └──────────────────────────────┘  │
                                    ▼
                         ┌─────────────────────┐   Port 4356  $POV (Vario, Drücke)
                         │   sensord_fusion    │──────────────▶ XCSoar Gerät A (OpenVario)
                         │                     │◀────────────── MC, Ballast, Mücken ($POV,C)
                         │  - Vario-Fusion     │   Port 4354  $PLARA Lage/Kurs, $PLARW Wind
                         │  - Lage (AHRS)      │──────────────▶ XCSoar Gerät B (Larus)
                         │  - Kurs/Wind (EKF)  │   Port 4355  GPS-Sätze (RMC) des FLARM
                         └─────────────────────┘◀────────────── XCSoar Gerät C (NMEA output)
```

XCSoar lauscht auf den Ports, sensord_fusion verbindet sich als Client. Fehlt
eine Verbindung, versucht sensord_fusion es alle 2 s erneut, ohne den Rest zu
stören.

### Bausteine im Code

| Datei | Aufgabe |
|---|---|
| `mpu9150.c` | IMU-Treiber, Einbaulage, Gyro-Kalibrierung, Magnetometer (AK8975) |
| `vario_fusion.c` | Lage (Mahony-Filter) und Kalman-Filter für Höhe, Steigen, Fahrt und Anstellwinkel; daraus das TE-Vario |
| `heading_wind.c` | erweitertes Kalman-Filter (12 Zustände) für Kurs, Wind, Magnetometer-Kalibrierung und GPS-Verzögerung |
| `xcsoar_link.c` | nicht blockierende TCP-Verbindungen zu XCSoar |
| `nmea.c` | `$POV`-, `$PLARA`- und `$PLARW`-Sätze; liest `$GPRMC` und `$POV,C` |
| `main.c` | Messschleife (12,5 ms), Konfiguration, Logs, Umschaltung per SIGHUP |
| `tools/` | Simulator, Replay und Auswertung (siehe Abschnitt 10) |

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
| XCSoar-Port | 4353 | 4356 (+ 4354, 4355) |

Ergebnisse im Simulator (Mittel über mehrere Flüge):
- **Vario-Verzögerung:** im Bart etwa 0,5 s statt 1,5 s.
- **Fehler in Turbulenz:** etwa ein Drittel kleiner.
- **Kursfehler:** etwa 1°.
- **Windfehler:** etwa 0,5 m/s.

## 4. Installation

sensord_fusion ist ab dem Image mit meta-openvario Branch `sensord-imu` dabei:

| | sensord (Original) | sensord_fusion |
|---|---|---|
| Rezept | `sensord_0.3.5.bb` | `sensord-fusion_git.bb` |
| Programm | `/opt/bin/sensord` | `/opt/bin/sensord_fusion` |
| Config | `/opt/conf/sensord.conf` | `/opt/conf/sensord_fusion.conf` |
| Dienst | `sensord.service` (ab Werk **an**) | `sensord-fusion.service` (ab Werk **aus**) |

Dazu gehören:
- `/usr/bin/sensord-fusion-vario-mode`: schaltet das Vario um.
- die XCSoar-Menüdatei `Fusion.xci`
- ein XCSoar-Patch, der „Sensors (fusion)“ unter *System Services* anzeigt.

**Immer nur ein Dienst:** Die beiden Dienste schließen sich gegenseitig aus
(`Conflicts=`). Wer startet, deaktiviert den anderen, damit die Wahl auch nach
einem Neustart gilt.

## 5. Einrichtung in XCSoar

### 5.1 Geräte

Unter *Konfiguration → Geräte* werden vier Geräte angelegt, jeweils mit
Port-Typ **„TCP port“**. Alle können dauerhaft eingetragen bleiben; es
verbindet sich nur der laufende Dienst.

| Gerät | Port | Treiber | Zweck |
|---|---|---|---|
| A1 | 4353 | OpenVario | sensord (Original), wie bisher |
| A2 | 4356 | OpenVario | sensord_fusion: Vario, Drücke, Rückkanal MC/Ballast/Mücken |
| B | 4354 | Larus | sensord_fusion: Lage, Kurs, Wind |
| C | 4355 | NMEA output | leitet die FLARM-Daten (GPS) an sensord_fusion weiter |

Das FLARM selbst bleibt wie gewohnt auf seinem eigenen Gerät. Gerät C kommt
nur zusätzlich dazu.

### 5.2 Wind

Unter *Konfiguration → Glide Computer → Wind* muss **„External wind“** an
sein. Das ist der XCSoar-Standard. Dann verwendet XCSoar den Wind von
sensord_fusion.

### 5.3 Menüdatei

Unter *Konfiguration → System → Language, Input → Events* wählt man
**`Fusion.xci`**. Das Feld erscheint nur im Experten-Modus. Mit
`openvario.xci` hat man wieder das Original-Menü.

## 6. Bedienung

### 6.1 Menü SENSORD (mit `Fusion.xci`)

Im Quickmenü unter **Vario → SENSORD** gibt es vier Knöpfe:

| Knopf | Wirkung |
|---|---|
| **Sensord Original** | startet das klassische sensord; sensord_fusion geht aus |
| **Sensord Fusion** | startet sensord_fusion; das klassische geht aus |
| **Vario Classic** | sensord_fusion sendet das Vario wie das Original |
| **Vario Enhanced** | sensord_fusion sendet das Vario mit IMU |

- **Vario Classic/Enhanced** schaltet sofort um, ohne Neustart, und geht auch
  im Flug.
- **Sensord Original/Fusion** startet den Dienst neu. Das Vario fehlt dabei
  1–2 s.
- Die Wahl bleibt nach dem Ausschalten erhalten.

Alternativ geht das Umschalten unter *Konfiguration → System → System
Services* mit „Sensors“ und „Sensors (fusion)“.

### 6.2 Notfall

Verhält sich sensord_fusion nicht wie erwartet, drückt man
**Sensord Original**. Damit läuft wieder das unveränderte klassische sensord.
Neu flashen ist dafür nicht nötig.

## 7. Erster Test am Boden

1. **Sensord Fusion** wählen.
2. Ein paar Sekunden **stillhalten**: sensord_fusion kalibriert den Gyro und
   erkennt die Einbaulage. Eine Fläche am Boden oder ein tiefes Heck stören
   nicht.
3. **Nase anheben:** Der Längsneigungswinkel muss positiv werden. Prüfen lässt
   sich das im XCSoar-Gerätemonitor von Gerät B in `$PLARA,<roll>,<pitch>,…`.
4. **Rechte Fläche absenken:** Der Querneigungswinkel muss positiv werden.
5. **GPS-Empfang abwarten** und das Flugzeug drehen oder schieben: Im
   Gerätemonitor von Gerät B sollte das Kursfeld in `$PLARA` gefüllt werden.
   Dafür braucht es GPS und Fahrt, am Boden also eventuell erst im Flug.
6. **Log ansehen** (nur mit Shell-Zugang):
   ```
   journalctl -u sensord-fusion -b
   ```
   Dort stehen erkannte Einbaulage, Gyro-Nullpunkt, „Vario fusion: aligned“,
   Verbindungen und Magnetometer-Status.

## 8. Verhalten in besonderen Situationen

| Situation | Verhalten |
|---|---|
| **Start im Flug** (Dienstwechsel, Neustart) | Kalibrierung nur bei etwa 1 g und ruhiger Drehrate. Sonst wird der zuletzt am Boden gespeicherte Gyro-Nullpunkt verwendet (`/opt/conf/sensord_fusion.gyro`). Die Lage richtet sich erst bei 3 s ruhigem Geradeausflug aus; bis dahin wird das **klassische Vario** gesendet. |
| **Unplausible Werte** | Die Fusion startet sich selbst neu und sendet bis dahin das klassische Vario. |
| **FLARM/GPS fällt aus** | Vario und Lage laufen unverändert weiter. Der Kurs hält sich mit Magnetometer, ohne Magnetometer gilt er nach etwa 2 min als ungültig. Wind wird nach 30 s nicht mehr gesendet; XCSoar zeigt den letzten Wind noch 10 min. Kommt das GPS zurück, ist alles sofort wieder da. |
| **Magnetometer** | Es kalibriert sich im Kreisflug gegen den GPS-Kurs und schaltet sich nach einem Vollkreis ein. Bei mehr als 15° Abweichung oder 25 % Feldstärke-Änderung geht es aus; nach 30 s ohne Auffälligkeiten wieder an. Nach 120 s im Aus-Zustand lernt es neu. |
| **Ballast** | XCSoar sendet die Überladung; sensord_fusion passt die Anstellwinkel-Schätzung an. |
| **GPS-Verzögerung** | wird im Kreisflug automatisch gelernt (getestet 0–1,2 s) |

## 9. Konfiguration (`/opt/conf/sensord_fusion.conf`)

Für den Normalfall muss nichts geändert werden. Die wichtigsten Schlüssel:

| Schlüssel | Standard | Bedeutung |
|---|---|---|
| `imu_sensor 0x68 1` | an | IMU einschalten (Adresse, I2C-Bus) |
| `vario_fusion on\|te` | `on` | `on` = Vario Classic, `te` = Vario Enhanced; das Menü setzt diesen Wert |
| `xcsoar_port` | 4356 | Hauptverbindung zu XCSoar |
| `larus_output [port]` | 4354 | Lage, Kurs und Wind im Larus-Format |
| `gnss_input [port]` | 4355 | GPS-Daten von XCSoar |
| `imu_mag on\|off` | on | Magnetometer verwenden |
| `fusion_aoa_coeff` | 6.0 | Flugzeugmasse / (Flügelfläche · 5,5) in kg/m²; ±25 % Fehler sind tolerierbar |
| `fusion_tek 1.0\|off` | 1.0 | TEK-Düsen-Kompensationsfaktor, `off` = ohne TEK-Druck |
| `fusion_output_tau` | 0.5 | Glättung des Varios in s |
| `gnss_latency` | 0.3 | Startwert der GPS-Verzögerung in s (wird gelernt) |
| `raw_log [verzeichnis]` | aus | Rohdaten-Log, etwa 35 MB/h |
| `imu_orientation`, `imu_rotation` | automatisch | nur für abweichend zusammengebaute Geräte |
| `imu_gyro_bias x y z` | gemessen | fester Gyro-Nullpunkt in °/s |
| `output_POV_A_G` | aus | `$POV,A`/`$POV,G` (Beschleunigung, Drehrate) an XCSoar |

Nach Änderungen: `systemctl restart sensord-fusion`. Nur `vario_fusion` wird
auch ohne Neustart übernommen (`systemctl kill -s HUP sensord-fusion`).

## 10. Entwicklung und Auswertung

Unter `tools/` liegen Werkzeuge, mit denen sich Änderungen ohne Hardware
prüfen lassen:

| Werkzeug | Zweck |
|---|---|
| `tools/sim/simulate.py` | Segelflug-Simulator; schreibt Daten im `raw_log`-Format plus „Wahrheit“ |
| `fusion_replay` (`make fusion_replay`) | rechnet Vario, Lage, Kurs und Wind auf einem Log nach, auch auf echten Flug-Logs |
| `tools/sim/evaluate.py` | Vario-Vergleich alt/neu gegen die Wahrheit |
| `tools/sim/evaluate_wind.py` | Kurs, Wind und Magnetometer gegen die Wahrheit |

```
make fusion_replay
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
  richtungsabhängige Verzerrung durch Eisen direkt am Board. Wechselnde Ströme
  in der Nähe (Funkgerät beim Senden) können stören; dann schaltet es sich ab.
  Prüfen lässt sich das am Boden mit `raw_log` (Spalten `mx_ut…`): 360°
  drehen, die Feldstärke sollte konstant bleiben.
- **Kalibrierung:** Die Menüfunktion „Calibrate Sensors“ stoppt keinen
  laufenden Sensors-Dienst. Das gilt schon für das Original. Vorher beide
  Dienste unter *System Services* stoppen.
- **Start im Kreis:** Bis zum nächsten ruhigen Geradeausflug kommt das
  klassische Vario. Das Magnetometer braucht nach jedem Start wieder einen
  Vollkreis.

## 12. Herkunft und Lizenzen

- **sensord_fusion** ist ein Fork von Openvario/sensord und steht wie dieses
  unter der **GPL-3.0-or-later**. Alle neuen Dateien tragen den sensord-Kopf.
- **Larus:** sensord_fusion gibt Daten im **NMEA-Format des Larus-Protokolls**
  (`$PLARA`, `$PLARW`) aus, damit der vorhandene XCSoar-Treiber „Larus“ sie
  lesen kann. Feldinhalte und Bedeutung wurden aus dem Larus-Treiber von
  XCSoar abgeleitet (`src/Device/Driver/Larus.cpp`, GPL-2.0-or-later); die
  Protokollbeschreibung ist
  [doc_larus/Larus_NMEA_Protocol.md](https://github.com/larus-breeze/doc_larus/blob/master/documentation/Larus_NMEA_Protocol.md).
  **Es wurde kein Quellcode aus Larus (Firmware, Tools) oder aus XCSoar
  übernommen.** Die Algorithmen sind eigene Implementierungen bekannter
  Verfahren (Mahony-Filter, erweiterte Kalman-Filter, Windschätzung aus GPS
  und Fahrt). „Larus“ ist der Name eines Produkts des larus-breeze-Projekts.
  sensord_fusion ist **kein Larus** und steht in keiner Verbindung dazu; der
  Name erscheint nur zur Beschreibung der Kompatibilität.
- **XCSoar-Patch** (`0003-SystemdServiceList-add-sensord-fusion.patch`):
  eigene Änderung an XCSoar, GPL-2.0-or-later wie XCSoar.
- **OpenVario-Protokoll** `$POV` und der Rückkanal `$POV,C`: wie im
  XCSoar-Treiber „OpenVario“ definiert.
