[![Codacy Badge](https://app.codacy.com/project/badge/Grade/287d1bdc451443e08c8f28a054050d46)](https://www.codacy.com/gh/Openvario/sensord?utm_source=github.com&amp;utm_medium=referral&amp;utm_content=Openvario/sensord&amp;utm_campaign=Badge_Grade)

# sensord
Daemon to poll air data from Openvario sensorboard

## sensord_fusion

sensord_fusion ist ein Upgrade für das OpenVario. Es nutzt Hardware, die im
OpenVario-Sensorboard und in gängigen Konfigurationen (z. B. SteFly OpenVario
mit FLARM) bereits vorhanden ist: die Drucksensoren wie der klassische
sensord, zusätzlich die **IMU MPU-9150** des Sensorboards (Gyroskop,
Beschleunigungssensor, Magnetometer) und das GPS des FLARM. Neue Hardware ist
nicht erforderlich.

> **Status:** Entwickelt und im Simulator geprüft, **noch nicht im Flug
> erprobt**. Der klassische sensord bleibt im Image und ist ab Werk aktiv;
> die Rückkehr zu ihm ist jederzeit in XCSoar möglich.

### Funktionen

| | klassischer sensord | sensord_fusion |
|---|---|---|
| Vario | Drücke (TEK) | wählbar, auch im Flug: **Classic** (wie bisher), **Fusion** (IMU und Drücke, schneller), **Larus** (nur mit eigenem GNSS-Empfänger) |
| Höhe, Fahrt, Temperatur, Spannung | ja | ja |
| Lage (Quer- und Längsneigung) | – | ja |
| Steuerkurs (rwSK) | – | ja, aus Kreisel, GPS und Magnetometer |
| Wind | XCSoar im Kreisflug | ja, auch im Geradeausflug |
| Position | – | mit eigenem USB-Empfänger 10 Hz |
| Ballast, MC, Mücken, QNH aus XCSoar | – | ja |

sensord_fusion meldet sich bei XCSoar und OpenSoar als Gerät mit dem
Treiber **Larus**; eine Larus-Hardware ist nicht nötig. Ist das gewählte
Vario nicht bereit, sendet sensord_fusion das klassische Vario. Vario
Fusion, Lage und Wind werden erst gesendet, wenn das neue Vario mit dem
klassischen übereinstimmt: Die Differenz, über 3 s gemittelt, muss 5 s
lang unter 1 m/s bleiben. Mit eigenem Empfänger sind Lage, Steuerkurs und
Wind zum Vergleich auch vom Larus-Navigator wählbar.

### Ausbaustufen

| Ausstattung | Ergebnis |
|---|---|
| OpenVario mit Sensorboard | Vario Fusion, Lage |
| + FLARM über XCSoar „NMEA output“ (FLARM-GNSS) | Steuerkurs und Wind, auch im Geradeausflug |
| + Magnetometer am Boden kalibriert | Steuerkurs und Wind vom Start an |
| + u-blox-Empfänger am USB (Single-GNSS, ca. 20–40 €) | 10-Hz-Position, glattere Flugspur, Lage und Wind gestützt, Vario Larus wählbar |
| + zweiter Empfänger, zwei Antennen (Dual-GNSS) | Steuerkurs ohne Magnetometer, bester Wind |
| + Außentemperatursensor | genauere Luftdichte und wahre Fahrt (TAS) |

### Installation

Das Paket `sensord-fusion` (Rezept `sensord-fusion_0.1.0.bb` in
meta-openvario) ersetzt im Image das Paket `sensord` und enthält beide
Programme. Es gibt weiterhin einen Dienst (`sensord.service`) und eine
Konfiguration (`/opt/conf/sensord.conf`). Ab Werk läuft der klassische
sensord.

Umschalten in XCSoar unter *Konfiguration → Setup → System Tools* (am
Boden):

- **Sensor daemon: sensord fusion**
- **Sensor daemon: classic sensord**

Unter OpenSoar, das keine System Tools hat, liegt dieselbe Auswahl im
Schnellmenü (siehe unten). Die Auswahl bleibt auch über ein Systemupdate
erhalten. sensord_fusion arbeitet ohne variod, das Audio-Vario erzeugt
XCSoar bzw. OpenSoar selbst; der Umschalter stellt variod passend ab und
wieder an.

### Einrichtung in XCSoar

1. *Konfiguration → Geräte*, jeweils Port-Typ „TCP port“:

   | Gerät | Port | Treiber | Zweck |
   |---|---|---|---|
   | A | 8880 | Larus | sensord_fusion |
   | B | 4353 | OpenVario | nur für den klassischen sensord |
   | C | – | FLARM | wie bisher |
   | D | 8881 | NMEA output | gibt das FLARM-GPS an sensord_fusion weiter |

   Alle Geräte können eingetragen bleiben; das jeweils nicht laufende
   Programm bleibt ohne Verbindung. Das OpenVario-Profil trägt für den
   klassischen sensord Port 4352 ein; mit XCSoar ist 4353 richtig.
2. *Konfiguration → Glide Computer → Wind*: **External wind** an
   (XCSoar-Standard).
3. *Konfiguration → System → Language, Input → Events* (Experten-Modus):
   **`Fusion.xci`**. Damit hat das Schnellmenü (F1) am Ende die Einträge
   **Vario source**, **Nav source** und **Fusion Status**.
4. *Konfiguration → Flugzeug*: das Flugzeug mit Leermasse, maximalem
   Wasserballast und Flügelfläche anlegen und wählen, dazu das
   Pilotengewicht. sensord_fusion liest diese Werte selbst (Anleitung 1.5).

**OpenSoar:** Geräte und Wind genauso, dazu das Audio-Vario von OpenSoar
einschalten und als Events **`FusionOpenSoar.xci`** wählen (liegt nach dem
ersten Start von OpenSoar und einem Neustart in `data/OpenSoarData`). Das
Schnellmenü enthält dann zusätzlich **Sensor daemon** und die
Kalibriereinträge **IMU cal.**; beide nimmt sensord_fusion nur am Boden an
(Fahrt und GNSS-Geschwindigkeit niedrig).

### Kalibrieren (einmalig, am Boden)

Alle Schritte unter *System Tools* (OpenSoar: Schnellmenü „IMU cal.“),
jeweils mit Anleitung auf dem Bildschirm:

1. **IMU calibration: six sides** – Gerät ausgebaut nacheinander auf alle
   sechs Seiten legen, je 5 s still. Einmal pro Gerät. **Ohne diese
   Kalibrierung sendet sensord_fusion keine Lage und keinen Wind**; das
   Vario arbeitet trotzdem.
2. **IMU calibration: mounting** – eingebaut, Flächen waagerecht, Heck in
   Fluglage (nach Wägebericht), 10 s Ruhe. Einmal pro Einbau.
3. **IMU calibration: magnetometer** – mit GPS-Position, abseits von Hallen
   und Fahrzeugen, alle Geräte an; Flugzeug in etwa einer Minute einmal auf
   dem Hauptrad drehen. Neu nach Änderungen im Cockpit.

**IMU calibration: status** zeigt den Stand. Ohne Schritt 3 lernt
sensord_fusion das Magnetometer im Kreisflug und behält es für die nächsten
Flüge.

### Im Flug

- **Vario source** (Schnellmenü) wählt Classic → Fusion → Larus → Classic,
  sofort und ohne Neustart. Ab Werk: Classic.
- **Nav source** wählt Lage, Steuerkurs und Wind von Fusion (ab Werk) oder
  vom Larus-Navigator (nur mit eigenem Empfänger).
- **Fusion Status** zeigt, was gerade verwendet und gesendet wird.
- **Notfall:** Vario source wählen, bis CLASSIC erscheint. Am Boden zurück
  zum klassischen sensord über *System Tools* (OpenSoar: Sensor daemon).

### Eigener GNSS-Empfänger (optional)

Ein u-blox-Empfänger ab Generation 7 am USB (z. B. VK-162, M8, M9, M10,
ZED-F9P) wird ohne Einstellung erkannt und bei jedem Anstecken eingerichtet,
nur im RAM. Sobald sein Fix gut genug ist, liefert er die Position an XCSoar
(Gerät A vor dem FLARM); fällt er aus, übernimmt sofort wieder das FLARM.
Damit er nach dem Anstecken schneller bereit ist, speichert sensord_fusion
Almanach, Schaltsekunden und letzte Position und gibt sie ihm beim nächsten
Anstecken zurück. Für Dual-GNSS kommen zwei ZED-F9P-Platinen an den USB
(Hub); sensord_fusion richtet sie als Basis und Rover ein und leitet die
Korrekturdaten weiter, ohne Kabel zwischen den Platinen.
**Am OpenVario noch nicht erprobt.**

### Dokumentation

- [docs/sensord_fusion.md](docs/sensord_fusion.md) – ausführliche Anleitung:
  Einrichtung im Detail, Kalibrierung, Statusanzeige, Konfiguration,
  Verhalten in besonderen Situationen, Grenzen.
- [docs/sensord_fusion_technik.md](docs/sensord_fusion_technik.md) –
  Technik: Datenpfade, Filter und Algorithmen, physikalische Hintergründe,
  Ergebnisse im Simulator, Herkunft der Verfahren und Literatur.
- [tools/sim/README.md](tools/sim/README.md) – Simulator, Replay und
  Versuchsprotokolle (Englisch).

### Bauen

`make` baut den klassischen `sensord` und `sensord_fusion` nebeneinander. Die
C-Quellen im Hauptordner sind der klassische sensord, unverändert;
sensord_fusion liegt in `fusion/`, die OpenVario-Anbindung (Startskript,
Umschalter, Kalibrierskripte, XCSoar System Tools) in `openvario/`.
`make install-openvario` installiert beides wie das Rezept.

## License

GPL-3.0-or-later, see the file headers and [AUTHORS](AUTHORS).

Third party code:

- **Larus flight sensor firmware**
  ([larus-breeze/sw_algorithms_lib](https://github.com/larus-breeze/sw_algorithms_lib),
  Copyright 2021-2026 Dr. Klaus Schaefer, GPL-3.0-or-later): the six position
  accelerometer calibration and the mounting trim (`fusion/imu_cal.c`, from
  `organizer.cpp`/`organizer.h`) and the circling state of the AHRS
  (`fusion/vario_fusion.c`, from `AHRS.cpp` and `NAV_tuning_parameters.h`), ported
  to C and adapted. The folder `larus/` holds the Larus navigator for the
  Single- and Dual-GNSS (own GNSS receiver on USB), unchanged (see `larus/README.md`),
  with matrix functions of ARM CMSIS-DSP (Copyright ARM Limited,
  Apache-2.0, `larus/ARM_math/LICENSE-Apache-2.0`).
  sensord_fusion is not a Larus product and not affiliated
  with the larus-breeze project; the name is used to describe the
  compatibility of the NMEA output (`$PLARA`, `$PLARW`, see
  [doc_larus](https://github.com/larus-breeze/doc_larus), CC-BY-SA-4.0).
