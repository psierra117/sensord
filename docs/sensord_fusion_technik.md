# sensord_fusion – Funktionsweise, Datenpfade und Algorithmen

Stand: 2026-12-10 · Branch `sensord-fusion` des sensord-Repositorys

sensord_fusion ist ein Upgrade für das OpenVario auf vorhandener Hardware
(Sensorboard mit Drucksensoren und IMU, FLARM-GPS; optional ein
GNSS-Empfänger am USB). Dieses Dokument beschreibt die internen Abläufe von
sensord_fusion: welche
Daten wann gelesen werden, welche Wege sie nehmen, welche Schätzverfahren sie
verarbeiten und welche Prüfungen über die Ausgabe entscheiden. Die Bedienung
steht in der Anleitung [`sensord_fusion.md`](sensord_fusion.md). Abschnitt 15
nennt für jedes Verfahren seine Herkunft und die zugrunde liegende Literatur.

> **Status:** Alle angegebenen Güten stammen aus dem Simulator
> (`tools/sim/`). Eine Erprobung auf der Hardware und im Flug steht aus.
> Zahlenwerte von Parametern sind die Voreinstellungen im Quelltext; die
> Quelltextstellen sind jeweils angegeben.

## Inhalt

1. Begriffe und Koordinatensysteme
2. Programmaufbau und Zeitablauf
3. Datenpfade
4. Vorverarbeitung der Sensordaten
5. Lageschätzung (AHRS)
6. Vertikalkanal und TE-Vario
7. Überwachung und Freigabe
8. Steuerkurs- und Windschätzung
9. Kalibrierverfahren
10. Eigener GNSS-Empfänger
11. Larus-Navigator (Vario Larus)
12. Vario-Auswahl und Ausgabe an XCSoar
13. Rückfallverhalten
14. Werkzeuge und Ergebnisse im Simulator
15. Herkunft der Verfahren und Literatur

---

## 1. Begriffe und Koordinatensysteme

| Begriff | Bedeutung |
|---|---|
| Körperfestes System (body) | x nach vorn (Rumpflängsachse), y nach rechts, z nach unten |
| Erdfestes System (NED) | Nord, Ost, unten (*north, east, down*) |
| Spezifische Kraft **f** | Messwert des Beschleunigungssensors: **f** = **a** − **g**; in Ruhe zeigt sie nach oben (im Körpersystem −**g**) |
| Drehrate **ω** | Messwert des Gyroskops im Körpersystem |
| φ, θ, ψ | Roll-, Nick- und Gierwinkel (Euler-Folge z-y-x); ψ ist der rechtweisende Steuerkurs |
| Steuerkurs ψ (rechtweisend) | *true heading*: Richtung der Rumpflängsachse gegen geografisch Nord; Zustand des EKF (8), gesendet in `$PLARA` |
| Kurs über Grund χ (rechtweisend) | *track*: Richtung der GNSS-Geschwindigkeit, χ = atan2(v_E, v_N); geht nur als Messung (v_N, v_E) ins EKF, gesendet in `$GPRMC` |
| Schiebewinkel β | Winkel zwischen Rumpflängsachse und Anströmung; im Modell null (8.3), nicht gemessen |
| GNSS-Steuerkurs | Steuerkurs, wie ihn das EKF allein aus GNSS-Geschwindigkeit, Fahrt und Kurvenflug bestimmt (ohne Magnetometer und Antennen) |
| q | Staudruck (Pa) |
| TAS | wahre Fahrt (*true airspeed*) |
| TE-Vario | Änderung der Energiehöhe h + v²/(2g) |
| GNSS | Satellitennavigation; Quelle FLARM (1 Hz) oder eigener u-blox-Empfänger (10 Hz) |

Winkel sind im Quelltext im Bogenmaß, in Ausgaben und Protokollen in Grad.
Drücke werden in Pa geführt; die Treiber der Drucksensoren des klassischen
sensord liefern hPa (Faktor 100 an den Übergabestellen).

## 2. Programmaufbau und Zeitablauf

### 2.1 Module

| Datei | Aufgabe |
|---|---|
| `fusion/main.c` | Messschleife, Konfiguration, Vario-Auswahl, Ausgabe, Status, Signale |
| `fusion/mpu9150.c` | Treiber MPU-9150 (FIFO, 100 Hz) und AK8975 (Magnetometer, 10 Hz), Achsenzuordnung, Gyro-Nullpunkt beim Start |
| `fusion/vario_fusion.c` | Lage (komplementäres Filter) und Kalman-Filter des Vertikalkanals |
| `fusion/heading_wind.c` | erweitertes Kalman-Filter für Steuerkurs, Wind und Magnetometer-Modell |
| `fusion/heading_check.c` | Prüfung eines Steuerkurses gegen die GNSS-Geschwindigkeitsvektoren (Winddreieck) |
| `fusion/flight.c` | Boden oder Flug aus Staudruck und GNSS-Geschwindigkeit über Grund (12.4) |
| `fusion/imu_cal.c`, `fusion/imu_eeprom.c` | Kalibrierung des Beschleunigungssensors, Einbaulage, Speicherung |
| `fusion/mag_ground.c` | Magnetometer-Bodenkalibrierung |
| `fusion/usb_gnss.c` | eigener u-blox-Empfänger (UBX-Protokoll) |
| `fusion/larus_nav.cpp`, `fusion/larus_guard.c` | Anbindung, Start und Überwachung des Larus-Navigators |
| `fusion/xcsoar_link.c`, `fusion/nmea.c` | nicht blockierende TCP-Verbindungen, NMEA-Sätze |
| `larus/` | Quellen des Larus-Navigators, unverändert übernommen |
| Hauptordner | Treiber der Drucksensoren und klassisches Vario (`KalmanFilter1d.c`), gemeinsam mit dem klassischen sensord genutzt und unverändert |
| `openvario/` | Startskript, Umschalter, Kalibrierskripte, XCSoar System Tools, Lua-Skripte und `Fusion.xci` |
| `tools/` | Simulator, Replay und Auswertung (Abschnitt 14) |

Die Quelldateien im Hauptordner sind der klassische sensord, unverändert wie
im offiziellen `master` (gleicher Objektcode); ergänzt sind dort nur
`Makefile`, `sensord.conf`, `README.md`, `AUTHORS` und `.gitignore`.
sensord_fusion hat eigene Fassungen von `main.c`, `nmea.c`, `24c16.c`,
`cmdline_parser.c` und `configfile_parser.c` in `fusion/`.

### 2.2 Messschleife

Eine einzige Schleife ohne Threads läuft mit einer Periode von 12,5 ms
(80 Hz), vorgegeben durch die Wandlungszeit der MS5611-Drucksensoren
(`sensor_wait(12500)`). In jedem Durchlauf:

1. **Drucksensoren** (klassischer Code): Die beiden MS5611 werden
   abwechselnd gelesen; ungerade Durchläufe liefern den statischen Druck,
   gerade den TEK-Druck. Jeder Sensor liefert also 40 Hz. Der AMS5915
   (Differenzdruck) wird in jedem Durchlauf gelesen, der ADS1110
   (Bordspannung) in jedem vierten.
2. **IMU-FIFO leeren** (`mpu9150_read_fifo`), erst nachdem die nächsten
   Druckwandlungen gestartet sind, damit der zusätzliche Busverkehr deren
   Zeitbezug nicht verschiebt. Der MPU-9150 tastet mit 100 Hz ab; pro
   Durchlauf liegen daher ein oder zwei Abtastwerte vor. Weiterverarbeitet
   wird ihr Mittelwert, und der Zeitschritt ist die von den Abtastwerten
   überdeckte Zeit (n/100 s), nicht die Schleifenzeit.
3. **Kalibrierschritt** (sechs Seiten, Bodenmessungen) und **Fusionsschritt**
   (Lage, Vertikalkanal, Steuerkursfilter-Vorhersage).
4. **Magnetometer, GNSS, Verbindungen** (`heading_wind_step`): AK8975 alle
   acht Durchläufe (10 Hz), USB-Empfänger und TCP-Verbindungen nicht
   blockierend abfragen.
5. **Status** einmal pro Sekunde nach `/run/sensord-fusion-status`.
6. **Ausgabe** an XCSoar (`larus_output`, Abschnitt 12).

Keine Operation in der Schleife wartet auf eine Gegenstelle: Sockets und der
USB-Empfänger sind nicht blockierend geöffnet; ein Sendepuffer, der voll ist,
führt zum Verwerfen des Satzes, nicht zum Warten.

### 2.3 Start

1. Konfiguration lesen, Signale einrichten (`SIGHUP`: Vario-Modus neu lesen;
   `SIGUSR1`, `SIGUSR2`, `SIGRTMIN+1`: Kalibrierungen starten).
2. Drucksensoren und IMU einrichten; Kalibrierdatei und EEPROM-Block lesen
   und abgleichen (Abschnitt 9.6).
3. 120 Durchläufe (1,5 s) ohne Ausgabe: Temperaturfilter der MS5611 füllen,
   Gyro-Nullpunkt messen (Abschnitt 4.3), Einbaulage im Instrumentenbrett aus
   der Schwerkraft erkennen.
4. Messschleife.

## 3. Datenpfade

### 3.1 Übersicht

```
 Sensorboard (I2C)                      Vorverarbeitung             Schätzung                    Ausgabe (Gerät A, TCP 8880)
 ─────────────────                      ───────────────             ─────────                    ───────────────────────────
 MS5611 statisch ─40 Hz─┐
 MS5611 TEK ─────40 Hz─┼─► Glitch-Komp. ─┬─► Kalman 1D (klassisch) ───────────── Classic ──┐
 AMS5915 q ──────80 Hz─┘   (klassisch)    │                                                  │
                                           └─► Druckhöhe, TAS ─┐                              │
 MPU-9150 f, ω ─100 Hz─► Achsen, Gyro-NP, ─┬─► AHRS (Mahony) ─┼─► Kalman Vertikalkanal ─ Fusion ──┼─► $PLARV 20 Hz
                         Beschl.-Kal.,     │                  │                                  │
                         Einbaulage        │                  └─► EKF Steuerkurs/Wind ────────┬──┼─► $PLARA 10 Hz
 AK8975 m ──────10 Hz─► Achsen ────────────┴──────────────────────► (Magnetometer) ──────────┤  │   $PLARW 1 Hz
                                                                                              │  │
 FLARM ─► XCSoar ─► NMEA output (TCP 8881) ─► $GPRMC (1 Hz) ─► EKF Steuerkurs/Wind (GNSS)     │  │
 u-blox (USB) ─► NAV-PVT 10 Hz ─┬─► Larus-Navigator ─► Vario ─────────────────────── Larus ──────┘
                                ├─► 10 Hz an AHRS (Schwerkraft aus der Geschwindigkeitsänderung)
                                ├─► 10 Hz Steuerkurs aus zwei Antennen an EKF Steuerkurs/Wind (Dual-GNSS)
                                ├─► 1 Hz Geschwindigkeit an EKF Steuerkurs/Wind
                                └─► $GPRMC/$GPGGA 10 Hz ─────────────────────────────────────────► Position, Kurs über Grund
 XCSoar ─► $PLARS (MC, Ballast, Mücken, QNH) ─► Anstellwinkel-Modell (Ballast), Status
 Temperatursensor (optional) ─► Luftdichte ─► TAS, Dichte ─────────────────────────────────────► $PLARB, $PLARD 1 Hz
```

### 3.2 Datenquellen

| Quelle | Rate | Verbindung | Verwendung |
|---|---|---|---|
| MS5611 (statisch) | 40 Hz | I2C | Druckhöhe, Vertikalkanal, Luftdichte |
| MS5611 (TEK) | 40 Hz | I2C | klassisches Vario, Vertikalkanal (geringes Gewicht) |
| AMS5915 | 80 Hz | I2C | Staudruck: TAS, Fahrt im Vertikalkanal, Anstellwinkel, Boden/Flug |
| MPU-9150 | 100 Hz | I2C, FIFO | Lage, Vertikalbeschleunigung, Bahnbeschleunigung, Steuerkursänderung |
| AK8975 | 10 Hz | I2C (über MPU-9150) | Steuerkurs |
| Temperatur/Feuchte (optional) | 0,5–1 Hz | I2C / 1-Wire | Luftdichte, `$PLARB` |
| FLARM über XCSoar | 1 Hz | TCP 8881 (XCSoar „NMEA output“) | Grundgeschwindigkeit und Position (`$GPRMC`) |
| u-blox am USB | 10 Hz | CDC-ACM oder USB-UART | NAV-PVT, NAV-RELPOSNED (zwei Antennen) |
| XCSoar | bei Änderung | TCP 8880 (Rückkanal Gerät A) | `$PLARS`: MacCready, Ballast, Mücken, QNH |

### 3.3 Datensenken

| Ziel | Inhalt |
|---|---|
| XCSoar Gerät A (TCP 8880, Treiber Larus) | `$PLARV`, `$PLARA`, `$PLARW`, `$PLARB`, `$PLARD`, bei eigenem Empfänger `$GPRMC`, `$GPGGA` |
| `/run/sensord-fusion-status` | Zustand für Statusanzeige (1 Hz) |
| `/run/sensord-fusion-imucal` | Fortschritt der Kalibrierungen (2 Hz) |
| `<config>.cal`, EEPROM 0x80 | Kalibrierung (Abschnitt 9.6) |
| `<config>.gyro` | letzter guter Gyro-Nullpunkt |
| `<config>.larus` | 3D-Magnetometer-Kalibrierung des Larus-Navigators |
| `raw_log` (optional) | `sensord-raw-<zeit>.csv`: Rohdaten pro Durchlauf, Format für `fusion_replay`, Zeit monoton (Kopfzeile `# clock:` mit der Systemzeit); `….gnss.csv`: eigener Empfänger 10 Hz; `….log`: alle Meldungen wie im Journal ab dem Start (vor dem Einrichten der Sensoren geöffnet), je Zeile monotone Zeit und Systemzeit (UTC), dazu die wirksamen Zeilen von `sensord.conf`, `sensord.cal` und `sensord.gnss`; jede Änderung der Statuszeilen (Flight, GNSS source, Vario, Nav source, Attitude, Heading, Wind, Larus, Magnetometer, Heading check (nur das Ergebnis), Two antennas, Gerät A, IMU, Accelerometer, Mounting) als `Status:`; GNSS-Zeit (UTC) gegen die monotone Zeit als `Clock:` beim ersten Mal und alle 10 min, weil die Systemuhr ohne GNSS falsch gehen kann. `raw_log auto` legt sie in `sensord-logs` im Datenordner der in `/boot/config.uEnv` gewählten Anwendung (`main_app`; unbekannt: `XCSoarData`). Der Ordner wird angelegt; ein vergebener Name bekommt eine Nummer (`…-2`), weil die Systemzeit ohne Echtzeituhr nach jedem Einschalten gleich beginnen kann. Freier Speicher: unter 300 MB kein Log, unter 100 MB endet es (Prüfung je Minute). SIGTERM schließt die Dateien, speichert Larus-Kalibrierung, Magnetometer-Modell und `sensord.cal`; ohne geordnetes Herunterfahren können die letzten etwa 30 s fehlen (Schreibpuffer des Systems) |
| Systemjournal (stderr) | Ereignisse: Ausrichtung, Freigabe, Neustarts, Kalibrierungen, Verbindungen; auf dem OpenVario nur bis zum Ausschalten, deshalb mit `raw_log` zusätzlich in der `.log`-Datei |

## 4. Vorverarbeitung der Sensordaten

### 4.1 Drucksensoren

Lesen, Temperaturkompensation und die Korrektur von Zeitfehlern der MS5611
(„glitch“-Kompensation) sind unveränderter Code des klassischen sensord.
Messwerte, die sich gegenüber dem vorherigen Rohwert um mehr als 100 000
Zählerstufen ändern, werden verworfen (`reject`).

Die **Druckhöhe** folgt der internationalen Standardatmosphäre (ISA,
Troposphäre):

```
h = 44330,77 m · (1 − (p / 101325 Pa)^0,190263)
```

### 4.2 Luftdichte und wahre Fahrt

Die Dichte folgt aus der Zustandsgleichung des idealen Gases mit
R = 287,05 J/(kg·K). Die Temperatur stammt, in dieser Reihenfolge:

1. vom Außentemperatursensor (Messwert jünger als 10 s): Dichte „gemessen“;
2. aus dem Larus-Navigator, solange dieser in Gebrauch ist (Dichte aus dem
   Vergleich von GNSS-Höhe und Druck): „gemessen“;
3. aus der Standardatmosphäre, T = 288,15 K − 0,0065 K/m · h: „geschätzt“.

Wahre Fahrt: `TAS = √(2 q / ρ)`. Weicht die Außentemperatur um 15 K von der
Standardatmosphäre ab, ändert sich die Dichte um etwa 5 % und die TAS um
etwa 2,5 %; deshalb lohnt ein Außentemperatursensor. Unter 30 Pa Staudruck (etwa 25 km/h) gilt
das Flugzeug als am Boden; die Fahrt wird dann im Vertikalkanal nicht
verwendet.

### 4.3 IMU

**Messbereiche:** ±8 g, ±500 °/s, digitales Tiefpassfilter des Chips 42 Hz,
Abtastrate 100 Hz.

**Achsenzuordnung:** Die Lage der Platine im Gehäuse (Standard-Aufbau) ist
fest hinterlegt; die Drehung des Geräts im Instrumentenbrett (vier
Richtungen, Quer- oder Hochformat) wird beim Start aus der Richtung der
Schwerkraft bestimmt. Beides ergibt eine Permutation mit Vorzeichen von
Sensor- auf Körperachsen.

**Gyro-Nullpunkt beim Start:** Mittelwert über etwa 1,25 s Ruhe. Ist die
Streuung größer als 3 °/s oder weicht der Betrag der spezifischen Kraft um
mehr als 2 % von der 1-g-Referenz ab, gilt die Messung als gestört. Dann wird der zuletzt
gespeicherte gute Wert (`<config>.gyro`) verwendet. Weicht eine Messung mit
erhöhter Streuung um mehr als 2 °/s vom gespeicherten Wert ab (etwa bei
einem Neustart in einer gleichmäßigen Kurve), wird ebenfalls der
gespeicherte Wert verwendet. Im Flug führt das Lagefilter den Nullpunkt nach
(Abschnitt 5).

**Beschleunigungssensor:** Auf jeden Rohwert wird die Kalibrierung aus
sechs Lagen angewendet (Abschnitt 9.1):

```
a_kal,i = (a_roh,i − o_i) / s_i        (o: Nullpunkt, s: Empfindlichkeit, je Achse)
```

**Einbaulage:** Das Ergebnis der Bodenmessung (Roll- und Nickwinkel des
Instrumentenbretts, Abschnitt 9.2) dreht die Messwerte in das Flugzeugsystem:
`v_body = R_y(θ_m) · R_x(φ_m) · v_board`.

**Magnetometer:** AK8975 im Einzelmessbetrieb, 10 Hz, 0,3 µT pro Stufe, mit
den werkseitigen Empfindlichkeitskorrekturen aus dem Fuse-ROM des Chips und
derselben Achsenzuordnung wie der Beschleunigungssensor.

## 5. Lageschätzung (AHRS)

`fusion/vario_fusion.c`, Funktionen `ahrs_update`, `vf_predict`.

### 5.1 Verfahren

Die Lage wird als Einheitsquaternion geführt und mit der gemessenen Drehrate
integriert. Ein nichtlineares komplementäres Filter mit
Proportional-Integral-Rückführung nach Mahony et al. (2008) zieht sie zur
gemessenen Richtung der Schwerkraft:

```
e   = d_gemessen × d_geschätzt                      (Fehlervektor, Körpersystem)
ω_k = ω − b + k_p · e                               (korrigierte Drehrate)
b   ← b − k_i · e · Δt                              (Gyro-Nullpunkt, nur unter Bedingungen, s. u.)
q   ← normiere(q + ½ · q ⊗ (0, ω_k) · Δt)
```

Hier ist `d_geschätzt` die dritte Zeile der Richtungskosinusmatrix
(Abwärtsrichtung im Körpersystem). Voreinstellung: k_p = 0,15 1/s
(k_p = 1,0 1/s in den ersten 5 s nach der Ausrichtung), k_i = 0,01 1/s².

### 5.2 Schwerkraft im Flug

Im Kurvenflug enthält die spezifische Kraft neben der Schwerkraft die
Bahnbeschleunigung. Bei koordiniertem Flug (ohne Schiebewinkel) liegt der
Geschwindigkeitsvektor im Körpersystem in Richtung (cos α, 0, sin α) mit dem
Anstellwinkel α. Die Trägheitsbeschleunigung ist dann

```
a = v̇ · e_v + ω × (v · e_v)
```

mit v = TAS und v̇ aus dem Kalman-Filter (Abschnitt 6). Die Schwerkraft
ergibt sich als `g = a − f`. Für die Kreuzprodukte werden Drehraten und
spezifische Kraft zweistufig mit 3 Hz tiefpassgefiltert: Schwingungen des
Instrumentenbretts erzeugen sonst große Scheinbeschleunigungen v·ω.

Die gemessene Schwerkraft wird nur verwendet, wenn ihr Betrag weniger als
0,2 g vom Referenzwert abweicht.

### 5.3 Kreisflugerkennung und Nullpunktnachführung

Nach dem Vorbild des Larus-AHRS (Abschnitt 15): Die Drehrate um die
Senkrechte wird mit τ = 0,5 s geglättet. Ein Zähler steigt, solange ihr
Betrag über 4 °/s liegt, und fällt unter 0,5 °/s, jeweils bis zur Grenze von
10 s. Zählerstand 0 bedeutet Geradeausflug, 10 s Kreisflug, dazwischen
Übergang.

Der Gyro-Nullpunkt wird nur im Geradeausflug, 5 s nach der Ausrichtung und
bei einer Gesamtdrehrate unter 3 °/s nachgeführt. Im Kreis hätte der
Schwerkraftbezug kleine systematische Fehler, die der Integrator sonst als
Nullpunkt sammelt (im Simulator bis zu 11° Lagefehler nach dem Kreisen).

### 5.4 Ausrichtung

1. Mittelwert von **f** und **ω** über 0,5 s.
2. Ausrichtung, wenn |**f**| höchstens 4 % von der 1-g-Referenz abweicht
   und die mittlere Drehrate unter 3 °/s liegt. Im Flug (Fahrt über 15 m/s)
   gilt zusätzlich ein Fenster von 3 s und eine Fahrtänderung unter
   0,3 m/s²: Ein Abfangen oder Andrücken sähe sonst wie ein Nickwinkel aus.
3. Anfangslage aus der Schwerkraftrichtung: θ = asin(f_x/|f|),
   φ = atan2(−f_y, −f_z), ψ = 0.
4. Anderenfalls wird verworfen und neu gemittelt (gezählt als
   `align_waits`).

**1-g-Referenz:** Ein nicht kalibrierter MPU-9150 kann 1 g um bis zu 15 %
falsch anzeigen. Am Boden in Ruhe (Drehrate unter 1 °/s, |**f**| innerhalb
25 % von g) lernt das Filter deshalb mit τ = 1 s, was der Sensor als 1 g
zeigt. Der Wert wird je Einbaurichtung gespeichert. Mit kalibriertem Sensor
gilt 9,80665 m/s².

### 5.5 GNSS-gestützte Lage (eigener Empfänger)

`vf_update_gnss_velocity`, aufgerufen mit jeder NAV-PVT-Nachricht (10 Hz),
solange der Empfänger in Gebrauch und der Steuerkurs gültig ist: Die
Trägheitsbeschleunigung folgt aus der Änderung der Empfängergeschwindigkeit
über 0,5 s; abzüglich des Integrals der in NED gedrehten spezifischen Kraft
über dasselbe Intervall ergibt sich die Schwerkraft:

```
g = (Δv_GNSS − ∫ R f dt) / Δt
```

Die Empfängergeschwindigkeit wird dafür mit dem Steuerkurs des EKF (Abschnitt 8)
in das Azimutsystem der aktuellen Lage gedreht; im Kreis mit 40° Querneigung
beträgt die waagerechte Beschleunigung 8 m/s², ein Steuerkursfehler von 3° ergab
ohne diese Drehung 2,5° Rollfehler. Messzeitpunkt: 50 ms vor Eingang der
Nachricht. Die so bestimmte Richtung der Schwerkraft ersetzt 0,5 s lang das
Modell der Bahnbeschleunigung (5.2); Plausibilität wie dort (0,2 g). Das
Larus-AHRS verwendet denselben Ansatz.

## 6. Vertikalkanal und TE-Vario

`fusion/vario_fusion.c`, Funktionen `kf_predict`, `kf_update`,
`vf_update_static`, `vf_update_tek`, `vf_update_dynamic`, `compute_output`.

### 6.1 Zustände

Lineares Kalman-Filter mit sechs Zuständen:

| Index | Zustand | Einheit |
|---|---|---|
| 0 | Höhe h | m |
| 1 | Steiggeschwindigkeit v_z | m/s |
| 2 | Nullpunkt der Vertikalbeschleunigung b_z | m/s² |
| 3 | wahre Fahrt v | m/s |
| 4 | Nullpunkt der Bahnbeschleunigung b_x | m/s² |
| 5 | Anstellwinkel-Versatz Δα | rad |

### 6.2 Eingänge

Aus jeder IMU-Messung, mit der aktuellen Lage R (Körper → NED):

```
a_up   = −(R₃ · f + g)                                 (Vertikalbeschleunigung, oben positiv)
a_path = (f_x + R₃₁ g) cos α + (f_z + R₃₃ g) sin α     (Beschleunigung längs der Bahn)
a_n    = (f_z + R₃₃ g) cos α − (f_x + R₃₁ g) sin α     (senkrecht zur Bahn, multipliziert Δα)
```

Diese Größen werden mit voller Rate im Erd- bzw. Bahnsystem gebildet, wo
Brettschwingungen mittelwertfrei sind, und danach zweistufig mit 30 Hz
geglättet.

**Anstellwinkel** aus dem Auftrieb (Lastvielfaches aus f_z, geglättet mit
10 Hz):

```
α = c_α · (−f_z) / q,       c_α = m / (S · c_Lα)   (m, S aus der Flugzeugdatei, c_Lα = 5,5/rad; sonst fusion_aoa_coeff, Standard 6 kg/m²)
```

begrenzt auf ±0,3 rad. Mit Wasserballast aus XCSoar wird c_α mit der
Überladung (m + Ballast)/m multipliziert. Der konstante Anteil (Nullauftriebswinkel,
Nickwinkel des Einbaus) wird im Zustand Δα gelernt (begrenzt auf ±0,26 rad).

### 6.3 Vorhersage

```
h   ← h + v_z Δt + ½ (a_up − b_z) Δt²
v_z ← v_z + (a_up − b_z) Δt
v   ← v + (a_path − b_x + Δα · a_n) Δt                   (nur mit gültiger Fahrt)
```

Prozessrauschen (Voreinstellung): Vertikalbeschleunigung 0,3 m/s²,
Bahnbeschleunigung 0,3 m/s², b_z 0,02 m/s²/√s, b_x 0,01 m/s²/√s,
Δα 0,0005 rad/√s.

### 6.4 Messungen

| Messung | Modell | Rauschen |
|---|---|---|
| statischer Druck (40 Hz) | h | 0,15 m |
| TEK-Druck (40 Hz) | h + k · v² / (2g), k = `fusion_tek` | 1,0 m |
| Staudruck (80 Hz) | v, aus q = ½ ρ v² | σ_q / (ρ v) mit σ_q = 0,5 Pa, mindestens 0,05 m/s |

Die TEK-Messung beruht darauf, dass eine TEK-Düse den Druck p_s − k·q
liefert; als Höhe gelesen entspricht das der Energiehöhe. Sie hat geringes
Gewicht und dient vor allem der Stützung von Fahrt und Δα.

**Innovationstor:** Eine Messung, deren Innovation y die Bedingung
y² > 36 · S erfüllt (6 σ), wird verworfen; nach 40 Verwerfungen in Folge
wird sie dennoch angenommen, damit das Filter aus einem falschen Zustand
zurückfindet.

**Aktualisierung der Kovarianz:** P ← P − K H P, anschließend symmetrisiert.

### 6.5 Ausgabe

```
TE = v_z + v · (a_path − b_x + Δα · a_n) / g
```

Das ist die zeitliche Ableitung der Energiehöhe h + v²/(2g). Geglättet wird
mit zwei Tiefpassstufen erster Ordnung zu je τ/2 (τ = `fusion_output_tau`,
Standard 0,5 s): gleiche Verzögerung wie eine Stufe mit τ, stärkere
Dämpfung von Brettschwingungen.

Die Nullpunktschätzung b_x folgt langsam. Dadurch wird der Energieaustausch
des Piloten (Ziehen, Drücken) aus der IMU kompensiert, während Fahrtänderungen
durch waagerechte Böen nicht als Steigen erscheinen. Das unterscheidet das
Verfahren von einer rein pneumatischen TEK-Kompensation.

## 7. Überwachung und Freigabe

| Prüfung | Kriterium | Folge |
|---|---|---|
| Divergenz | \|TE\| oder \|v_z\| > 40 m/s, Lage oder Ausgabe nicht endlich | Neustart der Fusion |
| hängender Sensor | 20 Durchläufe (0,25 s) in Folge bitgleiche Werte von f oder ω | Neustart, bis die Werte wieder wechseln |
| keine IMU-Daten | 40 Durchläufe (0,5 s) ohne FIFO-Daten | Neustart; Neueinrichtung des Chips nach 5 s, 30 s, 2 min |
| Freigabe | Differenz zum klassischen Vario, geglättet τ = 3 s, 5 s lang unter 1 m/s | Vario Fusion, Lage und Wind werden gesendet |
| Dauerüberwachung | Differenz, geglättet τ = 30 s, über 3 m/s | Neustart; nach drei Neustarts bis zum Programmende aus (Vario Fusion sendet Classic) |

Das klassische Vario (Kalman-Filter auf den TEK-Druck, unverändert) ist
damit ein unabhängiger Vergleichskanal (analytische Redundanz). Die Schwellen
wurden im Simulator bestimmt: Größter Wert der langsamen Differenz in 37
fehlerfreien Läufen 0,94 m/s, darunter Brettschwingungen, TEK-Faktoren 0,8
und 1,2 und ein nicht kalibrierter Beschleunigungssensor.

## 8. Steuerkurs- und Windschätzung

`fusion/heading_wind.c`. Erweitertes Kalman-Filter (EKF) mit zwölf
Zuständen.

### 8.1 Zustände

| Zustand | Bedeutung |
|---|---|
| ψ | Steuerkurs (Rumpflängsachse) |
| b_ψ | Nullpunkt der Steuerkursänderungsrate |
| w_N, w_E | Wind |
| m_N, m_E, m_D | Erdmagnetfeld in NED |
| b_x, b_y, b_z | Störfeld des Cockpits im Körpersystem (*hard iron*) |
| δ_m | Steuerkursversatz des Magnetometers |
| L | Verzögerung der GNSS-Geschwindigkeit |

### 8.2 Vorhersage

Die Steuerkursänderung folgt aus den korrigierten Drehraten und der Lage des AHRS
(Kinematik der Euler-Winkel):

```
ψ̇ = (sin φ · ω_y + cos φ · ω_z) / cos θ          (cos θ nach unten auf 0,2 begrenzt)
```

Für die verzögerte GNSS-Messung wird ein Verlauf von Zeit, integriertem Steuerkurs,
Drehrate und waagerechter Luftgeschwindigkeit im Steuerkurssystem gespeichert. Die
Luftgeschwindigkeit ist der Körpervektor v·(cos α, 0, sin α), gedreht mit
Roll- und Nickwinkel.

Prozessrauschen (Voreinstellung): ψ 0,002 rad/√s, b_ψ 0,0002 rad/s/√s, Wind
0,1 m/s/√s, Erdfeld 0,005 µT/√s, Störfeld 0,02 µT/√s, L 0,001 s/√s; δ_m
0,0005 rad/√s zuzüglich eines Anteils proportional zur Drehrate über 4 °/s
(der Versatz hängt vom Steuerkurs ab).

### 8.3 GNSS-Messung

```
v_GNSS(t − L) = R_z(ψ(t − L)) · v_Luft,h(t − L) + w
```

v_GNSS (Betrag und Kurs über Grund χ) ist gemessen, ψ (Steuerkurs) und w
sind Zustände; Steuerkurs und Kurs über Grund bleiben so getrennt.
v_Luft,h ist die waagerechte Luftgeschwindigkeit im Steuerkurssystem aus
TAS, Anstellwinkel, Roll- und Nickwinkel, mit Schiebewinkel β = 0. Ein
Schiebewinkel (nicht koordinierter Flug) wirkt deshalb wie ein
Steuerkursfehler gleicher Größe und erscheint als Querwindfehler von etwa
TAS · β.

Der Steuerkurs zum Messzeitpunkt ergibt sich aus dem aktuellen Steuerkurs abzüglich der
seither integrierten Steuerkursänderung. Die Ableitung nach L ist die Drehrate zum
Messzeitpunkt mal der quer stehenden Luftgeschwindigkeit; so wird die
Verzögerung der GNSS-Quelle (FLARM, XCSoar, TCP) im Kreisflug geschätzt
(Startwert `gnss_latency` 0,3 s, Bereich 0–1,5 s). Messrauschen 1 m/s je
Komponente, Tor χ² = 25 (zwei Freiheitsgrade). Nach 20 verworfenen Messungen
in Folge beginnt das Filter neu.

**Initialisierung:** bei TAS ≥ 15 m/s und Grundgeschwindigkeit ≥ 8 m/s,
Annahme Windstille: Steuerkurs = Kurs über Grund minus Seitenwinkel der
Luftgeschwindigkeit, Unsicherheit 40°, Wind 7 m/s je Komponente.

Aus der GNSS-Geschwindigkeit allein sind Steuerkurs und Wind im
Geradeausflug nicht trennbar, erst über Steuerkursänderungen. Im
Geradeausflug liefern deshalb zwei Antennen oder das Magnetometer den
Steuerkurs; damit ist der Wind auch dort bestimmt.

### 8.4 Magnetometer

1. **Feldmodell lernen** (nur in Kurven über 4 °/s bei bekanntem Steuerkurs): Die
   Messung **m** = R^T(ψ, θ, φ) · **m**_NED + **b** korrigiert nur Erdfeld und
   Störfeld (Steuerkurs fest); die Steuerkursunsicherheit geht als zusätzliches
   Messrauschen ein. Tor χ² = 30 (drei Freiheitsgrade).
2. **Steuerkursmessung:** Das um **b** korrigierte Feld wird mit Roll- und
   Nickwinkel in die Waagerechte gedreht, der magnetische Steuerkurs ist
   ψ_m = δ − atan2(l_y, l_x) mit der Deklination δ aus dem Erdfeldzustand.
   Messung ψ_m = ψ + δ_m, Rauschen 3°, Tor χ² = 16.
3. **Zustandsautomat:** *lernen* → *an* nach einem Vollkreis (oder sofort
   mit Bodenkalibrierung), wenn die geglättete Abweichung zum GNSS-Steuerkurs
   unter 5° und die Feldstärke innerhalb 12,5 % liegt; *an* → *aus* bei mehr
   als 15° Abweichung oder 25 % Feldstärkeänderung; *aus* → *an* nach 30 s
   Übereinstimmung; nach 120 s *aus* werden Störfeld und Versatz neu
   gelernt. Im Zustand *lernen* korrigiert die Steuerkursmessung nur δ_m.

4. **Erdfeldmodell:** Ist die GNSS-Position bekannt, wird die Richtung des
   Erdfeldzustands alle 10 s gegen Deklination und Inklination des
   Erdfeldmodells (Abschnitt 9.5) gemessen, je 2° Rauschen, als zwei Winkel
   von **m**_NED. Über die Korrelation trennt das die senkrechte Komponente
   von Erdfeld und Störfeld, die im Kreisflug allein kaum beobachtbar ist.
   Die Messung wird nicht bei jeder Probe angewandt, weil der Modellfehler
   konstant ist; der Random Walk der Feldzustände (0,005 µT/√s) hält sie
   weich.
5. **3D-Kalibrierung** (`fusion/mag3d.c`): Eine zweite Instanz des
   Larus-Kalibrators `compass_calibrator_3D` (unverändert) passt je Achse
   m_kal,i = c_i0 + c_i1 m_x + c_i2 m_y + c_i3 m_z an (Versatz, Verstärkung,
   Kreuzkopplung: hard und soft iron). Proben nur im Kreisflug über 8 °/s
   mit Steuerkursunsicherheit unter 3°, je eine pro Sektor von 18° und
   Drehrichtung (2 × 20 Sektoren, Kreise in beide Richtungen); behalten wird
   je Sektor die Probe mit der kleinsten Steuerkursunsicherheit. Soll ist
   das Erdfeld aus dem Modell (Richtung) mit der gelernten Feldstärke, mit
   dem Filtersteuerkurs in Körperachsen gedreht. Berechnet wird nach dem
   Kreis; verwendet nur, wenn plausibel (Verstärkungen 0,6–1,6,
   Kreuzkopplung unter 0,3, Versatz unter 150 µT). Danach ist das
   kalibrierte Feld die Eingabe des Filters: Erdfeldzustand = Soll,
   Störfeld 0 mit 1 µT, δ_m = 0 mit 4°. Folgeberechnungen mittelt der
   Kalibrator mit dem alten Satz (Gewicht 0,75 alt). Schalter `mag_3d`.

**Start aus der Bodenkalibrierung** (Abschnitt 9.4): Störfeld mit 1,5 µT
Unsicherheit, Erdfeld aus dem Modell an der GNSS-Position mit 2 µT, δ_m = 0
mit 4°; das Magnetometer ist sofort *an*.

**Start aus einem früheren Flug:** Störfeld, Erdfeldstärke, δ_m und die
3D-Kalibrierung aus `<config>.cal` (`magflight`, `mag3d`), sonst wie bei der
Bodenkalibrierung. Gespeichert alle 5 min, solange das Magnetometer *an* ist
und das Störfeld besser als 1,5 µT (waagerecht) bzw. 3 µT (senkrecht)
bestimmt ist, und sofort nach einer neuen 3D-Kalibrierung. Eine neue
Bodenkalibrierung ersetzt es.

**Simulator** (`tools/sim/README.md`): Die 3D-Kalibrierung findet die
eingestellte Verzerrung (3 %: Verstärkungen 0,97/1,03/1,00). Bei 3 % ändert
sie Steuerkurs und Wind nicht messbar; selbst die exakte Kalibrierung
verbessert den Steuerkurs nur um etwa 2 %. Dort begrenzen Lagefehler den
Magnetometer-Steuerkurs (bei 66° Inklination dreht 1° Nickfehler ihn um bis
zu 2,2°). Bei 12 % Verzerrung schlägt die Bodenkalibrierung fehl
(Feld zu ungleichmäßig); die 3D-Kalibrierung verbessert dann den Steuerkurs
im Mittel um 10 % (Single-GNSS) bzw. 6 % (FLARM-GNSS), in Flügen mit Kreisen
in beide Richtungen bis 30 %.

### 8.5 Aktualisierung

Bis zu drei Messgrößen gleichzeitig, Inverse der Innovationskovarianz
geschlossen; Kovarianz in Joseph-Form `P = (I−KH) P (I−KH)^T + K R K^T`, die
auch bei Teilkorrekturen (nur ausgewählte Zustände) konsistent bleibt.

### 8.6 Gültigkeit

Steuerkurs gültig bei σ_ψ < 10°. Wind gültig bei σ < 1,5 m/s je Komponente,
GNSS-Messung jünger als 30 s und Betrag unter 60 m/s.

### 8.7 Fehlerfortpflanzung

Ein Steuerkursfehler Δψ erzeugt einen Querwindfehler von etwa v · Δψ: 1° bei
100 km/h entspricht 0,48 m/s. Deshalb ist der Steuerkurs die bestimmende Größe für
den Wind im Geradeausflug.

### 8.8 Prüfung gegen die GNSS-Vektoren

`fusion/heading_check.c`, unabhängig vom EKF. Geprüft wird ein Steuerkurs ψ_t
(Steuerkurs der zwei Antennen, Steuerkurs des Larus-Navigators oder der Steuerkurs des EKF vor der jeweiligen
GNSS-Messung). Ist er um e versetzt und die Fahrt um einen Faktor k, gilt
mit p = R(ψ_t) · a (Luftgeschwindigkeit a im Steuerkurssystem, wie in 8.3, mit
ψ_t gedreht) das Winddreieck

```
v_N =  c · p_N + s · p_E + w_N        c = k cos e
v_E = −s · p_N + c · p_E + w_E        s = k sin e
```

Das ist linear in (c, s, w_N, w_E). Je GNSS-Geschwindigkeit (1 Hz) werden
die Normalgleichungen mit Vergessensfaktor exp(−Δt/τ), τ = 30 s,
fortgeschrieben und gelöst; e = atan2(s, c), k = √(c² + s²). Der Steuerkurs der
zwei Antennen wird dazu mit dem Kreisel auf den Zeitpunkt der
GNSS-Geschwindigkeit fortgeschrieben (höchstens 0,5 s), der aktuelle
Larus-Steuerkurs ebenso zurück (höchstens 2 s).

| Größe | Wert |
|---|---|
| beobachtbar | mindestens 15 (gewichtete) Messungen und Länge des mittleren Steuerkurs-Einheitsvektors unter 0,5 (Kreisflug) |
| Unsicherheit σ_e | aus der Restvarianz und (AᵀA)⁻¹, Varianz ×5 wegen der zeitlich korrelierten Reste |
| zwei Antennen | schlecht bei \|e\| > 5° und > 3 σ_e für 10 s, gut bei \|e\| < 3° für 10 s; schlecht: `hw_update_heading` verwirft den Steuerkurs, Larus erhält ihn nicht |
| Steuerkurs des Larus-Navigators | wie der des EKF; schlecht: Steuerkurs und Wind von Larus werden nicht gesendet (nur bei `nav_source larus`) |
| Steuerkurs des EKF | schlecht bei \|e\| > 8° und > 3 σ_e für 10 s, gut bei \|e\| < 4° für 10 s; schlecht: Steuerkurs und Wind werden nicht gesendet |
| erste Prüfung | gut sofort, schlecht nach 10 s |

Im Geradeausflug ist e nicht vom Wind zu trennen; der letzte Zustand
bleibt. Antennenfehler über etwa 4° verwirft schon das Innovationstor des
EKF Wert für Wert (χ² 16, σ 1°); die Prüfung sorgt dafür, dass ein
dauerhaft falscher Antennen-Steuerkurs auch nach einer Pause im Tor nicht wieder
einfließt, und hält ihn von Larus fern. Fehler zwischen etwa 1° und 4°
erkennt sie nicht. Ein Schiebewinkel im Kreisflug geht als Versatz in e
ein; der Simulator kennt keinen Schiebewinkel. Ergebnisse:
`tools/sim/README.md`, „Heading check“.

## 9. Kalibrierverfahren

### 9.1 Beschleunigungssensor in sechs Lagen

`fusion/imu_cal.c`, `imu_cal_learn_acc`. Verfahren aus der Larus-Firmware
(`organizer.cpp`, `manage_acceleration_calibration`), erweitert.

Der MPU-9150 darf nach Datenblatt ab Werk 0,08 g (X, Y) bzw. 0,15 g (Z)
Nullpunktfehler haben. Das ergibt mehrere Grad Lagefehler; im Simulator war
der Windfehler damit drei- bis sechsmal so groß. Deshalb gehen Lage und Wind
nur mit Kalibrierung hinaus (`imu_require_cal`).

1. **Lage erkennen:** zwei Achsen unter 0,25 g, die dritte über 0,5 g:
   Lage ±X, ±Y oder ±Z oben.
2. **Messen:** Drehrate je Achse unter 1,5 °/s; 1 s warten, 2 s mitteln.
3. **Nach allen sechs Lagen** je Achse:

   ```
   o_i = (a_i(+) + a_i(−)) / 2          s_i = (a_i(+) − a_i(−)) / (2g)
   ```

4. **Schräglagenkorrektur** (Erweiterung gegenüber Larus, das jede Lage auf
   0,4 m/s² waagerecht verlangt): Aus den beiden waagerechten Achsen
   ergibt sich die Neigung h = √(h₁² + h₂²). Der fehlende Anteil der
   Schwerkraft auf der senkrechten Achse, g − √(g² − h²), wird addiert und
   die Rechnung wiederholt. Lagen mit h > 0,17 g (etwa 10°) werden zur
   Wiederholung zurückgewiesen.
5. **Plausibilität:** Nullpunkt unter 0,2 g, Empfindlichkeit 0,9–1,1 (Larus).

Im Simulator stimmt das Ergebnis bei bis zu 9° Schräglage je Seite auf
3 mm/s² mit den simulierten Fehlern überein.

### 9.2 Einbaulage am Boden

`imu_cal_learn_mount_ground`: Flugzeug in Fluglage, Flächen waagerecht;
10 s Ruhe (Drehrate unter 1 °/s je Achse, |**f**| innerhalb 3 % von g),
Abbruch nach 60 s ohne Ruhe. Aus der mittleren spezifischen Kraft
**m**:

```
φ_m = atan2(−m_y, −m_z)        θ_m = asin(m_x / |m|)
```

Grenze 30° je Winkel. Die Messung setzt die Kalibrierung aus 9.1 voraus.

Ohne Messung gilt das Brett als waagerecht. Bei 10° Brettneigung stünde der
Horizont dauerhaft 10° nase-hoch, und der Steuerkurs wäre im Kreis um
mehrere Grad falsch (im Simulator 4–5° statt 1,5°); Wind und Vario
beeinflusst das kaum.

### 9.3 Roll-Versatz im Flug

`imu_cal_learn_mount`: Im ruhigen Geradeausflug (Geradeausflug nach 5.3,
Drehrate unter 2 °/s, Lastvielfaches 1 ± 0,1, jeweils nach 5 s Ruhe) wird der
mittlere Rollwinkel gesammelt. Nach 120 s, danach alle weiteren 300 s,
entsteht ein Roll-Versatz auf die Bodenmessung, begrenzt auf ±2°. Er gilt
sofort, ohne Neustart der Fusion: Das Lagefilter folgt dem neuen
Bezugssystem innerhalb weniger Sekunden; das Lernen wartet 30 s und beginnt
dann neu. Im Simulator (Bodenmessung um 1° falsch) sank der mittlere
Rollfehler im selben Flug von −0,9° auf etwa −0,2°. Der Nickwinkel wird im Flug nicht gelernt: Die
Rumpflage im Geradeausflug hängt von der Fahrt ab. Das Verfahren ist eine
eingeschränkte Form von `fine_tune_sensor_orientation` der Larus-Firmware.

### 9.4 Magnetometer am Boden

`fusion/mag_ground.c`. Das Flugzeug wird einmal um die Hochachse gedreht
(380°, höchstens 400 s). Bei einer Drehung um die Senkrechte liegt das im
Körpersystem gemessene Feld, projiziert auf die waagerechte Ebene des
Körpersystems, auf einem Kreis um das waagerechte Störfeld.

1. Senkrechte **d** aus der mittleren spezifischen Kraft; waagerechte Basis
   **e₁** (Längsachse projiziert), **e₂** = **d** × **e₁**.
2. Algebraische Kegelschnitt-Ausgleichsrechnung (kleinste Quadrate) um den
   Mittelwert: A x² + B xy + C y² + D x + E y = 1. Mittelpunkt (c_x, c_y),
   Achsenverhältnis aus den Eigenwerten, mittlerer Radius R.
3. Zurückgewiesen bei Achsenverhältnis über 1,25 (Eisen in der Nähe),
   Streuung über 2 µT, R unter 5 µT.
4. Senkrechter Anteil des Störfelds mit der Inklination I aus dem
   Erdfeldmodell an der GNSS-Position: b_d = m̄_d − R · tan I; Erdfeld
   |B| = R / cos I. Ohne Position bleibt b_d offen und wird im Flug gelernt.

Das Verfahren entspricht der Deviationsbestimmung eines Kompasses durch
Drehen des Luftfahrzeugs am Boden („compass swing“), hier mit einem
Dreiachs-Magnetometer und Kreisausgleich.

### 9.5 Erdfeldmodell

Deklination und Inklination stammen aus `earth_induction_model` der
Larus-Quellen: Polynome dritter Ordnung in Breite und Länge für acht Gebiete.
Nach dem Quelltextkommentar der Larus-Quellen sind sie aus dem Modell der
NOAA abgeleitet; außerhalb der Gebiete liefert das Modell keinen Wert.

### 9.6 Speicherung

| Ort | Inhalt | geschrieben |
|---|---|---|
| `<config>.cal` (Textdatei, Datenpartition) | Beschleunigungssensor, Bodenmessung, Roll-Versatz, Magnetometer-Bodenkalibrierung, im Flug gelerntes Magnetometer-Modell und 3D-Kalibrierung (`magflight`, `mag3d`), 1-g-Referenz, Board-Kennung | nach jeder Änderung, über temporäre Datei und `rename`; das Magnetometer-Modell alle 5 min und nach jeder neuen 3D-Kalibrierung |
| EEPROM des Sensorboards, ab 0x80, 64 Byte | Beschleunigungssensor, Bodenmessung, Board-Kennung, Schreibzähler, CRC-16/CCITT | nur nach Abschluss der sechs Lagen oder einer Bodenmessung |
| `<config>.larus` | 3D-Kalibrierung des Larus-Navigators | nach jeder neuen Berechnung |
| `<config>.gnss` (Text) | Startdaten des USB-Empfängers: Almanach, UTC-Parameter, Schaltsekunden, letzte Position (Abschnitt 10) | bei Änderung, höchstens alle 10 min, über temporäre Datei und `rename` |

Beim Start werden Datei und EEPROM abgeglichen: Der höhere Schreibzähler
gewinnt; gehört die Datei zu einer anderen Board-Kennung, werden die im Flug
gelernten Werte und die Magnetometer-Bodenkalibrierung (sie enthält den
Nullpunkt des Magnetometer-Chips) nicht verwendet.

## 10. Eigener GNSS-Empfänger

`fusion/usb_gnss.c`.

**Einrichtung** (nur im RAM des Empfängers, bei jedem Anstecken): für
u-blox 6/7/8 `CFG-RATE` (100 ms), `CFG-MSG` (NAV-PVT an, NMEA aus) und
`CFG-NAV5` (Dynamikmodell *Airborne < 4 g*); für u-blox 9/10 dieselben
Einstellungen als `CFG-VALSET`, je Schnittstelle getrennt. Jeder Empfänger
lehnt die Befehle der anderen Generation mit NAK ab. Hinter einem
USB-UART-Adapter wird die Baudrate gesucht (115200, 38400, 9600) und auf
115200 umgestellt.

**Gebrauch** (Single- oder Dual-GNSS), wenn 10 s ununterbrochen:

| Bedingung | Wert |
|---|---|
| Fix | 3D (oder 3D mit Koppelnavigation), `gnssFixOK` |
| UTC | `validTime` und `fullyResolved` (Schaltsekunden bekannt) |
| Satelliten | ≥ 6 |
| Genauigkeit | sAcc ≤ 0,5 m/s, hAcc ≤ 10 m |
| Rate | ≥ 8 Hz |

Ende des Gebrauchs nach 1 s ungenügender Daten, nach 0,5 s ohne NAV-PVT oder
beim Abziehen; dann wird einmal ein ungültiger `$GPRMC`/`$GPGGA` gesendet,
damit XCSoar sofort zum FLARM wechselt.

**Startdaten** (Aiding, Datei `<config>.gnss`, Text): Almanach, UTC-Parameter
und letzte Position, keine Ephemeriden (Gültigkeit wenige Stunden, der
Nutzen rechtfertigt Datenverkehr und Schreibzugriffe nicht).

| | u-blox 6/7 | u-blox 8 und neuer |
|---|---|---|
| Lesen, 60 s nach Beginn eines guten Fixes, dann alle 10 min | `AID-HUI` (Zustand, UTC-Parameter mit Schaltsekunden, Ionosphäre), `AID-ALM` (alle Satelliten) | `NAV-TIMELS` (Schaltsekunden) |
| Senden beim Anstecken, solange kein 3D-Fix | `AID-INI` (Position LLA, GPS-Woche und -Zeit), `AID-HUI`, `AID-ALM` (höchstens 4 Rahmen je Schleife) | `MGA-INI-POS_LLH`, `MGA-INI-TIME_UTC` mit Schaltsekunden |

Uhrzeit und Position kommen vom FLARM (`$GPRMC` über XCSoar, Zeit ±2 s
angegeben), die Position sonst aus der Datei (±100 km, Anhänger), die Höhe
aus der Datei (±500 m mit FLARM-Position, sonst ±3 km). GPS-Zeit =
UTC + Schaltsekunden (aus der Datei, sonst 18 s). Kommt die FLARM-Zeit erst
nach dem Anstecken, wird `AID-INI` einmal wiederholt. Geschrieben wird 5 s
nach dem Lesen, nur bei Änderung (Position erst ab etwa 1 km); ein Almanach,
der älter als 180 Tage ist, wird nicht gesendet. Prüfung ohne Hardware:
`make test_usb_gnss`; am PC: `gnss_live`.

**Echo-Unterdrückung:** XCSoar gibt über „NMEA output“ alle empfangenen
Sätze weiter, auch die Position aus Gerät A. Während des Gebrauchs und 3 s
danach werden die Sätze von Port 8881 deshalb verworfen.

**Zwei Antennen:** NAV-RELPOSNED wird als Steuerkurs verwendet, wenn die Flags
eine gültige, genaue Relativlösung melden (wie Larus: `gnssFixOK`,
`diffSoln`, `relPosValid`, feste Trägerphasenlösung, `isMoving`,
`relPosHeadingValid`) und die Reihenfolge der Antennen bekannt ist.

**Zwei Empfänger am USB** (Moving Base [ubloxF9]): Die udev-Regel legt je
Empfänger `/dev/gnss-ublox-<tty>` an; mit `gnss_usb auto` sucht
sensord_fusion alle 2 s danach und öffnet bis zu zwei. Beide bekommen die
Grundeinrichtung und `SEC-UNIQID`. Sind beide F9 mit verschiedener Chip-ID,
wird der mit der kleineren ID Basis, unabhängig vom USB-Anschluss, also bei
jedem Anstecken gleich. Einrichtung je Schlüssel einzeln (`CFG-VALSET`, RAM):

| Basis | Rover |
|---|---|
| RTCM3 4072.0, 1074, 1084, 1094, 1124, 1230 auf USB, jede Epoche; `USBOUTPROT-RTCM3X` an | `USBINPROT-RTCM3X` an, `NAV_RELPOSNED` auf USB |

Jeder RTCM3-Rahmen der Basis wird mit CRC-24Q geprüft und unverändert an den
Rover geschrieben (nicht blockierend; gelingt das nicht, wird er gezählt
und verworfen). Wird ein Empfänger abgezogen, arbeitet der andere als
Single-GNSS. Der Rover ist der verwendete Empfänger (Position an XCSoar,
Filter); seine Startdaten-Datei schreibt nur er.

**Reihenfolge der Antennen:** RELPOSNED gibt die Richtung von der Basis- zur
Roverantenne. Bei über 8 m/s über Grund wird sie mit dem Kurs über Grund
verglichen: unter 45° Abweichung Rover vorn, über 135° hinten, dazwischen
keine Aussage (im Flug ist der Unterschied der Abtriftwinkel,
weit unter 45°, solange die Fahrt über der Windgeschwindigkeit liegt).
20 übereinstimmende Messungen (2 s) legen sie fest; das Ergebnis steht als
`dualflip` in `<config>.gnss` und gilt beim nächsten Start sofort. Ein
späterer Widerspruch über 2 s ändert es (vertauschte Antennen).
Prüfung ohne Hardware: `make test_usb_gnss` (Rollen, Weiterleitung,
Reihenfolge, Abziehen).

Verwendung in den Filtern von sensord_fusion:

| Größe | Rate | Ziel |
|---|---|---|
| Geschwindigkeit (3D) | 10 Hz | Lagefilter, Richtung der Schwerkraft (5.5) |
| Steuerkurs aus zwei Antennen | 10 Hz | EKF Steuerkurs/Wind, Messung ψ, σ = 1°, Verzögerung 50 ms (`hw_update_heading`) |
| Geschwindigkeit (waagerecht) | 1 Hz | EKF Steuerkurs/Wind (8.3); auf 1 Hz abgestimmt, mit 10 Hz wurden Steuerkurs und Wind im Simulator schlechter |

Das Replay rechnet mit `-G` ebenso (Voreinstellung `-F 36`).

## 11. Larus-Navigator (Vario Larus)

### 11.1 Anbindung

Die Quellen in `larus/` (sw_algorithms_lib, Stand ff3db42) sind unverändert.
`fusion/larus_nav.cpp` ersetzt die Umgebung der Firmware (`organizer_t`):

| Firmware | sensord_fusion |
|---|---|
| IMU mit 100 Hz | Mittelwert der FIFO-Abtastwerte eines Durchlaufs, n-mal übergeben |
| Kalibrierung, Einbaulage | aus sensord_fusion (Abschnitt 9), Daten im Körpersystem |
| 3D-Magnetometer-Kalibrierung in einer Task niedriger Priorität | im 10-Hz-Schritt |
| Flash-Dateisystem | Datei `<config>.larus` |
| Konfiguration im EEPROM | Larus-Standardwerte |

Verwendet werden aus der Bibliothek: Navigator, AHRS mit GNSS-Stützung,
GNSS/INS-Vario, Windbeobachter, Dichtebeobachter, 3D-Kompasskalibrierung und
Erdfeldmodell.

### 11.2 Start

| Lage | Start |
|---|---|
| am Boden | wie die Firmware: Lage aus Beschleunigung und Magnetometer, mit zwei Antennen Steuerkurs aus D-GNSS |
| im Flug, Fusion freigegeben | Roll- und Nickwinkel der Fusion, Steuerkurs aus zwei Antennen oder aus dem EKF |
| im Flug, sonst | warten auf ruhigen Geradeausflug, dann wie am Boden |

Ein Start nach Art der Firmware im Kreis oder in Turbulenz übernähme eine
falsche Lage.

### 11.3 Freigabe und Überwachung

`fusion/larus_guard.c`, im Gerät und im Replay gleich:

| Prüfung | Kriterium | Folge |
|---|---|---|
| Freigabe | 5 s lang: Vario-Differenz zum klassischen Vario (τ = 3 s) unter 1 m/s, Roll- und Nickdifferenz zur Fusion (τ = 3 s) unter 5°; mit einer Antenne zusätzlich Magnetometer-Kalibrierung vorhanden | Larus freigegeben: Lage, Steuerkurs und Wind, wenn gewählt (`nav_source larus`); Steuerkurs und Wind nur, solange der Steuerkurs zu den GNSS-Vektoren passt (8.8) |
| eine Antenne, Vario | Steuerkursdifferenz zum EKF (τ = 3 s) 5 s lang unter 3° | Vario Larus in Gebrauch; über 6° sofort zurückgehalten |
| Lagesprung | Roll- oder Nickdifferenz (τ = 3 s) über 8° | sofort zurückgehalten, erneute Freigabe nach 5 s Übereinstimmung |
| Dauer | Vario-Differenz (τ = 30 s) über 3 m/s oder Lagedifferenz über 10° | Neustart; nach drei Neustarts aus, bis der Empfänger erneut in Gebrauch kommt |

Der Steuerkursvergleich mit einer Antenne hat folgenden Grund: Das GNSS/INS-Vario
rechnet mit dem eigenen Wind des Navigators; ein Steuerkursfehler verfälscht Wind
und Vario gemeinsam. Für Lage, Steuerkurs und Wind gilt er nicht: Sonst
ließen sich die Steuerkurse beider Verfahren im Flug nicht vergleichen. Der
Larus-Steuerkurs wird dort wie der eigene gegen die GNSS-Vektoren geprüft.

### 11.4 Magnetometer-Startwert

Ohne gespeicherte 3D-Kalibrierung startet der Navigator mit der
3D-Kalibrierung des EKF (Abschnitt 8.4, umgerechnet auf die Larus-Einheiten),
sonst mit der Bodenkalibrierung (Abschnitt 9.4) oder, sobald dieses *an*
ist, mit dem Magnetometer-Modell des EKF. Grund: Im Simulator war die erste
3D-Kalibrierung nach einem einzigen gleichmäßigen Kreis fast singulär
(Steuerkursfehler 120°).

## 12. Vario-Auswahl und Ausgabe an XCSoar

### 12.1 Vario

Der Pilot wählt (`vario_fusion classic|fusion|larus`, Schnellmenü
„Vario source“, wirksam über SIGHUP ohne Neustart):

```
Classic gewählt                                       → Classic
Fusion gewählt, Fusion ausgerichtet und freigegeben   → Fusion
Larus gewählt, Larus in Gebrauch (11.3)               → Larus
sonst                                                 → Classic
```

Ein gewähltes, nicht bereites Vario fällt immer auf Classic zurück, nie
auf das andere; im Flugversuch zeigt XCSoar so entweder das gewählte oder
das klassische Vario, und die Statuszeile nennt den Grund. Alle drei
rechnen immer; `raw_log` mit `….gnss.csv` erlaubt, sie mit `fusion_replay
-G` nachträglich nebeneinander auszuwerten.

Simulator (Single-GNSS, air1s, `tools/sim/README.md`): Fusion war nach dem
Windenstart (0,21–0,24 gegen 0,30–0,32 m/s), im gemischten Flug
(0,34–0,36 gegen 0,67) und im Streckenflug (0,32–0,34 gegen 0,35–0,36)
genauer, Larus bei starken waagerechten Böen (0,31–0,38 gegen 0,68–0,82).
Keines ist überall genauer.

### 12.2 Lage, Steuerkurs und Wind

Unabhängig von der Vario-Wahl, nur mit kalibriertem Beschleunigungssensor
(`imu_require_cal`). Der Pilot wählt die Quelle (`nav_source fusion|larus`,
Schnellmenü „Nav source“, wirksam über SIGHUP); Standard ist Fusion, das im
Simulator genauere Verfahren. Es gibt keinen stillen Wechsel:

```
Larus gewählt, Larus freigegeben (11.3)  → Lage, Steuerkurs, Wind von Larus
                                           Larus-Steuerkurs weicht von den GNSS-Vektoren ab (8.8)
                                             → kein Steuerkurs, kein Wind
sonst: Fusion ausgerichtet und freigegeben → Lage aus 5, Steuerkurs und Wind aus 8
                                           (mit eigenem Empfänger gestützt, 5.5, 10)
                                           Steuerkurs weicht von den GNSS-Vektoren ab (8.8)
                                             → kein Steuerkurs, kein Wind
sonst                                    → nichts
```

Im Standardaufbau (Single-GNSS, alle Bodenkalibrierungen, neun Flüge) waren
die Filter von sensord_fusion im Nicken in jedem Lauf genauer als Larus,
in Steuerkurs und Wind außer bei starker Turbulenz (Steuerkurs 2,9° gegen
2,7°, Wind 0,90–1,47 gegen 0,86–1,38 m/s), im Rollen außer bei starker
Turbulenz (0,19–0,41° gegen 0,13–0,14°). Mit Dual-GNSS waren sie in
Steuerkurs und Wind in jedem Lauf genauer.

### 12.3 Sätze

| Satz | Felder | Rate |
|---|---|---|
| `$PLARV` | TE-Vario (m/s), Mittel über etwa 30 s, Druckhöhe (m), TAS (km/h), Lastvielfaches | 20 Hz |
| `$PLARA` | Rollwinkel, Nickwinkel, Steuerkurs (°); Steuerkurs leer, wenn ungültig | 10 Hz |
| `$PLARW` | Windrichtung (woher, °), Windgeschwindigkeit (km/h), `A` (Mittelwind), `A` (gültig) | 1 Hz |
| `$PLARB` | Bordspannung (V), Außentemperatur (°C), Feuchte (%) | 1 Hz |
| `$PLARD` | Luftdichte (g/m³), `M` gemessen oder `E` geschätzt | 1 Hz |
| `$GPRMC`, `$GPGGA` | Position des eigenen Empfängers | 10 Hz |

Gelesen wird `$PLARS,H,<Schlüssel>,<Wert>` (MC, BAL, BUGS, QNH). BAL
senden XCSoar 7.46 und OpenSoar ab 7.46 als Anteil des Wasserballasts 0–1
mit drei Nachkommastellen, umgerechnet mit Masse und Wasser aus der
Flugzeugdatei (`fusion/plane.c`: `PlanePath` des zuletzt geänderten
Profils – XCSoar 7.46 in `profiles/`, sonst im Datenordner; Datenordner
der in `/boot/config.uEnv` gewählten Anwendung (`main_app`), ohne diese
Angabe beide –, `PlaneEmptyMass` + `CrewWeightTemplate` (Standard 90 kg) wie
XCSoar, `MaxBallast`, `WingArea`; Vorrang haben `fusion_mass`,
`fusion_ballast_max`, `fusion_aoa_coeff` aus `sensord.conf`). XCSoar 7.46
hat `PutCrewMass` und `PutPolar` für Geräte; der Larus-Treiber setzt sie
nicht um. Das Pilotengewicht aus dem Flug-Setup (`ActionInterface::
SetCrewMass`) wird weder gesendet noch im Profil gespeichert; im Profil
steht nur `CrewWeightTemplate` (Logger-Einstellungen). Mücken
(`$PLARS,H,BUGS`, Verschmutzung in %) wirken in XCSoar als Faktor 1/b auf
alle drei Polarkoeffizienten; in sensord_fusion noch ohne Wirkung, weil
die Filter die Polare nicht verwenden. Der Bahnwinkel änderte sich mit
ihnen nur um Zehntelgrad (z. B. Gleitzahl 40 → 34: 1,43° → 1,68°). OpenSoar 7.44 (7.44.24.2 im
scarthgap-Image) sendet die Überladung 1,00–1,60 mit
zwei Nachkommastellen; sie wird erkannt und direkt verwendet (Werte
über 1, den Wert 1 unterscheidet die Zahl der Nachkommastellen). `CIR`
(Vario/Sollfahrt) wird ignoriert. Die Polare sendet keiner der beiden
Treiber.

### 12.4 Bedienung aus XCSoar und OpenSoar

Die Einträge im Schnellmenü (`Fusion.xci`, Plätze 47–49; unter OpenSoar
`FusionOpenSoar.xci`, Plätze 47–54) starten Lua-Skripte aus
`/usr/share/sensord-fusion`; XCSoar selbst bleibt unverändert. Ein Skript
ruft per Run-Event `sensord-fusion-xcsoar` auf und zeigt dessen Ausgabe mit
`alert()`. Das Lua von XCSoar hat kein `io`/`os`; die Ausgabe wird deshalb
über den HTTP-Client (`file://`) gelesen. sensord_fusion schreibt den Status
jede Sekunde nach `/run/sensord-fusion-status`. Die System Tools sind
Shell-Skripte in `/usr/libexec/xcsoar/system-tools`.

Die Plätze 47 und folgende sind in XCSoar 7.46 und OpenSoar 7.44 frei
(XCSoar belegt 1–46, OpenSoar bis 41 bzw. 34 und ab 58). OpenSoar hat keine
System Tools; Wahl des Dienstes und Kalibrierung liegen dort deshalb auch im
Schnellmenü. `sensord-fusion-xcsoar` nimmt sie nur an, wenn der Status
„Flight: on ground“ meldet (siehe unten); vom klassischen sensord
zu sensord_fusion wird ohne Prüfung gewechselt (sensord_fusion startet auch
im Flug). Das Startskript `/opt/bin/sensord` kopiert `FusionOpenSoar.xci`
bei jedem Start nach `data/OpenSoarData`, sobald es das Verzeichnis gibt.

**Boden oder Flug** (`fusion/flight.c`): Im Flug, sobald der Staudruck
mindestens 50 Pa beträgt (etwa 30 km/h) oder die GNSS-Geschwindigkeit über
Grund mindestens 5 m/s (18 km/h); die GNSS-Geschwindigkeit zählt bis 5 s nach
dem letzten gültigen Wert (FLARM-RMC 1 Hz oder eigener Empfänger, einmal je
Sekunde). Am Boden erst, wenn beide 10 s lang darunter liegen. Die
Geschwindigkeit über Grund ist das sichere Merkmal für den Flug: Sie hängt
nicht am Staurohr. Nur der Staudruck hätte bei blockiertem oder undichtem
Staurohr im Flug „on ground“ gemeldet und damit Kalibrierung, Dienstwahl,
Neuladen der Flugzeugdatei und den Bodenstart von Larus freigegeben. Die
Fahrt bleibt das zweite Merkmal für Flug ohne GNSS und für Hangflug mit
Gegenwind, in dem die Geschwindigkeit über Grund klein werden kann. Liegt
die Geschwindigkeit über Grund über 15 m/s und der Staudruck unter der
Grenze, meldet der Status „flying (GNSS speed only: pitot?)“; das kommt auch
in die `.log`. Am Boden gilt der Zustand für die 6-Seiten-Kalibrierung, die
Einbaulage, die Magnetometer-Bodenkalibrierung, das Nachlernen der
1-g-Referenz, die Flugzeugdatei und den Start von Larus. `fusion_replay`
rechnet ihn genauso (FLARM-Spalten der Rohdaten, `-G`-Empfänger).

**variod:** Mit sensord_fusion ist variod abgeschaltet; das Audio-Vario
erzeugt XCSoar bzw. OpenSoar selbst aus `$PLARV`. Schaltet das
OpenVario-Menü variod beim Wechsel zu OpenSoar wieder ein, wartet es
ungenutzt auf Port 4353 (sensord_fusion verbindet sich nicht dorthin).

## 13. Rückfallverhalten

| Ereignis | Wirkung |
|---|---|
| Fusion nicht ausgerichtet oder nicht freigegeben | Vario Fusion sendet Classic; Lage, Steuerkurs und Wind nur, wenn Larus gewählt und freigegeben ist, sonst keine |
| Larus gewählt, nicht freigegeben | Lage, Steuerkurs und Wind von sensord_fusion (Status nennt den Grund) |
| IMU hängt oder liefert nichts | Vario Fusion sendet Classic nach 0,25 s bzw. 0,5 s |
| Dauerhafte Abweichung zum klassischen Vario | Neustart, nach drei Neustarts bis zum Programmende aus (Vario Fusion sendet Classic) |
| Empfänger schlecht, stumm oder abgezogen | ungültige Position an XCSoar; Fusion weiter, Larus hält an (Vario Larus sendet Classic); FLARM-GNSS |
| Larus weicht ab | zurückgehalten oder Neustart (11.3); gewählte Larus-Werte werden durch die von sensord_fusion ersetzt |
| Larus-Steuerkurs weicht von den GNSS-Vektoren ab | bei `nav_source larus` Steuerkurs und Wind nicht gesendet (8.8) |
| Steuerkurs zweier Antennen weicht von den GNSS-Vektoren ab | nicht mehr verwendet (EKF und Larus), bis er wieder übereinstimmt (8.8) |
| Steuerkurs von sensord_fusion weicht von den GNSS-Vektoren ab | Steuerkurs und Wind nicht gesendet, bis er wieder übereinstimmt (8.8) |
| GNSS fällt ganz aus | Steuerkurs aus Gyro und Magnetometer; Wind nach 30 s nicht mehr gesendet |
| Magnetometer gestört | aus, Steuerkurs aus GNSS und Gyro; Wiedereinschalten nach 30 s Übereinstimmung |
| XCSoar nicht verbunden | Messung läuft weiter; Verbindungsversuch alle 2 s |

## 14. Werkzeuge und Ergebnisse im Simulator

### 14.1 Werkzeuge

| Werkzeug | Inhalt |
|---|---|
| `tools/sim/simulate.py` | Punktmassenmodell eines Segelflugzeugs (350 kg, 10,5 m², Polare c_D = c_D0 + k c_L², c_Lα = 5,5/rad) in einer Luftmasse mit Wind, Aufwinden und Turbulenz; Sensormodelle mit Rauschen, Nullpunktfehlern, Tiefpass, TEK-Faktor und Schlauchverzögerung; schreibt das `raw_log`-Format und eine Datei mit den wahren Werten |
| Szenarien | `winch` (Windenstart vom Boden: 20 s Stand, Anrollen, Steigflug 42°, Ausklinken), `swing` (am Boden zweimal im Kreis geschoben, dann Windenstart), `groundcal` (Fluglage für die Einbaulage, dann Drehung auf dem Hauptrad), `mixed`, `xc`, `turbulence` u. a. (Start in 1500 m) |
| Optionen | `--gnss10 [--dgnss]` eigener Empfänger 10 Hz (`<prefix>.gnss.csv`), `--device N --acc-bias 1.0` Gerät mit großem Sensorfehler, `--soft-iron F` Verzerrung des Magnetometers |
| Aufwindmodell | Gaußförmiger Aufwind mit Abwindring: w = w_max · e^(−r²/R²) · (1 − 0,6 r²/R²) |
| Turbulenz | farbiges Rauschen: zwei hintereinander geschaltete Tiefpässe erster Ordnung (Gauß-Markov) auf weißem Rauschen |
| `tools/sim/sixpos.py` | Werkstatt-Log der sechs Lagen |
| `fusion_replay` | dieselben Filter wie auf dem Gerät auf einem Log, auch auf echten `raw_log`-Dateien. `-c`/`-C` Kalibrierung laden/speichern, `-L` ohne Lernen, `-m [-P lat,lon]` Magnetometer-Bodenkalibrierung, `-3 0` ohne 3D-Kalibrierung, `-G <prefix>.gnss.csv [-M datei] [-S] [-g t] [-u t]` zusätzlich der Larus-Navigator mit Start, Freigabe und Überwachung wie im Gerät |
| `tools/sim/evaluate.py`, `evaluate_wind.py`, `evaluate_larus.py` | Fehlermaße gegen die Simulator-Wahrheit: Vario; Steuerkurs, Wind und Magnetometer; Larus gegen die Filter von sensord_fusion |
| `test_usb_gnss` | UBX-Protokoll, Gebrauchsentscheidung und Startdaten über ein Pseudo-Terminal |
| `gnss_live` | eigener Empfänger am PC: Zeit bis zum ersten Fix, zur sicheren UTC und zum Gebrauch, mit und ohne Startdaten |

Beispiel, ein Gerät mit großem Sensorfehler von der Werkstatt bis zum
Streckenflug:

```
make fusion_replay
python3 tools/sim/sixpos.py /tmp/ws --device 7 --acc-bias 1.0
./fusion_replay -C /tmp/cal /tmp/ws.csv > /dev/null
python3 tools/sim/simulate.py swing /tmp/sw --seed 1 --device 7 --acc-bias 1.0
./fusion_replay -m -P 50,8.5 -c /tmp/cal -C /tmp/cal /tmp/sw.csv > /tmp/sw.r.csv
python3 tools/sim/simulate.py xc /tmp/xc --seed 1 --device 7 --acc-bias 1.0
./fusion_replay -c /tmp/cal -P 50,8.5 /tmp/xc.csv > /tmp/xc.r.csv
python3 tools/sim/evaluate_wind.py /tmp/xc.truth.csv /tmp/xc.r.csv --plot /tmp/xc.png
```

Fehlermaß des Varios `air1s`: Effektivwert der Abweichung von „Steigen der
Luftmasse minus Eigensinken“, über 1 s geglättet. Der Simulator und die
sw_tools der Larus-Firmware werden nicht benötigt: Der Navigator läuft
unverändert im Replay. Versuchsprotokolle: `tools/sim/README.md`.

### 14.2 Ergebnisse im Überblick

Alle Werte aus dem Simulator, nicht im Flug geprüft.

**Vario Fusion gegen Classic:** Verzögerung im Aufwind etwa 0,5 s statt
1,5 s, Fehler in Turbulenz etwa ein Drittel kleiner.

**Steuerkurs und Wind** (dieselben neun Flüge: Standardausstattung, Gerät
mit großem Sensorfehler, Streckenflug, gemischter Flug, starke Turbulenz,
Windenstart):

| Quellen | Steuerkurs | Wind |
|---|---|---|
| Dual-GNSS + IMU | 0,05–0,1° | 0,25–0,6 m/s |
| Single-GNSS + IMU + kalibriertes Magnetometer | 0,6–2,9° | 0,3–1,5 m/s |
| FLARM-GNSS + IMU + kalibriertes Magnetometer | 0,5–5,1° | 0,3–2,4 m/s |

Das Steuerkursfilter erhält in allen drei Fällen die GNSS-Geschwindigkeit
einmal pro Sekunde; der eigene Empfänger stützt mit 10 Hz die Lage. Der
Gewinn von Single- gegenüber FLARM-GNSS liegt deshalb vor allem in
Turbulenz (Steuerkurs 1,0–2,9° gegen 2,6–5,1°, Wind 0,9–1,5 gegen
1,6–2,4 m/s); in ruhiger Luft sind beide etwa gleich.

**Magnetometer-Bodenkalibrierung:** Steuerkurs in den ersten zwei Minuten
3–4° statt 7–20°, nach etwa einer Minute 2°. 3D-Kalibrierung und
Erdfeldmodell: Abschnitt 8.4.

**sensord_fusion gegen Larus-Navigator** (Single- / Dual-GNSS):

| Größe | sensord_fusion | Larus |
|---|---|---|
| Rollwinkel | 0,2–0,4° / 0,1–0,2° | 0,1–1,2° |
| Steuerkurs | 0,6–2,9° / 0,05–0,1° | 1,8–3,5° / 0,1–1,8° |
| Wind | 0,3–1,5 / 0,25–0,6 m/s | 0,6–2,1 / 0,5–0,7 m/s |
| Vario air1s (Single-GNSS) | Windenstart 0,21–0,24, gemischt 0,34–0,36, Strecke 0,32–0,34, starke Böen 0,68–0,82 m/s | 0,30–0,32; 0,67; 0,35–0,36; 0,31–0,38 m/s |

Mit einer Antenne lag der Larus-Steuerkurs im ersten Flug 4–5° daneben, und
sein Vario war schlechter (Grund für die Steuerkursbedingung in 11.3).

**Steuerkursprüfung** (je neun Flüge Single- und Dual-GNSS): ohne Fehler
höchstens 1,6° Abweichung, kein Fehlalarm. Zwei Antennen mit 10° Fehler:
erkannt beim nächsten Kreisen (Windenstart 39 s nach Fehlerbeginn,
Streckenflug beim nächsten Bart nach 380 s). Der gesendete Steuerkurs blieb
auf 0,5° genau, weil das Filter die Werte schon einzeln verworfen hat;
Larus übernahm den falschen Steuerkurs (4–9°); er ist deshalb nicht
Standard. Die Prüfung des Larus-Steuerkurses gegen die GNSS-Vektoren
(Single-GNSS, je ein Flug): Streckenflug Abweichung −2,6…0,6°, Windenstart
−3,9…−2,8°, kein Fehlalarm; im gemischten Flug lag Larus nach dem Start
10–15° daneben und wurde als abweichend erkannt.

## 15. Herkunft der Verfahren und Literatur

### 15.1 Einteilung

- **Übernommen:** Quelltext oder Verfahren anderer Projekte, mit
  Urheberangabe im Dateikopf.
- **Standardverfahren:** in der Fachliteratur beschriebene Verfahren; die
  Umsetzung in sensord_fusion ist eigenständig, die Verfahren selbst sind
  nicht neu. Die Literatur nennt jeweils eine Darstellung, nicht
  zwingend die Erstveröffentlichung.
- **Auslegung für sensord_fusion:** Kombination, Zustandswahl, Parameter,
  Schwellen und Prüfungen, im Simulator bestimmt.

### 15.2 Zuordnung

| Verfahren | Ort | Einteilung | Herkunft / Literatur |
|---|---|---|---|
| Larus-Navigator (AHRS, GNSS/INS-Vario, Wind, Dichte, 3D-Kompasskalibrierung, Erdfeldmodell) | `larus/` | übernommen, unverändert | [Larus], Dr. Klaus Schaefer und Mitwirkende, GPL-3.0-or-later |
| Matrixfunktionen | `larus/ARM_math/` | übernommen, unverändert | ARM CMSIS-DSP, ARM Limited, Apache-2.0 |
| Kalibrierung in sechs Lagen | `fusion/imu_cal.c` | übernommen (nach C übertragen), erweitert um Schräglagenkorrektur | [Larus] `organizer.cpp`; Mehrlagenverfahren allgemein: [Titterton] |
| Einbaulage, Roll-Versatz im Flug | `fusion/imu_cal.c` | eingeschränkte Übernahme | [Larus] `fine_tune_sensor_orientation` |
| Kreisflugerkennung, Nullpunkt nur im Geradeausflug | `fusion/vario_fusion.c` | übernommen | [Larus] `AHRS.cpp`, `NAV_tuning_parameters.h` |
| Anbindung des Navigators | `fusion/larus_nav.cpp` | nach dem Vorbild von `organizer_t` | [Larus] |
| Larus-NMEA-Protokoll | `fusion/nmea.c` | Format übernommen | [LarusNMEA], [XCSoar] |
| Komplementäres Lagefilter mit PI-Rückführung auf der Drehgruppe | `fusion/vario_fusion.c` | Standardverfahren | [Mahony] |
| Quaternion-Kinematik, Richtungskosinusmatrix, Euler-Winkel | `vario_fusion.c`, `heading_wind.c` | Standardverfahren | [Solà], [Titterton] |
| Zentripetalkorrektur der Schwerkraftrichtung (a = v̇ e_v + ω × v e_v) | `fusion/vario_fusion.c` | Standardverfahren der Flugmechanik | [Groves], [Anderson] |
| GNSS-gestützte Schwerkraftrichtung (eigener Empfänger) | `vario_fusion.c` | Standardverfahren | [Groves]; im Larus-AHRS ebenso verwendet |
| Kalman-Filter | `vario_fusion.c` | Standardverfahren | [Kalman], [Gelb] |
| Erweitertes Kalman-Filter, Joseph-Form | `heading_wind.c` | Standardverfahren | [Gelb], [Bucy] |
| Innovationstor (χ², NIS) | `vario_fusion.c`, `heading_wind.c` | Standardverfahren | [BarShalom] |
| Verzögerte Messungen über Zustandsverlauf, Verzögerung als Zustand | `heading_wind.c` | Standardverfahren | [BarShalom2002], [Groves] |
| Windschätzung aus GNSS-Geschwindigkeit, Fahrt und Steuerkurs (Winddreieck) | `heading_wind.c` | Standardverfahren | [Langelaan], [Groves] |
| Steuerkursversatz und Fahrtfaktor aus dem Winddreieck im Kreisflug (Ausgleichsrechnung) | `fusion/heading_check.c` | Standardverfahren, angepasst: Steuerkursversatz als Prüfgröße | [Lenschow], [Cho]; Ausgleich mit Vergessensfaktor: [Ljung] |
| Magnetometer-Steuerkurs mit Neigungsausgleich, Störfeld (hard iron) | `heading_wind.c` | Standardverfahren | [Caruso] |
| 3D-Kalibrierung des Magnetometers (hard und soft iron) für das Steuerkursfilter | `fusion/mag3d.c` | übernommen (zweite Instanz von `compass_calibrator_3D`, unverändert), angepasst: Soll aus dem Steuerkurs des EKF, Plausibilitätsprüfung, Wechsel des Eingangs im EKF | [Larus]; Ellipsoidausgleich allgemein: [Gebre-Egziabher] |
| Richtung des Erdfelds aus dem Erdfeldmodell als Messung im EKF | `heading_wind.c` | Standardverfahren | [Caruso], Erdfeldmodell [Larus] nach [WMM] |
| Kreis-/Ellipsenausgleich, Deviationsbestimmung durch Drehen am Boden | `fusion/mag_ground.c` | Standardverfahren | [Gander], [FAA4313] |
| Energiehöhe h + v²/(2g), TE-Vario, TEK-Druck p_s − k q | `vario_fusion.c` | Grundlagen der Flugmechanik | [Anderson] |
| Anstellwinkel aus Auftrieb, α = m n g / (q S c_Lα) | `vario_fusion.c` | Grundlagen der Aerodynamik | [Anderson] |
| Standardatmosphäre, Druckhöhe, Luftdichte | `main.c`, `vario_fusion.c` | Norm | [ISA] |
| Plausibilitätsvergleich mit einem unabhängigen Kanal (klassisches Vario) | `vf_supervise`, `larus_guard.c` | Standardverfahren | [Isermann] |
| UBX-Protokoll, NAV-PVT, Schaltsekunden (`fullyResolved`) | `fusion/usb_gnss.c` | Herstellerprotokoll | [ublox7], [ubloxF9] |
| Startdaten (Aiding): `AID-INI`/`-HUI`/`-ALM`, `MGA-INI`, `NAV-TIMELS` | `fusion/usb_gnss.c` | Herstellerprotokoll | [ublox7], [ubloxM8] |
| NMEA-Sätze `$GPRMC`, `$GPGGA` | `usb_gnss.c`, `nmea.c` | Norm | [NMEA] |
| Ausgaberate FLARM | Anleitung | Herstellerangabe | [FLARM] |
| Registerbelegung MPU-9150, AK8975 | `fusion/mpu9150.c` | Herstellerangabe | [MPU9150] |
| Aufwindmodell mit Abwindring (Simulator) | `tools/sim/simulate.py` | Modellansatz aus der Literatur | vgl. [Allen] |
| Turbulenz als gefiltertes Rauschen (Simulator) | `tools/sim/simulate.py` | Standardverfahren | [Gelb] (Gauß-Markov-Prozesse) |
| Widerstandspolare c_D0 + k c_L² (Simulator) | `tools/sim/simulate.py` | Grundlagen der Aerodynamik | [Anderson] |
| Druckmessung, Timing-Kompensation MS5611, klassisches Vario | Hauptordner | klassischer sensord | OpenVario-Projekt, unverändert |

### 15.3 Literatur und Quellen

- **[Allen]** M. J. Allen: *Updraft Model for Development of Autonomous
  Soaring Uninhabited Air Vehicles.* AIAA Paper 2006-1510, 44th AIAA
  Aerospace Sciences Meeting, 2006.
- **[Anderson]** J. D. Anderson: *Introduction to Flight.* McGraw-Hill
  (mehrere Auflagen).
- **[BarShalom]** Y. Bar-Shalom, X. R. Li, T. Kirubarajan: *Estimation with
  Applications to Tracking and Navigation.* Wiley, 2001.
- **[BarShalom2002]** Y. Bar-Shalom: *Update with Out-of-Sequence
  Measurements in Tracking: Exact Solution.* IEEE Transactions on Aerospace
  and Electronic Systems 38 (3), 2002.
- **[Bucy]** R. S. Bucy, P. D. Joseph: *Filtering for Stochastic Processes
  with Applications to Guidance.* Interscience, 1968.
- **[Caruso]** M. J. Caruso: *Applications of Magnetic Sensors for Low Cost
  Compass Systems.* IEEE Position Location and Navigation Symposium
  (PLANS), 2000.
- **[FAA4313]** Federal Aviation Administration: *Advisory Circular
  AC 43.13-1B, Acceptable Methods, Techniques, and Practices – Aircraft
  Inspection and Repair* (Abschnitt zur Kompasskompensation).
- **[FLARM]** FLARM Technology: *FLARM Data Port Specification*, FTD-012.
- **[Gander]** W. Gander, G. H. Golub, R. Strebel: *Least-Squares Fitting
  of Circles and Ellipses.* BIT Numerical Mathematics 34, 1994.
- **[Gebre-Egziabher]** D. Gebre-Egziabher, G. H. Elkaim, J. D. Powell,
  B. W. Parkinson: *Calibration of Strapdown Magnetometers in Magnetic Field
  Domain.* Journal of Aerospace Engineering 19 (2), 2006.
- **[Gelb]** A. Gelb (Hrsg.): *Applied Optimal Estimation.* MIT Press, 1974.
- **[Groves]** P. D. Groves: *Principles of GNSS, Inertial, and Multisensor
  Integrated Navigation Systems.* 2. Aufl., Artech House, 2013.
- **[ISA]** ICAO: *Manual of the ICAO Standard Atmosphere*, Doc 7488;
  ISO 2533:1975 *Standard Atmosphere.*
- **[Isermann]** R. Isermann: *Fault-Diagnosis Systems.* Springer, 2006.
- **[Cho]** A. Cho, J. Kim, S. Lee, C. Kee: *Wind Estimation and Airspeed
  Calibration using a UAV with a Single-Antenna GPS Receiver and Pitot
  Tube.* IEEE Transactions on Aerospace and Electronic Systems 47 (1),
  2011.
- **[Kalman]** R. E. Kalman: *A New Approach to Linear Filtering and
  Prediction Problems.* Transactions of the ASME, Journal of Basic
  Engineering 82, 1960.
- **[Langelaan]** J. W. Langelaan, N. Alley, J. Neidhoefer: *Wind Field
  Estimation for Small Unmanned Aerial Vehicles.* Journal of Guidance,
  Control, and Dynamics 34 (4), 2011.
- **[Larus]** larus-breeze: *sw_algorithms_lib*,
  https://github.com/larus-breeze/sw_algorithms_lib, Stand ff3db42,
  Copyright 2021–2026 Dr. Klaus Schaefer und Mitwirkende, GPL-3.0-or-later.
- **[LarusNMEA]** larus-breeze: *Larus NMEA Protocol*,
  https://github.com/larus-breeze/doc_larus (CC-BY-SA-4.0).
- **[Lenschow]** D. H. Lenschow: *Aircraft Measurements in the Boundary
  Layer.* In: D. H. Lenschow (Hrsg.), *Probing the Atmospheric Boundary
  Layer.* American Meteorological Society, 1986.
- **[Ljung]** L. Ljung, T. Söderström: *Theory and Practice of Recursive
  Identification.* MIT Press, 1983.
- **[Mahony]** R. Mahony, T. Hamel, J.-M. Pflimlin: *Nonlinear
  Complementary Filters on the Special Orthogonal Group.* IEEE Transactions
  on Automatic Control 53 (5), 2008.
- **[MPU9150]** InvenSense: *MPU-9150 Product Specification* und *Register
  Map and Descriptions*.
- **[NMEA]** National Marine Electronics Association: *NMEA 0183 Standard.*
- **[Solà]** J. Solà: *Quaternion Kinematics for the Error-State Kalman
  Filter.* arXiv:1711.02508, 2017.
- **[Titterton]** D. H. Titterton, J. L. Weston: *Strapdown Inertial
  Navigation Technology.* 2. Aufl., IET, 2004.
- **[ublox7]** u-blox: *u-blox 7 Receiver Description Including Protocol
  Specification.*
- **[ubloxM8]** u-blox: *u-blox 8 / u-blox M8 Receiver Description Including
  Protocol Specification.*
- **[ubloxF9]** u-blox: *ZED-F9P Interface Description.*
- **[WMM]** NOAA NCEI, British Geological Survey: *The US/UK World
  Magnetic Model* (technischer Bericht zur jeweiligen Ausgabe); Grundlage
  des Erdfeldmodells in den Larus-Quellen.
- **[XCSoar]** XCSoar: Gerätetreiber „Larus“,
  `src/Device/Driver/Larus.cpp`, GPL-2.0-or-later (nur als Beschreibung des
  Protokolls verwendet, kein Code übernommen).

### 15.4 Lizenzen

| Teil | Lizenz | Nachweis |
|---|---|---|
| sensord, sensord_fusion | GPL-3.0-or-later | Dateiköpfe, `AUTHORS` |
| `larus/` | GPL-3.0-or-later | `larus/LICENSE`, Dateiköpfe |
| `larus/ARM_math/` | Apache-2.0 | `larus/ARM_math/LICENSE-Apache-2.0` |
| Larus-Protokollbeschreibung | CC-BY-SA-4.0 | nur referenziert, nicht kopiert |

Apache-2.0 ist mit GPL-3.0 vereinbar; das Gesamtwerk steht unter
GPL-3.0-or-later, die CMSIS-Dateien behalten ihre Lizenz und ihren
Lizenzhinweis. Das Yocto-Rezept deklariert
`LICENSE = "GPL-3.0-or-later & Apache-2.0"`.
