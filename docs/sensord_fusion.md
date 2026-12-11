# sensord_fusion – Anleitung

Stand: 2026-12-10 · Branch `sensord-fusion` des sensord-Repositorys ·
meta-openvario Branch `sensord-fusion` (auf `scarthgap`)

> **Status:** Entwickelt und im Simulator geprüft, **nicht im Flug
> erprobt**. Der klassische sensord bleibt im Image und ist ab Werk aktiv.
> Die Rückkehr zum klassischen sensord ist jederzeit in XCSoar möglich.

Grundfunktionen und Kurzeinrichtung stehen in der [README](../README.md).
Diese Anleitung beschreibt Einrichtung, Kalibrierung, Bedienung und
Konfiguration im Einzelnen. Wie die Filter arbeiten, warum sie so ausgelegt
sind und was sie im Simulator erreichen, steht im Technik-Dokument
[`sensord_fusion_technik.md`](sensord_fusion_technik.md).

## 1. Überblick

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

### 1.1 GNSS-Quelle

| GNSS-Quelle | Hardware | Rate |
|---|---|---|
| **Dual-GNSS** | 2× u-blox ZED-F9P, beide am USB (4.4), Antennen auf der Längsachse, mindestens 1 m Abstand | 10 Hz und Steuerkurs aus zwei Antennen |
| **Single-GNSS** | ein u-blox-Empfänger am USB (ab Generation 7, z. B. u-blox 7, M8, M9, M10) | 10 Hz |
| **FLARM-GNSS** | FLARM, PowerFLARM, PowerMouse über den NMEA-Ausgang von XCSoar | 1 Hz |
| **kein GNSS** | – | – |

Das FLARM-GPS verbessert Steuerkurs und Wind, nicht das Vario.

### 1.2 Vario-Auswahl

Das Vario für XCSoar (und das Audio-Vario) ist im Schnellmenü wählbar, auch
im Flug (5.2). So lässt sich im Flugversuch vergleichen, welches der
Realität am nächsten kommt.

| Vario | Quellen | bereit, wenn |
|---|---|---|
| **Classic** | Drücke, wie der klassische sensord | immer |
| **Fusion** | IMU und Drücke; mit eigenem Empfänger Lage von diesem gestützt | Fusion ausgerichtet und freigegeben |
| **Larus** | Single- oder Dual-GNSS, IMU, Drücke (GNSS/INS-Vario der Larus-Firmware) | eigener Empfänger in Gebrauch, Larus freigegeben (4.5) |

**Freigabe:** Eine genaue Übereinstimmung mit dem klassischen Vario gibt es
nie; verglichen werden geglättete Werte. Freigegeben wird, wenn die
Differenz zum klassischen Vario, über 3 s gemittelt, 5 s lang unter 1 m/s
bleibt (bei Larus zusätzlich die Lage, über 3 s gemittelt, unter 5° zur
Fusion). Weicht das Vario danach dauerhaft ab (über 30 s gemittelt mehr als
3 m/s), startet das Verfahren neu (7).

Ist das gewählte Vario nicht bereit, geht **Classic** hinaus, nie das
jeweils andere; die Statuszeile `Vario` nennt den Grund.

### 1.3 Lage, Steuerkurs und Wind

Lage, Steuerkurs und Wind kommen unabhängig von der Vario-Wahl aus den
Filtern von sensord_fusion, mit eigenem Empfänger von diesem gestützt. Mit
eigenem Empfänger kann zum Vergleich im Flug der Larus-Navigator gewählt
werden (Schnellmenü „Nav source“, 4.5). Sie gehen nur mit kalibriertem
Beschleunigungssensor hinaus (6.1) und erst nach der Freigabe (1.2). Alle
Richtungen sind rechtweisend.

| Ausstattung | Wind im Geradeausflug |
|---|---|
| Dual-GNSS | ja, sofort |
| Single- oder FLARM-GNSS mit Magnetometer | ja; mit Bodenkalibrierung oder gespeichertem Modell (6.4) vom Start an, sonst nach dem ersten Vollkreis |
| GNSS ohne Magnetometer, kein GNSS oder Staurohr blockiert | nein (ohne Magnetometer nur einige Minuten nach Kurven) |

Der Wind setzt koordinierten Flug voraus: Ein Schiebewinkel verfälscht ihn
wie ein Steuerkursfehler gleicher Größe.

Die Lage an XCSoar (`$PLARA`) ist eine Zusatzinformation, z. B. für den
künstlichen Horizont: nicht zugelassen, nicht für den Wolkenflug.

### 1.4 Ausgabe an XCSoar

Alle Daten gehen über Gerät A (Larus-Treiber, Port 8880):

| Satz | Inhalt | Rate | Bedingung |
|---|---|---|---|
| `$PLARV` | gewähltes Vario (sonst Classic), Mittelwert, Druckhöhe, wahre Fahrt (TAS), Lastvielfaches | 20 Hz | immer (ohne gültigen TEK-Druck ohne Vario) |
| `$PLARA` | Quer- und Längsneigung, Steuerkurs | 10 Hz | Lage freigegeben, Beschleunigungssensor kalibriert |
| `$PLARW` | Wind (Mittel) | 1 Hz | Wind bekannt |
| `$PLARB` | Bordspannung, Außentemperatur und Feuchte (falls Sensor vorhanden) | 1 Hz | immer |
| `$PLARD` | Luftdichte (gemessen oder geschätzt) | 1 Hz | immer |
| `$GPRMC`, `$GPGGA` | Position des eigenen Empfängers | 10 Hz | Single-/Dual-GNSS in Gebrauch |

Zurück kommt `$PLARS,H,…`: MacCready, Wasserballast, Mücken, QNH.
sensord_fusion verwendet den **Ballast** für die Anstellwinkel-Schätzung und
zeigt die übrigen Werte im Status. XCSoar sendet den Ballast als Anteil
der Tankfüllung; Masse und Wasser bei vollem Tank liest sensord_fusion
dazu aus der Flugzeugdatei (1.5). OpenSoar 7.44 sendet stattdessen die
Überladung, neuere Fassungen wie XCSoar den Anteil; beides wird erkannt.

Nicht verfügbare Größen werden weggelassen. XCSoar bezieht sie dann von einem
anderen Gerät (Position vom FLARM) oder berechnet sie selbst (Wind im
Kreisflug).

### 1.5 Flugzeug

sensord_fusion liest das Flugzeug, mit dem XCSoar oder OpenSoar fliegt
(Konfiguration → Flugzeug), aus dessen Flugzeugdatei
(`.xcp` im Ordner `planes` des Datenordners). Verwendet werden:

| Wert in der Flugzeugdatei | Verwendung |
|---|---|
| Leermasse + Pilotengewicht des Profils | Masse ohne Wasser (wie in XCSoar; ohne Leermasse die Bezugsmasse der Polare) |
| Wasserballast (max.) | Wasser bei vollem Tank, für den Ballast aus XCSoar |
| Flügelfläche | Anstellwinkel-Schätzung |
| Polare | wird gelesen und im Log festgehalten, von den Filtern noch nicht verwendet |

- Maßgeblich ist das zuletzt geänderte Profil (`*.prf`) der Anwendung,
  die im OpenVario-Menü gewählt ist: bei XCSoar 7.46 im Ordner
  `data/XCSoarData/profiles`, bei OpenSoar 7.44 in `data/OpenSoarData`.
  Auf dem OpenVario gibt es meist nur eines.
- Gelesen wird beim Start und am Boden alle 10 s; ein in XCSoar
  gewechseltes Flugzeug gilt also nach spätestens 10 s. Im Flug bleibt es
  fest.
- Leermasse, Wasserballast und Flügelfläche müssen in der Flugzeugdatei
  stimmen. Steht dort Wasserballast 0, wird ein in XCSoar eingestellter
  Ballast nicht berücksichtigt.
- **Pilotengewicht:** Es gilt das Standard-Pilotengewicht des Profils
  (Konfiguration → System → Logger, „Crew weight default“). Eine Änderung
  im Flug-Setup erreicht sensord_fusion nicht: XCSoar speichert sie nicht
  im Profil, und der Larus-Treiber sendet sie nicht. Für mehrere Piloten
  je Pilot ein Profil anlegen oder den Standardwert vor dem Flug anpassen.
- **Wasser und Mücken** kommen im Flug laufend von XCSoar. Das Wasser
  wirkt sofort auf die Anstellwinkel-Schätzung. Die Mücken zeigt der
  Status; Netto-Vario und Sollfahrt rechnet XCSoar mit seiner eigenen
  Polare samt Mücken, Wasser und Pilotengewicht.
- Die Statuszeile `Plane` zeigt, was gilt. Ohne Flugzeugdatei oder mit
  `fusion_mass` in `sensord.conf` gelten die Werte aus `sensord.conf`
  (Abschnitt 8).

## 2. Installation

Das Rezept `sensord-fusion_0.1.0.bb` von meta-openvario (Paket
`sensord-fusion`, ersetzt im Image das Paket `sensord`) baut beide Programme
und installiert sie mit `make install-openvario`. Es gibt **einen Dienst**
(`sensord.service`) und **eine Konfiguration** (`/opt/conf/sensord.conf`):

| | klassischer sensord | sensord_fusion |
|---|---|---|
| Programm | `/opt/bin/sensord_classic` | `/opt/bin/sensord_fusion` |
| Auswahl in `sensord.conf` | `sensord_variant classic` (ab Werk) | `sensord_variant fusion` |
| XCSoar-Gerät | Port 4353, OpenVario (Gerät B) | Port 8880, Larus (Gerät A) |
| Kalibrierung Drucksensoren | `sensorcal` | `sensorcal` |

`/opt/bin/sensord` ist ein Startskript: Es liest `sensord_variant` und
startet das passende Programm. Fehlt die Zeile, startet der klassische
sensord; er sieht in der Konfiguration dieselben Einstellungen wie bisher.

Weil es nur einen Dienst gibt, wirkt alles, was das System mit
`sensord.service` ausführt, auf beide gleich: *System Services* in XCSoar,
die Sensor-Kalibrierung unter *System Tools* und die Sicherung des
Dienstzustands bei einem Systemupdate. `sensord.conf` liegt auf der
Datenpartition; Auswahl und Kalibrierung bleiben über ein Systemupdate
erhalten.

Zum Paket gehören:
- `/usr/bin/sensord-variant classic|fusion|status`: wählt das Programm und
  startet sensord neu.
- `/usr/bin/sensord-fusion-vario-mode`: schaltet das Vario um (5.2).
- `/usr/bin/sensord-fusion-imucal`: IMU-Kalibrierung (6).
- sieben Einträge in den XCSoar *System Tools*: Auswahl des sensord und
  IMU-Kalibrierung.
- `/usr/bin/sensord-fusion-xcsoar status|toggle` und zwei Lua-Skripte in
  `/usr/share/sensord-fusion` für das Schnellmenü (5.2).
- die udev-Regel `/etc/udev/rules.d/99-sensord-gnss.rules` für einen
  u-blox-Empfänger am USB (4).
- die XCSoar-Menüdatei `Fusion.xci`. Das OpenVario-Menü kopiert sie beim
  nächsten Start nach `data/XCSoarData/input/`.
- die OpenSoar-Menüdatei `FusionOpenSoar.xci`. Das Startskript kopiert sie
  bei jedem Start nach `data/OpenSoarData/`, sobald OpenSoar einmal
  gelaufen ist.

Das XCSoar-Profil, das OpenVario-Menü, `sensord.service` und XCSoar selbst
bleiben unverändert.

**variod:** sensord_fusion arbeitet ohne variod, mit XCSoar und mit
OpenSoar; das Audio-Vario erzeugt die Anwendung selbst. `sensord-variant
fusion` schaltet variod ab. `sensord-variant classic` schaltet es wieder
ein, wenn OpenSoar die gewählte Anwendung ist (klassischer sensord unter
OpenSoar wie bisher).

**Ältere Konfiguration:** Fehlen in `sensord.conf` die IMU-Zeilen, ergänzt
`sensord-variant fusion` die Standardwerte (`imu_sensor`, `vario_fusion`,
Ports 4353/8880/8881).

## 3. Einrichtung in XCSoar und OpenSoar

Die Schritte stehen in der README. Ergänzend:

### 3.1 Geräte

| Gerät | Port | Treiber | Zweck |
|---|---|---|---|
| A | 8880 | Larus | sensord_fusion: alle Daten, Rückkanal MC/Ballast/Mücken/QNH |
| B | 4353 | OpenVario | **nur für den klassischen sensord** |
| C | – | FLARM | das FLARM wie bisher; Rückfall für die Position |
| D | 8881 | NMEA output | gibt die FLARM-Daten (GPS) an sensord_fusion weiter |

Alle mit Port-Typ „TCP port“; das Paket ändert das XCSoar-Profil nicht.
XCSoar übernimmt jeden Wert vom ersten Gerät der Liste, das ihn gültig
liefert. Läuft sensord_fusion, liefert A; läuft der klassische sensord,
liefert B. Alle Geräte können dauerhaft eingetragen bleiben.

**Gerät B:** Das OpenVario-Standardprofil trägt Port **4352** ein, an den
variod weiterleitet. Ist XCSoar gewählt, schaltet das OpenVario-Menü variod
ab, und der klassische sensord sendet direkt an **4353**. 4352 bleibt für
variod unter OpenSoar frei.

### 3.2 Wind

*Konfiguration → Glide Computer → Wind*: **„External wind“** muss an sein
(XCSoar-Standard).

### 3.3 Menüdatei

*Konfiguration → System → Language, Input → Events*: **`Fusion.xci`** (nur
im Experten-Modus sichtbar). Mit `openvario.xci` gilt wieder das
Original-Menü.

### 3.4 OpenSoar

OpenSoar hat denselben Larus-Treiber und dieselben Ports. Einrichtung:

1. Geräte wie in 3.1 (A 8880 Larus, D 8881 NMEA output, FLARM wie
   bisher). Für den klassischen sensord unter OpenSoar bleibt das Gerät
   „OpenVario“ auf Port 4352 (über variod) wie bisher.
2. Wind: „External wind“ an.
3. Audio-Vario von OpenSoar einschalten (variod ist mit sensord_fusion aus).
4. *Language, Input → Events*: **`FusionOpenSoar.xci`**. Die Datei liegt
   nach dem ersten Start von OpenSoar und einem Neustart des OpenVario in
   `data/OpenSoarData`.

OpenSoar hat keine System Tools. `FusionOpenSoar.xci` legt deshalb alles ins
Schnellmenü: Vario source, Nav source, Fusion Status, **Sensor daemon**
(klassischer sensord ↔ sensord_fusion) und die vier Einträge **IMU cal.**
(status, six sides, mounting, magnetometer). Dienstwahl und Kalibrierung
nimmt sensord_fusion nur am Boden an (siehe `Flight` im Status, 5.2); die
Kalibrierung zeigt keinen laufenden Fortschritt, dafür „IMU cal. status“
erneut wählen.

Den Ballast sendet OpenSoar 7.44 als Überladung (Status: `overload`),
neuere Fassungen wie XCSoar als Anteil (Status: `ballast … %`). Masse und
Flügelfläche kommen wie bei XCSoar aus der Flugzeugdatei (1.5).

„Save: OpenVario -> USB“ im OpenVario-Menü von OpenSoar kopiert den Ordner
`OpenSoarData`; mit `raw_log auto` liegen die Logs dort in `sensord-logs`.

## 4. Eigener GNSS-Empfänger am USB (optional)

### 4.1 Gebrauch

Ein u-blox-Empfänger ersetzt das GPS des FLARM, solange er diese
Bedingungen erfüllt:

| Bedingung | Wert |
|---|---|
| Fix | 3D, gnssFixOK |
| Satelliten | mindestens 6 |
| Genauigkeit | Geschwindigkeit ≤ 0,5 m/s, Position ≤ 10 m |
| Rate | mindestens 8 Hz |
| Uhrzeit | UTC sicher (Schaltsekunden bekannt) |
| Dauer | 10 s ununterbrochen erfüllt |

Mit gespeicherten Startdaten (4.3) sollte das Warten auf die Schaltsekunden
entfallen; erwartet wird bis zum Gebrauch etwa 30 s nach dem Anstecken,
sofern die Datei nicht älter als 180 Tage ist. **Noch nicht gemessen.**

- In Gebrauch sendet sensord_fusion die Position als `$GPRMC` und `$GPGGA`
  (10 Hz) über Gerät A. A steht vor dem FLARM (C), XCSoar nimmt deshalb diese
  Position; die Flugspur wird glatter und folgt schneller.
- Ist der Empfänger 1 s lang ungenügend, liefert er 0,5 s nichts oder wird
  er abgezogen, sendet sensord_fusion einmal „kein Fix“. XCSoar und
  sensord_fusion wechseln sofort zum FLARM (FLARM-GNSS).
- An- und Abstecken im Flug ist vorgesehen. Lage und Wind können dabei
  geringfügig springen.

Nach einem Kaltstart kennt der Empfänger die Schaltsekunden noch nicht und
sendet eine um Sekunden falsche Uhrzeit (VK-162: 2 s, nach 4 min richtig;
möglich sind bis zu 12,5 min). So lange zeigt der Status „waiting for UTC
(leap seconds)“, und XCSoar verwendet das FLARM.

### 4.2 Empfänger und Anschluss

u-blox ab Generation 7 (NAV-PVT), z. B. VK-162 (u-blox 7), M10, ZED-F9P.
sensord_fusion richtet den Empfänger bei jedem Anstecken ein: 10 Hz,
NAV-PVT, Dynamikmodell „Airborne < 4 g“, NMEA aus. Die Einstellungen
stehen nur im Arbeitsspeicher des Empfängers und sind nach dem Abstecken
wieder weg. Ein VK-162 (u-blox 7) hat ohnehin keinen Flash, in dem sie
bleiben könnten. Empfänger mit Flash werden bewusst nicht verändert: Sie
arbeiten an anderen Geräten weiter wie gewohnt, und da das Einrichten beim
Anstecken automatisch geschieht, bringt dauerhaftes Speichern nichts.

- Ein Empfänger mit eigenem USB (Hersteller-ID 1546) erscheint als
  `/dev/gnss-ublox` und wird ohne Einstellung gefunden (`gnss_usb auto`).
  Die udev-Regel dafür gehört zum Paket; in jedem Image mit sensord_fusion
  ist nichts einzurichten.
- Hinter einem USB-UART-Adapter (CH340, CP2102) ist das Gerät anzugeben,
  z. B. `gnss_usb /dev/ttyUSB0`; die Baudrate wird gesucht. Nicht das Gerät
  des FLARM-Kabels eintragen.

Ein VK-162 lief am PC mit dem Code von sensord_fusion (10,0 Hz, keine
fehlerhaften Rahmen). **Am OpenVario steht der Test aus.**

### 4.3 Startdaten

Einfache Empfänger wie der VK-162 haben weder Flash noch Pufferbatterie und
starten nach jedem Anstecken kalt. sensord_fusion speichert deshalb
Almanach, UTC-Parameter (Schaltsekunden) und letzte Position in
`sensord.gnss` neben `sensord.conf` und gibt sie dem Empfänger beim
Anstecken zurück, zusammen mit Uhrzeit und Position des FLARM. Erwartet
wird, dass der Empfänger dann nach etwa 30 s in Gebrauch ist statt nach
mehreren Minuten (4.1).

- Die Daten werden vom Empfänger gelesen, solange sein Fix gut ist; die
  Datei wird nur bei Änderung geschrieben.
- Ein Almanach, der älter als 180 Tage ist, wird nicht verwendet. Löschen
  der Datei ist unbedenklich.
- Am PC misst `gnss_live` (`make gnss_live`) den Start mit und ohne
  Startdaten:

  ```
  ./gnss_live -a /tmp/vk.gnss -t -s 1200 /dev/ttyACM0   # 20 min im Freien: Datei füllen
  ./gnss_live /dev/ttyACM0                               # nach Abstecken: Kaltstart
  ./gnss_live -a /tmp/vk.gnss -t /dev/ttyACM0            # nach Abstecken: mit Startdaten
  ```

  `-t` nimmt die PC-Uhr an Stelle der FLARM-Zeit.

### 4.4 Dual-GNSS

Zwei ZED-F9P-Platinen mit eigenem USB-Anschluss, beide über einen USB-Hub
am OpenVario, jede mit ihrer Antenne. Die Antennen sitzen auf der
Längsachse, eine vor der anderen, mindestens 1 m auseinander.

Einzustellen ist nichts (`gnss_usb auto`). Bei jedem Anstecken:

- Beide Empfänger werden erkannt und im RAM eingerichtet. Einer wird
  Basis und sendet Korrekturdaten, der andere Rover; er rechnet Position
  und die Richtung zwischen den Antennen. Welcher welcher ist, legt
  sensord_fusion fest; die Rollen bleiben bei jedem Anstecken gleich.
- sensord_fusion reicht die Korrekturdaten der Basis an den Rover weiter.
  Ein Kabel zwischen den Platinen ist nicht nötig.
- Ob die Antenne des Rovers vorn oder hinten sitzt, lernt sensord_fusion
  beim ersten Startlauf aus dem Kurs über Grund (ab 8 m/s) und speichert es
  in `sensord.gnss`. Bis dahin wird der Steuerkurs aus zwei Antennen nicht
  verwendet. Werden die Antennen später vertauscht, wird das beim nächsten
  Startlauf erkannt.

Ein Empfänger, der Basis und Rover selbst verbunden bekommt (verdrahtet,
fest eingerichtet), funktioniert auch: Dann hängt nur der Rover am USB.
Ist eine Platine kein ZED-F9P oder fehlt die zweite, arbeitet der
vorhandene Empfänger als Single-GNSS.

Fusion Status zeigt beim Rover „2 antennas …“ und eine Zeile „Second USB
GNSS …, moving base, n RTCM frames to the rover“ (5.2).
**Am OpenVario noch nicht erprobt.**

### 4.5 Larus-Navigator

Mit eigenem Empfänger rechnet neben den Filtern von sensord_fusion der
Navigator der Larus-Firmware (Quellen unverändert in `larus/`). Zum
Vergleich im Flug ist er wählbar:

- **Vario source → Larus:** sein GNSS/INS-Vario;
- **Nav source → Larus:** seine Lage, sein Steuerkurs und sein Wind.

Larus wird erst verwendet, wenn er freigegeben ist: Sein Vario stimmt mit
dem klassischen und seine Lage mit der Fusion überein (1.2); mit einer
Antenne muss zusätzlich das Magnetometer kalibriert sein. Das Vario Larus
wird mit einer Antenne außerdem nur verwendet, solange sein Steuerkurs mit
dem von sensord_fusion übereinstimmt. Seinen Steuerkurs prüft
sensord_fusion wie den eigenen gegen die GNSS-Vektoren (4.6); weicht er ab,
gehen Steuerkurs und Wind nicht hinaus. Ist Larus nicht freigegeben, gehen
Classic bzw. die Werte von sensord_fusion hinaus; der Status nennt den
Grund. Nach drei Neustarts bleibt Larus aus, bis der Empfänger das nächste
Mal in Gebrauch kommt. Grenzwerte: Technik-Dokument 11.3.

Larus lernt seine eigene Magnetometer-Kalibrierung im Kreisflug und
speichert sie in `sensord.larus`. Ohne sie startet er mit der Kalibrierung
von sensord_fusion.

Abschalten (Empfänger nur für XCSoar und die Filter von sensord_fusion):
`larus_nav off`.

### 4.6 Steuerkursprüfung

sensord_fusion prüft den Steuerkurs im Kreisflug unabhängig vom Filter
gegen die GNSS-Geschwindigkeit (Winddreieck über die letzten etwa 30 s):

| Steuerkurs | Grenze | Folge |
|---|---|---|
| zwei Antennen (Dual-GNSS) | über 5° für 10 s | nicht mehr verwendet (auch nicht von Larus), bis er 10 s unter 3° liegt |
| Steuerkurs von sensord_fusion oder, bei Nav source Larus, von Larus | über 8° für 10 s | Steuerkurs und Wind nicht gesendet, bis er 10 s unter 4° liegt |

Im Geradeausflug gilt das Ergebnis der letzten Kreise. Die Statuszeilen
`Heading check` und `Two antennas` zeigen Ergebnis und Alter.

## 5. Bedienung

### 5.1 Auswahl des sensord (nur am Boden)

*Konfiguration → Setup → System Tools*:

| Eintrag | Wirkung |
|---|---|
| **Sensor daemon: sensord fusion** | startet sensord als sensord_fusion neu, schaltet variod ab |
| **Sensor daemon: classic sensord** | startet den klassischen sensord; mit OpenSoar wieder mit variod |

- Im Flug sperrt XCSoar die System Tools; im Schnellmenü gibt es bewusst
  keinen Eintrag dafür.
- Beim Umschalten fehlt das Vario 1–2 s.
- Der klassische sensord benötigt Gerät B (3.1).

### 5.2 Schnellmenü (auch im Flug)

Mit `Fusion.xci` enthält das Schnellmenü (**F1**, auch am Knüppel) am Ende
drei Einträge, Auswahl mit Cursortasten und Enter (OpenSoar: 3.4):

| Eintrag | Wirkung |
|---|---|
| **Vario source** | wählt das nächste Vario (Classic → Fusion → Larus → Classic) und zeigt das gewählte Vario und den Status |
| **Nav source** | Lage, Steuerkurs und Wind von Fusion oder Larus (4.5) |
| **Fusion Status** | zeigt, was sensord_fusion gerade verwendet und sendet |

Das Fenster schließt Enter (OK).

- Die Wahl wirkt sofort, ohne Neustart. Ab Werk: Vario **Classic**, Nav
  **Fusion**.
- Für den Vergleich im Flug: in ruhiger Luft, im Bart und in Turbulenz
  nacheinander alle drei wählen. `raw_log` zeichnet alle drei auf.
- Läuft der klassische sensord, hat der Eintrag keine Funktion; das Fenster
  weist darauf hin.

**Fusion Status**:

| Zeile | Mögliche Werte |
|---|---|
| `Flight` | on ground · flying · „flying (GNSS speed only: pitot?)“ |
| `XCSoar device A` | Port 8880 verbunden · nicht verbunden |
| `GNSS source` | Dual-GNSS (USB) · Single-GNSS (USB) · FLARM-GNSS · none |
| `Vario` | Classic / Fusion / Larus (selected) · „Fusion/Larus selected, sending Classic“ mit Grund (IMU ohne Daten, wartet auf ruhigen Flug, Vergleich mit dem klassischen Vario läuft, wich ab; kein eigener Empfänger, Larus noch nicht freigegeben, `larus_nav off`) |
| `IMU` | ok · keine Daten · Lage im Panel noch nicht erkannt |
| `Accelerometer` | kalibriert (6 Seiten) · nicht kalibriert |
| `Mounting` | Bodenmessung · nicht gemessen (Brett als waagerecht angenommen) |
| `Plane` | Kennzeichen, Typ, Masse ohne Wasser, Wasser, Flügelfläche · „no plane file in the profile“ · „from sensord.conf“ |
| `XCSoar` | MC, Ballast, Mücken, QNH, wie von XCSoar gesendet |
| `Outside air` | Außentemperatur (nur mit Sensor) |
| `Nav source` | Fusion (selected) · Larus (selected) · „Larus selected, sending Fusion“ mit Grund |
| `Attitude` | gesendet (vom eigenen GNSS gestützt) · gesendet · gesendet (Larus) · nicht gesendet, mit Grund |
| `Larus` | nur mit USB-Empfänger: freigegeben, was davon verwendet wird (Vario; Lage, Steuerkurs und Wind) · Vario zurückgehalten (Steuerkurs weicht von unserem ab) · Vergleich läuft · wartet · aus; mit Zustand seines Magnetometers |
| `Heading` | GPS + IMU (+ Magnetometer) (+ zwei Antennen) · Larus · nicht gesendet (weicht von den GNSS-Vektoren ab, auch der von Larus) · noch nicht (benötigt GPS und Fahrt) |
| `Magnetometer` | learning · in use · off, 3D-Kalibrierung in use · not yet (circles both ways) · off, mit letzter Meldung |
| `Heading check` | stimmt überein / weicht ab, mit Abweichung und Alter · noch nicht (benötigt einen Kreis) |
| `Two antennas` | nur Dual-GNSS: stimmen überein · weichen ab, nicht verwendet · noch nicht geprüft |
| `Wind` | gesendet · Larus · nicht gesendet, mit Grund |
| `USB GNSS` | Empfänger, Fix, Satelliten, Rate, Genauigkeit; „in use (Single-GNSS)“ / „(Dual-GNSS)“ · „good, waiting 10 s“ · „waiting for UTC (leap seconds)“ · „not good enough“ |
| `Second USB GNSS` | nur Dual-GNSS mit zwei Empfängern am USB: Basis, Zahl der weitergeleiteten Korrekturdaten-Rahmen; beim Rover steht „2 antennas: no RTCM from the base“ · „order not known yet (take-off run)“ · „no fixed solution yet“, bis der Steuerkurs aus zwei Antennen kommt |
| `GPS` | eigener Empfänger über Gerät A · FLARM-RMC über Port 8881 mit Alter · Port nicht verbunden · noch kein RMC |

Auf der Shell zeigt `sensord-fusion-xcsoar status` dieselbe Zusammenfassung.

**Flight:** „flying“, sobald die Fahrt über etwa 30 km/h oder die
Geschwindigkeit über Grund (GNSS) über 18 km/h liegt; „on ground“ erst,
wenn beide 10 s lang darunter bleiben. Die GNSS-Geschwindigkeit zählt nur,
wenn sie höchstens 5 s alt ist; ohne GNSS entscheidet die Fahrt allein.
Starker Wind am abgestellten Flugzeug ergibt „flying“; Kalibrierung und
Dienstwahl sind dann gesperrt. „flying (GNSS speed only: pitot?)“: Die
Fahrt ist niedrig, die Geschwindigkeit über Grund aber über 54 km/h – das
Staurohr ist blockiert oder undicht.

### 5.3 Notfall

Verhält sich das Vario im Flug nicht wie erwartet: im Schnellmenü **Vario
source** wählen, bis das Fenster CLASSIC meldet. Lage, Steuerkurs oder Wind
von Larus unplausibel: **Nav source** zurück auf FUSION. Am Boden schaltet *System
Tools* > „Sensor daemon: classic sensord“ zurück auf den unveränderten
klassischen sensord (Gerät B erforderlich).

## 6. Erster Test und Kalibrierung

1. **sensord fusion** wählen (5.1).
2. Einige Sekunden **stillhalten**: sensord_fusion bestimmt den
   Gyro-Nullpunkt und erkennt die Einbaurichtung. Eine Fläche am Boden oder
   ein tiefes Heck stören nicht.
3. Beim ersten Mal den Beschleunigungssensor kalibrieren (6.1), dann die
   Einbaulage messen (6.2).
4. **Nase anheben:** Die Längsneigung muss positiv werden (Gerätemonitor von
   Gerät A, `$PLARA,<roll>,<pitch>,…`).
5. **Rechte Fläche absenken:** Die Querneigung muss positiv werden.
6. **Vario und Höhe:** `$PLARV` erscheint mit 20 Hz.
7. **Rückkanal:** Ballast oder MacCready in XCSoar ändern; im Fusion Status
   erscheint `XCSoar: MC …, ballast …`.
8. **Steuerkurs:** Mit GPS-Empfang und Magnetometer-Bodenkalibrierung (6.4)
   wird das Steuerkursfeld in `$PLARA` gefüllt; ohne sie erst im Flug.
9. **Log** (Shell): `journalctl -u sensord -b` zeigt Einbaurichtung,
   Gyro-Nullpunkt, „Vario fusion: aligned“, Verbindungen und
   Magnetometer-Status.

Alle Kalibrierungen stehen in XCSoar unter *Konfiguration → Setup → System
Tools*:

| Eintrag | Zweck |
|---|---|
| **IMU calibration: status** | zeigt den Stand |
| **IMU calibration: six sides** | Beschleunigungssensor (6.1) |
| **IMU calibration: mounting** | Einbaulage (6.2) |
| **IMU calibration: magnetometer** | Kompass kompensieren (6.4) |
| **IMU calibration: reset** | löscht die Kalibrierung |

Jeder Eintrag zeigt vorher die Anleitung. Die Anzeige endet von selbst,
wenn die Messung fertig ist; „Cancel“ bricht nur die Anzeige ab. Auf der
Shell: `sensord-fusion-imucal status|watch|start|mount|compass|reset|menu`.

### 6.1 Beschleunigungssensor (einmal pro Gerät)

Der Beschleunigungssensor des MPU-9150 hat ab Werk Nullpunktfehler, die
mehrere Grad Lagefehler ergeben. **Ohne Kalibrierung sendet sensord_fusion
keine Lage und keinen Wind** (`imu_require_cal`); das Vario arbeitet
trotzdem. Die Kalibrierung gilt sofort.

1. sensord fusion läuft. Gerät ausbauen; die Kabel können angeschlossen
   bleiben. Ein Tisch genügt, er muss nicht exakt waagerecht sein.
2. **IMU calibration: six sides** wählen.
3. Das Gerät nacheinander auf **alle sechs Seiten** legen, jeweils **5 s
   still**. Reihenfolge beliebig, bis 10° Schräglage zulässig:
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
   Liegt das Gerät auf dem Display, 5 s abwarten.
4. Erfolgreich:
   ```
   Accelerometer: CALIBRATED (just now)
     offset +0.312 -0.540 +0.871 m/s2, gain 0.9981 1.0023 0.9968
   Six sides: complete, calibration in use
   ```
   Plausibel sind Offsets unter 2 m/s² und Verstärkungen zwischen 0,95 und
   1,05; Unplausibles verwirft sensord_fusion selbst. Eine zu schräge Seite
   meldet „… was tilted by … deg, please repeat it“ und ist wieder ohne
   Haken.

**six sides** beginnt nur die sechs Seiten von vorn; die bisherige
Kalibrierung gilt, bis die neue fertig ist. **reset** löscht die
`.cal`-Datei, den Block im EEPROM und die Magnetometer-Kalibrierung von
Larus und startet sensord_fusion neu. Liegt das Gerät am Boden ruhig auf
einer Seite, sammelt sensord_fusion die Seiten auch ohne Befehl
(`imu_autocal`).

### 6.2 Einbaulage (einmal pro Einbau)

Ohne Messung gilt das Instrumentenbrett als waagerecht; ein geneigtes Brett
verschiebt dann den Horizont und verschlechtert den Steuerkurs im Kreis.
Voraussetzung ist 6.1.

1. Gerät eingebaut, sensord fusion läuft.
2. **Flächen waagerecht**: beide Flächenspitzen auf gleiche Höhe (5 cm bei
   15 m Spannweite ergeben 0,4°).
3. **Heck anheben** in Fluglage: Bezugslinie aus Wägebericht bzw.
   Flughandbuch waagerecht.
4. **IMU calibration: mounting** wählen, 10 s niemand anfassen. Bewegung
   startet die 10 s neu; nach 60 s ohne Ruhe bricht die Messung ab.
5. Ergebnis: `Mounting: roll +0.4 pitch +11.2 deg (ground measurement)`.
   Werte über 30° werden abgelehnt.

Im Flug lernt sensord_fusion nur einen **Roll-Versatz von höchstens ±2°**
im ruhigen Geradeausflug (erstes Ergebnis nach insgesamt 120 s, danach alle
300 s). Er gilt sofort, ohne Neustart; die Lage folgt innerhalb weniger
Sekunden. Gespeichert wird er für die nächsten Flüge. Erreicht er 2°,
meldet der Status „repeat the ground measurement“. Eine neue Bodenmessung
verwirft ihn.

### 6.3 Speicherort

`sensord.cal` liegt neben dem Ziel des Links `/opt/conf/sensord.conf` auf
der Datenpartition und bleibt über ein Systemupdate erhalten.

| Inhalt | EEPROM Sensorboard | Datei |
|---|---|---|
| Beschleunigungssensor (sechs Seiten) | ja | `sensord.cal` |
| Einbaulage, Bodenmessung | ja | `sensord.cal` |
| Roll-Versatz aus dem Flug | nein | `sensord.cal` |
| Magnetometer: Bodenkalibrierung und im Flug Gelerntes | nein | `sensord.cal` |
| Magnetometer-Kalibrierung von Larus | nein | `sensord.larus` |
| Startdaten des USB-Empfängers (4.3) | nein | `sensord.gnss` |
| letzter Gyro-Nullpunkt | nein | `sensord.gyro` |

- Ins EEPROM wird nur nach Abschluss der sechs Seiten oder einer
  Bodenmessung geschrieben. `sensorcal` ändert diesen Block nicht.
- **Neue SD-Karte:** Beschleunigungssensor und Einbaulage kommen aus dem
  EEPROM; die Magnetometer-Kalibrierung ist zu wiederholen.
- **Sensorboard getauscht oder Gerät in ein anderes Flugzeug:** Die
  Magnetometer-Kalibrierung gehört zu Flugzeug und Board; sie ist zu
  wiederholen. Hat das neue Board keine Kalibrierung, fordern Status und
  Log die sechs Seiten neu an.

### 6.4 Magnetometer (Kompass kompensieren)

Das Magnetometer misst neben dem Erdfeld das Feld des Cockpits. Ohne
Bodenkalibrierung lernt sensord_fusion dieses Feld im Flug und braucht dafür
einen Vollkreis; bis dahin ist der Steuerkurs im Geradeausflug ungenau.

1. sensord fusion läuft, der Beschleunigungssensor ist kalibriert.
2. Flugzeug **abseits von Hallen, Fahrzeugen und Stahl** aufstellen, alle
   Geräte wie im Flug einschalten, auch das Funkgerät (nicht senden).
3. Auf eine **GPS-Position** warten (FLARM über Gerät D oder
   USB-Empfänger). Aus der Position folgt, wie steil das Erdfeld dort
   einfällt (in Mitteleuropa etwa 65°). Erst damit lässt sich beim Drehen
   der senkrechte Anteil des Cockpitfelds vom Erdfeld trennen. Ohne
   Position wird nur der waagerechte Anteil gemessen; der senkrechte wird
   im Flug gelernt, bis dahin ist der Steuerkurs in Schräglage ungenauer.
4. **IMU calibration: magnetometer** wählen.
5. Flugzeug **langsam auf dem Hauptrad drehen** (Sporn am Boden, eine Fläche
   führen), etwas mehr als eine volle Drehung in etwa einer Minute,
   Richtung beliebig. Die Anzeige zeigt die gedrehten Grad.
6. Ergebnis, z. B. `Magnetometer: ground calibration, cockpit field 5.7
   -8.6 14.3 uT`. Fehlgeschlagen ist sie bei zu ungleichmäßigem Feld (Eisen
   in der Nähe, Gerät bewegt), ohne volle Drehung nach 400 s oder mit
   gemessener Fahrt; dann an anderer Stelle wiederholen.

Neu messen nach Änderungen im Cockpit (neues Gerät, andere Kabel), nach
einem Tausch des Sensorboards oder einem Umbau in ein anderes Flugzeug.

**Im Flug** lernt sensord_fusion weiter, und alles gilt sofort:

- Cockpitfeld und Erdfeldstärke laufend. Ohne Bodenkalibrierung und ohne
  gespeichertes Modell ist das Magnetometer nach dem ersten Vollkreis in
  Gebrauch.
- Nach Kreisen in beide Richtungen die Verzerrung durch Eisen nahe am Board
  (3D-Kalibrierung, `mag_3d`). Ein plausibles Ergebnis wird sofort
  verwendet; unplausible werden verworfen.

Das Gelernte wird alle 5 min und nach jeder neuen 3D-Kalibrierung
gespeichert und gilt beim nächsten Start von Beginn an; eine neue
Bodenkalibrierung ersetzt es. Die Richtung des Erdfelds kommt aus dem
Erdfeldmodell an der GNSS-Position.

### 6.5 Außentemperatur (optional)

Ein Temperatursensor, den der klassische sensord unterstützt
(`temp_sensor_type`: DS18B20, AM2321, SI7021/HTU21D …), wird mitverwendet:
Die Luftdichte kommt dann aus Druck und gemessener Temperatur statt aus der
Normatmosphäre; wahre Fahrt und Wind werden etwas genauer. Temperatur und
Feuchte gehen mit `$PLARB` an XCSoar. Der Sensor muss die Außenluft messen
(Lufteinlass, Schatten), nicht das Cockpit.

## 7. Verhalten in besonderen Situationen

| Situation | Verhalten |
|---|---|
| **Start im Flug** (Dienstwechsel, Neustart) | Ist die Drehrate nicht ruhig, gilt der zuletzt gespeicherte Gyro-Nullpunkt. Die Lage richtet sich bei 3 s ruhigem Geradeausflug aus; bis dahin sendet Vario Fusion das klassische Vario. Das Magnetometer startet mit Bodenkalibrierung oder gespeichertem Modell; ohne beides nach dem ersten Vollkreis, die 3D-Kalibrierung nach Kreisen in beide Richtungen. |
| **Freigabe** | Vario Fusion, Lage und Wind werden erst gesendet, wenn das neue Vario 5 s lang mit dem klassischen übereinstimmt (am Boden etwa 5 s, nach einem Start im Flug 10–30 s). |
| **Dauerhafte Abweichung** vom klassischen Vario | Die Fusion startet neu; nach dem dritten Mal sendet Vario Fusion bis zum nächsten Programmstart das klassische Vario. |
| **IMU liefert nichts oder hängt** | Vario Fusion sendet nach höchstens 0,5 s das klassische Vario; sensord_fusion versucht, den Chip neu einzurichten. |
| **USB-Empfänger fällt aus oder wird abgezogen** | sofort FLARM-GNSS; Vario Larus sendet das klassische Vario; XCSoar nimmt die Position vom FLARM. |
| **Steuerkurs weicht von den GNSS-Vektoren ab** | siehe 4.6 |
| **Windenstart** | Die Fusion läuft durch. Beim Anrollen entsteht ein Lagefehler von 3–5°, der im Steigflug verschwindet. |
| **FLARM/GPS fällt aus** | Vario und Lage laufen weiter. Der Steuerkurs hält sich mit Magnetometer, ohne nur etwa 2 min. Wind wird nach 30 s nicht mehr gesendet. |
| **Magnetometer gestört** (z. B. Funkgerät beim Senden) | schaltet sich bei mehr als 15° Abweichung ab, nach 30 s Übereinstimmung wieder ein; nach 120 s wird es neu gelernt. |
| **Beschleunigungssensor nicht kalibriert** | Vario läuft; Lage und Wind gehen nicht an XCSoar, das Log nennt die Abhilfe. |

## 8. Konfiguration (`/opt/conf/sensord.conf`)

sensord_fusion liest dieselbe Datei wie der klassische sensord, mit allen
klassischen Einstellungen. Die Schlüssel von sensord_fusion stehen im
unteren Teil; der klassische sensord überspringt sie. Für den Normalfall ist
keine Änderung nötig.

| Schlüssel | Standard | Bedeutung |
|---|---|---|
| `sensord_variant classic\|fusion` | `classic` | welches Programm `/opt/bin/sensord` startet |
| `imu_sensor 0x68 1` | an | IMU (Adresse, I2C-Bus) |
| `vario_fusion classic\|fusion\|larus` | `classic` | gewähltes Vario; das Schnellmenü setzt diesen Wert |
| `larus_output [port]` | 8880 | Gerät A |
| `gnss_input [port]` | 8881 | FLARM-GNSS von XCSoar (Gerät D) |
| `gnss_usb auto\|off\|<gerät>` | `auto` | eigener u-blox-Empfänger (4) |
| `larus_nav on\|off` | `on` | Larus-Navigator mit Single-/Dual-GNSS (4.5) |
| `nav_source fusion\|larus` | `fusion` | Lage, Steuerkurs und Wind; das Schnellmenü setzt diesen Wert (4.5) |
| `imu_mag on\|off` | on | Magnetometer verwenden |
| `mag_3d on\|off` | on | 3D-Kalibrierung des Magnetometers im Kreisflug (6.4) |
| `imu_autocal on\|off` | on | Selbstkalibrierung ohne Befehl (sechs Seiten, Roll-Versatz) |
| `imu_require_cal on\|off` | on | Lage und Wind erst nach der Kalibrierung des Beschleunigungssensors |
| `fusion_plane auto\|off\|<datei.xcp>` | `auto` | Flugzeug aus der Flugzeugdatei von XCSoar/OpenSoar (1.5) |
| `fusion_aoa_coeff` | aus der Flugzeugdatei, sonst 6.0 | Flugzeugmasse / (Flügelfläche · 5,5) in kg/m², ohne Wasser; ±25 % sind tolerierbar |
| `fusion_mass`, `fusion_ballast_max` | aus der Flugzeugdatei | Masse ohne Wasser und Wasser bei 100 % in kg; hier eingetragen gelten sie statt der Flugzeugdatei |
| `fusion_tek 1.0\|off` | 1.0 | TEK-Kompensationsfaktor, `off` = ohne TEK-Druck |
| `fusion_output_tau` | 0.5 | Glättung des Varios in s |
| `gnss_latency` | 0.3 | Startwert der GPS-Verzögerung in s (wird gelernt) |
| `raw_log auto\|verzeichnis` | aus | Rohdaten-Log für die Auswertung, etwa 55 MB/h, mit eigenem Empfänger zusätzlich `….gnss.csv` (etwa 5 MB/h); dazu `….log` mit allen Meldungen ab dem Start und jedem Wechsel von Flugzustand, Vario, Nav source und GNSS-Quelle mit Uhrzeit. Der Ordner wird angelegt. Je Start entstehen neue Dateien; ein schon vergebener Name bekommt eine Nummer (`…-2`), weil die Uhr des OpenVario ohne GNSS nach jedem Einschalten gleich stehen kann. Unter 300 MB freiem Speicher beginnt kein Log, unter 100 MB endet es. `auto` = Ordner `sensord-logs` im Datenordner der gewählten Anwendung (`data/XCSoarData` bzw. `data/OpenSoarData`): Dort nimmt die Datensicherung von XCSoar (Data Management → Backup manager) bzw. „Save: OpenVario -> USB“ von OpenSoar die Logs mit auf den Stick. Alte Logs gelegentlich löschen |
| `imu_orientation`, `imu_rotation` | automatisch | nur für abweichend zusammengebaute Geräte |
| `imu_gyro_bias x y z` | gemessen | fester Gyro-Nullpunkt in °/s |

`xcsoar_port` (4353) gilt nur für den klassischen sensord.

Nach Änderungen: `systemctl restart sensord`. `vario_fusion` und
`nav_source` werden auch ohne Neustart übernommen (`systemctl kill -s HUP
sensord`).

## 9. Grenzen

- **Erprobung:** bisher nur im Simulator. Erste Flüge mit `raw_log` und
  **Vario Classic**, danach Auswertung der Logs.
- **Vario:** Im Simulator war keines der drei Varios überall am besten;
  welches real am besten ist, zeigt der Flugversuch.
- **Steuerkursprüfung:** braucht Kreisflug. Kleine Fehler der zwei Antennen
  (etwa 1–4°) erkennt sie nicht; ein Schiebewinkel im Kreis verschiebt ihr
  Ergebnis. Die Grenzen sind im Flug zu prüfen.
- **GPS-Rate:** FLARM gibt GPS mit 1 Hz aus, nicht einstellbar. Vario Larus
  und die 10-Hz-Stützung gibt es nur mit eigenem Empfänger.
- **Erdfeldmodell:** deckt acht Gebiete ab; außerhalb misst die
  Magnetometer-Bodenkalibrierung nur den waagerechten Anteil.
- **Larus-Treiber:** XCSoar 7.46 nimmt nur den Mittelwind; sensord_fusion
  sendet nur diesen. Die Polare überträgt der Treiber nicht; sensord_fusion
  liest Masse, Wasser und Flügelfläche aus der Flugzeugdatei (1.5).
- **OpenSoar:** Bedienung über das Schnellmenü ist am Gerät noch nicht
  erprobt.
- **Bekannte Schwächen:** Nickfehler beim Anrollen (verschwindet im
  Steigflug); ein blockiertes Staurohr macht Vario Fusion unkompensiert (der
  Status zeigt dann „flying (GNSS speed only: pitot?)“); ein
  Sprung im Gyro-Nullpunkt wird erst nach etwa 95 s erkannt.

## 10. Herkunft und Lizenzen

- sensord_fusion ist eine Erweiterung von Openvario/sensord unter
  **GPL-3.0-or-later**.
- Kalibrierverfahren, Kreisflugerkennung und der Navigator (`larus/`,
  unverändert) stammen aus der Larus-Firmware
  ([larus-breeze/sw_algorithms_lib](https://github.com/larus-breeze/sw_algorithms_lib),
  **Copyright Dr. Klaus Schaefer**, GPL-3.0-or-later); Matrixfunktionen aus
  ARM CMSIS-DSP (Apache-2.0). Das Rezept deklariert
  `LICENSE = "GPL-3.0-or-later & Apache-2.0"`.
- Die Ausgabe folgt dem NMEA-Protokoll des Larus-Flugsensors
  ([doc_larus](https://github.com/larus-breeze/doc_larus/blob/master/documentation/Larus_NMEA_Protocol.md),
  CC-BY-SA-4.0), damit der XCSoar-Treiber „Larus“ sie liest.
- sensord_fusion ist **kein Larus-Produkt** und steht in keiner Verbindung
  zum larus-breeze-Projekt.

Zuordnung jedes Verfahrens, Literatur und Lizenzen im Einzelnen:
Technik-Dokument, Abschnitt 15.
