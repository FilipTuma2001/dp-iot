<h1 align="center">IoT Health Checker</h1>

<p align="center">
  <b>Bateriové IoT zařízení pro sběr dat ze sítí NB-IoT a Cat-M</b><br>
  Zjišťuje, co mobilní síť zařízením skutečně dovolí a kolik energie to stojí.
</p>

<p align="center">
  <img alt="NB-IoT a LTE-M" src="https://img.shields.io/badge/NB--IoT%20%7C%20LTE--M-Quectel%20BG95--M3-2a78d6">
  <img alt="Raspberry Pi Pico 2 W" src="https://img.shields.io/badge/MCU-Raspberry%20Pi%20Pico%202%20W-c51a4a">
  <img alt="MicroPython 1.28" src="https://img.shields.io/badge/firmware-MicroPython%201.28-2b2728">
  <img alt="KiCad 10" src="https://img.shields.io/badge/deska-KiCad%2010-314cb0">
  <img alt="Azure IoT Hub" src="https://img.shields.io/badge/cloud-Azure%20IoT%20Hub-0078d4">
  <img alt="Grafana" src="https://img.shields.io/badge/dashboardy-Grafana-f46800">
</p>

<p align="center">
  <a href="#co-zařízení-měří">Co měří</a> ·
  <a href="#jak-to-funguje">Jak to funguje</a> ·
  <a href="#prototyp-a-deska-2a">Hardware</a> ·
  <a href="#obsah-repozitáře">Obsah</a> ·
  <a href="#jak-začít">Jak začít</a> ·
  <a href="#english-summary">English</a>
</p>

<p align="center">
  <img src="docs/img/deska_2A.jpg" width="520" alt="Osazená deska 2A">
</p>

Podklady k semestrální a diplomové práci, **Bc. Filip Tůma**, Ústav radioelektroniky,
FEKT VUT v Brně, 2026/27. Vedoucí práce prof. Ing. Roman Maršálek, Ph.D.

## Co zařízení měří

O časovačích úsporných režimů PSM a eDRX rozhoduje síť. Zařízení si o ně může jen říct
a dostane to, co operátor povolí. Uzel proto sám zkouší různé požadavky, čte přidělené
hodnoty a k tomu měří proud modulu.

| režim | otázka | kdy běží |
|:-:|---|---|
| **A** | Jak se síť chová teď? Signál, latence, energie cyklu, test downlinku | každých 10 min |
| **B** | Co síť přidělí na standardní požadavek a usne modul skutečně? | nejvýše jednou za 11 h na síť |
| **C** | Jaký rozsah časovačů PSM a eDRX síť povoluje? | uvnitř režimu P |
| **P** | Jaký je profil sítě včetně Inactivity timeru? | při prvním setkání se sítí, potom po týdnu |
| **G** | Kde uzel je? | jednou denně nebo po změně místa |

Uzel přitom střídá operátory i technologie, takže výsledky z jednoho místa jdou porovnat.

<p align="center">
  <img src="docs/img/proud_psm.png" width="720" alt="Průběh proudu při přechodu do PSM"><br>
  <sub>Odběr prototypu při přechodu do PSM. Po uvolnění spojení běží 30 s Active Time, potom modul usne.</sub>
</p>

## Jak to funguje

Uzel posílá zprávy přes MQTT zabezpečené TLS do Azure IoT Hub. Program bridge na
Raspberry Pi 5 je ukládá do databáze InfluxDB, ze které čte Grafana. Opačným směrem jdou
zprávy, kterými se testuje downlink.

<p align="center">
  <img src="docs/img/datovy_retezec.png" width="720" alt="Datový řetězec od uzlu po Grafanu">
</p>

<p align="center">
  <img src="docs/img/grafana_provoz.png" width="820" alt="Dashboard Grafany se stavem uzlu"><br>
  <sub>Stav uzlu v Grafaně.</sub>
</p>

## Prototyp a deska 2A

<table>
  <tr>
    <td width="50%"><img src="docs/img/prototyp.jpg" alt="Prototyp na vývojových modulech"></td>
    <td width="50%"><img src="docs/img/deska_2A_3d.png" alt="Deska 2A, 3D náhled"></td>
  </tr>
  <tr>
    <td align="center"><b>Prototyp</b><br>měří od září 2026</td>
    <td align="center"><b>Deska 2A</b><br>oživená v prosinci 2026</td>
  </tr>
</table>

| | prototyp | deska 2A |
|---|---|---|
| modul | Waveshare BG95-M3 Zero | BG95-M3 Mini PCIe |
| mikrokontrolér | Raspberry Pi Pico 2 WH | Raspberry Pi Pico 2 W |
| měření proudu | INA219, celý kit na 5 V | INA228, jen větev karty na 3,3 V |
| senzor prostředí | BME280 | BME280 |
| napájení | USB | článek 18650, nabíječka BQ24075 |
| firmware | 11.05e a 12.2 | 12.2 |

Deska má čtyři vrstvy a rozměr 100 × 100 mm. Schéma je i v [PDF](hw/faze2/schema_2A.pdf),
takže k prohlížení není potřeba KiCad.

<p align="center">
  <img src="docs/img/blokove_schema.png" width="720" alt="Blokové schéma desky 2A">
</p>

## Obsah repozitáře

| složka | obsah |
|---|---|
| [`fw/fw11/`](fw/fw11) | firmware 11.05e, popsaný v kapitole 3 práce |
| [`fw/fw12/`](fw/fw12) | firmware 12.2, kterým byla naměřena data v kapitole 4 |
| [`fw/secrets_example.py`](fw/secrets_example.py) | vzor souboru `secrets.py` s přístupem k IoT Hubu |
| [`hw/faze2/`](hw/faze2) | deska 2A v KiCadu 10 (schéma, layout, knihovny) a [soupiska](hw/faze2/soupiska_2A.csv) |
| [`rpi5/`](rpi5) | bridge z IoT Hubu do InfluxDB, dashboardy Grafany, denní kontrola |
| [`tools/build_fw/`](tools/build_fw) | build firmwaru s frozen modules v kontejneru Docker |
| [`grafy/`](grafy) | data a skripty MATLABu pro grafy v kapitole 4 |
| [`docs/img/`](docs/img) | obrázky pro tuto stránku |

## Jak začít

1. **Cloud a databáze.** Postup je v [`rpi5/SETUP.md`](rpi5/SETUP.md). Hesla a tokeny patří
   do `rpi5/.env`, vzor je v [`rpi5/.env.example`](rpi5/.env.example).
2. **Firmware.** Soubor `fw/secrets_example.py` zkopírovat jako `secrets.py` a v `config.py`
   nastavit APN a seznam sítí podle vlastní SIM karty. Build popisuje úvod skriptu
   [`tools/build_fw/build.sh`](tools/build_fw/build.sh).
3. **Deska.** Otevřít `hw/faze2/iot-hc.kicad_pro` v KiCadu 10, knihovny jsou součástí projektu.
4. **Grafy.** V MATLABu spustit některý ze skriptů `grafy/matlab/obr_4_*.m`.

## Stav projektu

- [x] prototyp na vývojových modulech a měření v sítích NB-IoT a Cat-M
- [x] návrh, výroba a oživení desky 2A
- [ ] režim nízké spotřeby pro provoz z baterie
- [ ] podrobné ověření desky 2A
- [ ] měření v terénu a v zahraničí

<details>
<summary><b>Co v repozitáři není</b></summary>

<br>

Repozitář je výběr z pracovního repozitáře. Chybí přihlašovací údaje, surová měření,
poloha a identifikátory SIM karty a buněk. Hodnoty buněk v příkladech a testovacích
vektorech jsou nahrazené smyšlenými. Komentáře v kódu odkazují na interní zadání
(`SPEC_…`, „pitfall“ s číslem), která zveřejněná nejsou.

</details>

## English summary

IoT Health Checker is a battery-powered NB-IoT / LTE-M node built around the Quectel BG95-M3
module and a Raspberry Pi Pico 2 W. It measures which PSM and eDRX timers a network really
grants, how long the network keeps the connection open after the last transmission
(the inactivity timer) and how much energy each phase of communication takes. Data goes
over MQTT to Azure IoT Hub and from there to InfluxDB and Grafana on a Raspberry Pi 5.

The repository holds the MicroPython firmware, the KiCad 10 design of the board with its bill
of materials, the cloud-to-database bridge, the Grafana dashboards and the data behind
the figures. Code comments are in English, the documentation is in Czech.

Master's thesis by Filip Tůma, Brno University of Technology, Faculty of Electrical
Engineering and Communication, 2026/27.
