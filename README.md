# Bateriové IoT zařízení pro sběr dat ze sítí NB-IoT a Cat-M

Semestrální a diplomová práce · Fakulta elektrotechniky a komunikačních technologií VUT v Brně · 2026/27<br>
Pracovní název projektu: **IoT Health Checker**<br>
Autor: Bc. Filip Tůma · Vedoucí práce: prof. Ing. Roman Maršálek, Ph.D.

[![firmware 12.2](https://img.shields.io/badge/firmware-12.2-green)](fw/fw12)
[![MicroPython 1.28](https://img.shields.io/badge/build-MicroPython%201.28-2b2728)](tools/build_fw)
[![deska 2A v KiCadu 10](https://img.shields.io/badge/deska%202A-KiCad%2010-314cb0)](hw/faze2)
[![bridge z Azure IoT Hubu](https://img.shields.io/badge/bridge-Azure%20IoT%20Hub-0078d4)](rpi5/bridge)
[![dashboardy Grafany](https://img.shields.io/badge/dashboardy-Grafana-f46800)](rpi5)
[![grafy v MATLABu](https://img.shields.io/badge/grafy-MATLAB-b5472f)](grafy)

---

## Zadání

1. Navrhnout blokovou a obvodovou strukturu bateriového IoT zařízení s celulárním
   modulem podporujícím NB-IoT a Cat-M. Zařízení obsahuje subsystém nabíjení a regulace
   napájení s řízeným spínáním napájecích větví, celulární modul s integrovanou GNSS
   funkcí, mikrokontrolér, senzor fyzikálních veličin prostředí a obvod pro monitorování
   spotřeby energie.
2. Provést rešerši technologií NB-IoT a Cat-M se zaměřením na mechanismy úspory energie
   (PSM, eDRX), analýzu spotřeby v jednotlivých provozních stavech a návrh komunikačního
   rozhraní pro přenos dat na cloud vhodným aplikačním protokolem.
3. Realizovat funkční prototyp na vývojových modulech a otestovat parametry celulární
   sítě, konektivitu, sběr provozních a síťových dat a připojené periferie.
4. Vytvořit kompletní konstrukční podklady (schéma zapojení, návrh desky plošných spojů,
   rozložení a soupiska součástek).
5. Realizovat vlastní desku plošných spojů a měřením ověřit její činnost, tedy napájecí
   napětí, sekvenci při startu a spotřebu ve všech provozních stavech.
6. Implementovat firmware pro kompletní řízení zařízení včetně správy režimů nízké
   spotřeby a odesílání dat na cloud.
7. Ověřit funkčnost a spolehlivost testováním v reálném prostředí včetně end-to-end
   přenosu a analýzy nasbíraných dat.

> Semestrální práce řeší body 1 až 3.

---

## Popis

O časovačích úsporných režimů PSM a eDRX nerozhoduje zařízení, ale síť. Zařízení si o hodnotu
jen řekne a síť ji přidělí, upraví, nebo odmítne. Na tom, jaké hodnoty operátor povolí a jak
dlouho drží spojení po posledním přenosu (Inactivity timer), přitom závisí výdrž baterie.

IoT Health Checker je přenosné zařízení, které tyto parametry měří přímo v síti:

- přidělené hodnoty a povolené rozsahy PSM (T3412, T3324) a eDRX,
- jestli modul do PSM skutečně přejde, podle průběhu proudu,
- Inactivity timer,
- energii jednotlivých fází komunikace,
- stav sítě, tedy signál, latenci, překlad DNS a doručení zpráv z cloudu.

## Blokové schéma

<p align="center">
  <img src="docs/img/blokove_schema.png" width="760" alt="Blokové schéma zařízení"><br>
  <sub>Zařízení na desce 2A. Silnou čarou napájení, tenkou signály, modře měřená větev karty.</sub>
</p>

Data posílá zařízení přes MQTT zabezpečené TLS do Azure IoT Hub. Program bridge na Raspberry Pi 5
je ukládá do databáze InfluxDB, ze které čte Grafana.

<p align="center">
  <img src="docs/img/datovy_retezec.png" width="760" alt="Datový řetězec od uzlu po Grafanu">
</p>

---

## Fáze 1: prototyp

<img src="docs/img/prototyp.jpg" width="400" align="right" alt="Prototyp na vývojových modulech">

Prototyp z vývojových modulů na nepájivém poli měří od 3. 9. 2026. Ověřil měřicí metody
v reálné síti a naměřil data pro semestrální práci. Střídá čtyři kombinace operátora
a technologie, tedy NB-IoT a Cat-M ve dvou českých sítích.

Proud měří INA219 v napájení celého kitu. Modul ve spánku odebírá řádově mikroampéry, kit
ale i v PSM odebírá přibližně 17 mA. Prototyp proto pozná, kdy modul usnul, jeho
spotřebu ve spánku ale nezměří.

- firmware [`fw/fw11`](fw/fw11) (popis v kapitole 3) a [`fw/fw12`](fw/fw12) (data v kapitole 4)
- grafy a data [`grafy`](grafy)

<br clear="right"><br>

<p align="center">
  <img src="docs/img/proud_psm.png" width="720" alt="Průběh proudu při přechodu do PSM"><br>
  <sub>Odběr prototypu při přechodu do PSM. Po uvolnění spojení běží 30 s Active Time, potom modul usne.</sub>
</p>

## Fáze 2: deska 2A

<img src="docs/img/deska_2A.jpg" width="360" align="right" alt="Osazená deska 2A">

Čtyřvrstvá deska 100 × 100 mm s modulem BG95-M3 na kartě Mini PCIe a s článkem 18650. Větev
karty jde celou odpojit a INA228 v ní měří jen odběr karty, ne zbytku zařízení. Pro měření
v dalších větvích jsou na desce propojky.

První kus byl oživen v prosinci 2026 a od 26. 12. posílá data do cloudu.

- schéma [v PDF](hw/faze2/schema_2A.pdf), projekt pro KiCad 10 [`hw/faze2`](hw/faze2)
- [soupiska součástek](hw/faze2/soupiska_2A.csv)
- skripty, kterými byla deska oživena a změřena [`tools/bringup_2a`](tools/bringup_2a)

<br clear="right"><br>

## Fáze 3: testování

Prototyp zůstane na jednom místě jako kontrolní stanice, deska 2A bude měřit v terénu,
v dalších sítích a v zahraničí. Vybrané parametry se porovnají s ručním měřením na vývojové
desce s modulem BG77. Tato fáze proběhne v roce 2027 v rámci diplomové práce.

<p align="center">
  <img src="docs/img/grafana_provoz.png" width="820" alt="Dashboard Grafany se stavem uzlu"><br>
  <sub>Stav uzlu v Grafaně. Dashboardy jsou ve složce <a href="rpi5">rpi5</a>.</sub>
</p>

---

## Režimy měření

| režim | otázka | kdy běží | co dělá |
|:-:|---|---|---|
| **A** | Jak se síť chová teď? | každých 10 min | prostředí, signál, doba navázání TLS, energie cyklu; jednou za hodinu ping, DNS a test downlinku |
| **B** | Co síť přidělí na standardní požadavek a usne modul skutečně? | nejvýše jednou za 11 h na kombinaci | vyjedná PSM a eDRX, modul nechá usnout, ověří to podle proudu a změří energii probuzení |
| **C** | Jaký rozsah hodnot síť povoluje? | uvnitř režimu P | posílá krajní hodnoty časovačů a podle odpovědí hledá meze sítě |
| **P** | Jaký je profil sítě? | při prvním setkání s kombinací, potom po týdnu | pětkrát změří Inactivity timer a spustí režim C |
| **G** | Kde uzel je? | jednou denně nebo po změně místa | určí polohu přijímačem GNSS ve vlastním časovém okně |

Kombinací se rozumí operátor a technologie. Uzel kombinace střídá a každá má pevný časový
úsek, takže se měření postupně posouvá přes celý den.

## Součástky

| funkce | prototyp | deska 2A |
|---|---|---|
| mikrokontrolér | Raspberry Pi Pico 2 WH (RP2350) | Raspberry Pi Pico 2 W (RP2350) |
| celulární modul s GNSS | BG95-M3 na desce Waveshare BG95-M3 Zero | BG95-M3 na kartě Mini PCIe |
| měření proudu | INA219, bočník 0,1 Ω, celý kit na 5 V | INA228, bočník 30 mΩ, větev karty na 3,3 V |
| senzor prostředí | BME280 | BME280 na oddělené části desky |
| zdroj | USB | článek 18650, USB-C |
| nabíjení | není | BQ24075 |
| ochrana článku | není | DW01A, FS8205A, pojistka, ochrana proti přepólování AO3401A |
| měnič pro modul | TPS63020 na kitu | TPS63070 |
| spínání větví | není | 2× TPS22975 (karta, senzor) |
| probuzení modulu z PSM | PWRKEY | PERST# |

Úplná soupiska desky 2A je v souboru [`soupiska_2A.csv`](hw/faze2/soupiska_2A.csv).

---

## Obsah repozitáře

| složka | obsah |
|---|---|
| [`fw/fw11`](fw/fw11) | firmware 11.05e (MicroPython) |
| [`fw/fw12`](fw/fw12) | firmware 12.2 (MicroPython) |
| [`fw/secrets_example.py`](fw/secrets_example.py) | vzor přístupu k Azure IoT Hub |
| [`hw/faze2`](hw/faze2) | deska 2A, projekt v KiCadu, knihovny, schéma v PDF a soupiska |
| [`rpi5`](rpi5) | dashboardy Grafany, denní kontrola a postup instalace [`SETUP.md`](rpi5/SETUP.md) |
| [`rpi5/bridge`](rpi5/bridge) | program bridge z IoT Hubu do InfluxDB |
| [`tools/build_fw`](tools/build_fw) | build firmwaru v kontejneru Docker |
| [`tools/bringup_2a`](tools/bringup_2a) | skripty pro oživení a měření desky 2A |
| [`grafy`](grafy) | data a skripty MATLABu pro grafy v kapitole 4 |
| [`docs/img`](docs/img) | obrázky pro tuto stránku |

**Zprovoznění:** cloud a databáze podle [`rpi5/SETUP.md`](rpi5/SETUP.md). Pro firmware zkopírovat
`fw/secrets_example.py` jako `secrets.py` a v `config.py` nastavit APN a seznam sítí podle
vlastní SIM karty. Build popisuje úvod skriptu [`build.sh`](tools/build_fw/build.sh).

## Stav projektu

| bod zadání | stav (prosinec 2026) |
|---|---|
| 1. bloková a obvodová struktura | hotovo |
| 2. rešerše, spotřeba v provozních stavech, protokol | hotovo |
| 3. prototyp a parametry sítě | hotovo, prototyp měří dál |
| 4. konstrukční podklady | hotové schéma, deska a soupiska |
| 5. realizace desky a měření | deska je oživená, chybí podrobné ověření sekvence při startu a spotřeby |
| 6. firmware s režimy nízké spotřeby | firmware 12.2 běží na prototypu i na desce, chybí režim nízké spotřeby |
| 7. test v reálném prostředí | v roce 2027 |
