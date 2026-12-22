# Bateriové IoT zařízení pro sběr dat ze sítí NB-IoT a Cat-M

Podklady k semestrální a diplomové práci, Bc. Filip Tůma, Ústav radioelektroniky,
FEKT VUT v Brně, 2026/27. Vedoucí práce prof. Ing. Roman Maršálek, Ph.D.

Zařízení měří, jaké hodnoty časovačů PSM a eDRX síť povolí a přidělí, jak dlouhý je
Inactivity timer a kolik energie stojí jednotlivé fáze komunikace. Data posílá přes
MQTT do Azure IoT Hub, odtud do InfluxDB a Grafany na Raspberry Pi 5.

**English summary:** battery-powered NB-IoT / LTE-M node (Quectel BG95-M3, Raspberry Pi
Pico 2 W) that measures which PSM and eDRX timers a network grants, its inactivity timer
and the energy of each communication phase. Code comments are in English.

## Obsah

| složka | obsah |
|---|---|
| `fw/fw11/` | firmware 11.05e, popsaný v kapitole 3 práce (MicroPython) |
| `fw/fw12/` | firmware 12.2, kterým byla naměřena data v kapitole 4 |
| `fw/secrets_example.py` | vzor souboru `secrets.py` s přístupem k IoT Hubu |
| `hw/faze2/` | deska 2A v KiCadu 10 (schéma, layout, knihovny) a soupiska `soupiska_2A.csv` |
| `rpi5/` | bridge z IoT Hubu do InfluxDB, dashboardy Grafany, denní kontrola, `SETUP.md` |
| `tools/build_fw/` | build firmwaru s frozen modules v kontejneru Docker |
| `grafy/` | data a skripty MATLABu pro grafy v kapitole 4 |

## Jak začít

1. **Cloud a databáze** podle `rpi5/SETUP.md`. Hesla a tokeny patří do `rpi5/.env`,
   vzor je v `rpi5/.env.example`.
2. **Firmware:** `fw/secrets_example.py` zkopírovat jako `secrets.py`, v `config.py`
   nastavit APN a seznam sítí podle vlastní SIM karty. Build popisuje úvod
   `tools/build_fw/build.sh`.
3. **Deska:** otevřít `hw/faze2/iot-hc.kicad_pro` v KiCadu 10. Knihovny jsou součástí
   projektu.
4. **Grafy:** v MATLABu spustit skript `grafy/matlab/obr_4_*.m`.

## Co v repozitáři není

Repozitář je výběr z pracovního repozitáře. Chybí přihlašovací údaje, surová měření,
poloha a identifikátory SIM karty a buněk. Hodnoty buněk v příkladech a testovacích
vektorech jsou nahrazené smyšlenými. Komentáře v kódu odkazují na interní zadání
(`SPEC_…`, „pitfall“ s číslem), která zveřejněná nejsou.
