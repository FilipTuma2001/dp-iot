# RPi 5 – vizualizační stack (InfluxDB + Grafana + Azure bridge)

## 0. Předpoklady
- RPi OS aktualizované: `sudo apt update && sudo apt full-upgrade -y && sudo reboot`
- Docker: `curl -fsSL https://get.docker.com | sudo sh`
  poté `sudo usermod -aG docker $USER` a odhlásit/přihlásit.
- Ověření: `docker --version && docker compose version`

## 1. Přenos souborů na RPi
Z notebooku (PowerShell, ve složce s rpi5/):

    scp -r rpi5 user@rpi5.local:~/

`user@rpi5.local` nahraď svým uživatelem a adresou Raspberry Pi.

Aktualizace jednoho souboru (napr. po zmene bridge) — cela slozka se kopirovat nemusi:

    cd dp-iot
    scp rpi5\bridge\bridge.py rpi5\bridge\geo.py user@rpi5.local:~/rpi5/bridge/
    ssh user@rpi5.local "cd ~/rpi5 && docker compose up -d --build bridge"

## 2. Azure – jednorázová příprava
V portálu: IoT Hub → **Built-in endpoints**:
1. Do *Consumer Groups* přidej `rpi5bridge` (Save).
2. Zkopíruj **Event Hub compatible endpoint** connection string.

## 3. Konfigurace
    cd ~/rpi5
    cp .env.example .env
    nano .env        # doplň EVENTHUB_CONN_STR a zvol hesla/token

## 4. Spuštění
    docker compose up -d --build
    docker compose logs -f bridge     # sleduj příjem zpráv (Ctrl+C ukončí jen logy)

## 5. První přihlášení
- Grafana:  http://rpi5.local:3000  (admin / heslo z .env)
- InfluxDB: http://rpi5.local:8086  (admin / heslo z .env)

## 6. Napojení Grafany na InfluxDB (jednorázově)
Grafana → Connections → Data sources → Add → InfluxDB:
- Query language: **Flux**
- URL: `http://influxdb:8086`
- Organization: `dp`, Token: hodnota INFLUX_TOKEN z .env, Default bucket: `iot`
- Save & test → „datasource is working“

## 7. Ověření toku dat
Po spuštění uzlu v `docker compose logs -f bridge`
uvidíš řádky `OK bg95-pico-01 type=telemetry seq=...`.
V Grafaně: Explore → bucket `iot` → measurement `telemetry`.

## 8. Poloha měření (nepovinné, od FW 10.01)

Bridge doplňuje ke každému měření souřadnice. Zdroje jsou dva a **GNSS má
přednost**, protože je o dva řády přesnější:

| zdroj | přesnost | co stojí | tag `geo_src` |
|---|---|---|---|
| blok `gnss` z payloadu | metry | energii na zařízení (desítky mA) | `gnss` |
| `net.cellid` → Google Geolocation API | stovky m až km | **nic** | `cell_api` / `cell_cache` |

Druhá cesta je skoro zadarmo a hlavně **jde dopočítat zpětně**: `cellid` je
v InfluxDB od začátku měření, takže po zapnutí překladu dostaneš polohu
i ke všem starým bodům.

Zapnutí:

    nano ~/rpi5/.env        # doplň GOOGLE_GEOLOCATION_KEY (návod je v .env.example)
    cd ~/rpi5 && docker compose up -d bridge
    docker compose logs bridge | head -3    # musí říct "preklad CellID zapnuty"

Bez klíče bridge normálně běží, jen tuhle větev nepoužívá. **Cache je
perzistentní** (volume `geo-data`), takže statický uzel se stále stejnou
buňkou spotřebuje jednotky dotazů měsíčně, ne 144 denně — volný limit
10 000/měsíc je pak mimořádně pohodlný. V logu je vidět
`geo[api=N cache=M chyb=K]`; když `api` neroste, cache funguje.

## Struktura dat v InfluxDB
- measurement `telemetry` – zprávy type=telemetry (env.*, pwr.*, net.*, data.*, geo.*)
- measurement `snapshot`  – zprávy type=network_snapshot (psm.*, edrx.*, timers.*)
- measurement `range_probe` – body režimu C (požadováno → přiděleno, `clamp`)
- measurement `profile`   – souhrn režimu P (jeden řádek na PLMN × RAT)
- measurement `rat_switch` / `plmn_switch` – cena přepnutí technologie / operátora
- measurement `raw`       – ostatní jako JSON
- tagy: `device`, `fw`, `rat`, `plmn`, `oper`, `tech`, `band`, `geo_src`,
  `trigger` (metoda měření inactivity — hodnoty z pingu a z MQTT **nejsou
  srovnatelné**), `param`/`edge` (range_probe)

## Provoz
- Stack startuje sám po rebootu (restart: unless-stopped).
- Zastavení: `docker compose down` (data zůstanou ve volumes).
- Aktualizace bridge po úpravě bridge.py: `docker compose up -d --build bridge`
