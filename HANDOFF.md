# Matter Fan Prototype Handoff

Data: 2026-07-09

## Stato

Il prototipo `matter_fan_example` compila, flasha ed e' stato provisionato via BLE.
Il pairing con Echo Matter e' riuscito e il device sembra funzionare correttamente.

Il progetto espone un endpoint Matter FanControl ed e' stato reso standalone in:

```text
/Users/maurik/Projects/VorticeMatterFan
```

I componenti HRU/Modbus sono copiati localmente:

- `components/hru_core`
- `components/hru_modbus`

## Ambiente Usato

ESP-IDF:

```sh
/users/matter/esp/v5.5.1/esp-idf
```

esp-matter:

```sh
/users/matter/.espressif_v5.5/esp-matter
```

Tools path:

```sh
/users/matter/.espressif_v5.5
```

Comandi shell consigliati:

```sh
cd /Users/maurik/Projects/VorticeMatterFan
export IDF_TOOLS_PATH=/users/matter/.espressif_v5.5
source /users/matter/esp/v5.5.1/esp-idf/export.sh
source /users/matter/.espressif_v5.5/esp-matter/export.sh
idf.py build
idf.py flash monitor
```

Per VS Code, aprire direttamente questa cartella:

```text
/Users/maurik/Projects/VorticeMatterFan
```

Non aprire solo la root `VorticeESP32` per questo prototipo, perche' la root ha ancora impostazioni VS Code legate a ESP-IDF 4.4.6.

## File Principali

- `CMakeLists.txt`: configurazione progetto Matter, path esp-matter, componenti HRU/Modbus.
- `main/app_main.cpp`: logica Matter FanControl e bridge verso `hru_modbus`.
- `sdkconfig.defaults`: default di build, BLE/NimBLE, flash 4 MB, partition table custom, HKDF.
- `sdkconfig`: configurazione attuale generata/usata.
- `partitions.csv`: layout flash Matter con due slot OTA da `0x1E0000`.
- `.vscode/settings.json`: configurazione locale VS Code per ESP-IDF 5.5.1 + esp-matter.
- `onboarding_qr_20202021_3840.png`: QR code di provisioning test.

## Provisioning

Sono ancora usati i parametri di test Matter:

```text
Setup passcode: 20202021
Discriminator: 3840
```

QR code:

```text
onboarding_qr_20202021_3840.png
```

Il firmware ha `CONFIG_ENABLE_TEST_SETUP_PARAMS=y`.
Per una build non prototipale bisognera' sostituire questi parametri con factory data/credenziali proprie.

## Problemi Risolti

1. `esp_matter` non trovato
   - Risolto puntando `ESP_MATTER_PATH` a `/users/matter/.espressif_v5.5/esp-matter`.

2. `gn` non trovato
   - Risolto caricando `esp-matter/export.sh` e configurando VS Code con il path CIPD di `gn`.

3. Link error `undefined reference to mbedtls_hkdf`
   - Risolto con `CONFIG_MBEDTLS_HKDF_C=y`.

4. Firmware troppo grande per partizione factory da 1 MB
   - Risolto con `partitions.csv` custom e flash size 4 MB.

5. Stack overflow nel task `hru_to_matter`
   - Causa: loop tra aggiornamento interno degli attributi FanControl e callback `PRE_UPDATE`.
   - Risolto ignorando gli update interni, cache dell'ultimo valore pubblicato e stack task aumentato a 8192.

6. Device non visibile in provisioning BLE
   - Causa: Bluetooth disabilitato.
   - Risolto abilitando BLE/NimBLE in `sdkconfig.defaults` e `sdkconfig`.

## Stato Funzionale Attuale

Il mapping e' ancora minimale:

- `PercentSetting` Matter viene convertito in speed HRU tramite `hru_state_matter_percent_to_speed`.
- `FanMode = Off` equivale a 0%.
- `FanMode != Off` viene trattato come 100%.
- `PercentCurrent`, `PercentSetting` e `FanMode` vengono aggiornati dal task periodico `hru_to_matter`.

## Backend MBUS/Modbus Reale

E' stato aggiunto un primo backend reale Modbus ASCII in `components/hru_modbus`, mantenendo la modalita' mock come fallback.

Default usati, presi dal vecchio firmware ESP32:

```text
UART port: 2
TX GPIO: 16
RX GPIO: 17
TXEN/RTS GPIO: 23
Baud: 19200
Protocollo: Modbus ASCII, address 1, LRC
```

Il backend legge per ora:

- stato principale da holding register 16399, 13 registri
- temperature da 8976, 4 registri
- bypass/nofrost/postheater/allarmi da 8981, 4 registri
- settings principali da 16401, 15 registri

La velocita' Matter continua a restare discreta. Il comando verso HRU scrive il registro 16400 con function 16, inviando il valore numerico `0..6`. La lettura resta compatibile sia con registri ASCII `'0'..'6'` sia con valori numerici.

Opzioni in `menuconfig`:

```text
Component config -> HRU Modbus -> Use real HRU Modbus ASCII backend
Component config -> HRU Modbus -> Fallback to mock state when real Modbus does not respond
```

Log utili al primo test reale:

```text
hru_modbus: Real Modbus ASCII backend on UART2 tx=16 rx=17 txen=23 baud=19200
hru_modbus: Real poll: speed=... temp_int=... bypass=... v5h=...
hru_modbus: Read status failed: ESP_ERR_TIMEOUT
hru_modbus: Real write speed: V...
```

Se il bus non risponde, con il fallback attivo il device Matter resta usabile ma i valori pubblicati sono mock per quel poll.

Per evitare transitori visibili in Apple Home mentre si trascina lo slider, i comandi `PercentSetting` vengono ora debounced per 600 ms: il firmware invia a Modbus solo l'ultimo valore discreto richiesto e continua a pubblicare verso Matter solo la speed confermata dal polling HRU. Le scritture `FanMode` diverse da Off non forzano piu' il 100%, perche' con Apple Home il valore reale arriva tramite `PercentSetting`.

La lettura modello usa `READ_REPORT_SLAVE_ID` (function `0x11`) come nel vecchio firmware. Gli step Matter normali sono calcolati usando solo `HRU_MSPEEDxx - 1`; le velocita' speciali, come Holiday/Away/Base, sono volutamente escluse per ora.

```text
Model 75/64:          V1..V3
Model 72/73/65:       V1..V4
Model 76/77:          V1..V5
Model 100/101:        V1..V4
Unknown fallback:     V1..V4, aligned with current 100/101 tests
```

La velocita' `HRU_MSPEEDxx` e' gestita come modalita' speciale Vacation/Vacanza, fuori dallo slider FanControl. Il firmware espone ancora un endpoint Matter On/Off come fallback: ON invia `HRU_MSPEEDxx`, OFF per ora torna a `V2`; piu' avanti OFF verra' collegato alla Base Speed del modello.

E' stato aggiunto anche un endpoint Matter Mode Select sperimentale con due modalita': `Auto` e `Vacanza`. `Vacanza` invia `HRU_MSPEEDxx`; `Auto` per ora torna a `V2`. Il polling HRU riallinea sia On/Off sia Mode Select alla velocita' reale rilevata.

## Pulsante Fisico di Servizio

E' stato aggiunto un pulsante di servizio configurabile da `menuconfig`:

```text
Vortice Matter Fan -> Service button GPIO
Vortice Matter Fan -> Service button active level
```

Default attuale: GPIO0, attivo basso, pensato per il tasto BOOT sulle dev board ESP32.

Comportamento:

- click breve: apre una Basic Commissioning Window Matter per 300 secondi via DNS-SD, utile per aggiungere una nuova fabric/ecosistema come Apple Home senza cancellare il device.
- pressione lunga: usa `app_reset_button_register()` di esp-matter e avvia il factory reset al rilascio.

## Patch Locale esp-matter

La copia locale di esp-matter in `/users/matter/.espressif_v5.5/esp-matter` contiene una patch minima per eliminare il log al boot:

```text
esp_matter_attribute: Could not create attribute, string length out of bound
```

Causa: nel data model legacy, `BasicInformation.UniqueId` e `BridgedDeviceBasicInformation.UniqueId` venivano creati usando `sizeof(config->unique_id)`, cioe` 33 byte incluso terminatore, mentre il limite Matter e` 32. La patch usa `strnlen(config->unique_id, sizeof(config->unique_id))`.

Patch salvata nel progetto:

```text
patches/esp-matter-legacy-unique-id-strnlen.patch
```

Se esp-matter viene reinstallato o aggiornato, riapplicarla con:

```sh
cd /users/matter/.espressif_v5.5/esp-matter
git apply /Users/maurik/Projects/VorticeMatterFan/patches/esp-matter-legacy-unique-id-strnlen.patch
```

Dopo averla applicata, ricompilare il progetto Matter.

La stessa copia locale contiene anche una patch di compatibilita' Home Assistant per il cluster `GeneralCommissioning`: il data model legacy non creava l'attributo `IsCommissioningWithoutPower` (`0x000C`), che HA legge durante il commissioning. La patch aggiunge `create_is_commissioning_without_power()`, lo inizializza a `false` insieme agli altri attributi interni del cluster, abilita sempre questo optional attribute nel provider `data_model_provider/clusters/general_commissioning/integration.cpp`, e modifica `GeneralCommissioningCluster.cpp` per rispondere `false` alla read di `IsCommissioningWithoutPower` invece di `UnsupportedAttribute`.

Patch salvata nel progetto:

```text
patches/esp-matter-legacy-general-commissioning-is-commissioning-without-power.patch
```

Se esp-matter viene reinstallato o aggiornato, riapplicarla con:

```sh
cd /users/matter/.espressif_v5.5/esp-matter
git apply /Users/maurik/Projects/VorticeMatterFan/patches/esp-matter-legacy-general-commissioning-is-commissioning-without-power.patch
```

Dopo averla applicata, ricompilare il progetto Matter.

## Prossimi Step Consigliati

1. Verificare da Echo/Alexa quali comandi arrivano realmente:
   - percentuale
   - on/off
   - modalita' fan

2. Raffinare il mapping FanControl:
   - velocita' reali Vortice/Modbus
   - eventuali step discreti
   - comportamento off/on

3. Leggere altri registri Modbus utili:
   - allarmi
   - stato filtro
   - temperature
   - umidita'
   - stato bypass/recuperatore, se disponibili

4. Valutare cluster Matter aggiuntivi:
   - TemperatureMeasurement
   - RelativeHumidityMeasurement
   - BooleanState o OperationalState per allarmi/stati
   - FilterMonitoring se adatto al device reale

5. Passare da credenziali test a factory data reali.

## Nota VS Code

La configurazione locale del prototipo include:

```json
"idf.espIdfPath": "/users/matter/esp/v5.5.1/esp-idf",
"idf.toolsPath": "/users/matter/.espressif_v5.5",
"idf.pythonBinPath": "/users/matter/.espressif_v5.5/python_env/idf5.5_py3.11_env/bin/python",
"ESP_MATTER_PATH": "/users/matter/.espressif_v5.5/esp-matter"
```

Il comando da usare in VS Code e':

```text
ESP-IDF: Build your project
```

aprendo direttamente la cartella `/Users/maurik/Projects/VorticeMatterFan`.
