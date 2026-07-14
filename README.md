# Vortice Matter Fan Example

Minimal ESP Matter Fan endpoint wired to the HRU Modbus prototype components.

## Layout

```text
main/app_main.cpp
  Matter node + Fan endpoint
  FanControl PercentSetting/FanMode -> hru_modbus_set_speed()
  hru_state snapshot -> FanControl PercentCurrent/FanMode

components/hru_core
  Shared HRU state model

components/hru_modbus
  Modbus owner task. This is still the mock implementation until the real MBUS port is added.
```

## Build

From an exported ESP-IDF + esp-matter shell:

```sh
cd /Users/maurik/Projects/VorticeMatterFan
export IDF_TOOLS_PATH=/users/matter/.espressif_v5.5
source /users/matter/esp/v5.5.1/esp-idf/export.sh
source /users/matter/.espressif_v5.5/esp-matter/export.sh
idf.py set-target esp32
idf.py build
idf.py flash monitor
```

In VS Code, open this folder directly and run `ESP-IDF: Build your project`.

## Next Porting Steps

1. Keep `main/app_main.cpp` as the Matter entry point.
2. Replace the mock polling/writes in `hru_modbus.c` with the real `vtxModbusProt`/`vtxMBusThread` logic.
3. Keep all UART/RS485 access inside `hru_modbus`.
4. Add optional Matter endpoints later for temperature, humidity, filter alarms, bypass and nofrost state.
