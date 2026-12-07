# Home Energy System Repository

This repository contains the Raspberry Pi data collectors, ESP32 firmware, and Grafana dashboards used by the home energy system.

The Raspberry Pi runtime was inspected directly on **2026-12-05**. The verified host is `raspberrypi1` at `192.168.1.218`, and the production services run as `root`.

## System overview

```mermaid
flowchart LR
  subgraph SOLIS["Solis system"]
    ROOF["Roof PV"] --> SI["Solis inverter"]
    DC_BATT["Solis DC batteries"] <--> SI
    DC_BMS["ESP32 BLE_BMS_MARK2<br/>BLE BMS + CAN"] --> SI
    DC_BMS <--> DCP["Solis DC JBD batteries<br/>BLE telemetry"]
  end

  subgraph FENCE["Fence solar system"]
    FPV["Fence PV<br/>2.2 kW"] --> SAJ["SAJ inverter"]
    SAJ -->|Ethernet| WR802N["TP-Link TL-WR802N<br/>Ethernet to Wi-Fi bridge"]
  end

  subgraph AC["AC-side battery system"]
    AC_BATT["AC_Solax + AC_Growatt<br/>JBD batteries"] <-->|BLE| AC_ESP["AC-battery-monitor ESP32<br/>/api/bms"]
  end

  subgraph CHARGER["AC charger / GTI controller"]
    CT["Grid CT + voltage sensing"] --> CH_ESP["Production charger ESP32<br/>esp32/charger<br/>esp32-3B6098"]
    CH_ESP --> PSU["5 series PSUs<br/>AC battery charger"]
    CH_ESP --> GTI["Grid-tie inverter / GTI relay"]
  end

  PI["Raspberry Pi 1<br/>192.168.1.218<br/>runs root systemd services"]
  INFLUX[("InfluxDB<br/>database: power<br/>:8086")]
  GRAFANA["Grafana<br/>:3000"]
  ENERGY["Energy-state API<br/>/energy-state :80"]

  SI <-->|"Modbus RS485<br/>read_master2.py"| PI
  DC_BMS -->|"Modbus slave 5<br/>read_esp_slave5.py"| PI
  WR802N -->|"HTTP XML<br/>fence_solar_poll.py"| PI
  AC_ESP -->|"HTTP JSON<br/>read_ac_batteries.py"| PI
  CH_ESP -->|"CSV :8080<br/>read6.sh"| PI
  ENERGY -->|"Policy state every 10 s"| CH_ESP

  PI --> INFLUX
  INFLUX --> GRAFANA
  INFLUX --> ENERGY

  classDef hardware fill:#e8f1ff,stroke:#3973ac,stroke-width:2px,color:#1f2937;
  classDef esp fill:#e8fff0,stroke:#2f855a,stroke-width:2px,color:#1f2937;
  classDef service fill:#fff7dc,stroke:#c68a00,stroke-width:2px,color:#1f2937;
  classDef data fill:#f1e8ff,stroke:#7b4bb7,stroke-width:2px,color:#1f2937;
  class ROOF,SI,DC_BATT,FPV,SAJ,WR802N,AC_BATT,CT,PSU,GTI hardware;
  class DC_BMS,DCP,AC_ESP,CH_ESP esp;
  class PI,ENERGY,GRAFANA service;
  class INFLUX data;
```

Main data sinks:

- **InfluxDB 1.x**: `http://192.168.1.218:8086`, database `power`
- **Grafana**: `http://192.168.1.218:3000`
- **Energy-state API**: `http://192.168.1.218/energy-state`

## Verified Raspberry Pi services

All custom services below are enabled and were active at the time of inspection. There was no warning-level journal output during the preceding 30 minutes.

| systemd service | Process / deployed file | Purpose | Live status observed |
|---|---|---|---|
| `read_solis.service` | `/root/read_master2.py` | Poll Solis over Modbus, write Solis data, control Solis ToU/no-charge mode | Active; Solis measurements updating every about 2 s |
| `read-esp-slave5.service` | `/root/read_esp_slave5.py` | Read DC-battery BMS telemetry from Modbus slave 5 and write it to InfluxDB | Active; battery 1/2/3 data updating |
| `read_ac_batteries.service` | `/root/read_ac_batteries.py` | Poll AC-battery ESP32 JSON and write aggregate/per-pack BMS data | Active; two AC batteries connected |
| `read6.service` | `/root/read6.sh` | Poll the charger CSV endpoint and write charger/grid values; also attempts to poll an older inverter URL | Active, but parts of the CSV format are out of date |
| `fence_solar_poll.service` | `/root/fence_solar_poll.py` | Poll the second/fence solar inverter XML endpoint and write it to InfluxDB | Active; endpoint responding |
| `energy-state-server.service` | `/root/energy_state_server.py` | Read recent InfluxDB values and expose a small policy API for the charger | Active on TCP port 80 |
| `influxdb.service` | `/usr/bin/influxd` | Time-series database | Active on port 8086 |
| `grafana-server.service` | `/usr/share/grafana/bin/grafana` | Dashboards | Active on port 3000 |

The Pi starts these from systemd, not from the empty repository `cron` file. Root's crontab only contains Tailscale startup and a reboot every three days at 03:00.

### Confirmed USB connections

At inspection time:

- `read_master2.py` was open on `/dev/ttyACM0` through `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C66036416-if00`.
- `read_esp_slave5.py` was open on `/dev/ttyACM1` through `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5ACB030913-if00`.

The stable `/dev/serial/by-id/...` paths are the paths used by the deployed scripts and should be used when reconnecting or replacing adapters.

## Which code is actually in use

### 1. Solis inverter Modbus and low-battery/no-charge control — active

Repository source: `read_master2.py`

Deployed Pi copy: `/root/read_master2.py`

Service: `read_solis.service`

This is the production Solis controller. It:

- polls the Solis as Modbus slave 1 using FC04 input registers;
- reads input-register range `33050–33142` every 2 seconds;
- writes `solis_*` measurements to InfluxDB;
- syncs the Solis clock at script startup;
- changes Solis ToU state when battery protection is required;
- participates in the overnight cheap-charging state.

Important protection thresholds in the current code are:

- `BATTERY_OFF_ENTER_SOC = 16%`
- `BATTERY_OFF_EXIT_SOC = 18%`
- low-PV no-charge: PV below `100 W` and SOC at or below `15%`
- emergency charging override: SOC below `10%`
- ToU active window: now minus 2 minutes through now plus 12 hours
- post-entry hold: charge-current register set to `0.0 A` after 30 seconds

`BATTERY_OFF` is an inverter-control state name, not a physical shutdown. The script uses ToU register writes to prevent charging into the Solis/DC battery while allowing its stored energy to be used. See the detailed state description at the top of `read_master2.py` before changing register values.

Key measurements include:

- `solis_pv1_*`, `solis_pv2_*`, `solis_pv_total_power`
- `solis_grid_power`, `solis_grid_voltage`, `solis_grid_frequency`
- `solis_battery_voltage`, `solis_battery_current`, `solis_battery_soc`
- `solis_battery_power`, `solis_battery_direction_flag`
- `solis_inverter_active_power`, `solis_ac_output_power`, `solis_ac_input_power`
- `solis_battery_off_controller_state`

### 2. DC/Solis battery BMS data — active

Pi poller repository source: `read_esp_slave5.py`

Deployed Pi copy: `/root/read_esp_slave5.py`

Service: `read-esp-slave5.service`

The poller reads 80 FC03 holding registers from Modbus slave 5 every 8 seconds and writes the following to InfluxDB:

- `battery_1_*`
- `battery_2_*`
- `battery_3_*`
- per-battery voltage, current, power, SOC, MOS status, temperature and cell voltages
- aggregate and polling diagnostics

The repository firmware matching this register bridge is `BLE_BMS_MARK2/BLE_BMS_MARK2.ino`:

- Solis/DC-side JBD BLE batteries;
- enabled packs are `Growatt2` and `SP14S004P14S40A`;
- legacy `Growatt` slot is disabled;
- CAN sends Pylontech-style battery information to the Solis;
- RS485 Modbus slave ID 5 exposes holding registers 0–79;
- serial speed is 9600 baud.

The Pi proves that a slave-5 implementation is running. The exact flashed sketch cannot be proven from the RS485 interface alone, but `BLE_BMS_MARK2` is the current matching source and the expected firmware. `BLE_BMS_RS485`, `BLE_BMS`, and `WORKING_BMS_BLE*` are alternatives/earlier experiments.

### 3. AC battery BMS data — active

ESP32 firmware: `AC-battery-monitor/AC-battery-monitor.ino`

Pi poller: `read-ac-batteries.py` in the repository, deployed as `/root/read_ac_batteries.py`

Service: `read_ac_batteries.service`

The second ESP32 monitors:

- `AC_Solax`
- `AC_Growatt`

It exposes `/api/bms`; the confirmed active endpoint is `http://esp32-9ea89c/api/bms`. The Pi polls it every 2 seconds and writes:

- aggregate `ac_bms_*` measurements;
- `ac_bms_ac_solax_*` per-pack measurements;
- `ac_bms_ac_growatt_*` per-pack measurements;
- per-cell and reliability diagnostics.

At inspection, two batteries were connected and `ac_bms_valid=1`.

AC BMS signs:

- `ac_bms_power > 0`: charging;
- `ac_bms_power < 0`: discharging;
- `ac_bms_charge_power`: positive charging watts;
- `ac_bms_discharge_power`: positive discharging watts.

The reported aggregate voltage can be the sum of two pack voltages. Prefer the two per-pack voltage measurements for dashboard arithmetic unless this is fixed in firmware.

### 4. Charger and GTI controller — active firmware is `esp32/charger`

Production firmware: `esp32/charger/`

Inactive alternative: `esp32/charger2/`

The production charger firmware:

- measures grid import/export using `pcemon.cpp`;
- controls five PSUs through PWM;
- controls the charger relay and GTI interlock;
- uses battery voltage from ADC pin 39;
- exposes a status/configuration page on port 80;
- exposes the current CSV line at `http://esp32-3B6098:8080`;
- polls the Pi's energy-state endpoint every 10 seconds;
- handles the `00:00–06:00` cheap-charge mode.

The charger is interlocked so the charger and GTI should not operate together. `charger2` is retained for development/reference but is **not in production use**.

The Pi's active `read6.service` polls this charger endpoint once per second. The observed endpoint is responding with the charger CSV data.

### 5. Charger-to-Influx logger — active but partially obsolete

Repository source: `read6.sh`

Deployed Pi copy: `/root/read6.sh`

Service: `read6.service`

This service currently writes live charger measurements including:

- `batt_volts`
- `grid_power`
- `grid_voltage`
- `resistance`
- `charger_power`
- `gti_power`
- `hour`
- `gti_enabled`

However, `read6.sh` expects 14 comma-separated fields while the current `esp32/charger/pcwifi.cpp` CSV has 9 numeric fields plus `EOT`. Therefore the old PSU fields and `chargerPLimit` mapping are stale. The current live evidence agrees: `batt_volts`, `grid_power`, `charger_power`, and `gti_power` are fresh, while `chargerPLimit` has no current data.

`read6.sh` also attempts to poll `http://192.168.1.119/real_time_data.xml`. That source was not producing `inverter-power`, `inverter-voltage`, or `inverter-freq` at inspection. Use the dedicated fence-solar service instead for that inverter's live data, or update/remove this obsolete section of `read6.sh`.

### 6. Fence / second solar inverter — active

Repository source: `fence_solar_to_influx.py`

Deployed Pi copy/service name: `/root/fence_solar_poll.py`, `fence_solar_poll.service`

This is the separate **2.2 kW fence PV system using an SAJ inverter**. The inverter communicates over Ethernet to a **TP-Link TL-WR802N Ethernet-to-Wi-Fi adapter**, then the Raspberry Pi polls its XML endpoint.

The deployed poll interval is 5 seconds. The source polls:

`http://tl-wr802n/real_time_data.xml`

It writes `fence_solar_*` metrics and health values including:

- `fence_solar_ac_power`
- `fence_solar_pv_total_power`
- grid voltage/current/frequency
- energy today/total
- `fence_solar_online`
- `fence_solar_read_errors`
- `fence_solar_last_success_age_s`

The inverter is expected to disappear overnight because it has no local battery-backed operation. The poller is designed to record offline health without repeatedly writing stale power as fresh data.

### 7. Charger energy-state API — active

Repository source: `energy_state_server.py`

Deployed Pi copy: `/root/energy_state_server.py`

Service: `energy-state-server.service`

The server listens on all interfaces on port 80 and exposes:

- `/`
- `/energy-state`

It queries the last 30 seconds of Solis and AC-BMS values from InfluxDB. The charger consumes this endpoint to decide GTI/charger policy. A failed or incomplete dataset sets `ok=0`; AC charger permission therefore fails closed.

The live endpoint can be checked with:

```bash
curl http://192.168.1.218/energy-state
```

## Data flow and sign conventions

### Solis

- `solis_grid_power < 0`: grid import;
- `solis_grid_power > 0`: grid export;
- `solis_battery_power > 0`: Solis/DC battery charging;
- `solis_battery_power < 0`: Solis/DC battery discharging;
- `solis_inverter_active_power > 0`: Solis supplying AC power;
- `solis_inverter_active_power < 0`: AC power entering the Solis.

### Charger ESP32

- `grid_power < 0`: export;
- `grid_power > 0`: import;
- `charger_power`: measured charger power;
- `gti_power`: measured GTI power.

### AC BMS

- positive current/power: AC battery charging;
- negative current/power: AC battery discharging.

### Approximate house load

The repository's Grafana work uses the approximate AC-bus model:

```text
house load ≈ solis_inverter_active_power
           + fence_solar_ac_power
           - solis_grid_power
           - ac_bms_power
```

This is an estimate because AC BMS power is measured on the battery DC side and does not include charger/inverter losses.

### Overnight charger-efficiency analysis (December 2026)

A 14-day investigation used only the more accurate monitoring paths; it did **not** use the homemade ESP32 charger measurements `charger_power`, `gti_power`, `batt_volts`, or the ESP32 grid CT reading.

Inputs used:

- whole-property `solis_grid_power`;
- `solis_inverter_active_power`;
- `ac_bms_power`;
- `solis_battery_power` and `solis_battery_soc` for Solis charging/discharging;
- `solis_pv_total_power` and `fence_solar_ac_power` to confirm that PV was negligible.

The best settled overnight window was roughly `05:30–06:00`: PV was zero, the car had finished charging, the AC charger was tapering, and everyone was asleep. Across 13 complete nights, the inferred sleeping house/appliance load was typically:

- **250–300 W** excluding the Solis inverter standby contribution;
- approximately **340–390 W** of whole-property baseline consumption when the observed roughly 90 W Solis overnight AC input is included.

During the same charging period, the AC-grid/BMS relationship produced an estimated AC-side battery charging efficiency of approximately **80–85%**, with **82%** as the working value.

A controlled 10 A Solis grid-charge test measured approximately 463 W entering the DC battery from an incremental 542 W of Solis AC input after allowing for its baseline standby consumption. This gives an estimated Solis charging efficiency of approximately **84–86%**, with **85%** as the working value.

The corresponding round-trip estimates are:

```text
AC battery path:
  grid input                  1.000 kWh
  expected DC stored          0.800–0.850 kWh  (80–85% charging efficiency)
  estimated usable AC         0.680–0.790 kWh  (assuming roughly 85–93% GTI discharge efficiency)

Solis battery path:
  grid input                  1.000 kWh
  expected DC stored          0.840–0.860 kWh  (84–86% charging efficiency)
  estimated usable AC         about 0.770 kWh  (approximately 90–92% inverter discharge efficiency)
```

Round-trip efficiency is:

```text
usable AC returned / grid energy used
= charge efficiency × discharge efficiency
```

The AC-battery discharge side is currently the least certain measurement because the AC BMS reports DC-side discharge power and the GTI does not yet have an accurate AC-output sensor. Its round-trip range should therefore be treated as an estimate, not a calibration-grade result.

With an overnight tariff of 8p/kWh and a daytime tariff of 25p/kWh:

- AC-battery round trip at 72%: effective delivered cost is `8 / 0.72 = 11.1p/kWh`;
- Solis round trip at 77%: effective delivered cost is `8 / 0.77 = 10.4p/kWh`.

Both paths are financially beneficial when the stored energy displaces 25p/kWh grid consumption. Charging should be avoided when the batteries would remain full when useful PV becomes available, because that would displace free solar rather than peak-rate grid energy.

## Common Pi operations

Log in to the Pi and become root:

```bash
ssh osmc@192.168.1.218
sudo -i
```

Check all production services:

```bash
systemctl status \
  read_solis.service \
  read-esp-slave5.service \
  read_ac_batteries.service \
  read6.service \
  fence_solar_poll.service \
  energy-state-server.service \
  influxdb.service \
  grafana-server.service
```

Restart one service after updating its `/root` file:

```bash
systemctl restart read_solis.service
systemctl status read_solis.service
journalctl -u read_solis.service -n 100 --no-pager
```

Follow a service live:

```bash
journalctl -u read_solis.service -f
```

Check all custom services enabled at boot:

```bash
systemctl list-unit-files --type=service | grep -E \
  'read_solis|read-esp-slave5|read6|read_ac_batteries|fence_solar_poll|energy-state-server'
```

Check recent warnings/errors:

```bash
journalctl -u read_solis.service -u read-esp-slave5.service \
  -u read_ac_batteries.service -u read6.service \
  -u fence_solar_poll.service -u energy-state-server.service \
  --since '1 hour ago' -p warning..alert --no-pager
```

Check the serial adapters:

```bash
ls -l /dev/serial/by-id
lsof /dev/ttyACM0 /dev/ttyACM1
```

Check that a collector is writing fresh data:

```bash
influx -database power -precision RFC3339 \
  -execute 'SELECT LAST(value) FROM "solis_battery_soc"'
```

## Deployment and repository ownership

The running Python and shell programs are **copies in `/root`**, not scripts loaded directly from this repository. Updating Git alone does not update the Pi.

Before deploying, review the exact diff between the repository file and `/root`, copy it to the Pi, make a backup, syntax-check it, and restart only the affected service. A safe manual pattern is:

```bash
cp /root/read_master2.py /root/read_master2.py.bak-$(date +%Y%m%d-%H%M%S)
# Copy the reviewed repository version to /root/read_master2.py here.
python3 -m py_compile /root/read_master2.py
systemctl restart read_solis.service
journalctl -u read_solis.service -n 100 --no-pager
```

Known deployed-versus-repository configuration differences found on 2026-12-05:

- deployed `read_master2.py` uses the CH340 serial path ending `5C66036416`;
- repository `read_master2.py` currently contains the older FTDI path;
- deployed `read_esp_slave5.py` polls every 8 seconds while the repository copy currently says 4 seconds;
- deployed fence script is named `fence_solar_poll.py` and polls every 5 seconds; repository `fence_solar_to_influx.py` says 10 seconds;
- production services and firmware should be changed only after checking the corresponding live `/root` values and Pi hardware.

## Quick fault isolation

### Solis data stopped

1. Check `read_solis.service` and its journal.
2. Check `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C66036416-if00`.
3. Confirm the other serial poller is not trying to use the same adapter.
4. Check the last timestamp of `solis_battery_soc`.
5. Do not start `read_solis_python.py`, `read_master1.py`, or `read_pi_master.py` at the same time as `read_master2.py`; two masters on one serial interface cause collisions.

### DC battery data stopped

1. Check `read-esp-slave5.service`.
2. Verify `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5ACB030913-if00` exists.
3. Confirm the ESP32 Modbus slave bridge is powered and connected to BLE BMS devices.
4. Check the last timestamp of `battery_1_soc`, `battery_2_soc`, and `battery_3_soc`.
5. Inspect `ok_reads`, failure counts, and Modbus debug output before changing the Solis CAN logic.

### AC battery data stopped

1. Check `read_ac_batteries.service`.
2. Test `curl http://esp32-9ea89c/api/bms`.
3. Check `ac_bms_valid` and the ESP32's connected count.
4. Remember that a stale Influx panel is not proof that the Pi poller is down; inspect timestamps and the source tag.

### Charger measurements stopped

1. Test `curl --max-time 5 http://esp32-3B6098:8080`.
2. Check `read6.service`.
3. Check that the hostname resolves to the production `esp32/charger` device.
4. Verify the firmware was not accidentally reflashed with `charger2`.

### Fence solar data stopped

1. Check `fence_solar_poll.service`.
2. Test `curl http://tl-wr802n/real_time_data.xml`.
3. Check `fence_solar_online` and `fence_solar_last_success_age_s`.
4. At night, an offline source is expected.

## Components not used in the current production runtime

| Component | Status |
|---|---|
| `esp32/charger2/` | Not flashed/used; original `esp32/charger/` is production |
| `read_master1.py`, `read_pi_master.py` | Older combined Solis/slave-5 master; not run |
| `read_master3.py`, `read_master_backup.py` | Development/backup variants; not run |
| `read_solis_python.py`, `read_solis.sh` | Older alternative Solis pollers; not run |
| `read2.sh`, `read3.sh`, `read4.sh`, `read5.sh` on old deployments | Superseded by active services; repository `read6.sh` remains active |
| `BLE_BMS/`, `BLE_BMS_RS485/`, `WORKING_BMS_BLE*` | Earlier/alternative BMS firmware; not the preferred production source |
| `process_inv_data.sh`, `read_inverter.sh`, `update_pvoutput.sh` | Older shell pipelines/reporting; no corresponding active service found |
| `esp32/simpleRS485Solis/` | Test/diagnostic firmware; not the production Solis poller |

## Other repository directories

- `grafana/`: dashboard JSON exports. Start with `grafana/README.md`.
- `AC-battery-monitor/`: AC-side BLE BMS ESP32 firmware and its own README.
- `BLE_BMS_MARK2/`: expected current DC battery BLE/CAN/RS485 bridge firmware.
- `esp32/charger/`: production charger firmware and its README.
- `test_cheap_charging.py`: tests for `read_master2.py` cheap-rate logic.
- `memory.txt`: previous observations and operational notes; useful history, but current source and live systemd status take priority.

## Safety warning

This repository controls mains-connected relays, grid-tie hardware, battery charging, Solis ToU settings and multiple BMS interfaces. Validate CT polarity, serial direction, charge limits, GTI/charger interlocks and battery protection thresholds on the live hardware before deploying changes. Do not run simultaneous Modbus masters on the same RS485 bus.
