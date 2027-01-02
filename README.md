# ESP OpenTherm Handler

ESP8266 firmware for monitoring and controlling an OpenTherm boiler. It includes a thermostat, a web interface and MQTT discovery for Home Assistant and Domoticz. It uses the [OpenTherm library](https://github.com/ihormelnyk/opentherm_library).

- [Installation and first-time setup](#installation)
- [Configuration and temperature sources](#configuration)
- [HTTP commands](#http-commands) and [MQTT controls](#mqtt-controls)
- [Troubleshooting](#troubleshooting) and [configuration backup](#backup-and-restore)
- [Home Assistant examples](#home-assistant-configuration)

> **Network safety:** The web interface and its control and maintenance endpoints do not require a login. Use the device only on a trusted network; do not expose it directly to the internet. The setup hotspot is open while it is active.

## Features

- Built-in thermostat with PID control, optional weather-dependent heating, holiday mode and frost protection.
- Boiler status and control through the web interface, HTTP and MQTT.
- MQTT discovery for Home Assistant and Domoticz.
- An optional local DS18B20 room sensor or MQTT temperature sources.

Home Assistant dashboard example:
![Home Assistant dashboard example](https://github.com/akamming/esp_domoticz_opentherm_handler/blob/master/ha%20dashboard%20example.png)
See the [example configuration](#home-assistant-configuration) below.

### WiFi RSSI Monitoring
- The device monitors the WiFi signal strength (RSSI) and publishes it as a sensor to MQTT for Home Assistant/Domoticz integration.
- RSSI is included in debug logs when debug logging is enabled and published to MQTT in dBm when it changes sufficiently.
- Helps in diagnosing WiFi connectivity issues.

The thermostat, settings, debug and directory pages show a warning if they cannot reach the device. It disappears when communication resumes; displayed values can be outdated while disconnected. Periodic checks pause when the page is hidden or its window has no focus and resume when it becomes active again.

### NTP Time Synchronization
- The device synchronizes time using NTP for timestamped log messages.
- The configured offset is UTC+1; daylight saving time is not adjusted automatically.
- NTP updates are performed only when WiFi is connected to avoid blocking.

### Debug logging
- The debug page fetches new log messages every second and appends them until the page is cleared or closed. The pause/play button stops and resumes fetching logs. The device retains recent messages in a memory buffer (2–12 KB, default 6 KB, configurable on the settings page; roughly 20 messages per KB for typical lines); the page reports messages missed when that buffer overflows and marks device restarts. Long messages are truncated identically for all outputs.
- Click the log or an Info, Sensors or Config JSON panel, or its copy button, to copy its contents to the clipboard. The page reports whether copying succeeded.
- The Info and Debug switches on the settings page, debug page and MQTT (`InfoToMQTT` and `DebugToMQTT`) control the same independent log levels globally, including serial and MQTT output. Errors are always logged. With both switches off, only errors are logged.
- Changes from the debug page or MQTT are saved after a short delay and persist across restarts. The debug page reports save errors; saving is retried automatically.
- Debug logging is off by default and can generate many messages and make the device unstable. MQTT messages are only sent while connected, and the debug page can miss messages if its buffer overflows. Previously created filesystem log files are not deleted automatically.

### OTA (Over-the-Air) Updates
- Firmware can be updated wirelessly via OTA without needing physical USB connection.
- Select the device IP or hostname as the OTA upload port. The OTA password in `platformio.ini` must match `OTA_PASSWORD` in the firmware.
- Firmware updates preserve the LittleFS filesystem; uploading a filesystem image replaces it.

### MQTT Reliability Improvements
- Uses PubSubClient for MQTT communication.
- Connection checks ensure MQTT functions only run when connected, preventing errors.
- Discovery publishing is batched, with up to five steps per loop iteration.
- Detailed logging for WiFi/MQTT connections, PID values, and sensor publishing.
- PubSubClient uses its default 15-second keep-alive interval.
- Subscriptions to temperature topics happen first during discovery.
- The MQTT packet buffer is 1,024 bytes, including the topic and protocol overhead. PubSubClient discards larger incoming packets without reporting them; keep external temperature and command messages within this limit.
- Oversized outgoing MQTT packets and failed discovery publishes are logged.
- After a broker reconnect, discovery, subscriptions and current states are sent again. Failed subscription attempts are logged and retried.

### Frost Protection
- When thermostat mode is off or in holiday mode, the controller can request heating below the frost-protection setpoint.
- With a configured MQTT room sensor, frost protection can use the last received value even after it becomes stale; before the first reading it uses an initial value.
- This depends on the available temperature readings, boiler and installation; it is not a substitute for independent frost protection.
- Uses PID control for gradual heating.

### PID Controller
- Implements a Proportional-Integral-Derivative (PID) controller for precise temperature regulation.
- Parameters KP, KI, KD can be adjusted via MQTT or web interface.
- PID is used in thermostat mode for maintaining setpoint temperature.
- The requested boiler-water setpoint is subject to configured minimum and maximum limits; actual boiler behavior depends on the boiler.

### Weather Dependent Mode
- Adjusts boiler setpoint based on outside temperature for energy efficiency.
- Uses a linear curve between BoilerTempAtPlus20 and BoilerTempAtMinus10.
- Curvature parameter allows non-linear adjustments.
- When operating without a room temperature, heating is disabled at or above SwitchHeatingOffAt.
- Reference Room Compensation adjusts setpoint if room temperature deviates from climate setpoint. Can be configured to work in one direction (only increase when room temp < setpoint) or bidirectional (also decrease when room temp > setpoint).
- The last MQTT outside temperature remains in use during WiFi or MQTT outages until it is one hour old. If it is unavailable or too old, a valid boiler outside-temperature reading is used. Weather control stops heating and cooling if neither source is available.
- If the room temperature is unavailable or too old, heat and auto modes use the weather curve without room compensation and request heating only below SwitchHeatingOffAt. Cooling and frost protection are unavailable during this fallback.
- OpenTherm activity and control details are available in the logs; debug logging can be verbose.

### Holiday Mode
- Disables normal thermostat control; frost protection remains subject to the limitations above.
- Prevents unnecessary heating during absences.
- Can be controlled via MQTT switch or web interface.

### MQTT Autodiscovery
- Automatically creates devices in Home Assistant and Domoticz via MQTT discovery topics.
- Includes sensors, switches, numbers, selects, and climate devices.
- No manual configuration needed in HA/Domoticz after initial setup.
- Discovery publishing is batched across loop iterations, with up to five steps per iteration.
- Devices include `availability_topic` for automatic online/offline detection in Home Assistant using MQTT will messages.

### Web Interface
- Built-in web UI accessible at device IP or mDNS hostname (http://domesphelper.local).
- Allows configuration of MQTT, boiler settings, PID parameters, etc.
- Supports uploading custom HTML/CSS/JS files to LittleFS filesystem.
- Provides real-time status and control of the boiler/thermostat.
- On the settings page, tap a numeric setting to open a dialog with minus and plus buttons. Temperatures, reference room compensation, KP and KD change by 0.5; KI changes by 0.001 below 0.01 and by 0.01 above it, without an upper button limit. More precise or out-of-range values can also be typed. Apply confirms the value; Cancel leaves it unchanged.
- Thermostat and hot-water controls take effect immediately. Either settings save button saves all configuration changes and restarts the device. MQTT details are initially collapsed when MQTT is disabled.
- The thermostat shows burner, central heating and hot-water activity, burner modulation, the heating-water setpoint and measured boiler temperature. Unavailable boiler readings are shown as `--`.
- The thermostat and settings headers show the device's WiFi signal strength, updated with the sensor status. The indicator uses the same signal thresholds and colors as the WiFi network selection dialog; in hotspot mode or when status is unavailable, no signal strength is shown.
- The thermostat and settings pages show the selected temperature sources and warn when a reading is unavailable, invalid or too old. For MQTT, the displayed age is time since the message was received, not necessarily when the sensor measured it. The warning starts after 15 minutes without a message; the controller itself still uses its existing one-hour timeout and can use an incorrect or stale value.
- On iPhone, add the thermostat page to the Home Screen to use it as a standalone web app. Internal navigation stays in the app; upload the current HTML files and `navigation.js` to enable this.
- Choose English or Dutch under **Settings → Language**, then use **Save and Restart**. The language is stored in `config.json` and defaults to English when absent. Translations are editable in `data/lang-en.json` and `data/lang-nl.json`: keys are the original English texts, and placeholders such as `{name}` must be retained. Raw device data and log messages are not translated.
- Every screen has tooltips: hover or keyboard focus on desktop; on touch devices tap the ⓘ icon (or the status icon or reading itself). This needs `tooltip.js`.
- Periodic updates on the thermostat, settings and debug pages pause while the tab is hidden or the window has no focus, and resume immediately when you return. This needs `polling.js`.
- The boiler's OpenTherm fault flags (data-ID 5) are shown as text on the settings page, and as a red warning on the thermostat page while the fault code is not 0. This needs `fault.js` and a matching firmware version.
- The manufacturer code is published to Home Assistant as `OemFaultcode`, next to `Faultcode`. For known Intergas display codes a short description is shown, assuming the boiler sends its display code over OpenTherm.
- Use the navigation menu at the top right for the thermostat, settings, debug and directory pages. The directory page can rename, delete and open files and links to the upload page; renaming never overwrites an existing file.

### Configuration Management
- Configuration stored in JSON format on LittleFS.
- A configuration copy can be downloaded via HTTP, but passwords are masked and must be supplied again when restoring it.
- Settings include MQTT credentials, PID parameters, boiler limits, etc.
- Firmware uploads preserve the filesystem; filesystem image uploads replace it, including the configuration.

### HTTP commands
The examples use `domesphelper.local`; use the device's IP address if mDNS is unavailable. The UI uses GET for status and immediate commands and POST for saving configuration. Treat control and maintenance requests as state-changing operations.

Controlling the thermostat and hot water:
- `GET /GetSensors` returns sensor and control status as JSON.
- `GET /command` controls the thermostat and hot water and returns the status as JSON:
    - HotWater=<on|off> will enable or disable hot water production
    - DHWTemperature=<desired temperature> will set the setpoint for the hot water temperature
    - climateMode=<off|heat|cool|auto> will set the thermostat mode
    - climateSetpoint=<desired temperature> will set the target temperature for thermostat mode
    - weatherDependentMode=<on|off> will enable or disable weather dependent heating
    - holidayMode=<on|off> will enable or disable holiday mode (frost protection only)
    - For example, `http://domesphelper.local/command?HotWater=on&DHWTemperature=60&climateMode=heat&climateSetpoint=20` enables hot water at 60 °C and sets the thermostat to heat at 20 °C.

Managing the device (also used by the UI):
- `GET /info`: technical device and connection information.
- `GET /getconfig`: configuration and runtime information; WiFi and MQTT passwords are masked.
- `POST /saveconfig`: submit a JSON configuration, save it and restart. Use the settings page for normal configuration; it sends the complete settings.
- `GET /removeconfig`: delete the configuration and restart if the file existed. Previously stored WiFi credentials may still be used.
- `GET /ResetWifiCredentials`: clear the WiFi credentials and restart, causing the open setup hotspot to appear if no connection is available.
- `GET /reset`: restart the device.

## MQTT controls
The following devices are created using MQTT autodiscovery in Domoticz and Home Assistant for thermostat and hot water control:
- A Climate device: Controls the thermostat mode and setpoint
- An EnableHotWater device: Set to ON if your heating system should produce warm water when needed
- A HotWater Setpoint device: (if supported by your boiler) The desired temperature of the hot water reserve in your heating system
- A Holiday Mode switch: Prevents heating when in thermostat mode (only frost protection)
- A Weather Dependent Mode switch: When in thermostat mode, decides whether to use the PID regulator or the Weather Dependent mode, where the boiler setpoint is derived from the outside temperature
- A Reset Device button: Triggers a device reboot (equivalent to HTTP /reset command)
- `RoomTemperatureAvailable` and `OutsideTemperatureAvailable` binary sensors: Indicate whether a source is available. For MQTT, this checks numeric payload syntax and receipt within 15 minutes, but cannot guarantee the original measurement time or accuracy. The controller's timeout remains one hour.
- Several sensors containing the state of the heating system
- WiFi RSSI sensor: Monitors signal strength in dBm
- Log sensor: Receives debug and info messages from the device
- IP Address sensor: Shows current device IP

The thermostat controls the boiler through its climate logic; available heating, cooling and hot-water functions also depend on boiler support.

## Installation

### Hardware
- Disconnect power before wiring. Connect an OpenTherm adapter to the Wemos D1 mini and the boiler, following the adapter and boiler instructions: http://ihormelnyk.com/opentherm_adapter. Consult a qualified installer if unsure.
- **Pin connections:**
  - OpenTherm adapter input: **GPIO 4 (D2)**; output: **GPIO 5 (D1)**.
  - Optional DS18B20 temperature sensor data: **GPIO 14 (D5)**.
- These are GPIO numbers, not D-pin numbers. To use different pins, modify the definitions in the firmware and rebuild; they cannot be changed through `config.json`.

### Firmware Upload (PlatformIO Recommended)

- Install [Visual Studio Code](https://code.visualstudio.com/)
- In VSCode, open the Extensions view (`Ctrl+Shift+X`), search for "PlatformIO IDE" and install it.
- Open this project folder in VSCode.
- Connect your Wemos D1 mini to your computer via USB.
- The **first time** you upload the firmware, use the COM port (USB connection):
    - Select the `d1_mini_serial` environment and the correct COM port in PlatformIO.
    - Click the "Upload" button in the PlatformIO toolbar, **or**
    - Open the VSCode terminal and run:
      ```
      pio run -e d1_mini_serial -t upload
      ```
- On a new device, upload the web interface too, before configuring WiFi:
  ```
  pio run -e d1_mini_serial -t uploadfs
  ```
  This replaces the entire filesystem. For a device already in use, follow the backup instructions in [Uploading GUI files](#uploading-gui-files-to-the-device) first.
- Continue with [First-time setup](#first-time-setup).
- For **subsequent updates**, you can use OTA (Over-the-Air) updates:
    - Edit `platformio.ini` if needed:
        - Set the correct IP address for OTA updates (`upload_port = <your_device_ip>`)
        - Ensure `upload_flags = --auth=<your_ota_password>` matches the password compiled into the firmware.
    - Select the `d1_mini_ota` environment and click the "Upload" button in the PlatformIO toolbar, **or**
    - Run:
      ```
      pio run -e d1_mini_ota -t upload
      ```
    - Make sure your device is connected to WiFi and reachable at the IP address you set.

**Updating the web interface:** Firmware updates often include changes to the files in the `data` folder. A firmware upload does not upload those files, so also upload the updated web interface when needed; see [Uploading GUI files to the device](#uploading-gui-files-to-the-device). Back up your configuration first if uploading a filesystem image.

**Supported hardware:**  
Only ESP8266-based devices are supported.  
If you use a different ESP8266 board (not Wemos D1 mini), you must change the `board` option in `platformio.ini` to match your hardware.  
See the official PlatformIO documentation for available board options:  
https://docs.platformio.org/en/latest/platforms/espressif8266.html#boards

For more information about configuring `platformio.ini`, see:  
https://docs.platformio.org/page/projectconf.html

## Uploading GUI files to the device

You can easily upload web interface files (HTML, CSS, JS, etc.) to your device using PlatformIO:

1. Place all files you want to upload in the `data` directory of your project.
2. In PlatformIO, use the **Upload File System Image** task (via the sidebar or via `Ctrl+Shift+P` > PlatformIO: Upload File System Image).
3. The image is uploaded via the selected environment: serial or OTA.

**Important:** Uploading a filesystem image replaces the existing LittleFS contents, including `config.json`. A normal firmware upload does not upload the `data` directory or overwrite the filesystem.

To preserve settings when replacing the filesystem, download [http://domesphelper.local/config.json](http://domesphelper.local/config.json) and save it as `data/config.json`. Both passwords in the download are masked: replace `*****` with the actual WiFi and MQTT passwords before uploading the image. Keep the file private and do not commit it.

Individual files can be uploaded via `/upload` and managed via `/dir` once `directory.html` and the other GUI files are installed. The upload page remains built into the firmware and is shown for missing pages, so it remains available before the GUI files are uploaded.

### First-time setup
1. If the device cannot connect to WiFi, it starts an open hotspot named `domesphelper`. Connect your phone or computer to it. The hotspot has no internet access; if prompted, choose to stay connected.
2. Open the captive portal or browse to http://192.168.4.1/settings.html. If the settings page is missing, use the built-in upload link to upload the web files from `data`, including HTML pages, stylesheets, scripts and both language files.
3. Under **WiFi**, enter your network name and password. The WiFi icon next to the SSID scans nearby 2.4 GHz networks; hidden networks can be entered manually. Scanning may briefly interrupt the hotspot connection.
4. Save the settings. The device restarts and attempts to connect.
5. Reconnect your phone or computer to your normal network and open http://domesphelper.local or the device's IP address.

While the hotspot is unused, the device retries WiFi; retries pause while a client is connected and resume 30 seconds after the last client disconnects. The hotspot stops when WiFi connects. The serial monitor uses 115200 baud; detailed retry, client and file-transfer messages require debug logging.

**Updating from older firmware:** WiFi credentials are now configured on the settings page. Upload the current web interface before updating the firmware so the WiFi fields are available. If you have already updated, the built-in `/upload` page is also available on the setup hotspot; use it to upload the current web files without replacing the configuration. Uploading a filesystem image instead replaces all files, including `config.json`.

## Configuration
After installation, open `http://domesphelper.local` or the device's IP address and select **Settings**. Configure the temperature sources and boiler settings for your installation. Enable MQTT if you want to use Home Assistant or Domoticz; MQTT is not required for local control.
  
### Temperature sources and MQTT
- For each temperature, enter the sensor's MQTT state topic or a Domoticz device IDX. An IDX makes the firmware listen to `domoticz/out`, which can be busy on large installations.
- Leave the room-temperature topic empty to use a connected DS18B20. Place it where heat from the ESP8266 will not distort the reading.
- Leave the outside-temperature topic empty to use a valid temperature reported by the boiler, if available. A recent MQTT outside temperature takes precedence; when it is unavailable or over an hour old, the firmware falls back to the boiler reading.
- Both topics may be empty; two non-empty topics must be different. A configured room MQTT topic does not automatically fall back to the local sensor.
- Publish only valid numeric temperature values. An invalid MQTT payload is reported in the interface and logs, but the existing controller can still interpret it as 0 °C or another incorrect value. The controller's sensor-failure behavior has not been changed.
- A retained MQTT reading can be old: the firmware starts its freshness timer when it receives the message, not when the sensor originally measured it.
- MQTT authentication: Enable if your broker requires username/password
- MQTT persistence: Retain messages for HA/Domoticz
- Debug logging: Enable debug logs for all outputs, including MQTT (off by default)
  - **Warning:** Enabling debug logging can make the application unstable due to the large number of log messages. It is only intended for debugging purposes and should not be used in normal operation.
- Info to MQTT: Enable info logs for all outputs, including MQTT

For a Domoticz sensor, one option is to configure the MQTT Client Gateway to publish **Index (with Retain)** and enter the resulting topic, for example `domoticz/out/123`, in the device settings. Configure the MQTT Auto Discovery Client Gateway as well for discovered controls, using the same broker settings. Replace `123` with your sensor's IDX.

### Boiler settings:
- MinBoilerTemp & MaxBoilerTemp: Limits for the requested boiler-water setpoint. The minimum cannot exceed the maximum.
- Minimum temp difference: Heating is requested when the calculated boiler setpoint exceeds the room temperature by more than this amount.
- Frost protection setpoint: When the thermostat is off or in holiday mode, the controller can request heating below this room temperature. See [Frost Protection](#frost-protection) for limitations.
- PID parameters: The defaults are 30 (KP), 0.01 (KI) and 2.5 (KD). Adjust them only if you know how to tune a [PID controller](https://en.wikipedia.org/wiki/Proportional%E2%80%93integral%E2%80%93derivative_controller).

### Weather dependent mode
(Weather-dependent mode requires a valid MQTT outside temperature or a boiler outside-temperature sensor supported by OpenTherm.)
- BoilerTempAtPlus20 and BoilerTempAtMinus10: Basic data for the boiler firing line
- Curvature:  Can curve the boiler firing line (basically meaning the boiler setpoint will go up earlier)
- SwitchHeatingOffAt: When no valid room temperature is available, disable heating at or above this outside temperature.
- Refroomcompensation: Can change the boiler setpoint if the reference room temperature is lower than the climate setpoint

### Climate settings:
- Climate Mode: Off, Heat, Cool, Auto
- Climate Setpoint: Target temperature for thermostat mode
- Weather Dependent Mode: Enable/disable weather-based setpoint adjustment
- Holiday Mode: Enable/disable holiday mode (frost protection only)

### Configuration File (config.json)
The configuration is stored in LittleFS. Normally, use the settings page rather than editing the file. The following example shows the configuration fields as input; replace the placeholders before use and keep credentials private. See [Backup and restore](#backup-and-restore) for the password-masking limitation.

```json
{
  "usemqtt": true,
  "usemqttauthentication": true,
  "mqttserver": "your_mqtt_server_ip",
  "mqttport": 1883,
  "mqttuser": "your_mqtt_username",
  "mqttpass": "your_mqtt_password",
  "wifissid": "your_wifi_ssid",
  "wifipass": "your_wifi_password",
  "mqttretained": true,
  "mqtttemptopic": "your_room_temperature_topic",
  "mqttoutsidetemptopic": "your_outside_temperature_topic",
  "debugtomqtt": false,
  "infotomqtt": true,
  "language": "en",
  "logBufferKB": 6,
  "climateMode": "off",
  "climateSetpoint": 20,
  "weatherDependentMode": false,
  "holidayMode": false,
  "MinBoilerTemp": 10,
  "MaxBoilerTemp": 50,
  "minimumTempDifference": 3,
  "FrostProtectionSetPoint": 6,
  "BoilerTempAtPlus20": 20,
  "BoilerTempAtMinus10": 50,
  "Curvature": "small",
  "SwitchHeatingOffAt": 19,
  "ReferenceRoomCompensation": 3,
  "BidirectionalReferenceRoomCompensation": false,
  "KP": 30,
  "KI": 0.01,
  "KD": 2.5
}
```

#### Field Descriptions:
- `usemqtt` (boolean): Enable/disable MQTT functionality
- `usemqttauthentication` (boolean): Enable/disable MQTT authentication
- `mqttserver` (string): MQTT broker IP address or hostname
- `mqttport` (integer): MQTT broker port (default: 1883)
- `mqttuser` (string): MQTT username (if authentication enabled)
- `mqttpass` (string): MQTT password (if authentication enabled; masked when shown)
- `wifissid` (string): WiFi network name
- `wifipass` (string): WiFi password (masked as `*****` when shown)
- `mqttretained` (boolean): Enable/disable retained MQTT messages
- `mqtttemptopic` (string): MQTT topic for room temperature sensor (leave empty to use the local DS18B20, if available)
- `mqttoutsidetemptopic` (string): MQTT topic for outside temperature sensor (leave empty to use the boiler-reported temperature, if available)
- `debugtomqtt` (boolean): Enable debug messages for all outputs (warning: can cause instability)
- `infotomqtt` (boolean): Enable info messages for all outputs
- `language` (string): Web interface language, `en` or `nl`.
- `logBufferKB` (integer): In-memory log buffer size in KB, from 2 to 12; default 6.
- `climateMode` (string): Thermostat mode ("off", "heat", "cool", "auto")
- `climateSetpoint` (number): Target temperature for thermostat mode
- `weatherDependentMode` (boolean): Enable/disable weather-dependent heating
- `holidayMode` (boolean): Enable/disable holiday mode (frost protection only)
- `MinBoilerTemp` (number): Minimum boiler temperature limit
- `MaxBoilerTemp` (number): Maximum boiler temperature limit
- `minimumTempDifference` (number): Minimum difference between boiler setpoint and room temperature for heating/cooling. Heating switches off immediately when the difference is no longer exceeded; cooling retains its 10-minute switch-off delay.
- `FrostProtectionSetPoint` (number): Temperature threshold for frost protection
- `BoilerTempAtPlus20` (number): Boiler temperature at +20°C outside temperature (for weather-dependent mode)
- `BoilerTempAtMinus10` (number): Boiler temperature at -10°C outside temperature (for weather-dependent mode)
- `Curvature` (string or integer): Heating curve adjustment: `none`, `small`, `medium`, `large`, or `extralarge`. The firmware saves the corresponding number (0, 10, 20, 30 or 40) and accepts either representation when reading.
- `SwitchHeatingOffAt` (number): When room temperature is unavailable, disable heating at or above this outside temperature.
- `ReferenceRoomCompensation` (number): Adjust setpoint if room temperature deviates from climate setpoint
- `BidirectionalReferenceRoomCompensation` (boolean): Also reduce the setpoint when the room is warmer than the climate setpoint.
- `KP` (number): PID proportional gain
- `KI` (number): PID integral gain
- `KD` (number): PID derivative gain


## Troubleshooting
- **WiFi Connection Issues**: Check the RSSI sensor in Home Assistant/Domoticz. If the signal is weak, improve coverage near the device. Connection losses are logged as errors. Automatic reconnection based on low RSSI is disabled in the current build; being connected does not mean the strongest mesh access point was selected.
- **MQTT Connection Problems**: Verify broker settings, credentials, and network connectivity. Check MQTT state in device info and the logs for subscription errors.
- **Boiler Not Responding**: Ensure the OpenTherm adapter is correctly connected to GPIO 4 and 5. Check the OpenTherm status in `/GetSensors` or the Sensors panel on the debug page.
- **OTA Upload Fails**: Ensure device is on same network, IP is correct in platformio.ini, and firewall allows connections.
- **Time Sync Issues**: Check NTP server accessibility and WiFi connection during sync attempts.
- **PID Tuning**: If temperature oscillates, review the installation and tune the PID parameters carefully. Debug logs show PID values but can be very verbose.
- **Weather Dependent Mode**: Check the configured MQTT outside-temperature topic or the OT Outside Temperature sensor.
- **MQTT Discovery Overload**: If the broker disconnects during discovery, check logs for batch publishing status. Discovery processes up to five steps per loop iteration.

## Backup and restore

### Backing up the config
- Open `http://domesphelper.local/config.json` and save the JSON in a safe location.
- Both the WiFi and MQTT passwords are masked as `*****`. The downloaded file is **not** a complete backup of the credentials; store those separately and securely.

### Restoring the config

- Before restoring, replace the masked WiFi and MQTT passwords with their actual values. Keep the file private and do not commit it.
- Upload `config.json` at `http://domesphelper.local/upload`, then restart the device.

## Home Assistant Configuration

After installing the device and enabling MQTT, add the MQTT integration in Home Assistant. Discovered entities can be used to build a dashboard like the example above. Entity IDs can differ between installations.

### Example: publish room temperature to MQTT

If the room sensor already publishes to MQTT, use its existing topic. Otherwise, adapt this automation: replace `sensor.room_temperature` with your entity and configure `heating/room_temperature` as the room-temperature topic on the device. The automation publishes only numeric values and refreshes the reading every five minutes, before the 15-minute availability warning. It does not retain readings: after a device restart, run the automation manually or wait for the next update. Use a topic without an old retained message.

```yaml
alias: Publish room temperature
trigger:
  - platform: state
    entity_id: sensor.room_temperature
  - platform: time_pattern
    minutes: "/5"
  - platform: homeassistant
    event: start
condition:
  - condition: template
    value_template: "{{ states('sensor.room_temperature') | is_number }}"
action:
  - service: mqtt.publish
    data:
      topic: heating/room_temperature
      payload: "{{ states('sensor.room_temperature') }}"
      retain: false
mode: single
```

### Example dashboard configuration

Adapt the entity IDs to those created in your Home Assistant installation. This example omits installation-specific entities shown in the screenshot.

```yaml
views:
  - title: C.V.
    path: c-v
    cards:
      - square: false
        type: grid
        columns: 1
        cards:
          - type: thermostat
            entity: climate.domesphelper_climate
            features:
              - type: climate-hvac-modes
                hvac_modes:
                  - 'off'
                  - heat
                  - cool
                  - auto
          - type: entities
            entities:
              - entity: light.domesphelper_weatherdependentmode
                name: Weersfhankelijk stoken
                icon: mdi:heat-wave
              - entity: light.domesphelper_holidaymode
                icon: mdi:account-group
                name: Vakantiemodus
              - entity: sensor.domesphelper_outside_temperature
                name: Buitentemperatuur
      - type: entities
        entities:
          - entity: sensor.domesphelper_boiler_setpoint_temperature
            icon: mdi:heat-wave
            name: CV warmtevraag
          - entity: binary_sensor.domesphelper_flameactive
          - entity: binary_sensor.domesphelper_hotwateractive
          - entity: binary_sensor.domesphelper_centralheatingactive
          - entity: binary_sensor.domesphelper_diagnosticactive
          - entity: binary_sensor.domesphelper_frostprotectionactive
          - entity: sensor.domesphelper_modulation
          - entity: binary_sensor.domesphelper_faultactive
          - entity: sensor.domesphelper_faultcode
        title: CV Sensoren
      - type: grid
        square: false
        columns: 1
        cards:
          - type: entities
            entities:
              - entity: number.domesphelper_minimumboilertemp
              - entity: number.domesphelper_maximumboilertemp
              - entity: number.domesphelper_minimumtempdifference
              - entity: number.domesphelper_frostprotectionsetpoint
            title: Generieke Boiler Instellingen
          - type: entities
            entities:
              - number.domesphelper_kp
              - number.domesphelper_ki
              - number.domesphelper_kd
            title: PID parameters
          - type: entities
            entities:
              - number.domesphelper_boilertempatplus20
              - number.domesphelper_boilertempatminus10
              - select.domesphelper_curvature
              - number.domesphelper_switchheatingoffat
              - number.domesphelper_referenceroomcompensation
            title: Weersafhankelijke Stooklijn
```

---

*This README was partially generated using AI.*


