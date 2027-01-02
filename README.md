Home Assistant Example:
![hadashboard](https://github.com/akamming/esp_domoticz_opentherm_handler/blob/master/ha%20dashboard%20example.png)
(see sample YAML on the bottom of this document)

> **⚠️ WARNING: the WiFi mechanism has changed.**
> WiFi (SSID and password) is now configured on the **settings page** of the device. Before updating the firmware, first upload the latest `settings.html` (see "Uploading GUI files to the device"); otherwise the old settings page does not contain the WiFi settings and you cannot configure WiFi afterwards.
> After the update, check the WiFi settings on the settings page and enter them if needed (see "First Time setup").
>
> **If you did not upload the new `settings.html` first and now cannot change the WiFi settings:** upload it afterwards using PlatformIO:
> - In VS Code: open the project, select the right environment (`d1_mini_ota`, or `d1_mini_serial` if the device is connected via USB), then open the PlatformIO sidebar > *Project Tasks* > the environment > *Platform* > **Upload Filesystem Image** (or press `Ctrl+Shift+P` > *PlatformIO: Upload File System Image*).
> - Or from a terminal:
>   - over the air: `pio run -e d1_mini_ota -t uploadfs`
>   - via USB: `pio run -e d1_mini_serial -t uploadfs`
>
> Note: uploading a filesystem image replaces the LittleFS contents, including `config.json`; see "Uploading GUI files to the device" on how to preserve your configuration. If the device cannot connect to WiFi it starts the open "domesphelper" hotspot, which you can use to reach the device (http://192.168.4.1) during this process.

## Functionality
Basically a HTTP and MQTT wrapper around https://github.com/ihormelnyk/opentherm_library:
- The firmware sets up a connection with the boiler
- The boiler can be controlled using the builtin thermostat mode via HTTP, MQTT or the builtin UI (http://domesphelper or http://IP_adress_of_device)
- Autodiscovery supported, so easy integration for Domoticz and/or Home Assistant
- Made to work perfectly for domoticz weather dependent heating plugin (https://github.com/akamming/Domoticz_Thermostate_Plugin), 
- The thermostat functionality is included in the firmware itself, See thermostat mode  

### WiFi RSSI Monitoring
- The device monitors the WiFi signal strength (RSSI) and publishes it as a sensor to MQTT for Home Assistant/Domoticz integration.
- RSSI is logged every loop iteration and updated periodically via MQTT with dBm unit.
- Helps in diagnosing WiFi connectivity issues.

The thermostat, settings, debug and directory pages show a warning if they cannot reach the device. It disappears when communication resumes; displayed values can be outdated while disconnected. Periodic checks pause when the page is hidden or its window has no focus and resume when it becomes active again.

### NTP Time Synchronization
- The device synchronizes time using NTP (Network Time Protocol) for accurate logging and scheduling.
- Time is updated periodically and used for timestamped debug/info messages.
- NTP updates are performed only when WiFi is connected to avoid blocking.

### Debug logging
- The debug page fetches new log messages every second and appends them until the page is cleared or closed. The pause/play button stops and resumes fetching logs. The device retains recent messages in a memory buffer (2–12 KB, default 6 KB, configurable on the settings page; roughly 20 messages per KB for typical lines); the page reports messages missed when that buffer overflows and marks device restarts. Long messages are truncated identically for all outputs.
- Click the log or an Info, Sensors or Config JSON panel, or its copy button, to copy its contents to the clipboard. The page reports whether copying succeeded.
- The Info and Debug switches on the settings page, debug page and MQTT (`InfoToMQTT` and `DebugToMQTT`) control the same independent log levels globally, including serial and MQTT output. Errors are always logged. With both switches off, only errors are logged.
- Changes from the debug page or MQTT are saved after a short delay and persist across restarts. The debug page reports save errors; saving is retried automatically.
- Debug logging is off by default and can generate many messages and make the device unstable. MQTT messages are only sent while connected, and the debug page can miss messages if its buffer overflows. Previously created filesystem log files are not deleted automatically.

### OTA (Over-the-Air) Updates
- Firmware can be updated wirelessly via OTA without needing physical USB connection.
- Configure the device IP and OTA password in `platformio.ini`. The password must match `OTA_PASSWORD` in the firmware.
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

### Frost Protection
- When thermostat mode is off or in holiday mode, heating activates if room temperature drops below the Frost Protection Setpoint.
- Prevents pipes from freezing by maintaining minimum temperature.
- Uses PID control for gradual heating.

### PID Controller
- Implements a Proportional-Integral-Derivative (PID) controller for precise temperature regulation.
- Parameters KP, KI, KD can be adjusted via MQTT or web interface.
- PID is used in thermostat mode for maintaining setpoint temperature.
- Includes safeguards to prevent overshooting min/max boiler temperatures.

### Weather Dependent Mode
- Adjusts boiler setpoint based on outside temperature for energy efficiency.
- Uses a linear curve between BoilerTempAtPlus20 and BoilerTempAtMinus10.
- Curvature parameter allows non-linear adjustments.
- When operating without a room temperature, heating is disabled at or above SwitchHeatingOffAt.
- Reference Room Compensation adjusts setpoint if room temperature deviates from climate setpoint. Can be configured to work in one direction (only increase when room temp < setpoint) or bidirectional (also decrease when room temp > setpoint).
- The last MQTT outside temperature remains in use during WiFi or MQTT outages until it is one hour old. If it is unavailable or too old, a valid boiler outside-temperature reading is used. Weather control stops heating and cooling if neither source is available.
- If the room temperature is unavailable or too old, heat and auto modes use the weather curve without room compensation and request heating only below SwitchHeatingOffAt. Cooling and frost protection are unavailable during this fallback.
- Each successful OpenTherm status update logs the heating status, boiler setpoint and temperatures to the serial monitor.

### Holiday Mode
- Disables thermostat control while maintaining frost protection.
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
- On iPhone, add the thermostat page to the Home Screen to use it as a standalone web app. Internal navigation stays in the app; upload the current HTML files and `navigation.js` to enable this.
- Choose English or Dutch under **Settings → Language**, then use **Save and Restart**. The language is stored in `config.json` and defaults to English when absent. Translations are editable in `data/lang-en.json` and `data/lang-nl.json`: keys are the original English texts, and placeholders such as `{name}` must be retained. Raw device data and log messages are not translated.
- Every screen has tooltips: hover or keyboard focus on desktop; on touch devices tap the ⓘ icon (or the status icon or reading itself). This needs `tooltip.js`.
- Periodic updates on the thermostat, settings and debug pages pause while the tab is hidden or the window has no focus, and resume immediately when you return. This needs `polling.js`.
- The boiler's OpenTherm fault flags (data-ID 5) are shown as text on the settings page, and as a red warning on the thermostat page while the fault code is not 0. This needs `fault.js` and a matching firmware version.
- The manufacturer code is published to Home Assistant as `OemFaultcode`, next to `Faultcode`. For known Intergas display codes a short description is shown, assuming the boiler sends its display code over OpenTherm.
- Use the navigation menu at the top right for the thermostat, settings, debug and directory pages. The directory page can rename, delete and open files and links to the upload page; renaming never overwrites an existing file.

### Configuration Management
- Configuration stored in JSON format on LittleFS.
- Can be backed up/downloaded via HTTP API.
- Settings include MQTT credentials, PID parameters, boiler limits, etc.
- Firmware uploads preserve the filesystem; filesystem image uploads replace it, including the configuration.

### Supported HTTP commands:
Controlling the thermostat and hot water:
- http://domesphelper/GetSensors will return a JSON formatted status of all sensors
- http://domesphelper/command allows you to control the thermostat and hot water (response also gives JSON formatted status of all sensors):
    - HotWater=<on|off> will enable or disable hot water production
    - DHWTemperature=<desired temperature> will set the setpoint for the hot water temperature
    - climateMode=<off|heat|cool|auto> will set the thermostat mode
    - climateSetpoint=<desired temperature> will set the target temperature for thermostat mode
    - weatherDependentMode=<on|off> will enable or disable weather dependent heating
    - holidayMode=<on|off> will enable or disable holiday mode (frost protection only)
    - e.g. http://domesphelper/command?HotWater=on&DHWTemperature=60&climateMode=heat&climateSetpoint=20 will enable hot water at 60°C and set thermostat to heat mode with setpoint 20°C

Managing the device (are used by the UI):
- http://domesphelper/info gives a lot of technical info on the device
- http://domesphelper/getconfig retrieves the configuration file (e.g. with MQTT settings)
- http://domesphelper/saveconfig stores the configuration file (e.g. with MQTT settings) and reboot
- http://domesphelper/removeconfig deletes the config
- http://domesphelper/ResetWifiCredentials will clear wifi credentials and reboots the device, making the "domesphelper" hotspot appear so you can enter new WIFI connection settings
- http://domesphelper/reset reboots the device

## support MQTT commands
The following devices are created using MQTT autodiscovery in Domoticz and Home Assistant for thermostat and hot water control:
- A Climate device: Controls the thermostat mode and setpoint
- An EnableHotWater device: Set to ON if your heating system should produce warm water when needed
- A HotWater Setpoint device: (if supported by your boiler) The desired temperature of the hot water reserve in your heating system
- A Holiday Mode switch: Prevents heating when in thermostat mode (only frost protection)
- A Weather Dependent Mode switch: When in thermostat mode, decides whether to use the PID regulator or the Weather Dependent mode, where the boiler setpoint is derived from the outside temperature
- A Reset Device button: Triggers a device reboot (equivalent to HTTP /reset command)
- Several sensors containing the state of the heating system
- WiFi RSSI sensor: Monitors signal strength in dBm
- Log sensor: Receives debug and info messages from the device
- IP Address sensor: Shows current device IP

### Thermostat mode
The device operates primarily in thermostat mode for controlling the boiler and hot water. Direct boiler commands have been removed to ensure safe and efficient operation through the thermostat logic.

Additional devices:
- A Climate setpoint Device (main control for thermostat mode)
- An EnableHotWater device and HotWater Setpoint device for hot water control
- A Holiday Mode switch: Prevents heating when in thermostat mode (only frost protection)
- A Weather Dependent Mode switch: When in thermostat mode, decides whether to use the PID regulator or the Weather Dependent mode, where the boiler setpoint is derived from the outside temperature
- A Reset Device button: Triggers a device reboot

Thermostat mode includes:
- PID-based temperature control for precise regulation
- Frost protection when thermostat is off
- Weather dependent heating based on outside temperature
- Holiday mode for absence periods
- Automatic switching between heating/cooling/auto modes
- Hot water production control 

## Installation

### Hardware
- Connect your OpenTherm adapter to the Wemos D1 mini and the boiler, according to http://ihormelnyk.com/opentherm_adapter.
- **Pin connections:**
  - OpenTherm adapter: Connect to **pins 4 and 5** on the Wemos D1 mini
  - Temperature sensor (DS18B20): Connect to **pin 14** on the Wemos D1 mini
- **Note:** If you need to use different pins, you must modify the pin definitions in the code before uploading the sketch.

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
- After the initial upload, the device will connect to WiFi (see "First Time setup" below).
- For **subsequent updates**, you can use OTA (Over-the-Air) updates:
    - Edit `platformio.ini` if needed:
        - Set the correct IP address for OTA updates (`upload_port = <your_device_ip>`)
        - Set the OTA password if you use one (`upload_flags = --auth=<your_ota_password>`)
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
To preserve your configuration, download [http://domesphelper.local/config.json](http://domesphelper.local/config.json), save it in the project's `data` directory, and replace both the masked MQTT and WiFi passwords with their actual values before uploading the image. Keep the resulting file private and do not commit it.

Individual files can be uploaded via `/upload` and managed via `/dir` once `directory.html` and the other GUI files are installed. The upload page remains built into the firmware and is shown for missing pages, so it remains available before the GUI files are uploaded.

### First Time setup
For connecting to wifi:
- if the device cannot connect to wifi it starts an open hotspot called "domesphelper"
- the device retries WiFi while the hotspot is unused; retries pause while a client is connected so setup is not interrupted
- after the last client disconnects, retries resume after 30 seconds; the hotspot stops when WiFi connects
- on your laptop/PC: connect to that hotspot; the captive portal opens the settings page (or browse to http://192.168.4.1/settings.html)
- if the settings page is missing, use the upload link shown by the captive portal to upload the GUI files
- the hotspot has no internet access; if prompted, choose to stay connected
- the serial monitor at 115200 baud reports WiFi retries, hotspot clients, the reason for stopping the hotspot, and file transfer sizes
- enter the SSID and password of your WiFi network under "WiFi" and save; the device reboots and connects
- use the WiFi icon next to SSID to scan for nearby 2.4 GHz networks and select an SSID; the list shows colored signal bars, signal strength in dBm, and security for the strongest access point per SSID. Hidden networks can still be entered manually.
- scanning may briefly interrupt the hotspot connection; reconnect and scan again if necessary
- After the ESP is connected, connect to your normal Wifi Access Point again 
- Enter http://domesphelper.local, http://domesphelper or http://domesphelper.home  (whatever your local domain is in your network) in your browser to connect to the device. 
- Optional (if you didn't use the OTA FS uploader): the built-in upload page appears when the GUI is missing. Upload the web interface files from `data`, including both language files, scripts, stylesheets and HTML pages.

## Configuration
(After you've complete the installation, see above): 
- Enter http://domesphelper.local, http://domesphelper or http://domesphelper.home  (whatever your local domain is in your network) in your browser  
- See below for an explanation of the settings (make sure you configure the MQTT settings and a MQTT temperature topic if you want to be able to control the thermostat from domoticz and/or home assistant)
- you can also use this page to control the boiler or thermostat directly 
  
### MQTT settings 
- MQTT should be switched on
- MQTT temperature topics: should be either 
  - the MQTT State topic of your temperature sensor 
  - The IDX of your domoticz device (it will listen to domoticz/out. Note, this is not recommended, cause the device than has to check every domoticz device update on if it's the temperature sensor, which will make the device very slow if domoticz has many device updates!)
  - leave empty (for reference room temp it will use the internal dallastemperature sensor connected to the device, so the DS18B20 pin should be configured correctly. This is also not recommended, cause the temperature of the ESP influences the temperature sensor. For outside temperature it will use the outside temperature as reported by the boiler (if a outside temp sensor is attached))
- Publish only valid numeric temperature values: invalid payloads such as `unavailable` can be interpreted as 0 °C.
- MQTT authentication: Enable if your broker requires username/password
- MQTT persistence: Retain messages for HA/Domoticz
- Debug logging: Enable debug logs for all outputs, including MQTT (off by default)
  - **Warning:** Enabling debug logging can make the application unstable due to the large number of log messages. It is only intended for debugging purposes and should not be used in normal operation.
- Info to MQTT: Enable info logs for all outputs, including MQTT

About the mqtt temperature topic: If you want to use a domoticz sensor to be used, there are several options available, but this is the best way to do it:
- Install Mosquitto (or another MQTT broker) of you did not yet install a MQTT broker
- Setup both the "MQTT Client gateway with LAN interface" and the "MQTT Auto Discovery Client Gateway" in domoticz (only if these aren't configured yet) and for bth: Set the Adress, port (and optionally username/password) to match your MQTT server settings.   
- Set the Publish Topic setting for the MQTT Client Gateway  to "Index (with Retain)". 
- In the settings of this ESP firmware: Set the MQTT switch to on, and the MQTT temperature Topics to "domoticz/out/idx_of_your_temp_sensor

### Boiler settings:
- MinBoilerTemp & MaxBoilerTemp: The thermostat will limit the setpoint for the boiler between these 2 values
- MiminumTemp difference: Heating will only be switched on if the boiler setpoint if this amount above the reference room temperature
- Frostprotection setpoint: If thermostat switched off, heating will still be on if reference termperature below this point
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
The device configuration is stored in a JSON file on the LittleFS filesystem. You can backup and restore this file via the web interface or HTTP API. Below is a sample configuration with all available options:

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
  "inpin": 4,
  "outpin": 5,
  "temppin": 14,
  "climateMode": "heat",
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
- `mqttpass` (string): MQTT password (if authentication enabled)
- `wifissid` (string): WiFi network name
- `wifipass` (string): WiFi password (masked as `*****` when shown)
- `mqttretained` (boolean): Enable/disable retained MQTT messages
- `mqtttemptopic` (string): MQTT topic for room temperature sensor (leave empty to use the local DS18B20, if available)
- `mqttoutsidetemptopic` (string): MQTT topic for outside temperature sensor (leave empty to use the boiler-reported temperature, if available)
- `debugtomqtt` (boolean): Enable debug messages for all outputs (warning: can cause instability)
- `infotomqtt` (boolean): Enable info messages for all outputs
- `inpin` (integer): OpenTherm input pin (default: 4, not configurable in current firmware)
- `outpin` (integer): OpenTherm output pin (default: 5, not configurable in current firmware)
- `temppin` (integer): DS18B20 temperature sensor pin (default: 14, not configurable in current firmware)
- `climateMode` (string): Thermostat mode ("off", "heat", "cool", "auto")
- `climateSetpoint` (integer): Target temperature for thermostat mode
- `weatherDependentMode` (boolean): Enable/disable weather-dependent heating
- `holidayMode` (boolean): Enable/disable holiday mode (frost protection only)
- `MinBoilerTemp` (integer): Minimum boiler temperature limit
- `MaxBoilerTemp` (integer): Maximum boiler temperature limit
- `minimumTempDifference` (integer): Minimum difference between boiler setpoint and room temperature for heating/cooling. Heating switches off immediately when the difference is no longer exceeded; cooling retains its 10-minute switch-off delay.
- `FrostProtectionSetPoint` (integer): Temperature threshold for frost protection
- `BoilerTempAtPlus20` (integer): Boiler temperature at +20°C outside temperature (for weather-dependent mode)
- `BoilerTempAtMinus10` (integer): Boiler temperature at -10°C outside temperature (for weather-dependent mode)
- `Curvature` (string): Heating curve adjustment: `none`, `small`, `medium`, `large`, or `extralarge`. The firmware currently saves this as a number but reads a string, so a saved selection resets to `small` after restart.
- `SwitchHeatingOffAt` (integer): When room temperature is unavailable, disable heating at or above this outside temperature.
- `ReferenceRoomCompensation` (integer): Adjust setpoint if room temperature deviates from climate setpoint
- `BidirectionalReferenceRoomCompensation` (boolean): Also reduce the setpoint when the room is warmer than the climate setpoint.
- `KP` (integer): PID proportional gain
- `KI` (float): PID integral gain
- `KD` (float): PID derivative gain


## Troubleshooting
- **WiFi Connection Issues**: Check RSSI sensor in HA/Domoticz. If low, move device closer to router or use WiFi extender. Connection losses are logged as Info messages.
- **MQTT Connection Problems**: Verify broker settings, credentials, and network connectivity. Check MQTT state in device info. After a reconnect, temperature and command subscriptions may not be restored until the next discovery cycle; restart the device to restore them sooner.
- **Boiler Not Responding**: Ensure OpenTherm adapter is correctly connected to pins 4 and 5. Check OpenTherm status in device info.
- **OTA Upload Fails**: Ensure device is on same network, IP is correct in platformio.ini, and firewall allows connections.
- **Time Sync Issues**: Check NTP server accessibility and WiFi connection during sync attempts.
- **PID Tuning**: If temperature oscillates, adjust KI down or KD up. Monitor logs for PID values on every heartbeat.
- **Weather Dependent Mode**: Check the configured MQTT outside-temperature topic or the OT Outside Temperature sensor.
- **MQTT Discovery Overload**: If the broker disconnects during discovery, check logs for batch publishing status. Discovery processes up to five steps per loop iteration.

## Backup/Restore config

### Backing up the config
- Using a browser, navigate to http://domesphelper/config.json. 
- Copy and past the json and store it on a save position
- Alternatively you could write a script which does a curl or a wget command to get http://domesphelper/config.json
- Both the WiFi and MQTT passwords are masked as `*****` in the downloaded file.

### Restoring the config

- Before restoring, replace the masked WiFi and MQTT passwords with their actual values. Keep the file private and do not commit it.
- Upload the saved config.json file on http://domesphelper/upload, then restart the device.

## Home Assistant Configuration

You can make a very nice  heating control dashboard (see  example on top of this readme) like this when using home assistant:

### Howto
- Install the device and connect to MQTT as described above under Installation
- In Home Assistant:
  - add the MQTT integration
  - make sure your room temperature is available in MQTT, e.g. by using the automation below (paragraph sample Automation to export temperature to MQTT), but if the sensor is already on mqtt, you can ofcourse use it's native topic  
- Configure your dashboard using the dashboard editor (see sample YAML below for the dashboard on top of this page)
- ofcourse make sure in the settings of this firmware that the MQTT topic is the same as the one as your automation exports the room temperature to.. 

#### sample Automation to export temperature to MQTT

```
alias: <<name of your automation>>
description: >-
  <<description of your automation>> 
triggers:
  - trigger: state
    entity_id:
      - sensor.<<name of your room temperature sensor>>
conditions:
  - condition: template
    value_template: >-
      {{ states('<< name of your temperature sensor>>') not in ['unavailable', 'unknown', 'none'] }}
actions:
  - action: mqtt.publish
    metadata: {}
    data:
      topic: <<the topic you want to use for exporting the temperature>>
      payload: >-
        { "value": "{{states("sensor.<<name of your temperature sensor>>") }}" }
mode: single
```

#### Home Assistant Sample Dashboard Configuration YAML

```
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
              - entity: >-
                  switch.werkkast_vloerverwarming_werkkast_vloerverwarming_switch
              - entity: sensor.domesphelper_outside_temperature
                name: Buitentemperatuur
      - type: entities
        entities:
          - entity: sensor.garage_pir_garage_garage_pir_garage_temperature_air
          - entity: climate.domesphelper_boiler_setpoint
            icon: mdi:heat-wave
            name: CV warmtevraag
          - entity: binary_sensor.domesphelper_flameactive
          - entity: binary_sensor.domesphelper_hotwateractive
          - entity: binary_sensor.domesphelper_centralheatingactive
          - entity: binary_sensor.domesphelper_diagnosticactive
          - entity: binary_sensor.domesphelper_frostprotectionactive
          - entity: sensor.domesphelper_modulation
          - entity: schedule.cv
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


