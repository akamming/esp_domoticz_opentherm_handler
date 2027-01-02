/*
Domoticz_openterm_handler, based on  OpenTherm Master Communication Example from Ihor Melnyk
By: Arnold Kamminga
Date: May 14th , 2021
Starts an open hotspot with captive portal (settings page) if the wifi connection fails
Uses the OpenTherm library from ihormelyk to communicate with boiler
Open serial monitor at 115200 baud to see output.
Hardware Connections (OpenTherm Adapter (http://ihormelnyk.com/pages/OpenTherm) to Arduino/ESP8266):
-OT1/OT2 = Boiler X1/X2
-VCC = 5V or 3.3V
-GND = GND
-IN  = Arduino (3) / ESP8266 (5g) Input Pin
*/


#include <Arduino.h>              // duh...
#include <OpenTherm.h>            //https://github.com/ihormelnyk/opentherm_library
#include <ESP8266WiFi.h>          //https://github.com/esp8266/Arduino
#include <ESP8266WebServer.h>     //Local Webserver for receiving http commands
#include <ESP8266mDNS.h>          // To respond on hostname as well
#include <DNSServer.h>            //Local DNS Server used for redirecting all requests to the configuration portal
#include <OneWire.h>              // One Wire bus  by Jim Studt
#include <DallasTemperature.h>    // temperature sensors by mile burton
#include <ArduinoOTA.h>           // OTA updates
#include <ArduinoJson.h>          // make JSON payloads
#include <PubSubClient.h>
#include "domesphelper.h"               // Set Configuration and default constants
#include <LittleFS.h>             // Filesystem
#include <NTPClient.h>            // for NTP Client
#include <WiFiUdp.h>              // is needed by NTP client
#include <errno.h>

#define NUMBEROFMEASUREMENTS 10 // number of measurements over which to average for outside temp
#define ENABLE_WIFI_RSSI_RECONNECT 0
#define OTA_PASSWORD "domesphelper"

const unsigned long WIFI_CONNECT_TIMEOUT_MS = 10000UL;
const unsigned long WIFI_RETRY_INTERVAL_MS = 30000UL;

#if ENABLE_WIFI_RSSI_RECONNECT
const long WIFI_RSSI_RECONNECT_THRESHOLD_DBM = -75;
const unsigned long WIFI_RSSI_RECONNECT_DELAY_MS = 15UL * 60UL * 1000UL;
#endif



WiFiClient espClient;
PubSubClient client(espClient);
String uiLanguage = "en";
bool mqttSubscriptionFailed = false;
unsigned long lastMQTTSubscriptionAttempt = 0;

bool mqttConnected() {
  return client.connected();
}

int mqttConnectError() {
  return client.state();
}

void mqttSubscribe(const char* topic) {
  if (!client.subscribe(topic)) {
    mqttSubscriptionFailed = true;
    Error(String(F("Failed to subscribe to MQTT topic: ")) + topic);
  }
}

void mqttPoll() {
  client.loop();
}

bool mqttPublish(const char* topic, const char* payload, bool retained) {
  const size_t required = MQTT_MAX_HEADER_SIZE + 2 + strlen(topic) + strlen(payload);
  const size_t capacity = client.getBufferSize();
  if (required > capacity) {
    static bool reporting = false;
    if (reporting) {
      Serial.println(F("MQTT error log exceeds buffer"));
      return false;
    }
    reporting = true;
    char message[160];
    snprintf(message, sizeof(message), "MQTT packet too large: %u > %u bytes; topic: %.70s",
             static_cast<unsigned>(required), static_cast<unsigned>(capacity), topic);
    Error(message);
    reporting = false;
    return false;
  }
  return client.publish(topic, payload, retained);
}

bool mqttPublishJson(const String& topic, JsonDocument& json, bool retained) {
  size_t payloadSize = measureJson(json) + 1;
  std::unique_ptr<char[]> payload(new char[payloadSize]);
  size_t bytesWritten = serializeJson(json, payload.get(), payloadSize);
  if (bytesWritten == 0 || bytesWritten >= payloadSize) {
    Error(F("Failed to serialize MQTT JSON payload"));
    return false;
  }
  return mqttPublish(topic.c_str(), payload.get(), retained);
}

String mqttWillTopic() {
  return host + "/" + String(Status_Topic);
}

bool mqttConnect(const char* server, int port) {
  client.setServer(server, port);
  if (!client.setBufferSize(1024)) {
    Error(F("Failed to allocate MQTT buffer"));
    return false;
  }
  String willTopic = mqttWillTopic();
  bool connected;
  if (usemqttauthentication) {
    connected = client.connect(host.c_str(), mqttuser.c_str(), mqttpass.c_str(), willTopic.c_str(), 1, true, "offline");
  } else {
    connected = client.connect(host.c_str(), NULL, NULL, willTopic.c_str(), 1, true, "offline");
  }
  if (connected) {
    mqttPublish(willTopic.c_str(), "online", true);
  }
  return connected;
}

void mqttUnsubscribe(const char* topic) {
  if (!client.unsubscribe(topic)) {
    Error(String(F("Failed to unsubscribe from MQTT topic: ")) + topic);
  }
}



// vars to manage boiler
bool enableCentralHeating = false; // define this as false, so we can set it to true in the config
bool enableHotWater = true;
bool enableCooling = false;
float boiler_SetPoint = 0;
float dhw_SetPoint = 65;
float P=0;
float I=0;
float D=0;  

// Current Temp on Thermostat
float currentTemperature = 0;

// Current Outside Temp for program Logic
float outside_Temperature = 0;

// Current Temp on mqtt
float mqttTemperature = 99;
float mqttOutsideTemperature = 99;

// return values from boiler
float dhw_Temperature = 0;
float boiler_Temperature = 0;
bool boilerTemperatureValid = false;
float return_Temperature = 0;
float OT_outside_Temperature = 0;
float modulation = 0;
bool modulationValid = false;
float pressure = 0;
float flowrate = 0;
OpenThermResponseStatus responseStatus;
bool CentralHeating = false;
bool HotWater = false;
bool Cooling = false;
bool Flame = false;
bool Fault = false;
bool Diagnostic = false;
unsigned char FaultCode=65;
unsigned char OemFaultCode = 0;
bool faultCodeValid = false;
bool FrostProtectionActive;

// uptime
unsigned long previousMillis = 0; // remember last millis value
int y = 0 ;
int d = 0;
int h = 0;
int m = 0;
int s = 0;
int ms = 0;

// reported vars to mqtt, make sure all are initialized on unexpected values, so they are sent the 1st time
float mqtt_boiler_Temperature=100;
float mqtt_dhw_Temperature=100;
float mqtt_return_Temperature=100;
float mqtt_outside_Temperature=100;
float mqtt_OT_outside_Temperature=100;
float mqtt_currentTemperature=100;
float mqtt_mqttTemperature=100;
float mqtt_boiler_setpoint=0;
bool mqtt_CentralHeating=true;
bool mqtt_HotWater=true;
bool mqtt_Cooling=true;
bool mqtt_Flame=true;
bool mqtt_Fault=true;
bool mqtt_Diagnostic=true;
bool mqtt_FrostProtectionActive=true;
bool mqtt_RoomTemperatureAvailable=false;
bool mqtt_OutsideTemperatureAvailable=false;
bool mqtt_Weather_Dependent_Mode=true;
bool mqtt_Holiday_Mode=true;
float mqtt_modulation=101;
bool mqtt_enable_HotWater=false;
float mqtt_climate_setpoint=1;
float mqtt_dhw_setpoint=0;
float mqtt_pressure=3; 
unsigned char mqtt_FaultCode=65;
unsigned char mqtt_OemFaultCode=65;
String mqtt_climate_Mode = "abcd"; 
float mqtt_minboilertemp=0;
float mqtt_maxboilertemp=0;
float mqtt_minimumTempDifference=99;              // Minum tempdiffernce before heating or cooling switches on
float mqtt_FrostProtectionSetPoint =99;            // Automatically heat when in frostprotection and below this temperature
float mqtt_BoilerTempAtPlus20 = 99;                // for calculating when in weather dependent mode
float mqtt_BoilerTempAtMinus10 = 99;               // for calculating when in weather dependent mode
float mqtt_Curvature=99;                           // 0=none, 10=small, 20=medium, 30=large, 40=Extra Large
float mqtt_SwitchHeatingOffAt = 99;                // Automatic switch off when in weather dependent mode when outside temp too high
float mqtt_ReferenceRoomCompensation = 99;          // In weather dependent mode: Correct with this number per degree celsius difference (air temperature - setpoint) 
bool mqtt_BidirectionalReferenceRoomCompensation = false; // MQTT value for bidirectional compensation
float mqtt_kp=99;
float mqtt_ki=99;
float mqtt_kd=99;
float mqtt_p=99;
float mqtt_i=99;
float mqtt_d=99;
float mqtt_wifi_rssi=0;
unsigned long mqtt_uptime=0;
float mqtt_free_heap=0;
unsigned long last_heap_publish=0;
String mqtt_mqtttemptopic="xyzxyz";
String mqtt_mqttoutsidetemptopic="xyzxyz";
bool mqtt_debug=false;
bool mqtt_infotomqtt = true;
String currentIP = "";  // Keep track of the current IP to only update on change
#if ENABLE_WIFI_RSSI_RECONNECT
unsigned long lowWiFiRSSISince = 0;
#endif

// vars for program logic
int OpenThermCommandIndex = 0; // index of the OpenTherm command we are processing
const char compile_date[] = __DATE__ " " __TIME__;  // Make sure we can output compile date
unsigned long t_heartbeat=millis()-heartbeatTickInMillis; // last heartbeat timestamp, init on previous heartbeat, so processing start right away
unsigned long t_last_mqtt_discovery=millis()-MQTTDiscoveryHeartbeatInMillis; // last mqqt discovery timestamp
unsigned long t_last_climateheartbeat=0; // last climate heartbeat timestamp
unsigned long t_last_tempreceived=0; // Time when last MQTT temp was received
unsigned long t_last_outside_temp_update = 0;
unsigned long t_last_outsidetempreceived=0; // Time when last MQTT temp was received
unsigned long t_save_config; // timestamp for delayed save
unsigned long t_last_mqtt_try_connect = millis()-MQTTConnectTimeoutInMillis; // the last time we tried to connect to mqtt server
unsigned long coolingOffConditionStart = 0; // Timestamp when cooling off condition was first met
unsigned long t_last_state_summary = 0;
bool ClimateConfigSaved=true;
bool configSaveFailed = false;
float insideTempAt[60];
float outsidetemp[NUMBEROFMEASUREMENTS];
int outsidetempcursor;
bool debug=DEFAULT_DEBUG;
bool infotomqtt = DEFAULT_INFOTOMQTT;
enum class LogLevel { Info, Debug };
const size_t LOG_ENTRY_SIZE = 192;
// The upper limit leaves enough heap for MQTT, JSON and web requests.
const int LOG_BUFFER_MIN_KB = 2;
const int LOG_BUFFER_MAX_KB = 12;
const int LOG_BUFFER_DEFAULT_KB = 6;
int logBufferKB = LOG_BUFFER_DEFAULT_KB;
LogBuffer<LOG_ENTRY_SIZE> recentLogs(LOG_BUFFER_DEFAULT_KB * 1024);

bool& logLevelEnabled(LogLevel level) {
  return level == LogLevel::Info ? infotomqtt : debug;
}

const char* logLevelName(LogLevel level) {
  return level == LogLevel::Info ? "Info" : "Debug";
}

void setLogLevel(LogLevel level, bool enabled) {
  bool& current = logLevelEnabled(level);
  if (current != enabled) {
    current = enabled;
    DelayedSaveConfig();
  }
}
bool mqttConnectionLostLogged = false;
bool wifiConnectionLostLogged = false;
bool insideTemperatureReceived = false;
bool outsideTemperatureReceived = false;
bool mqttRoomPayloadValid = false;
bool mqttOutsidePayloadValid = false;
bool mqttRoomPayloadErrorLogged = false;
bool mqttOutsidePayloadErrorLogged = false;
bool localTemperatureValid = false;
bool boilerOutsideTemperatureValid = false;
bool OTAUpdateInProgress = false;
int sensorIndex = 0;
bool isPublishingAllSensors = false;
bool firstPublishDone = false;
unsigned long resetButtonSubscribeTime = 0;

bool networkReady() {
  return WiFi.status() == WL_CONNECTED && mqttConnected();
}

bool skipUpdate(bool force) {
  return !force && (isPublishingAllSensors || !firstPublishDone);
}


// object for uploading files
File fsUploadFile;

// objects to be used by program
ESP8266WebServer server(httpport);    //Web server object. Will be listening in port 80 (default for HTTP)
DNSServer dnsServer;
bool apMode = false;
unsigned long lastWifiRetryMillis = 0;
bool apWifiRetryInProgress = false;
bool wifiScanRequested = false;
unsigned long wifiScanStartedMillis = 0;
bool previousWifiAutoReconnect = true;
WiFiEventHandler wifiModeHandler;
WiFiEventHandler wifiConnectedHandler;
WiFiEventHandler wifiDisconnectedHandler;
WiFiEventHandler wifiGotIPHandler;
WiFiEventHandler hotspotClientConnectedHandler;
WiFiEventHandler hotspotClientDisconnectedHandler;
OneWire oneWire(14);                  // for OneWire Bus. Data wire is connected to 14 pin on the OpenTherm Shield (Temperature sensor)
DallasTemperature sensors(&oneWire);  // for the temp sensor on one wire bus
OpenTherm ot(4,5);                    // pin number for opentherm adapter connection, 2/3 for Arduino, 4/5 for ESP8266 (D2), 21/22 for ESP32
WiFiUDP ntpUDP;                       // for NTP client
NTPClient timeClient(ntpUDP, "europe.pool.ntp.org", 3600, 24 * 60 * 60 * 1000); //  Set the timeserver (incl offset and interval)



void Log(const char* level, String text) {
  text = timeClient.getFormattedTime() + " " + level + ": " + text;
  recentLogs.append(text.c_str());
  const char* stored = recentLogs.get(recentLogs.latestSequence());
  char message[LOG_ENTRY_SIZE];
  memcpy(message, stored, strlen(stored) + 1);
  if (networkReady()) {
    UpdateMQTTTextSensor(Log_Name, message, true);
  }
  Serial.println(message);
}

void Debug(String text) {
  if (logLevelEnabled(LogLevel::Debug)) Log("DEBUG", text);
}

void Error(String text) {
  Log("ERROR", text);
}

void Info(String text) {
  if (logLevelEnabled(LogLevel::Info)) Log("INFO", text);
}

void handleLogs() {
  static const String bootId = String(ESP.random(), HEX);
  uint64_t after = 0;
  if (server.hasArg("after")) {
    String value = server.arg("after");
    const char* start = value.c_str();
    char* end;
    errno = 0;
    after = strtoull(start, &end, 10);
    if (*start < '0' || *start > '9' || *end != '\0' || errno == ERANGE) {
      server.send_P(400, PSTR("text/plain"), PSTR("Invalid log cursor"));
      return;
    }
  }
  uint64_t last = recentLogs.latestSequence();
  if (!server.hasArg(F("boot")) || server.arg(F("boot")) != bootId || after > last) {
    after = 0;
  }

  server.sendHeader(F("Cache-Control"), F("no-store"));
  server.sendHeader(F("X-Log-Info"), logLevelEnabled(LogLevel::Info) ? F("true") : F("false"));
  server.sendHeader(F("X-Log-Debug"), logLevelEnabled(LogLevel::Debug) ? F("true") : F("false"));
  server.sendHeader(F("X-Config-Save"), configSaveFailed ? F("error") : (ClimateConfigSaved ? F("saved") : F("pending")));
  server.sendHeader(F("X-Log-Boot"), bootId);
  if (!server.chunkedResponseModeStart(200, F("application/x-ndjson; charset=UTF-8"))) {
    server.send_P(505, PSTR("text/plain"), PSTR("HTTP/1.1 required"));
    return;
  }

  uint64_t first = last - recentLogs.size() + 1;
  if (after >= first) first = after + 1;
  for (uint64_t id = first; id <= last; ++id) {
    const char* message = recentLogs.get(id);
    if (!message) continue;

    char copy[LOG_ENTRY_SIZE];
    memcpy(copy, message, strlen(message) + 1);
    writeLogEntry(id, copy, [](const char* data, size_t length) {
      server.sendContent(data, length);
    });
  }
  server.chunkedResponseFinalize();
}

void handleSetLogLevel() {
  JsonDocument json;
  DeserializationError error = deserializeJson(json, server.arg(F("plain")));
  if (error || !json[F("level")].is<const char*>() || !json[F("enabled")].is<bool>()) {
    server.send_P(400, PSTR("text/plain"), PSTR("Expected a log level and a boolean enabled value"));
    return;
  }
  String levelName = json[F("level")].as<String>();
  LogLevel level;
  if (levelName == "info") {
    level = LogLevel::Info;
  } else if (levelName == "debug") {
    level = LogLevel::Debug;
  } else {
    server.send_P(400, PSTR("text/plain"), PSTR("Unknown log level"));
    return;
  }
  bool enabled = json[F("enabled")].as<bool>();
  setLogLevel(level, enabled);
  Info(String(logLevelName(level)) + F(" logging ") + (enabled ? F("enabled") : F("disabled")));
  server.send_P(200, PSTR("text/plain"), PSTR("Log level updated"));
}

void feedWatchdog() {
  ESP.wdtFeed();  // Feed the hardware watchdog
}

#if ENABLE_WIFI_RSSI_RECONNECT
void handleWiFiRSSIReconnect() {
  if (WiFi.status() != WL_CONNECTED) {
    lowWiFiRSSISince = 0;
    return;
  }

  long currentRSSI = WiFi.RSSI();
  if (currentRSSI >= WIFI_RSSI_RECONNECT_THRESHOLD_DBM) {
    if (lowWiFiRSSISince != 0) {
      Debug("WiFi RSSI recovered to " + String(currentRSSI) + " dBm, clearing reconnect timer");
      lowWiFiRSSISince = 0;
    }
    return;
  }

  if (lowWiFiRSSISince == 0) {
    lowWiFiRSSISince = millis();
    Info("WiFi RSSI dropped to " + String(currentRSSI) + " dBm, starting reconnect timer");
    return;
  }

  if ((long)(millis() - lowWiFiRSSISince) >= (long)WIFI_RSSI_RECONNECT_DELAY_MS) {
    Info("WiFi RSSI below " + String(WIFI_RSSI_RECONNECT_THRESHOLD_DBM) + " dBm for 15 minutes, reconnecting WiFi");
    lowWiFiRSSISince = 0;
    WiFi.disconnect(false);
    WiFi.reconnect();
  }
}
#endif

void IRAM_ATTR handleInterrupt() {
    ot.handleInterrupt();
}

bool roomTemperatureAvailable() {
  return mqtttemptopic.length() == 0 ? localTemperatureValid :
      insideTemperatureReceived && mqttRoomPayloadValid &&
      temperatureMessageRecent(millis(), t_last_tempreceived, TEMPERATURE_STATUS_TIMEOUT_MS);
}

bool mqttOutsideTemperatureFresh() {
  return mqttoutsidetemptopic.length() > 0 && outsideTemperatureReceived &&
      millis() - t_last_outsidetempreceived <= MQTTTemperatureTimeoutInMillis;
}

bool outsideTemperatureAvailable() {
  return mqttOutsideTemperatureFresh() ?
      mqttOutsidePayloadValid && temperatureMessageRecent(millis(), t_last_outsidetempreceived, TEMPERATURE_STATUS_TIMEOUT_MS) :
      boilerOutsideTemperatureValid;
}

void SendHTTP(String command, String result) {
  JsonDocument json;

  // generate message

  // Generic
  json[F("InterfaceVersion")] = 3;
  json[F("Command")] = command;
  json[F("Result")] = result;
  json[F("CompileDate")] = compile_date;
  json[F("uptime")] = getUptimeString();

  // Add Opentherm Status
  if (responseStatus == OpenThermResponseStatus::SUCCESS) {
    json[F("OpenThermStatus")] = F("OK");
  } else if (responseStatus == OpenThermResponseStatus::NONE) {
    json[F("OpenThermStatus")] = F("OpenTherm is not initialized");
  } else if (responseStatus == OpenThermResponseStatus::INVALID) {
    json[F("OpenThermStatus")] = F("Invalid response");
  } else if (responseStatus == OpenThermResponseStatus::TIMEOUT) {
    json[F("OpenThermStatus")] = F("Response timeout, is the boiler connected?");
  } else {
    json[F("OpenThermStatus")] = F("Unknown Status");
  }

  // Report if we are receiving commands
  json[F("ControlledBy")] = F("Climate Mode");
  
  // Add MQTT Connection status 
  json[F("MQTTenabled")] = usemqtt;
  json[F("MQTTconnected")] = mqttConnected() ? F("true") : F("false");
  json[F("MQTTstate")] = mqttConnectError();
  bool wifiConnected = WiFi.status() == WL_CONNECTED;
  json[F("WiFiConnected")] = wifiConnected;
  if (wifiConnected) {
    json[F("WiFiRSSI")] = WiFi.RSSI();
  } else {
    json[F("WiFiRSSI")] = nullptr;
  }

  // Add BoilerManagementVars
  json[F("EnableHotWater")] = enableHotWater;
  json[F("DHWSetpoint")] = dhw_SetPoint;
  json[F("climateSetpoint")] = climate_SetPoint;
  json[F("climateMode")] = climate_Mode;
  json[F("weatherDependentMode")] = Weather_Dependent_Mode;
  json[F("HolidayMode")] = Holiday_Mode;
  json[F("FrostProtectionActive")] = FrostProtectionActive;

  // Add PID 
  json[F("P")] = P;
  json[F("I")] = I;
  json[F("D")] = D;
  
  // Add BoilerStatus
  json[F("CentralHeating")] = CentralHeating;
  json[F("HotWater")] = HotWater;
  json[F("Cooling")] = Cooling;
  json[F("Flame")] = Flame;
  json[F("Fault")] = Fault;
  json[F("Diagnostic")] = Diagnostic;

   // Add boiler sensors
  json[F("BoilerTemperature")] = float(int(boiler_Temperature*100))/100;
  json[F("BoilerTemperatureValid")] = boilerTemperatureValid;
  json[F("BoilerSetpoint")] = float(int(boiler_SetPoint*100))/100;
  json[F("DhwTemperature")] = float(int(dhw_Temperature*100))/100;    
  json[F("ReturnTemperature")] = float(int(return_Temperature*100))/100;
  json[F("OutsideTemperature")] = float(int(outside_Temperature*100))/100;
  json[F("OTOutsideTemperature")] = float(int(OT_outside_Temperature*100))/100;
  json[F("OTOutsideTemperatureValid")] = boilerOutsideTemperatureValid;
  bool mqttOutsideValid = mqttOutsideTemperatureFresh();
  json[F("OutsideTemperatureValid")] = outsideTemperatureAvailable();
  json[F("OutsideTemperatureSource")] = mqttOutsideValid ? F("mqtt") :
                                        (boilerOutsideTemperatureValid ? F("boiler") : F("none"));
  if (mqttOutsideValid) {
    json[F("OutsideTemperatureAgeSeconds")] = (millis() - t_last_outsidetempreceived) / 1000;
  } else {
    json[F("OutsideTemperatureAgeSeconds")] = nullptr;
  }
  json[F("Modulation")] = modulation;
  json[F("ModulationValid")] = modulationValid;
  json[F("Pressure")] = pressure;
  json[F("Flowrate")] = flowrate;
  json[F("FaultCode")] = FaultCode;
  json[F("FaultCodeValid")] = faultCodeValid;
  json[F("OemFaultCode")] = OemFaultCode;

  // Add Temp Sensor value
  json[F("ThermostatTemperature")] = float(int((currentTemperature+ThermostatTemperatureCalibration)*100))/100;
  json[F("ThermostatTemperatureValid")] = localTemperatureValid;
  json[F("mqttTemperature")] = float(int(mqttTemperature*100))/100;
  bool roomUsesMQTT = mqtttemptopic.length() > 0;
  json[F("RoomTemperatureValid")] = roomTemperatureAvailable();
  json[F("RoomTemperatureSource")] = roomUsesMQTT ? F("mqtt") : F("local");
  if (roomUsesMQTT && insideTemperatureReceived) {
    json[F("RoomTemperatureAgeSeconds")] = (millis() - t_last_tempreceived) / 1000;
  } else {
    json[F("RoomTemperatureAgeSeconds")] = nullptr;
  }

   // Send output
  size_t jsonLen = measureJson(json) + 1;
  std::unique_ptr<char[]> buf(new char[jsonLen]);
  serializeJson(json, buf.get(), jsonLen);
  server.send(200, "application/json", buf.get());       // Plain literal: F() here would copy the JSON into a String
}

void handleResetWifiCredentials() {
  Info(F("Resetting Wifi Credentials"));
  String previousSsid = wifissid;
  String previousPassword = wifipass;
  wifissid = "";
  wifipass = "";
  if (!SaveConfig()) {
    wifissid = previousSsid;
    wifipass = previousPassword;
    server.send_P(500, PSTR("text/plain"), PSTR("Failed to save configuration"));
    return;
  }
  // Reply first: the browser cannot be reached anymore after disconnecting
  SendHTTP(F("ResetWifiCredentials"), F("OK"));
  delay(500);
  WiFi.persistent(true);
  WiFi.disconnect(true);
  WiFi.persistent(false);

  Debug(F("Trigger watchdog to reset wemos"));
  wdt_disable();
  wdt_enable(WDTO_15MS);
  while (1) {}
}



void handleGetSensors() {
  Debug(F("HTTP GetSensors request"));
  SendHTTP(F("GetSensors"), F("OK")); // Add actual sensor data here
}

// Generic handler for enabling or disabling a function via HTTP argument
void handleHTTPToggle(const String& argName, bool& targetVar, const String& enableText = "On") {
  if (server.arg(argName) != "") {
    if (server.arg(argName).equalsIgnoreCase(enableText)) {
      if (!targetVar) Debug(String(F("Enabling ")) + argName);
      targetVar = true;
    } else {
      if (targetVar) Debug(String(F("Disabling ")) + argName);
      targetVar = false;
    }
  }
}

void handleCommand() {
  Debug(String(F("Handling HTTP command: ")) + String(server.args()) + F(" arguments received"));
  String Statustext=F("Unknown Command");

  // blink the LED, so we can see a command was sent
  digitalWrite(LED_BUILTIN, HIGH);    // turn the LED off , to indicate we are executing a command

  // for Debugging purposes
  for (int i = 0; i < server.args(); i++) {
    Debug (String(F("Argument "))+String(i)+F(" -> ")+server.argName(i)+F(": ")+server.arg(i));
  } 

  // Set DHWTemp
  if (server.arg(F("DHWTemperature"))!="") {
    Info(String(F("Setting dhw temp to "))+server.arg(F("DHWTemperature")));
    dhw_SetPoint=server.arg(F("DHWTemperature")).toFloat();
    Statustext=F("OK");
  }

  // handle http toggle commands
  handleHTTPToggle(F("HotWater"), enableHotWater);
  handleHTTPToggle(F("weatherDependentMode"), Weather_Dependent_Mode);
  handleHTTPToggle(F("holidayMode"), Holiday_Mode);

  Debug(String(F("Weather Dependent Mode: "))+String(Weather_Dependent_Mode));

  // Set Climate Mode
  if (server.arg(F("climateMode"))!="") {
    Statustext=F("OK");
    Info(String(F("Setting climate mode to "))+server.arg(F("climateMode")));
    HandleClimateMode(server.arg(F("climateMode")).c_str());
  }

  // Set climate Setpoint Temp
  if (server.arg(F("climateSetpoint"))!="") {
    Info(String(F("Setting Climate Setpoint to "))+server.arg(F("climateSetpoint")));
    handleClimateSetpoint(server.arg(F("climateSetpoint")).toFloat());
    Statustext=F("OK");
  }


  digitalWrite(LED_BUILTIN, LOW);    // turn the LED on , to indicate we executed the command

  SendHTTP(F("HandleCommand"),Statustext);
}



void handleGetInfo()
{
  Debug(F("HTTP GetInfo request"));
  JsonDocument json;
  json[F("heap")] = ESP.getFreeHeap();
  json[F("sketchsize")] = ESP.getSketchSize();
  json[F("sketchspace")] = ESP.getFreeSketchSpace();
  json[F("cpufrequency")] = ESP.getCpuFreqMHz();
  json[F("chipid")] = ESP.getChipId();
  json[F("sdkversion")] = ESP.getSdkVersion();
  json[F("bootversion")] = ESP.getBootVersion();
  json[F("bootmode")] = ESP.getBootMode();
  json[F("flashid")] = ESP.getFlashChipId();
  json[F("flashspeed")] = ESP.getFlashChipSpeed();
  json[F("flashsize")] = ESP.getFlashChipRealSize();
  json[F("resetreason")] = ESP.getResetReason();
  json[F("resetinfo")] = ESP.getResetInfo();
  json[F("freeheap")] = ESP.getFreeHeap();
  json[F("maxfreeblock")] = ESP.getMaxFreeBlockSize();
  json[F("heapfragmentation")] = ESP.getHeapFragmentation();
  if (networkReady())
  {
    json[F("MQTTconnected")] = true;
  } else {
    json[F("MQTTconnected")] = false;
  }
  json[F("mqttstate")] = mqttConnectError();
  json[F("currentTime")] = timeClient.getFormattedTime();
  json[F("uptime")] = getUptimeString();
  json[F("compile_date")] = String(compile_date);
  json[F("mqttLibrary")] = F("PubSubClient");
  
  String output;
  output.reserve(measureJsonPretty(json) + 1);
  serializeJsonPretty(json, output);
  server.send(200, F("application/json"), output);       //Response to the HTTP request
}

String escapeHtml(const String& text)
{
  String escaped;
  for (size_t i = 0; i < text.length(); ++i) {
    switch (text[i]) {
      case '&': escaped += F("&amp;"); break;
      case '<': escaped += F("&lt;"); break;
      case '>': escaped += F("&gt;"); break;
      case '"': escaped += F("&quot;"); break;
      case '\'': escaped += F("&#39;"); break;
      default: escaped += text[i];
    }
  }
  return escaped;
}

// These maintenance pages must remain usable before index.css has been uploaded.
String maintenancePageStart(const __FlashStringHelper* title, const __FlashStringHelper* subtitle)
{
  String html = F(R"rawliteral(<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="apple-mobile-web-app-capable" content="yes">
<script src="/i18n.js"></script>
<script src="/tooltip.js"></script>
<script src="/navigation.js" defer></script>
<style>
*{box-sizing:border-box}body{margin:0;background:#f3f5f9;color:#23314b;font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
.shell{max-width:1000px;margin:0 auto;padding:28px 28px 32px}
.header{display:flex;align-items:flex-start;justify-content:space-between;flex-wrap:wrap;gap:20px;margin-bottom:24px}
.header{position:relative;padding-right:155px}.page-nav{position:absolute;right:0;top:0}.page-nav select{max-width:150px}
.eyebrow{color:#526bc5;font-size:11px;font-weight:700;letter-spacing:.1em;text-transform:uppercase}
h1{margin:5px 0 4px;color:#18243a;font-size:clamp(24px,3vw,32px);letter-spacing:-.03em;line-height:1.2}
h2{margin:4px 0 2px;color:#1d2b45;font-size:18px;letter-spacing:-.02em}
p{margin:0}.description{color:#65728a;font-size:13px}.subtitle{color:#65728a}
.card{min-width:0;padding:22px;border:1px solid #e1e6f0;border-radius:12px;background:#fff;box-shadow:0 4px 16px rgba(37,53,87,.05)}
.button,.settings-button{display:inline-flex;min-height:38px;align-items:center;justify-content:center;padding:8px 14px;border:1px solid #d7deeb;border-radius:7px;background:#fff;color:#334560;font:inherit;font-size:13px;font-weight:600;text-align:center;text-decoration:none;cursor:pointer}
.button:hover{background:#f5f7fc}.primary{border-color:#465fbb;background:#526bc5;color:#fff}.primary:hover{background:#425aa9}
.danger{border-color:#f0d7d7;color:#aa4040}.actions{display:flex;align-items:center;flex-wrap:wrap;gap:10px;margin-top:18px}
.field{display:grid;gap:6px;margin-top:18px;color:#56647d;font-size:12px;font-weight:600}
input[type=file]{width:100%;padding:8px;border:1px solid #cfd7e5;border-radius:7px;color:#23314b;font:inherit;font-size:14px}
.notice{margin-top:16px;padding:12px;border:1px solid #bce6d5;border-radius:8px;background:#eefaf5;color:#23694f;overflow-wrap:anywhere}
.files{list-style:none;padding:0;margin:18px 0 0}.file{display:flex;align-items:center;justify-content:space-between;gap:12px;padding:12px 0;border-top:1px solid #edf0f5}
.file-details{min-width:0}.file-name{color:#526bc5;font-weight:600;overflow-wrap:anywhere}.file-size{margin-top:3px;color:#65728a;font-size:12px}
a:focus-visible,button:focus-visible,input:focus-visible{outline:3px solid #aebeff;outline-offset:2px}
@media(max-width:600px){.shell{padding:20px 16px 28px}.card{padding:19px}}
</style><title>)rawliteral");
  html += title;
  html += F(R"rawliteral(</title></head><body><main class="shell"><header class="header"><div>
<div class="eyebrow">ESP OpenTherm Control</div><h1>)rawliteral");
  html += title;
  html += F("</h1><p class=\"subtitle\">");
  html += subtitle;
  html += F(R"rawliteral(</p></div><nav class="page-nav" aria-label="Navigate"></nav></header>)rawliteral");
  return html;
}

void sendUploadPage(const String& message)
{
  String html = maintenancePageStart(F("Upload files"), F("Add or replace files on the device."));
  html += F(R"rawliteral(<section class="card"><div class="eyebrow">Maintenance</div>
<h2>Upload file</h2><p class="description">Choose a file to upload to the device filesystem. Existing files with the same name will be replaced.</p>)rawliteral");
  if (message.length()) {
    html += F("<p class=\"notice\" role=\"status\">");
    html += message;
    html += F("</p>");
  }
  html += F(R"rawliteral(<form method="post" action="/upload" enctype="multipart/form-data">
<label class="field" for="upload-file"><span>File</span></label>
<input id="upload-file" type="file" name="name" required data-tip="Choose the file to upload">
<div class="actions"><button class="button primary" type="submit" data-tip="Send the chosen file to the device">Upload file</button>
</div></form></section></main></body></html>)rawliteral");
  server.send(200, F("text/html; charset=UTF-8"), html);
}

void sendUploadForm()
{
  Debug(F("sendUploadForm"));

  sendUploadPage(String());
}

void handleFileUpload(){ // upload a new file to the SPIFFS
  HTTPUpload& upload = server.upload();
  if(upload.status == UPLOAD_FILE_START){
    Debug(F("Upload file start"));
    String filename = upload.filename;
    if(!filename.startsWith("/")) filename = "/"+filename;
    Debug(String(F("HandleFileUpload Name: ")) + filename);
    fsUploadFile = LittleFS.open(filename, "w");            // Open the file for writing in LittleFS (create if it doesn't exist)
    if (!fsUploadFile) {
      server.send_P(500, PSTR("text/plain"), PSTR("500: couldn't create file"));
    }
    filename = String();
  } else if(upload.status == UPLOAD_FILE_WRITE){
    Debug(F("Upload file write"));
    if(fsUploadFile)
      fsUploadFile.write(upload.buf, upload.currentSize); // Write the received bytes to the file
  } else if(upload.status == UPLOAD_FILE_END){
    Debug(F("Upload file end"));
    if(fsUploadFile) {                                    // If the file was successfully created
      fsUploadFile.close();                               // Close the file again
      Debug(String(F("HandleFileUpload Size: ")) + String(upload.totalSize));
      sendUploadPage(escapeHtml(upload.filename) + F(" <span>successfully uploaded</span> (") +
                     String(upload.totalSize) + F(" bytes)."));
    } else {
      server.send_P(500, PSTR("text/plain"), PSTR("500: couldn't create file"));
    }
  }
}

void handleGetConfig()
{
  Debug(F("HTTP GetConfig request"));
  JsonDocument json;

  // First load config from file
  if (LittleFS.exists(CONFIGFILE)) {
    File configFile = LittleFS.open(CONFIGFILE, "r");
    if (configFile) {
      DeserializationError error = deserializeJson(json, configFile);
      configFile.close();
      if (error) {
        Error(F("Failed to read config file"));
        server.send_P(500, PSTR("application/json"), PSTR("{\"error\":\"Failed to read config file\"}"));
        return;
      }
    }
  }

  // Mask password if present
  if(json[F("mqttpass")].is<const char*>()) {
    json[F("mqttpass")] = F("*****");
  }
  if(json[F("wifipass")].is<const char*>()) {
    json[F("wifipass")] = F("*****");
  }
  
  // Add runtime info
  json[F("debugtomqtt")] = debug;
  json[F("infotomqtt")] = infotomqtt;
  json[F("heap")] = ESP.getFreeHeap();
  json[F("uptime")] = getUptimeString();
  json[F("language")] = uiLanguage;
  json[F("logBufferKB")] = logBufferKB;

  // Send output with pretty formatting
  // Use the heap instead of a large stack buffer (ESP8266 stack is only ~4KB)
  String output;
  output.reserve(measureJsonPretty(json) + 1);
  serializeJsonPretty(json, output);
  server.send(200, F("application/json"), output);
}

void handleConfigJsonFile() {
  Debug(F("HTTP config JSON request"));
  if (LittleFS.exists(CONFIGFILE)) {
    File configFile = LittleFS.open(CONFIGFILE, "r");
    if (configFile) {
      JsonDocument json;
      DeserializationError error = deserializeJson(json, configFile);
      configFile.close();
      if (!error) {
        // Mask the password
        json[F("mqttpass")] = F("*****");
        json[F("wifipass")] = F("*****");
        String output;
        output.reserve(measureJsonPretty(json) + 1);
        serializeJsonPretty(json, output);
        server.send(200, F("application/json"), output);
        return;
      }
    } 
  }
  server.send_P(404, PSTR("application/json"), PSTR("{\"error\":\"config.json not found\"}"));
}

const __FlashStringHelper* wifiSecurityName(uint8_t encryptionType) {
  switch (encryptionType) {
    case ENC_TYPE_NONE: return F("Open");
    case ENC_TYPE_WEP: return F("WEP");
    case ENC_TYPE_TKIP: return F("WPA");
    case ENC_TYPE_CCMP: return F("WPA2");
    case ENC_TYPE_AUTO: return F("WPA/WPA2");
    default: return F("Unknown");
  }
}

void handleStartWifiScan() {
  server.sendHeader(F("Cache-Control"), F("no-store"));
  if (wifiScanRequested && WiFi.scanComplete() == WIFI_SCAN_RUNNING) {
    server.send_P(200, PSTR("application/json"), PSTR("{\"status\":\"scanning\"}"));
    return;
  }
  if (apMode && apWifiRetryInProgress) {
    server.send_P(409, PSTR("application/json"), PSTR("{\"error\":\"WiFi is reconnecting. Please try again.\"}"));
    return;
  }
  if (WiFi.scanNetworks(true) != WIFI_SCAN_RUNNING) {
    wifiScanRequested = false;
    server.send_P(500, PSTR("application/json"), PSTR("{\"error\":\"Unable to start WiFi scan.\"}"));
    return;
  }
  wifiScanRequested = true;
  wifiScanStartedMillis = millis();
  server.send_P(200, PSTR("application/json"), PSTR("{\"status\":\"scanning\"}"));
}

void handleWifiScanResults() {
  server.sendHeader(F("Cache-Control"), F("no-store"));
  if (!wifiScanRequested) {
    server.send_P(409, PSTR("application/json"), PSTR("{\"error\":\"No WiFi scan is available. Please scan again.\"}"));
    return;
  }
  int count = WiFi.scanComplete();
  if (count == WIFI_SCAN_RUNNING) {
    server.send_P(200, PSTR("application/json"), PSTR("{\"status\":\"scanning\"}"));
    return;
  }
  if (count < 0) {
    WiFi.scanDelete();
    wifiScanRequested = false;
    server.send_P(500, PSTR("application/json"), PSTR("{\"error\":\"WiFi scan failed. Please try again.\"}"));
    return;
  }

  JsonDocument json;
  json[F("status")] = F("complete");
  JsonArray networks = json[F("networks")].to<JsonArray>();
  for (int i = 0; i < count; i++) {
    String ssid = WiFi.SSID(i);
    if (ssid.length() == 0) continue;

    int32_t rssi = WiFi.RSSI(i);
    JsonObject network;
    for (JsonObject existing : networks) {
      if (ssid == existing[F("ssid")].as<String>()) {
        network = existing;
        break;
      }
    }
    if (network.isNull()) {
      network = networks.add<JsonObject>();
      network[F("ssid")] = ssid;
      network[F("rssi")] = rssi;
      network[F("security")] = wifiSecurityName(WiFi.encryptionType(i));
    } else if (rssi > network[F("rssi")].as<int32_t>()) {
      network[F("rssi")] = rssi;
      network[F("security")] = wifiSecurityName(WiFi.encryptionType(i));
    }
  }
  WiFi.scanDelete();
  wifiScanRequested = false;

  String response;
  if (json.overflowed() || !response.reserve(measureJson(json) + 1) ||
      serializeJson(json, response) == 0) {
    server.send_P(500, PSTR("application/json"), PSTR("{\"error\":\"Not enough memory to show WiFi networks.\"}"));
    return;
  }
  server.send(200, F("application/json"), response);
}

void handleSaveConfig() {
  Debug(F("HTTP save configuration request"));
  String Message;

  // try to deserialize
  JsonDocument json;
  DeserializationError error = deserializeJson(json, server.arg(F("plain")));
  if (error) {
    Message=String(F("Invalid JSON: "))+error.f_str();
    server.send(500, F("text/plain"), Message.c_str());
    return;
  } else {
    if ((!json[F("MinBoilerTemp")].isNull() && !json[F("MinBoilerTemp")].is<float>()) ||
        (!json[F("MaxBoilerTemp")].isNull() && !json[F("MaxBoilerTemp")].is<float>())) {
      server.send_P(400, PSTR("text/plain"), PSTR("Boiler temperature limits must be numbers"));
      return;
    }
    float newMin = json[F("MinBoilerTemp")] | MinBoilerTemp;
    float newMax = json[F("MaxBoilerTemp")] | MaxBoilerTemp;
    if (!isfinite(newMin) || !isfinite(newMax) || newMin > newMax) {
      server.send_P(400, PSTR("text/plain"), PSTR("Minimum boiler temperature must not exceed maximum"));
      return;
    }
    if (!json[F("language")].isNull() &&
        (!json[F("language")].is<const char*>() ||
         (json[F("language")] != "en" && json[F("language")] != "nl"))) {
      server.send_P(400, PSTR("text/plain"), PSTR("Unsupported language"));
      return;
    }
    if (json[F("language")].is<const char*>()) uiLanguage = json[F("language")].as<String>();

    // mqtt config
    usemqtt=json[F("usemqtt")] | usemqtt;
    usemqttauthentication=json[F("usemqttauthentication")] | usemqttauthentication;
    mqttpersistence=json[F("mqttretained")];
    mqttport=json[F("mqttport")] | 1883;

    if (json[F("mqttserver")].is<const char*>() ) {
      mqttserver=json[F("mqttserver")].as<String>();
    }

    if (json[F("mqttuser")].is<const char*>() ) {
      mqttuser=json[F("mqttuser")].as<String>();
    }

    if (json[F("mqttpass")]!="*****") {
      mqttpass=json[F("mqttpass")].as<String>();
    }

    if (json[F("wifissid")].is<const char*>() ) {
      wifissid=json[F("wifissid")].as<String>();
    }

    if (json[F("wifipass")].is<const char*>() && json[F("wifipass")]!="*****") {
      wifipass=json[F("wifipass")].as<String>();
    }

    if (json[F("mqtttemptopic")].is<const char*>() ) {
      mqtttemptopic=json[F("mqtttemptopic")].as<String>();
    }
    
    if (json[F("mqttoutsidetemptopic")].is<const char*>() ) {
      mqttoutsidetemptopic=json[F("mqttoutsidetemptopic")].as<String>();
    }
    
    debug=json[F("debugtomqtt")] | debug;

    infotomqtt=json[F("infotomqtt")] | infotomqtt;
    logBufferKB = constrain(json[F("logBufferKB")] | logBufferKB, LOG_BUFFER_MIN_KB, LOG_BUFFER_MAX_KB);

    // PID Settings
    KP = json[F("KP")] | KP;
    KI = json[F("KI")] | KI;
    KD = json[F("KD")] | KD;

    // Boiler Control Settings
    MinBoilerTemp = json[F("MinBoilerTemp")] | MinBoilerTemp;
    MaxBoilerTemp = json[F("MaxBoilerTemp")] | MaxBoilerTemp;
    minimumTempDifference = json[F("minimumTempDifference")] | minimumTempDifference;
    FrostProtectionSetPoint = json[F("FrostProtectionSetPoint")] | FrostProtectionSetPoint;
    BoilerTempAtPlus20 = json[F("BoilerTempAtPlus20")] | BoilerTempAtPlus20;
    BoilerTempAtMinus10 = json[F("BoilerTempAtMinus10")] | BoilerTempAtMinus10;  
    SwitchHeatingOffAt = json[F("SwitchHeatingOffAt")] | SwitchHeatingOffAt;
    ReferenceRoomCompensation = json[F("ReferenceRoomCompensation")] | ReferenceRoomCompensation;
    BidirectionalReferenceRoomCompensation = json[F("BidirectionalReferenceRoomCompensation")] | BidirectionalReferenceRoomCompensation;
    if (json[F("Curvature")].is<const char*>() ) {
      Curvature=getCurvatureIntFromString(json[F("Curvature")] | "small");
    }

    // persistent climate mode
    if (json[F("climateMode")].is<const char*>() ) {
      climate_Mode = json[F("climateMode")].as<String>();
    }
    climate_SetPoint = json[F("climateSetpoint")] | climate_SetPoint;
    Weather_Dependent_Mode = json[F("weatherDependentMode")] | Weather_Dependent_Mode;
    Holiday_Mode = json[F("holidayMode")] | Holiday_Mode;

    // Save and restart
    if (!SaveConfig()) {
      server.send_P(500, PSTR("text/plain"), PSTR("Failed to save configuration"));
      return;
    }
    server.send_P(200, PSTR("text/plain"), PSTR("New Config Saved"));
    delay(500); // wait for server send to finish
    ESP.restart(); // restart
  }
}

void handleRemoveConfig() {
  Debug(F("HTTP remove configuration request"));
  
  if (LittleFS.exists(CONFIGFILE)) {
    Info(F("Config file exists, removing configfile"));
    LittleFS.remove(CONFIGFILE);
    server.send_P(200, PSTR("text/plain"), PSTR("Config file removed"));
    Debug(F("Configfile removed"));
    delay(500); // wait for server send to finish
    ESP.restart(); // restart
  } else {
    server.send_P(200, PSTR("text/plain"), PSTR("No config file present to remove"));
  } 

  return;
}

void handleReset() {
  Info(F("Device reset requested"));
  
  server.send_P(200, PSTR("text/plain"), PSTR("Device Reset"));
  delay(500); // wait for server send to finish
  ESP.restart(); // restart

  return;
}

bool endsWith(const char* what, PGM_P withwhat)
{
    int l1 = strlen_P(withwhat);
    int l2 = strlen(what);
    if (l1 > l2)
        return 0;

    return strcmp_P(what + (l2 - l1), withwhat) == 0;
}


bool serveFile(const char url[])
{
  Debug(String(F("serveFile(): ")) + url);

  char path[128];

  if (url[strlen(url)-1]=='/') {
    snprintf_P(path, sizeof(path), PSTR("%sindex.html"), url);
  } else {
    snprintf_P(path, sizeof(path), PSTR("%s"), url);
  }
  if (strstr_P(path, PSTR(".config.tmp")) != nullptr) return false;
  if (LittleFS.exists(path))
  {
    File file = LittleFS.open(path, "r");
    if (!file) {
      Error(String(F("Failed to open file: ")) + path);
      server.send_P(500, PSTR("text/plain"), PSTR("Failed to open file"));
      return true;
    }
    const __FlashStringHelper* contentType = F("text/plain");
    if (server.hasArg(F("download"))) contentType = F("application/octet-stream");
    else if (endsWith(path,PSTR(".htm")) or endsWith(path,PSTR(".html"))) contentType = F("text/html; charset=UTF-8");
    else if (endsWith(path,PSTR(".css"))) contentType = F("text/css");
    else if (endsWith(path,PSTR(".js"))) contentType = F("application/javascript");
    else if (endsWith(path,PSTR(".png"))) contentType = F("image/png");
    else if (endsWith(path,PSTR(".gif"))) contentType = F("image/gif");
    else if (endsWith(path,PSTR(".jpg"))) contentType = F("image/jpeg");
    else if (endsWith(path,PSTR(".ico"))) contentType = F("image/x-icon");
    else if (endsWith(path,PSTR(".xml"))) contentType = F("text/xml");
    else if (endsWith(path,PSTR(".pdf"))) contentType = F("application./x-pdf");
    else if (endsWith(path,PSTR(".zip"))) contentType = F("application./x-zip");
    else if (endsWith(path,PSTR(".gz"))) contentType = F("application./x-gzip");
    else if (endsWith(path,PSTR(".json"))) contentType = F("application/json");
    if (endsWith(path,PSTR(".htm")) || endsWith(path,PSTR(".html"))) {
      const __FlashStringHelper* method = server.method() == HTTP_GET ? F("GET") : F("POST");
      Info(String(F("HTTP page requested: ")) + method + F(" ") + path);
    }
    size_t expected = file.size();
    size_t sent = server.streamFile(file, contentType);
    Debug(String(F("File transfer ")) + path + F(": ") + String((unsigned long)sent) +
          F(" of ") + String((unsigned long)expected) + F(" bytes") +
          (sent == expected ? F("") : F(" (incomplete)")));
    file.close();
    return true;
  }
  return false;
}


void handleFiles() {
  JsonDocument json;
  JsonArray files = json.to<JsonArray>();
  Dir dir = LittleFS.openDir("/");
  while (dir.next()) {
    String fileName = dir.fileName();
    if (fileName == "/.config.tmp" || fileName == ".config.tmp") continue;
    JsonObject file = files.add<JsonObject>();
    file[F("name")] = fileName.startsWith("/") ? fileName : "/" + fileName;
    file[F("size")] = dir.fileSize();
  }
  String response;
  if (json.overflowed() || !response.reserve(measureJson(json) + 1) ||
      serializeJson(json, response) == 0) {
    server.send_P(500, PSTR("application/json"), PSTR("{\"error\":\"Unable to list files\"}"));
    return;
  }
  server.sendHeader(F("Cache-Control"), F("no-store"));
  server.send(200, F("application/json"), response);
}

bool validFilePath(const String& path) {
  if (!path.startsWith("/") || path.length() < 2 || path.endsWith("/") ||
      path.indexOf("//") >= 0 || path.indexOf("/../") >= 0 ||
      path.endsWith("/..") || path.indexOf("/./") >= 0 ||
      path.endsWith("/.") || path.indexOf('\\') >= 0 ||
      path == "/.config.tmp") return false;
  for (size_t i = 0; i < path.length(); ++i) {
    if (static_cast<unsigned char>(path[i]) < 32) return false;
  }
  return true;
}

void handleRenameFile() {
  JsonDocument json;
  if (deserializeJson(json, server.arg(F("plain"))) ||
      !json[F("path")].is<const char*>() || !json[F("name")].is<const char*>()) {
    server.send_P(400, PSTR("text/plain"), PSTR("Invalid request"));
    return;
  }
  String path = json[F("path")].as<String>();
  String name = json[F("name")].as<String>();
  String target = path.substring(0, path.lastIndexOf('/') + 1) + name;
  if (!validFilePath(path) || !validFilePath(target) || name.indexOf('/') >= 0 ||
      name == "." || name == "..") {
    server.send_P(400, PSTR("text/plain"), PSTR("Invalid filename"));
  } else if (!LittleFS.exists(path)) {
    server.send_P(404, PSTR("text/plain"), PSTR("File not found"));
  } else if (LittleFS.exists(target)) {
    server.send_P(409, PSTR("text/plain"), PSTR("A file with that name already exists"));
  } else if (!LittleFS.rename(path, target)) {
    server.send_P(500, PSTR("text/plain"), PSTR("Could not rename file"));
  } else {
    server.send_P(200, PSTR("text/plain"), PSTR("File renamed"));
  }
}

void handleDeleteFile() {
  JsonDocument json;
  if (deserializeJson(json, server.arg(F("plain"))) || !json[F("path")].is<const char*>()) {
    server.send_P(400, PSTR("text/plain"), PSTR("Invalid request"));
    return;
  }
  String path = json[F("path")].as<String>();
  if (!validFilePath(path)) {
    server.send_P(400, PSTR("text/plain"), PSTR("Invalid filename"));
  } else if (!LittleFS.exists(path)) {
    server.send_P(404, PSTR("text/plain"), PSTR("File not found"));
  } else if (!LittleFS.remove(path)) {
    server.send_P(500, PSTR("text/plain"), PSTR("Could not delete file"));
  } else {
    server.send_P(200, PSTR("text/plain"), PSTR("File deleted"));
  }
}

void handleDelete() {
  if (server.hasArg(F("file"))) {
    String fileName = server.arg(F("file"));
    if (LittleFS.remove("/" + fileName)) {
      server.send_P(200, PSTR("text/html"), PSTR("<meta name=\"apple-mobile-web-app-capable\" content=\"yes\"><script src=\"/navigation.js\" defer></script><p>File deleted. <a href=\"/dir\">Back to dir</a></p>"));
    } else {
      server.send_P(200, PSTR("text/html"), PSTR("<meta name=\"apple-mobile-web-app-capable\" content=\"yes\"><script src=\"/navigation.js\" defer></script><p>Failed to delete file. <a href=\"/dir\">Back to dir</a></p>"));
    }
  } else {
    server.send_P(400, PSTR("text/plain"), PSTR("Missing file parameter"));
  }
}

void handleNotFound()
{
  Debug(String(F("HTTP request not matched: ")) + server.uri());
  String path = server.uri();
  path.replace("+", "%2B");
  path = ESP8266WebServer::urlDecode(path);
  // Captive-portal probes and the root open settings in hotspot mode.
  if (apMode && (path == "/" || path == F("/generate_204") || path == F("/hotspot-detect.html"))) {
    if (LittleFS.exists(F("/settings.html"))) {
      Info(String(F("HTTP page requested via captive portal: ")) + server.uri() +
           F(" -> /settings.html"));
      server.sendHeader(F("Location"), String(F("http://")) + WiFi.softAPIP().toString() + F("/settings.html"), true);
      server.send_P(302, PSTR("text/plain"), PSTR(""));
    } else {
      server.send_P(200, PSTR("text/html; charset=UTF-8"),
                    PSTR("Settings page not found. <a href=\"/upload\">Click here to upload the GUI files</a>."));
    }
    return;
  }
  // first, try to serve the requested file from flash
  if (path == CONFIGFILE) {
    handleConfigJsonFile();
    return;
  }
  if (!serveFile(path.c_str()))
  {
    sendUploadPage(F("File not found. Upload the missing file."));
  }
}

String getCurvatureStringFromInt(int i)
{
  for (int j = 0; j < curvatureTableSize; j++) {
    if (curvatureTable[j].value == i) return curvatureTable[j].name;
  }
  return "none";
}

int getCurvatureIntFromString(String value) {
  for (int j = 0; j < curvatureTableSize; j++) {
    if (value == curvatureTable[j].name) return curvatureTable[j].value;
  }
  Debug("Unknown Curvature String: ["+value+"]");
  return 10; // default value
}

void readConfig()
{
  if (LittleFS.exists(CONFIGFILE)) {
    //file exists, reading and loading
    Debug(F("Reading configuration file"));
    File configFile = LittleFS.open(CONFIGFILE, "r");
    if (configFile) {
      size_t size = configFile.size();
      std::unique_ptr<char[]> buf(new char[size + 1]);
      configFile.readBytes(buf.get(), size);
      buf[size] = '\0';
      JsonDocument json;
      auto deserializeError = deserializeJson(json, buf.get(), size);
      if (!deserializeError) {
        uiLanguage = json[F("language")] == "nl" ? "nl" : "en";
        // mqtt config
        usemqtt = json[F("usemqtt")].is<bool>() ? json[F("usemqtt")].as<bool>() : DEFAULT_USEMQTT;
        usemqttauthentication = json[F("usemqttauthentication")].is<bool>() ? json[F("usemqttauthentication")].as<bool>() : DEFAULT_USEMQTTAUTH;
        mqttserver = json[F("mqttserver")].is<String>() ? json[F("mqttserver")].as<String>() : String(DEFAULT_MQTTSERVER);
        mqttport = json[F("mqttport")].is<int>() ? json[F("mqttport")].as<int>() : DEFAULT_MQTTPORT;
        mqttuser = json[F("mqttuser")].is<String>() ? json[F("mqttuser")].as<String>() : String(DEFAULT_MQTTUSER);
        mqttpass = json[F("mqttpass")].is<String>() ? json[F("mqttpass")].as<String>() : String(DEFAULT_MQTTPASS);
        wifissid = json[F("wifissid")].is<String>() ? json[F("wifissid")].as<String>() : String("");
        wifipass = json[F("wifipass")].is<String>() ? json[F("wifipass")].as<String>() : String("");
        mqttpersistence = json[F("mqttretained")].is<bool>() ? json[F("mqttretained")].as<bool>() : DEFAULT_MQTTPERSISTENCE;
        mqtttemptopic = json[F("mqtttemptopic")].is<String>() ? json[F("mqtttemptopic")].as<String>() : String(DEFAULT_MQTTTEMP_TOPIC);
        mqttoutsidetemptopic = json[F("mqttoutsidetemptopic")].is<String>() ? json[F("mqttoutsidetemptopic")].as<String>() : String(DEFAULT_MQTTOUTSIDETEMP_TOPIC);

        debug = json[F("debugtomqtt")].is<bool>() ? json[F("debugtomqtt")].as<bool>() : DEFAULT_DEBUG;

        infotomqtt = json[F("infotomqtt")].is<bool>() ? json[F("infotomqtt")].as<bool>() : DEFAULT_INFOTOMQTT;
        logBufferKB = constrain(json[F("logBufferKB")] | LOG_BUFFER_DEFAULT_KB, LOG_BUFFER_MIN_KB, LOG_BUFFER_MAX_KB);

        // PID Settings
        KP = json[F("KP")].is<float>() ? json[F("KP")].as<float>() : DEFAULT_KP;
        KI = json[F("KI")].is<float>() ? json[F("KI")].as<float>() : DEFAULT_KI;
        KD = json[F("KD")].is<float>() ? json[F("KD")].as<float>() : DEFAULT_KD;

        // Boiler Control Settings
        MinBoilerTemp = json[F("MinBoilerTemp")].is<float>() ? json[F("MinBoilerTemp")].as<float>() : DEFAULT_MINBOILERTEMP;
        MaxBoilerTemp = json[F("MaxBoilerTemp")].is<float>() ? json[F("MaxBoilerTemp")].as<float>() : DEFAULT_MAXBOILERTEMP;
        minimumTempDifference = json[F("minimumTempDifference")].is<float>() ? json[F("minimumTempDifference")].as<float>() : DEFAULT_MINIMUMTEMPDIFFERENCE;
        FrostProtectionSetPoint = json[F("FrostProtectionSetPoint")].is<float>() ? json[F("FrostProtectionSetPoint")].as<float>() : DEFAULT_FROSTPROTECTIONSETPOINT;
        BoilerTempAtPlus20 = json[F("BoilerTempAtPlus20")].is<float>() ? json[F("BoilerTempAtPlus20")].as<float>() : DEFAULT_BOILERTEMPATPLUS20;
        BoilerTempAtMinus10 = json[F("BoilerTempAtMinus10")].is<float>() ? json[F("BoilerTempAtMinus10")].as<float>() : DEFAULT_BOILERTEMPATMINUS10;
        if (json[F("Curvature")].isNull()) {
          Curvature = getCurvatureIntFromString(DEFAULT_CURVATURE_STRING);
        } else if (!readCurvature(json[F("Curvature")], Curvature)) {
          Error(F("Invalid saved heating curve; using default"));
          Curvature = getCurvatureIntFromString(DEFAULT_CURVATURE_STRING);
        }
        SwitchHeatingOffAt = json[F("SwitchHeatingOffAt")].is<float>() ? json[F("SwitchHeatingOffAt")].as<float>() : DEFAULT_SWITCHHEATINGOFFAT;
        ReferenceRoomCompensation = json[F("ReferenceRoomCompensation")].is<float>() ? json[F("ReferenceRoomCompensation")].as<float>() : DEFAULT_REFERENCEROOMCOMPENSATION;
        BidirectionalReferenceRoomCompensation = json[F("BidirectionalReferenceRoomCompensation")].is<bool>() ? json[F("BidirectionalReferenceRoomCompensation")].as<bool>() : DEFAULT_BIDIRECTIONAL_REFERENCEROOMCOMPENSATION;

        // persistent climate mode
        climate_Mode = json[F("climateMode")].is<String>() ? json[F("climateMode")].as<String>() : String(DEFAULT_CLIMATE_MODE);
        if (climate_Mode.equals("null")) {
          climate_Mode = String(DEFAULT_CLIMATE_MODE);
        }
        climate_SetPoint = json[F("climateSetpoint")].is<float>() ? json[F("climateSetpoint")].as<float>() : DEFAULT_CLIMATE_SETPOINT;
        Weather_Dependent_Mode = json[F("weatherDependentMode")].is<bool>() ? json[F("weatherDependentMode")].as<bool>() : DEFAULT_WEATHERDEPENDENTMODE;
        Holiday_Mode = json[F("holidayMode")].is<bool>() ? json[F("holidayMode")].as<bool>() : DEFAULT_HOLIDAYMODE;
        configFile.close();
        Info(F("Configuration loaded"));
        return;
      }
      configFile.close();
    } else {
      Debug(F("failed to load json config"));
    }
  }

  // If config file does not exist, initialize all variables with defaults
  uiLanguage = "en";
  usemqtt = DEFAULT_USEMQTT;
  usemqttauthentication = DEFAULT_USEMQTTAUTH;
  mqttserver = DEFAULT_MQTTSERVER;
  mqttport = DEFAULT_MQTTPORT;
  mqttuser = DEFAULT_MQTTUSER;
  mqttpass = DEFAULT_MQTTPASS;
  wifissid = "";
  wifipass = "";
  mqttpersistence = DEFAULT_MQTTPERSISTENCE;
  mqtttemptopic = DEFAULT_MQTTTEMP_TOPIC;
  mqttoutsidetemptopic = DEFAULT_MQTTOUTSIDETEMP_TOPIC;
  debug = DEFAULT_DEBUG;
  infotomqtt = DEFAULT_INFOTOMQTT;
  logBufferKB = LOG_BUFFER_DEFAULT_KB;
  KP = DEFAULT_KP;
  KI = DEFAULT_KI;
  KD = DEFAULT_KD;
  MinBoilerTemp = DEFAULT_MINBOILERTEMP;
  MaxBoilerTemp = DEFAULT_MAXBOILERTEMP;
  minimumTempDifference = DEFAULT_MINIMUMTEMPDIFFERENCE;
  FrostProtectionSetPoint = DEFAULT_FROSTPROTECTIONSETPOINT;
  BoilerTempAtPlus20 = DEFAULT_BOILERTEMPATPLUS20;
  BoilerTempAtMinus10 = DEFAULT_BOILERTEMPATMINUS10;
  Curvature = getCurvatureIntFromString(DEFAULT_CURVATURE_STRING);
  SwitchHeatingOffAt = DEFAULT_SWITCHHEATINGOFFAT;
  ReferenceRoomCompensation = DEFAULT_REFERENCEROOMCOMPENSATION;
  BidirectionalReferenceRoomCompensation = DEFAULT_BIDIRECTIONAL_REFERENCEROOMCOMPENSATION;
  climate_Mode = DEFAULT_CLIMATE_MODE;
  climate_SetPoint = DEFAULT_CLIMATE_SETPOINT;
  Weather_Dependent_Mode = DEFAULT_WEATHERDEPENDENTMODE;
  Holiday_Mode = DEFAULT_HOLIDAYMODE;
  // Save the new config file with defaults
  SaveConfig();
  Info(F("No configuration file found; using defaults"));
}

bool SaveConfig()
{
  JsonDocument json;
  Debug(F("SaveConfig()"));

  // mqtt config
  json[F("usemqtt")] = usemqtt;
  json[F("usemqttauthentication")] = usemqttauthentication;
  json[F("mqttserver")] = mqttserver; 
  json[F("mqttport")] = mqttport;
  json[F("mqttuser")] = mqttuser;
  json[F("mqttpass")] = mqttpass;
  json[F("wifissid")] = wifissid;
  json[F("wifipass")] = wifipass;
  json[F("mqttretained")] = mqttpersistence;
  json[F("mqtttemptopic")] = mqtttemptopic;
  json[F("mqttoutsidetemptopic")] = mqttoutsidetemptopic;
  json[F("debugtomqtt")] = debug;
  json[F("infotomqtt")] = infotomqtt;
  json[F("language")] = uiLanguage;
  json[F("logBufferKB")] = logBufferKB;

  // add/change the Climate settings
  json[F("climateMode")] = climate_Mode;
  json[F("climateSetpoint")] = climate_SetPoint;
  json[F("weatherDependentMode")] = Weather_Dependent_Mode;
  json[F("holidayMode")] = Holiday_Mode;

  // add boiler control settings
  json[F("MinBoilerTemp")] = MinBoilerTemp;
  json[F("MaxBoilerTemp")] = MaxBoilerTemp;
  json[F("minimumTempDifference")] = minimumTempDifference;
  json[F("FrostProtectionSetPoint")] = FrostProtectionSetPoint;
  json[F("BoilerTempAtPlus20")] = BoilerTempAtPlus20;
  json[F("BoilerTempAtMinus10")] = BoilerTempAtMinus10;
  json[F("Curvature")] = Curvature;
  json[F("SwitchHeatingOffAt")] = SwitchHeatingOffAt;
  json[F("ReferenceRoomCompensation")] = ReferenceRoomCompensation;
  json[F("BidirectionalReferenceRoomCompensation")] = BidirectionalReferenceRoomCompensation;
  json[F("KP")] = KP;
  json[F("KI")] = KI;
  json[F("KD")] = KD;

  File configFile = LittleFS.open("/.config.tmp", "w");
  if (!configFile) {
    configSaveFailed = true;
    DelayedSaveConfig();
    Error(F("Unable to open temporary configuration file"));
    return false;
  }
  size_t expected = measureJson(json);
  size_t written = serializeJson(json, configFile);
  configFile.close();
  if (written != expected || !LittleFS.rename("/.config.tmp", CONFIGFILE)) {
    LittleFS.remove("/.config.tmp");
    configSaveFailed = true;
    DelayedSaveConfig();
    Error(F("Failed to save configuration"));
    return false;
  }

  configSaveFailed = false;
  ClimateConfigSaved = true;
  Debug(F("Configfile saved"));
  Info(F("Configuration saved"));
  return true;
}

// not defined  in opentherm lib, so declaring local
bool getOutsideTemperature(float& temperature) {
  unsigned long response = ot.sendRequest(ot.buildRequest(OpenThermRequestType::READ, OpenThermMessageID::Toutside, 0));
  if (!ot.isValidResponse(response) ||
      ot.getMessageType(response) != OpenThermMessageType::READ_ACK ||
      ot.getDataID(response) != OpenThermMessageID::Toutside) {
    return false;
  }
  temperature = round(ot.getFloat(response) * 10.0) / 10.0;
  return true;
}

float getDHWFlowrate() {
  unsigned long response = ot.sendRequest(ot.buildRequest(OpenThermMessageType::READ_DATA, OpenThermMessageID::DHWFlowRate, 0));
  float temp = ot.isValidResponse(response) ? ot.getFloat(response) : 0;
  return round(temp * 10.0) / 10.0; // round to 1 decimal place
}

void CommunicateSteeringVarsToMQTT() {
  if (networkReady()) {
    // Climate Mode
    UpdateClimateSetpointMode();

    // Communicate the setpoints
    UpdateMQTTSetpoint(Climate_Name, mqtt_climate_setpoint, climate_SetPoint, false);
    UpdateMQTTSetpoint(DHW_Setpoint_Name, mqtt_dhw_setpoint, dhw_SetPoint, false);
    UpdateMQTTNumberSensor(Boiler_Setpoint_Temperature_Name, mqtt_boiler_setpoint, boiler_SetPoint, 0.09, false);

    // Communicate the steering vars
    UpdateMQTTNumber(MinBoilerTemp_Name, mqtt_minboilertemp, MinBoilerTemp, 0.5, false);
    UpdateMQTTNumber(MaxBoilerTemp_Name, mqtt_maxboilertemp, MaxBoilerTemp, 0.5, false);
    UpdateMQTTNumber(MinimumTempDifference_Name, mqtt_minimumTempDifference, minimumTempDifference, 0.5, false);
    UpdateMQTTNumber(FrostProtectionSetPoint_Name, mqtt_FrostProtectionSetPoint, FrostProtectionSetPoint, 0.5, false);
    UpdateMQTTNumber(BoilerTempAtPlus20_Name, mqtt_BoilerTempAtPlus20, BoilerTempAtPlus20, 0.5, false);
    UpdateMQTTNumber(BoilerTempAtMinus10_Name, mqtt_BoilerTempAtMinus10, BoilerTempAtMinus10, 0.5, false);
    UpdateMQTTNumber(SwitchHeatingOffAt_Name, mqtt_SwitchHeatingOffAt, SwitchHeatingOffAt, 0.5, false);
    UpdateMQTTNumber(ReferenceRoomCompensation_Name, mqtt_ReferenceRoomCompensation, ReferenceRoomCompensation, 0.5, false);
    UpdateMQTTNumber(KP_Name, mqtt_kp, KP, 0.01, false);
    UpdateMQTTNumber(KI_Name, mqtt_ki, KI, 0.01, false);
    UpdateMQTTNumber(KD_Name, mqtt_kd, KD, 0.01, false);
    UpdateMQTTNumberSensor(P_Name, mqtt_p, P, 0.01);
    UpdateMQTTNumberSensor(I_Name, mqtt_i, I, 0.01);
    UpdateMQTTNumberSensor(D_Name, mqtt_d, D, 0.01);
    UpdateMQTTNumberSensor(WiFi_RSSI_Name, mqtt_wifi_rssi, (float)WiFi.RSSI(), 5.0, false);
    UpdateMQTTBinarySensor(RoomTemperatureAvailable_Name, mqtt_RoomTemperatureAvailable, roomTemperatureAvailable(), false);
    UpdateMQTTBinarySensor(OutsideTemperatureAvailable_Name, mqtt_OutsideTemperatureAvailable, outsideTemperatureAvailable(), false);
    UpdateMQTTText(MQTT_TempTopic_Name, mqtt_mqtttemptopic, mqtttemptopic);
    UpdateMQTTText(MQTT_OutsideTempTopic_Name, mqtt_mqttoutsidetemptopic, mqttoutsidetemptopic);
    if (mqtt_Curvature!=Curvature) {
      UpdateMQTTCurvatureSelect(Curvature_Name,Curvature);
      mqtt_Curvature=Curvature;
    }

    // The actual temperature for the climate device. Now the temp required from mqtt. But should be made switchable to other sources 
    if (mqttTemperature!=mqtt_mqttTemperature and insideTemperatureReceived) {
      UpdateMQTTSetpointTemperature(Climate_Name,mqttTemperature);
      mqtt_mqttTemperature=mqttTemperature;
    }

    //Enable HOt Water
    if (UpdateMQTTSwitch(EnableHotWater_Name, mqtt_enable_HotWater, enableHotWater, false)) {
      // Communicate to setpoint as well
      if (enableHotWater) {
        UpdateMQTTSetpointMode(DHW_Setpoint_Name,1);
      } else  {
        UpdateMQTTSetpointMode(DHW_Setpoint_Name,0);
      }
    }

    // Weather Dependent Mode
    UpdateMQTTSwitch(Weather_Dependent_Mode_Name, mqtt_Weather_Dependent_Mode, Weather_Dependent_Mode, false);

    // Holiday Mode
    UpdateMQTTSwitch(Holiday_Mode_Name, mqtt_Holiday_Mode, Holiday_Mode, false);

    // Bidirectional Reference Room Compensation
    UpdateMQTTSwitch(BidirectionalReferenceRoomCompensation_Name, mqtt_BidirectionalReferenceRoomCompensation, BidirectionalReferenceRoomCompensation, false);

    // Debug
    UpdateMQTTSwitch(Debug_Name, mqtt_debug, debug, false);

    // Info
    UpdateMQTTSwitch(Info_Name, mqtt_infotomqtt, infotomqtt, false);

    // Frost Protection Active
    UpdateMQTTBinarySensor(FrostProtectionActive_Name, mqtt_FrostProtectionActive, FrostProtectionActive, false);
    // Uptime Sensor
    static unsigned long last_uptime_update = 0;
    if (millis() - last_uptime_update > 5000) { // every 5 seconds
      UpdateMQTTTextSensor(Uptime_Name, getUptimeString().c_str(), false);
      last_uptime_update = millis();
    }
  }
}

void resetI() 
{
  float roomTemperature;
  if (mqtttemptopic.length()==0) { // use internal temp
    roomTemperature=currentTemperature; // use internal temp sensor
  } else {
    roomTemperature=mqttTemperature;
  }

  // Set I (P and D are calculated, so no need to initialize)
  I=roomTemperature;
}

void resetD()
{
  // Reset InsideTempAt array at default value (currenttemp)
  for (int i=0;i<60;i++) {
    insideTempAt[i]=I;
  }
}

void InitPID()
{ 
  // No need to reset P, will be calculated, so only reset I and the matrix for D
  resetI();
  resetD();
}

void UpdatePID(float setpoint,float temperature)
{
  int dt;
  int CurrentMinute;
  float error;
  float DeltaKPH;
  float oldI=I;
  float oldP=P;
  float oldD=D;

  // only update PID when Hotwater is not active
  if (!HotWater) {

    //sp = setpoint, pv=current value

    dt=ClimateHeartbeatInMillis/1000;
    if (dt>10) {
        dt=10;
    }
    
    // calculate the error (sp-pv)
    error = setpoint-temperature;

    // calculate the amount of rising/dropping temp
    CurrentMinute=(millis() % 60000 / 1000);
    DeltaKPH = (mqttTemperature-insideTempAt[(CurrentMinute+45)%60])*4;  // temp change the last 15 mins multiplied by 4 is the number of kelvin per hour the temp is currently dropping or rising
    
    // calculate the PID output
    P = KP * error;          // proportional contribution
    I = I + KI * error * dt; // integral contribution
    D = -KD*DeltaKPH;        // deritive contribution

    // correct during heating when setpoint goes down when setpoint already below current temperature (or the other way around when cooling) 
    if ((climate_Mode.equals("heat") and P+I+D<boiler_SetPoint and boiler_SetPoint<temperature) or
        (climate_Mode.equals("cool") and P+I+D>boiler_SetPoint and boiler_SetPoint>temperature)) 
    {
      I=oldI;
    } 

    // Correct PID if PID above or below min/max boiler temp
    if (P+I+D<MinBoilerTemp) {
      // setpoint too low, correcting to absolute min
      I=oldI;
      P=oldP;
      D=oldD;
      D=MinBoilerTemp-P-I;
    } else if (P+I+D>MaxBoilerTemp){
      //setpoint too high, correcting to absolute max
      I=oldI;
      P=oldP;
      D=oldD;
      D=MaxBoilerTemp-P-I;
    }
  }
  Debug("PID Mode, PID=("+String(P)+","+String(I)+","+String(D)+"), total: "+String(P+I+D));
}

float GetBoilerSetpointFromOutsideTemperature(float CurrentInsideTemperature, float CurrentOutsideTemperature, bool useRoomCompensation)
{
  float MaxYDelta=BoilerTempAtMinus10-BoilerTempAtPlus20; // boilertemp at -10 minus boilertemp at +20
  float MaxXDelta=30;                                     // 20 - (-10)=30

  // curve Calculation based on sine curve
  float TargetTemperatureWithoutCurvature= (20-CurrentOutsideTemperature) / MaxXDelta * MaxYDelta + BoilerTempAtPlus20;
  float ExtraCurvature=sin(PI*(20-CurrentOutsideTemperature)/MaxXDelta)*Curvature*MaxYDelta/100;
  float TargetTemperature=ExtraCurvature+TargetTemperatureWithoutCurvature;

  //Apply reference room compensation
  if (useRoomCompensation && ReferenceRoomCompensation > 0) {
    if (BidirectionalReferenceRoomCompensation || CurrentInsideTemperature < climate_SetPoint) {
      TargetTemperature += (climate_SetPoint - CurrentInsideTemperature) * ReferenceRoomCompensation;
    }
  }

  // Make sure target temp remains within set boundaries
  if (TargetTemperature>MaxBoilerTemp) {
    TargetTemperature=MaxBoilerTemp;
  }
  if (TargetTemperature<MinBoilerTemp) {
    TargetTemperature=MinBoilerTemp;
  }

  return TargetTemperature;
}

bool selectOutsideTemperature()
{
  if (mqttoutsidetemptopic.length() > 0 && outsideTemperatureReceived &&
      millis() - t_last_outsidetempreceived <= MQTTTemperatureTimeoutInMillis) {
    outside_Temperature = mqttOutsideTemperature;
    return true;
  }
  if (boilerOutsideTemperatureValid) {
    outside_Temperature = OT_outside_Temperature;
    return true;
  }
  return false;
}

void handleClimateProgram()
{
  float roomTemperature;
  bool roomTemperatureValid;
  if (mqtttemptopic.length()==0) { // use internal temp
    roomTemperature=currentTemperature; // use internal temp sensor
    roomTemperatureValid=localTemperatureValid;
  } else {
    roomTemperature=mqttTemperature;
    roomTemperatureValid=insideTemperatureReceived &&
                         millis()-t_last_tempreceived <= MQTTTemperatureTimeoutInMillis;
  }

  bool climateDisabled = climate_Mode.equals("off") || Holiday_Mode;
  bool weatherActive = !climateDisabled && Weather_Dependent_Mode;
  bool outsideValid = selectOutsideTemperature();

  enum class ClimateFallback { None, NoOutside, WeatherOnly, NoLocalRoom };
  ClimateFallback fallback = ClimateFallback::None;
  if (weatherActive && !outsideValid) {
    fallback = ClimateFallback::NoOutside;
  } else if (weatherActive && !roomTemperatureValid) {
    fallback = ClimateFallback::WeatherOnly;
  } else if (mqtttemptopic.length() == 0 && !roomTemperatureValid) {
    fallback = ClimateFallback::NoLocalRoom;
  }
  static ClimateFallback lastFallback = ClimateFallback::None;
  if (fallback != lastFallback) {
    if (fallback == ClimateFallback::NoOutside) {
      Error(F("Weather control stopped: no valid outside temperature"));
    } else if (fallback == ClimateFallback::WeatherOnly) {
      Info(F("No valid room temperature: using weather control without room compensation"));
    } else if (fallback == ClimateFallback::NoLocalRoom) {
      Error(F("Climate control stopped: no valid local room temperature"));
    } else {
      Info(F("Climate control resumed with valid temperatures"));
    }
    lastFallback = fallback;
  }

  if (fallback == ClimateFallback::NoOutside || fallback == ClimateFallback::NoLocalRoom) {
    FrostProtectionActive = false;
    enableCentralHeating = false;
    enableCooling = false;
    boiler_SetPoint = 0;
    return;
  }
  if (fallback == ClimateFallback::WeatherOnly) {
    FrostProtectionActive = false;
    enableCooling = false;
    boiler_SetPoint = GetBoilerSetpointFromOutsideTemperature(roomTemperature, outside_Temperature, false);
    enableCentralHeating = (climate_Mode.equals("heat") || climate_Mode.equals("auto")) &&
                           outside_Temperature < SwitchHeatingOffAt;
    coolingOffConditionStart = 0;
    return;
  }

  if (climate_Mode.equals("off") or 
      Holiday_Mode==true or 
      (mqtttemptopic.length()!=0 and insideTemperatureReceived==true and millis()-t_last_tempreceived>MQTTTemperatureTimeoutInMillis) or 
      (mqtttemptopic.length()!=0 and insideTemperatureReceived==false) ){ 
    // Frost protection mode
    if (roomTemperature<FrostProtectionSetPoint) {
      // we need to act
      FrostProtectionActive=true;

      // Update PID
      if (millis()-ClimateHeartbeatInMillis>t_last_climateheartbeat) {
        // Check if we have to update the PID (only when boiler not in hotwater mode)
        if (!HotWater) {
          UpdatePID(FrostProtectionSetPoint,roomTemperature);
        }
        Debug("Frost protection: P = "+String(P)+", I="+String(I)+", D="+String(D));

        // reset timestamp
        t_last_climateheartbeat=millis();
      }

      // set boiler steering vars
      enableCentralHeating=true;
      boiler_SetPoint=P+I+D;
    } else {
      // no need to act, set the correct state
      FrostProtectionActive=false;
      enableCentralHeating=false;
    }

  } else {
    // Some kind of Climate mode
    FrostProtectionActive=false;

    // At every heartbeat: Set PID values
    if (millis()-ClimateHeartbeatInMillis>t_last_climateheartbeat) {
      // Check if we have to update the PID (only when boiler not in hotwater mode)
      if (!(HotWater or Weather_Dependent_Mode)) {
        UpdatePID(climate_SetPoint,roomTemperature);
      } else {
        Debug(F("Skipping PID update, Hotwater or Weather dependent mode active"));
      }

      // reset timestamp
      t_last_climateheartbeat=millis();
    }

    // Calculate BoilerSetpoint
    if (Weather_Dependent_Mode) {
      // calculate Setpoint based on outside temp
      boiler_SetPoint=GetBoilerSetpointFromOutsideTemperature(roomTemperature,outside_Temperature,true);
    } else {
      // set Setpoint to PID
      boiler_SetPoint=P+I+D;
    }

    // Enable heating and/or cooling
    if (climate_Mode.equals("heat")) { // heating mode
      enableCentralHeating = boiler_SetPoint > roomTemperature + minimumTempDifference;
      enableCooling = false; // cooling mode disabled
      coolingOffConditionStart = 0; // Reset cooling timer
    } else if (climate_Mode.equals("cool")) { // cooling mode
      if (boiler_SetPoint < roomTemperature - minimumTempDifference) { // cooling required
        enableCooling = true; // Enable cooling
        coolingOffConditionStart = 0; // Reset timer
      } else {
        if (coolingOffConditionStart == 0) { // Start timer
          coolingOffConditionStart = millis();
        }
        if (millis() - coolingOffConditionStart > HysteresisDelayMillis) { // Check if timer exceeded
          enableCooling = false;
        }
      }
      enableCentralHeating = false; // heating mode disabled
    } else if (climate_Mode.equals("auto")) { // auto mode
      if (boiler_SetPoint > roomTemperature + minimumTempDifference) { // heating required
        enableCentralHeating = true; // Enable heating
        enableCooling = false; // Disable cooling
        coolingOffConditionStart = 0; // Reset cooling timer
      } else if (boiler_SetPoint < roomTemperature - minimumTempDifference) { // cooling required
        enableCentralHeating = false; // Disable heating
        enableCooling = true; // Enable cooling
        coolingOffConditionStart = 0; // Reset cooling timer
      } else {
        // Neither heating nor cooling condition met
        enableCentralHeating = false;
        if (coolingOffConditionStart == 0) { // Start cooling timer
          coolingOffConditionStart = millis();
        }
        if (millis() - coolingOffConditionStart > HysteresisDelayMillis) { // Check if timer exceeded
          enableCooling = false;
        }
      }
    }
  }
}

void handleSetBoilerStatus() {
  // enable/disable heating, hotwater, heating and get status from opentherm connection and boiler (if it can be reached)
  static bool communicationKnown = false;
  static bool communicationLost = false;
  static bool previousCentralHeating = false;
  static bool previousHotWater = false;
  static bool previousCooling = false;
  static bool previousFlame = false;
  static bool previousFault = false;
  static bool stateKnown = false;

  Debug("ot.setBoilerStatus(CH="+String(enableCentralHeating)+", HW="+String(enableHotWater)+", Cooling="+String(enableCooling)+")");
  unsigned long response = ot.setBoilerStatus(enableCentralHeating, enableHotWater, enableCooling);
  responseStatus = ot.getLastResponseStatus();
  if (responseStatus == OpenThermResponseStatus::SUCCESS) {
    // Yes we have a connection, update statuses
    if (!communicationKnown || communicationLost) {
      Info(F("OpenTherm boiler communication established"));
    }
    communicationKnown = true;
    communicationLost = false;

    Flame=ot.isFlameOn(response);
    CentralHeating=ot.isCentralHeatingActive(response);
    HotWater=ot.isHotWaterActive(response);
    Cooling=ot.isCoolingActive(response);
    Fault=ot.isFault(response);
    Diagnostic=ot.isDiagnostic(response);

    if (stateKnown) {
      if (CentralHeating != previousCentralHeating) {
        Info(String(F("Central heating ")) + (CentralHeating ? F("activated") : F("deactivated")));
      }
      if (HotWater != previousHotWater) {
        Info(String(F("Hot water ")) + (HotWater ? F("activated") : F("deactivated")));
      }
      if (Cooling != previousCooling) {
        Info(String(F("Cooling ")) + (Cooling ? F("activated") : F("deactivated")));
      }
      if (Flame != previousFlame) {
        Info(String(F("Boiler flame ")) + (Flame ? F("on") : F("off")));
      }
      if (Fault != previousFault) {
        if (Fault) {
          Error(F("Boiler fault detected"));
        } else {
          Info(F("Boiler fault cleared"));
        }
      }
    }
    previousCentralHeating = CentralHeating;
    previousHotWater = HotWater;
    previousCooling = Cooling;
    previousFlame = Flame;
    previousFault = Fault;
    stateKnown = true;

    String boilerTemperature = boilerTemperatureValid ? String(boiler_Temperature, 1) + F(" C") : String(F("n/a"));
    String outsideTemperature = selectOutsideTemperature() ? String(outside_Temperature, 1) + F(" C") : String(F("n/a"));
    Debug(String(F("OpenTherm | CH: ")) + (CentralHeating ? F("on") : F("off")) +
          F(" (request: ") + (enableCentralHeating ? F("on") : F("off")) +
          F(") | Hot water: ") + (HotWater ? F("on") : F("off")) +
          F(" | Cooling: ") + (Cooling ? F("on") : F("off")) +
          F(" | Flame: ") + (Flame ? F("on") : F("off")) +
          F(" | Fault: ") + (Fault ? F("on") : F("off")) +
          F(" | Boiler: ") + boilerTemperature +
          F(" | Setpoint: ") + String(boiler_SetPoint, 1) + F(" C") +
          F(" | Outside: ") + outsideTemperature);

    // modulation is reported on the switches, so make sure we have modulation value as well
    modulation = ot.getModulation();
    modulationValid = ot.getLastResponseStatus() == OpenThermResponseStatus::SUCCESS;

    // Check if we have to send to MQTT for steering vars
    if (networkReady()) {
      UpdateMQTTBinarySensor(FlameActive_Name, mqtt_Flame, Flame, false);
      UpdateMQTTBinarySensor(FaultActive_Name, mqtt_Fault, Fault, false);
      UpdateMQTTBinarySensor(DiagnosticActive_Name, mqtt_Diagnostic, Diagnostic, false);
      UpdateMQTTBinarySensor(CoolingActive_Name, mqtt_Cooling, Cooling, false);
      UpdateMQTTBinarySensor(CentralHeatingActive_Name, mqtt_CentralHeating, CentralHeating, false);
      UpdateMQTTBinarySensor(HotWaterActive_Name, mqtt_HotWater, HotWater, false);
      UpdateMQTTPercentageSensor(Modulation_Name, mqtt_modulation, modulation, false);
    }
    // Execute the next command in the next call
  } else {
    if (!communicationKnown) {
      Error(F("OpenTherm boiler communication unavailable"));
    } else if (!communicationLost) {
      Error(F("OpenTherm boiler communication lost"));
    }
    communicationKnown = true;
    communicationLost = true;
    if (responseStatus == OpenThermResponseStatus::NONE) {
      Debug(F("Opentherm Error: OpenTherm is not initialized"));
    } else if (responseStatus == OpenThermResponseStatus::INVALID) {
      Debug(String(F("Opentherm Error: Invalid response ")) + String(response, HEX));
    } else if (responseStatus == OpenThermResponseStatus::TIMEOUT) {
      Debug(F("Opentherm Error: Response timeout"));
    } else {
      Debug(F("Opentherm Error: unknown error"));
    }
  }
}

void handleGetOutSideTemp(){
  Debug(F("getOutsideTemperature()"));
  static bool outsideReadStatusKnown = false;
  bool valid = getOutsideTemperature(OT_outside_Temperature);
  if (!outsideReadStatusKnown || valid != boilerOutsideTemperatureValid) {
    if (valid) {
      Info(F("Valid boiler outside temperature received"));
    } else {
      Info(F("Boiler outside temperature unavailable"));
    }
    outsideReadStatusKnown = true;
  }
  boilerOutsideTemperatureValid = valid;
  selectOutsideTemperature();

  // Check if we have to send to MQTT (throttled to once per 30 seconds, tolerance 0.1°C)
  if (networkReady() && (millis() - t_last_outside_temp_update > 30000)) {
    bool updated = UpdateMQTTNumberSensor(Outside_Temperature_Name, mqtt_outside_Temperature, outside_Temperature, 0.1, false, true);
    updated |= UpdateMQTTNumberSensor(OT_Outside_Temperature_Name, mqtt_OT_outside_Temperature, OT_outside_Temperature, 0.1, false);
    if (updated) {
      t_last_outside_temp_update = millis();
    }
  }
}

void handleSetBoilerTemperature()
{
  // Set the boiler temperature
  Debug(String(F("ot.setBoilerTemperature("))+String(boiler_SetPoint)+F(")"));
  ot.setBoilerTemperature(boiler_SetPoint);
}

void handleSetDHWSetpoint()
{
  // Set the DHW setpoint
  Debug(String(F("ot.setDHWSetpoint("))+String(dhw_SetPoint)+F(")")); 
  ot.setDHWSetpoint(dhw_SetPoint);
}

void handleGetBoilerTemperature()
{
  // Get the boiler temperature
  Debug(F("ot.getBoilerTemperature()"));
  boiler_Temperature = ot.getBoilerTemperature();
  boilerTemperatureValid = ot.getLastResponseStatus() == OpenThermResponseStatus::SUCCESS;

  // Check if we have to send to MQTT (throttled to once per 10 seconds, tolerance 0.1°C)
  static unsigned long last_boiler_temp_update = 0;
  if (networkReady() && (millis() - last_boiler_temp_update > 10000)) {
    if (UpdateMQTTNumberSensor(Boiler_Temperature_Name, mqtt_boiler_Temperature, boiler_Temperature, 0.1, false, true)) {
      last_boiler_temp_update = millis();
    }
  }
}

void handleGetDHWTemperature()
{
  Debug(F("ot.getDHWTemperature()"));
  // Get the DHW temperature
  dhw_Temperature = ot.getDHWTemperature();

  // Check if we have to send to MQTT
  if (networkReady()) {
    if (UpdateMQTTNumberSensor(DHW_Temperature_Name, mqtt_dhw_Temperature, dhw_Temperature, 0.09, false)) {
      UpdateMQTTSetpointTemperature(DHW_Setpoint_Name,dhw_Temperature, false);
    }
  }
}

void handleGetReturnTemperature()
{
  Debug(F("ot.getReturnTemperature()"));
  // Get the return temperature
  return_Temperature = ot.getReturnTemperature();

  // Check if we have to send to MQTT
  if (networkReady()) {
    UpdateMQTTNumberSensor(Return_Temperature_Name, mqtt_return_Temperature, return_Temperature, 0.09, false);
  }
}

void handleGetPressure()
{
  Debug(F("ot.getPressure()"));
  // Get the pressure from OpenTherm
  pressure = ot.getPressure();

  // Check if we have to send to MQTT
  if (networkReady()) {
    UpdateMQTTNumberSensor(Pressure_Name, mqtt_pressure, pressure, 0.009, false);
  }
}

void handleGetFlowRate()
{
  Debug(F("getDHWFlowrate()"));
  // Get the DHW flow rate from OpenTherm
  flowrate = getDHWFlowrate();

  /** Check if we have to send to MQTT
  if (client.connected()) {
    float delta = mqtt_flowrate-flowrate;
    if (delta<-0.01 or delta>0.01){ // value changed
      UpdateMQTTFlowRateSensor(FlowRate_Name,flowrate);
      mqtt_flowrate=flowrate;
    }
  } */
}

void handleGetFaultCode()
{
  Debug(F("ot.getFault()"));
  // Same request as ot.getFault(), which drops the manufacturer code in the low byte
  unsigned long response = ot.sendRequest(ot.buildRequest(OpenThermRequestType::READ, OpenThermMessageID::ASFflags, 0));
  OpenThermResponseStatus status = ot.getLastResponseStatus();
  faultCodeValid = status == OpenThermResponseStatus::SUCCESS;
  FaultCode = (response >> 8) & 0xff;
  OemFaultCode = response & 0xff;

  // Some boilers (e.g. Intergas) answer DATA-INVALID as long as there is no fault
  if (status == OpenThermResponseStatus::INVALID && !Fault) {
    faultCodeValid = true;
    FaultCode = 0;
    OemFaultCode = 0;
  }

  static unsigned long rejectedResponse = 0;
  if (!faultCodeValid && response != rejectedResponse) {
    rejectedResponse = response;
    Info(String(F("No fault code from boiler, response 0x")) + String(response, HEX));
  }

  // Check if we have to send to MQTT
  if (networkReady()) {
    UpdateMQTTFaultCodeSensor(FaultCode_Name, mqtt_FaultCode, FaultCode, false);
    UpdateMQTTFaultCodeSensor(OemFaultCode_Name, mqtt_OemFaultCode, OemFaultCode, false);
  }
}

void handleGetThermostatTemperature()
{
  Debug(F("getThermostatTemperature()"));
  // Get the thermostat temperature from the DS18B20 sensor
  sensors.requestTemperatures(); // Send the command to get temperature readings 
  currentTemperature = sensors.getTempCByIndex(0);
  localTemperatureValid = isfinite(currentTemperature) &&
                          currentTemperature >= -55 && currentTemperature <= 125;
  static bool sensorStatusKnown = false;
  static bool previousSensorValid = false;
  if (!sensorStatusKnown || localTemperatureValid != previousSensorValid) {
    if (localTemperatureValid) {
      Info(F("Local thermostat temperature sensor became available"));
    } else {
      Error(F("Local thermostat temperature sensor became unavailable"));
    }
    sensorStatusKnown = true;
  }
  previousSensorValid = localTemperatureValid;

  if (mqtttemptopic.length()==0 && localTemperatureValid) {
    SetMQTTTemperature(currentTemperature);
  }

  // Check if we have to send to MQTT
  if (networkReady()) {
    UpdateMQTTNumberSensor(Thermostat_Temperature_Name, mqtt_currentTemperature, currentTemperature, 0.09, false);
  }
}

void handleOpenTherm() {

  // Array of handler functions to choose from, local in the function
  typedef void (*OTHandlerFunc)();
  OTHandlerFunc otHandlers[] = {
    handleSetBoilerStatus,
    handleSetBoilerTemperature,
    handleSetDHWSetpoint,
    handleGetBoilerTemperature,
    handleGetDHWTemperature,
    handleGetReturnTemperature,
    handleGetOutSideTemp,
    handleGetPressure,
    handleGetFlowRate,
    handleGetFaultCode,
    handleGetThermostatTemperature
  };
  const int OTHandlerCount = sizeof(otHandlers) / sizeof(otHandlers[0]);

  // Dispatcher: execute the correct handler and increment the index
  otHandlers[OpenThermCommandIndex]();
  OpenThermCommandIndex = (OpenThermCommandIndex + 1) % OTHandlerCount;
}


String CommandTopic(const char* DeviceName){
  return host + "/light/" + String(DeviceName) + "/set";
}

String SetpointCommandTopic(const char* DeviceName){
  return host + "/climate/" + String(DeviceName) + "/cmd_temp";
}

String NumberCommandTopic(const char* DeviceName){
  return host + "/number/" + String(DeviceName) + "/set";
}

String SensorStateTopic(const char* name) { return host + "/sensor/"        + name + "/state"; }
String BinarySensorStateTopic(const char* name) { return host + "/binary_sensor/" + name + "/state"; }
String SelectStateTopic(const char* name) { return host + "/select/"        + name + "/state"; }
String TextStateTopic(const char* name) { return host + "/text/"          + name + "/state"; }
String LightStateTopic(const char* name) { return host + "/light/"         + name + "/state"; }
String ClimateStateTopic(const char* name) { return host + "/climate/"     + name; }


void LogMQTT(const char* topic, const char* payloadstr, const char* length, const char* logtext) {
  Error(String(F("ERROR: Unknown Message ("))+payloadstr+F(") with length ")+length+F(" received on topic ")+topic+F(", with log ")+logtext);
}

bool HandleClimateMode(const char* mode)
{
  bool CommandSucceeded=true;
  if (String(mode).equals(String(climate_Mode))) {
    Debug(F("Climate mode unchanged, ignoring command"));
  } else {
    // Init PID calculater
    InitPID();

    if (String(mode).equals("off") or String(mode).equals("heat") or String(mode).equals("cool") or String(mode).equals("auto")) {
      Info(String(F("Climate mode changed to ")) + mode);
      climate_Mode=mode;
      if (String(mode).equals("off")) {
        // when setting to off, also correct boiler setpoint to prevent unwanted heating
        boiler_SetPoint=0;
      }
      DelayedSaveConfig();
    } else {
      Error(F("Unknown payload for Climate mode command"));
      // sendback current mode to requester, so trick program into making it think it has to communicate
      mqtt_climate_Mode="abcd"; // random value, so the program thinks it is changed next time it wants to communicate
      CommandSucceeded=false;
    }
  }
  return CommandSucceeded;
}

const char* SetpointIntToString(int value) {
  if (value==OFF) {
    return "off";
  } else if (value==HEAT) {
    return "heat";
  } else if (value==COOL) {
    return "cool";
  } else if (value==AUTO) {
    return "auto";
  } else {
    return "unknown";
  }
}

void SetMQTTTemperature(float value) {
  // handle newly found mqttTemperature
  t_last_tempreceived=millis();
  mqttTemperature=value; 

  // additional actions if first time received
  if (!insideTemperatureReceived) {
    Info(String(F("First temperature ("))+String(value)+F(") received, ready for climate mode"));
    insideTemperatureReceived=true; // Make sure we do this only once ;-)
    InitPID();
  }
}

void SetMQTTOutsideTemperature(float value) {
  // handle newly found mqttTemperature
  t_last_outsidetempreceived=millis();
  mqttOutsideTemperature=value; 

  // additional actions if first time received
  if (!outsideTemperatureReceived) {
    Info(String(F("First outside temperature ("))+String(value)+F(") received, ready for weather dependent mode"));
    outsideTemperatureReceived=true; // Make sure we do this only once ;-)

    // this is our first measurement, initialize the array
    for (int i=0;i<NUMBEROFMEASUREMENTS;i++) {
      outsidetemp[i]=outside_Temperature;
    }

  }
}

void noteMQTTTemperaturePayload(const String& value, bool outside) {
  bool& valid = outside ? mqttOutsidePayloadValid : mqttRoomPayloadValid;
  bool& errorLogged = outside ? mqttOutsidePayloadErrorLogged : mqttRoomPayloadErrorLogged;
  valid = isNumericTemperature(value.c_str());
  if (!valid && !errorLogged) {
    Error(outside ? F("Invalid MQTT outside temperature; controller may use an incorrect value") :
                    F("Invalid MQTT room temperature; controller may use an incorrect value"));
    errorLogged = true;
  } else if (valid && errorLogged) {
    Info(outside ? F("MQTT outside temperature payload valid again") :
                   F("MQTT room temperature payload valid again"));
    errorLogged = false;
  }
}

bool HandleDHWMode(const char* mode) 
{
  bool succeeded=true;
  if (String(mode).equals("off")) {
    bool changed = enableHotWater;
    enableHotWater=false;
    if (changed) Info(F("Domestic hot water disabled"));
  } else if (String(mode).equals("heat")) {
    bool changed = !enableHotWater;
    enableHotWater=true;
    if (changed) Info(F("Domestic hot water enabled"));
  } else {
    Error(F("Unknown payload for dhw setpoint mode command"));
    // sendback current mode to requester, so trick program into making it think it has to communicate
    if (enableHotWater) {
      mqtt_enable_HotWater=false;
    } else {
      mqtt_enable_HotWater=true;
    }
    succeeded=false;
  }
  if (succeeded) {
    // Save the config if successful
    DelayedSaveConfig();
  }
  return succeeded;
}

void DelayedSaveConfig() 
{
  t_save_config = millis()+ConfigSaveDelay; // timestamp for delayed save
  ClimateConfigSaved=false;
}

bool HandleSwitch(bool *Switch, bool *mqtt_switch, const char* mode) 
{
  bool succeeded=true;
  // we have a match
  if (String(mode).equals("ON")){
    *Switch=true;
  } else if (String(mode).equals("OFF")) {
    *Switch=false;
  } else {
    Error(F("unknown state for enabletoggle"));
    // make sure we communicate back the current status
    if (*Switch) {
      *mqtt_switch=false;
    } else {
      *mqtt_switch=true;
    }
    succeeded=false;
  }
  if (succeeded) {
    // Save the config if successful
    DelayedSaveConfig();
  } 
  return succeeded;
}

bool handleMQTTLogLevel(LogLevel level, bool& mqttState, const char* mode) {
  bool succeeded = HandleSwitch(&logLevelEnabled(level), &mqttState, mode);
  if (succeeded) {
    Info(String(logLevelName(level)) + F(" logging ") +
         (logLevelEnabled(level) ? F("enabled") : F("disabled")));
  }
  return succeeded;
}

bool handleClimateSetpoint(float setpoint) {
    bool changed = fabs(climate_SetPoint - setpoint) > 0.001;
    climate_SetPoint=setpoint;
    InitPID();
    DelayedSaveConfig();
    if (changed) Info(String(F("Climate setpoint changed to ")) + String(setpoint, 1) + F(" C"));
  return true;
}

bool SetBoilerVar(float& BoilerVar, const char* Payload) {
  float newValue = String(Payload).toFloat();
  bool changed = fabs(BoilerVar - newValue) > 0.001;
  BoilerVar = newValue;
  DelayedSaveConfig();
  if (changed) Info(String(F("Boiler setting updated to ")) + String(newValue, 2));
  return true;
}

String extractRelevantStringFromPayload(const char* payload) {
  // Define the relevant keys
  const char* keys[] = { "value", "state", "temperature", "svalue", "svalue1" };
  const int keyCount = sizeof(keys) / sizeof(keys[0]);

  JsonDocument doc;
  DeserializationError error = deserializeJson(doc, payload);
  if (error) {
    // No JSON, return original payload
    return String(payload);
  }

  // Try to find relevant keys
  for (int i = 0; i < keyCount; i++) {
    if (doc[keys[i]].is<float>()) return String(doc[keys[i]].as<float>());
    if (doc[keys[i]].is<const char*>()) return String(doc[keys[i]].as<const char*>());
    if (doc[keys[i]].is<int>()) return String(doc[keys[i]].as<int>());
  }

  // No relevant key found, try root value
  if (doc.is<float>()) return String(doc.as<float>());
  if (doc.is<const char*>()) return String(doc.as<const char*>());
  if (doc.is<int>()) return String(doc.as<int>());

  // fallback: return entire JSON as string
  String result;
  serializeJson(doc, result);
  return result;
}

int getIdxFromPayload(const char* payload) {
  // Parse the JSON payload to extract the idx value
  JsonDocument doc;
  DeserializationError error = deserializeJson(doc, payload);
  if (error) {
    Error(String(F("Failed to parse JSON payload: ")) + error.c_str());
    return -1; // Return -1 if parsing fails
  }
  
  // Check if idx exists and is an integer
  if (doc[F("idx")].is<int>()) {
    return doc[F("idx")].as<int>();
  }
  
  Error(F("No valid idx found in payload"));
  return -1; // Return -1 if idx is not found or not an integer
}

// Handler for Domoticz device readings
void handleDomoticzOutputTopic(const String& value, const char* payloadstr) {
  int idx = getIdxFromPayload(payloadstr);
  Debug(String(F("Received domoticz device reading: "))+String(idx)+F(",")+payloadstr);
  if (mqtttemptopic.equals(String(idx))) {
    noteMQTTTemperaturePayload(value, false);
    SetMQTTTemperature(value.toFloat());
  }
  if (mqttoutsidetemptopic.equals(String(idx))) {
    noteMQTTTemperaturePayload(value, true);
    SetMQTTOutsideTemperature(value.toFloat());
  }
}

// Generic handler to change an MQTT topic and resubscribe
bool handleMQTTTopicChange(String& topicVar, const String& newValue) {
  String previous = topicVar;
  topicVar = newValue;
  if (previous != newValue) {
    if (&topicVar == &mqtttemptopic) {
      mqttRoomPayloadValid = false;
      mqttRoomPayloadErrorLogged = false;
    } else {
      mqttOutsidePayloadValid = false;
      mqttOutsidePayloadErrorLogged = false;
    }
  }
  if (previous.length() > 0 && previous != mqtttemptopic && previous != mqttoutsidetemptopic) {
    if (previous.toInt() == 0) {
      mqttUnsubscribe(previous.c_str());
    } else if (mqtttemptopic.toInt() <= 0 && mqttoutsidetemptopic.toInt() <= 0) {
      mqttUnsubscribe(domoticzoutputtopic.c_str());
    }
  }
  if (topicVar.length() > 0) {
    mqttSubscribe(topicVar.toInt() > 0 ? domoticzoutputtopic.c_str() : topicVar.c_str());
  }
  DelayedSaveConfig();
  return true;
}

void MQTTcallback(char* topic, byte* payload, unsigned int length) {
  // get vars from callback
  String topicstr=String(topic);
  const size_t maxPayload = 1023;
  size_t copyLen = length < maxPayload ? length : maxPayload;
  // Keep the payload copy on the heap to spare the small ESP8266 stack
  std::unique_ptr<char[]> payloadBuffer(new (std::nothrow) char[copyLen + 1]);
  if (!payloadBuffer) {
    Error(F("MQTT payload dropped: out of memory"));
    return;
  }
  char* payloadstr = payloadBuffer.get();
  memcpy(payloadstr, payload, copyLen);
  payloadstr[copyLen] = '\0';
  if (length > maxPayload) {
    Error(String(F("MQTT payload truncated: received ")) + String(length) + F(" bytes"));
  }

  String value = extractRelevantStringFromPayload(payloadstr);

  if (!topicstr.equals(domoticzoutputtopic)) { // prevent flooding debug log with updates from domoticzdevices
    Debug(String(F("Received message on topic ["))+topicstr+F("], payload: [")+payloadstr+F("]"));
  }

  // Assume unsuccesful command 
  bool CommandSucceeded=false;
  
  // Domoticz devices
  if (topicstr.equals(domoticzoutputtopic)) {
    handleDomoticzOutputTopic(value, payloadstr);

  // climate mode
  } else if (topicstr.equals(host+"/climate/"+String(Climate_Name)+"/mode/set")) {
    CommandSucceeded=HandleClimateMode(value.c_str());

  // Climate setpoint temperature command
  } else if (topicstr.equals(SetpointCommandTopic(Climate_Name))) {
    CommandSucceeded = handleClimateSetpoint(value.toFloat());

  // DHW Setpoint mode receive
  } else if (topicstr.equals(host+"/climate/"+String(DHW_Setpoint_Name)+"/mode/set")) {
    CommandSucceeded=HandleDHWMode(value.c_str());

  // Handle Enable Hotwater switch command
  } else if (topicstr.equals(CommandTopic(EnableHotWater_Name))) {
    CommandSucceeded=HandleSwitch(&enableHotWater, &mqtt_enable_HotWater, value.c_str());
    if (CommandSucceeded) Info(String(F("Domestic hot water ")) + (enableHotWater ? F("enabled") : F("disabled")));

  // Weather Dependent Mode command
  } else if (topicstr.equals(CommandTopic(Weather_Dependent_Mode_Name))) {
    CommandSucceeded=HandleSwitch(&Weather_Dependent_Mode, &mqtt_Weather_Dependent_Mode, value.c_str());
    if (CommandSucceeded) {
      InitPID();
      Info(String(F("Weather-dependent mode ")) + (Weather_Dependent_Mode ? F("enabled") : F("disabled")));
    }

  // Holiday Mode command
  } else if (topicstr.equals(CommandTopic(Holiday_Mode_Name))) {
    CommandSucceeded=HandleSwitch(&Holiday_Mode, &mqtt_Holiday_Mode, value.c_str());
    if (CommandSucceeded) {
      InitPID();
      Info(String(F("Holiday mode ")) + (Holiday_Mode ? F("enabled") : F("disabled")));
    }

  // Handle debug switch command
  } else if (topicstr.equals(CommandTopic(Debug_Name))) {
    CommandSucceeded=handleMQTTLogLevel(LogLevel::Debug, mqtt_debug, value.c_str());

  // Handle info switch command
  } else if (topicstr.equals(CommandTopic(Info_Name))) {
    CommandSucceeded=handleMQTTLogLevel(LogLevel::Info, mqtt_infotomqtt, value.c_str());

  // Handle bidirectional reference room compensation switch command
  } else if (topicstr.equals(CommandTopic(BidirectionalReferenceRoomCompensation_Name))) {
    CommandSucceeded=HandleSwitch(&BidirectionalReferenceRoomCompensation, &mqtt_BidirectionalReferenceRoomCompensation, value.c_str());
    if (CommandSucceeded) Info(String(F("Bidirectional reference-room compensation ")) +
                               (BidirectionalReferenceRoomCompensation ? F("enabled") : F("disabled")));

  // DHW Setpoint temperature commands
  } else if (topicstr.equals(SetpointCommandTopic(DHW_Setpoint_Name))) {
    float newSetpoint = String(payloadstr).toFloat();
    if (fabs(dhw_SetPoint - newSetpoint) > 0.001) {
      dhw_SetPoint = newSetpoint;
      Info(String(F("DHW setpoint changed to ")) + String(dhw_SetPoint, 1) + F(" C"));
    }
    DelayedSaveConfig();
    CommandSucceeded=true; // we handled the command

  // MQTT temperature received
  } else if (topicstr.equals(mqtttemptopic)) {
    noteMQTTTemperaturePayload(value, false);
    SetMQTTTemperature(value.toFloat()); // Just try to convert

  // MQTT outsidetemperature received
  } else if (topicstr.equals(mqttoutsidetemptopic)) {
    noteMQTTTemperaturePayload(value, true);
    SetMQTTOutsideTemperature(value.toFloat()); // Just try to convert

  // Boiler Vars
  } else if (topicstr.equals(NumberCommandTopic(MinBoilerTemp_Name))) {
    CommandSucceeded = SetBoilerVar(MinBoilerTemp, payloadstr);
  } else if (topicstr.equals(NumberCommandTopic(MaxBoilerTemp_Name))) {
    CommandSucceeded = SetBoilerVar(MaxBoilerTemp, payloadstr);
  } else if (topicstr.equals(NumberCommandTopic(MinimumTempDifference_Name))) {
    CommandSucceeded = SetBoilerVar(minimumTempDifference, payloadstr);
  } else if (topicstr.equals(NumberCommandTopic(FrostProtectionSetPoint_Name))) {
    CommandSucceeded = SetBoilerVar(FrostProtectionSetPoint, payloadstr);
  } else if (topicstr.equals(NumberCommandTopic(BoilerTempAtPlus20_Name))) {
    CommandSucceeded = SetBoilerVar(BoilerTempAtPlus20, payloadstr);
  } else if (topicstr.equals(NumberCommandTopic(BoilerTempAtMinus10_Name))) {
    CommandSucceeded = SetBoilerVar(BoilerTempAtMinus10, payloadstr);
  } else if (topicstr.equals(NumberCommandTopic(SwitchHeatingOffAt_Name))) {
    CommandSucceeded = SetBoilerVar(SwitchHeatingOffAt, payloadstr);
  } else if (topicstr.equals(NumberCommandTopic(ReferenceRoomCompensation_Name))) {
    CommandSucceeded = SetBoilerVar(ReferenceRoomCompensation, payloadstr);
  } else if (topicstr.equals(NumberCommandTopic(KP_Name))) {
    CommandSucceeded = SetBoilerVar(KP, payloadstr);
  } else if (topicstr.equals(NumberCommandTopic(KI_Name))) {
    CommandSucceeded = SetBoilerVar(KI, payloadstr);
  } else if (topicstr.equals(NumberCommandTopic(KD_Name))) {
    CommandSucceeded = SetBoilerVar(KD, payloadstr);
  } else if (topicstr.equals(String(host)+"/select/"+String(Curvature_Name)+"/set")) {
    int newCurvature = getCurvatureIntFromString(payloadstr);
    if (newCurvature != Curvature) {
      Curvature = newCurvature;
      Info(String(F("Weather-control curvature changed to ")) + getCurvatureStringFromInt(Curvature));
    }
    DelayedSaveConfig();
    CommandSucceeded=true;
  } else if (topicstr.equals(String(host)+"/text/"+String(MQTT_TempTopic_Name)+"/set")) {
    CommandSucceeded = handleMQTTTopicChange(mqtttemptopic, value);
    if (CommandSucceeded) Info(String(F("Room temperature MQTT topic changed to ")) + value);
  }
  else if (topicstr.equals(String(host)+"/text/"+String(MQTT_OutsideTempTopic_Name)+"/set")) {
    Info(String(F("Setting outsideTempTopic to "))+payloadstr);
    CommandSucceeded = handleMQTTTopicChange(mqttoutsidetemptopic, value);

  } else if (topicstr.equals(host+"/button/"+String(Reset_Device_Name)+"/set")) {
    if (value.equals("PRESS")) {
      if (millis() - resetButtonSubscribeTime < 5000) {
        Info(F("Ignoring possible retained reset button press message"));
      } else {
        handleReset();
        CommandSucceeded = true;
      }
    }

  // Unknown topic (this code should never be reached, indicates programming logic error)  
  } else {
    LogMQTT(topicstr.c_str(),payloadstr,String(length).c_str(),"unknown topic");
  }
  if (CommandSucceeded) {
    Debug(String(F("Command succeeded for topic ["))+topicstr+F("]"));
  } else {
    Debug(String(F("Command failed for topic ["))+topicstr+F("]"));
  }
}

void SubScribeToDomoticz() {
  mqttSubscribe(domoticzoutputtopic.c_str());
}

void reconnect()
{
  if (usemqtt) {
    if (WiFi.status() != WL_CONNECTED) {
      Error(F("WiFi not connected, can't connect to MQTT broker"));
      return;
    }
    if (!mqttConnected()) {
      Debug(F("Attempting MQTT connection..."));
      bool mqttconnected = mqttConnect(mqttserver.c_str(), mqttport);
      if (mqttconnected) {
        sensorIndex = 0;
        firstPublishDone = false;
        PublishAllMQTTSensors();
        Info(F("Succesfully (re)connected, starting operations"));
      } else {
        Error(String(F("MQTT connection failed, rc=")) + String(mqttConnectError()));
      }
    }
  }
}

void addDeviceToJson(JsonDocument *json) {
  JsonObject dev = (*json)[F("dev")].to<JsonObject>();
  String MAC = WiFi.macAddress();
  MAC.replace(":", "");
  dev[F("ids")] = MAC;
  dev[F("name")] = host;
  dev[F("sw")] = String(host)+F("_")+F(__DATE__)+F("_")+F(__TIME__);
  dev[F("mdl")] = F("d1_mini");
  dev[F("mf")] = F("espressif");
  dev[F("cu")] = String(F("http://"))+WiFi.localIP().toString()+F("/");  
}

// Generic helper to publish MQTT discovery config messages
void publishMQTTDiscoveryConfig(const char* component_type, const char* uniquename, JsonDocument& json) {
  String discoveryTopic = String(mqttautodiscoverytopic) + "/" + String(component_type) + "/" + host + "/" + String(uniquename) + F("/config");
  json[F("name")] = uniquename;
  json[F("unique_id")] = host + "_" + String(uniquename);
  json[F("availability_topic")] = mqttWillTopic();
  addDeviceToJson(&json);
  if (!mqttPublishJson(discoveryTopic, json, mqttpersistence)) {
    Error(String(F("Failed to publish MQTT discovery: ")) + discoveryTopic);
  }
}

void PublishMQTTSwitch(const char* uniquename)
{
  Debug(String(F("Publishing switch: ")) + uniquename);
  JsonDocument json;
  json[F("cmd_t")] = CommandTopic(uniquename);
  json[F("stat_t")] = LightStateTopic(uniquename);
  publishMQTTDiscoveryConfig("light", uniquename, json);
  mqttSubscribe(CommandTopic(uniquename).c_str());
}

bool UpdateMQTTSwitch(const char* uniquename, bool& currentValue, bool newValue, bool force)
{
  if (skipUpdate(force)) return false;
  if (force || currentValue != newValue) {
    if (networkReady()) {
      mqttPublish(LightStateTopic(uniquename).c_str(), newValue?"ON":"OFF", mqttpersistence);
    }
    currentValue = newValue;
    return true;
  }
  return false;
}

void PublishMQTTButton(const char* uniquename)
{
  Debug(String(F("Publishing button: ")) + uniquename);
  JsonDocument json;
  json[F("cmd_t")] = host+F("/button/")+String(uniquename)+F("/set");
  json[F("payload_press")] = F("PRESS");
  publishMQTTDiscoveryConfig("button", uniquename, json);
  mqttSubscribe((host+F("/button/")+String(uniquename)+F("/set")).c_str());
  if (String(uniquename).equals(String(Reset_Device_Name))) {
    resetButtonSubscribeTime = millis();
  }
}

void PublishMQTTBinarySensor(const char* uniquename, const char* deviceclass)
{
  Debug(String(F("Publishing binary sensor: ")) + uniquename);
  JsonDocument json;
  json[F("stat_t")] = BinarySensorStateTopic(uniquename);
  json[F("payload_on")] = true;
  json[F("payload_off")] = false;
  json[F("val_tpl")] = F("{{ value_json.value }}");
  if (!String(deviceclass).equals("None")) {
    json[F("device_class")] = deviceclass;
  }
  publishMQTTDiscoveryConfig("binary_sensor", uniquename, json);
}

void UpdateMQTTBinarySensor(const char* uniquename, bool& currentValue, bool newValue, bool force)
{
  if (skipUpdate(force)) return;
  if (force || currentValue != newValue) {
    if (networkReady()) {
      JsonDocument json;
      json[F("value")] = newValue;
      mqttPublishJson(BinarySensorStateTopic(uniquename), json, mqttpersistence);
    }
    currentValue = newValue;
  }
}

void PublishMQTTNumberSensor(const char* uniquename, const char* unit = "", const char* device_class = "")
{
  Debug(String(F("Publishing number sensor: ")) + uniquename);
  JsonDocument json;
  json[F("state_topic")] = SensorStateTopic(uniquename);
  json[F("json_attributes_topic")] = SensorStateTopic(uniquename);
  json[F("value_template")] =  F("{{ value_json.value }}");
  if (strlen(unit) > 0) {
    json[F("unit_of_measurement")] = unit;
  }
  if (strlen(device_class) > 0) {
    json[F("device_class")] = device_class;
  }
  publishMQTTDiscoveryConfig("sensor", uniquename, json);
}



bool UpdateMQTTNumberSensor(const char* uniquename, float& currentValue, float newValue, float tolerance, bool force, bool skipIfZero)
{
  if (skipIfZero && newValue == 0.0f) return false;
  if (skipUpdate(force)) return false;
  if (force || fabs(currentValue - newValue) > tolerance) {
    if (networkReady()) {
      JsonDocument json;
      json[F("value")] =  float(int(newValue*100))/100;
      mqttPublishJson(SensorStateTopic(uniquename), json, mqttpersistence);
    }
    currentValue = newValue;
    return true;
  }
  return false;
}

void PublishMQTTPercentageSensor(const char* uniquename)
{
  Debug(String(F("Publishing percentage sensor: ")) + uniquename);
  JsonDocument json;
  json[F("value_template")] =  F("{{ value_json.value }}");
  json[F("device_class")] = F("power_factor");
  json[F("unit_of_measurement")] = F("%");
  json[F("state_topic")] = SensorStateTopic(uniquename);
  json[F("json_attributes_topic")] = SensorStateTopic(uniquename);
  publishMQTTDiscoveryConfig("sensor", uniquename, json);
}

void UpdateMQTTPercentageSensor(const char* uniquename, float& currentValue, float newValue, bool force)
{
  if (skipUpdate(force)) return;
  if (force || fabs(currentValue - newValue) > 0.01) {
    if (networkReady()) {
      JsonDocument json;
      json[F("value")] = newValue;
      mqttPublishJson(SensorStateTopic(uniquename), json, mqttpersistence);
    }
    currentValue = newValue;
  }
}

void PublishMQTTFaultCodeSensor(const char* uniquename)
{
  Debug(String(F("Publishing fault code sensor: ")) + uniquename);
  JsonDocument json;
  json[F("value_template")] =  F("{{ value_json.value }}");
  json[F("unit_of_measurement")] = F("");
  json[F("state_topic")] = SensorStateTopic(uniquename);
  json[F("json_attributes_topic")] = SensorStateTopic(uniquename);
  publishMQTTDiscoveryConfig("sensor", uniquename, json);
}

void UpdateMQTTFaultCodeSensor(const char* uniquename, unsigned char& currentValue, unsigned char newValue, bool force)
{
  if (skipUpdate(force)) return;
  if (force || currentValue != newValue) {
    if (networkReady()) {
      JsonDocument json;
      json[F("value")] = newValue;
      mqttPublishJson(SensorStateTopic(uniquename), json, mqttpersistence);
    }
    currentValue = newValue;
  }
}

void PublishMQTTSetpoint(const char* uniquename, int mintemp, int maxtemp, bool includeCooling)
{
  Debug(String(F("Publishing setpoint: ")) + uniquename);
  JsonDocument json;
  json[F("min_temp")] = mintemp;
  json[F("max_temp")] = maxtemp;
  json[F("temp_cmd_t")] = ClimateStateTopic(uniquename) + F("/cmd_temp");
  json[F("temp_stat_t")] = ClimateStateTopic(uniquename) + F("/state");
  json[F("temp_stat_tpl")] = F("{{value_json.seltemp}}");
  json[F("temp_step")] = 0.5;
  json[F("temp_unit")] = F("C");
  json[F("precision")] = 0.1;
  json[F("curr_temp_t")] = ClimateStateTopic(uniquename) + F("/Air_temperature");
  json[F("curr_temp_tpl")] = F("{{ value_json.value }}");
  JsonArray modes = json[F("modes")].to<JsonArray>();
  modes.add("off");
  modes.add("heat");
  if (includeCooling) {
    modes.add("cool");
    modes.add("auto");
  }
  json[F("mode_stat_t")] = ClimateStateTopic(uniquename) + F("/mode");
  json[F("mode_cmd_t")] = ClimateStateTopic(uniquename) + F("/mode/set");
  json[F("mode_stat_tpl")] =  String(F("{{ {"))+String(OFF)+F(": \"off\", ")+String(HEAT)+F(": \"heat\", ")+String(COOL)+F(": \"cool\", ")+String(AUTO)+F(": \"auto\"}[value_json.value] | default('off') }}");
  publishMQTTDiscoveryConfig("climate", uniquename, json);
  mqttSubscribe((ClimateStateTopic(uniquename) + F("/mode/set")).c_str());
  mqttSubscribe((ClimateStateTopic(uniquename) + F("/cmd_temp")).c_str());
}

void UpdateMQTTSetpointTemperature(const char* uniquename, float value, bool force)
{
  if (skipUpdate(force)) return;
  if (networkReady()) {
    JsonDocument json;
    json[F("value")] = value;
    mqttPublishJson(ClimateStateTopic(uniquename) + F("/Air_temperature"), json, mqttpersistence);
  }
}

void PublishMQTTNumber(const char* uniquename, int min, int max, float step, bool isSlider)
{
  Debug(String(F("Publishing number: ")) + uniquename);
  JsonDocument json;
  json[F("stat_t")] = host+F("/number/")+String(uniquename)+F("/state");
  json[F("cmd_t")] = NumberCommandTopic(uniquename);
  json[F("min")] = min;
  json[F("max")] = max;
  json[F("step")] = step;
  json[F("unit_of_measurement")] = F("°C");
  json[F("mode")] = isSlider ? F("slider") : F("box");
  publishMQTTDiscoveryConfig("number", uniquename, json);
  mqttSubscribe(NumberCommandTopic(uniquename).c_str());
}

bool UpdateMQTTNumber(const char* uniquename, float& currentValue, float newValue, float tolerance, bool force)
{
  if (skipUpdate(force)) return false;
  if (force || fabs(currentValue - newValue) > tolerance) {
    if (networkReady()) {
      mqttPublish((host+F("/number/")+String(uniquename)+F("/state")).c_str(), String(newValue).c_str(), mqttpersistence);
    }
    currentValue = newValue;
    return true;
  }
  return false;
}

void PublishMQTTText(const char* uniquename)
{
  Debug(String(F("Publishing text: ")) + uniquename);
  JsonDocument json;
  json[F("stat_t")] = TextStateTopic(uniquename);
  json[F("cmd_t")] = host+F("/text/")+String(uniquename)+F("/set");
  publishMQTTDiscoveryConfig("text", uniquename, json);
  mqttSubscribe((host+F("/text/")+String(uniquename)+F("/set")).c_str());
}

void UpdateMQTTText(const char* uniquename, String& currentValue, String newValue, bool force)
{
  if (skipUpdate(force)) return;
  if (force || !newValue.equals(currentValue)) {
    if (networkReady()) {
      mqttPublish(TextStateTopic(uniquename).c_str(), newValue.c_str(), mqttpersistence);
    }
  }
  currentValue = newValue;
}

void PublishMQTTTextSensor(const char* uniquename)
{
  Debug(String(F("Publishing text sensor: ")) + uniquename);
  JsonDocument json;
  json[F("stat_t")] = SensorStateTopic(uniquename);
  json[F("value_template")] = F("{{ value_json.value }}");
  publishMQTTDiscoveryConfig("sensor", uniquename, json);
}

bool UpdateMQTTTextSensor(const char* uniquename, const char* value, bool force)
{
  if (skipUpdate(force)) return false;
  if (networkReady()) {
    JsonDocument json;
    json[F("value")] = value;
    return mqttPublishJson(SensorStateTopic(uniquename), json, mqttpersistence);
  }
  return false;
}


void PublishMQTTCurvatureSelect(const char* uniquename)
{
  Debug(String(F("Publishing curvature select: ")) + uniquename);
  JsonDocument json;
  json[F("stat_t")] = SelectStateTopic(uniquename);
  json[F("cmd_t")] = host+F("/select/")+String(uniquename)+F("/set");
  json[F("val_tpl")] = F("{{ value_json.curvature }}");
  JsonArray options = json[F("options")].to<JsonArray>();
  options.add("none");
  options.add("small");
  options.add("medium");
  options.add("large");
  options.add("extralarge");
  publishMQTTDiscoveryConfig("select", uniquename, json);
  mqttSubscribe((host+F("/select/")+String(uniquename)+F("/set")).c_str());
}

void UpdateMQTTCurvatureSelect(const char* uniquename, int value, bool force)
{
  if (skipUpdate(force)) return;
  if (networkReady()) {
    JsonDocument json;
    json[F("curvature")] = getCurvatureStringFromInt(value);
    mqttPublishJson(SelectStateTopic(uniquename), json, mqttpersistence);
  }
}

void UpdateClimateSetpointMode(bool force)
{
  if (skipUpdate(force)) return;
  if (force || !climate_Mode.equals(mqtt_climate_Mode)) {
    if (climate_Mode.equals("off")) {
      UpdateMQTTSetpointMode(Climate_Name, OFF, force);
    } else if (climate_Mode.equals("heat")) {
      UpdateMQTTSetpointMode(Climate_Name, HEAT, force);
    } else if (climate_Mode.equals("cool")) {
      UpdateMQTTSetpointMode(Climate_Name, COOL, force);
    } else if (climate_Mode.equals("auto")) {
      UpdateMQTTSetpointMode(Climate_Name, AUTO, force);
    }
    mqtt_climate_Mode = climate_Mode;
  }
}

void UpdateMQTTSetpointMode(const char* uniquename, int value, bool force)
{
  if (skipUpdate(force)) return;
  if (networkReady()) {
    JsonDocument json;
    json[F("value")] = value;
    mqttPublishJson(ClimateStateTopic(uniquename) + F("/mode"), json, mqttpersistence);
  }
}


bool UpdateMQTTSetpoint(const char* uniquename, float& currentValue, float newValue, bool force)
{
  if (skipUpdate(force)) return false;
  if (force || fabs(currentValue - newValue) > 0.01) {
    if (networkReady()) {
      JsonDocument json;
      json[F("seltemp")] = newValue;
      mqttPublishJson(ClimateStateTopic(uniquename) + F("/state"), json, mqttpersistence);
    }
    currentValue = newValue;
    return true;
  }
  return false;
}

void updateTime() {
  ms+=(unsigned long)(millis()-previousMillis);
  if (ms>= 1000)
  {
    ms -= 1000;
    s++;
    if (s > 59)
    {
      s = 0;
      m++;
      if (m > 59)
      {
        m = 0;
        h++;
        if (h > 23) 
        {
          h = 0;
          d++;
          if (d>364)
          {
            y++;
          }
        }
      }
    }
  }
  previousMillis=millis();
}

unsigned long getUptimeSeconds() {
  return (unsigned long)y * 365 * 24 * 3600 + (unsigned long)d * 24 * 3600 + (unsigned long)h * 3600 + (unsigned long)m * 60 + s;
}

String getUptimeString() {
  unsigned long total_seconds = getUptimeSeconds();
  unsigned long days    = total_seconds / 86400;
  unsigned long hours   = (total_seconds % 86400) / 3600;
  unsigned long minutes = (total_seconds % 3600) / 60;
  unsigned long seconds = total_seconds % 60;

  String timeStr = "";
  if (hours < 10) timeStr += "0";
  timeStr += String(hours) + ":";
  if (minutes < 10) timeStr += "0";
  timeStr += String(minutes) + ":";
  if (seconds < 10) timeStr += "0";
  timeStr += String(seconds);

  if (days == 0) return timeStr;
  return String(days) + F(" days, ") + timeStr;
}

void SubscribeToTempTopics() {
  if (mqtttemptopic.toInt() > 0 || mqttoutsidetemptopic.toInt() > 0) {
    SubScribeToDomoticz();
  }
  if (mqtttemptopic.length()>0 && mqtttemptopic.toInt()==0) {
    Debug(String(F("Subscribing to temperature topic: ")) + mqtttemptopic);
    mqttSubscribe(mqtttemptopic.c_str());
  }
  if (mqttoutsidetemptopic.length()>0 && mqttoutsidetemptopic.toInt()==0) {
    Debug(String(F("Subscribing to outside temperature topic: ")) + mqttoutsidetemptopic);
    mqttSubscribe(mqttoutsidetemptopic.c_str());
  }
}

bool PublishAllMQTTSensors()
{
  isPublishingAllSensors = true;
  if (sensorIndex == 0) {
    mqttSubscriptionFailed = false;
    lastMQTTSubscriptionAttempt = millis();
    Info(F("Start publishing MQTT sensors and values"));
  }
  using PublishStep = void (*)();
  static const PublishStep steps[] = {
    []() { SubscribeToTempTopics(); },
    []() {
      PublishMQTTNumberSensor(Boiler_Temperature_Name, "°C", "temperature");
      UpdateMQTTNumberSensor(Boiler_Temperature_Name, mqtt_boiler_Temperature, boiler_Temperature, 0.09, true, true);
    },
    []() {
      PublishMQTTNumberSensor(DHW_Temperature_Name, "°C", "temperature");
      UpdateMQTTNumberSensor(DHW_Temperature_Name, mqtt_dhw_Temperature, dhw_Temperature, 0.09, true);
    },
    []() {
      PublishMQTTNumberSensor(Return_Temperature_Name, "°C", "temperature");
      UpdateMQTTNumberSensor(Return_Temperature_Name, mqtt_return_Temperature, return_Temperature, 0.09, true);
    },
    []() {
      PublishMQTTNumberSensor(Thermostat_Temperature_Name, "°C", "temperature");
      UpdateMQTTNumberSensor(Thermostat_Temperature_Name, mqtt_currentTemperature, currentTemperature, 0.09, true);
    },
    []() {
      PublishMQTTNumberSensor(Outside_Temperature_Name, "°C", "temperature");
      UpdateMQTTNumberSensor(Outside_Temperature_Name, mqtt_outside_Temperature, outside_Temperature, 0.09, true, true);
    },
    []() {
      PublishMQTTNumberSensor(OT_Outside_Temperature_Name, "°C", "temperature");
      UpdateMQTTNumberSensor(OT_Outside_Temperature_Name, mqtt_OT_outside_Temperature, OT_outside_Temperature, 0.09, true);
    },
    []() {
      PublishMQTTNumberSensor(Pressure_Name, "bar", "pressure");
      UpdateMQTTNumberSensor(Pressure_Name, mqtt_pressure, pressure, 0.009, true);
    },
    []() {
      PublishMQTTPercentageSensor(Modulation_Name);
      UpdateMQTTPercentageSensor(Modulation_Name, mqtt_modulation, modulation, true);
    },
    []() {
      PublishMQTTFaultCodeSensor(FaultCode_Name);
      UpdateMQTTFaultCodeSensor(FaultCode_Name, mqtt_FaultCode, FaultCode, true);
    },
    []() {
      PublishMQTTFaultCodeSensor(OemFaultCode_Name);
      UpdateMQTTFaultCodeSensor(OemFaultCode_Name, mqtt_OemFaultCode, OemFaultCode, true);
    },
    []() {
      PublishMQTTNumberSensor(P_Name);
      UpdateMQTTNumberSensor(P_Name, mqtt_p, P, 0.01, true);
    },
    []() {
      PublishMQTTNumberSensor(I_Name);
      UpdateMQTTNumberSensor(I_Name, mqtt_i, I, 0.01, true);
    },
    []() {
      PublishMQTTNumberSensor(D_Name);
      UpdateMQTTNumberSensor(D_Name, mqtt_d, D, 0.01, true);
    },
    []() {
      PublishMQTTBinarySensor(FlameActive_Name, "heat");
      UpdateMQTTBinarySensor(FlameActive_Name, mqtt_Flame, Flame, true);
    },
    []() {
      PublishMQTTBinarySensor(FaultActive_Name, "problem");
      UpdateMQTTBinarySensor(FaultActive_Name, mqtt_Fault, Fault, true);
    },
    []() {
      PublishMQTTBinarySensor(DiagnosticActive_Name, "problem");
      UpdateMQTTBinarySensor(DiagnosticActive_Name, mqtt_Diagnostic, Diagnostic, true);
    },
    []() {
      PublishMQTTBinarySensor(CoolingActive_Name, "heat");
      UpdateMQTTBinarySensor(CoolingActive_Name, mqtt_Cooling, Cooling, true);
    },
    []() {
      PublishMQTTBinarySensor(CentralHeatingActive_Name, "heat");
      UpdateMQTTBinarySensor(CentralHeatingActive_Name, mqtt_CentralHeating, CentralHeating, true);
    },
    []() {
      PublishMQTTBinarySensor(HotWaterActive_Name, "heat");
      UpdateMQTTBinarySensor(HotWaterActive_Name, mqtt_HotWater, HotWater, true);
    },
    []() {
      PublishMQTTBinarySensor(FrostProtectionActive_Name, "cold");
      UpdateMQTTBinarySensor(FrostProtectionActive_Name, mqtt_FrostProtectionActive, FrostProtectionActive, true);
    },
    []() {
      PublishMQTTBinarySensor(RoomTemperatureAvailable_Name, "None");
      UpdateMQTTBinarySensor(RoomTemperatureAvailable_Name, mqtt_RoomTemperatureAvailable, roomTemperatureAvailable(), true);
    },
    []() {
      PublishMQTTBinarySensor(OutsideTemperatureAvailable_Name, "None");
      UpdateMQTTBinarySensor(OutsideTemperatureAvailable_Name, mqtt_OutsideTemperatureAvailable, outsideTemperatureAvailable(), true);
    },
    []() {
      PublishMQTTSwitch(EnableHotWater_Name);
      UpdateMQTTSwitch(EnableHotWater_Name, mqtt_enable_HotWater, enableHotWater, true);
    },
    []() {
      PublishMQTTSwitch(Weather_Dependent_Mode_Name);
      UpdateMQTTSwitch(Weather_Dependent_Mode_Name, mqtt_Weather_Dependent_Mode, Weather_Dependent_Mode, true);
    },
    []() {
      PublishMQTTSwitch(Holiday_Mode_Name);
      UpdateMQTTSwitch(Holiday_Mode_Name, mqtt_Holiday_Mode, Holiday_Mode, true);
    },
    []() {
      PublishMQTTSwitch(Debug_Name);
      UpdateMQTTSwitch(Debug_Name, mqtt_debug, debug, true);
    },
    []() {
      PublishMQTTSwitch(Info_Name);
      UpdateMQTTSwitch(Info_Name, mqtt_infotomqtt, infotomqtt, true);
    },
    []() {
      PublishMQTTSetpoint(DHW_Setpoint_Name, 10, 90, false);
      UpdateMQTTSetpoint(DHW_Setpoint_Name, mqtt_dhw_setpoint, dhw_SetPoint, true);
      UpdateMQTTSetpointTemperature(DHW_Setpoint_Name, dhw_Temperature, true);
      UpdateMQTTSetpointMode(DHW_Setpoint_Name, enableHotWater ? 1 : 0, true);
    },
    []() {
      PublishMQTTSetpoint(Climate_Name, 5, 30, true);
      UpdateMQTTSetpoint(Climate_Name, mqtt_climate_setpoint, climate_SetPoint, true);
      UpdateMQTTSetpointTemperature(Climate_Name, mqttTemperature, true);
      UpdateClimateSetpointMode(true);
    },
    []() {
      PublishMQTTNumber(MinBoilerTemp_Name, 10, 50, 0.5, true);
      UpdateMQTTNumber(MinBoilerTemp_Name, mqtt_minboilertemp, MinBoilerTemp, 0.5, true);
    },
    []() {
      PublishMQTTNumber(MaxBoilerTemp_Name, 30, 90, 0.5, true);
      UpdateMQTTNumber(MaxBoilerTemp_Name, mqtt_maxboilertemp, MaxBoilerTemp, 0.5, true);
    },
    []() {
      PublishMQTTNumber(MinimumTempDifference_Name, 0, 20, 0.5, true);
      UpdateMQTTNumber(MinimumTempDifference_Name, mqtt_minimumTempDifference, minimumTempDifference, 0.5, true);
    },
    []() {
      PublishMQTTNumber(FrostProtectionSetPoint_Name, 0, 90, 0.5, true);
      UpdateMQTTNumber(FrostProtectionSetPoint_Name, mqtt_FrostProtectionSetPoint, FrostProtectionSetPoint, 0.5, true);
    },
    []() {
      PublishMQTTNumber(BoilerTempAtPlus20_Name, 10, 90, 0.5, true);
      UpdateMQTTNumber(BoilerTempAtPlus20_Name, mqtt_BoilerTempAtPlus20, BoilerTempAtPlus20, 0.5, true);
    },
    []() {
      PublishMQTTNumber(BoilerTempAtMinus10_Name, 10, 90, 0.5, true);
      UpdateMQTTNumber(BoilerTempAtMinus10_Name, mqtt_BoilerTempAtMinus10, BoilerTempAtMinus10, 0.5, true);
    },
    []() {
      PublishMQTTNumber(SwitchHeatingOffAt_Name, 10, 90, 0.5, true);
      UpdateMQTTNumber(SwitchHeatingOffAt_Name, mqtt_SwitchHeatingOffAt, SwitchHeatingOffAt, 0.5, true);
    },
    []() {
      PublishMQTTNumber(ReferenceRoomCompensation_Name, 0, 30, 0.5, true);
      UpdateMQTTNumber(ReferenceRoomCompensation_Name, mqtt_ReferenceRoomCompensation, ReferenceRoomCompensation, 0.5, true);
    },
    []() {
      PublishMQTTNumber(KP_Name, 0, 50, 1, false);
      UpdateMQTTNumber(KP_Name, mqtt_kp, KP, 0.01, true);
    },
    []() {
      PublishMQTTNumber(KI_Name, 0, 1, 0.01, false);
      UpdateMQTTNumber(KI_Name, mqtt_ki, KI, 0.01, true);
    },
    []() {
      PublishMQTTNumber(KD_Name, 0, 5, 0.1, false);
      UpdateMQTTNumber(KD_Name, mqtt_kd, KD, 0.01, true);
    },
    []() {
      PublishMQTTCurvatureSelect(Curvature_Name);
      UpdateMQTTCurvatureSelect(Curvature_Name, Curvature, true);
    },
    []() {
      PublishMQTTText(MQTT_TempTopic_Name);
      UpdateMQTTText(MQTT_TempTopic_Name, mqtt_mqtttemptopic, mqtttemptopic, true);
    },
    []() {
      PublishMQTTText(MQTT_OutsideTempTopic_Name);
      UpdateMQTTText(MQTT_OutsideTempTopic_Name, mqtt_mqttoutsidetemptopic, mqttoutsidetemptopic, true);
    },
    []() { PublishMQTTTextSensor(Log_Name); },
    []() {
      PublishMQTTTextSensor(IP_Address_Name);
      UpdateMQTTTextSensor(IP_Address_Name, currentIP.c_str(), true);
    },
    []() {
      PublishMQTTNumberSensor(WiFi_RSSI_Name, "dBm");
      UpdateMQTTNumberSensor(WiFi_RSSI_Name, mqtt_wifi_rssi, (float)WiFi.RSSI(), 2.0, true);
    },
    []() {
      PublishMQTTNumberSensor(Boiler_Setpoint_Temperature_Name, "°C", "temperature");
      UpdateMQTTNumberSensor(Boiler_Setpoint_Temperature_Name, mqtt_boiler_setpoint, boiler_SetPoint, 0.09, true);
    },
    []() { PublishMQTTButton(Reset_Device_Name); },
    []() {
      PublishMQTTTextSensor(Uptime_Name);
      UpdateMQTTTextSensor(Uptime_Name, getUptimeString().c_str(), true);
    },
    []() {
      PublishMQTTNumberSensor(Free_Heap_Name, "B");
      UpdateMQTTNumberSensor(Free_Heap_Name, mqtt_free_heap, ESP.getFreeHeap(), 0.0, true);
    },
    []() {
      PublishMQTTSwitch(BidirectionalReferenceRoomCompensation_Name);
      UpdateMQTTSwitch(BidirectionalReferenceRoomCompensation_Name, mqtt_BidirectionalReferenceRoomCompensation, BidirectionalReferenceRoomCompensation, true);
    }
  };

  const int stepCount = sizeof(steps) / sizeof(steps[0]);
  for (int i = 0; i < MQTTDiscoverySensorsPerLoop && sensorIndex < stepCount; i++) {
    steps[sensorIndex++]();
  }

  if (sensorIndex < stepCount) {
    return false;
  }

  sensorIndex = 0;
  if (mqttSubscriptionFailed) {
    Error(F("MQTT subscriptions incomplete; retrying discovery"));
  } else {
    Info(F("MQTT sensor publishing completed; all values sent"));
  }
  isPublishingAllSensors = false;
  firstPublishDone = true;
  return true;
}


void connectWifiOrStartAP()
{
  wifiModeHandler = WiFi.onWiFiModeChange([](const WiFiEventModeChange& event) {
    Debug(String(F("WiFi mode changed: ")) + String((int)event.oldMode) + F(" -> ") +
          String((int)event.newMode) + F(" (0=off, 1=station, 2=AP, 3=both)"));
  });
  wifiConnectedHandler = WiFi.onStationModeConnected([](const WiFiEventStationModeConnected& event) {
    Info(String(F("WiFi station connected on channel ")) + String((unsigned int)event.channel) +
         F("; waiting for IP"));
  });
  wifiDisconnectedHandler = WiFi.onStationModeDisconnected([](const WiFiEventStationModeDisconnected& event) {
    Error(String(F("WiFi station disconnected, reason code ")) + String((int)event.reason));
  });
  wifiGotIPHandler = WiFi.onStationModeGotIP([](const WiFiEventStationModeGotIP& event) {
    Info(String(F("WiFi station obtained IP: ")) + event.ip.toString());
  });
  hotspotClientConnectedHandler = WiFi.onSoftAPModeStationConnected([](const WiFiEventSoftAPModeStationConnected&) {
    Debug(String(F("Hotspot client connected, channel ")) + String(WiFi.channel()));
  });
  hotspotClientDisconnectedHandler = WiFi.onSoftAPModeStationDisconnected([](const WiFiEventSoftAPModeStationDisconnected&) {
    Debug(String(F("Hotspot client disconnected, channel ")) + String(WiFi.channel()));
  });

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.hostname(host.c_str());
  Info(String(F("Starting WiFi connection using ")) +
       (wifissid.length() > 0 ? F("configured") : F("previously stored")) + F(" credentials"));
  if (wifissid.length() > 0) {
    WiFi.begin(wifissid.c_str(), wifipass.c_str());
  } else {
    WiFi.begin(); // fall back on credentials previously stored in flash
  }
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_CONNECT_TIMEOUT_MS) {
    delay(250);
    ESP.wdtFeed();
  }
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  Error(String(F("WiFi connection timed out (status ")) + String((int)WiFi.status()) +
        F("), starting open hotspot"));
  if (!WiFi.mode(WIFI_AP_STA) || !WiFi.softAP(F("domesphelper"))) {
    Error(F("Failed to start WiFi hotspot"));
    return;
  }
  previousWifiAutoReconnect = WiFi.getAutoReconnect();
  if (!WiFi.setAutoReconnect(false)) {
    Error(F("Failed to disable automatic WiFi reconnect while hotspot is active"));
  }
  apWifiRetryInProgress = !WiFi.disconnect(false, false);
  if (apWifiRetryInProgress) {
    Error(F("Failed to stop the initial WiFi connection attempt"));
  }
  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  if (!dnsServer.start(53, "*", WiFi.softAPIP())) {
    Error(F("Failed to start captive portal DNS"));
  }
  apMode = true;
  lastWifiRetryMillis = millis();
  Info(String(F("Hotspot started, IP ")) + WiFi.softAPIP().toString() +
       F(", channel ") + String(WiFi.channel()));
}

// The setup code
void setup()
{
  // start Serial port for logging purposes
  Serial.begin(115200);

  //read configuration from FS json
  if (LittleFS.begin()) {
    Debug(F("mounted file system"));
    readConfig();
    if (!recentLogs.resize(logBufferKB * 1024)) {
      Error(F("Not enough memory for the configured log buffer"));
    }
  } else {
    Error(F("failed to mount FS"));
  }
  //end read
  Info(String(F("\nDomEspHelper, compile date ")) + compile_date);
  Info(String(F("Reset reason: ")) + ESP.getResetReason());
  
  // Connect to wifi, or start the open hotspot with captive portal
  connectWifiOrStartAP();

  // start NTP client
  timeClient.begin();

  if (MDNS.begin(host.c_str())) {
    Info(F("MDNS responder started"));
  }
  // Log IP adress
  Info(String(F("IP address: ")) + WiFi.localIP().toString());

  // Register commands on webserver
  server.on(F("/generate_204"), handleNotFound);
  server.on(F("/hotspot-detect.html"), handleNotFound);
  server.on(F("/ResetWifiCredentials"), handleResetWifiCredentials);
  server.on(F("/GetSensors"),handleGetSensors);
  server.on(F("/info"), handleGetInfo);
  server.on(F("/logs"), HTTP_GET, handleLogs);
  server.on(F("/loglevel"), HTTP_POST, handleSetLogLevel);
  server.on(F("/getconfig"), handleGetConfig);
  server.on(F("/wifiscan"), HTTP_POST, handleStartWifiScan);
  server.on(F("/wifiscan"), HTTP_GET, handleWifiScanResults);
  server.on(F("/saveconfig"), handleSaveConfig);
  server.on(F("/removeconfig"), handleRemoveConfig);
  server.on(F("/reset"), handleReset);
  server.on(F("/command"), handleCommand); 
  server.on(F("/upload"), HTTP_GET, sendUploadForm);  
  server.on(F("/upload"), HTTP_POST, [](){ server.send(200); }, handleFileUpload);
  server.on(F("/config.json"), handleConfigJsonFile); // serve config.json from file, masking password
  server.on(F("/dir"), HTTP_GET, []() {
    if (!serveFile("/directory.html")) sendUploadPage(F("Directory page not found. Upload the missing file."));
  });
  server.on(F("/api/files"), HTTP_GET, handleFiles);
  server.on(F("/api/rename"), HTTP_POST, handleRenameFile);
  server.on(F("/api/delete"), HTTP_POST, handleDeleteFile);
  server.on("/delete", handleDelete);
  server.onNotFound(handleNotFound);

  // Initialize OTA
  // Port defaults to 8266
  // ArduinoOTA.setPort(8266);

  // Set hostname & PAssword for OTA
  ArduinoOTA.setHostname(host.c_str());
  ArduinoOTA.setPassword(OTA_PASSWORD);

  ArduinoOTA.onStart([]() {
    if (ArduinoOTA.getCommand() == U_FLASH) {
      Info(F("OTA: Start updating sketch..."));
    } else { // U_FS
      Info(F("OTA: Start updating filesystem..."));
    }
    OTAUpdateInProgress=true;
  });

  ArduinoOTA.onEnd([]() {
    Info(F("OTA Completed, restarting"));
    OTAUpdateInProgress=false;
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    unsigned int percent = total > 0 ? (unsigned int)((uint64_t)progress * 100 / total) : 0;
    Debug(String(F("OTA Progress: ")) + String(percent) + F("%"));

    // Info line with progress bar at every 2%
    static unsigned int lastLoggedStep = 101;
    unsigned int step = percent / 2;
    if (step != lastLoggedStep) {
      lastLoggedStep = step;
      char bar[51];
      for (unsigned int i = 0; i < 50; i++) bar[i] = i < step ? '#' : '-';
      bar[50] = '\0';
      Info(String(F("OTA progress: [")) + bar + F("] ") + String(percent) + F("%"));
    }
  });
  
  ArduinoOTA.onError([](ota_error_t error) {
    Error(String(F("OTA: Error["))+String(error)+F("]:"));
    if (error == OTA_AUTH_ERROR) {
      Error(F("OTA: Auth Failed"));
    } else if (error == OTA_BEGIN_ERROR) {
      Error(F("OTA: Begin Failed"));
    } else if (error == OTA_CONNECT_ERROR) {
      Error(F("OTA: Connect Failed"));
    } else if (error == OTA_RECEIVE_ERROR) {
      Error(F("OTA: Receive Failed"));
    } else if (error == OTA_END_ERROR) {
      Error(F("OTA: End Failed"));
    }
    OTAUpdateInProgress=false;
  });
  
  ArduinoOTA.begin();
  
  //Start the server
  server.begin();   
  Info(F("Opentherm Helper is waiting for commands"));

  // Enable watchdog timer (5 minutes timeout)
  ESP.wdtEnable(300000); // 5 minutes in milliseconds

  //Init DS18B20 sensor
  sensors.begin();

  // Init builtin led
  pinMode(LED_BUILTIN, OUTPUT);

  // Start OpenTherm
  ot.begin(handleInterrupt);

  espClient.setTimeout(500);   // WiFiClient read timeout in ms
  client.setCallback(MQTTcallback);
}

// Loop Code
void loop()
{
  Debug(F("starting loop"));

  // Check WiFi connection status and log changes
  if (WiFi.status() != WL_CONNECTED) {
    if (!wifiConnectionLostLogged) {
      Error(F("WiFi connection lost"));
      wifiConnectionLostLogged = true;
    }
  } else {
    if (wifiConnectionLostLogged) {
      wifiConnectionLostLogged = false;
      Info(String(F("WiFi connection restored, RSSI: ")) + String(WiFi.RSSI()) + F(" dBm"));
    }
  }

  Debug(String(F("WiFi status: ")) + (WiFi.status() == WL_CONNECTED ? F("connected") : F("not connected")) + F(", RSSI: ") + String(WiFi.RSSI()) + F(" dBm"));

#if ENABLE_WIFI_RSSI_RECONNECT
  handleWiFiRSSIReconnect();
#endif

  // Update Timeclient
  if (WiFi.status() == WL_CONNECTED) {
    unsigned long startTime = millis();
    timeClient.update();
    unsigned long updateDuration = millis() - startTime;
    Debug(String(F("timeClient.update() took ")) + String(updateDuration) + F(" milliseconds"));
  } else {
    Debug(F("WiFi not connected, skipping timeClient.update()"));
  }
  
  // handle OTA
  if (WiFi.status() == WL_CONNECTED) {
    unsigned long startTime = millis();
    ArduinoOTA.handle();
    unsigned long handleDuration = millis() - startTime;
    Debug(String(F("ArduinoOTA.handle() took ")) + String(handleDuration) + F(" milliseconds"));
  } else {
    Debug(F("WiFi not connected, skipping ArduinoOTA.handle()"));
  }

  // update Uptime
  updateTime();

  // Check if we have to save the config (wrap-safe millis comparison)
  if ((!ClimateConfigSaved) && ((long)(millis() - t_save_config) >= 0)) {
    SaveConfig();
  }



  // don't do anything if we are doing if OTA upgrade is in progress
  if (!OTAUpdateInProgress) {
    if (millis()-t_heartbeat>heartbeatTickInMillis) {
      //reset tick time
      t_heartbeat=millis();

      // Feed the watchdog
      feedWatchdog();

      // (Re)connect MQTT
      if (WiFi.status() == WL_CONNECTED) {
        if (!mqttConnected()) {
          if (!mqttConnectionLostLogged) {
            Error(F("MQTT connection lost"));
            mqttConnectionLostLogged = true;
          }
          // We are no connected, so try to reconnect
          if (millis()-t_last_mqtt_try_connect>MQTTConnectTimeoutInMillis) {
            reconnect();
            t_last_mqtt_try_connect=millis();
          }
        } else {
          if (mqttConnectionLostLogged) {
            mqttConnectionLostLogged = false;
          }
        }

        if (networkReady()) {
          String newIP = WiFi.localIP().toString();
          if (!currentIP.equals(newIP)) {
            currentIP=newIP;
            UpdateMQTTTextSensor(IP_Address_Name,currentIP.c_str());
            Info(String(F("IP address changed to "))+currentIP);
          }
        }
        
        digitalWrite(LED_BUILTIN, LOW);    // switch the LED on , to indicate we have connection

        // handle MDNS
        unsigned long startTime = millis();
        MDNS.update();
        unsigned long mdnsDuration = millis() - startTime;
        Debug(String(F("MDNS.update() took ")) + String(mdnsDuration) + F(" milliseconds"));
      } else {
        // WiFi niet verbonden, sla netwerkacties over
        Debug(F("WiFi not connected, skipping heartbeat network operations"));
      }
    }

    if (networkReady()) {
      // we are connected, check if we have to resend discovery info
      if (millis()-t_last_mqtt_discovery>MQTTDiscoveryHeartbeatInMillis || sensorIndex > 0 ||
          (mqttSubscriptionFailed && millis()-lastMQTTSubscriptionAttempt>MQTTConnectTimeoutInMillis))
      {
        if (PublishAllMQTTSensors()) {
          t_last_mqtt_discovery = millis();
        }
      }
    }

    // Remember last hour of temperatures (PID calculation needs to be able to determine if temperature is rising or dropping)
    {
      if (insideTemperatureReceived) {
        int CurrentMinute=(millis() % 60000) / 1000;
        insideTempAt[CurrentMinute] = mqttTemperature;   
      }
    }

    // Handle CLimate program
    handleClimateProgram(); 
    
    // Check if we have to communicate steering vars
    CommunicateSteeringVarsToMQTT();

    // Publish free heap every minute
    if (millis() - last_heap_publish > 60000) {
      UpdateMQTTNumberSensor(Free_Heap_Name, mqtt_free_heap, ESP.getFreeHeap(), 0.0, false);
      last_heap_publish = millis();
    }

    // handle openthem commands
    handleOpenTherm();

    if ((long)(millis() - t_last_state_summary) >= 5000) {
      const char* mode = Holiday_Mode ? "holiday" :
                         (Weather_Dependent_Mode ? "weather" : climate_Mode.c_str());
      float roomTemperature = mqtttemptopic.length() == 0 ? currentTemperature : mqttTemperature;
      bool outsideValid = selectOutsideTemperature();
      char outsideTemperature[8];
      snprintf_P(outsideTemperature, sizeof(outsideTemperature),
               outsideValid ? PSTR("%.1f") : PSTR("n/a"),
               outsideValid ? outside_Temperature : 0.0f);

      // Frost protection and faults are only shown while active
      char alerts[24] = "";
      if (FrostProtectionActive) strcat_P(alerts, PSTR(" | FROST"));
      if (Fault) strcat_P(alerts, PSTR(" | FAULT"));

      // e.g. "STATE heat | CH=on CL=off HW=off flame=on | room 19.8>20.0 out 3.8 | ..."
      char state[192];
      snprintf_P(state, sizeof(state),
               PSTR("STATE %s | CH=%s CL=%s HW=%s flame=%s"
               " | room %.1f>%.1f out %s"
               " | boiler %.1f>%.1f dhw %.1f>%.1f ret %.1f"
               " | mod %.0f%% %.2fbar%s"),
               mode,
               CentralHeating ? "on" : (enableCentralHeating ? "req" : "off"),
               Cooling ? "on" : (enableCooling ? "req" : "off"),
               HotWater ? "on" : "off",
               Flame ? "on" : "off",
               roomTemperature, climate_SetPoint,
               outsideTemperature,
               boiler_Temperature, boiler_SetPoint,
               dhw_Temperature, dhw_SetPoint,
               return_Temperature,
               modulation, pressure,
               alerts);
      Info(state);
      Debug(String(F("Heap: free=")) + String(ESP.getFreeHeap()) +
            F(" max block=") + String(ESP.getMaxFreeBlockSize()) +
            F(" frag=") + String(ESP.getHeapFragmentation()) + F("%"));
      t_last_state_summary = millis();
    }

    //Handle incoming webrequests
    if (apMode) {
      static int lastWifiStatus = -1;
      int wifiStatus = static_cast<int>(WiFi.status());
      if (wifiStatus != lastWifiStatus) {
        Debug(String(F("WiFi status while hotspot active: ")) + String(wifiStatus) +
              F("; mode ") + String((int)WiFi.getMode()) +
              F(", channel ") + String(WiFi.channel()) +
              F(", clients ") + String((unsigned int)WiFi.softAPgetStationNum()));
        lastWifiStatus = wifiStatus;
      }
      if (wifiStatus == WL_CONNECTED) {
        Info(String(F("Stopping hotspot because WiFi connected; station IP ")) +
             WiFi.localIP().toString() + F(", clients ") +
             String((unsigned int)WiFi.softAPgetStationNum()));
        if (WiFi.softAPdisconnect(true)) {
          dnsServer.stop();
          apMode = false;
          if (!WiFi.setAutoReconnect(previousWifiAutoReconnect)) {
            Error(F("Failed to restore automatic WiFi reconnect"));
          }
          Info(F("WiFi connected, hotspot stopped"));
        } else {
          Error(F("Failed to stop WiFi hotspot"));
        }
      } else {
        dnsServer.processNextRequest();
        unsigned int hotspotClients = WiFi.softAPgetStationNum();
        if (hotspotClients > 0) {
          lastWifiRetryMillis = millis();
          if (apWifiRetryInProgress) {
            if (WiFi.disconnect(false, false)) {
              apWifiRetryInProgress = false;
              Debug(F("WiFi retry paused while hotspot is in use"));
            } else {
              Error(F("Failed to pause WiFi retry while hotspot is in use"));
            }
          }
        } else if (apWifiRetryInProgress && millis() - lastWifiRetryMillis >= WIFI_CONNECT_TIMEOUT_MS) {
          if (WiFi.disconnect(false, false)) {
            apWifiRetryInProgress = false;
            Error(F("WiFi retry timed out"));
          } else {
            Error(F("Failed to stop timed-out WiFi retry"));
          }
        } else if (!apWifiRetryInProgress && millis() - lastWifiRetryMillis >= WIFI_RETRY_INTERVAL_MS) {
          lastWifiRetryMillis = millis();
          if (wifissid.length() > 0) {
            Debug(String(F("Retrying configured WiFi; status ")) + String(wifiStatus) +
                  F(", hotspot channel ") + String(WiFi.channel()) +
                  F(", clients ") + String(hotspotClients));
            apWifiRetryInProgress = true;
            WiFi.begin(wifissid.c_str(), wifipass.c_str());
          } else if (WiFi.SSID().length() > 0) {
            Debug(String(F("Retrying stored WiFi; status ")) + String(wifiStatus) +
                  F(", hotspot channel ") + String(WiFi.channel()) +
                  F(", clients ") + String(hotspotClients));
            apWifiRetryInProgress = true;
            WiFi.begin();
          } else {
            Debug(F("WiFi retry skipped: no credentials available"));
          }
        }
      }
    }
    if (wifiScanRequested && WiFi.scanComplete() != WIFI_SCAN_RUNNING &&
        millis() - wifiScanStartedMillis >= 30000UL) {
      WiFi.scanDelete();
      wifiScanRequested = false;
    }
    server.handleClient();

    // handle MQTT
    if (WiFi.status() == WL_CONNECTED) {
      unsigned long startTime = millis();
      mqttPoll();
      unsigned long pollDuration = millis() - startTime;
      Debug(String(F("client.poll() took ")) + String(pollDuration) + F(" milliseconds"));
    } else {
      Debug(F("WiFi not connected, skipping client.poll()"));
    }

  }
}
