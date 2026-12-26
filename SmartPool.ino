/*
 * SUPLA-SmartPool v2.0
 *
 * Przeznaczenie:
 *   Sterownik basenu dla ESP32 z frameworka SUPLA.
 *   Obsluguje: pompe filtracyjna, generator chloru i ozonu, lampę UV-C, ogrzewanie,
 *   oświetlenie oraz termostat HVAC.
 *
 * Główne funkcje:
 *   - Przypisywanie czujników DS18B20 do funkcji (basen, solary, powrotna, powietrze)
 *   - Sterowanie pompy ogrzewania w trybie automatycznym (HVAC) z zależnościami od temperatur
 *   - Harmonogram pompy filtracyjnej z automatycznym uruchamianiem zależnych kanałów (chlor, UV)
 *   - Mieszanie wody – cykliczne włączanie pompy filtracyjnej na zadaną liczbę minut
 *   - Zabezpieczenia (blokady) dla pompy, chloru, ogrzewania i UV
 *   - Powiadomienia SUPLA o stanach zabezpieczenia, uruchomieniu/wyłączeniu pompy i ogrzewania
 *   - Lokalny serwer WWW z formularzem konfiguracji SmartPool
 *   - Aktualizacja firmware przez HTTP (Update Firmware)
 *
 * Struktura kodu:
 *   1. Inkludy i definicje GPIO
 *   2. Stałe i globalne zmienne konfiguracji
 *   3. Inicjalizacja SUPLA i obiektów sterujących (relay, HVAC, sensory)
 *   4. Obsługa EEPROM (wartości zapisywane/odczytywane)
 *   5. Obsługa czujników DS18B20 (scan, przypisywanie, odczyt temperatury)
 *   6. Funkcje pomocnicze (blokady relay, powiadomienia)
 *   7. Obsługa formularza SmartPool (GET/POST) i strony WWW
 *   8. Logika harmonogramu HVAC dla pompy filtracyjnej
 *   9. Logika zależności między relay (chlor, UV zależne od pompy)
 *   10. Logika automatycznej pompy ogrzewania (HVAC)
 *   11. setup() – inicjalizacja układu, SUPLA, relay, sensory, serwer
 *   12. loop() – iteracja SUPLA, obsługa blokad, harmonogramów, pompy ogrzewania, powiadomienia
 */

#include <SuplaDevice.h>
#include <supla/network/esp_wifi.h>
#include <supla/control/relay.h>
#include <supla/control/light_relay.h>
#include <supla/control/button.h>
#include <supla/control/hvac_base.h>
#include <supla/clock/clock.h>
#include <supla/network/html/time_parameters.h>
#include <supla/network/html/hvac_parameters.h>
#include <supla/control/internal_pin_output.h>
#include <supla/device/status_led.h>
#include <supla/control/action_trigger.h>
#include <supla/device/notifications.h>

#include <supla/storage/storage.h>
#include <supla/storage/config.h>
#include <supla/storage/littlefs_config.h>

#include <supla/network/esp_web_server.h>
#include <supla/network/html/device_info.h>
#include <supla/network/html/protocol_parameters.h>
#include <supla/network/html/status_led_parameters.h>
#include <supla/network/html/wifi_parameters.h>
#include <supla/device/supla_ca_cert.h>

#include <HTTPUpdateServer.h>
#include <EEPROM.h>
#include <supla/storage/eeprom.h>

#include <OneWire.h>
#include <DallasTemperature.h>
#include <supla/sensor/thermometer.h>

/*
 * =====================================================
 * DEFINICJE GPIO – ESP32 Relay X8
 * =====================================================
 * STATUS_LED_GPIO      – LED stanu urządzenia
 * BUTTON_CFG_GPIO      – przycisk konfiguracji SUPLA (GPIO 0)
 * RELAY_*_GPIO         – kanały relay (8 + dodatkowy)
 * ONE_WIRE_BUS         – linia OneWire dla czujników DS18B20
 * LIGHT_BUTTON_GPIO    – przycisk do sterowania oświetleniem
 */
#define STATUS_LED_GPIO 23
#define BUTTON_CFG_GPIO 0

#define RELAY_0_GPIO 18   // Zabezpieczenie (główna blokada)
#define RELAY_1_GPIO 32   // Pompa filtracyjna
#define RELAY_2_GPIO 33   // Generator chloru i ozonu
#define RELAY_3_GPIO 25   // Lampa UV-C (LightRelay)
#define RELAY_4_GPIO 26   // Pompa ogrzewania
#define RELAY_5_GPIO 27   // Oświetlenie basenu (LightRelay)
#define RELAY_6_GPIO 14   // Harmonogram pompy filtracyjnej
#define RELAY_7_GPIO 12   // Wolny (dostępny do własnych zastosowań)
#define RELAY_8_GPIO 13   // Wolny (dostępny do własnych zastosowań)

#define ONE_WIRE_BUS 16   // Linia OneWire dla DS18B20
#define LIGHT_BUTTON_GPIO 17  // Przycisk oświetlenia

/*
 * =====================================================
 * WERSJA FIRMWARE
 * =====================================================
 */
const char* const firmware_version = "SmartPool v2.0";

/*
 * =====================================================
 * NAZYWANIE CZUJNIKÓW TEMPERATURY
 * =====================================================
 * SENSOR_NAMES[0] – Woda w basenie (główna temperatura basenu)
 * SENSOR_NAMES[1] – Woda w solarach (temperatura solarów)
 * SENSOR_NAMES[2] – Woda powrotna
 * SENSOR_NAMES[3] – Powietrze
 */
const char* const SENSOR_NAMES[] = {
  "Woda w basenie",
  "Woda w solarach",
  "Woda powrotna",
  "Powietrze"
};
const int SENSOR_COUNT = sizeof(SENSOR_NAMES) / sizeof(SENSOR_NAMES[0]);

/*
 * =====================================================
 * OBIEKTY SUPLA I ZALEŻNE
 * =====================================================
 */
Supla::ESPWifi wifi;
Supla::LittleFsConfig configSupla{2048};
Supla::Eeprom eeprom;
Supla::Device::StatusLed statusLed(STATUS_LED_GPIO, false);
Supla::EspWebServer suplaServer;
HTTPUpdateServer httpUpdater;

/*
 * OneWire i DallasTemperature – obsługa czujników DS18B20
 */
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);

DeviceAddress discoveredAddresses[10];
int discoveredCount = 0;

/*
 * =====================================================
 * OBIEKTY STEROWANIA RELAY I HVAC
 * =====================================================
 * relayLock        – główna blokada (zabezpieczenie)
 * relayPump        – pompa filtracyjna
 * relayChlorine    – generator chloru i ozonu
 * relayUV          – lampa UV-C (LightRelay)
 * relayHeatPump    – pompa ogrzewania
 * relayLight       – oświetlenie basenu (LightRelay)
 * relayHarmonogram – harmonogram pompy filtracyjnej
 * hvacPool         – termostat HVAC basenu
 */
Supla::Control::Relay* relayLock = nullptr;
Supla::Control::Relay* relayPump = nullptr;
Supla::Control::Relay* relayChlorine = nullptr;
Supla::Control::LightRelay* relayUV = nullptr;
Supla::Control::Relay* relayHeatPump = nullptr;
Supla::Control::LightRelay* relayLight = nullptr;
Supla::Control::Relay* relayHarmonogram = nullptr;
Supla::Control::HvacBase* hvacPool = nullptr;

/*
 * =====================================================
 * ZMIENNE KONFIGURACYJNE I STAN
 * =====================================================
 * depChlorine / depUV      – zależność chloru/UV od pompy filtracyjnej
 * lockPump / lockChlorine / lockHeating / lockUV – blokada kanałów
 * schControlDependencies / schEnabled – sterowanie harmonogramami
 * heatPumpStartTime        – czas startu pompy ogrzewania
 * heatPumpRunningInAuto    – flaga: pompa ogrzewania w trybie auto HVAC
 * scheduleBlockNotified    – flaga powiadomienia o zablokowanym harmonogramie pompy
 * heatingBlockNotified     – flaga powiadomienia o zablokowanym ogrzewaniu
 * lastLockNotifState       – ostatni stan powiadomienia zabezpieczenia
 */
bool depChlorine = false;
bool depUV = false;
bool lockPump = false;
bool lockChlorine = false;
bool lockHeating = false;
bool lockUV = false;
bool schControlDependencies = true;
bool schEnabled = true;
unsigned long heatPumpStartTime = 0;
bool heatPumpRunningInAuto = false;
bool scheduleBlockNotified = false;
bool heatingBlockNotified = false;
static bool lastLockNotifState = false;
int32_t chlorResetHours = 0;
unsigned long chlorineRunStartTime = 0;
bool chlorineResetPending = false;
unsigned long chlorineResetOffTime = 0;

/*
 * Zmienne stanu mieszania wody
 * mixPumpActive          – czy pompa działa w trybie mieszania wody
 * mixPumpOnTime          – czas uruchomienia pompy w trybie mieszania
 * mixNextCycleTime       – czas następnego cyklu mieszania
 * scheduleDisabledNotified – flaga powiadomienia o wyłączonym harmonogramie
 */
bool mixPumpActive = false;
unsigned long mixPumpOnTime = 0;
unsigned long mixNextCycleTime = 0;
bool scheduleDisabledNotified = false;

/*
 * =====================================================
 * FUNKCJA: sprawdzenie czy powiadomienie jest aktywne
 * =====================================================
 */
bool isNotifEnabled(const char *key) {
  auto cfg = Supla::Storage::ConfigInstance();
  if (!cfg) return false;
  uint8_t v = 0;
  cfg->getUInt8(key, &v);
  return v == 1;
}

/*
 * =====================================================
 * OBSŁUGA EEPROM (ESP32)
 * =====================================================
 * zapiszWartoscEEPROM(adres, wartosc)      – zapisuje uint8 w EEPROM
 * odczytajWartoscEEPROM(adres, domyslna)   – odczytuje uint8 z EEPROM,
 *                                            jeśli 0xFF zwraca domyślną
 */
void zapiszWartoscEEPROM(int adres, uint8_t wartosc) {
  if (EEPROM.read(adres) != wartosc) {
    EEPROM.write(adres, wartosc);
    EEPROM.commit();
  }
}

uint8_t odczytajWartoscEEPROM(int adres, uint8_t domyslnaWartosc) {
  uint8_t wartosc = EEPROM.read(adres);
  if (wartosc == 0xFF) {
    return domyslnaWartosc;
  }
  return wartosc;
}

/*
 * =====================================================
 * DS18B20 – SCAN CZUJNIKÓW
 * =====================================================
 * scanDS1820() – wyszukuje wszystkie czujniki DS18B20 na linii OneWire
 *   i zapisuje ich adresy w discoveredAddresses[], liczbę w discoveredCount
 */
void scanDS18B20() {
  pinMode(ONE_WIRE_BUS, INPUT_PULLUP);
  delay(250);
  sensors.begin();
  delay(50);
  discoveredCount = 0;
  DeviceAddress tempAddr;
  oneWire.reset_search();
  while (oneWire.search(tempAddr) && discoveredCount < 10) {
    if (sensors.validAddress(tempAddr) && tempAddr[0] == 0x28) {
      memcpy(discoveredAddresses[discoveredCount], tempAddr, sizeof(DeviceAddress));
      discoveredCount++;
    }
  }
}

/*
 * =====================================================
 * KLASA: ConfigurableDS18B20
 * =====================================================
 * Każdy obiekt reprezentuje jeden przypisany czujnik DS18B20.
 * Adres czujnika jest zapisywany w konfiguracji SUPLA (LittleFS)
 * i ładowany podczas onInit() oraz po zapisie formularza.
 *
 * getValue() – zwraca temperaturę w °C dla przypisanego czujnika,
 *              lub -275.0 gdy czujnik nie jest przypisany / odłączony.
 */
class ConfigurableDS18B20 : public Supla::Sensor::Thermometer {
 public:
  ConfigurableDS18B20(int sensorNumber) : sensorNum(sensorNumber) {
    memset(deviceAddress, 0, sizeof(deviceAddress));
  }

  void onInit() override {
    loadAddress();
    channel.setNewValue(getValue());
  }

  double getValue() override {
    if (deviceAddress[0] == 0 && deviceAddress[7] == 0) return -275.0;
    sensors.requestTemperaturesByAddress(deviceAddress);
    double temp = sensors.getTempC(deviceAddress);
    if (temp == DEVICE_DISCONNECTED_C) return -275.0;
    return temp;
  }

  void loadAddress() {
    auto cfg = Supla::Storage::ConfigInstance();
    if (!cfg) return;
    char key[20];
    snprintf(key, sizeof(key), "ds_blob_%d", sensorNum);
    size_t blobSize = sizeof(deviceAddress);
    cfg->getBlob(key, (char*)deviceAddress, blobSize);
  }

 protected:
  int sensorNum;
  DeviceAddress deviceAddress;
};

ConfigurableDS18B20* dsSensors[SENSOR_COUNT];

/*
 * =====================================================
 * FUNKCJA POMOCNICZA: setRelayBlocked
 * =====================================================
 * setRelayBlocked(relay, blocked) –
 *   jeśli blocked == true:
 *     - relay.turnOff()
 *     - stan kanału ustawiony na offline
 *   jeśli blocked == false:
 *     - stan kanału ustawiony na online (relay nie zmienia stanu)
 */
void setRelayBlocked(Supla::Control::Relay* relay, bool blocked) {
  if (!relay || !relay->getChannel()) return;
  if (blocked) {
    relay->turnOff();
    relay->getChannel()->setStateOffline();
  } else {
    relay->getChannel()->setStateOnline();
  }
}

/*
 * =====================================================
 * OBSŁUGA FORMULARZA SMARTPOOL (POST)
 * =====================================================
 * handleSmartPoolSaveAction() –
 *   - odczytuje parametry z żądania POST
 *   - zapisuje je w konfiguracji SUPLA (LittleFS)
 *   - przypisuje czujniki DS18B20 do funkcji (basen, solary, ...)
 *   - zapisuje warunki blokady, zależności, powiadomienia, parametry ogrzewania
 *   - przerzuca użytkownika na /smartpool?saved=1
 */
void handleSmartPoolSaveAction() {
  auto server = suplaServer.getServerPtr();
  if (!server) return;

  auto cfg = Supla::Storage::ConfigInstance();
  if (cfg) {
    cfg->setUInt8("lock_pump", server->hasArg("lock_pump") ? 1 : 0);
    cfg->setUInt8("lock_chlor", server->hasArg("lock_chlor") ? 1 : 0);
    cfg->setUInt8("lock_heat", server->hasArg("lock_heat") ? 1 : 0);
    cfg->setUInt8("lock_uv", server->hasArg("lock_uv") ? 1 : 0);
    cfg->setUInt8("dep_chlorine", server->hasArg("dep_chlorine") ? 1 : 0);
    cfg->setUInt8("dep_uv", server->hasArg("dep_uv") ? 1 : 0);
    cfg->setUInt8("p_sch_dep", server->hasArg("p_sch_dep") ? 1 : 0);
    cfg->setUInt8("notif_lock", server->hasArg("notif_lock") ? 1 : 0);
    cfg->setUInt8("notif_pump", server->hasArg("notif_pump") ? 1 : 0);
    cfg->setUInt8("notif_heat", server->hasArg("notif_heat") ? 1 : 0);

    for (int t = 0; t < SENSOR_COUNT; t++) {
      char argName[20];
      snprintf(argName, sizeof(argName), "ds_assign_%d", t);

      if (server->hasArg(argName)) {
        int selectedIdx = server->arg(argName).toInt();

        char idxKey[20];
        snprintf(idxKey, sizeof(idxKey), "ds_idx_%d", t);
        cfg->setUInt8(idxKey, selectedIdx);

        char blobKey[20];
        snprintf(blobKey, sizeof(blobKey), "ds_blob_%d", t);

        if (selectedIdx >= 0 && selectedIdx < discoveredCount) {
          cfg->setBlob(blobKey, (const char*)discoveredAddresses[selectedIdx], 8);
        } else {
          uint8_t zeroAddress[8] = {0, 0, 0, 0, 0, 0, 0, 0};
          cfg->setBlob(blobKey, (const char*)zeroAddress, 8);
        }
      }
    }

    if (server->hasArg("heat_on_t1")) cfg->setUInt8("heat_on_t1", server->arg("heat_on_t1").toInt());
    if (server->hasArg("heat_on_t2")) cfg->setUInt8("heat_on_t2", server->arg("heat_on_t2").toInt());
    if (server->hasArg("heat_on_diff")) cfg->setInt32("heat_on_diff", server->arg("heat_on_diff").toInt());
    if (server->hasArg("heat_off_t1")) cfg->setUInt8("heat_off_t1", server->arg("heat_off_t1").toInt());
    if (server->hasArg("heat_off_t2")) cfg->setUInt8("heat_off_t2", server->arg("heat_off_t2").toInt());
    if (server->hasArg("heat_off_diff")) cfg->setInt32("heat_off_diff", server->arg("heat_off_diff").toInt());
    if (server->hasArg("heat_min_time")) cfg->setInt32("heat_min_time", server->arg("heat_min_time").toInt());
    if (server->hasArg("chlor_reset_hours")) {chlorResetHours = server->arg("chlor_reset_hours").toInt(); cfg->setInt32("chlor_reset_hours", chlorResetHours ); }
    if (server->hasArg("mix_interval")) cfg->setInt32("mix_interval", server->arg("mix_interval").toInt());
    if (server->hasArg("mix_duration")) cfg->setInt32("mix_duration", server->arg("mix_duration").toInt());

    cfg->commit();

    for (int i = 0; i < SENSOR_COUNT; i++) {
      if (dsSensors[i]) dsSensors[i]->loadAddress();
    }
  }

  server->sendHeader("Location", "/smartpool?saved=1");
  server->send(303, "text/plain", "");
}

/*
 * =====================================================
 * STRONA WWW SMARTPOOL (GET)
 * =====================================================
 * handleSmartPoolPage() –
 *   - generuje HTML formularza konfiguracji SmartPool
 *   - wyświetla:
 *       * przypisanie czujników DS18B20
 *       * parametry pompy ogrzewania (warunki start/stop, minimalny czas)
 *       * blokadę kanałów (pompa, chlor, ogrzewanie, UV)
 *       * zależności kanałów od pompy (chlor, UV)
 *       * opcję sterowania kanałami zależnymi przez harmonogram
 *       * powiadomienia (zabezpieczenie, pompa, ogrzewanie)
 *   - zawiera przyciski:
 *       * SUPLA SETTINGS
 *       * UPDATE FIRMWARE
 *       * SAVE
 */
void handleSmartPoolPage() {
  auto server = suplaServer.getServerPtr();
  if (!server) return;
  auto cfg = Supla::Storage::ConfigInstance();

  String html = "";
  html += "<!doctype html><html lang=en><head><meta content=\"text/html;charset=UTF-8\" http-equiv=content-type><meta content=\"width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no\" name=viewport><title>SUPLA - SmartPool v2.0</title><style>*,*::before,*::after{box-sizing:border-box}html:focus-within{scroll-behavior:smooth}html,body,h1,h2,h3,h4,p{font-family:HelveticaNeue,\"Helvetica Neue\",HelveticaNeueRoman,HelveticaNeue-Roman,\"Helvetica Neue Roman\",TeXGyreHerosRegular,Helvetica,Tahoma,Geneva,Arial,sans-serif;margin:0;padding:0}body{min-height:100vh;text-rendering:optimizeSpeed;line-height:1.5;font-size:14px;font-weight:400;background:#00d151;color:#fff;font-stretch:normal}h1,h3{margin:10px 0;font-weight:300;font-size:23px}input,button,textarea,select{font:inherit}.wrapper{display:flex;flex-direction:column;justify-content:center;min-height:100vh}.content{text-align:center;padding:20px 10px}#logo{display:inline-block;height:155px;background:#00d151}.box{background:#fff;color:#000;border-radius:10px;padding:5px 10px;margin:10px 0;box-shadow:0 5px 6px rgb(0 0 0 / .3)}.box h3{margin-top:0;margin-bottom:5px}.form{text-align:left;max-width:500px;margin:0 auto;margin-top:-80px;padding:10px;padding-top:70px}.form-field{display:flex;align-items:center;padding:8px 10px;border-top:1px solid #00d150;margin:0 -10px}.box>.form-field:first-of-type{border-top:0}.form-field label{width:250px;margin-right:5px;color:#00d150}@media screen and (max-width:530px){.form-field{flex-direction:column}.form-field label{width:100%;margin:3px 0}}.form-field>div{width:100%}.form-field input:not([type=range]),.form-field select,.form-field textarea{width:100%;border:1px solid #ccc;border-radius:6px;padding:3px 8px;background:#fff}textarea{resize:vertical}.form-field select{padding-left:3px}.form-field.checkbox label{width:100%;color:#000;display:flex;align-items:center;gap:5px}.form-field.right-checkbox label:last-child{width:100%;text-align:center}.help-link{cursor:help;color:#00d150}.hint{font-size:.8em;opacity:.8;margin-top:2px}button{display:block;color:#fff;background:#000;text-align:center;width:100%;border:0;border-radius:10px;padding:10px;text-transform:uppercase;text-decoration:none;cursor:pointer;font-size:1.3em;margin-top:15px;box-shadow:0 5px 6px rgb(0 0 0 / .3)}#msg{background:#ffe836;position:fixed;width:100%;padding:40px;color:#000;top:0;left:0;box-shadow:0 1px 3px rgb(0 0 0 / .3);text-align:center;font-size:26px}.switch{position:relative;display:inline-block;width:51px;height:25px}.switch input{opacity:0;width:0;height:0}.slider{position:absolute;cursor:pointer;top:0;left:0;right:0;bottom:0;background-color:#ccc;-webkit-transition:.4s;transition:.4s;border-radius:34px}.slider:before{position:absolute;content:\"\";height:17px;width:17px;left:4px;bottom:4px;background-color:#fff;-webkit-transition:.4s;transition:.4s;border-radius:50%}input:checked+.slider{background-color:#00d151}input:checked+.slider:before{-webkit-transform:translateX(26px);-ms-transform:translateX(26px);transform:translateX(26px)}.section-subtitle{margin:10px 0 2px 0;color:#00d150;font-size:0.9em;font-weight:bold;text-transform:uppercase}</style></head><body><div class=\"wrapper\"><div class=\"content\">";
  html += "<svg id=logo version=1.1 viewBox=\"0 0 200 200\" x=0 xml:space=preserve y=0><path d=\"M59.3,2.5c18.1,0.6,31.8,8,40.2,23.5c3.1,5.7,4.3,11.9,4.1,18.3c-0.1,3.6-0.7,7.1-1.9,10.6c-0.2,0.7-0.1,1.1,0.6,1.5c12.8,7.7,25.5,15.4,38.3,23c2.9,1.7,5.8,3.4,8.7,5.3c1,0.6,1.6,0.6,2.5-0.1c4.5-3.6,9.8-5.3,15.7-5.4c12.5-0.1,22.9,7.9,25.2,19c1.9,9.2-2.9,19.2-11.8,23.9c-8.4,4.5-16.9,4.5-25.5,0.2c-0.7-0.3-1-0.2-1.5,0.3c-4.8,4.9-9.7,9.8-14.5,14.6c-5.3,5.3-10.6,10.7-15.9,16c-1.8,1.8-3.6,3.7-5.4,5.4c-0.7,0.6-0.6,1,0,1.6c3.6,3.4,5.8,7.5,6.2,12.2c0.7,7.7-2.2,14-8.8,18.5c-12.3,8.6-30.3,3.5-35-10.4c-2.8-8.4,0.6-17.7,8.6-22.8c0.9-0.6,1.1-1,0.8-2c-2-6.2-4.4-12.4-6.6-18.6c-6.3-17.6-12.7-35.1-19-52.7c-0.2-0.7-0.5-1-1.4-0.9c-12.5,0.7-23.6-2.6-33-10.4c-8-6.6-12.9-15-14.2-25c-1.5-11.5,1.7-21.9,9.6-30.7C32.5,8.9,42.2,4.2,53.7,2.7c0.7-0.1,1.5-0.2,2.2-0.2C57,2.4,58.2,2.5,59.3,2.5z M76.5,81c0,0.1,0.1,0.3,0.1,0.6c1.6,6.3,3.2,12.6,4.7,18.9c4.5,17.7,8.9,35.5,13.3,53.2c0.2,0.9,0.6,1.1,1.6,0.9c5.4-1.2,10.7-0.8,15.7,1.6c0.8,0.4,1.2,0.3,1.7-0.4c11.2-12.9,22.5-25.7,33.4-38.7c0.5-0.6,0.4-1,0-1.6c-5.6-7.9-6.1-16.1-1.3-24.5c0.5-0.8,0.3-1.1-0.5-1.6c-9.1-4.7-18.1-9.3-27.2-14c-6.8-3.5-13.5-7-20.3-10.5c-0.7-0.4-1.1-0.3-1.6,0.4c-1.3,1.8-2.7,3.5-4.3,5.1c-4.2,4.2-9.1,7.4-14.7,9.7C76.9,80.3,76.4,80.3,76.5,81z M89,42.6c0.1-2.5-0.4-5.4-1.5-8.1C83,23.1,74.2,16.9,61.7,15.8c-10-0.9-18.6,2.4-25.3,9.7c-8.4,9-9.3,22.4-2.2,32.4c6.8,9.6,19.1,14.2,31.4,11.9C79.2,67.1,89,55.9,89,42.6z M102.1,188.6c0.6,0.1,1.5-0.1,2.4-0.2c9.5-1.4,15.3-10.9,11.6-19.2c-2.6-5.9-9.4-9.6-16.8-8.6c-8.3,1.2-14.1,8.9-12.4,16.6C88.2,183.9,94.4,188.6,102.1,188.6z M167.7,88.5c-1,0-2.1,0.1-3.1,0.3c-9,1.7-14.2,10.6-10.8,18.6c2.9,6.8,11.4,10.3,19,7.8c7.1-2.3,11.1-9.1,9.6-15.9C180.9,93,174.8,88.5,167.7,88.5z\"/></svg>";
  html += "<div class=\"form\"><h1>SmartPool v2.0</h1>";

  if (server->hasArg("saved")) html += "<div id=\"msg\">Data saved</div>";
  html += "<form action=/smartpool method=POST>";

  html += "<div class=box><h3>Czujniki DS18B20</h3>";
  for (int t = 0; t < SENSOR_COUNT; t++) {
    DeviceAddress savedAddr;
    memset(savedAddr, 0, sizeof(DeviceAddress));
    if (cfg) {
      char blobKey[20];
      snprintf(blobKey, sizeof(blobKey), "ds_blob_%d", t);
      cfg->getBlob(blobKey, (char*)savedAddr, 8);
    }

    bool isAssigned = false;
    for (int b = 0; b < 8; b++) {
      if (savedAddr[b] != 0) {
        isAssigned = true;
        break;
      }
    }

    html += "<div class=form-field><label for=ds_assign_" + String(t) + ">" + String(SENSOR_NAMES[t]) + "</label><div><select name=ds_assign_" + String(t) + " id=ds_assign_" + String(t) + ">";
    html += "<option value=255" + String(!isAssigned ? " selected" : "") + ">Nie przypisany</option>";

    for (int i = 0; i < discoveredCount; i++) {
      String idStr = "";
      for (int b = 0; b < 8; b++) {
        char hex[3];
        snprintf(hex, sizeof(hex), "%02X", discoveredAddresses[i][b]);
        idStr += hex;
      }

      bool match = true;
      for (int b = 0; b < 8; b++) {
        if (discoveredAddresses[i][b] != savedAddr[b]) {
          match = false;
          break;
        }
      }

      html += "<option value=\"" + String(i) + "\"" + String(match && isAssigned ? " selected" : "") + ">" + idStr + "</option>";
    }
    html += "</select></div></div>";
  }
  html += "</div>";

  uint8_t h_on_t1 = 0, h_on_t2 = 0, h_off_t1 = 0, h_off_t2 = 0;
  int32_t h_on_diff = 0, h_off_diff = 0, h_min_time = 0;
  if (cfg) {
    cfg->getUInt8("heat_on_t1", &h_on_t1);
    cfg->getUInt8("heat_on_t2", &h_on_t2);
    cfg->getInt32("heat_on_diff", &h_on_diff);
    cfg->getUInt8("heat_off_t1", &h_off_t1);
    cfg->getUInt8("heat_off_t2", &h_off_t2);
    cfg->getInt32("heat_off_diff", &h_off_diff);
    cfg->getInt32("heat_min_time", &h_min_time);
  }

  html += "<div class=box><h3>Pompa ogrzewania</h3>";
  html += "<div class=form-field style=gap:6px;><label>Warunek startu pompy</label><select name=heat_on_t1>";
  for (int i = 0; i < SENSOR_COUNT; i++) html += "<option value=\"" + String(i) + "\"" + String(h_on_t1 == i ? " selected" : "") + ">" + String(SENSOR_NAMES[i]) + "</option>";
  html += "</select><span>-</span><select name=heat_on_t2>";
  for (int i = 0; i < SENSOR_COUNT; i++) html += "<option value=\"" + String(i) + "\"" + String(h_on_t2 == i ? " selected" : "") + ">" + String(SENSOR_NAMES[i]) + "</option>";
  html += "</select><span>></span><input type=number min=0 name=heat_on_diff style=width:60px value=\"" + String(h_on_diff) + "\"></div>";
  html += "<div class=form-field style=gap:6px;><label>Warunek stopu pompy</label><select name=heat_off_t1>";
  for (int i = 0; i < SENSOR_COUNT; i++) html += "<option value=\"" + String(i) + "\"" + String(h_off_t1 == i ? " selected" : "") + ">" + String(SENSOR_NAMES[i]) + "</option>";
  html += "</select><span>-</span><select name=heat_off_t2>";
  for (int i = 0; i < SENSOR_COUNT; i++) html += "<option value=\"" + String(i) + "\"" + String(h_off_t2 == i ? " selected" : "") + ">" + String(SENSOR_NAMES[i]) + "</option>";
  html += "</select><span><</span><input type=number min=0 name=heat_off_diff style=width:60px value=\"" + String(h_off_diff) + "\"></div>";
  html += "<div class=form-field style=justify-content:space-between;><label>Minimalny czas pracy (min.)</label><input type=number min=0 name=heat_min_time style=width:60px;text-align:center value=\"" + String(h_min_time) + "\"></div></div>";

  auto addToggleSwitch = [](String name, String label, uint8_t val) {
    return "<div class=\"form-field right-checkbox\"><label for=\"" + name + "\">" + label + "</label><label><span class=switch><input type=checkbox value=1 name=\"" + name + "\" id=\"" + name + "\"" + String(val ? " checked" : "") + "><span class=slider></span></span></label></div>";
  };

  uint8_t l_pump = 0, l_chlor = 0, l_uv = 0, l_heat = 0, depSch = 0;
  if (cfg) {
    cfg->getUInt8("lock_pump", &l_pump);
    cfg->getUInt8("lock_chlor", &l_chlor);
    cfg->getUInt8("lock_uv", &l_uv);
    cfg->getUInt8("lock_heat", &l_heat);
    cfg->getUInt8("p_sch_dep", &depSch);
  }

  html += "<div class=box><h3>Zabezpieczenie - blokada</h3>";
  html += addToggleSwitch("lock_pump", "Pompa filtracyjna", l_pump);
  html += addToggleSwitch("lock_chlor", "Generator chloru i ozonu", l_chlor);
  html += addToggleSwitch("lock_uv", "Lampa UV-C", l_uv);
  html += addToggleSwitch("lock_heat", "Pompa ogrzewania", l_heat);
  html += "</div>";

  uint8_t chlorine = 0, uv = 0;
  if (cfg) {
    cfg->getUInt8("dep_chlorine", &chlorine);
    cfg->getUInt8("dep_uv", &uv);
  }
  html += "<div class=box><h3>Kanały zależne od pompy filtracyjnej</h3>";
  html += addToggleSwitch("dep_chlorine", "Generator chloru", chlorine);
  html += addToggleSwitch("dep_uv", "Lampa UV-C", uv);
  html += "</div>";

  html += "<div class=box><h3>Harmonogramy pompy filtracyjnej</h3>";
  html += addToggleSwitch("p_sch_dep", "Steruj kanałami zależnymi", depSch);
  int32_t chlorResetHoursVal = 0;
if (cfg) {
  cfg->getInt32("chlor_reset_hours", &chlorResetHoursVal);
}
html += "<div class=form-field style=justify-content:space-between;><label>Reset generatora chloru i ozonu po (h)</label><input type=number min=0 name=chlor_reset_hours style=width:60px;text-align:center value=\"" + String(chlorResetHoursVal) + "\"></div>";
  html += "</div>";

  int32_t mixIntervalVal = 0, mixDurationVal = 0;
  if (cfg) {
    cfg->getInt32("mix_interval", &mixIntervalVal);
    cfg->getInt32("mix_duration", &mixDurationVal);
  }
  html += "<div class=box><h3>Mieszanie wody</h3>";
  html += "<div class=form-field style=justify-content:space-between;><label>Co ile minut</label><input type=number min=0 name=mix_interval style=width:60px;text-align:center value=\"" + String(mixIntervalVal) + "\"></div>";
  html += "<div class=form-field style=justify-content:space-between;><label>Czas pracy (min.)</label><input type=number min=0 name=mix_duration style=width:60px;text-align:center value=\"" + String(mixDurationVal) + "\"></div>";
  html += "</div>";

  uint8_t notifLock = 0, notifPump = 0, notifHeat = 0;
  if (cfg) {
    cfg->getUInt8("notif_lock", &notifLock);
    cfg->getUInt8("notif_pump", &notifPump);
    cfg->getUInt8("notif_heat", &notifHeat);
  }
  html += "<div class=box><h3>Powiadomienia</h3>";
  html += addToggleSwitch("notif_lock", "Zabezpieczenie", notifLock);
  html += addToggleSwitch("notif_pump", "Pompa filtracyjna", notifPump);
  html += addToggleSwitch("notif_heat", "Pompa ogrzewania", notifHeat);
  html += "</div>";

  html += "<script>setTimeout(function(){var msgEl=document.getElementById('msg');if(msgEl){msgEl.remove();window.history.replaceState({},document.title,'/smartpool');}},3200);</script>";
  html += "<button type=button onclick=\"window.location.href='/'\">SUPLA SETTINGS</button>";
  html += "<button type=button onclick=\"window.location.href='/update'\">UPDATE FIRMWARE</button>";
  html += "<button type=submit>SAVE</button>";
  html += "</form></div></div></div></body></html>";

  server->send(200, "text/html", html);
}

/*
 * =====================================================
 * KLASA: SmartPoolMenuLink
 * =====================================================
 * Dodaje do głównego menu SUPLA przyciski:
 *   - SMARTPOOL SETTINGS
 *   - UPDATE FIRMWARE
 */
class SmartPoolMenuLink : public Supla::HtmlElement {
 public:
  SmartPoolMenuLink() : HtmlElement(Supla::HTML_SECTION_FORM) {}
  void send(Supla::WebSender* sender) override {
    sender->send("</div><button type=button onclick=\"window.location.href='/smartpool'\">SMARTPOOL SETTINGS</button><button type=button onclick=\"window.location.href='/update'\">UPDATE FIRMWARE</button><div>");
  }
};

/*
 * =====================================================
 * POWIADOMIENIA
 * =====================================================
 * sendSmartNotification(chanel, cfgKey, title, msg) –
 *   wysyła powiadomienie SUPLA, jeśli powiadomienie dla cfgKey jest aktywne.
 */
void sendSmartNotification(uint8_t channel, const char *cfgKey, const char *title, const String &msg) {
  auto cfg = Supla::Storage::ConfigInstance();
  if (!cfg) return;
  uint8_t en = 0;
  cfg->getUInt8(cfgKey, &en);
  if (!en) return;
  Supla::Notification::Send(channel, title, msg.c_str());
}

/*
 * =====================================================
 * HARMONOGRAM HVAC – POMPA FILTRACYJNA
 * =====================================================
 * checkHvacSchedulePump() –
 *   - sprawdza, czy harmonogram pompy (relayHarmonogram) jest aktywny
 *   - odczytuje zadaną temperaturę z HVAC
 *   - jeśli temperatura zadana w przedziale 20–40°C:
 *       uruchamia pompa filtracyjną
 *     else:
 *       wyłącza pompa
 *   - uwzględnia blokadę główną (relayLock) i lockPump
 *   - przy uruchamianiu pompy:
 *       jeśli depSch == 1:
 *         uruchamia zależne kanały (chlor, UV) zgodnie z dep_chlorine / dep_uv
 *   - wysyła powiadomienia:
 *       - gdy pompa nie uruchomiła się przez blokadę
 *       - gdy pompa została uruchomiona/wyłączona przez harmonogram
 */
void checkHvacSchedulePump() {
  auto cfg = Supla::Storage::ConfigInstance();
  if (!cfg || !relayPump || !hvacPool || !relayHarmonogram) return;

  bool mainLockActive = (relayLock && relayLock->isOn());

  bool harmonogramActive = relayHarmonogram->isOn();
  if (!harmonogramActive) {
    // Sprawdzenie czy pompa powinna się włączyć wg harmonogramu HVAC
    auto currentProgram = hvacPool->getCurrentProgram();
    double my_temp_check = currentProgram.SetpointTemperatureHeat / 100.0;
    if (my_temp_check >= 20.0 && my_temp_check <= 40.0) {
      if (!scheduleDisabledNotified) {
        sendSmartNotification(1, "notif_pump", "SmartPool",
          "Pompa filtracyjna nie została włączona - wyłączony kanał harmonogramu");
        scheduleDisabledNotified = true;
      }
    } else {
      scheduleDisabledNotified = false;
    }
    return;
  }
  scheduleDisabledNotified = false;

  auto currentProgram = hvacPool->getCurrentProgram();
  double my_temp = currentProgram.SetpointTemperatureHeat / 100.0;

  bool shouldBeOn = false;
  if (my_temp >= 20.0 && my_temp <= 40.0) {
    shouldBeOn = true;
  } else {
    shouldBeOn = false;
  }

  // RESET FLAGI POWIADOMIENIA
  if (!mainLockActive || !shouldBeOn) {
    scheduleBlockNotified = false;
  }

  bool pumpState = relayPump->isOn();
  
  if (shouldBeOn && !pumpState) {
    bool mainLockActive = (relayLock && relayLock->isOn());

    if (mainLockActive && lockPump) {
      if (!scheduleBlockNotified) {
        uint8_t notif = 0;
        auto cfg = Supla::Storage::ConfigInstance();

        if (cfg) {
          cfg->getUInt8("notif_lock", &notif);
        }

        sendSmartNotification(
            0,
            "notif_lock",
            "SmartPool",
            "Pompa filtracyjna nie została uruchomiona przez harmonogram. Aktywne jest zabezpieczenie.");

        scheduleBlockNotified = true;
      }

      return;
    }

    scheduleBlockNotified = false;

    relayPump->turnOn();

    String notifMsg = "Pompa filtracyjna została uruchomiona z harmonogramu";

    uint8_t dep = 0;
    cfg->getUInt8("p_sch_dep", &dep);
    if (dep == 1) {
      bool schDepChlorine = false;
      bool schDepUV = false;
      uint8_t temp = 0;

      cfg->getUInt8("dep_chlorine", &temp);
      schDepChlorine = (temp == 1);

      cfg->getUInt8("dep_uv", &temp);
      schDepUV = (temp == 1);

      bool mainLockActive = (relayLock && relayLock->isOn());

      cfg->getUInt8("lock_chlor", &temp);
      if (mainLockActive && temp == 1) schDepChlorine = false;

      cfg->getUInt8("lock_uv", &temp);
      if (mainLockActive && temp == 1) schDepUV = false;

      if (schDepChlorine && relayChlorine && !relayChlorine->isOn() && !chlorineResetPending) {
        relayChlorine->turnOn();
      }

      if (schDepUV && relayUV && !relayUV->isOn()) {
        relayUV->turnOn();
      }

      String deps = "";
      if (schDepChlorine) deps += "generator chloru i ozonu";
      if (schDepUV) {
        if (deps.length()) deps += ", ";
        deps += "lampa UV-C";
      }
      if (deps.length()) notifMsg += "\nOraz kanały zależne: " + deps;
      sendSmartNotification(1, "notif_pump", "SmartPool", notifMsg);
    }
  } else if (!shouldBeOn && pumpState && !mixPumpActive) {
    bool chlorWasOn = (relayChlorine && relayChlorine->isOn());
    bool uvWasOn = (relayUV && relayUV->isOn());

    relayPump->turnOff();

    uint8_t notif = 0;
    cfg->getUInt8("notif_pump", &notif);

    if (notif == 1) {
      String msg = "Pompa filtracyjna została wyłączona przez harmonogram.";

      bool added = false;

      if (chlorWasOn || uvWasOn) {
        msg += "\nWyłączono również: ";
      }

      if (chlorWasOn) {
        msg += "generator chloru i ozonu";
        added = true;
      }

      if (uvWasOn) {
        if (added) {
          msg += ", ";
        }

        msg += "lampę UV-C";
      }

      msg += ".";

      Supla::Notification::Send(
          1,
          "SmartPool",
          msg.c_str());
    }
  }

  if (shouldBeOn && pumpState) {
    uint8_t dep = 0;
    cfg->getUInt8("p_sch_dep", &dep);

    if (dep == 1) {
      bool schDepChlorine = false;
      bool schDepUV = false;
      uint8_t temp = 0;

      cfg->getUInt8("dep_chlorine", &temp);
      schDepChlorine = (temp == 1);

      cfg->getUInt8("dep_uv", &temp);
      schDepUV = (temp == 1);

      bool mainLockActive = (relayLock && relayLock->isOn());

      cfg->getUInt8("lock_chlor", &temp);
      if (mainLockActive && temp == 1) schDepChlorine = false;

      cfg->getUInt8("lock_uv", &temp);
      if (mainLockActive && temp == 1) schDepUV = false;

      if (schDepChlorine && relayChlorine && !relayChlorine->isOn() && !chlorineResetPending) {
        relayChlorine->turnOn();
      }

      if (schDepUV && relayUV && !relayUV->isOn()) {
        relayUV->turnOn();
      }
    }
  }
}

/*
 * =====================================================
 * LOGIKA ZALEŻNOŚCI RELAY
 * =====================================================
 * handleRelayDependencies() –
 *   - odczytuje z konfiguracji:
 *       lock_pump, lock_chlor, lock_heat, lock_uv
 *       dep_chlorine, dep_uv
 *   - blokuje relay, gdy główna blokada (relayLock) jest aktywna i kanał jest zablokowany
 *   - gdy pompa filtracyjna jest wyłączona:
 *       jeśli depChlorine == true i chlor jest włączony -> wyłącza chlor
 *       jeśli depUV == true i UV jest włączony -> wyłącza UV
 *   - gdy pompa jest wyłączona i chlor/UV są zależne:
 *       próbuje uruchomić pompa (aby chlor/UV mogły działać),
 *       jeśli to nie działa -> wyłącza chlor/UV
 */
void handleRelayDependencies() {
  auto cfg = Supla::Storage::ConfigInstance();
  if (cfg) {
    uint8_t temp = 0;
    cfg->getUInt8("lock_pump", &temp); lockPump = (temp == 1);
    cfg->getUInt8("lock_chlor", &temp); lockChlorine = (temp == 1);
    cfg->getUInt8("lock_heat", &temp); lockHeating = (temp == 1);
    cfg->getUInt8("lock_uv", &temp); lockUV = (temp == 1);
    cfg->getUInt8("dep_chlorine", &temp); depChlorine = (temp == 1);
    cfg->getUInt8("dep_uv", &temp); depUV = (temp == 1);
  }

  bool mainLockActive = (relayLock && relayLock->isOn());

  setRelayBlocked(relayPump, mainLockActive && lockPump);
  setRelayBlocked(relayChlorine, mainLockActive && lockChlorine);
  setRelayBlocked(relayHeatPump, mainLockActive && lockHeating);
  setRelayBlocked(relayUV, mainLockActive && lockUV);

  if (mainLockActive && lockHeating) {
    heatPumpRunningInAuto = false;
  }

  if (relayPump && !(mainLockActive && lockPump)) {
    static bool lastPumpState = false;
    bool currentPumpState = relayPump->isOn();

    if (lastPumpState == true && currentPumpState == false) {
      if (depChlorine && relayChlorine && relayChlorine->isOn()) relayChlorine->turnOff();
      if (depUV && relayUV && relayUV->isOn()) relayUV->turnOff();
      lastPumpState = currentPumpState;
      return;
    }

    if (!currentPumpState) {
      if (depChlorine && relayChlorine && relayChlorine->isOn()) {
        relayPump->turnOn();
        currentPumpState = true;
      } else if (depUV && relayUV && relayUV->isOn()) {
        relayPump->turnOn();
        currentPumpState = true;
      }
    }

    if (!currentPumpState) {
      if (depChlorine && relayChlorine && relayChlorine->isOn()) relayChlorine->turnOff();
      if (depUV && relayUV && relayUV->isOn()) relayUV->turnOff();
    }

    lastPumpState = currentPumpState;
  }
}

/*
 * =====================================================
 * BLOKADA RELAY (HANDLER BLOKAD)
 * =====================================================
 * handleRelayLocks() –
 *   - blokuje relay, gdy główna blokada (relayLock) jest aktywna i kanał zablokowany
 *   - gdy ogrzewanie jest zablokowane, wyłącza tryb auto pompy ogrzewania
 */
void handleRelayLocks() {
  bool mainLockActive = (relayLock && relayLock->isOn());
  setRelayBlocked(relayPump, mainLockActive && lockPump);
  setRelayBlocked(relayChlorine, mainLockActive && lockChlorine);
  setRelayBlocked(relayHeatPump, mainLockActive && lockHeating);
  setRelayBlocked(relayUV, mainLockActive && lockUV);
  if (mainLockActive && lockHeating) {
    heatPumpRunningInAuto = false;
  }
}

/*
 * =====================================================
 * STOP POMPY OGRZEWANIA, GDY THERMOSTAT OFF
 * =====================================================
 * stopHeatPumpWhenThermostatOff() –
 *   - jeśli HVAC jest wyłączony (mode == OFF) i pompa ogrzewania jest włączona:
 *       wyłącza pompa i wyłącza tryb auto
 */
void stopHeatPumpWhenThermostatOff() {
  if (!hvacPool || !relayHeatPump) return;

  bool hvacEnabled = hvacPool->getMode() != SUPLA_HVAC_MODE_OFF;
  if (!hvacEnabled && relayHeatPump->isOn()) {
    relayHeatPump->turnOff();
    heatPumpRunningInAuto = false;
    Serial.println("[HEAT] STOP - THERMOSTAT RELAY OFF");
  }
}

/*
 * =====================================================
 * AUTOMATYCZNA POMPA OGRZEWANIA (HVAC)
 * =====================================================
 * handleHeatPumpAuto() –
 *   - odczytuje z konfiguracji:
 *       heat_on_t1, heat_on_t2, heat_on_diff
 *       heat_off_t1, heat_off_t2, heat_off_diff
 *       heat_min_time
 *   - warunki START pompy ogrzewania:
 *       HVAC włączone i HVAC_heating == true
 *       temperatura(tOn1) - temperatura(tOn2) >= onDiff
 *       pompa nie jest włączona i nie jest w trybie auto
 *   - warunki STOP pompy ogrzewania:
 *       HVAC wyłączony
 *       HVAC nie potrzebuje ogrzewania (osiągnięto setpoint)
 *       temperatura(tOff1) - temperatura(tOff2) <= offDiff
 *       minimalny czas pracy (heat_min_time) upłynął
 *   - uwzględnia blokadę główną (relayLock) i lockHeating
 *   - wysyła powiadomienia:
 *       - o uruchomieniu pompy ogrzewania
 *       - o wyłączeniu pompy (setpoint, za mała różnica)
 *       - o zablokowaniu pompy przez zabezpieczenie
 */
void handleHeatPumpAuto() {
  if (!hvacPool || !relayHeatPump) return;

  auto cfg = Supla::Storage::ConfigInstance();
  if (!cfg) return;

  uint8_t onT1 = 0, onT2 = 1;
  uint8_t offT1 = 0, offT2 = 2;
  int32_t onDiff = 5;
  int32_t offDiff = 3;
  int32_t minTime = 5;

  cfg->getUInt8("heat_on_t1", &onT1);
  cfg->getUInt8("heat_on_t2", &onT2);
  cfg->getUInt8("heat_off_t1", &offT1);
  cfg->getUInt8("heat_off_t2", &offT2);
  cfg->getInt32("heat_on_diff", &onDiff);
  cfg->getInt32("heat_off_diff", &offDiff);
  cfg->getInt32("heat_min_time", &minTime);

  if (onT1 >= SENSOR_COUNT || onT2 >= SENSOR_COUNT ||
      offT1 >= SENSOR_COUNT || offT2 >= SENSOR_COUNT) {
    return;
  }

  double tOn1 = dsSensors[onT1]->getValue();
  double tOn2 = dsSensors[onT2]->getValue();
  double tOff1 = dsSensors[offT1]->getValue();
  double tOff2 = dsSensors[offT2]->getValue();

  if (tOn1 < -100 || tOn2 < -100 ||
      tOff1 < -100 || tOff2 < -100) {
    return;
  }

  bool hvacEnabled = hvacPool->getMode() != SUPLA_HVAC_MODE_OFF;

  // HVAC OFF = pelne sterowanie reczne pompa ogrzewania
  if (!hvacEnabled) {
    heatPumpRunningInAuto = false;
    return;
  }

  double currentTemp = dsSensors[0]->getValue();

  bool hvacHeating = false;

  auto channel = hvacPool->getChannel();

  if (channel) {
    hvacHeating = channel->isHvacFlagHeating();
  }

  double startDelta = tOn1 - tOn2;
  double stopDelta  = tOff1 - tOff2;

  bool pumpState = relayHeatPump->isOn();

  // =====================
  // START AUTOMATYCZNY
  // =====================
  if (!pumpState && !heatPumpRunningInAuto) {

    if (hvacEnabled &&
        hvacHeating &&
        startDelta >= onDiff) {

      bool mainLockActive = (relayLock && relayLock->isOn());

      if (mainLockActive && lockHeating) {

        if (!heatingBlockNotified) {

          uint8_t notif = 0;

          auto cfg = Supla::Storage::ConfigInstance();

          if (cfg) {
            cfg->getUInt8("notif_lock", &notif);
          }

          if (notif) {

            char msg[220];

            snprintf(
                msg,
                sizeof(msg),
                "Pompa ogrzewania nie zostala uruchomiona. Aktywne jest zabezpieczenie. Solary %.1fC, basen %.1fC.",
                tOn1,
                dsSensors[0]->getValue());

            sendSmartNotification(
                0,
                "notif_lock",
                "SmartPool",
                String(msg));
          }

          heatingBlockNotified = true;
        }

        return;
      }

      heatingBlockNotified = false;

      relayHeatPump->turnOn();

      char msg[220];
      snprintf(msg,sizeof(msg),
        "Pompa ogrzewania została włączona.\nWoda w basenie ma %.1f°C.\nWoda w solarach ma %.1f°C.", currentTemp, tOn1);
      sendSmartNotification(4, "notif_heat", "SmartPool", String(msg));

      heatPumpRunningInAuto = true;
      heatPumpStartTime = millis();

      Serial.printf(
          "[HEAT] AUTO START %.1f >= %ld\n",
          startDelta,
          onDiff);
    }

    return;
  }

  // =====================
  // PRZEJĘCIE RĘCZNIE WŁĄCZONEJ POMPY
  // =====================
  if (pumpState &&
      !heatPumpRunningInAuto &&
      hvacEnabled) {

    heatPumpRunningInAuto = true;
    heatPumpStartTime = millis();

    Serial.println("[HEAT] MANUAL PUMP TAKEN OVER BY HVAC");
  }

  // =====================
  // MINIMALNY CZAS PRACY
  // =====================
  bool minTimeElapsed =
      (millis() - heatPumpStartTime) >=
      ((unsigned long)minTime * 60000UL);

  if (!minTimeElapsed) {
    return;
  }

  // =====================
  // STOP AUTOMATYCZNY
  // =====================
  bool stopRequest = false;

  // termostat wyłączony
  if (!hvacEnabled) {
    stopRequest = true;
    Serial.println("[HEAT] STOP - HVAC OFF");
  }

  // termostat osiągnął temperaturę
  if (!hvacHeating && pumpState) {
    stopRequest = true;
    sendSmartNotification(4, "notif_heat", "SmartPool",
      String("Pompa ogrzewania została wyłączona.\nOsiągnięto zadaną temperaturę.\nWoda w basenie ma ")
      + String(currentTemp,1) + "°C.");
    Serial.println("[HEAT] STOP - SETPOINT REACHED");
  }

  // za mała różnica temperatur
  if (stopDelta <= offDiff) {
    stopRequest = true;

    sendSmartNotification(4, "notif_heat", "SmartPool",
      String("Pompa ogrzewania została wyłączona.\nWoda w basenie ma ")
      + String(currentTemp,1) + "°C.");

    Serial.printf(
        "[HEAT] STOP %.1f <= %ld\n",
        stopDelta,
        offDiff);
  }

  if (stopRequest) {
    relayHeatPump->turnOff();
    heatPumpRunningInAuto = false;
  }
}

void checkChlorineReset() {
  if (!relayPump || !relayChlorine) return;

  bool pumpOn = relayPump->isOn();
  bool chlorineOn = relayChlorine->isOn();
  unsigned long currentMillis = millis();

  // Bezpiecznik: jeśli godziny są na 0, nie resetujemy sprzętowo
  if (chlorResetHours == 0) {
    chlorineResetPending = false;
    chlorineRunStartTime = 0;
    return;
  }

  if (!chlorineResetPending) {
    // Jeśli nie trwa reset, a wyłączono pompę lub chlor – zeruj licznik i wyjdź
    if (!(pumpOn && chlorineOn)) {
      chlorineRunStartTime = 0;
      return;
    }
    // Jeśli urządzenia działają, a licznik jeszcze nie ruszył – wystartuj go
    if (chlorineRunStartTime == 0) {
      chlorineRunStartTime = currentMillis;
    }
  } else {
    // Jeśli trwa reset, to tylko wyłączenie pompy przerywa procedurę
    if (!pumpOn) {
      chlorineResetPending = false;
      chlorineRunStartTime = 0;
      return;
    }
  }

  if (!chlorineResetPending) {
    unsigned long elapsedMs = currentMillis - chlorineRunStartTime;
    unsigned long limitMs = (unsigned long)chlorResetHours * 3600000UL;

    if (elapsedMs >= limitMs) {
      Serial.println("[Chlorine] Limit czasu pracy osiągnięty. Rozpoczynam reset (10s)...");
      relayChlorine->turnOff();
      chlorineResetPending = true;
      chlorineResetOffTime = currentMillis;
    }
  } else {
    // Jeśli minęło 10 sekund wyłączenia
    if (currentMillis - chlorineResetOffTime >= 10000UL) {
      Serial.println("[Chlorine] Reset zakończony. Ponowne włączanie chloru.");
      relayChlorine->turnOn();
      chlorineResetPending = false;
      chlorineRunStartTime = millis(); 
    }
  }
}

/*
 * =====================================================
 * MIESZANIE WODY
 * =====================================================
 * handleWaterMixing() –
 *   - odczytuje z konfiguracji: mix_interval (co ile minut), mix_duration (czas pracy)
 *   - jeśli mix_interval == 0: mieszanie wyłączone
 *   - co mix_interval minut włącza pompę filtracyjną (tylko pompę, bez kanałów zależnych)
 *   - włączenie następuje tylko gdy nie ma blokady (mainLockActive && lockPump)
 *   - po upływie mix_duration minut wyłącza pompę
 *   - wysyła powiadomienie o włączeniu pompy na czas mieszania wody
 *     (bez komunikatu wyłączenia)
 *   - powiadomienie powiązane z kanałem pompy filtracyjnej (kanał 1, notif_pump)
 */
void handleWaterMixing() {
  auto cfg = Supla::Storage::ConfigInstance();
  if (!cfg || !relayPump) return;

  int32_t mixInterval = 0;
  int32_t mixDuration = 0;
  cfg->getInt32("mix_interval", &mixInterval);
  cfg->getInt32("mix_duration", &mixDuration);

  // Jeśli interwał == 0, mieszanie wyłączone
  if (mixInterval == 0) {
    if (mixPumpActive && relayPump->isOn()) {
      relayPump->turnOff();
    }
    mixPumpActive = false;
    mixNextCycleTime = 0;
    return;
  }

  unsigned long currentMillis = millis();

  // Jeśli pompa działa w trybie mieszania
  if (mixPumpActive) {
    // Sprawdzenie czy pompa została wyłączona przez inny mechanizm
    if (!relayPump->isOn()) {
      mixPumpActive = false;
      mixNextCycleTime = 0;
      return;
    }

    // Sprawdzenie czy upłynął czas pracy
    if (currentMillis - mixPumpOnTime >= (unsigned long)mixDuration * 60000UL) {
      relayPump->turnOff();
      mixPumpActive = false;
      mixNextCycleTime = 0;
    }
    return;
  }

  // Timer liczy tylko gdy: pompa ogrzewania włączona i pompa filtracyjna wyłączona
  // Jeśli którykolwiek warunek nie jest spełniony – resetuj licznik
  bool heatPumpOn = (relayHeatPump && relayHeatPump->isOn());
  bool pumpOn = relayPump->isOn();

  if (!heatPumpOn || pumpOn) {
    mixNextCycleTime = currentMillis;
    return;
  }

  // Inicjalizacja licznika cyklu
  if (mixNextCycleTime == 0) {
    mixNextCycleTime = currentMillis;
  }

  // Sprawdzenie czy nadszedł czas następnego cyklu mieszania
  if (currentMillis - mixNextCycleTime >= (unsigned long)mixInterval * 60000UL) {
    bool mainLockActive = (relayLock && relayLock->isOn());

    // Blokada – nie włączaj pompy
    if (mainLockActive && lockPump) {
      mixNextCycleTime = currentMillis;  // spróbuj w następnym cyklu
      return;
    }

    // Włącz pompę tylko do mieszania wody
    relayPump->turnOn();
    mixPumpActive = true;
    mixPumpOnTime = currentMillis;

    // Powiadomienie o włączeniu pompy na czas mieszania wody
    String msg = "Pompa filtracyjna została włączona w celu mieszania wody na " + String(mixDuration) + " min.";
    sendSmartNotification(1, "notif_pump", "SmartPool", msg);
  }
}

/*
 * =====================================================
 * SETUP – INICJALIZACJA
 * =====================================================
 * setup() –
 *   - inicjalizuje Serial, EEPROM
 *   - tworzy clock SUPLA
 *   - ustawia nazwę i wersję oprogramowania urządzenia
 *   - dodaje elementy HTML:
 *       DeviceInfo, WifiParameters, ProtocolParameters,
 *       StatusLedParameters, TimeParameters, SmartPoolMenuLink
 *   - tworzy relay i przypisuje:
 *       channelNumber, defaultFunction, initialCaption
 *   - konfiguruje:
 *       przycisk oświetlenia (toggle oświetlenia, hold – zabezpieczenie)
 *       przycisk konfiguracji SUPLA
 *       HVAC (termostat basenu) z mainThermometer = czujnik 0 (basen)
 *   - scanDS18B20 i tworzenie obiektów ConfigurableDS18B20
 *   - ustawia certyfikaty SUPLA CA
 *   - rejestruje powiadomienia dla:
 *       -1 (globalne), 0 (zabezpieczenie), 1 (pompa), 4 (ogrzewanie)
 *   - inicjalizuje SuplaDevice.begin(21)
 *   - ustawia:
 *       HTTP updater (/update)
 *       route GET/POST dla /smartpool
 */
void setup() {
  Serial.begin(115200);
  delay(1000);

  EEPROM.begin(512);
  delay(10);

  new Supla::Clock;

  SuplaDevice.allowWorkInOfflineMode(0);
  SuplaDevice.setName("SUPLA-SmartPool");
  SuplaDevice.setSwVersion(firmware_version);

  new Supla::Html::DeviceInfo(&SuplaDevice);
  new Supla::Html::WifiParameters;
  new Supla::Html::ProtocolParameters(false, false);
  new Supla::Html::StatusLedParameters;
  new Supla::Html::TimeParameters(&SuplaDevice);
  new SmartPoolMenuLink();

  auto cfg = Supla::Storage::ConfigInstance();

  if (cfg) {
      cfg->getInt32("chlor_reset_hours", &chlorResetHours);

      Serial.print("[CONFIG] chlorResetHours = ");
      Serial.println(chlorResetHours);
  }

  relayLock = new Supla::Control::Relay(RELAY_0_GPIO, true);
  relayPump = new Supla::Control::Relay(RELAY_1_GPIO, true);
  relayChlorine = new Supla::Control::Relay(RELAY_2_GPIO, true);
  relayUV = new Supla::Control::LightRelay(RELAY_3_GPIO, true);
  relayHeatPump = new Supla::Control::Relay(RELAY_4_GPIO, true);
  relayLight = new Supla::Control::LightRelay(RELAY_5_GPIO, true);
  relayHarmonogram = new Supla::Control::Relay(RELAY_6_GPIO, true);

  relayLock->getChannel()->setChannelNumber(0);
  relayLock->setDefaultFunction(SUPLA_CHANNELFNC_POWERSWITCH);
  relayLock->setInitialCaption("Zabezpieczenie");

  relayPump->getChannel()->setChannelNumber(1);
  relayPump->setDefaultFunction(SUPLA_CHANNELFNC_POWERSWITCH);
  relayPump->setInitialCaption("Pompa filtracyjna");

  relayChlorine->getChannel()->setChannelNumber(2);
  relayChlorine->setDefaultFunction(SUPLA_CHANNELFNC_POWERSWITCH);
  relayChlorine->setInitialCaption("Generator chloru i ozonu");

  relayUV->getChannel()->setChannelNumber(3);
  relayUV->setDefaultFunction(SUPLA_CHANNELFNC_LIGHTSWITCH);
  relayUV->setInitialCaption("Lampa UV-C");

  relayHeatPump->getChannel()->setChannelNumber(4);
  relayHeatPump->setDefaultFunction(SUPLA_CHANNELFNC_POWERSWITCH);
  relayHeatPump->setInitialCaption("Pompa ogrzewania");

  relayLight->getChannel()->setChannelNumber(5);
  relayLight->setDefaultFunction(SUPLA_CHANNELFNC_LIGHTSWITCH);
  relayLight->setInitialCaption("Oświetlenie basenu");

  relayHarmonogram->getChannel()->setChannelNumber(6);
  relayHarmonogram->setDefaultFunction(SUPLA_CHANNELFNC_POWERSWITCH);
  relayHarmonogram->setInitialCaption("Harmonogram pompy filtracyjnej");
  relayHarmonogram->setDefaultStateRestore();

  pinMode(RELAY_7_GPIO, OUTPUT);
  pinMode(RELAY_8_GPIO, OUTPUT);
  digitalWrite(RELAY_7_GPIO, LOW);
  digitalWrite(RELAY_8_GPIO, LOW);

  auto buttonLight = new Supla::Control::Button(LIGHT_BUTTON_GPIO, true, true);
  buttonLight->setHoldTime(900);
  buttonLight->setMulticlickTime(450);

  auto atLight = new Supla::Control::ActionTrigger();
  atLight->setRelatedChannel(relayLight);
  atLight->attach(buttonLight);
  buttonLight->addAction(Supla::TOGGLE, relayLight, Supla::ON_CLICK_1);
  buttonLight->addAction(Supla::TOGGLE, relayLock, Supla::ON_HOLD);

  auto hvacOutput = new Supla::Control::InternalPinOutput(-1);
  hvacPool = new Supla::Control::HvacBase(hvacOutput);
  hvacPool->parameterFlags.SubfunctionReadonly = 1;
  hvacPool->setHeatCoolSupported(false);
  hvacPool->getChannel()->setChannelNumber(7);
  hvacPool->setInitialCaption("Termostat Basenu");
  hvacPool->setMainThermometerChannelNo(8);
  hvacPool->setDefaultTemperatureRoomMin(SUPLA_CHANNELFNC_HVAC_THERMOSTAT, 2000);
  hvacPool->setDefaultTemperatureRoomMax(SUPLA_CHANNELFNC_HVAC_THERMOSTAT, 4000);
  hvacPool->getChannel()->setHvacSetpointTemperatureHeat(3300);
  hvacPool->setTemperatureHisteresisMin(10);
  hvacPool->setTemperatureHisteresisMax(1000);
  hvacPool->setTemperatureHisteresis(10);

  scanDS18B20();
  for (int i = 0; i < SENSOR_COUNT; i++) {
    dsSensors[i] = new ConfigurableDS18B20(i);
    dsSensors[i]->getChannel()->setChannelNumber(8 + i);
    dsSensors[i]->setInitialCaption(SENSOR_NAMES[i]);
  }

  auto buttonCfg = new Supla::Control::Button(BUTTON_CFG_GPIO, true, true);
  buttonCfg->configureAsConfigButton(&SuplaDevice);

  SuplaDevice.setSuplaCACert(suplaCACert);
  SuplaDevice.setSupla3rdPartyCACert(supla3rdCACert);

  Supla::Notification::RegisterNotification(0); // Zabezpieczenie
  Supla::Notification::RegisterNotification(1); // Pompa filtracyjna
  Supla::Notification::RegisterNotification(4); // Pompa ogrzewania

  SuplaDevice.begin(21);

  if (suplaServer.getServerPtr()) {
    httpUpdater.setup(suplaServer.getServerPtr(), "/update");
    suplaServer.getServerPtr()->on("/smartpool", HTTP_GET, handleSmartPoolPage);
    suplaServer.getServerPtr()->on("/smartpool", HTTP_POST, handleSmartPoolSaveAction);
  }
}

/*
 * =====================================================
 * LOOP – GŁÓWNA PĘTLA
 * =====================================================
 * loop() –
 *   - SuplaDevice.iterate() – iteracja SUPLA
 *   - handleRelayLocks() – obsługa blokad relay
 *   - stopHeatPumpWhenThermostatOff() – stop pompy gdy HVAC OFF
 *   - monitorowanie stanu zabezpieczenia i wysyłanie powiadomienia
 *   - cykliczna obsługa:
 *       * sygnału LED na RELAY_7 (status HVAC enabled)
 *       * checkHvacSchedulePump() – harmonogram pompy
 *       * handleWaterMixing() – mieszanie wody
 *       * handleHeatPumpAuto() – automatyczna pompa ogrzewania
 *       * sygnału LED na RELAY_8 (status HVAC heating)
 *   - handleRelayDependencies() – zależności między relay
 *   - uruchomienie lokalnego serwera WWW
 */
void loop() {
  SuplaDevice.iterate();

  checkChlorineReset();

  handleRelayLocks();
  static bool lastLockStateNotif = false;
  static bool initLockNotif = false;
  if (relayLock) {
    bool currentLockState = relayLock->isOn();
    if (!initLockNotif) { lastLockStateNotif = currentLockState; initLockNotif=true; }
    else if (currentLockState != lastLockStateNotif) {
      sendSmartNotification(0, "notif_lock", "SmartPool",
        currentLockState ? "Zabezpieczenie zostało włączone." : "Zabezpieczenie zostało wyłączone.");
      lastLockStateNotif = currentLockState;
    }
  }

  static unsigned long lastHvacCheck = 0;
  static unsigned long lastStateFastCheck = 0;

  if (millis() - lastStateFastCheck >= 200) {
    lastStateFastCheck = millis();
    if (hvacPool) {
      bool hvacEnabled = hvacPool->getMode() != SUPLA_HVAC_MODE_OFF;
      digitalWrite(RELAY_7_GPIO, hvacEnabled ? HIGH : LOW);
    }
  }

  if (millis() - lastHvacCheck >= 10000) {
    lastHvacCheck = millis();
    checkHvacSchedulePump();
    handleWaterMixing();
    handleHeatPumpAuto();

    if (hvacPool) {
      bool hvacHeating = false;
      bool hvacEnabled = hvacPool->getMode() != SUPLA_HVAC_MODE_OFF;
      double currentTemp = dsSensors[0]->getValue();

      hvacHeating = false;

      auto channel = hvacPool->getChannel();

      if (channel) {
        hvacHeating = channel->isHvacFlagHeating();
      }

      bool mainLockActive = (relayLock && relayLock->isOn());
      if (mainLockActive && lockHeating) hvacHeating = false;
      digitalWrite(RELAY_8_GPIO, hvacHeating ? HIGH : LOW);
    }
  }

  handleRelayDependencies();

  static bool LOCAL_WEB_SERVER = false;
  if (!LOCAL_WEB_SERVER && Supla::Network::IsReady()) {
    LOCAL_WEB_SERVER = true;
    SuplaDevice.handleAction(0, Supla::START_LOCAL_WEB_SERVER);
  }
}