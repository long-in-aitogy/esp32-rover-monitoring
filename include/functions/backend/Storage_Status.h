#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>

void appendStorageStatus(JsonObject system);
bool clearUnusedWifi(String &error);
bool saveMigratedWifi(const String &ssid, const String &password);
