#pragma once
#include <stdint.h>
#include <map>
#include <string>
extern std::map<std::string, uint8_t> nvs;   // empty: the namespace does not exist
struct Preferences {
    bool begin(const char* ns, bool readOnly) { return readOnly && std::string(ns) == "sfos_pins" && !nvs.empty(); }
    uint8_t getUChar(const char* key, uint8_t fallback) { return nvs.count(key) ? nvs[key] : fallback; }
    void end() {}
};
