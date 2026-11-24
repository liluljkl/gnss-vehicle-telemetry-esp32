// Runs the unchanged firmware (src/main.cpp) on a PC with simulated hardware.
//
// Input: a timeline file, one event per line, sorted by time:
//   <ms> CONNECT            phone connects, pairs and subscribes
//   <ms> DISCONNECT         phone disconnects
//   <ms> CMD <text>         phone writes a command
//   <ms> UBX <hex>          receiver bytes arrive on the GNSS UART
//   <ms> END                stop the simulation
// Output (stdout), one line per event:
//   BLE <ms> <notification payload>
//   LOG <ms> <firmware Serial line>
//
// loop() runs once per simulated millisecond.

#include "../../src/main.cpp"

#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>

static uint64_t nowMicros = 0;
static uint8_t pinLevels[64] = {};

uint32_t millis() { return (uint32_t)(nowMicros / 1000); }
uint32_t micros() { return (uint32_t)nowMicros; }
void delay(uint32_t ms) { nowMicros += (uint64_t)ms * 1000; }

void pinMode(uint8_t pin, uint8_t mode) { pinLevels[pin] = mode == INPUT_PULLUP ? HIGH : LOW; }
void digitalWrite(uint8_t pin, uint8_t value) { pinLevels[pin] = value; }
int digitalRead(uint8_t pin) { return pinLevels[pin]; }

HardwareSerial Serial;
HardwareSerial Serial2;

void HardwareSerial::write(const char* text) {
  if (this != &Serial) return;
  for (const char* c = text; *c; c++) {
    if (*c == '\n') {
      std::printf("LOG %u %s\n", millis(), line_.c_str());  // not the member printf
      line_.clear();
    } else if (*c != '\r') {
      line_ += *c;
    }
  }
}

void BLECharacteristic::notify() {
  if (cccd != nullptr && cccd->notifications) {
    printf("BLE %u %s\n", millis(), value.c_str());
  }
}

struct Event {
  uint32_t ms;
  std::string kind;
  std::string data;
};

static BLECharacteristic* findCharacteristic(const char* uuid) {
  for (BLECharacteristic* c : BLEDevice::server->service->characteristics) {
    if (c->uuid == uuid) return c;
  }
  return nullptr;
}

static void apply(const Event& event) {
  BLEServer* server = BLEDevice::server;
  if (event.kind == "CONNECT") {
    server->callbacks->onConnect(server);
    esp_ble_auth_cmpl_t auth = {};
    auth.success = true;
    BLEDevice::securityCallbacks->onAuthenticationComplete(auth);
    findCharacteristic(CHAR_UUID_DATA)->cccd->setNotifications(true);
  } else if (event.kind == "DISCONNECT") {
    server->callbacks->onDisconnect(server);
  } else if (event.kind == "CMD") {
    BLECharacteristic* command = findCharacteristic(CHAR_UUID_COMMAND);
    command->setValue(event.data);
    command->callbacks->onWrite(command);
  } else if (event.kind == "UBX") {
    std::vector<uint8_t> bytes;
    for (size_t i = 0; i + 1 < event.data.size(); i += 2) {
      bytes.push_back((uint8_t)std::stoi(event.data.substr(i, 2), nullptr, 16));
    }
    Serial2.feed(bytes.data(), bytes.size());
  }
}

int main(int argc, char** argv) {
  if (argc != 2) {
    fprintf(stderr, "usage: %s <timeline.txt>\n", argv[0]);
    return 2;
  }

  std::ifstream input(argv[1]);
  std::vector<Event> events;
  std::string line;
  while (std::getline(input, line)) {
    std::istringstream fields(line);
    Event event;
    fields >> event.ms >> event.kind;
    std::getline(fields >> std::ws, event.data);
    events.push_back(event);
  }
  if (events.empty() || events.back().kind != "END") {
    fprintf(stderr, "timeline must end with an END event\n");
    return 2;
  }

  setup();
  size_t next = 0;
  for (uint32_t ms = 0; ms <= events.back().ms; ms++) {
    nowMicros = std::max(nowMicros, (uint64_t)ms * 1000);
    while (next < events.size() && events[next].ms <= ms) {
      apply(events[next++]);
    }
    loop();
  }
  return 0;
}
