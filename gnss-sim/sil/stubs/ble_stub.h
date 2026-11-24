// Minimal ESP32 BLE API (Bluedroid Arduino library) for running src/main.cpp
// on a PC. The harness plays the phone: it connects, completes pairing,
// subscribes to notifications and writes commands.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#define CONFIG_BT_ENABLED 1
#define CONFIG_BLUEDROID_ENABLED 1

#define ESP_LE_AUTH_REQ_SC_MITM_BOND 0x0D
#define ESP_BLE_ENC_KEY_MASK (1 << 0)
#define ESP_BLE_ID_KEY_MASK (1 << 1)
#define ESP_BLE_SM_ONLY_ACCEPT_SPECIFIED_SEC_AUTH 9
#define ESP_BLE_ONLY_ACCEPT_SPECIFIED_AUTH_ENABLE 1
#define ESP_GATT_PERM_READ_ENC_MITM (1 << 2)
#define ESP_GATT_PERM_WRITE_ENC_MITM (1 << 6)

typedef uint8_t esp_bd_addr_t[6];

struct esp_ble_auth_cmpl_t {
  esp_bd_addr_t bd_addr;
  bool key_present;
  bool success;
  uint8_t fail_reason;
};

struct esp_ble_bond_dev_t {
  esp_bd_addr_t bd_addr;
};

inline int esp_ble_gap_set_security_param(int, void*, uint8_t) { return 0; }
inline int esp_ble_gap_disconnect(uint8_t*) { return 0; }
inline int esp_ble_get_bond_device_num() { return 0; }
inline int esp_ble_get_bond_device_list(int*, esp_ble_bond_dev_t*) { return 0; }
inline int esp_ble_remove_bond_device(uint8_t*) { return 0; }

class BLEServer;
class BLECharacteristic;

class BLEServerCallbacks {
 public:
  virtual ~BLEServerCallbacks() = default;
  virtual void onConnect(BLEServer*) {}
  virtual void onDisconnect(BLEServer*) {}
};

class BLESecurityCallbacks {
 public:
  virtual ~BLESecurityCallbacks() = default;
  virtual uint32_t onPassKeyRequest() = 0;
  virtual void onPassKeyNotify(uint32_t) = 0;
  virtual bool onSecurityRequest() = 0;
  virtual bool onConfirmPIN(uint32_t) = 0;
  virtual void onAuthenticationComplete(esp_ble_auth_cmpl_t) = 0;
};

class BLECharacteristicCallbacks {
 public:
  virtual ~BLECharacteristicCallbacks() = default;
  virtual void onWrite(BLECharacteristic*) {}
};

class BLE2902 {
 public:
  void setNotifications(bool enabled) { notifications = enabled; }
  void setAccessPermissions(int) {}
  bool notifications = false;
};

class BLECharacteristic {
 public:
  static const uint32_t PROPERTY_READ = 1 << 0;
  static const uint32_t PROPERTY_WRITE = 1 << 1;
  static const uint32_t PROPERTY_NOTIFY = 1 << 2;

  explicit BLECharacteristic(const char* id) : uuid(id) {}
  void setAccessPermissions(int) {}
  void addDescriptor(BLE2902* descriptor) { cccd = descriptor; }
  void setCallbacks(BLECharacteristicCallbacks* cb) { callbacks = cb; }
  void setValue(const std::string& data) { value = data; }
  std::string getValue() { return value; }
  void notify();  // Defined by the harness: prints the value if subscribed.

  std::string uuid;
  std::string value;
  BLE2902* cccd = nullptr;
  BLECharacteristicCallbacks* callbacks = nullptr;
};

class BLEService {
 public:
  BLECharacteristic* createCharacteristic(const char* uuid, uint32_t) {
    characteristics.push_back(new BLECharacteristic(uuid));
    return characteristics.back();
  }
  void start() {}
  std::vector<BLECharacteristic*> characteristics;
};

class BLEServer {
 public:
  void setCallbacks(BLEServerCallbacks* cb) { callbacks = cb; }
  BLEService* createService(const char*) { return service = new BLEService(); }
  void startAdvertising() {}
  uint16_t getConnId() { return 0; }
  void disconnect(uint16_t) {}
  BLEServerCallbacks* callbacks = nullptr;
  BLEService* service = nullptr;
};

class BLEAdvertising {
 public:
  void addServiceUUID(const char*) {}
  void setScanResponse(bool) {}
  void setMinPreferred(int) {}
};

class BLESecurity {
 public:
  void setStaticPIN(uint32_t) {}
  void setAuthenticationMode(int) {}
  void setRespEncryptionKey(int) {}
};

class BLEDevice {
 public:
  static void init(const char*) {}
  static void setSecurityCallbacks(BLESecurityCallbacks* cb) { securityCallbacks = cb; }
  static BLEServer* createServer() { return server = new BLEServer(); }
  static BLEAdvertising* getAdvertising() {
    static BLEAdvertising advertising;
    return &advertising;
  }
  static void startAdvertising() {}

  static inline BLESecurityCallbacks* securityCallbacks = nullptr;
  static inline BLEServer* server = nullptr;
};
