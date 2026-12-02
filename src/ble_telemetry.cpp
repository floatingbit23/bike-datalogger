/**
 * @file ble_telemetry.cpp
 * @brief Implementation of the NimBLE GATT Server, auto-advertising, and 18-byte NOTIFY stream.
 */
#include "ble_telemetry.h"
#include "config.h"

#include <Arduino.h>
#include <NimBLEDevice.h>

namespace {

/**
 * @brief Handles BLE connection and disconnection events from the smartphone.
 *
 * C++ BEGINNER NOTE — INHERITANCE & `override`:
 * `class ServerCallbacks : public NimBLEServerCallbacks` creates a small helper
 * class that plugs into NimBLE. The `override` keyword lets the compiler verify
 * that our method signatures match NimBLE 1.4.2's exact virtual functions.
 */
class ServerCallbacks : public NimBLEServerCallbacks {
public:
    explicit ServerCallbacks(BleTelemetry* owner) : _owner(owner) {}

    void onConnect(NimBLEServer* pServer) override {
        (void)pServer;
        if (_owner != nullptr) {
            _owner->handleConnect();
        }
    }

    void onDisconnect(NimBLEServer* pServer) override {
        (void)pServer;
        if (_owner != nullptr) {
            _owner->handleDisconnect();
        }
    }

private:
    BleTelemetry* _owner;
};

/**
 * @brief Tracks when the PWA enables or disables CCCD notifications (`startNotifications()`).
 */
class TelemetryCallbacks : public NimBLECharacteristicCallbacks {
public:
    explicit TelemetryCallbacks(BleTelemetry* owner) : _owner(owner) {}

    void onSubscribe(NimBLECharacteristic* pCharacteristic,
                     ble_gap_conn_desc* desc,
                     uint16_t subValue) override {
        (void)pCharacteristic;
        (void)desc;
        // Bit 0 of `subValue` (0x0001) = Notifications enabled by the GATT client
        const bool notifyEnabled = (subValue & 0x0001) != 0;
        if (_owner != nullptr) {
            _owner->handleSubscribe(notifyEnabled);
        }
    }

private:
    BleTelemetry* _owner;
};

/**
 * @brief Receives 1-byte control commands (`0x01`, `0x02`, `0x03`) written by the PWA.
 */
class ControlCallbacks : public NimBLECharacteristicCallbacks {
public:
    explicit ControlCallbacks(BleTelemetry* owner) : _owner(owner) {}

    void onWrite(NimBLECharacteristic* pCharacteristic) override {
        if (pCharacteristic == nullptr || _owner == nullptr) {
            return;
        }
        const std::string value = pCharacteristic->getValue();
        if (!value.empty()) {
            const uint8_t cmdByte = static_cast<uint8_t>(value[0]);
            _owner->handleControlWrite(cmdByte);
        }
    }

private:
    BleTelemetry* _owner;
};

// Static callback pointers kept alive for the lifetime of the firmware
ServerCallbacks*    s_serverCbs  = nullptr;
TelemetryCallbacks* s_telemCbs   = nullptr;
ControlCallbacks*   s_controlCbs = nullptr;

}  // namespace

// =============================================================================
// CONSTRUCTOR
// =============================================================================
BleTelemetry::BleTelemetry()
    : _server(nullptr),
      _telemChar(nullptr),
      _controlChar(nullptr),
      _onCommand(nullptr),
      _connected(false),
      _subscribed(false) {}

// =============================================================================
// NIMBLE SERVER & GATT INITIALIZATION
// =============================================================================
void BleTelemetry::begin(CommandCallback onCommand) {
    _onCommand = onCommand;

    // 1. Initialize the lightweight NimBLE stack with our advertising name
    NimBLEDevice::init(BLE_DEVICE_NAME);

    // Max TX power (+9 dBm) ensures a clean link from tank-mounted box to handlebar phone
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);

    // 2. Create GATT Server and attach connect/disconnect callbacks
    _server = NimBLEDevice::createServer();
    s_serverCbs = new ServerCallbacks(this);
    _server->setCallbacks(s_serverCbs);

    // 3. Create our primary Telemetry Service using the shared 128-bit UUID
    NimBLEService* service = _server->createService(BLE_SERVICE_UUID);

    // 4. Characteristic 1: 18-byte Binary Telemetry (NOTIFY)
    // Note: NimBLE automatically creates the standard CCCD (0x2902) descriptor!
    _telemChar = service->createCharacteristic(
        BLE_CHAR_TELEMETRY_UUID,
        NIMBLE_PROPERTY::NOTIFY);
    s_telemCbs = new TelemetryCallbacks(this);
    _telemChar->setCallbacks(s_telemCbs);

    // 5. Characteristic 2: 1-byte Control Commands (WRITE & WRITE_NR)
    _controlChar = service->createCharacteristic(
        BLE_CHAR_CONTROL_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    s_controlCbs = new ControlCallbacks(this);
    _controlChar->setCallbacks(s_controlCbs);

    // 6. Start the GATT service
    service->start();

    // 7. Configure BLE Advertising so Chrome Web Bluetooth finds "MotoLogger-BLE"
    //    immediately when filtering by `BLE_SERVICE_UUID`.
    NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
    advertising->addServiceUUID(BLE_SERVICE_UUID);
    advertising->setScanResponse(true);
    advertising->start();

    Serial.printf("[BLE] NimBLE GATT Server advertising as \"%s\".\n", BLE_DEVICE_NAME);
}

// =============================================================================
// 20 Hz NON-BLOCKING BINARY TELEMETRY STREAM
// =============================================================================
void BleTelemetry::sendTelemetry(const TelemetryPacket& packet) {
    // Only spend radio airtime when a smartphone is connected AND subscribed to NOTIFY
    if (!_connected || !_subscribed || _telemChar == nullptr) {
        return;
    }

    // C++ BEGINNER NOTE — `reinterpret_cast<const uint8_t*>(&packet)`:
    // `&packet` gets the memory address of our 18-byte `TelemetryPacket` struct.
    // `reinterpret_cast<const uint8_t*>` tells the compiler: "Treat those exact 18 raw
    // bytes in RAM as an array of unsigned bytes so NimBLE can transmit them over the air."
    _telemChar->setValue(reinterpret_cast<const uint8_t*>(&packet), sizeof(TelemetryPacket));
    _telemChar->notify();
}

// =============================================================================
// CALLBACK HANDLERS
// =============================================================================
void BleTelemetry::handleConnect() {
    _connected = true;
    Serial.println("[BLE] Smartphone connected.");
}

void BleTelemetry::handleDisconnect() {
    _connected  = false;
    _subscribed = false;
    Serial.println("[BLE] Smartphone disconnected -> restarting BLE Advertising automatically.");

    // Automatically re-advertise so the PWA can reconnect seamlessly without rebooting ESP32!
    NimBLEDevice::startAdvertising();
}

void BleTelemetry::handleSubscribe(bool subscribed) {
    _subscribed = subscribed;
    Serial.printf("[BLE] Telemetry NOTIFY subscription %s.\n",
                  subscribed ? "ENABLED (streaming @ 20 Hz)" : "DISABLED");
}

void BleTelemetry::handleControlWrite(uint8_t rawCommandByte) {
    Serial.printf("[BLE] Received control command byte: 0x%02X\n", rawCommandByte);

    if (_onCommand == nullptr) {
        return;
    }

    switch (rawCommandByte) {
        case static_cast<uint8_t>(BleCommand::TOGGLE_RECORDING):
            _onCommand(BleCommand::TOGGLE_RECORDING);
            break;
        case static_cast<uint8_t>(BleCommand::RESET_PEAKS):
            _onCommand(BleCommand::RESET_PEAKS);
            break;
        case static_cast<uint8_t>(BleCommand::CALIBRATE_ZERO):
            _onCommand(BleCommand::CALIBRATE_ZERO);
            break;
        default:
            Serial.printf("[BLE] Ignoring unknown command: 0x%02X\n", rawCommandByte);
            break;
    }
}
