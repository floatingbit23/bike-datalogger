/**
 * @file ble_telemetry.h
 * @brief NimBLE GATT Server ("MotoLogger-BLE") for 20 Hz binary telemetry and 1-byte commands.
 *
 * WHY `NimBLE-Arduino` INSTEAD OF STANDARD ARDUINO `BLEDevice`?
 * The default ESP32 BLE library uses Bluedroid (Classic BT + BLE combined), consuming
 * >100 KB of RAM and nearly 1 MB of Flash. `NimBLE` is BLE-only: it uses less than half
 * the RAM/Flash, avoids heap fragmentation, and runs rock-solid alongside FreeRTOS.
 *
 * GATT STRUCTURE:
 *   Device Name : "MotoLogger-BLE"
 *   Service UUID: 4fafc201-1fb5-459e-8fcc-c5c9c331914b
 *     ├── Telemetry Characteristic (NOTIFY)         : beb5483e-36e1-4688-b7f5-ea07361b26a8 (18 bytes)
 *     └── Control   Characteristic (WRITE/WRITE_NR) : cba1d466-344c-4be3-ab3f-189f80dd7518 (1 byte)
 */
#pragma once

#include "telemetry_packet.h"
#include <stdint.h>

// Forward declarations keep NimBLE's heavy headers out of every file that includes this `.h`
class NimBLEServer;
class NimBLECharacteristic;

/**
 * @brief Function pointer type for delivering 1-byte commands received from the smartphone PWA.
 *
 * C++ BEGINNER NOTE:
 * `using CommandCallback = void (*)(BleCommand cmd);` defines a short nickname for
 * "a pointer to a function that accepts a `BleCommand` and returns nothing (`void`)".
 * In `main.cpp`, we pass a simple handler function to `ble.begin(onBleCommand)`.
 */
using CommandCallback = void (*)(BleCommand cmd);

class BleTelemetry {
public:
    BleTelemetry();

    /**
     * @brief Initializes NimBLE stack, registers GATT service/characteristics,
     *        and starts BLE Advertising as "MotoLogger-BLE".
     * @param onCommand Callback invoked whenever the PWA writes 0x01, 0x02, or 0x03.
     */
    void begin(CommandCallback onCommand);

    /**
     * @brief Sends an 18-byte binary telemetry notification if a client is subscribed.
     *        Non-blocking and safe to call at 20 Hz from `TaskBLETelemetry` (Core 0).
     */
    void sendTelemetry(const TelemetryPacket& packet);

    /**
     * @brief Returns true if a smartphone is currently connected via BLE.
     */
    bool isConnected() const { return _connected; }

    /**
     * @brief Returns true if the connected client has subscribed to NOTIFY (CCCD enabled).
     */
    bool isSubscribed() const { return _connected && _subscribed; }

    // Internal hooks invoked by NimBLE callback classes (kept public for clean friend-less wiring)
    void handleConnect();
    void handleDisconnect();
    void handleSubscribe(bool subscribed);
    void handleControlWrite(uint8_t rawCommandByte);

private:
    NimBLEServer*         _server;
    NimBLECharacteristic* _telemChar;
    NimBLECharacteristic* _controlChar;
    CommandCallback       _onCommand;

    volatile bool _connected;
    volatile bool _subscribed;
};
