/**
 * @file HLK-LD2410S-TcpBridge.h
 * @brief Optional ESP32 TCP-to-UART transparent bridge for HLK-LD2410S Host Tool.
 *
 * Keeps the radar UART closed with RX/TX pins held high-Z (INPUT) whenever no
 * TCP client is connected. Opening a TCP connection lazily initializes the
 * HardwareSerial port and forwards raw bytes in 128-byte chunks; disconnecting
 * or pausing/stopping immediately closes the UART and releases the pins.
 *
 * Include this header only in ESP32 translation units that use TCP redirection
 * so non-WiFi and non-ESP32 builds incur zero extra dependencies.
 */

#pragma once

#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiServer.h>
#include <esp_log.h>

class LD2410STcpBridge
{
public:
    static constexpr size_t CHUNK_SIZE = 128;

    /**
     * @brief Construct a TCP-to-UART bridge for an LD2410S radar module.
     * @param serial HardwareSerial port wired to the radar (e.g. Serial2)
     * @param rxPin ESP32 RX GPIO connected to radar OT1 (TX)
     * @param txPin ESP32 TX GPIO connected to radar RX
     * @param port TCP listening port (default 2323)
     * @param baudrate UART baud rate (default 115200)
     */
    LD2410STcpBridge(HardwareSerial &serial, int rxPin, int txPin,
                     uint16_t port = 2323, uint32_t baudrate = 115200)
        : _serial(serial),
          _rxPin(rxPin),
          _txPin(txPin),
          _port(port),
          _baudrate(baudrate),
          _server(port) {}

    /**
     * @brief Start listening for TCP clients while keeping the radar UART closed (high-Z).
     * @return true if the TCP listener started successfully.
     */
    bool begin()
    {
        _serialActive = false;
        _stopped = false;
        _paused = false;
        _clientWasConnected = false;
        _bytesToRadar = 0;
        _bytesFromRadar = 0;
        releasePins();

        _server.begin();
        _server.setNoDelay(true);
        if (_server) {
            ESP_LOGI(logTag(),
                     "LD2410S TCP Bridge listening on %s:%u (UART idle until client connects)",
                     WiFi.localIP().toString().c_str(), (unsigned int)_port);
            return true;
        }
        ESP_LOGE(logTag(), "LD2410S TCP Bridge FAILED to start on port %u!",
                 (unsigned int)_port);
        return false;
    }

    /**
     * @brief Permanently stop the bridge (e.g. before OTA): closes any active client,
     *        shuts down the UART, releases pins to high-Z, and stops the TCP listener.
     */
    void stop()
    {
        if (_stopped) {
            return;
        }
        _stopped = true;
        _paused = false;
        if (_client) {
            if (_client.connected()) {
                ESP_LOGI(logTag(),
                         "Stopping LD2410S TCP Bridge client (TCP->Radar: %u B, Radar->TCP: %u B).",
                         (unsigned int)_bytesToRadar, (unsigned int)_bytesFromRadar);
            }
            _client.stop();
        }
        _clientWasConnected = false;
        closeSerial();
        if (_server) {
            _server.stop();
        }
        ESP_LOGI(logTag(), "LD2410S TCP Bridge stopped.");
    }

    /**
     * @brief Temporarily pause accepting new TCP clients and close the UART
     *        (e.g. while running exclusive local radar calibration).
     * @return true if the listener was active and should be resumed later.
     */
    bool pause()
    {
        closeSerial();
        bool wasListening = (!_stopped && !_paused && (bool)_server);
        if (wasListening) {
            _server.stop();
            _paused = true;
        }
        return wasListening;
    }

    /**
     * @brief Resume the TCP listener after pause() or after a Wi-Fi reconnect.
     */
    void resume()
    {
        if (_stopped) {
            return;
        }
        _paused = false;
        if (!_server) {
            _server.begin();
            _server.setNoDelay(true);
            ESP_LOGI(logTag(), "LD2410S TCP Bridge %s on %s:%u",
                     _server ? "listening" : "FAILED",
                     WiFi.localIP().toString().c_str(), (unsigned int)_port);
        }
    }

    /**
     * @brief Ensure the TCP listener is running (e.g. after Wi-Fi reconnect).
     */
    void onWiFiConnected()
    {
        if (!_stopped && !_paused) {
            resume();
        }
    }

    /**
     * @brief Poll for TCP client connect/disconnect and forward buffered chunks.
     *        Call frequently from the main/bootdelay loop.
     */
    void loop()
    {
        if (_stopped || _paused) {
            return;
        }

        // Accept new client (replace any stale/previous client so reconnects aren't blocked)
        if (_server.hasClient()) {
            if (_client) {
                if (_client.connected()) {
                    ESP_LOGI(logTag(),
                             "Replacing previous LD2410S TCP Bridge client (TCP->Radar: %u B, Radar->TCP: %u B).",
                             (unsigned int)_bytesToRadar, (unsigned int)_bytesFromRadar);
                }
                _client.stop();
            }
            _client = _server.available();
            if (_client) {
                _client.setNoDelay(true);
                _bytesToRadar = 0;
                _bytesFromRadar = 0;
                _clientWasConnected = true;
                ESP_LOGI(logTag(), "LD2410S Host Tool connected from %s!",
                         _client.remoteIP().toString().c_str());
                openSerial();
            }
        }

        // Handle client disconnect and immediately release UART when idle
        if (_client && _client.connected()) {
            _clientWasConnected = true;
        } else if (_clientWasConnected || _serialActive) {
            if (_clientWasConnected) {
                ESP_LOGI(logTag(),
                         "LD2410S Host Tool disconnected (TCP->Radar: %u B, Radar->TCP: %u B).",
                         (unsigned int)_bytesToRadar, (unsigned int)_bytesFromRadar);
                _clientWasConnected = false;
            }
            if (_client) {
                _client.stop();
            }
            closeSerial();
        }

        // Buffered bidirectional passthrough between TCP and UART
        if (_client && _client.connected() && _serialActive) {
            uint8_t buf[CHUNK_SIZE];
            size_t len;
            while ((len = _client.available()) > 0) {
                if (len > sizeof(buf)) {
                    len = sizeof(buf);
                }
                size_t bytesRead = _client.read(buf, len);
                if (bytesRead == 0) {
                    break;
                }
                _serial.write(buf, bytesRead);
                _bytesToRadar += bytesRead;
                ESP_LOGV(logTag(), "TCP -> Radar: %u bytes", (unsigned int)bytesRead);
            }
            while ((len = _serial.available()) > 0) {
                if (len > sizeof(buf)) {
                    len = sizeof(buf);
                }
                size_t bytesRead = _serial.read(buf, len);
                if (bytesRead == 0) {
                    break;
                }
                _client.write(buf, bytesRead);
                _bytesFromRadar += bytesRead;
                ESP_LOGV(logTag(), "Radar -> TCP: %u bytes", (unsigned int)bytesRead);
            }
        }
    }

    /**
     * @brief Close the radar UART if open and set RX/TX pins to high-Z INPUT.
     */
    void closeSerial()
    {
        if (_serialActive) {
            _serial.end();
            _serialActive = false;
            ESP_LOGI(logTag(), "LD2410S TCP Bridge: UART closed (pins released)");
        }
        releasePins();
    }

    /**
     * @brief Release RX to high-Z INPUT and hold TX cleanly idle HIGH (INPUT_PULLUP)
     *        so an always-powered radar does not see a UART BREAK glitch.
     */
    void releasePins() const
    {
        if (_rxPin >= 0) {
            pinMode(_rxPin, INPUT);
        }
        if (_txPin >= 0) {
            pinMode(_txPin, INPUT_PULLUP);
        }
    }

    bool isClientConnected() { return (_client && _client.connected()); }
    bool isSerialActive() const { return _serialActive; }
    bool isStopped() const { return _stopped; }
    bool isPaused() const { return _paused; }
    uint16_t port() const { return _port; }
    uint32_t baudrate() const { return _baudrate; }
    uint32_t bytesToRadar() const { return _bytesToRadar; }
    uint32_t bytesFromRadar() const { return _bytesFromRadar; }

private:
    static const char *logTag() { return "LD2410S_TCP"; }

    void openSerial()
    {
        if (_serialActive) {
            while (_serial.available() > 0) {
                _serial.read();
            }
            return;
        }

        _serial.begin(_baudrate, SERIAL_8N1, _rxPin, _txPin);
        _serial.setRxFIFOFull(1);
        _serial.setRxTimeout(1);
        if (!_serial) {
            ESP_LOGE(logTag(), "LD2410S TCP Bridge: UART driver FAILED to start!");
            return;
        }

        while (_serial.available() > 0) {
            _serial.read();
        }

        _serialActive = true;
        ESP_LOGI(logTag(), "LD2410S TCP Bridge: UART opened (RX=%d TX=%d baud=%u)",
                 _rxPin, _txPin, (unsigned int)_baudrate);
    }

    HardwareSerial &_serial;
    int _rxPin;
    int _txPin;
    uint16_t _port;
    uint32_t _baudrate;
    WiFiServer _server;
    WiFiClient _client;
    bool _serialActive = false;
    bool _stopped = false;
    bool _paused = false;
    bool _clientWasConnected = false;
    uint32_t _bytesToRadar = 0;
    uint32_t _bytesFromRadar = 0;
};

#endif // ARDUINO_ARCH_ESP32 || ESP32
