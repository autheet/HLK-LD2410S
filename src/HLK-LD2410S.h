/**
 * @file LD2410S.h
 * @brief Driver library for LD2410S radar sensor (motion & distance)
 * @author PhuongNam720
 * @version 1.0
 * @date 2025-07-03
 */

#pragma once
#include <Arduino.h>

#if __has_include("../../../shared/paxcounter.conf")
#include "../../../shared/paxcounter.conf"
#endif
#if __has_include("../../src/paxcounter.conf")
#include "../../src/paxcounter.conf"
#endif

/**
 * @def LD2410S_ENABLE_LOG
 * @brief Enable or disable Serial debug logging (1 = enabled, 0 = disabled)
 */
#define LD2410S_ENABLE_LOG 0

#if LD2410S_ENABLE_LOG
#define LD2410S_LOG(...) Serial.printf(__VA_ARGS__)
#define LD2410S_LOG_LINE(x) Serial.println(x)
#else
#define LD2410S_LOG(...)
#define LD2410S_LOG_LINE(x)
#endif

/**
 * @class LD2410S
 * @brief Class to communicate and configure the LD2410S radar sensor.
 */
class LD2410S
{
public:
    static constexpr size_t RX_BUFFER_SIZE = 128; // Largest frame: 110-byte 16-gate threshold ACK
    static constexpr uint32_t FRAME_TIMEOUT_MS = 150;
    static constexpr uint32_t MIN_UNMANNED_DELAY_S = 10;
    static constexpr uint32_t MAX_UNMANNED_DELAY_S = 120;

    /**
     * @brief Constructor
     * @param serial Reference to HardwareSerial object
     * @param rxPin GPIO used for sensor TX
     * @param txPin GPIO used for sensor RX
     */
    LD2410S(HardwareSerial &serial, int rxPin, int txPin);

    /**
     * @brief Destructor
     */
    ~LD2410S();

    /**
     * @brief Configure serial and wait for valid data. Attempt to enter config mode.
     * @param baudrate 115200 or 256000
     * @return true if successful
     */
    bool begin(uint32_t baudrate = 115200);

    /**
     * @brief Configure serial for passive listening (skip config mode)
     * @param baudrate 115200 or 256000
     */
    void beginPassive(uint32_t baudrate = 115200);

    /**
     * @brief Stop UART, hold radar RX cleanly idle HIGH for waitMs, then restart UART and parser
     * @param baudrate 115200 or 256000
     * @param waitMs Pause duration in milliseconds between serial stop and start (default 150)
     */
    void resetSerial(uint32_t baudrate = 115200, uint32_t waitMs = 150);

    /**
     * @brief Perform a full UART stop/wait/start plus protocol re-sync (exits config mode cleanly)
     * @param baudrate 115200 or 256000
     * @param waitMs Pause duration in milliseconds between serial stop and start (default 150)
     * @return true if minimal-mode switch and config-mode exit both succeeded
     */
    bool softReset(uint32_t baudrate = 115200, uint32_t waitMs = 150);

    /**
     * @brief Set generic parameters like unmanned delay and reporting frequency
     * @param delay_s Unmanned delay in seconds (10 to 120; clamped to protocol minimum 10)
     * @param status_report_hz Status reporting frequency in Hz (0.5 to 8.0)
     * @param range_report_hz Distance reporting frequency in Hz (0.5 to 8.0)
     * @param response_speed Response speed (5 for Normal, 10 for Fast)
     * @return true if successful
     */
    bool writeGenericConfig(uint32_t delay_s, float status_report_hz, float range_report_hz, uint32_t response_speed);

    /**
     * @brief Read and process incoming frames (non-blocking)
     */
    void loop();

    /**
     * @brief Reset partial frame state and consecutive dropped-frame counter
     */
    void resetParser();

    /**
     * @brief Clear cached detection state (motion flag, raw target state, and distance)
     */
    void clearDetectionState();

    /**
     * @brief Total dropped/corrupt frames observed since construction
     */
    uint32_t droppedFrames() const;

    /**
     * @brief Consecutive dropped frames since the last valid accepted frame (saturates at 255)
     */
    uint8_t consecutiveDroppedFrames() const;

    /**
     * @brief Returns true if consecutive dropped frames reached dropThreshold
     */
    bool needsResync(uint8_t dropThreshold = 10) const;

    /**
     * @brief Enter configuration mode
     * @return true if success
     */
    bool enterConfigMode();

    /**
     * @brief Exit configuration mode
     * @return true if success
     */
    bool exitConfigMode();

    /**
     * @brief Switch to standard output mode (detailed)
     * @return true if success
     */
    bool switchToStandardMode();

    /**
     * @brief Switch to minimal output mode (shorter packets)
     * @return true if success
     */
    bool switchToMinimalMode();

    /**
     * @brief Read firmware version of the sensor
     * @param major Major version
     * @param minor Minor version
     * @param patch Patch version
     * @return true if response received
     */
    bool readFirmwareVersion(uint16_t &major, uint16_t &minor, uint16_t &patch);

    /**
     * @brief Read configuration parameters from sensor
     * @param farthest_distance Max detection distance
     * @param nearest_distance Min detection distance
     * @param delay_time Delay before entering static state
     * @param freq_status Report frequency for motion/static state
     * @param freq_distance Report frequency for distance
     * @param respond_speed Sensor response speed (normal/fast)
     * @return true if successful
     */
    bool readCommonParametersCommand(uint32_t &farthest_distance, uint32_t &nearest_distance, uint32_t &delay_time, uint32_t &freq_status, uint32_t &freq_distance, uint32_t &respond_speed);

    /**
     * @brief Write max and min distance (in units of distance gates, where 1 gate = 0.75m)
     * @param farthest_distance Max distance gate (1-16)
     * @param nearest_distance Min distance gate (0-16)
     * @return true if successful
     */
    bool writeDistanceConfig(uint32_t farthest_distance, uint32_t nearest_distance);

    /**
     * @brief Write trigger and hold thresholds for all distance gates (0-15)
     * @param trigger_threshold Moving sensitivity (0-100). Higher = less sensitive.
     * @param hold_threshold Static sensitivity (0-100). Higher = less sensitive.
     * @return true if successful
     */
    bool writeSensitivityConfig(uint32_t trigger_threshold, uint32_t hold_threshold);

    /**
     * @brief Write array of trigger and hold thresholds for all distance gates (0-15)
     * @param trigger_thresholds Array of 16 moving sensitivities.
     * @param hold_thresholds Array of 16 static sensitivities.
     * @return true if successful
     */
    bool writeSensitivityConfig(const uint32_t trigger_thresholds[16], const uint32_t hold_thresholds[16]);

    /**
     * @brief Run automatic background calibration
     * @param duration_s Duration in seconds (e.g., 120 for 2 mins)
     * @param trigger_factor Trigger threshold factor (default 2)
     * @param retention_factor Retention/hold threshold factor (default 1)
     * @return true if successful
     */
    bool runAutoCalibration(uint16_t duration_s, uint16_t trigger_factor = 2, uint16_t retention_factor = 1);

    /**
     * @brief Read background trigger thresholds
     * @param trigger_thresholds Array of 16 moving sensitivities
     * @return true if successful
     */
    bool readTriggerThresholds(uint32_t trigger_thresholds[16]);

    /**
     * @brief Read background hold thresholds
     * @param hold_thresholds Array of 16 static sensitivities
     * @return true if successful
     */
    bool readHoldThresholds(uint32_t hold_thresholds[16]);

    /**
     * @brief Read 8-byte serial number
     * @param buffer Buffer to store null-terminated serial number
     * @param len Buffer size (must be at least 9)
     * @return true if successful
     */
    bool readSerialNumber(char *buffer, size_t len);

    /**
     * @brief Check if motion is currently detected
     * @return true if motion detected
     */
    bool isMotionDetected() const;

    /**
     * @brief Get raw LD2410S target state byte from the last parsed frame
     *        (0/1 = unmanned, 2 = moving, 3 = stationary/micro-motion)
     */
    uint8_t getTargetState() const;

    /**
     * @brief Get the timestamp (millis) of the last parsed frame
     * @return millis timestamp
     */
    uint32_t lastFrameTime() const;

    /**
     * @brief Reset auto-calibration progress tracking before starting a new calibration
     */
    void resetAutoCalProgress();

    /**
     * @brief Returns true if at least one 0x03 auto-calibration progress frame was received
     */
    bool hasAutoCalProgress() const;

    /**
     * @brief Raw 16-bit progress value from the latest 0x03 calibration progress frame
     */
    uint16_t getAutoCalProgressRaw() const;

    /**
     * @brief Best-effort 0..100% auto-calibration progress (handles both 0..100 and 0..10000 scales)
     */
    uint8_t getAutoCalProgressPercent(uint32_t elapsedMs = 0, uint32_t expectedDurationMs = 0) const;

    /**
     * @brief Returns true once the 0x03 progress stream reaches 100% or normal presence frames resume
     */
    bool isAutoCalComplete(uint32_t elapsedMs, uint32_t expectedDurationMs) const;

    /**
     * @brief Timestamp (millis) of the most recent 0x03 calibration progress frame
     */
    uint32_t lastAutoCalProgressTime() const;

    /**
     * @brief Timestamp (millis) of the most recent presence data frame (minimal or standard, excluding 0x03)
     */
    uint32_t lastDataFrameTime() const;

    /**
     * @brief Get target distance
     * @return Distance in cm
     */
    uint16_t getDistance() const;

#ifdef LD2410S_FULL
    /**
     * @brief Get the raw energy gates array (64 bytes)
     */
    const uint8_t* getEnergyGates() const { return _energyGates; }
#endif

private:
    enum class FrameType : uint8_t { NONE, SHORT_DATA, STD_DATA, COMMAND };

    void processIncoming();
    void receiveByte(uint8_t byte);
    void handleFrame();
    void handleCommandAck(const uint8_t *frame, size_t len);
    void resetFrameState();
    void countDroppedFrame();
    void resyncBuffer();
    static bool isStartByte(uint8_t byte);

    /**
     * @brief Parse minimal output frame (6E <state> <dist_lo> <dist_hi> 62)
     */
    bool parseMinimalFrame(const uint8_t *frame, size_t len);

    /**
     * @brief Parse standard output frame (F4 F3 F2 F1 <2B len> <payload> F8 F7 F6 F5)
     */
    bool parseStandardFrame(const uint8_t *frame, size_t len);

#ifdef LD2410S_FULL
    uint8_t _energyGates[64] = {0}; ///< Raw energy bytes for 16 distance gates
#endif

protected:
    /**
     * @brief Write frame header: FD FC FB FA
     */
    void sendFrameHead();

    /**
     * @brief Write frame footer: 04 03 02 01
     */
    void sendFrameEnd();

    /**
     * @brief Wait for and capture a length-delimited command ACK frame via the unified parser
     */
    bool readAckFrame(uint8_t *ack, size_t maxLen, size_t &actualLen,
                      uint8_t expectedCmd, unsigned long timeoutMs);

    /**
     * @brief Write default configuration parameters to sensor
     * @return true if ACK received
     */
    bool writeGenericParametersCommand();

    HardwareSerial &_serial;       ///< Reference to serial port
    int _rxPin;                    ///< GPIO used for sensor TX
    int _txPin;                    ///< GPIO used for sensor RX
    bool _motion = false;          ///< Internal motion state
    uint8_t _targetState = 0;      ///< Raw target state from last parsed frame (0..3)
    uint16_t _distance = 0;        ///< Last known distance
    uint32_t _lastFrameTime = 0;   ///< Last frame millis (any data/progress frame)
    uint32_t _lastDataFrameTime = 0; ///< Last presence data frame millis (excludes 0x03 progress)
    bool _calProgressSeen = false;
    uint16_t _calProgressRaw = 0;
    uint16_t _calProgressMaxRaw = 0;
    uint32_t _calLastProgressTime = 0;

    // Unified frame parser state
    uint8_t _rxBuf[RX_BUFFER_SIZE] = {0};
    uint8_t _rxLen = 0;
    uint8_t _expectedLen = 0;
    FrameType _frameType = FrameType::NONE;
    uint32_t _lastByteTime = 0;
    uint32_t _droppedFrames = 0;
    uint8_t _consecutiveDropped = 0;
    bool _inResync = false;
    bool _resyncNeeded = false;

    // Active command ACK capture slot (populated only during readAckFrame)
    uint8_t *_ackOutBuf = nullptr;
    size_t _ackOutCap = 0;
    size_t _ackOutLen = 0;
    uint8_t _ackExpectedCmd = 0;
    bool _ackReady = false;
};
