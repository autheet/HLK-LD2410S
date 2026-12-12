#include "HLK-LD2410S.h"

/*
 * LD2410S wire frame formats:
 *   Minimal data  : 6E <state> <dist_lo> <dist_hi> 62 (5 bytes)
 *   Standard data : F4 F3 F2 F1 <len_lo> <len_hi> <payload[len]> F8 F7 F6 F5
 *   Command / ACK : FD FC FB FA <len_lo> <len_hi> <payload[len]> 04 03 02 01
 */

static uint32_t parseLEUint32(const uint8_t *data)
{
    return static_cast<uint32_t>(data[0]) |
           (static_cast<uint32_t>(data[1]) << 8) |
           (static_cast<uint32_t>(data[2]) << 16) |
           (static_cast<uint32_t>(data[3]) << 24);
}

LD2410S::LD2410S(HardwareSerial &serial, int rxPin, int txPin)
    : _serial(serial), _rxPin(rxPin), _txPin(txPin) {}

LD2410S::~LD2410S() = default;

bool LD2410S::isStartByte(uint8_t byte)
{
    return byte == 0x6E || byte == 0xF4 || byte == 0xFD;
}

void LD2410S::resetFrameState()
{
    _rxLen = 0;
    _expectedLen = 0;
    _frameType = FrameType::NONE;
}

void LD2410S::resetParser()
{
    resetFrameState();
    _consecutiveDropped = 0;
    _resyncNeeded = false;
}

void LD2410S::clearDetectionState()
{
    _motion = false;
    _targetState = 0;
    _distance = 0;
}

void LD2410S::resetAutoCalProgress()
{
    _calProgressSeen = false;
    _calProgressRaw = 0;
    _calProgressMaxRaw = 0;
    _calLastProgressTime = 0;
}

bool LD2410S::hasAutoCalProgress() const
{
    return _calProgressSeen;
}

uint16_t LD2410S::getAutoCalProgressRaw() const
{
    return _calProgressRaw;
}

uint8_t LD2410S::getAutoCalProgressPercent(uint32_t elapsedMs, uint32_t expectedDurationMs) const
{
    if (!_calProgressSeen) {
        return 0;
    }
    if (_calProgressMaxRaw > 100) {
        uint16_t pct = _calProgressRaw / 100;
        return pct > 100 ? 100 : static_cast<uint8_t>(pct);
    }
    // Before raw exceeds 100, avoid flashing 50..100% during the first ~10% of the scan
    // if the chip uses the 0..10000 (percent * 100) scale.
    if (expectedDurationMs > 0 && elapsedMs < (expectedDurationMs / 10UL) && _calProgressRaw >= 50) {
        return 0;
    }
    return _calProgressRaw > 100 ? 100 : static_cast<uint8_t>(_calProgressRaw);
}

bool LD2410S::isAutoCalComplete(uint32_t elapsedMs, uint32_t expectedDurationMs) const
{
    if (!_calProgressSeen) {
        return false;
    }
    // Explicit 100.00% on 0..10000 scale (progress * 100)
    if (_calProgressRaw >= 10000) {
        return true;
    }
    uint32_t minExpectedMs = (expectedDurationMs * 80UL) / 100UL;
    // Explicit 100% on 0..100 scale (guarded against 1.00% == 100 early in a 0..10000 scan)
    if (_calProgressMaxRaw <= 100 && _calProgressRaw >= 100 && elapsedMs >= minExpectedMs) {
        return true;
    }
    // Radar stopped emitting 0x03 progress frames and resumed normal presence frames
    if (_lastDataFrameTime > _calLastProgressTime && elapsedMs >= minExpectedMs) {
        return true;
    }
    return false;
}

uint32_t LD2410S::lastAutoCalProgressTime() const
{
    return _calLastProgressTime;
}

uint32_t LD2410S::lastDataFrameTime() const
{
    return _lastDataFrameTime;
}

uint32_t LD2410S::droppedFrames() const
{
    return _droppedFrames;
}

uint8_t LD2410S::consecutiveDroppedFrames() const
{
    return _consecutiveDropped;
}

bool LD2410S::needsResync(uint8_t dropThreshold) const
{
    return _consecutiveDropped >= dropThreshold;
}

void LD2410S::countDroppedFrame()
{
    _droppedFrames++;
    if (_consecutiveDropped < UINT8_MAX) {
        _consecutiveDropped++;
    }
}

void LD2410S::resyncBuffer()
{
    if (_inResync) {
        _resyncNeeded = true;
        return;
    }

    if (_rxLen <= 1) {
        resetFrameState();
        return;
    }

    uint8_t saved[RX_BUFFER_SIZE];
    uint8_t savedLen = _rxLen - 1;
    memcpy(saved, &_rxBuf[1], savedLen);
    resetFrameState();

    _inResync = true;
    uint8_t cursor = 0;
    while (cursor < savedLen) {
        while (cursor < savedLen && !isStartByte(saved[cursor])) {
            cursor++;
        }
        if (cursor >= savedLen) {
            break;
        }

        _resyncNeeded = false;
        uint8_t frameStartIdx = cursor;
        for (uint8_t i = cursor; i < savedLen; ++i) {
            if (_rxLen == 0) {
                frameStartIdx = i;
            }
            receiveByte(saved[i]);
            if (_resyncNeeded) {
                resetFrameState();
                cursor = frameStartIdx + 1;
                break;
            }
            if (i + 1 == savedLen) {
                cursor = savedLen;
            }
        }
    }
    _inResync = false;
    _resyncNeeded = false;
}

void LD2410S::receiveByte(uint8_t byte)
{
    if (_rxLen == 0) {
        if (byte == 0x6E) {
            _rxBuf[0] = byte;
            _rxLen = 1;
            _frameType = FrameType::SHORT_DATA;
            _expectedLen = 5;
        } else if (byte == 0xF4) {
            _rxBuf[0] = byte;
            _rxLen = 1;
            _frameType = FrameType::STD_DATA;
            _expectedLen = 0;
        } else if (byte == 0xFD) {
            _rxBuf[0] = byte;
            _rxLen = 1;
            _frameType = FrameType::COMMAND;
            _expectedLen = 0;
        }
        return;
    }

    if (_rxLen >= RX_BUFFER_SIZE) {
        countDroppedFrame();
        resyncBuffer();
        return;
    }

    _rxBuf[_rxLen++] = byte;

    switch (_frameType) {
    case FrameType::SHORT_DATA:
        if (_rxLen == 5) {
            handleFrame();
        }
        break;

    case FrameType::STD_DATA:
        if ((_rxLen == 2 && _rxBuf[1] != 0xF3) ||
            (_rxLen == 3 && _rxBuf[2] != 0xF2) ||
            (_rxLen == 4 && _rxBuf[3] != 0xF1)) {
            countDroppedFrame();
            resyncBuffer();
            return;
        }
        if (_rxLen == 6) {
            uint16_t payloadLen = static_cast<uint16_t>(_rxBuf[4]) |
                                  (static_cast<uint16_t>(_rxBuf[5]) << 8);
            if (payloadLen < 3 || static_cast<size_t>(payloadLen) + 10 > RX_BUFFER_SIZE) {
                countDroppedFrame();
                resyncBuffer();
                return;
            }
            _expectedLen = static_cast<uint8_t>(payloadLen + 10);
        } else if (_expectedLen > 0 && _rxLen == _expectedLen) {
            handleFrame();
        }
        break;

    case FrameType::COMMAND:
        if ((_rxLen == 2 && _rxBuf[1] != 0xFC) ||
            (_rxLen == 3 && _rxBuf[2] != 0xFB) ||
            (_rxLen == 4 && _rxBuf[3] != 0xFA)) {
            countDroppedFrame();
            resyncBuffer();
            return;
        }
        if (_rxLen == 6) {
            uint16_t payloadLen = static_cast<uint16_t>(_rxBuf[4]) |
                                  (static_cast<uint16_t>(_rxBuf[5]) << 8);
            if (payloadLen < 4 || static_cast<size_t>(payloadLen) + 10 > RX_BUFFER_SIZE) {
                countDroppedFrame();
                resyncBuffer();
                return;
            }
            _expectedLen = static_cast<uint8_t>(payloadLen + 10);
        } else if (_expectedLen > 0 && _rxLen == _expectedLen) {
            handleFrame();
        }
        break;

    case FrameType::NONE:
    default:
        resetFrameState();
        break;
    }
}

void LD2410S::handleFrame()
{
    switch (_frameType) {
    case FrameType::SHORT_DATA:
        if (_rxLen == 5 && _rxBuf[4] == 0x62 && parseMinimalFrame(_rxBuf, _rxLen)) {
            _consecutiveDropped = 0;
            resetFrameState();
        } else {
            countDroppedFrame();
            resyncBuffer();
        }
        break;

    case FrameType::STD_DATA:
        if (_rxLen >= 13 &&
            _rxBuf[_rxLen - 4] == 0xF8 && _rxBuf[_rxLen - 3] == 0xF7 &&
            _rxBuf[_rxLen - 2] == 0xF6 && _rxBuf[_rxLen - 1] == 0xF5 &&
            parseStandardFrame(_rxBuf, _rxLen)) {
            _consecutiveDropped = 0;
            resetFrameState();
        } else {
            countDroppedFrame();
            resyncBuffer();
        }
        break;

    case FrameType::COMMAND:
        if (_rxLen >= 14 &&
            _rxBuf[_rxLen - 4] == 0x04 && _rxBuf[_rxLen - 3] == 0x03 &&
            _rxBuf[_rxLen - 2] == 0x02 && _rxBuf[_rxLen - 1] == 0x01) {
            _consecutiveDropped = 0;
            handleCommandAck(_rxBuf, _rxLen);
            resetFrameState();
        } else {
            countDroppedFrame();
            resyncBuffer();
        }
        break;

    case FrameType::NONE:
    default:
        resetFrameState();
        break;
    }
}

void LD2410S::handleCommandAck(const uint8_t *frame, size_t len)
{
    if (len < 14) {
        return;
    }

    if (_ackOutBuf != nullptr && !_ackReady &&
        frame[6] == _ackExpectedCmd && frame[7] == 0x01) {
        if (len <= _ackOutCap) {
            memcpy(_ackOutBuf, frame, len);
            _ackOutLen = len;
            _ackReady = true;
        }
    }
}

void LD2410S::processIncoming()
{
    uint32_t now = millis();
    if (_rxLen > 0 && (now - _lastByteTime) > FRAME_TIMEOUT_MS) {
        countDroppedFrame();
        resetFrameState();
    }

    while (_serial.available()) {
        uint8_t byte = static_cast<uint8_t>(_serial.read());
        _lastByteTime = millis();
        receiveByte(byte);
        if (_ackOutBuf != nullptr && _ackReady) {
            break;
        }
    }
}

void LD2410S::loop()
{
    processIncoming();
}

bool LD2410S::begin(uint32_t baudrate)
{
    _serial.begin(baudrate, SERIAL_8N1, _rxPin, _txPin);
    resetParser();
    delay(100);

    bool inConfig = false;
    for (int i = 0; i < 2; ++i) {
        if (enterConfigMode()) {
            inConfig = true;
            break;
        }
        LD2410S_LOG_LINE("Enter config mode failed!. Try again");
        delay(100);
    }
    if (!inConfig) {
        return false;
    }

    for (int i = 0; i < 2; ++i) {
        if (switchToMinimalMode()) {
            return true;
        }
        LD2410S_LOG_LINE("Switch to minimal mode failed!. Try again");
        delay(50);
    }

    // Never leave the radar stranded in config mode (silences UART and OT2)
    exitConfigMode();
    return false;
}

void LD2410S::beginPassive(uint32_t baudrate)
{
    _serial.begin(baudrate, SERIAL_8N1, _rxPin, _txPin);
    resetParser();
}

void LD2410S::resetSerial(uint32_t baudrate, uint32_t waitMs)
{
    _serial.end();
    if (_rxPin >= 0) {
        pinMode(_rxPin, INPUT);
    }
    if (_txPin >= 0) {
        // Hold radar RX cleanly idle HIGH during UART pause to avoid a BREAK glitch
        pinMode(_txPin, INPUT_PULLUP);
    }
    if (waitMs > 0) {
        delay(waitMs);
    }
    _serial.begin(baudrate, SERIAL_8N1, _rxPin, _txPin);
    while (_serial.available()) {
        _serial.read();
    }
    resetParser();
}

bool LD2410S::softReset(uint32_t baudrate, uint32_t waitMs)
{
    resetSerial(baudrate, waitMs);

    // Recover if the radar was stranded in config mode from a prior session
    exitConfigMode();

    bool inConfig = false;
    for (int i = 0; i < 2; ++i) {
        if (enterConfigMode()) {
            inConfig = true;
            break;
        }
        delay(50);
    }
    if (!inConfig) {
        return false;
    }

    bool modeOk = false;
    for (int i = 0; i < 2; ++i) {
        if (switchToMinimalMode()) {
            modeOk = true;
            break;
        }
        delay(50);
    }

    // Always exit config mode so the radar resumes detection and UART/OT2 output
    bool exited = false;
    for (int i = 0; i < 2; ++i) {
        if (exitConfigMode()) {
            exited = true;
            break;
        }
        delay(50);
    }
    return modeOk && exited;
}

uint32_t LD2410S::lastFrameTime() const
{
    return _lastFrameTime;
}

bool LD2410S::parseMinimalFrame(const uint8_t *frame, size_t len)
{
    if (len < 5) {
        return false;
    }

    if (frame[0] != 0x6E || frame[4] != 0x62) {
        return false;
    }

    uint8_t target_state = frame[1];
    if (target_state == 0 || target_state == 1) {
        _motion = false;
    } else if (target_state == 2 || target_state == 3) {
        _motion = true;
    } else {
        return false;
    }

    _targetState = target_state;
    _lastFrameTime = millis();
    _lastDataFrameTime = _lastFrameTime;
    _distance = (static_cast<uint16_t>(frame[3]) << 8) | frame[2];
    return true;
}

bool LD2410S::parseStandardFrame(const uint8_t *frame, size_t len)
{
    // Auto-threshold calibration progress frame:
    // F4 F3 F2 F1 <len_lo> <len_hi> 03 <prog_lo> <prog_hi> F8 F7 F6 F5
    if (len >= 13 && len <= 16 && frame[6] == 0x03) {
        uint16_t raw = static_cast<uint16_t>(frame[7]) |
                       (static_cast<uint16_t>(frame[8]) << 8);
        _calProgressRaw = raw;
        if (raw > _calProgressMaxRaw) {
            _calProgressMaxRaw = raw;
        }
        _calProgressSeen = true;
        _calLastProgressTime = millis();
        _lastFrameTime = _calLastProgressTime;
        return true;
    }

    if (len < 14) {
        return false;
    }

    uint8_t target_state = frame[7];
    if (target_state > 3) {
        return false;
    }

    _targetState = target_state;
    _lastFrameTime = millis();
    _lastDataFrameTime = _lastFrameTime;
    _motion = (target_state == 2 || target_state == 3);
    _distance = static_cast<uint16_t>(frame[8]) | (static_cast<uint16_t>(frame[9]) << 8);

#ifdef LD2410S_FULL
    if (len >= 16) {
        size_t avail_energy = len - 16; // 12-byte prefix + 4-byte footer
        size_t copy_len = avail_energy < sizeof(_energyGates) ? avail_energy : sizeof(_energyGates);
        memcpy(_energyGates, &frame[12], copy_len);
        if (copy_len < sizeof(_energyGates)) {
            memset(&_energyGates[copy_len], 0, sizeof(_energyGates) - copy_len);
        }
    } else {
        memset(_energyGates, 0, sizeof(_energyGates));
    }
#endif

    return true;
}

bool LD2410S::isMotionDetected() const
{
    return _motion;
}

uint8_t LD2410S::getTargetState() const
{
    return _targetState;
}

uint16_t LD2410S::getDistance() const
{
    return _distance;
}

void LD2410S::sendFrameHead()
{
    static const uint8_t head[4] = {0xFD, 0xFC, 0xFB, 0xFA};
    _serial.write(head, sizeof(head));
}

void LD2410S::sendFrameEnd()
{
    static const uint8_t tail[4] = {0x04, 0x03, 0x02, 0x01};
    _serial.write(tail, sizeof(tail));
}

bool LD2410S::readAckFrame(uint8_t *ack, size_t maxLen, size_t &actualLen,
                           uint8_t expectedCmd, unsigned long timeoutMs)
{
    actualLen = 0;
    if (!ack || maxLen < 14) {
        return false;
    }

    _ackOutBuf = ack;
    _ackOutCap = maxLen;
    _ackOutLen = 0;
    _ackExpectedCmd = expectedCmd;
    _ackReady = false;

    unsigned long start = millis();
    while (millis() - start < timeoutMs) {
        processIncoming();
        if (_ackReady) {
            actualLen = _ackOutLen;
            _ackOutBuf = nullptr;
            _ackOutCap = 0;
            return true;
        }
        if (!_serial.available()) {
            delay(1);
        }
    }

    _ackOutBuf = nullptr;
    _ackOutCap = 0;
    return false;
}

bool LD2410S::switchToStandardMode()
{
    processIncoming();

    sendFrameHead();
    const uint8_t cmd[] = {0x08, 0x00, 0x7A, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00};
    _serial.write(cmd, sizeof(cmd));
    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (readAckFrame(ack, sizeof(ack), actualLen, 0x7A, 1000) &&
        actualLen >= 14 && ack[8] == 0x00 && ack[9] == 0x00) {
        LD2410S_LOG_LINE("Change to standard data output mode success");
        return true;
    }
    return false;
}

bool LD2410S::switchToMinimalMode()
{
    processIncoming();

    sendFrameHead();
    const uint8_t cmd[] = {0x08, 0x00, 0x7A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    _serial.write(cmd, sizeof(cmd));
    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (readAckFrame(ack, sizeof(ack), actualLen, 0x7A, 1000) &&
        actualLen >= 14 && ack[8] == 0x00 && ack[9] == 0x00) {
        LD2410S_LOG_LINE("Change to minimal data output mode success");
        return true;
    }
    return false;
}

bool LD2410S::enterConfigMode()
{
    processIncoming();

    sendFrameHead();
    const uint8_t cmd[] = {0x04, 0x00, 0xFF, 0x00, 0x01, 0x00};
    _serial.write(cmd, sizeof(cmd));
    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (readAckFrame(ack, sizeof(ack), actualLen, 0xFF, 500) &&
        actualLen >= 14 && ack[8] == 0x00 && ack[9] == 0x00) {
        LD2410S_LOG_LINE("Enter config mode Ok");
        return true;
    }
    return false;
}

bool LD2410S::exitConfigMode()
{
    processIncoming();

    sendFrameHead();
    const uint8_t cmd[] = {0x02, 0x00, 0xFE, 0x00};
    _serial.write(cmd, sizeof(cmd));
    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (readAckFrame(ack, sizeof(ack), actualLen, 0xFE, 500) &&
        actualLen >= 14 && ack[8] == 0x00 && ack[9] == 0x00) {
        clearDetectionState();
        LD2410S_LOG_LINE("Exit config mode Ok");
        return true;
    }
    return false;
}

bool LD2410S::writeGenericParametersCommand()
{
    processIncoming();

    const uint8_t farthest_distance[6] = {0x05, 0x00, 0x01, 0x00, 0x00, 0x00};
    const uint8_t nearest_distance[6] = {0x0A, 0x00, 0x00, 0x00, 0x00, 0x00};
    const uint8_t delay_time[6] = {0x06, 0x00, 0x0A, 0x00, 0x00, 0x00};
    const uint8_t freq_status_report[6] = {0x02, 0x00, 0x28, 0x00, 0x00, 0x00};
    const uint8_t freq_distance_report[6] = {0x0C, 0x00, 0x28, 0x00, 0x00, 0x00};
    const uint8_t response_speed[6] = {0x0B, 0x00, 0x0A, 0x00, 0x00, 0x00};

    sendFrameHead();
    const uint8_t cmd[] = {0x26, 0x00, 0x70, 0x00};
    _serial.write(cmd, sizeof(cmd));
    _serial.write(farthest_distance, sizeof(farthest_distance));
    _serial.write(nearest_distance, sizeof(nearest_distance));
    _serial.write(delay_time, sizeof(delay_time));
    _serial.write(freq_status_report, sizeof(freq_status_report));
    _serial.write(freq_distance_report, sizeof(freq_distance_report));
    _serial.write(response_speed, sizeof(response_speed));
    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (readAckFrame(ack, sizeof(ack), actualLen, 0x70, 1000) &&
        actualLen >= 14 && ack[8] == 0x00 && ack[9] == 0x00) {
        LD2410S_LOG_LINE("Write generic parameters Ok");
        return true;
    }
    return false;
}

bool LD2410S::writeGenericConfig(uint32_t delay_s, float status_report_hz, float range_report_hz, uint32_t response_speed)
{
    if (delay_s < MIN_UNMANNED_DELAY_S) {
        delay_s = MIN_UNMANNED_DELAY_S;
    } else if (delay_s > MAX_UNMANNED_DELAY_S) {
        delay_s = MAX_UNMANNED_DELAY_S;
    }

    processIncoming();

    sendFrameHead();
    const uint8_t cmd[] = {0x1A, 0x00, 0x70, 0x00}; // 26 bytes for 4 parameters
    _serial.write(cmd, sizeof(cmd));

    // Parameter 1: Unmanned Delay Time
    uint8_t delay_param[6] = {0x06, 0x00, 0x00, 0x00, 0x00, 0x00};
    delay_param[2] = delay_s & 0xFF;
    delay_param[3] = (delay_s >> 8) & 0xFF;
    _serial.write(delay_param, sizeof(delay_param));

    // Parameter 2: Status Reporting Frequency
    uint8_t freq_param[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t freq_val = static_cast<uint32_t>(status_report_hz * 10.0f);
    freq_param[2] = freq_val & 0xFF;
    freq_param[3] = (freq_val >> 8) & 0xFF;
    _serial.write(freq_param, sizeof(freq_param));

    // Parameter 3: Range Reporting Frequency
    uint8_t range_freq_param[6] = {0x0C, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t range_freq_val = static_cast<uint32_t>(range_report_hz * 10.0f);
    range_freq_param[2] = range_freq_val & 0xFF;
    range_freq_param[3] = (range_freq_val >> 8) & 0xFF;
    _serial.write(range_freq_param, sizeof(range_freq_param));

    // Parameter 4: Response Speed
    uint8_t resp_param[6] = {0x0B, 0x00, 0x00, 0x00, 0x00, 0x00};
    resp_param[2] = response_speed & 0xFF;
    resp_param[3] = (response_speed >> 8) & 0xFF;
    _serial.write(resp_param, sizeof(resp_param));

    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (readAckFrame(ack, sizeof(ack), actualLen, 0x70, 1000) &&
        actualLen >= 14 && ack[8] == 0x00 && ack[9] == 0x00) {
        LD2410S_LOG_LINE("Write generic config Ok");
        return true;
    }
    return false;
}

bool LD2410S::readCommonParametersCommand(uint32_t &farthest_distance, uint32_t &nearest_distance, uint32_t &delay_time, uint32_t &freq_status, uint32_t &freq_distance, uint32_t &respond_speed)
{
    processIncoming();

    sendFrameHead();
    const uint8_t cmd[] = {
        0x0E, 0x00, 0x71, 0x00,
        0x05, 0x00, 0x0A, 0x00,
        0x06, 0x00, 0x02, 0x00,
        0x0C, 0x00, 0x0B, 0x00};
    _serial.write(cmd, sizeof(cmd));
    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (readAckFrame(ack, sizeof(ack), actualLen, 0x71, 1000) &&
        actualLen >= 38 && ack[8] == 0x00 && ack[9] == 0x00) {
        farthest_distance = parseLEUint32(&ack[10]);
        nearest_distance = parseLEUint32(&ack[14]);
        delay_time = parseLEUint32(&ack[18]);
        freq_status = parseLEUint32(&ack[22]);
        freq_distance = parseLEUint32(&ack[26]);
        respond_speed = parseLEUint32(&ack[30]);
        return true;
    }
    return false;
}

bool LD2410S::readFirmwareVersion(uint16_t &major, uint16_t &minor, uint16_t &patch)
{
    processIncoming();

    sendFrameHead();
    const uint8_t cmd[] = {0x02, 0x00, 0x00, 0x00};
    _serial.write(cmd, sizeof(cmd));
    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (readAckFrame(ack, sizeof(ack), actualLen, 0x00, 1000) &&
        actualLen >= 24 && ack[8] == 0x00 && ack[9] == 0x00) {
        major = (static_cast<uint16_t>(ack[15]) << 8) | ack[14];
        minor = (static_cast<uint16_t>(ack[17]) << 8) | ack[16];
        patch = (static_cast<uint16_t>(ack[19]) << 8) | ack[18];
        LD2410S_LOG_LINE("Read firmware version Ok");
        LD2410S_LOG("\nmajor = %d, minor = %d, patch = %d", major, minor, patch);
        delay(50);
        return true;
    }
    delay(50);
    return false;
}

bool LD2410S::readSerialNumber(char *buffer, size_t len)
{
    if (!buffer || len < 9) {
        return false;
    }

    processIncoming();
    delay(100);

    sendFrameHead();
    const uint8_t cmd[] = {0x02, 0x00, 0x11, 0x00};
    _serial.write(cmd, sizeof(cmd));
    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (readAckFrame(ack, sizeof(ack), actualLen, 0x11, 1000) &&
        actualLen >= 24 && ack[8] == 0x00 && ack[9] == 0x00) {
        for (uint8_t i = 0; i < 8; i++) {
            buffer[i] = static_cast<char>(ack[12 + i]);
        }
        buffer[8] = '\0';
        delay(50);
        return true;
    }
    delay(50);
    return false;
}

bool LD2410S::writeDistanceConfig(uint32_t farthest_distance_param, uint32_t nearest_distance_param)
{
    processIncoming();

    uint8_t farthest_distance[6] = {0x05, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint8_t nearest_distance[6] = {0x0A, 0x00, 0x00, 0x00, 0x00, 0x00};

    farthest_distance[2] = farthest_distance_param & 0xFF;
    farthest_distance[3] = (farthest_distance_param >> 8) & 0xFF;
    farthest_distance[4] = (farthest_distance_param >> 16) & 0xFF;
    farthest_distance[5] = (farthest_distance_param >> 24) & 0xFF;

    nearest_distance[2] = nearest_distance_param & 0xFF;
    nearest_distance[3] = (nearest_distance_param >> 8) & 0xFF;
    nearest_distance[4] = (nearest_distance_param >> 16) & 0xFF;
    nearest_distance[5] = (nearest_distance_param >> 24) & 0xFF;

    sendFrameHead();
    const uint8_t cmd[] = {0x0E, 0x00, 0x70, 0x00};
    _serial.write(cmd, sizeof(cmd));
    _serial.write(farthest_distance, sizeof(farthest_distance));
    _serial.write(nearest_distance, sizeof(nearest_distance));
    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    return readAckFrame(ack, sizeof(ack), actualLen, 0x70, 1000) &&
           actualLen >= 14 && ack[8] == 0x00 && ack[9] == 0x00;
}

bool LD2410S::writeSensitivityConfig(uint32_t trigger_threshold, uint32_t hold_threshold)
{
    uint32_t trigger_arr[16];
    uint32_t hold_arr[16];
    for (int i = 0; i < 16; ++i) {
        trigger_arr[i] = trigger_threshold;
        hold_arr[i] = hold_threshold;
    }
    return writeSensitivityConfig(trigger_arr, hold_arr);
}

bool LD2410S::writeSensitivityConfig(const uint32_t trigger_thresholds[16], const uint32_t hold_thresholds[16])
{
    processIncoming();

    // Write Trigger Thresholds (Command: 0x0072)
    sendFrameHead();
    const uint8_t trigger_cmd[] = {0x62, 0x00, 0x72, 0x00}; // 2 + 16*6 = 98 bytes (0x62)
    _serial.write(trigger_cmd, sizeof(trigger_cmd));

    for (uint32_t i = 0; i < 16; i++) {
        uint32_t thresh = trigger_thresholds[i];
        uint8_t gate_param[6] = {
            static_cast<uint8_t>(i & 0xFF),
            static_cast<uint8_t>((i >> 8) & 0xFF),
            static_cast<uint8_t>(thresh & 0xFF),
            static_cast<uint8_t>((thresh >> 8) & 0xFF),
            static_cast<uint8_t>((thresh >> 16) & 0xFF),
            static_cast<uint8_t>((thresh >> 24) & 0xFF)
        };
        _serial.write(gate_param, sizeof(gate_param));
    }

    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (!(readAckFrame(ack, sizeof(ack), actualLen, 0x72, 1000) &&
          actualLen >= 14 && ack[8] == 0x00 && ack[9] == 0x00)) {
        return false;
    }

    processIncoming();

    // Write Hold Thresholds (Command: 0x0076)
    sendFrameHead();
    const uint8_t hold_cmd[] = {0x62, 0x00, 0x76, 0x00};
    _serial.write(hold_cmd, sizeof(hold_cmd));

    for (uint32_t i = 0; i < 16; i++) {
        uint32_t thresh = hold_thresholds[i];
        uint8_t gate_param[6] = {
            static_cast<uint8_t>(i & 0xFF),
            static_cast<uint8_t>((i >> 8) & 0xFF),
            static_cast<uint8_t>(thresh & 0xFF),
            static_cast<uint8_t>((thresh >> 8) & 0xFF),
            static_cast<uint8_t>((thresh >> 16) & 0xFF),
            static_cast<uint8_t>((thresh >> 24) & 0xFF)
        };
        _serial.write(gate_param, sizeof(gate_param));
    }

    sendFrameEnd();
    _serial.flush();

    return readAckFrame(ack, sizeof(ack), actualLen, 0x76, 1000) &&
           actualLen >= 14 && ack[8] == 0x00 && ack[9] == 0x00;
}

bool LD2410S::runAutoCalibration(uint16_t duration_s, uint16_t trigger_factor, uint16_t retention_factor)
{
    resetAutoCalProgress();
    processIncoming();

    // Command 0x0009 (Automatically update threshold):
    // len=0x0008 (8 bytes): cmd(0x0009) + trigger_factor(2B) + retention_factor(2B) + scan_time_s(2B)
    sendFrameHead();
    uint8_t cmd[] = {0x08, 0x00, 0x09, 0x00,
                     static_cast<uint8_t>(trigger_factor & 0xFF),
                     static_cast<uint8_t>((trigger_factor >> 8) & 0xFF),
                     static_cast<uint8_t>(retention_factor & 0xFF),
                     static_cast<uint8_t>((retention_factor >> 8) & 0xFF),
                     static_cast<uint8_t>(duration_s & 0xFF),
                     static_cast<uint8_t>((duration_s >> 8) & 0xFF)};
    _serial.write(cmd, sizeof(cmd));
    sendFrameEnd();
    _serial.flush();

    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    return readAckFrame(ack, sizeof(ack), actualLen, 0x09, 1000) &&
           actualLen >= 14 && ack[8] == 0x00 && ack[9] == 0x00;
}

bool LD2410S::readTriggerThresholds(uint32_t trigger_thresholds[16])
{
    processIncoming();

    // Command 0x0073 (Read trigger thresholds for gates 0..15):
    // len=0x0022 (34 bytes): cmd(0x0073) + 16 * 2-byte gate indices (0x0000..0x000F)
    sendFrameHead();
    const uint8_t cmd[] = {
        0x22, 0x00, 0x73, 0x00,
        0x00, 0x00, 0x01, 0x00, 0x02, 0x00, 0x03, 0x00,
        0x04, 0x00, 0x05, 0x00, 0x06, 0x00, 0x07, 0x00,
        0x08, 0x00, 0x09, 0x00, 0x0A, 0x00, 0x0B, 0x00,
        0x0C, 0x00, 0x0D, 0x00, 0x0E, 0x00, 0x0F, 0x00};
    _serial.write(cmd, sizeof(cmd));
    sendFrameEnd();
    _serial.flush();

    // ACK: FD FC FB FA | 44 00 | 73 01 | 00 00 | 16 * 4-byte LE values | 04 03 02 01 (78 bytes)
    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (readAckFrame(ack, sizeof(ack), actualLen, 0x73, 1500) &&
        actualLen >= 78 && ack[8] == 0x00 && ack[9] == 0x00) {
        for (int i = 0; i < 16; i++) {
            trigger_thresholds[i] = parseLEUint32(&ack[10 + i * 4]);
        }
        return true;
    }
    return false;
}

bool LD2410S::readHoldThresholds(uint32_t hold_thresholds[16])
{
    processIncoming();

    // Command 0x0077 (Read hold thresholds for gates 0..15):
    // len=0x0022 (34 bytes): cmd(0x0077) + 16 * 2-byte gate indices (0x0000..0x000F)
    sendFrameHead();
    const uint8_t cmd[] = {
        0x22, 0x00, 0x77, 0x00,
        0x00, 0x00, 0x01, 0x00, 0x02, 0x00, 0x03, 0x00,
        0x04, 0x00, 0x05, 0x00, 0x06, 0x00, 0x07, 0x00,
        0x08, 0x00, 0x09, 0x00, 0x0A, 0x00, 0x0B, 0x00,
        0x0C, 0x00, 0x0D, 0x00, 0x0E, 0x00, 0x0F, 0x00};
    _serial.write(cmd, sizeof(cmd));
    sendFrameEnd();
    _serial.flush();

    // ACK: FD FC FB FA | 44 00 | 77 01 | 00 00 | 16 * 4-byte LE values | 04 03 02 01 (78 bytes)
    uint8_t ack[RX_BUFFER_SIZE];
    size_t actualLen = 0;
    if (readAckFrame(ack, sizeof(ack), actualLen, 0x77, 1500) &&
        actualLen >= 78 && ack[8] == 0x00 && ack[9] == 0x00) {
        for (int i = 0; i < 16; i++) {
            hold_thresholds[i] = parseLEUint32(&ack[10 + i * 4]);
        }
        return true;
    }
    return false;
}
