#ifndef AS5311_H
#define AS5311_H

#include <Arduino.h>
#include <stdint.h>

#ifndef AS5311_HAS_PIO
#if defined(ARDUINO_ARCH_RP2040) && defined(__has_include)
#if __has_include(<hardware/pio.h>)
#define AS5311_HAS_PIO 1
#else
#define AS5311_HAS_PIO 0
#endif
#else
#define AS5311_HAS_PIO 0
#endif
#endif

enum class AS5311Transport : uint8_t {
    BitBang,
    Pio
};

class AS5311 {
public:
    static constexpr uint16_t POSITION_COUNTS_PER_PERIOD = 4096;
    static constexpr uint8_t FRAME_BITS = 18;

    AS5311(uint8_t chipSelectPin, uint8_t clockPin, uint8_t dataPin,
           AS5311Transport transport = AS5311Transport::BitBang);
    ~AS5311();
    AS5311(const AS5311 &) = delete;
    AS5311 &operator=(const AS5311 &) = delete;

    // Returns false if PIO was requested but unavailable; bit-banged SSI is
    // still initialized as a fallback in that case.
    bool begin();
    bool isReady() const;
    AS5311Transport activeTransport() const;

    // Reads all 18 SSI bits, including status and parity bits.
    bool readRawFrame(uint32_t &frame);

    // Position is in mm (4096 counts per 2 mm period). Sample often enough to
    // stay below half a period between reads.
    bool readPosition(double &positionMm);

    // Sets the software-reported position to customPositionMm at the current sensor position.
    bool setCurrentPosition(double customPositionMm);

    // Samples the sensor and returns velocity in mm per second.
    bool readVelocity(double &millimetersPerSecond);

private:
    static constexpr uint8_t POSITION_SHIFT = 6;
    static constexpr uint8_t COF_BIT = 4;
    static constexpr uint8_t OCF_BIT = 5;
    static constexpr uint8_t SSI_HALF_PERIOD_US = 1;
    static constexpr uint16_t WRAP_THRESHOLD = POSITION_COUNTS_PER_PERIOD / 2;

    uint8_t _chipSelectPin;
    uint8_t _clockPin;
    uint8_t _dataPin;
    AS5311Transport _requestedTransport;
    AS5311Transport _activeTransport;
    bool _begun;
#if AS5311_HAS_PIO
    int8_t _pioIndex;
    int8_t _stateMachine;
    int8_t _programOffset;
    bool _pioResourcesClaimed;
#endif
    bool _hasPositionSample;
    uint16_t _lastRawPosition;
    int64_t _unwrappedRawPosition;
    double _positionOffsetMm;
    double _lastReportedPositionMm;
    uint32_t _lastSampleMicros;
    double _velocityMillimetersPerSecond;

    bool samplePosition();
    static bool isFrameValid(uint32_t frame);
#if AS5311_HAS_PIO
    bool beginPio();
    bool readPioFrame(uint32_t &frame);
    void releasePioResources();
    void restartPioStateMachine();
#endif
    bool beginBitBang();
    bool readBitBangFrame(uint32_t &frame);
};

#endif