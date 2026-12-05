#include "as5311.h"

#if AS5311_HAS_PIO
#include <hardware/pio.h>
#include <hardware/clocks.h>
#endif

#if AS5311_HAS_PIO
namespace {

constexpr uint8_t PIO_PROGRAM_LOOP_TARGET = 3;
constexpr uint8_t PIO_PROGRAM_JUMP_INDEX = 6;
constexpr uint8_t PIO_PROGRAM_LENGTH = 8;
constexpr uint8_t PIO_DELAY_CYCLES = 15;
constexpr uint32_t FRAME_TIMEOUT_US = 1000;

uint16_t sideSet(uint instruction, uint side, uint delay = 0) {
    return static_cast<uint16_t>(
        instruction | pio_encode_sideset(1, side) | pio_encode_delay(delay));
}

const uint16_t pioProgramInstructions[PIO_PROGRAM_LENGTH] = {
    sideSet(pio_encode_pull(false, true), 1, PIO_DELAY_CYCLES),
    sideSet(pio_encode_set(pio_pins, 0), 1, PIO_DELAY_CYCLES),
    sideSet(pio_encode_set(pio_x, AS5311::FRAME_BITS), 1),
    sideSet(pio_encode_nop(), 0, PIO_DELAY_CYCLES),
    sideSet(pio_encode_nop(), 1, PIO_DELAY_CYCLES),
    sideSet(pio_encode_in(pio_pins, 1), 1, PIO_DELAY_CYCLES),
    sideSet(pio_encode_jmp_x_dec(0), 1),
    sideSet(pio_encode_set(pio_pins, 1), 1, PIO_DELAY_CYCLES),
};

pio_program_t getPioProgram() {
    pio_program_t program = {};
    program.instructions = pioProgramInstructions;
    program.length = PIO_PROGRAM_LENGTH;
    program.origin = -1;
    return program;
}

PIO pioInstance(int8_t index) {
    return index == 0 ? pio0 : pio1;
}

}  // namespace
#endif

AS5311::AS5311(uint8_t chipSelectPin, uint8_t clockPin, uint8_t dataPin,
               AS5311Transport transport)
    : _chipSelectPin(chipSelectPin),
      _clockPin(clockPin),
      _dataPin(dataPin),
      _requestedTransport(transport),
      _activeTransport(AS5311Transport::BitBang),
      _begun(false),
#if AS5311_HAS_PIO
      _pioIndex(-1),
      _stateMachine(-1),
      _programOffset(-1),
      _pioResourcesClaimed(false),
#endif
      _hasPositionSample(false),
      _lastRawPosition(0),
      _unwrappedRawPosition(0),
      _positionOffsetMm(0.0),
      _lastReportedPositionMm(0.0),
      _lastSampleMicros(0),
      _velocityMillimetersPerSecond(0.0) {}

AS5311::~AS5311() {
#if AS5311_HAS_PIO
    releasePioResources();
#endif
}

bool AS5311::begin() {
    if (_begun) {
        return _requestedTransport == _activeTransport;
    }

    if (_requestedTransport == AS5311Transport::Pio) {
#if AS5311_HAS_PIO
        if (beginPio()) {
            _activeTransport = AS5311Transport::Pio;
            _begun = true;
            return true;
        }
#endif
        _activeTransport = AS5311Transport::BitBang;
        _begun = beginBitBang();
        return false;
    }

    _activeTransport = AS5311Transport::BitBang;
    _begun = beginBitBang();
    return _begun;
}

bool AS5311::isReady() const {
    return _begun;
}

AS5311Transport AS5311::activeTransport() const {
    return _activeTransport;
}

bool AS5311::beginBitBang() {
    if (_chipSelectPin == _clockPin || _chipSelectPin == _dataPin ||
        _clockPin == _dataPin) {
        return false;
    }

    pinMode(_chipSelectPin, OUTPUT);
    pinMode(_clockPin, OUTPUT);
    pinMode(_dataPin, INPUT);
    digitalWrite(_chipSelectPin, HIGH);
    digitalWrite(_clockPin, HIGH);
    return true;
}

#if AS5311_HAS_PIO
bool AS5311::beginPio() {
    if (_chipSelectPin == _clockPin || _chipSelectPin == _dataPin ||
        _clockPin == _dataPin || _chipSelectPin >= 30 || _clockPin >= 30 ||
        _dataPin >= 30) {
        return false;
    }

    PIO pio;
    unsigned int stateMachine;
    unsigned int programOffset;
    pio_program_t program = getPioProgram();
    if (!pio_claim_free_sm_and_add_program(
            &program, &pio, &stateMachine, &programOffset)) {
        return false;
    }

    _pioIndex = pio == pio0 ? 0 : 1;
    _stateMachine = static_cast<int8_t>(stateMachine);
    _programOffset = static_cast<int8_t>(programOffset);
    _pioResourcesClaimed = true;

    pio->instr_mem[programOffset + PIO_PROGRAM_JUMP_INDEX] =
        sideSet(pio_encode_jmp_x_dec(programOffset + PIO_PROGRAM_LOOP_TARGET), 1);

    pio_gpio_init(pio, _chipSelectPin);
    pio_gpio_init(pio, _clockPin);
    pio_gpio_init(pio, _dataPin);

    pio_sm_config config = pio_get_default_sm_config();
    sm_config_set_wrap(&config, programOffset, programOffset + PIO_PROGRAM_LENGTH - 1);
    sm_config_set_clkdiv(
        &config, static_cast<float>(clock_get_hz(clk_sys)) / 16000000.0f);
    sm_config_set_set_pins(&config, _chipSelectPin, 1);
    sm_config_set_sideset(&config, 1, false, false);
    sm_config_set_sideset_pins(&config, _clockPin);
    sm_config_set_in_pins(&config, _dataPin);
    sm_config_set_in_shift(&config, false, true, FRAME_BITS);

    if (pio_sm_init(pio, stateMachine, programOffset, &config) != PICO_OK ||
        pio_sm_set_consecutive_pindirs(pio, stateMachine, _chipSelectPin, 1, true) != PICO_OK ||
        pio_sm_set_consecutive_pindirs(pio, stateMachine, _clockPin, 1, true) != PICO_OK ||
        pio_sm_set_consecutive_pindirs(pio, stateMachine, _dataPin, 1, false) != PICO_OK) {
        releasePioResources();
        return false;
    }

    const uint32_t outputMask = (1UL << _chipSelectPin) | (1UL << _clockPin);
    pio_sm_set_pins_with_mask(pio, stateMachine, outputMask, outputMask);
    pio_sm_clear_fifos(pio, stateMachine);
    pio_sm_set_enabled(pio, stateMachine, true);
    return true;
}

void AS5311::releasePioResources() {
    if (!_pioResourcesClaimed) {
        return;
    }

    PIO pio = pioInstance(_pioIndex);
    pio_sm_set_enabled(pio, _stateMachine, false);
    pio_sm_clear_fifos(pio, _stateMachine);

    pio_program_t program = getPioProgram();
    pio_remove_program_and_unclaim_sm(
        &program, pio, _stateMachine, _programOffset);
    _pioResourcesClaimed = false;
    _pioIndex = -1;
    _stateMachine = -1;
    _programOffset = -1;
    _begun = false;
}

void AS5311::restartPioStateMachine() {
    PIO pio = pioInstance(_pioIndex);
    pio_sm_set_enabled(pio, _stateMachine, false);
    pio_sm_clear_fifos(pio, _stateMachine);
    pio_sm_restart(pio, _stateMachine);

    const uint32_t outputMask = (1UL << _chipSelectPin) | (1UL << _clockPin);
    pio_sm_set_pins_with_mask(pio, _stateMachine, outputMask, outputMask);
    pio_sm_exec_wait_blocking(
        pio, _stateMachine, pio_encode_jmp(_programOffset));
    pio_sm_set_enabled(pio, _stateMachine, true);
}

#endif

#if AS5311_HAS_PIO
bool AS5311::readPioFrame(uint32_t &frame) {
    PIO pio = pioInstance(_pioIndex);
    pio_sm_put_blocking(pio, _stateMachine, 0);
    const uint32_t start = micros();
    while (pio_sm_is_rx_fifo_empty(pio, _stateMachine)) {
        if (static_cast<uint32_t>(micros() - start) >= FRAME_TIMEOUT_US) {
            restartPioStateMachine();
            return false;
        }
        tight_loop_contents();
    }

    frame = pio_sm_get(pio, _stateMachine);
    return true;
}
#endif

bool AS5311::readBitBangFrame(uint32_t &frame) {
    frame = 0;
    digitalWrite(_clockPin, HIGH);
    delayMicroseconds(SSI_HALF_PERIOD_US);
    digitalWrite(_chipSelectPin, LOW);
    delayMicroseconds(SSI_HALF_PERIOD_US);
    digitalWrite(_clockPin, LOW);

    for (uint8_t bit = 0; bit < FRAME_BITS; ++bit) {
        delayMicroseconds(SSI_HALF_PERIOD_US);
        digitalWrite(_clockPin, HIGH);
        delayMicroseconds(SSI_HALF_PERIOD_US);

        if (digitalRead(_dataPin) == HIGH) {
            frame |= (1UL << (FRAME_BITS - 1 - bit));
        }

        if (bit < FRAME_BITS - 1) {
            digitalWrite(_clockPin, LOW);
        }
    }

    digitalWrite(_chipSelectPin, HIGH);
    digitalWrite(_clockPin, HIGH);
    return true;
}

bool AS5311::readRawFrame(uint32_t &frame) {
    if (!_begun) {
        return false;
    }

    if (_activeTransport == AS5311Transport::Pio) {
#if AS5311_HAS_PIO
        return readPioFrame(frame);
#else
        return false;
#endif
    }

    return readBitBangFrame(frame);
}

bool AS5311::isFrameValid(uint32_t frame) {
    const uint32_t ocfMask = 1UL << OCF_BIT;
    const uint32_t cofMask = 1UL << COF_BIT;
    if ((frame & ocfMask) == 0 || (frame & cofMask) != 0) {
        return false;
    }

    uint8_t parity = 0;
    for (uint8_t bit = 0; bit < FRAME_BITS; ++bit) {
        parity ^= static_cast<uint8_t>((frame >> bit) & 1UL);
    }

    return (parity & 1U) == 0;
}

bool AS5311::samplePosition() {
    uint32_t frame;
    if (!readRawFrame(frame) || !isFrameValid(frame)) {
        return false;
    }

    const uint16_t rawPosition = static_cast<uint16_t>(
        (frame >> POSITION_SHIFT) & (POSITION_COUNTS_PER_PERIOD - 1));
    const uint32_t now = micros();
    const double millimetersPerCount = 2.0 / POSITION_COUNTS_PER_PERIOD;

    if (!_hasPositionSample) {
        _lastRawPosition = rawPosition;
        _unwrappedRawPosition = rawPosition;
        _lastReportedPositionMm =
            _unwrappedRawPosition * millimetersPerCount + _positionOffsetMm;
        _lastSampleMicros = now;
        _hasPositionSample = true;
        _velocityMillimetersPerSecond = 0.0;
        return true;
    }

    int32_t delta = static_cast<int32_t>(rawPosition) -
                    static_cast<int32_t>(_lastRawPosition);
    if (delta > WRAP_THRESHOLD) {
        delta -= POSITION_COUNTS_PER_PERIOD;
    } else if (delta < -WRAP_THRESHOLD) {
        delta += POSITION_COUNTS_PER_PERIOD;
    }

    _unwrappedRawPosition += delta;
    _lastRawPosition = rawPosition;

    const double reportedPositionMm =
        _unwrappedRawPosition * millimetersPerCount + _positionOffsetMm;
    const uint32_t elapsedMicros = now - _lastSampleMicros;
    if (elapsedMicros > 0) {
        _velocityMillimetersPerSecond =
            (reportedPositionMm - _lastReportedPositionMm) * 1000000.0 /
            elapsedMicros;
    }

    _lastReportedPositionMm = reportedPositionMm;
    _lastSampleMicros = now;
    return true;
}

bool AS5311::readPosition(double &positionMm) {
    if (!samplePosition()) {
        return false;
    }

    positionMm = _unwrappedRawPosition * (2.0 / POSITION_COUNTS_PER_PERIOD) +
                 _positionOffsetMm;
    return true;
}

bool AS5311::setCurrentPosition(double customPositionMm) {
    if (!samplePosition()) {
        return false;
    }

    _positionOffsetMm =
        customPositionMm -
        _unwrappedRawPosition * (2.0 / POSITION_COUNTS_PER_PERIOD);
    _lastReportedPositionMm = customPositionMm;
    _lastSampleMicros = micros();
    _velocityMillimetersPerSecond = 0.0;
    return true;
}

bool AS5311::readVelocity(double &millimetersPerSecond) {
    if (!samplePosition()) {
        return false;
    }

    millimetersPerSecond = _velocityMillimetersPerSecond;
    return true;
}