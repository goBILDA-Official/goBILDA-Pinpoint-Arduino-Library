// Stand-in for Wire.h with a simulated Pinpoint attached to it. Used only by extras/test.
//
// The simulated Pinpoint stores its registers, adds a CRC on firmware 3 and newer, supports bulk reads,
// and records every read and write. Tests can also make it misbehave (see "Faults" below).
// It models how the library expects the device to behave, so it does not replace testing on hardware.
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <map>
#include <set>
#include <vector>

class TwoWire {
public:
    static constexpr uint8_t ADDRESS        = 0x31;
    static constexpr uint8_t DEVICE_VERSION = 2;
    static constexpr uint8_t BULK_READ      = 18;
    static constexpr uint8_t SET_BULK_READ  = 25;

    // The real AVR Wire library has a 32 byte buffer and silently drops anything past it
#if defined(__AVR__)
    static constexpr size_t BUFFER_SIZE = 32;
#elif defined(ARDUINO_ARCH_NRF52)
    // The real nRF52 Wire library has a 64 byte buffer and writes past the end of it on longer reads
    static constexpr size_t BUFFER_SIZE = 64;
#else
    static constexpr size_t BUFFER_SIZE = 255;
#endif

    struct Read  { uint8_t reg; size_t bytes; };
    struct Write { uint8_t reg; std::vector<uint8_t> data; };

    // ----- Recorded traffic -----
    std::vector<Read> reads;
    std::vector<Write> writes;

    // ----- Faults -----
    bool connected = true;          // false: the device does not respond
    size_t maxReplyBytes = 255;     // Cuts replies short
    std::set<uint8_t> corrupted;    // Replies from these registers have a flipped bit
    std::set<uint8_t> noReply;      // Reads of these registers get no reply

    // ----- Used by tests -----
    void reset(uint32_t firmwareVersion)
    {
        *this = TwoWire();
        setUint(1, 2);  // Device ID
        setUint(DEVICE_VERSION, firmwareVersion);
    }

    void clearTraffic() { reads.clear(); writes.clear(); }

    void setUint(uint8_t reg, uint32_t value)
    {
        registers[reg] = {uint8_t(value), uint8_t(value >> 8), uint8_t(value >> 16), uint8_t(value >> 24)};
    }

    void setFloat(uint8_t reg, float value)
    {
        uint32_t bits;
        std::memcpy(&bits, &value, sizeof(bits));
        setUint(reg, bits);
    }

    uint32_t getUint(uint8_t reg)
    {
        const std::vector<uint8_t> b = readRegister(reg);
        return uint32_t(b[0]) | uint32_t(b[1]) << 8 | uint32_t(b[2]) << 16 | uint32_t(b[3]) << 24;
    }

    float getFloat(uint8_t reg)
    {
        const uint32_t bits = getUint(reg);
        float value;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }

    // ----- Arduino Wire API -----
    void begin() {}

    void beginTransmission(uint8_t address)
    {
        txAddress = address;
        tx.clear();
    }

    size_t write(uint8_t byte)
    {
        if(tx.size() >= BUFFER_SIZE)
            return 0;
        tx.push_back(byte);
        return 1;
    }

    size_t write(const uint8_t *data, size_t count)
    {
        size_t written = 0;
        while(written < count && write(data[written]))
            written++;
        return written;
    }

    uint8_t endTransmission(bool)
    {
        if(!connected || txAddress != ADDRESS)
            return 2;   // Address was not acknowledged
        if(tx.empty())
            return 0;

        selected = tx[0];
        if(tx.size() > 1){
            const std::vector<uint8_t> data(tx.begin() + 1, tx.end());
            writes.push_back({selected, data});
            if(selected == SET_BULK_READ)
                setScope(data);
            else if(data.size() == 4)
                registers[selected] = data;
        }
        return 0;
    }

    uint8_t requestFrom(uint8_t address, uint8_t count, uint8_t)
    {
        rx.clear();
        rxPos = 0;
        if(!connected || address != ADDRESS || noReply.count(selected))
            return 0;
        reads.push_back({selected, count});
#if defined(ARDUINO_ARCH_NRF52)
        if(count > BUFFER_SIZE){
            std::printf("FAILED: read of %d bytes overflows the nRF52 I2C buffer\n", count);
            std::exit(1);
        }
#endif

        std::vector<uint8_t> reply;
        if(selected == BULK_READ){
            for(uint8_t reg : scope){
                const std::vector<uint8_t> value = readRegister(reg);
                reply.insert(reply.end(), value.begin(), value.end());
            }
        }
        else
            reply = readRegister(selected);

        if(getUint(DEVICE_VERSION) >= 3)
            reply.push_back(crc8(reply));
        if(corrupted.count(selected))
            reply[0] ^= 0x01;

        // The controller decides how many bytes to clock in, an idle bus reads as 0xFF
        reply.resize(count, 0xFF);
        reply.resize(std::min({reply.size(), size_t(BUFFER_SIZE), maxReplyBytes}));
        rx = reply;
        return uint8_t(rx.size());
    }

    int available() { return int(rx.size() - rxPos); }
    int read() { return rxPos < rx.size() ? rx[rxPos++] : -1; }

private:
    static std::vector<uint8_t> defaultScope() { return {3, 5, 6, 7, 8, 9, 10, 11, 12, 13}; }

    std::map<uint8_t, std::vector<uint8_t>> registers;
    std::vector<uint8_t> scope = defaultScope();
    std::vector<uint8_t> tx, rx;
    size_t rxPos = 0;
    uint8_t txAddress = 0;
    uint8_t selected = 0;

    std::vector<uint8_t> readRegister(uint8_t reg)
    {
        return registers.count(reg) ? registers[reg] : std::vector<uint8_t>(4, 0);
    }

    void setScope(const std::vector<uint8_t> &data)
    {
        if(getUint(DEVICE_VERSION) < 3)
            return;
        scope = (data.size() == 1 && data[0] == BULK_READ) ? defaultScope() : data;
    }

    // Written separately from the library's CRC8.c so that the two check each other
    static uint8_t crc8(const std::vector<uint8_t> &data)
    {
        uint8_t crc = 0x90;
        for(uint8_t byte : data){
            crc ^= byte;
            for(int bit = 0; bit < 8; bit++)
                crc = (crc & 0x80) ? uint8_t(crc << 1) ^ 0x31 : uint8_t(crc << 1);
        }
        return crc;
    }
};

inline TwoWire Wire;
inline TwoWire Wire1;
