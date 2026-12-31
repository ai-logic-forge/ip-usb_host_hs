// USB packets, by the bit-serial definitions of chapter 8: independent of the RTL
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <random>
#include <vector>

typedef std::vector<uint8_t> Bytes;
[[noreturn]] void fail(const char *format, ...) __attribute__((format(printf, 1, 2)));

enum Pid {OUT = 1, IN = 9, SOF = 5, SETUP = 13, PING = 4, DATA0 = 3, DATA1 = 11, ACK = 2, NAK = 10, STALL = 14, NYET = 6};

inline uint8_t pid_byte(int pid) {return pid | ((~pid & 15) << 4);}

// Shift register of the specification: the new bit goes against the top bit
inline unsigned crc_bits(const uint8_t *data, int bits, int width, unsigned poly)
{
    const unsigned top = 1u << (width - 1), mask = (top << 1) - 1;
    unsigned crc = mask;
    for (int i = 0; i < bits; i++)
    {
        const bool bit = (data[i / 8] >> (i % 8)) & 1, out = crc & top;
        crc = (crc << 1) & mask;
        if (bit != out)
            crc ^= poly;
    }
    unsigned r = 0;                 // Inverted, top bit first on the bus
    for (int i = 0; i < width; i++)
        if (!(crc & (1u << (width - 1 - i))))
            r |= 1u << i;
    return r;
}
inline unsigned crc5(unsigned token) {const uint8_t d[2] = {uint8_t(token), uint8_t(token >> 8)}; return crc_bits(d, 11, 5, 0x05);}
inline unsigned crc16(const uint8_t *d, size_t n) {return crc_bits(d, n * 8, 16, 0x8005);}

inline Bytes data_packet(int pid, const Bytes &payload)
{
    Bytes p(1, pid_byte(pid));
    p.insert(p.end(), payload.begin(), payload.end());
    const unsigned c = crc16(payload.data(), payload.size());
    p.push_back(c);
    p.push_back(c >> 8);
    return p;
}
