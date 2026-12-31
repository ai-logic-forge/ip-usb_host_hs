// What a device does: standard requests, a disk (bulk-only transport) and a mouse, all high speed
#pragma once
#include "usb_device.h"

struct UsbFunction
{
    UsbDevice *dev = nullptr;
    Bytes    device_desc, config_desc;
    std::vector<const char *> strings;      // From 1
    int      new_address = -1, configuration = 0;
    unsigned requests = 0;

    virtual ~UsbFunction() {}
    virtual void setup_endpoints() = 0;
    virtual void configured() {}
    virtual bool class_in(const Bytes &, Bytes &) {return false;}
    virtual bool class_out(const Bytes &) {return false;}
    virtual void halt_cleared(int) {}

    void plug(UsbDevice &d)
    {
        dev = &d;
        d.ep.clear();
        Endpoint &out = d.ep[0], &in = d.ep[16];
        (void)out;
        in.empty_in = true;
        in.on_acked = [this]() {if (new_address >= 0) {dev->address = new_address; new_address = -1;}};
        d.on_setup = [this](const Bytes &s) {return request(s);};
        d.on_reset = [this]() {new_address = -1; configuration = 0;};
        setup_endpoints();
        d.attach();
    }

    static Bytes ep_desc(int address, int type, int mps, int interval)
    {
        return {7, 5, uint8_t(address), uint8_t(type), uint8_t(mps), uint8_t(mps >> 8), uint8_t(interval)};
    }
    void describe(int vendor, int product, const Bytes &interface, const std::vector<Bytes> &rest)
    {
        device_desc = {18, 1, 0, 2, 0, 0, 0, 64, uint8_t(vendor), uint8_t(vendor >> 8), uint8_t(product), uint8_t(product >> 8),
                       0, 1, 1, 2, 3, 1};
        config_desc = {9, 2, 0, 0, 1, 1, 0, 0x80, 50};
        config_desc.insert(config_desc.end(), interface.begin(), interface.end());
        for (auto &r : rest)
            config_desc.insert(config_desc.end(), r.begin(), r.end());
        config_desc[2] = config_desc.size();
        config_desc[3] = config_desc.size() >> 8;
    }

    bool request(const Bytes &s)
    {
        requests++;
        const unsigned value = s[2] | s[3] << 8, index = s[4] | s[5] << 8, length = s[6] | s[7] << 8;
        if (!(s[0] & 0x80))
        {
            if (s[0] & 0x60)
                return class_out(s);
            switch (s[1])
            {
            case 1:                     // CLEAR_FEATURE
                if (s[0] == 2 && value == 0)
                {
                    const int i = (index & 15) + (index & 0x80 ? 16 : 0);
                    if (!dev->ep.count(i))
                        return false;
                    dev->ep[i].stall = dev->ep[i].toggle = false;
                    halt_cleared(i);
                }
                return true;
            case 3:  return true;       // SET_FEATURE
            case 5:  new_address = value; return true;
            case 9:
                if (value > 1)
                    return false;
                configuration = value;
                for (auto &e : dev->ep)
                    if (e.first & 15)
                        e.second.toggle = e.second.stall = e.second.pinged = e.second.has_pending = false;
                configured();
                return true;
            case 11: return true;       // SET_INTERFACE
            default: return false;
            }
        }
        Bytes r;
        if (s[0] & 0x60)
        {
            if (!class_in(s, r))
                return false;
        }
        else if (s[1] == 0)
            r = {0, 0};
        else if (s[1] == 8)
            r = {uint8_t(configuration)};
        else if (s[1] == 6 && (value >> 8) == 1)
            r = device_desc;
        else if (s[1] == 6 && (value >> 8) == 2)
            r = config_desc;
        else if (s[1] == 6 && (value >> 8) == 6)
            r = {10, 6, 0, 2, 0, 0, 0, 64, 1, 0};
        else if (s[1] == 6 && (value >> 8) == 3 && (value & 255) <= strings.size())
        {
            r = {4, 3, 9, 4};
            if (value & 255)
            {
                r.resize(2);
                for (const char *c = strings[(value & 255) - 1]; *c; c++)
                {
                    r.push_back(*c);
                    r.push_back(0);
                }
                r[0] = r.size();
            }
        }
        else if (!class_in(s, r))
            return false;
        if (r.size() > length)
            r.resize(length);
        for (size_t i = 0; i < r.size(); i += 64)
            dev->ep[16].in.push_back(Bytes(r.begin() + i, r.begin() + std::min(i + 64, r.size())));
        return true;
    }
};

struct Disk : UsbFunction
{
    Bytes    image;
    uint64_t blocks_read = 0, blocks_written = 0;
    unsigned commands = 0, senses = 0;

    explicit Disk(size_t blocks) : image(blocks * 512)
    {
        describe(0x1209, 0x0001, {9, 4, 0, 0, 2, 8, 6, 0x50, 0}, {ep_desc(0x81, 2, 512, 0), ep_desc(2, 2, 512, 0)});
        strings = {"Model", "Disk", "000000000001"};
    }
    void setup_endpoints() override
    {
        dev->ep[17].source = [this](Bytes &b) {return next(b);};
        dev->ep[2].sink = [this](const Bytes &b) {return take(b);};
        configured();
    }
    void faults(int percent)
    {
        for (int i : {0, 16, 17, 2})
        {
            Endpoint &e = dev->ep[i];
            e.nak = e.nyet = e.lose_token = e.lose_answer = e.bad_crc = e.bad_pid = e.phy_error = percent;
        }
        // A lost ACK of the last data packet and then of the status would go unnoticed on control
        dev->ep[16].lose_answer = 0;
    }
private:
    enum {COMMAND, DATA_IN, DATA_OUT, STATUS} state = COMMAND;
    Bytes    data, tag;
    size_t   at = 0;
    uint32_t wanted = 0;
    uint64_t write_at = 0;
    uint8_t  status = 0, sense = 6, asc = 0x29;

    void configured() override {state = COMMAND; sense = 6; asc = 0x29;}
    bool class_in(const Bytes &s, Bytes &r) override
    {
        if (s[0] != 0xa1 || s[1] != 0xfe)
            return false;
        r = {0};
        return true;
    }
    bool class_out(const Bytes &s) override
    {
        if (s[0] != 0x21 || s[1] != 0xff)
            return false;
        state = COMMAND;
        return true;
    }

    bool next(Bytes &b)
    {
        if (state == DATA_IN)
        {
            const size_t n = std::min<size_t>(512, data.size() - at);
            b.assign(data.begin() + at, data.begin() + at + n);
            at += n;
            if (at == data.size())
                state = STATUS;
            return true;
        }
        if (state != STATUS)
            return false;
        const uint32_t residue = wanted - at;
        b = {'U', 'S', 'B', 'S', tag[0], tag[1], tag[2], tag[3], uint8_t(residue), uint8_t(residue >> 8), uint8_t(residue >> 16),
             uint8_t(residue >> 24), status};
        state = COMMAND;
        return true;
    }

    bool take(const Bytes &b)
    {
        if (state == DATA_OUT)
        {
            if (at + b.size() > data.size())
                fail("disk: too much data");
            std::copy(b.begin(), b.end(), data.begin() + at);
            at += b.size();
            if (at == data.size())
            {
                std::copy(data.begin(), data.end(), image.begin() + write_at);
                blocks_written += data.size() / 512;
                state = STATUS;
            }
            return true;
        }
        if (state != COMMAND || b.size() != 31 || memcmp(b.data(), "USBC", 4))
            fail("disk: %zu bytes in place of a command, state %d", b.size(), state);
        commands++;
        tag.assign(b.begin() + 4, b.begin() + 8);
        wanted = b[8] | b[9] << 8 | b[10] << 16 | uint32_t(b[11]) << 24;
        at = 0;
        data.clear();
        status = 0;
        run(&b[15], b[12] & 0x80);
        return true;
    }

    void bad(uint8_t key, uint8_t code) {status = 1; sense = key; asc = code; data.clear();}

    void run(const uint8_t *c, bool in)
    {
        const uint64_t lba = uint64_t(uint32_t(c[2]) << 24 | c[3] << 16 | c[4] << 8 | c[5]) * 512;
        const uint64_t count = uint64_t(c[7] << 8 | c[8]) * 512;
        const uint32_t last = image.size() / 512 - 1;
        const bool attention = sense == 6;
        if (attention && c[0] != 0x12 && c[0] != 0x03)
            bad(6, 0x29);
        else
            switch (c[0])
            {
            case 0x00: break;
            case 0x03:
                senses++;
                data = {0x70, 0, sense, 0, 0, 0, 0, 10, 0, 0, 0, 0, asc, 0, 0, 0, 0, 0};
                sense = asc = 0;
                break;
            case 0x12:
                data = {0, 0, 4, 2, 31, 0, 0, 0};
                if (c[1])
                    bad(5, 0x24);
                else
                    for (char ch : std::string("Model   HighSpeed Disk  1.00"))
                        data.push_back(ch);
                break;
            case 0x1a: data = {3, 0, 0, 0}; break;
            case 0x1b: case 0x1e: case 0x35: break;
            case 0x25:
                data = {uint8_t(last >> 24), uint8_t(last >> 16), uint8_t(last >> 8), uint8_t(last), 0, 0, 2, 0};
                break;
            case 0x28:
                if (lba + count > image.size())
                    bad(5, 0x21);
                else
                    data.assign(image.begin() + lba, image.begin() + lba + count);
                blocks_read += data.size() / 512;
                break;
            case 0x2a:
                if (lba + count > image.size() || count != wanted)
                    fail("disk: bad write");
                data.resize(count);
                write_at = lba;
                state = DATA_OUT;
                return;
            default:
                bad(5, 0x20);
            }
        if (data.size() > wanted)
            data.resize(wanted);
        state = data.empty() ? STATUS : DATA_IN;
        if (data.empty() && wanted)
            dev->ep[in ? 17 : 2].stall = true;
    }
};

// Boot mouse
struct Mouse : UsbFunction
{
    std::deque<Bytes> reports;
    Mouse()
    {
        static const Bytes report = {5, 1, 9, 2, 0xa1, 1, 9, 1, 0xa1, 0, 5, 9, 0x19, 1, 0x29, 3, 0x15, 0, 0x25, 1, 0x95, 3, 0x75, 1,
            0x81, 2, 0x95, 1, 0x75, 5, 0x81, 3, 5, 1, 9, 0x30, 9, 0x31, 0x15, 0x81, 0x25, 0x7f, 0x75, 8, 0x95, 2, 0x81, 6, 0xc0, 0xc0};
        report_desc = report;
        describe(0x1209, 0x0002, {9, 4, 0, 0, 1, 3, 1, 2, 0},
                 {{9, 0x21, 0x11, 1, 0, 1, 0x22, uint8_t(report.size()), 0}, ep_desc(0x83, 3, 8, 4)});
        config_desc[7] |= 0x20;         // Wakes the host
        strings = {"Model", "Mouse", "000000000002"};
    }
    void setup_endpoints() override
    {
        dev->ep[19].ping_rules = false;
        dev->ep[19].source = [this](Bytes &b)
        {
            if (reports.empty())
                return false;
            b = reports.front();
            reports.pop_front();
            return true;
        };
    }
private:
    Bytes report_desc;
    bool class_in(const Bytes &s, Bytes &r) override
    {
        if (s[0] != 0x81 || s[1] != 6 || s[3] != 0x22)
            return false;
        r = report_desc;
        return true;
    }
    bool class_out(const Bytes &s) override {return s[0] == 0x21;}
};
