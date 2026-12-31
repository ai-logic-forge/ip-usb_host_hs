// A host's ULPI PHY and the D+/D- pair behind it, at the level of the 60 MHz clock
#pragma once
#include "usb_ref.h"

struct UlpiPhy
{
    enum Pull {NONE, FS_PULLUP, LS_PULLUP, HS_TERM};    // What the device presents
    enum Line {SE0 = 0, J = 1, K = 2};

    // To the link
    bool    dir = true, nxt = false;
    uint8_t data = 0;

    uint8_t func = 0x41, otg = 0x06, iface = 0, scratch = 0;

    // From the device
    Pull pull = NONE;
    bool device_k = false;          // Chirp, or remote wakeup

    std::mt19937 rng{1};
    int      stall_pct = 5;         // Bytes delayed, as for bit stuffing
    uint64_t now = 0;
    std::function<void(const Bytes &, uint64_t start, uint64_t end)> on_packet;

    bool hs() const {return (func & 3) == 0;}
    bool term() const {return func & 4;}
    int  opmode() const {return (func >> 3) & 3;}
    bool vbus() const {return otg & 0x60;}
    bool bus_reset() const {return hs() && !term() && opmode() == 2 && !driving;}   // SE0
    bool high_speed() const {return hs() && !term() && opmode() == 0;}

    // Level that a device sees while there is no packet
    bool weak_line = true;
    int bus() const
    {
        if (driving)
            return drive_value ? J : K;
        if (device_k)
            return K;
        // A pull-up against the termination is 0.1 V: SE0 for some PHYs, J (or K) for others
        if (hs() && !term() && !(weak_line && opmode() == 2))
            return SE0;
        return pull == FS_PULLUP ? J : pull == LS_PULLUP ? K : SE0;
    }

    void send(const Bytes &packet, bool error = false, unsigned delay = 0) {rx.push_back({packet, error, now + delay});}
    void cut() {rx.clear();}        // Device is pulled out
    bool sending() const {return !rx.empty();}
    void host_disconnect() {tell_gone = true;}

    void step(uint8_t link, bool oe, bool stp, bool link_reset = false)
    {
        now++;
        if (link_reset && !stp)
            return;                 // Its first cycle
        if (link_reset && state != ST_RESET)
        {
            // stp takes the PHY out of whatever it was doing
            state = ST_IDLE;
            dir = nxt = nxt_was = driving = false;
            rx.clear();
            told = -1;
            was_reset = true;
            return;
        }
        if (dir && oe)
            fail("link drives the bus with dir high");
        const bool was_dir = dir;
        nxt = false;
        data = 0;
        switch (state)
        {
        case ST_RESET:
            dir = true;
            if (++count == 20)
            {
                dir = false;
                state = ST_IDLE;
            }
            break;
        case ST_IDLE:
            dir = false;
            if (stp && !was_reset)
                fail("stp on an idle bus");
            was_reset = false;
            if (was_dir)
                break;
            if (gap)
                gap--;
            if (link && !receive_due() && !(line() != told && (rng() & 1)))
            {
                command = link;
                wait = rng() % 3;
                start = now;
                state = ST_COMMAND;
                nxt = (wait == 0);
            }
            else if (receive_due() && !gap)
            {
                dir = true;
                pos = 0;
                wait = 0;
                error_told = false;
                state = ST_RECEIVE;
                nxt = rng() & 1;
                need_cmd = !nxt;
            }
            else if (line() != told || tell_gone)
            {
                dir = true;
                state = ST_RXCMD;
            }
            break;
        case ST_RXCMD:
            data = tell_gone ? 0x4c | 0x20 : rxcmd(0);
            tell_gone = false;
            state = ST_IDLE;
            break;
        case ST_RECEIVE:
            receive();
            break;
        case ST_COMMAND:
            step_command(link, stp);
            break;
        case ST_TRANSMIT:
            transmit(link, stp);
            break;
        case ST_REG_WRITE:
            if (nxt_was)
            {
                write_reg(command & 63, link);
                state = ST_REG_STP;
            }
            else
                nxt = true;
            break;
        case ST_REG_STP:
            if (!stp)
                fail("no stp after a register write");
            state = ST_IDLE;
            break;
        case ST_REG_READ:
            data = read_reg(command & 63);
            state = ST_IDLE;
            break;
        }
        nxt_was = nxt;
    }

    bool    driving = false;
    uint8_t drive_value = 0;

private:
    enum State {ST_RESET, ST_IDLE, ST_RXCMD, ST_RECEIVE, ST_COMMAND, ST_TRANSMIT, ST_REG_WRITE, ST_REG_STP, ST_REG_READ};
    struct Rx {Bytes data; bool error; uint64_t time;};
    State    state = ST_RESET;
    std::deque<Rx> rx;
    unsigned count = 0, pos = 0, wait = 0, gap = 0;
    int      told = -1;
    bool     nxt_was = false, need_cmd = false, error_told = false, tell_gone = false, was_reset = true;
    uint8_t  command = 0;
    Bytes    tx;
    uint64_t start = 0;

    bool receive_due() const {return !rx.empty() && rx.front().time <= now;}
    int  line() const {return high_speed() ? 0 : bus();}

    uint8_t rxcmd(int event)
    {
        if (event)
            return 0x4c | (event << 4) | 1;
        told = line();
        return 0x4c | told;
    }

    void step_command(uint8_t value, bool stp)
    {
        if (stp)
            fail("stp in a command");
        if (value != command)
            fail("command changed from %02x to %02x before nxt", command, value);
        if (!nxt_was)
        {
            if (line() != told)
            {
                dir = true;             // An RX CMD goes first
                state = ST_RXCMD;
                return;
            }
            if (wait)
                wait--;
            nxt = (wait == 0);
            return;
        }
        switch (value >> 6)
        {
        case 1:
            tx.assign(1, pid_byte(value & 15));
            state = ST_TRANSMIT;
            wait = 2;
            driving = (opmode() == 2);
            drive_value = 0;
            if (driving && (value & 15))
                fail("PID with bit stuffing off");
            break;
        case 2:
            state = ST_REG_WRITE;
            nxt = false;
            break;
        case 3:
            dir = true;
            state = ST_REG_READ;
            break;
        default:
            fail("bad command %02x", value);
        }
    }

    unsigned byte_time() {return (int(rng() % 100) < stall_pct) ? 1 : 0;}

    void transmit(uint8_t value, bool stp)
    {
        if (stp)
        {
            if (value)
                fail("transmit error signalled");
            state = ST_IDLE;
            if (!driving && on_packet)
                on_packet(tx, start, now);
            driving = false;
            gap = 4;
            told = -1;
            return;
        }
        if (nxt_was)
        {
            if (driving)
                drive_value = value;
            else
                tx.push_back(value);
            wait = byte_time();
        }
        else if (wait)
            wait--;
        nxt = (wait == 0);
    }

    void receive()
    {
        if (rx.empty())
        {
            data = rxcmd(0);
            state = ST_IDLE;
            return;
        }
        Rx &p = rx.front();
        if (need_cmd)
        {
            data = rxcmd(1);
            need_cmd = false;
        }
        else if (pos == p.data.size())
        {
            if (rng() & 1)
                data = rxcmd(0);        // End told by an RX CMD
            else
                dir = false;            // or by dir
            rx.pop_front();
            gap = 2;
            state = ST_IDLE;
        }
        else if (p.error && pos == p.data.size() / 2 && !error_told)
        {
            data = rxcmd(3);
            error_told = true;
        }
        else if (wait)
        {
            wait--;
            data = rxcmd(1);
        }
        else
        {
            nxt = true;
            data = p.data[pos++];
            wait = byte_time();
        }
    }

    void write_reg(uint8_t a, uint8_t v)
    {
        switch (a)
        {
        case 0x04: func = v; told = -1; break;
        case 0x07: iface = v; break;
        case 0x0a: otg = v; break;
        case 0x16: scratch = v; break;
        default: fail("write to PHY register %02x", a);
        }
    }
    uint8_t read_reg(uint8_t a)
    {
        switch (a)
        {
        case 0x00: return 0x24;
        case 0x01: return 0x04;
        case 0x02: return 0x04;
        case 0x03: return 0x00;
        case 0x04: return func;
        case 0x0a: return otg;
        case 0x16: return scratch;
        default: fail("read of PHY register %02x", a);
        }
    }
};
