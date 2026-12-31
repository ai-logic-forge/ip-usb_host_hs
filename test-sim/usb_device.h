// A USB device: attach, chirps, suspend, and endpoints with adjustable behaviour.
// Checks what the host sends and when.
#pragma once
#include "ulpi_phy.h"

struct Endpoint
{
    // Behaviour, in percent
    int  nak = 0, nyet = 0;
    bool stall = false;
    int  lose_token = 0;            // No answer at all
    int  lose_answer = 0;           // OUT: data taken, handshake lost. IN: the host's ACK is lost
    int  bad_crc = 0, bad_pid = 0, phy_error = 0;
    int  force_nak = 0;             // Count

    // Data
    bool toggle = false;
    bool pinged = false;            // The host has to PING before OUT
    bool ping_rules = true;         // Not for interrupt endpoints
    std::deque<Bytes> in;           // Packets to send
    std::function<bool(Bytes &)> source;    // Or made when asked for. False is NAK
    Bytes out;                      // Received
    std::vector<unsigned> out_sizes;
    std::function<bool(const Bytes &)> sink;    // Instead of out. False is STALL
    std::function<void()> on_acked;             // The host has a packet of IN
    bool empty_in = false;          // Answer with an empty packet when there is none, else NAK

    // Seen
    unsigned tokens = 0, pings = 0, naks = 0, duplicates = 0, acked = 0, last_uframe = 0;
    std::vector<unsigned> intervals;
    Bytes pending;
    bool  has_pending = false, wait_ack = false, ack_lost = false;
};

struct UsbDevice
{
    enum State {DETACHED, FULL, CHIRP, CHIRP_WAIT, HIGH, REVERT, SUSPENDED};
    UlpiPhy &phy;
    State    state = DETACHED;
    bool     can_hs = true, low_speed = false, mute = false;
    int      address = 0;
    std::map<int, Endpoint> ep;     // Number, plus 16 for IN
    std::function<bool(const Bytes &)> on_setup;    // False: stall
    std::function<void()> on_reset;
    int      min_delay = 3, max_delay = 24;
    std::mt19937 rng{2};

    // Times, in clocks
    unsigned t_chirp = 60 * 200, t_suspend = 60 * 3000;

    unsigned sofs = 0, resets = 0, uframe = 0, garbage = 0;
    uint64_t sof_time = 0;
    unsigned min_gap = ~0u, max_ack = 0;
    int      bulk_packets = 0, max_packets = 0;
    bool     check_sof = true;

    UsbDevice(UlpiPhy &p) : phy(p) {phy.on_packet = [this](const Bytes &b, uint64_t s, uint64_t e) {packet(b, s, e);};}

    void attach() {state = FULL; timer = 0; phy.pull = low_speed ? UlpiPhy::LS_PULLUP : UlpiPhy::FS_PULLUP;}
    void detach()
    {
        state = DETACHED;
        expect = ack_from = -1;
        phy.pull = UlpiPhy::NONE;
        phy.device_k = false;
        phy.cut();
    }
    void remote_wakeup() {phy.device_k = true; wake = 60 * 1500;}
    bool pct(int p) {return p && int(rng() % 100) < p;}

    void step()
    {
        timer++;
        if (wake && --wake == 0)
            phy.device_k = false;
        const int bus = phy.bus();
        if (bus != level)
        {
            level = bus;
            level_time = 0;
        }
        else
            level_time++;
        switch (state)
        {
        case FULL:
            if (phy.bus_reset() && level_time > 200)
                bus_reset();
            break;
        case CHIRP:
            if (timer == t_chirp)
            {
                phy.device_k = false;
                set(CHIRP_WAIT);
                chirps = 0;
            }
            break;
        case CHIRP_WAIT:
            if (level_time == 160 && level == (chirps & 1 ? UlpiPhy::J : UlpiPhy::K))
                chirps++;
            if (chirps >= 6)
                phy.pull = UlpiPhy::HS_TERM;
            if (chirps >= 6 && !phy.driving && level_time > 30)
                set(HIGH);
            break;
        case HIGH:
            if (phy.driving)
                timer = 0;
            if (timer > t_suspend)
            {
                phy.pull = UlpiPhy::FS_PULLUP;
                set(REVERT);
            }
            break;
        case REVERT:
            if (timer > 60 * 200)
            {
                if (phy.bus_reset())
                    bus_reset();
                else
                    set(SUSPENDED);
            }
            break;
        case SUSPENDED:
            if (phy.bus_reset() && level_time > 200)
                bus_reset();
            else if (phy.driving && level == UlpiPhy::K)
                resuming = true;
            else if (resuming && !phy.driving)
            {
                resuming = false;
                sofs = 0;               // They start anew
                sof_time = 0;
                phy.pull = UlpiPhy::HS_TERM;
                set(HIGH);
            }
            break;
        default:
            break;
        }
    }

    bool     bulk_done = false;
private:
    uint64_t timer = 0;
    unsigned chirps = 0, level_time = 0, wake = 0;
    int      level = 0;
    bool     resuming = false;
    int      expect = -1;           // Token that waits for its data
    int      expect_ep = 0;
    int      ack_from = -1;
    uint64_t sent_time = 0, host_end = 0;

    void set(State s) {state = s; timer = 0;}

    void bus_reset()
    {
        resets++;
        expect = ack_from = -1;
        address = 0;
        sofs = 0;
        sof_time = 0;
        for (auto &e : ep)
            e.second.toggle = e.second.has_pending = e.second.wait_ack = e.second.pinged = false;
        if (on_reset)
            on_reset();
        if (!can_hs)
        {
            set(FULL);
            level_time = 0;
            return;
        }
        phy.pull = UlpiPhy::FS_PULLUP;      // Until the host has answered
        phy.device_k = true;
        set(CHIRP);
    }

    void answer(const Bytes &p, bool error = false)
    {
        phy.send(p, error, min_delay + rng() % (max_delay - min_delay + 1));
    }
    void handshake(int pid) {answer(Bytes(1, pid_byte(pid)));}

    void packet(const Bytes &p, uint64_t start, uint64_t end)
    {
        const int pid = p[0] & 15;
        timer = 0;
        if (state == DETACHED && pid == SOF)
            phy.host_disconnect();      // The PHY sees the echo of an open line
        if (state != HIGH)
            return;
        if (!phy.high_speed())
            fail("packet outside of high speed");
        const unsigned gap = start - host_end;
        if (gap < 11)
            fail("only %u clocks between packets", gap);
        min_gap = std::min(min_gap, gap);
        host_end = end;
        if (phy.sending())
            fail("host sends into a packet of the device");
        if (pid == OUT || pid == IN || pid == SETUP || pid == PING || pid == SOF)
        {
            if (p.size() != 3)
                fail("token of %zu bytes", p.size());
            const unsigned token = p[1] | (p[2] & 7) << 8;
            if (crc5(token) != unsigned(p[2] >> 3))
                fail("bad CRC5");
            if (expect >= 0)
                fail("token in place of data");
            if (ack_from >= 0)
                no_ack();
            if (pid == SOF)
                sof(token, start);
            else if (!mute)
                do_token(pid, token & 127, token >> 7);
        }
        else if (pid == DATA0 || pid == DATA1)
            do_data(pid == DATA1, p);
        else if (pid == ACK)
        {
            if (p.size() != 1 || ack_from < 0)
                fail("ACK for nothing");
            max_ack = std::max(max_ack, unsigned(start - sent_time));
            Endpoint &e = ep[ack_from];
            ack_from = -1;
            if (e.ack_lost)
                return;             // Not seen: the packet comes again
            e.has_pending = false;
            e.toggle = !e.toggle;
            e.acked++;
            bulk_packets++;
            if (e.on_acked)
                e.on_acked();
        }
        else
            fail("host sends PID %d", pid);
        if (end > sof_time + 7500 && sof_time && pid != SOF && check_sof)
            fail("packet over the end of the microframe");
    }

    void sof(unsigned number, uint64_t start)
    {
        if (sofs && check_sof)
        {
            const int d = int(start - sof_time) - 7500;
            if (d < -4 || d > 4)
                fail("SOF after %d clocks", d + 7500);
            const unsigned next = (last_number * 8 + uframe + 1) & 0x3fff;
            if (sofs > 8 && next >> 3 != number)
                fail("frame number %u after %u.%u", number, last_number, uframe);
        }
        uframe = (sofs && number == last_number) ? uframe + 1 : 0;
        if (uframe > 7)
            fail("frame number stands still");
        last_number = number;
        sof_time = start;
        sofs++;
        max_packets = std::max(max_packets, bulk_packets);
        bulk_packets = 0;
    }
    unsigned last_number = 0;

    void no_ack() {ack_from = -1;}

    void do_token(int pid, int addr, int number)
    {
        if (addr != address)
        {
            garbage++;
            return;
        }
        const int index = number + (pid == IN ? 16 : 0);
        if (!ep.count(index))
        {
            garbage++;
            return;
        }
        Endpoint &e = ep[index];
        e.tokens++;
        e.intervals.push_back(sofs - e.last_uframe);
        e.last_uframe = sofs;
        if (pid == OUT || pid == SETUP)
        {
            if (pid == OUT && e.pinged)
                fail("OUT without a PING");
            expect = pid;
            expect_ep = index;
            return;
        }
        if (e.lose_token && pct(e.lose_token))
            return;
        if (e.bad_pid && pct(e.bad_pid))
        {
            answer(Bytes(1, 0x5b));
            return;
        }
        if (e.stall)
        {
            e.has_pending = false;      // A halt empties the endpoint
            handshake(STALL);
            return;
        }
        if (pid == PING)
        {
            e.pings++;
            if (!e.ping_rules)
                fail("PING to an interrupt endpoint");
            if (busy(e))
                handshake(NAK);
            else
            {
                e.pinged = false;
                handshake(ACK);
            }
            return;
        }
        if (busy(e))
        {
            handshake(NAK);
            return;
        }
        if (!e.has_pending)
        {
            e.pending.clear();
            if (!e.in.empty())
            {
                e.pending = e.in.front();
                e.in.pop_front();
            }
            else if (!(e.source && e.source(e.pending)) && !e.empty_in)
            {
                e.naks++;
                handshake(NAK);
                return;
            }
            e.has_pending = true;
        }
        Bytes d = data_packet(e.toggle ? DATA1 : DATA0, e.pending);
        if (e.bad_crc && pct(e.bad_crc))
        {
            d[1 + rng() % (d.size() - 1)] ^= 1 << (rng() % 8);
            answer(d);
            return;
        }
        if (e.phy_error && pct(e.phy_error))
        {
            answer(d, true);
            return;
        }
        e.ack_lost = pct(e.lose_answer);
        ack_from = index;
        answer(d);
        sent_time = phy.now + max_delay + d.size();
    }

    bool busy(Endpoint &e)
    {
        if (e.force_nak > 0)
        {
            e.force_nak--;
            e.naks++;
            return true;
        }
        if (!pct(e.nak))
            return false;
        e.naks++;
        return true;
    }

    void do_data(bool toggle, const Bytes &p)
    {
        if (expect < 0)
        {
            if (!mute && !garbage)
                fail("data without a token");
            return;
        }
        const int  pid = expect;
        Endpoint  &e = ep[expect_ep];
        expect = -1;
        const Bytes payload(p.begin() + 1, p.end() - 2);
        if (p.size() < 3 || crc16(payload.data(), payload.size()) != unsigned(p[p.size() - 2] | p[p.size() - 1] << 8))
            fail("bad CRC16 in a packet of %zu bytes", p.size());
        if (pid == SETUP)
        {
            if (toggle || payload.size() != 8)
                fail("bad SETUP");
            if (pct(e.lose_token))
                return;
            Endpoint &i = ep[expect_ep + 16];
            e.toggle = i.toggle = true;
            e.pinged = false;
            i.has_pending = false;
            i.in.clear();
            e.out.clear();
            e.stall = i.stall = on_setup && !on_setup(payload);
            handshake(ACK);
            return;
        }
        if (pct(e.lose_token))
            return;
        if (e.stall)
        {
            e.has_pending = false;      // A halt empties the endpoint
            handshake(STALL);
            return;
        }
        if (toggle != e.toggle)
        {
            e.duplicates++;
            handshake(ACK);
            return;
        }
        if (busy(e))
        {
            e.pinged = e.ping_rules;
            handshake(NAK);
            return;
        }
        if (e.sink)
        {
            if (!e.sink(payload))
            {
                e.stall = true;
                handshake(STALL);
                return;
            }
        }
        else
            e.out.insert(e.out.end(), payload.begin(), payload.end());
        e.out_sizes.push_back(payload.size());
        e.toggle = !e.toggle;
        e.acked++;
        bulk_packets++;
        if (pct(e.lose_answer))
            return;
        if (e.ping_rules && pct(e.nyet))
        {
            e.pinged = true;
            handshake(NYET);
        }
        else
            handshake(ACK);
    }
};
