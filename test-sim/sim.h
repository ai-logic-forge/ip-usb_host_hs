// usb_host_top_axi in simulation: two clocks, PHY and device, AXI4 memory, APB master
#pragma once
#include <memory>
#include "Vusb_host_top_axi.h"
#include "verilated.h"
#include "verilated_vcd_c.h"
#include "usb_device.h"

// AXI4 slave with random handshakes and latency. Checks the bursts, and that writes stay in the buffers
struct AxiMemory
{
    static const uint32_t BASE = 0x80000000, SIZE = 1 << 22;
    std::vector<uint8_t> data = std::vector<uint8_t>(SIZE);
    std::vector<uint8_t> writable = std::vector<uint8_t>(SIZE);
    std::mt19937 rng{3};
    uint32_t error_addr = 0;        // Bursts in this 4 KB page fail
    uint64_t read_bursts = 0, write_bursts = 0, errors = 0;

    struct Burst {uint32_t addr; unsigned len, id; uint64_t time;};
    struct Word {uint64_t data; uint8_t strb; bool last;};
    std::deque<Burst> ar, aw, b;
    std::deque<Word> w;
    unsigned beat = 0;

    uint8_t *at(uint32_t a)
    {
        if (a < BASE || a - BASE >= SIZE)
            fail("access to %08x, outside of memory", a);
        return &data[a - BASE];
    }
    void allow(uint32_t a, uint32_t n, bool on) {std::fill_n(writable.begin() + (a - BASE), n, on);}
    bool bad(uint32_t a) const {return error_addr && (a >> 12) == (error_addr >> 12);}
    bool chance() {return rng() % 100 < 60;}

    void burst(uint32_t a, unsigned len, unsigned size, unsigned type, unsigned id)
    {
        if (type != 1 || size != 3 || id != 0 || (a & 7))
            fail("burst at %08x: type %u, size %u, id %u", a, type, size, id);
        if ((a & 0xfff) + (len + 1) * 8 > 0x1000)
            fail("burst at %08x crosses 4 KB", a);
    }

    // Before the edge of the clock: take what is accepted at it
    void sample(Vusb_host_top_axi &d, uint64_t now)
    {
        if (d.outport_arvalid_o && d.outport_arready_i)
        {
            burst(d.outport_araddr_o, d.outport_arlen_o, d.outport_arsize_o, d.outport_arburst_o, d.outport_arid_o);
            ar.push_back({d.outport_araddr_o, d.outport_arlen_o, d.outport_arid_o, now + 4 + rng() % 16});
            read_bursts++;
        }
        if (d.outport_awvalid_o && d.outport_awready_i)
        {
            burst(d.outport_awaddr_o, d.outport_awlen_o, d.outport_awsize_o, d.outport_awburst_o, d.outport_awid_o);
            aw.push_back({d.outport_awaddr_o, d.outport_awlen_o, d.outport_awid_o, 0});
            write_bursts++;
        }
        if (d.outport_wvalid_o && d.outport_wready_i)
            w.push_back({d.outport_wdata_o, d.outport_wstrb_o, bool(d.outport_wlast_o)});
        if (d.outport_bvalid_i && d.outport_bready_o)
            b.pop_front();
        if (d.outport_rvalid_i && d.outport_rready_o)
        {
            if (beat++ == ar.front().len)
            {
                ar.pop_front();
                beat = 0;
            }
        }
    }

    // After the edge: the inputs for the next one. A valid stays until it is taken
    void drive(Vusb_host_top_axi &d, uint64_t now, bool r_taken, bool b_taken)
    {
        while (!aw.empty() && w.size() > aw.front().len)
        {
            const Burst c = aw.front();
            aw.pop_front();
            for (unsigned i = 0; i <= c.len; i++, w.pop_front())
            {
                const uint32_t a = c.addr + i * 8;
                if (w.front().last != (i == c.len))
                    fail("WLAST is wrong at %08x", a);
                for (int n = 0; n < 8; n++)
                    if (w.front().strb & (1 << n))
                    {
                        if (!writable.at(a + n - BASE))
                            fail("write to %08x, outside of a buffer", a + n);
                        *at(a + n) = w.front().data >> (8 * n);
                    }
            }
            b.push_back({c.addr, c.len, c.id, now + 4 + rng() % 16});
        }

        d.outport_arready_i = chance();
        d.outport_awready_i = chance();
        d.outport_wready_i = chance();

        if (!d.outport_rvalid_i || r_taken)
        {
            d.outport_rvalid_i = !ar.empty() && ar.front().time <= now && chance();
            if (d.outport_rvalid_i)
            {
                const uint32_t a = ar.front().addr + beat * 8;
                uint64_t v;
                memcpy(&v, at(a), 8);
                d.outport_rid_i = ar.front().id;
                d.outport_rdata_i = v;
                d.outport_rresp_i = bad(a) ? 2 : 0;
                d.outport_rlast_i = beat == ar.front().len;
                errors += bad(a);
            }
        }
        if (!d.outport_bvalid_i || b_taken)
        {
            d.outport_bvalid_i = !b.empty() && b.front().time <= now && chance();
            if (d.outport_bvalid_i)
            {
                d.outport_bid_i = b.front().id;
                d.outport_bresp_i = bad(b.front().addr) ? 2 : 0;
                errors += bad(b.front().addr);
            }
        }
    }
};

struct Bench
{
    VerilatedContext ctx;
    std::unique_ptr<Vusb_host_top_axi> dut;
    std::unique_ptr<VerilatedVcdC> vcd;
    UlpiPhy   phy;
    UsbDevice dev{phy};
    AxiMemory mem;
    std::mt19937 rng;
    uint64_t  now = 0, sys_time = 0, usb_time = 0;   // ps
    uint64_t  cycle = 0;
    unsigned  sys_period = 10000;
    static const unsigned USB_PERIOD = 16667;

    Bench(unsigned seed, bool trace) : rng(seed)
    {
        phy.rng.seed(seed * 7 + 1);
        phy.weak_line = seed & 1;
        dev.rng.seed(seed * 7 + 2);
        mem.rng.seed(seed * 7 + 3);
        ctx.randSeed(seed);
        ctx.randReset(2);
        dut.reset(new Vusb_host_top_axi(&ctx));
        if (trace)
        {
            ctx.traceEverOn(true);
            vcd.reset(new VerilatedVcdC);
            dut->trace(vcd.get(), 99);
            vcd->open("trace.vcd");
        }
        static const unsigned periods[] = {10000, 20000, 13700, 16667, 10900};     // 50 to 100 MHz
        sys_period = periods[seed % 5];
        reset();
    }
    ~Bench() {dut->final();}

    void reset()
    {
        dut->rst_i = dut->usb_rst_i = 1;
        dut->apb_psel_i = dut->apb_penable_i = 0;
        dut->vbus_fault_i = 0;
        dut->outport_rvalid_i = dut->outport_bvalid_i = 0;
        for (int i = 0; i < 20; i++)
            tick();
        dut->usb_rst_i = 0;
        for (int i = 0; i < 5; i++)
            tick();
        dut->rst_i = 0;
        for (int i = 0; i < 20; i++)
            tick();
    }

    // To the next clock of the system
    void tick()
    {
        while (usb_time <= sys_time)
            usb_edge();
        sys_edge();
    }
    void run_us(double us)
    {
        const uint64_t end = now + uint64_t(us * 1e6);
        while (now < end)
            tick();
    }

    void dump() {if (vcd) vcd->dump(now);}

    void usb_edge()
    {
        now = usb_time;
        dut->eval();
        const bool    oe = dut->ulpi_data_oe_o, stp = dut->ulpi_stp_o, rst = dut->usb_rst_i;
        const uint8_t out = dut->ulpi_data_o;
        dut->usb_clk_i = 1;
        dut->eval();
        dump();
        phy.step(oe && !rst ? out : 0, oe && !rst, stp, rst);
        dev.step();
        dut->ulpi_dir_i = phy.dir;
        dut->ulpi_nxt_i = phy.nxt;
        dut->ulpi_data_i = phy.data;
        dut->usb_clk_i = 0;
        dut->eval();
        usb_time += USB_PERIOD;
        check();
    }

    void sys_edge()
    {
        now = sys_time;
        dut->eval();
        const bool r_taken = dut->outport_rvalid_i && dut->outport_rready_o;
        const bool b_taken = dut->outport_bvalid_i && dut->outport_bready_o;
        const bool running = !dut->rst_i;
        if (running)
            mem.sample(*dut, cycle);
        dut->clk_i = 1;
        dut->eval();
        dump();
        cycle++;
        if (running)
            mem.drive(*dut, cycle, r_taken, b_taken);
        dut->clk_i = 0;
        dut->eval();
        sys_time += sys_period;
        check();
    }

    void check()
    {
        if (ctx.gotFinish() || ctx.gotError())
            fail("stopped by the RTL");
    }

    uint32_t access(uint32_t a, bool write, uint32_t d)
    {
        dut->apb_paddr_i = a;
        dut->apb_pwrite_i = write;
        dut->apb_pwdata_i = d;
        dut->apb_psel_i = 1;
        dut->apb_penable_i = 0;
        tick();
        dut->apb_penable_i = 1;
        for (int n = 0; n < 1000; n++)
        {
            dut->eval();
            const bool ready = dut->apb_pready_o;
            const uint32_t v = dut->apb_prdata_o;
            tick();
            if (ready)
            {
                dut->apb_psel_i = dut->apb_penable_i = 0;
                return v;
            }
        }
        fail("no PREADY for %03x", a);
    }
    uint32_t read(uint32_t a) {return access(a, false, 0);}
    void write(uint32_t a, uint32_t d) {access(a, true, d);}
};
