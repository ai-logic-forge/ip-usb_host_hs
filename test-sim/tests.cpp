// Sanity test of usb_host_top_axi with the bare-metal driver: enumeration and mass storage.
// tb [seed=N] [+trace] [name]
#include <cstdarg>
#include <map>
#include <unistd.h>
#include <sys/wait.h>
#include "sim.h"
#include "usb_function.h"
#include "usb_host.h"
#include "usb_host_port.h"
#include "usb_host_regs.h"
#include "usb_msc.h"

static const char *test_name = "";
void fail(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    printf("%s: FAIL: ", test_name);
    vprintf(format, args);
    printf("\n");
    fflush(stdout);
    _exit(1);
}
#define CHECK(c) do {if (!(c)) fail("line %d: %s", __LINE__, #c);} while (0)
#define EQ(a, b) do {const long long a_ = (a), b_ = (b); if (a_ != b_) fail("line %d: %s is %lld, not %lld", __LINE__, #a, a_, b_);} while (0)

//-----------------------------------------------------------------
// Port of the driver. Buffers are copied to the memory of the bench and back, as a cache would:
// a clean or an invalidate that is missing shows. A millisecond is 50 us, to keep the run short
//-----------------------------------------------------------------
static Bench *bench;
static bool irq_on, locked, in_irq;
static unsigned irqs;
static std::map<const void *, uint32_t> slots;

static void interrupts()
{
    if (irq_on && !locked && !in_irq && bench->dut->irq_o)
    {
        in_irq = true;
        irqs++;
        usb_host_irq();
        in_irq = false;
    }
}

extern "C" {
uint32_t usb_port_read(uint32_t o) {return bench->read(o);}
void usb_port_write(uint32_t o, uint32_t v) {bench->write(o, v);}
uint32_t usb_port_address(const void *d) {return slots.at(d);}
void usb_port_clean(const void *d, uint32_t n)
{
    // 256 KB for each buffer, with its offset in a cache line
    if (!slots.count(d))
        slots[d] = AxiMemory::BASE + slots.size() * 0x40000 + (uintptr_t(d) & 63);
    const uint32_t a = slots[d];
    memcpy(bench->mem.at(a), d, n);
    bench->mem.allow(a, n, true);
}
void usb_port_inval(void *d, uint32_t n)
{
    memcpy(d, bench->mem.at(slots.at(d)), n);
    bench->mem.allow(slots.at(d), n, false);
}
uint32_t usb_port_ms(void) {return bench->now / 50000000;}
void usb_port_idle(void) {bench->run_us(0.5); interrupts();}
unsigned long usb_port_lock(void) {const bool was = locked; locked = true; return was;}
void usb_port_unlock(unsigned long s) {locked = s; interrupts();}
}

static Bytes random_bytes(size_t n)
{
    Bytes b(n);
    for (auto &c : b)
        c = bench->rng();
    return b;
}

static void bring_up(UsbFunction &f, struct usb_device &d, uint8_t address)
{
    EQ(usb_host_init(), 0);
    f.plug(bench->dev);
    for (int i = 0; !usb_host_connected(); i++)
    {
        CHECK(i < 400000);
        usb_port_idle();
    }
    EQ(usb_host_reset_port(), 0);
    EQ(usb_host_get_speed(), USB_SPEED_HIGH);
    EQ(usb_enumerate(&d, address), 0);
    EQ(d.vendor, 0x1209);
    EQ(bench->dev.address, address);
}

// Enumerate a disk, then read and write at random places, sizes and alignments
static void disk(bool irq)
{
    static uint8_t buffer[32768 + 64] __attribute__((aligned(64)));
    Disk model(4096);
    model.image = random_bytes(model.image.size());
    struct usb_device d;
    struct usb_msc m;
    bring_up(model, d, 9);
    EQ(d.endpoints, 2);
    if (irq)
    {
        usb_host_use_irq(1);
        irq_on = true;
    }
    EQ(usb_msc_init(&m, &d), 0);
    EQ(m.blocks, 4096);
    EQ(m.block_size, 512);
    for (int i = 0; i < 8; i++)
    {
        const uint32_t count = 1 + bench->rng() % 63, block = bench->rng() % (4096 - count);
        uint8_t *const p = buffer + bench->rng() % 8;
        const Bytes data = random_bytes(count * 512);
        Bytes want = model.image;
        std::copy(data.begin(), data.end(), want.begin() + block * 512);
        memcpy(p, data.data(), data.size());
        EQ(usb_msc_write(&m, block, count, p), count * 512);
        CHECK(model.image == want);
        memset(buffer, 0, sizeof(buffer));
        EQ(usb_msc_read(&m, block, count, p), count * 512);
        CHECK(!memcmp(p, data.data(), data.size()));
        EQ(p[count * 512], 0);
    }
    EQ(irq ? irqs != 0 : irqs == 0, 1);
    printf("%s: %llu read and %llu write bursts on AXI\n", test_name,
           (unsigned long long)bench->mem.read_bursts, (unsigned long long)bench->mem.write_bursts);
}

// An error response on AXI ends the transfer, and the next one works
static void bus_error()
{
    static uint8_t buffer[64] __attribute__((aligned(64)));
    Disk model(16);
    struct usb_device d;
    bring_up(model, d, 5);
    EQ(usb_control_transfer(5, 64, 0x80, 6, 0x0100, 0, buffer, 18, 1000), 18);
    bench->mem.error_addr = slots.at(buffer);
    EQ(usb_control_transfer(5, 64, 0x80, 6, 0x0100, 0, buffer, 18, 1000), USB_ERR_DMA);
    CHECK(bench->mem.errors != 0);
    bench->mem.error_addr = 0;
    memset(buffer, 0, sizeof(buffer));
    EQ(usb_control_transfer(5, 64, 0x80, 6, 0x0100, 0, buffer, 18, 1000), 18);
    EQ(buffer[0], 18);
}

int main(int argc, char **argv)
{
    static const struct {const char *name; void (*run)();} tests[] = {
        {"disk_poll", []() {disk(false);}}, {"disk_irq", []() {disk(true);}}, {"bus_error", bus_error}};
    unsigned seed = 1;
    bool trace = false;
    std::string only;
    for (int i = 1; i < argc; i++)
        if (!strncmp(argv[i], "seed=", 5))
            seed = atoi(argv[i] + 5);
        else if (!strcmp(argv[i], "+trace"))
            trace = true;
        else
            only = argv[i];
    int count = 0, passed = 0;
    for (auto &t : tests)
    {
        if (only.size() && only != t.name)
            continue;
        count++;
        fflush(stdout);
        if (fork() == 0)
        {
            test_name = t.name;
            alarm(120);
            bench = new Bench(seed, trace);
            t.run();
            if (bench->vcd)
                bench->vcd->close();
            printf("%s: ok\n", t.name);
            fflush(stdout);
            _exit(0);
        }
        int status;
        passed += wait(&status) > 0 && status == 0;
    }
    printf("seed %u: %d of %d tests passed\n", seed, passed, count);
    return !count || passed != count;
}
