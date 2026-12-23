// Runs the unmodified driver sources against fake registers (mock/). Not a model of the hardware:
// write-1-to-clear and lock behaviour are not simulated.
#define private public
#define protected public
#include "VoodooGPIOSunrisePointLP.hpp"
#include "VoodooGPIOSunrisePointH.hpp"
#include "CannonLake-LP/VoodooGPIOCannonLakeLP.hpp"
#include "CannonLake-H/VoodooGPIOCannonLakeH.hpp"
#include "IceLake-LP/VoodooGPIOIceLakeLP.hpp"
#include "TigerLake-LP/VoodooGPIOTigerLakeLP.hpp"
#include "TigerLake-H/VoodooGPIOTigerLakeH.hpp"
#include "AlderLake-N/VoodooGPIOAlderLakeN.hpp"
#include "AlderLake-S/VoodooGPIOAlderLakeS.hpp"
#include "VoodooGPIOAMD.hpp"
#undef private
#undef protected

static int checks, failures;
#define CHECK(c) do { ++checks; if (!(c)) { ++failures; printf("  FAIL %s:%d %s\n", __func__, __LINE__, #c); } } while (0)

static void handler(OSObject*, void* count, IOService*, int) { ++*static_cast<int*>(count); }

template <class D> struct Intel {
    IOService nub;
    D* gpio = new D;
    bool ok;
    Intel() {
        for (int i = 0; i < 5; i++) {
            nub.bars[i].assign(0x1000, 0);
            nub.bars[i][0x00c / 4] = 0x1000;  // PADBAR
        }
        gpio->init(nullptr);
        ok = gpio->start(&nub);
    }
    ~Intel() { gpio->stop(&nub); gpio->release(); }
    uint32_t* reg(intel_community* c, unsigned off) { return (uint32_t*)(c->regs + off); }
    uint32_t& ie(int pin) {
        intel_community* c; intel_padgroup* g;
        gpio->intel_gpio_to_pin(pin, &c, &g);
        return *reg(c, c->ie_offset + g->reg_num * 4);
    }
    uint32_t* padcfg(int pin) { return (uint32_t*)gpio->intel_get_padcfg(gpio->intel_gpio_to_pin(pin, nullptr, nullptr), 0); }
    bool arm(int pin, int type, int* count) {
        return gpio->setInterruptTypeForPin(pin, type) == 0 && gpio->registerInterrupt(pin, gpio, handler, count) == 0 &&
               gpio->enableInterrupt(pin) == 0;
    }
    void sleepWake(int pin, uint32_t garbage) {
        gpio->setPowerState(0, gpio);
        *padcfg(pin) = garbage;  // the firmware reprograms the pad during S3
        gpio->setPowerState(1, gpio);
    }
};

// Every platform table: start succeeds, the pin count survives, every GPIO number maps to one pad
template <class D> void platform(const char* name) {
    Intel<D> d;
    printf(" %s\n", name);
    CHECK(d.ok);
    if (!d.ok) return;
    size_t inCommunities = 0;
    for (size_t i = 0; i < d.gpio->ncommunities; i++) {
        auto& c = d.gpio->communities[i];
        size_t inGroups = 0;
        for (size_t g = 0; g < c.ngpps; g++) {
            CHECK(c.gpps[g].base == c.pin_base + inGroups);
            CHECK(c.gpps[g].size >= 1 && c.gpps[g].size <= 32);
            inGroups += c.gpps[g].size;
        }
        CHECK(inGroups == c.npins);
        inCommunities += c.npins;
    }
    CHECK(d.gpio->npins == inCommunities);
}

// A driver can be started again after stop(): the static group tables must survive
template <class D> void restart() {
    for (int i = 0; i < 2; i++) {
        Intel<D> d;
        CHECK(d.ok);
        CHECK(d.gpio->intel_gpio_to_pin(0, nullptr, nullptr) == 0);
    }
}

template <class D> void resumeRestores() {
    Intel<D> d;
    CHECK(d.ok);
    if (!d.ok) return;
    int n = 0;
    CHECK(d.arm(3, IRQ_TYPE_LEVEL_LOW, &n));
    const uint32_t before = *d.padcfg(3);
    d.sleepWake(3, 0x40000000);
    CHECK(*d.padcfg(3) == before);
}

// Skylake-H as in pinctrl-sunrisepoint: GPIO numbers skip 24 per group from GPP_F on, though GPP_E has 13 pads
static void sptHLayout() {
    Intel<VoodooGPIOSunrisePointH> d;
    auto* g = d.gpio;
    CHECK(g->intel_gpio_to_pin(108, nullptr, nullptr) == 108);
    CHECK(g->intel_gpio_to_pin(109, nullptr, nullptr) == -1);
    CHECK(g->intel_gpio_to_pin(120, nullptr, nullptr) == 109);
    CHECK(g->intel_gpio_to_pin(192, nullptr, nullptr) == 181);
    intel_community* c = &g->communities[1];
    *d.reg(c, 0x20 + 8 * 4) = 1;  // PAD_OWN of GPP_F: three registers each for C and D, two for E
    CHECK(!g->intel_pad_owned_by_host(109));
    *d.reg(c, 0x90 + 3 * 8) = 1;  // PADCFGLOCK of GPP_F
    CHECK(!g->intel_pad_is_unlocked(109));
}

static void maskingOnePinKeepsOthers() {
    Intel<VoodooGPIOCannonLakeLP> d;
    int a = 0, b = 0;
    CHECK(d.arm(2, IRQ_TYPE_EDGE_FALLING, &a));
    CHECK(d.arm(7, IRQ_TYPE_EDGE_FALLING, &b));
    CHECK(d.ie(2) == ((1u << 2) | (1u << 7)));
    CHECK(d.gpio->disableInterrupt(7) == 0);
    CHECK(d.ie(2) == (1u << 2));
}

static void startMasksFirmwareEnables() {
    IOService nub;
    for (int i = 0; i < 3; i++) {
        nub.bars[i].assign(0x1000, 0);
        nub.bars[i][0x00c / 4] = 0x1000;
        nub.bars[i][0x120 / 4] = 0xffffffff;  // GPI_IE left on by the firmware
    }
    auto* g = new VoodooGPIOCannonLakeLP;
    g->init(nullptr);
    CHECK(g->start(&nub));
    for (int i = 0; i < 3; i++)
        CHECK(nub.bars[i][0x120 / 4] == 0);
    g->stop(&nub);
    g->release();
}

struct AMD {
    IOService nub;
    VoodooGPIOAMD* gpio = new VoodooGPIOAMD;
    bool ok;
    AMD() {
        nub.bars[0].assign(0x400, 0);
        gpio->init(nullptr);
        ok = gpio->start(&nub);
        reg(0xfc) = 1u << 29;  // no EOI outstanding
    }
    ~AMD() { gpio->stop(&nub); gpio->release(); }
    uint32_t& reg(unsigned off) { return nub.bars[0][off / 4]; }
    uint32_t& pin(int p) { return reg(p * 4); }
    bool arm(int p, int type, int* count) {
        return gpio->setInterruptTypeForPin(p, type) == 0 && gpio->registerInterrupt(p, gpio, handler, count) == 0 &&
               gpio->enableInterrupt(p) == 0;
    }
    void fire(int p) {
        pin(p) |= 1u << 28;
        reg(0x2f8 + (p / 4 >= 32 ? 4 : 0)) = 1u << (p / 4 % 32);
        gpio->InterruptOccurred(nullptr, &nub, 0);
        reg(0x2f8) = reg(0x2fc) = 0;
    }
};

static const uint32_t ENABLE = 1u << 11, MASK = 1u << 12, LEVEL = 1u << 8, FIRMWARE = 0x000000a5;  // debounce setup

static void amdKeepsUnrelatedBits() {
    AMD d; int n = 0;
    d.pin(9) = FIRMWARE;
    CHECK(d.arm(9, IRQ_TYPE_LEVEL_LOW, &n));
    CHECK((d.pin(9) & 0xff) == FIRMWARE);
    CHECK(d.gpio->disableInterrupt(9) == 0);
    CHECK((d.pin(9) & 0xff) == FIRMWARE);
    CHECK(d.pin(9) & LEVEL);
    CHECK(!(d.pin(9) & (ENABLE | MASK)));
}

static void amdEdgePinStaysEnabled() {
    AMD d; int n = 0;
    CHECK(d.arm(9, IRQ_TYPE_EDGE_FALLING, &n));
    d.fire(9);
    d.fire(9);
    CHECK(n == 2);
    CHECK(d.pin(9) & ENABLE);
}

static void amdSpuriousPinIsDisabled() {
    AMD d;
    d.pin(20) = ENABLE | MASK;
    d.fire(20);
    CHECK(!(d.pin(20) & MASK));
}

static void amdHighestPin() {
    AMD d; int n = 0;
    CHECK(d.ok);
    CHECK(d.arm(183, IRQ_TYPE_EDGE_RISING, &n));
    d.fire(183);
    CHECK(n == 1);
    CHECK(d.gpio->registerInterrupt(184, d.gpio, handler, &n) != 0);
}

static void amdInterruptType() {
    AMD d; int t = -1;
    CHECK(d.gpio->setInterruptTypeForPin(9, IRQ_TYPE_EDGE_FALLING) == 0);
    CHECK(d.gpio->getInterruptType(9, &t) == 0 && t == kIOInterruptTypeEdge);
}

static void amdVectorStaysOn() {
    AMD d; int a = 0, b = 0;
    CHECK(d.arm(9, IRQ_TYPE_LEVEL_LOW, &a));
    CHECK(d.arm(12, IRQ_TYPE_LEVEL_LOW, &b));
    CHECK(d.gpio->disableInterrupt(12) == 0);
    CHECK(d.nub.lineEnabled);
    CHECK(d.gpio->disableInterrupt(9) == 0);
    CHECK(d.nub.lineEnabled);
    CHECK(d.gpio->unregisterInterrupt(9) == 0 && d.gpio->unregisterInterrupt(12) == 0);
    CHECK(!d.nub.lineEnabled && !d.nub.lineRegistered);
}

static void amdLostEoiIsSent() {
    AMD d; int n = 0;
    CHECK(d.arm(9, IRQ_TYPE_LEVEL_LOW, &n));
    CHECK(d.gpio->disableInterrupt(9) == 0);
    d.reg(0xfc) = 0;  // delivered while the vector was masked, nobody sent the EOI
    CHECK(d.gpio->enableInterrupt(9) == 0);
    CHECK(d.reg(0xfc) & (1u << 29));
}

// Two pins and a stop() with the interrupts still registered
static void amdStopWithClients() {
    IOService nub;
    nub.bars[0].assign(0x400, 0);
    nub.bars[0][0xfc / 4] = 1u << 29;
    auto* g = new VoodooGPIOAMD;
    g->init(nullptr);
    CHECK(g->start(&nub));
    int n = 0;
    CHECK(g->setInterruptTypeForPin(9, IRQ_TYPE_LEVEL_LOW) == 0);
    CHECK(g->registerInterrupt(9, g, handler, &n) == 0);
    CHECK(g->enableInterrupt(9) == 0);
    g->stop(&nub);
    CHECK(!(nub.bars[0][9] & ENABLE));
    CHECK(!nub.lineEnabled && !nub.lineRegistered);
    CHECK(g->enableInterrupt(9) != 0);
    g->release();
}

static void amdSleepWake() {
    AMD d; int n = 0;
    CHECK(d.arm(183, IRQ_TYPE_LEVEL_LOW, &n));
    const uint32_t STATUS = (1u << 28) | (1u << 29);  // write-1-to-clear
    const uint32_t before = d.pin(183) & ~STATUS;
    d.gpio->setPowerState(0, d.gpio);
    d.pin(183) = 0;
    d.gpio->setPowerState(1, d.gpio);
    CHECK((d.pin(183) & ~STATUS) == before);
}

// What the pin looks like while the client's handler runs, and a client that disables it there
struct Probe {
    uint32_t* reg;
    uint32_t seen;
    void (*inside)(Probe*);
    void* gpio;
    int pin;
};
static void probing(OSObject*, void* context, IOService*, int) {
    auto* p = static_cast<Probe*>(context);
    p->seen = *p->reg;
    if (p->inside)
        p->inside(p);
}

static void intelSetsUpGpioMode() {
    Intel<VoodooGPIOCannonLakeLP> d;
    int n = 0;
    *d.padcfg(3) = (1u << 10) | (1u << 9) | (1u << 20) | (1u << 19);  // native mode, RX off, routed to IOxAPIC and SCI
    CHECK(d.arm(3, IRQ_TYPE_LEVEL_LOW, &n));
    CHECK(*d.padcfg(3) == ((1u << 23) | (1u << 8)));  // inverted level, GPIO input only
}

static void intelDispatch(int type, bool clientDisables) {
    Intel<VoodooGPIOCannonLakeLP> d;
    CHECK(d.gpio->setInterruptTypeForPin(3, type) == 0);
    Probe p = {&d.ie(3), 0, nullptr, d.gpio, 3};
    if (clientDisables)
        p.inside = [](Probe* q) { static_cast<VoodooGPIOCannonLakeLP*>(q->gpio)->disableInterrupt(q->pin); };
    CHECK(d.gpio->registerInterrupt(3, d.gpio, probing, &p) == 0);
    CHECK(d.gpio->enableInterrupt(3) == 0);
    intel_community* c = &d.gpio->communities[0];
    *d.reg(c, c->is_offset) = 1u << 3;
    d.gpio->dispatchIRQ(d.gpio, nullptr, 0);
    const bool level = type == IRQ_TYPE_LEVEL_LOW;
    CHECK(!!(p.seen & (1u << 3)) == !level);
    CHECK(!!(d.ie(3) & (1u << 3)) == !clientDisables);
}

static void intelMasksUnownedInterrupt() {
    Intel<VoodooGPIOCannonLakeLP> d;
    int n = 0;
    CHECK(d.arm(3, IRQ_TYPE_EDGE_FALLING, &n));
    intel_community* c = &d.gpio->communities[0];
    d.ie(3) |= 1u << 5;
    *d.reg(c, c->is_offset) = 1u << 5;
    d.gpio->dispatchIRQ(d.gpio, nullptr, 0);
    CHECK(n == 0);
    CHECK(d.ie(3) == (1u << 3));
}

// A pad the firmware routed to the IOxAPIC is restored although no client registered it
static void intelRestoresDirectIrqPad() {
    Intel<VoodooGPIOCannonLakeLP> d;
    const uint32_t direct = (1u << 20) | (1u << 23) | (1u << 8);
    *d.padcfg(4) = direct;
    d.sleepWake(4, 0x100);
    CHECK(*d.padcfg(4) == direct);
}

static void intelThreeBitPadOwn() {
    Intel<VoodooGPIOCannonLakeLP> d;
    intel_community* c = &d.gpio->communities[0];
    c->features |= PINCTRL_FEATURE_3BIT_PAD_OWN;
    CHECK(d.gpio->intel_pad_owned_by_host(3));
    *d.reg(c, c->padown_offset + 3 * 4) = 1;
    CHECK(!d.gpio->intel_pad_owned_by_host(3));
}

static void amdLevelCallback() {
    for (int disables = 0; disables < 2; disables++) {
        AMD d;
        CHECK(d.gpio->setInterruptTypeForPin(9, IRQ_TYPE_LEVEL_LOW) == 0);
        Probe p = {&d.pin(9), 0, nullptr, d.gpio, 9};
        if (disables)
            p.inside = [](Probe* q) { static_cast<VoodooGPIOAMD*>(q->gpio)->disableInterrupt(q->pin); };
        CHECK(d.gpio->registerInterrupt(9, d.gpio, probing, &p) == 0);
        CHECK(d.gpio->enableInterrupt(9) == 0);
        d.fire(9);
        CHECK(!(p.seen & MASK));
        CHECK(!!(d.pin(9) & MASK) == !disables);
    }
}

// A client that unregisters from its own handler: the pin is then nobody's and gets masked
static void amdUnregisterInHandler() {
    AMD d;
    CHECK(d.gpio->setInterruptTypeForPin(9, IRQ_TYPE_LEVEL_LOW) == 0);
    Probe p = {&d.pin(9), 0, nullptr, d.gpio, 9};
    p.inside = [](Probe* q) { static_cast<VoodooGPIOAMD*>(q->gpio)->unregisterInterrupt(q->pin); };
    CHECK(d.gpio->registerInterrupt(9, d.gpio, probing, &p) == 0);
    CHECK(d.gpio->enableInterrupt(9) == 0);
    d.fire(9);
    CHECK(!(d.pin(9) & (ENABLE | MASK)));
    CHECK(!d.nub.lineRegistered);
    CHECK(d.gpio->enableInterrupt(9) != 0);
}

// Suspend masks pins that are not wake sources and drops debounce; pins nobody uses are left alone
static void amdSleepMasks() {
    AMD d;
    int n = 0;
    d.pin(9) = 0xa5;
    CHECK(d.arm(9, IRQ_TYPE_LEVEL_LOW, &n));
    d.gpio->setPowerState(0, d.gpio);
    CHECK(!(d.pin(9) & MASK));
    CHECK(!(d.pin(9) & (3u << 5)));
    d.pin(30) = 0x1234;
    d.gpio->setPowerState(1, d.gpio);
    CHECK(d.pin(9) & MASK);
    CHECK((d.pin(9) & 0xff) == 0xa5);
    CHECK(d.pin(30) == 0x1234);
}

// Enabling while asleep is only recorded: the pin stays masked until wake
static void amdEnableWhileAsleep() {
    AMD d; int n = 0;
    CHECK(d.arm(9, IRQ_TYPE_LEVEL_LOW, &n));
    CHECK(d.gpio->disableInterrupt(9) == 0);
    d.gpio->setPowerState(0, d.gpio);
    CHECK(d.gpio->enableInterrupt(9) == 0);
    CHECK(!(d.pin(9) & (ENABLE | MASK)));
    d.gpio->setPowerState(1, d.gpio);
    CHECK((d.pin(9) & (ENABLE | MASK)) == (ENABLE | MASK));
}

// A pin first claimed while asleep gets its own register back on wake, not whatever saved_regs held
static void amdRegisterWhileAsleep() {
    AMD d; int n = 0;
    d.pin(9) = FIRMWARE;
    d.gpio->setPowerState(0, d.gpio);
    CHECK(d.gpio->registerInterrupt(9, d.gpio, handler, &n) == 0);
    d.gpio->setPowerState(1, d.gpio);
    CHECK(d.pin(9) == FIRMWARE);
}

static void amdSleepTwice() {
    AMD d; int n = 0;
    d.pin(9) = FIRMWARE;
    CHECK(d.arm(9, IRQ_TYPE_LEVEL_LOW, &n));
    d.gpio->setPowerState(0, d.gpio);
    d.gpio->setPowerState(0, d.gpio);
    d.gpio->setPowerState(1, d.gpio);
    CHECK((d.pin(9) & 0xff) == FIRMWARE);
    CHECK(d.pin(9) & MASK);
}

// The address of "pin 63" is WAKE_INT_MASTER_REG
static void amdMasterRegisterIsNoPin() {
    AMD d; int n = 0;
    CHECK(d.gpio->setInterruptTypeForPin(63, IRQ_TYPE_LEVEL_LOW) != 0);
    CHECK(d.gpio->registerInterrupt(63, d.gpio, handler, &n) != 0);
    d.reg(0xfc) |= MASK;
    d.fire(60);
    CHECK(d.reg(0xfc) & MASK);
}

static void amdDisableUnclaimed() {
    AMD d;
    d.pin(20) = ENABLE | MASK;
    CHECK(d.gpio->disableInterrupt(20) != 0);
    CHECK(d.pin(20) == (ENABLE | MASK));
}

// As pinctrl-amd: without _AEI the firmware's S4 wake bits are left to it
static void amdKeepsS4WakeWithoutAEI() {
    const uint32_t S3 = 1u << 14, S4 = 1u << 15;
    for (int aei = 0; aei < 2; aei++) {
        IOACPIPlatformDevice nub;
        nub.hasAEI = aei;
        nub.bars[0].assign(0x400, 0);
        nub.bars[0][5] = S3 | S4;
        auto* g = new VoodooGPIOAMD;
        g->init(nullptr);
        CHECK(g->start(&nub));
        CHECK(nub.bars[0][5] == (aei ? 0 : S4));
        g->stop(&nub);
        g->release();
    }
}

// Every AMD register write of a whole session, in order: a change of structure must not change any of them
static std::vector<std::pair<uint32_t, uint32_t>> writes;
static uintptr_t traceBase;
static void record(uint32_t value, uintptr_t addr) { writes.push_back({(uint32_t)(addr - traceBase), value}); }

static const uint32_t amdGolden[][2] = {
    {0x0, 0xa5},
    {0x4, 0xa5},
    {0x8, 0xa5},
    {0xc, 0xa5},
    {0x10, 0xa5},
    {0x14, 0xa5},
    {0x18, 0xa5},
    {0x1c, 0xa5},
    {0x20, 0xa5},
    {0x24, 0xa5},
    {0x28, 0xa5},
    {0x2c, 0xa5},
    {0x30, 0xa5},
    {0x34, 0xa5},
    {0x38, 0xa5},
    {0x3c, 0xa5},
    {0x40, 0xa5},
    {0x44, 0xa5},
    {0x48, 0xa5},
    {0x4c, 0xa5},
    {0x50, 0x18a5},
    {0x54, 0xa5},
    {0x58, 0xa5},
    {0x5c, 0xa5},
    {0x60, 0xa5},
    {0x64, 0xa5},
    {0x68, 0xa5},
    {0x6c, 0xa5},
    {0x70, 0xa5},
    {0x74, 0xa5},
    {0x78, 0xa5},
    {0x7c, 0xa5},
    {0x80, 0xa5},
    {0x84, 0xa5},
    {0x88, 0xa5},
    {0x8c, 0xa5},
    {0x90, 0xa5},
    {0x94, 0xa5},
    {0x98, 0xa5},
    {0x9c, 0xa5},
    {0xa0, 0xa5},
    {0xa4, 0xa5},
    {0xa8, 0xa5},
    {0xac, 0xa5},
    {0xb0, 0xa5},
    {0xb4, 0xa5},
    {0xb8, 0xa5},
    {0xbc, 0xa5},
    {0xc0, 0xa5},
    {0xc4, 0xa5},
    {0xc8, 0xa5},
    {0xcc, 0xa5},
    {0xd0, 0xa5},
    {0xd4, 0xa5},
    {0xd8, 0xa5},
    {0xdc, 0xa5},
    {0xe0, 0xa5},
    {0xe4, 0xa5},
    {0xe8, 0xa5},
    {0xec, 0xa5},
    {0xf0, 0xa5},
    {0xf4, 0xa5},
    {0xf8, 0xa5},
    {0x100, 0xa5},
    {0x104, 0xa5},
    {0x108, 0xa5},
    {0x10c, 0xa5},
    {0x110, 0xa5},
    {0x114, 0xa5},
    {0x118, 0xa5},
    {0x11c, 0xa5},
    {0x120, 0xa5},
    {0x124, 0xa5},
    {0x128, 0xa5},
    {0x12c, 0xa5},
    {0x130, 0xa5},
    {0x134, 0xa5},
    {0x138, 0xa5},
    {0x13c, 0xa5},
    {0x140, 0xa5},
    {0x144, 0xa5},
    {0x148, 0xa5},
    {0x14c, 0xa5},
    {0x150, 0xa5},
    {0x154, 0xa5},
    {0x158, 0xa5},
    {0x15c, 0xa5},
    {0x160, 0xa5},
    {0x164, 0xa5},
    {0x168, 0xa5},
    {0x16c, 0xa5},
    {0x170, 0xa5},
    {0x174, 0xa5},
    {0x178, 0xa5},
    {0x17c, 0xa5},
    {0x180, 0xa5},
    {0x184, 0xa5},
    {0x188, 0xa5},
    {0x18c, 0xa5},
    {0x190, 0xa5},
    {0x194, 0xa5},
    {0x198, 0xa5},
    {0x19c, 0xa5},
    {0x1a0, 0xa5},
    {0x1a4, 0xa5},
    {0x1a8, 0xa5},
    {0x1ac, 0xa5},
    {0x1b0, 0xa5},
    {0x1b4, 0xa5},
    {0x1b8, 0xa5},
    {0x1bc, 0xa5},
    {0x1c0, 0xa5},
    {0x1c4, 0xa5},
    {0x1c8, 0xa5},
    {0x1cc, 0xa5},
    {0x1d0, 0xa5},
    {0x1d4, 0xa5},
    {0x1d8, 0xa5},
    {0x1dc, 0xa5},
    {0x1e0, 0xa5},
    {0x1e4, 0xa5},
    {0x1e8, 0xa5},
    {0x1ec, 0xa5},
    {0x1f0, 0xa5},
    {0x1f4, 0xa5},
    {0x1f8, 0xa5},
    {0x1fc, 0xa5},
    {0x200, 0xa5},
    {0x204, 0xa5},
    {0x208, 0xa5},
    {0x20c, 0xa5},
    {0x210, 0xa5},
    {0x214, 0xa5},
    {0x218, 0xa5},
    {0x21c, 0xa5},
    {0x220, 0xa5},
    {0x224, 0xa5},
    {0x228, 0xa5},
    {0x22c, 0xa5},
    {0x230, 0xa5},
    {0x234, 0xa5},
    {0x238, 0xa5},
    {0x23c, 0xa5},
    {0x240, 0xa5},
    {0x244, 0xa5},
    {0x248, 0xa5},
    {0x24c, 0xa5},
    {0x250, 0xa5},
    {0x254, 0xa5},
    {0x258, 0xa5},
    {0x25c, 0xa5},
    {0x260, 0xa5},
    {0x264, 0xa5},
    {0x268, 0xa5},
    {0x26c, 0xa5},
    {0x270, 0xa5},
    {0x274, 0xa5},
    {0x278, 0xa5},
    {0x27c, 0xa5},
    {0x280, 0xa5},
    {0x284, 0xa5},
    {0x288, 0xa5},
    {0x28c, 0xa5},
    {0x290, 0xa5},
    {0x294, 0xa5},
    {0x298, 0xa5},
    {0x29c, 0xa5},
    {0x2a0, 0xa5},
    {0x2a4, 0xa5},
    {0x2a8, 0xa5},
    {0x2ac, 0xa5},
    {0x2b0, 0xa5},
    {0x2b4, 0xa5},
    {0x2b8, 0xa5},
    {0x2bc, 0xa5},
    {0x2c0, 0xa5},
    {0x2c4, 0xa5},
    {0x2c8, 0xa5},
    {0x2cc, 0xa5},
    {0x2d0, 0xa5},
    {0x2d4, 0xa5},
    {0x2d8, 0xa5},
    {0x2dc, 0xa5},
    {0x24, 0x10000ba5},
    {0x24, 0x100003a5},
    {0x24, 0x10001ba5},
    {0x30, 0x10000ca5},
    {0x30, 0x100004a5},
    {0x30, 0x10001ca5},
    {0x78, 0x100009a5},
    {0x78, 0x100001a5},
    {0x78, 0x100019a5},
    {0x7c, 0x100008a5},
    {0x7c, 0x100000a5},
    {0x7c, 0x100018a5},
    {0x2dc, 0x10000aa5},
    {0x2dc, 0x100002a5},
    {0x2dc, 0x10001aa5},
    {0x24, 0x10000ba5},
    {0x24, 0x10001ba5},
    {0x24, 0x10001ba5},
    {0xfc, 0x20000000},
    {0x30, 0x10001ca5},
    {0xfc, 0x20000000},
    {0x78, 0x100009a5},
    {0x78, 0x100019a5},
    {0x78, 0x100019a5},
    {0x7c, 0x100018a5},
    {0xfc, 0x20000000},
    {0x78, 0x100009a5},
    {0x78, 0x100019a5},
    {0x78, 0x100019a5},
    {0x7c, 0x100018a5},
    {0xfc, 0x20000000},
    {0x2dc, 0x10001aa5},
    {0xfc, 0x20000000},
    {0x50, 0x100008a5},
    {0xfc, 0x20000000},
    {0x24, 0x100003a5},
    {0x24, 0x10001ba5},
    {0xfc, 0x20000000},
    {0x24, 0x10000b85},
    {0x30, 0x10000c85},
    {0x78, 0x10000985},
    {0x7c, 0x10000885},
    {0x2dc, 0x10000a85},
    {0x24, 0x10001ba5},
    {0x30, 0x10001ca5},
    {0x78, 0x100019a5},
    {0x7c, 0x100018a5},
    {0x2dc, 0x10001aa5},
    {0x24, 0x100003a5},
    {0x30, 0x100004a5},
    {0x78, 0x100001a5},
    {0x7c, 0x100000a5},
    {0x2dc, 0x100002a5},};

static void amdWriteTrace() {
    IOService nub;
    nub.bars[0].assign(0x400, 0);
    traceBase = (uintptr_t)nub.bars[0].data();
    uint32_t* r = nub.bars[0].data();
    for (int p = 0; p < 184; p++)
        r[p] = 0xe0a5;  // debounce and wake bits set by the firmware
    r[20] |= (1u << 12) | (1u << 11);
    r[0xfc / 4] = 1u << 29;
    writes.clear();
    mockOnWrite = record;

    auto* g = new VoodooGPIOAMD;
    g->init(nullptr);
    CHECK(g->start(&nub));
    int n = 0;
    const int pins[] = {9, 12, 30, 31, 183};
    const int types[] = {IRQ_TYPE_LEVEL_LOW, IRQ_TYPE_EDGE_BOTH, IRQ_TYPE_LEVEL_HIGH, IRQ_TYPE_EDGE_RISING, IRQ_TYPE_EDGE_FALLING};
    for (int i = 0; i < 5; i++) {
        CHECK(g->setInterruptTypeForPin(pins[i], types[i]) == 0);
        CHECK(g->registerInterrupt(pins[i], g, handler, &n) == 0);
        CHECK(g->enableInterrupt(pins[i]) == 0);
    }
    auto fire = [&](int p) {
        r[p] |= (1u << 28) | (1u << 12);
        r[(p / 4 >= 32 ? 0x2fc : 0x2f8) / 4] = 1u << (p / 4 % 32);
        g->InterruptOccurred(nullptr, &nub, 0);
        r[0x2f8 / 4] = r[0x2fc / 4] = 0;
    };
    for (int p : pins)
        fire(p);
    fire(20);
    CHECK(n == 7);  // the mock keeps status bits, so a status group also services the neighbours of the fired pin
    CHECK(g->disableInterrupt(9) == 0);
    r[0xfc / 4] = 0;
    CHECK(g->enableInterrupt(9) == 0);
    g->setPowerState(0, g);
    g->setPowerState(1, g);
    CHECK(g->unregisterInterrupt(9) == 0);
    CHECK(g->unregisterInterrupt(12) == 0);
    g->stop(&nub);
    g->release();
    mockOnWrite = nullptr;

    if (getenv("PRINT_TRACE"))
        for (auto& w : writes)
            printf("TRACE    {0x%x, 0x%x},\n", w.first, w.second);
    const size_t expected = sizeof(amdGolden) / sizeof(amdGolden[0]);
    CHECK(writes.size() == expected);
    for (size_t i = 0; i < writes.size() && i < expected; i++)
        CHECK(writes[i].first == amdGolden[i][0] && writes[i].second == amdGolden[i][1]);
}

// What the client asked for while asleep holds after wake
static void amdEnableStateAcrossSleep() {
    AMD d;
    int n = 0;
    CHECK(d.arm(9, IRQ_TYPE_LEVEL_LOW, &n));
    CHECK(d.arm(12, IRQ_TYPE_LEVEL_LOW, &n));
    CHECK(d.gpio->disableInterrupt(12) == 0);
    d.gpio->setPowerState(0, d.gpio);
    CHECK(d.gpio->disableInterrupt(9) == 0);
    CHECK(d.gpio->enableInterrupt(12) == 0);
    d.gpio->setPowerState(1, d.gpio);
    CHECK(!(d.pin(9) & (ENABLE | MASK)));
    CHECK((d.pin(12) & (ENABLE | MASK)) == (ENABLE | MASK));
}

/*
 * Every register write and result of the Intel driver over random register contents, hashed: all platforms, the
 * three register layouts (REVID), every GPIO number through setup, dispatch, sleep, a firmware that rewrites the
 * pads, wake and teardown. The hashes are those of the driver before its calculations moved to Rust.
 */
static uint64_t traceHash;
static std::map<int, std::vector<uint32_t>>* traceBars;
static void hashValue(uint64_t v) { traceHash = (traceHash ^ v) * 0x100000001b3ULL; }
static void hashWrite(uint32_t value, uintptr_t addr) {
    for (auto& [i, bar] : *traceBars) {
        const uintptr_t base = (uintptr_t)bar.data();
        if (addr >= base && addr < base + bar.size() * 4) {
            hashValue(((uint64_t)i << 56) | ((uint64_t)(addr - base) << 32) | value);
            return;
        }
    }
    CHECK(!"write outside the registers");
}

template <class D> uint64_t intelTrace() {
    traceHash = 0xcbf29ce484222325ULL;
    uint32_t seed = 2463534242u;
    auto rnd = [&]() { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed; };
    const uint32_t revisions[] = {0, 0x92u << 16, 0x110u << 16};
    const int types[] = {IRQ_TYPE_LEVEL_LOW, IRQ_TYPE_EDGE_BOTH, IRQ_TYPE_LEVEL_HIGH, IRQ_TYPE_EDGE_RISING, IRQ_TYPE_EDGE_FALLING};
    for (int round = 0; round < 12; round++) {
        IOService nub;
        auto scramble = [&](uint32_t revision) {
            for (int i = 0; i < 5; i++) {
                // half of the bits clear more often than not, so that pads are also owned and unlocked
                for (auto& word : nub.bars[i])
                    word = round % 2 ? rnd() & rnd() & rnd() : rnd();
                nub.bars[i][0] = revision;
                nub.bars[i][0x00c / 4] = 0x1000;  // PADBAR
            }
        };
        for (int i = 0; i < 5; i++)
            nub.bars[i].assign(0x1000, 0);
        scramble(revisions[round % 3]);
        traceBars = &nub.bars;
        mockOnWrite = hashWrite;
        D* g = new D;
        g->init(nullptr);
        CHECK(g->start(&nub));
        int n = 0;
        for (int gpio = 0; gpio < 520; gpio += 1 + round / 4) {
            hashValue(g->setInterruptTypeForPin(gpio, types[gpio % 5]));
            hashValue(g->registerInterrupt(gpio, g, handler, &n));
            hashValue(g->enableInterrupt(gpio));
            OSSymbol query{kVoodooGPIOQueryPinIRQType};
            UInt32 state = 99;
            hashValue(g->callPlatformFunction(&query, true, (void*)(uintptr_t)gpio, (void*)(uintptr_t)types[(gpio + 1) % 5], &state, nullptr));
            hashValue(state);
        }
        for (int i = 0; i < 5; i++)
            for (unsigned off = 0x100 / 4; off < 0x300 / 4; off++)
                nub.bars[i][off] |= rnd();
        g->dispatchIRQ(g, nullptr, 0);
        hashValue(n);
        g->setPowerState(0, g);
        scramble(revisions[round % 3]);
        g->setPowerState(1, g);
        for (int gpio = 0; gpio < 520; gpio += 3) {
            hashValue(g->disableInterrupt(gpio));
            hashValue(g->unregisterInterrupt(gpio));
        }
        g->stop(&nub);
        g->release();
        mockOnWrite = nullptr;
    }
    return traceHash;
}

/* The same over the AMD registers: every pin, every type, interrupts, sleep and wake */
static uint64_t amdTrace() {
    traceHash = 0xcbf29ce484222325ULL;
    uint32_t seed = 88675123u;
    auto rnd = [&]() { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed; };
    const int types[] = {IRQ_TYPE_LEVEL_LOW, IRQ_TYPE_EDGE_BOTH, IRQ_TYPE_LEVEL_HIGH, IRQ_TYPE_EDGE_RISING,
                         IRQ_TYPE_EDGE_FALLING, IRQ_TYPE_NONE, 5};
    for (int round = 0; round < 12; round++) {
        IOService nub;
        nub.bars[0].assign(0x400, 0);
        auto scramble = [&]() {
            for (auto& word : nub.bars[0])
                word = round % 2 ? rnd() & rnd() : rnd() | rnd();
        };
        scramble();
        traceBars = &nub.bars;
        mockOnWrite = hashWrite;
        auto* g = new VoodooGPIOAMD;
        g->init(nullptr);
        CHECK(g->start(&nub));
        int n = 0;
        for (int pin = -1; pin < 186; pin += 1 + round / 4) {
            hashValue(g->setInterruptTypeForPin(pin, types[rnd() % 7]));
            hashValue(g->registerInterrupt(pin, g, handler, &n));
            hashValue(g->enableInterrupt(pin));
            if (rnd() % 4 == 0)
                hashValue(g->disableInterrupt(pin));
        }
        for (int i = 0; i < 4; i++) {
            scramble();
            g->InterruptOccurred(nullptr, &nub, 0);
            hashValue(n);
        }
        g->setPowerState(0, g);
        scramble();
        for (int pin = 0; pin < 186; pin += 5)
            hashValue(g->enableInterrupt(pin));
        g->setPowerState(1, g);
        for (int pin = 0; pin < 186; pin += 3)
            hashValue(g->unregisterInterrupt(pin));
        g->stop(&nub);
        g->release();
        mockOnWrite = nullptr;
    }
    return traceHash;
}

static void writeTraces() {
    struct { const char* name; uint64_t hash, expected; } traces[] = {
#define T(c, expected) {#c, intelTrace<c>(), expected}
        T(VoodooGPIOSunrisePointLP, 0x5bae17feddc950e7ULL), T(VoodooGPIOSunrisePointH, 0x345051c79d19d798ULL), T(VoodooGPIOCannonLakeLP, 0xae229fde85f58924ULL),
        T(VoodooGPIOCannonLakeH, 0xc2cba86b6bf0bcd0ULL), T(VoodooGPIOIceLakeLP, 0x11fcf88822bba0faULL), T(VoodooGPIOTigerLakeLP, 0xf8297bb42a9d13d3ULL),
        T(VoodooGPIOTigerLakeH, 0x63cbeca5124c294eULL), T(VoodooGPIOAlderLakeN, 0xc753a260cb4089b7ULL), T(VoodooGPIOAlderLakeS, 0x4eced77db707eabfULL),
#undef T
        {"VoodooGPIOAMD", amdTrace(), 0x4b0473b69ff647baULL},
    };
    for (auto& t : traces) {
        if (getenv("PRINT_TRACE"))
            printf("TRACE %s 0x%llxULL\n", t.name, (unsigned long long)t.hash);
        CHECK(t.hash == t.expected);
    }
}

int main() {
#define P(c) platform<c>(#c); restart<c>()
    P(VoodooGPIOSunrisePointLP); P(VoodooGPIOSunrisePointH); P(VoodooGPIOCannonLakeLP); P(VoodooGPIOCannonLakeH);
    P(VoodooGPIOIceLakeLP); P(VoodooGPIOTigerLakeLP); P(VoodooGPIOTigerLakeH); P(VoodooGPIOAlderLakeN);
    P(VoodooGPIOAlderLakeS);
    printf(" resume\n");
    resumeRestores<VoodooGPIOSunrisePointLP>();
    resumeRestores<VoodooGPIOCannonLakeLP>();
    printf(" intel\n");
    intelSetsUpGpioMode();
    intelDispatch(IRQ_TYPE_LEVEL_LOW, false);
    intelDispatch(IRQ_TYPE_LEVEL_LOW, true);
    intelDispatch(IRQ_TYPE_EDGE_FALLING, false);
    intelMasksUnownedInterrupt();
    intelRestoresDirectIrqPad();
    intelThreeBitPadOwn();
    writeTraces();
    maskingOnePinKeepsOthers();
    startMasksFirmwareEnables();
    sptHLayout();
    printf(" amd\n");
    amdKeepsUnrelatedBits();
    amdEdgePinStaysEnabled();
    amdSpuriousPinIsDisabled();
    amdHighestPin();
    amdInterruptType();
    amdVectorStaysOn();
    amdLevelCallback();
    amdUnregisterInHandler();
    amdSleepMasks();
    amdEnableStateAcrossSleep();
    amdLostEoiIsSent();
    amdStopWithClients();
    amdSleepWake();
    amdEnableWhileAsleep();
    amdRegisterWhileAsleep();
    amdSleepTwice();
    amdMasterRegisterIsNoPin();
    amdDisableUnclaimed();
    amdKeepsS4WakeWithoutAEI();
    amdWriteTrace();
    printf("%d checks, %d failures\n", checks, failures);
    return failures != 0;
}
