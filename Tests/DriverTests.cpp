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
    maskingOnePinKeepsOthers();
    startMasksFirmwareEnables();
    printf(" amd\n");
    amdKeepsUnrelatedBits();
    amdEdgePinStaysEnabled();
    amdSpuriousPinIsDisabled();
    amdHighestPin();
    amdInterruptType();
    amdVectorStaysOn();
    amdLevelCallback();
    amdSleepMasks();
    amdLostEoiIsSent();
    amdStopWithClients();
    amdSleepWake();
    printf("%d checks, %d failures\n", checks, failures);
    return failures != 0;
}
