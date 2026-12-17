//
//  VoodooGPIOIntel.cpp
//  VoodooGPIO
//
//  Created by CoolStar on 8/14/17.
//  Copyright © 2017 CoolStar. All rights reserved.
//  Copyright © 2023 Visual/Noot Inc/ChefKiss Inc. All rights reserved.
//

#include "VoodooGPIOIntel.hpp"

// Clients can mask a level interrupt from inside their notification. Dispatch
// on the GPIO work loop so that this operation can re-enter its gate safely.
class GPIOParentInterrupt : public IOInterruptEventSource {
    OSDeclareDefaultStructors(GPIOParentInterrupt);
public:
    bool retryMask = false;
    IOReturn setLine(bool on) {
        // Keep the level source from re-enabling itself after a last-pin mask.
        explicitDisable = !on;
        IOReturn ret = on ? provider->enableInterrupt(intIndex) : provider->disableInterrupt(intIndex);
        retryMask = !on && ret != kIOReturnSuccess;
        if (ret == kIOReturnSuccess)
            enabled = on;
        if (on && ret != kIOReturnSuccess)
            explicitDisable = true;
        return ret;
    }
    bool attachTo(IOService* driver, Action action, IOService* nub) {
        return init(driver, action, nub, 0);
    }
};
OSDefineMetaClassAndStructors(GPIOParentInterrupt, IOInterruptEventSource);

/* Offset from regs */
#define REVID               0x000
#define REVID_SHIFT         16
#define REVID_MASK          GENMASK(31, 16)

#define PADBAR              0x00c
/*
 * Default GPI_IS offset, used by most PCHs. Some move the register
 * (Alder Lake-S: 0x200) and set intel_community::is_offset instead; a
 * community that leaves is_offset at 0 falls back to this value in start().
 */
#define GPI_IS              0x100

#define PADOWN_BITS         4
#define PADOWN_SHIFT(p)     ((p) % 8 * PADOWN_BITS)
#define PADOWN_MASK(p)      (GENMASK(3, 0) << PADOWN_SHIFT(p))
#define PADOWN_GPP(p)       ((p) / 8)

/* Offset from pad_regs */
#define PADCFG0                     0x000
#define PADCFG0_RXEVCFG_SHIFT       25
#define PADCFG0_RXEVCFG_MASK        GENMASK(26, 25)
#define PADCFG0_RXEVCFG_LEVEL       0
#define PADCFG0_RXEVCFG_EDGE        1
#define PADCFG0_RXEVCFG_DISABLED    2
#define PADCFG0_RXEVCFG_EDGE_BOTH   3
#define PADCFG0_PREGFRXSEL          BIT(24)
#define PADCFG0_RXINV               BIT(23)
#define PADCFG0_GPIROUTIOXAPIC      BIT(20)
#define PADCFG0_GPIROUTSCI          BIT(19)
#define PADCFG0_GPIROUTSMI          BIT(18)
#define PADCFG0_GPIROUTNMI          BIT(17)
#define PADCFG0_PMODE_SHIFT         10
#define PADCFG0_PMODE_MASK          GENMASK(13, 10)
#define PADCFG0_GPIORXDIS           BIT(9)
#define PADCFG0_GPIOTXDIS           BIT(8)
#define PADCFG0_GPIORXSTATE         BIT(1)
#define PADCFG0_GPIOTXSTATE         BIT(0)

#define PADCFG0_PMODE_GPIO          0

#define PADCFG1                     0x004
#define PADCFG1_TERM_UP             BIT(13)
#define PADCFG1_TERM_SHIFT          10
#define PADCFG1_TERM_MASK           GENMASK(12, 10)
#define PADCFG1_TERM_20K            4
#define PADCFG1_TERM_2K             3
#define PADCFG1_TERM_5K             2
#define PADCFG1_TERM_1K             1

#define PADCFG2                     0x008
#define PADCFG2_DEBEN               BIT(0)
#define PADCFG2_DEBOUNCE_SHIFT      1
#define PADCFG2_DEBOUNCE_MASK       GENMASK(4, 1)

#define DEBOUNCE_PERIOD             31250 /* ns */

#define pin_to_padno(c, p)      ((p) - (c)->pin_base)
#define padgroup_offset(g, p)   ((p) - (g)->base)

OSDefineMetaClassAndStructors(VoodooGPIOIntel, VoodooGPIO);

struct intel_community *VoodooGPIOIntel::intel_get_community(unsigned pin) {
    struct intel_community *community;
    for (int i = 0; i < ncommunities; i++) {
        community = &communities[i];
        if (pin >= community->pin_base && pin < community->pin_base + community->npins)
            return community;
    }

    TryLog("%s::Failed to find community for pin %u", getName(), pin);
    return NULL;
}

struct intel_padgroup *VoodooGPIOIntel::intel_community_get_padgroup(struct intel_community *community, unsigned pin) {
    for (int i = 0; i < community->ngpps; i++) {
        struct intel_padgroup *padgrp = &community->gpps[i];
        if (pin >= padgrp->base && pin < padgrp->base + padgrp->size)
            return padgrp;
    }

    TryLog("%s::Failed to find padgroup for pin %u", getName(), pin);
    return NULL;
}

IOVirtualAddress VoodooGPIOIntel::intel_get_padcfg(unsigned pin, unsigned reg) {
    struct intel_community *community;
    unsigned padno;
    size_t nregs;

    community = intel_get_community(pin);
    if (!community)
        return 0;

    padno = pin_to_padno(community, pin);
    nregs = (community->features & PINCTRL_FEATURE_DEBOUNCE) ? 4 : 2;

    if (reg >= nregs * 4)
        return 0;

    return community->pad_regs + reg + padno * nregs * 4;
}

bool VoodooGPIOIntel::intel_pad_owned_by_host(unsigned pin) {
    struct intel_community *community;
    struct intel_padgroup *padgrp;
    unsigned gpp, offset, gpp_offset;
    IOVirtualAddress padown;

    community = intel_get_community(pin);
    if (!community)
        return false;
    if (!community->padown_offset)
        return true;

    /* New HW generations have extended PAD_OWN registers */
    if (community->features & PINCTRL_FEATURE_3BIT_PAD_OWN)
        return !(readl(community->regs + community->padown_offset + pin_to_padno(community, pin) * 4) & 7);

    padgrp = intel_community_get_padgroup(community, pin);
    if (!padgrp)
        return false;

    gpp_offset = padgroup_offset(padgrp, pin);
    gpp = PADOWN_GPP(gpp_offset);

    offset = community->padown_offset + padgrp->padown_num * 4 + gpp * 4;
    padown = community->regs + offset;

    return !(readl(padown) & PADOWN_MASK(gpp_offset));
}

bool VoodooGPIOIntel::intel_pad_acpi_mode(unsigned pin) {
    struct intel_community *community;
    struct intel_padgroup *padgrp;
    unsigned offset, gpp_offset;
    IOVirtualAddress hostown;

    community = intel_get_community(pin);
    if (!community)
        return true;
    if (!community->hostown_offset)
        return false;

    padgrp = intel_community_get_padgroup(community, pin);
    if (!padgrp)
        return true;

    gpp_offset = padgroup_offset(padgrp, pin);
    offset = community->hostown_offset + padgrp->reg_num * 4;
    hostown = community->regs + offset;

    UInt32 hostownval = readl(hostown);
    if ((hostownval & BIT(gpp_offset)) == 0) {
        IOLog("%s::Pin owned by ACPI...Attempting to take ownership\n", getName());

        hostownval |= BIT(gpp_offset);
        writel(hostownval, hostown);
    } else {
        return false;
    }

    // Second read to double check we actually got ownership
    return !(readl(hostown) & BIT(gpp_offset));
}

/**
 * enum - Locking variants of the pad configuration.
 *
 * @PAD_UNLOCKED:    Pad is fully controlled by the configuration registers
 * @PAD_LOCKED:      Pad configuration registers, except TX state, are locked
 * @PAD_LOCKED_TX:   Pad configuration TX state is locked
 * @PAD_LOCKED_FULL: Pad configuration registers are locked completely
 *
 * Locking is considered as read-only mode for corresponding registers and
 * their respective fields. That said, TX state bit is locked separately from
 * the main locking scheme.
 */
enum {
   PAD_UNLOCKED    = 0,
   PAD_LOCKED      = 1,
   PAD_LOCKED_TX   = 2,
   PAD_LOCKED_FULL = PAD_LOCKED | PAD_LOCKED_TX,
};

int VoodooGPIOIntel::intel_pad_locked(unsigned int pin) {
    struct intel_community *community;
    struct intel_padgroup *padgrp;
    unsigned offset, gpp_offset;
    UInt32 value;
    int ret = PAD_UNLOCKED;

    community = intel_get_community(pin);
    if (!community)
        return PAD_LOCKED_FULL;
    if (!community->padcfglock_offset)
        return PAD_UNLOCKED;

    padgrp = intel_community_get_padgroup(community, pin);
    if (!padgrp)
        return PAD_LOCKED_FULL;

    gpp_offset = padgroup_offset(padgrp, pin);

    /*
     * If PADCFGLOCK and PADCFGLOCKTX bits are both clear for this pad,
     * the pad is considered unlocked. Any other case means that it is
     * either fully or partially locked.
     */
    offset = community->padcfglock_offset + 0 + padgrp->reg_num * 8;
    value = readl(community->regs + offset);
    if (value & BIT(gpp_offset))
        ret |= PAD_LOCKED;

    offset = community->padcfglock_offset + 4 + padgrp->reg_num * 8;
    value = readl(community->regs + offset);
    if (value & BIT(gpp_offset))
        ret |= PAD_LOCKED_TX;

    return ret;
}

bool VoodooGPIOIntel::intel_pad_is_unlocked(unsigned int pin) {
   return (intel_pad_locked(pin) & PAD_LOCKED) == PAD_UNLOCKED;
}

/**
 * Translate GPIO offset to hardware pin (They are not always the same).
 * Putting appropriate community and padgroup in the variables.
 *
 * @param offset GPIO pin number.
 * @param community Matching community for hardware pin number.
 * @param padgrp Matching padgroup for hardware pin number.
 * @return Hardware GPIO pin number. -1 if not found.
 */
SInt32 VoodooGPIOIntel::intel_gpio_to_pin(UInt32 offset,
                                     struct intel_community **community,
                                     struct intel_padgroup **padgrp) {
    int i;
    for (i = 0; i < ncommunities; i++) {
        struct intel_community *comm = &communities[i];
        int j;
        for (j = 0; j < comm->ngpps; j++) {
            struct intel_padgroup *pgrp = &comm->gpps[j];
            if (pgrp->gpio_base < 0)
                continue;

            if (offset >= pgrp->gpio_base &&
                offset < pgrp->gpio_base + pgrp->size) {
                int pin;

                pin = pgrp->base + offset - pgrp->gpio_base;
                if (community)
                    *community = comm;
                if (padgrp)
                    *padgrp = pgrp;
                return pin;
            }
        }
    }

    TryLog("%s::Failed getting hardware pin for GPIO pin %u", getName(), offset);
    return -1;
}

/**
 * @param pin Hardware GPIO pin number to mask.
 * @param mask Whether to mask or unmask.
 */
void VoodooGPIOIntel::intel_gpio_irq_mask_unmask(unsigned pin, bool mask) {
    struct intel_community *community = intel_get_community(pin);
    if (community) {
        struct intel_padgroup *padgrp = intel_community_get_padgroup(community, pin);
        if (!padgrp)
            return;

        unsigned gpp, gpp_offset;
        IOVirtualAddress reg, is;
        UInt32 value;

        gpp = padgrp->reg_num;
        gpp_offset = padgroup_offset(padgrp, pin);

        reg = community->regs + community->ie_offset + gpp * 4;
        is = community->regs + community->is_offset + gpp * 4;

        /* Clear interrupt status first to avoid unexpected interrupt */
        writel(static_cast<UInt32>(BIT(gpp_offset)), is);

        value = readl(reg);
        if (mask)
            value &= ~BIT(gpp_offset);
        else
            value |= BIT(gpp_offset);
        writel(value, reg);
    }
}

/**
 * @param pin Hardware GPIO pin number to set its type.
 * @param type Type to set.
 */
/* RXEVCFG and RXINV for @type, as intel_gpio_irq_type() in pinctrl-intel chooses them */
static UInt32 intel_gpio_irq_type_bits(unsigned type) {
    UInt32 rxevcfg = PADCFG0_RXEVCFG_DISABLED;
    if ((type & IRQ_TYPE_EDGE_BOTH) == IRQ_TYPE_EDGE_BOTH)
        rxevcfg = PADCFG0_RXEVCFG_EDGE_BOTH;
    else if (type & (IRQ_TYPE_EDGE_FALLING | IRQ_TYPE_EDGE_RISING))
        rxevcfg = PADCFG0_RXEVCFG_EDGE;
    else if (type & IRQ_TYPE_LEVEL_MASK)
        rxevcfg = PADCFG0_RXEVCFG_LEVEL;

    const bool invert = type == IRQ_TYPE_EDGE_FALLING || type == IRQ_TYPE_LEVEL_LOW;
    return (rxevcfg << PADCFG0_RXEVCFG_SHIFT) | (invert ? PADCFG0_RXINV : 0);
}

/* The bits an interrupt cannot work without: they are checked after writing them */
#define PADCFG0_IRQ_TYPE_MASK (PADCFG0_RXEVCFG_MASK | PADCFG0_RXINV | PADCFG0_PMODE_MASK | PADCFG0_GPIORXDIS)

bool VoodooGPIOIntel::intel_gpio_irq_set_type(unsigned pin, unsigned type) {
    const auto reg = intel_get_padcfg(pin, PADCFG0);
    if (!reg || !intel_pad_owned_by_host(pin) || intel_pad_acpi_mode(pin)) {
        IOLog("%s::GPIO %u: host ownership unavailable\n", getName(), pin);
        return false;
    }
    const UInt32 before = readl(reg);
    const UInt32 expected = intel_gpio_irq_type_bits(type);

    // GPIO mode, input only, not routed to IOxAPIC, SCI, SMI or NMI (intel_gpio_set_gpio_mode())
    UInt32 value = before & ~(PADCFG0_IRQ_TYPE_MASK | PADCFG0_GPIROUTIOXAPIC | PADCFG0_GPIROUTSCI |
                              PADCFG0_GPIROUTSMI | PADCFG0_GPIROUTNMI);
    value |= (PADCFG0_PMODE_GPIO << PADCFG0_PMODE_SHIFT) | PADCFG0_GPIOTXDIS | expected;
    if (value == before)
        return true;
    writel(value, reg);
    if ((readl(reg) & PADCFG0_IRQ_TYPE_MASK) == expected)
        return true;
    IOLog("%s::GPIO %u: IRQ type %#x rejected (lock %d)\n", getName(), pin, type, intel_pad_locked(pin));
    return false;
}

bool VoodooGPIOIntel::intel_pinctrl_add_padgroups(intel_community *community) {
    struct intel_padgroup *gpps;
    unsigned padown_num = 0;
    size_t ngpps;
    // Pins of this community not yet given to a group (npins is the whole controller's count)
    size_t remaining = community->npins;

    if (community->gpps)
        ngpps = community->ngpps;
    else
        ngpps = DIV_ROUND_UP(community->npins, community->gpp_size);

    gpps = IONew(intel_padgroup, ngpps);

    for (int i = 0; i < ngpps; i++) {
        if (community->gpps) {
            gpps[i] = community->gpps[i];
        } else {
            unsigned gpp_size = community->gpp_size;
            gpps[i].reg_num = i;
            gpps[i].base = community->pin_base + i * gpp_size;
            gpps[i].size = (UInt32)min(gpp_size, remaining);
            gpps[i].gpio_base = 0;
            remaining -= gpps[i].size;
        }

        if (gpps[i].size > 32) {
            IOLog("%s::Invalid GPP size for pad group %d\n", getName(), i);
            IODelete(gpps, intel_padgroup, ngpps);
            return false;
        }

        // Set gpio_base to base if not specified
        if (!gpps[i].gpio_base)
            gpps[i].gpio_base = gpps[i].base;

        gpps[i].padown_num = padown_num;

        /*
         * In older hardware the number of padown registers per
         * group is fixed regardless of the group size.
         */
        if (community->gpp_num_padown_regs)
            padown_num += community->gpp_num_padown_regs;
        else
            padown_num += DIV_ROUND_UP(gpps[i].size * 4, 32);
    }
    community->gpps = gpps;
    community->ngpps = ngpps;
    community->gpps_alloc = true;
    return true;
}

/*
 * The firmware may route a pad straight to the IOxAPIC ("direct IRQ"). No client registers such a pin here, but
 * some firmware restores it wrongly after sleep (https://bugzilla.kernel.org/show_bug.cgi?id=214749).
 */
static bool intel_gpio_is_direct_irq(UInt32 value) {
    return (value & PADCFG0_GPIROUTIOXAPIC) && !(value & PADCFG0_GPIORXDIS) && (value & PADCFG0_GPIOTXDIS) &&
           ((value & PADCFG0_PMODE_MASK) >> PADCFG0_PMODE_SHIFT) == PADCFG0_PMODE_GPIO;
}

static void intel_gpio_update_reg(IOVirtualAddress reg, UInt32 mask, UInt32 value) {
    const UInt32 curr = readl(reg);
    const UInt32 updated = (curr & ~mask) | (value & mask);
    if (curr != updated)
        writel(updated, reg);
}

bool VoodooGPIOIntel::intel_pinctrl_should_save(unsigned pin) {
    if (!(intel_pad_owned_by_host(pin) && intel_pad_is_unlocked(pin)))
        return false;

    struct intel_community *community = intel_get_community(pin);

    unsigned communityidx = pin - community->pin_base;

    /*
     * Only restore the pin if it is actually in use by the kernel (or
     * by userspace). It is possible that some pins are used by the
     * BIOS during resume and those are not always locked down so leave
     * them alone.
     */
    if (community->pinInterruptActionOwners[communityidx])
        return true;

    const auto padcfg = intel_get_padcfg(pin, PADCFG0);
    return padcfg && intel_gpio_is_direct_irq(readl(padcfg));
}

bool VoodooGPIOIntel::intel_pinctrl_pm_init() {
    context.pads = IONew(intel_pad_context, npins);
    if (!context.pads)
        return false;
    memset(context.pads, 0, npins * sizeof(intel_pad_context));

    context.communities = IONew(intel_community_context, ncommunities);
    if (!context.communities)
        return false;
    memset(context.communities, 0, ncommunities * sizeof(intel_community_context));

    for (int i = 0; i < ncommunities; i++) {
        intel_community *community = &communities[i];

        context.communities[i].intmask = IONew(UInt32, community->ngpps);
        context.communities[i].hostown = IONew(UInt32, community->ngpps);
        if (!context.communities[i].intmask || !context.communities[i].hostown)
            return false;
    }
    return true;
}

void VoodooGPIOIntel::intel_pinctrl_pm_release() {
    if (context.communities) {
        for (unsigned i = 0; i < ncommunities; ++i) {
            IOSafeDeleteNULL(context.communities[i].intmask, UInt32, communities[i].ngpps);
            IOSafeDeleteNULL(context.communities[i].hostown, UInt32, communities[i].ngpps);
        }
    }

    IOSafeDeleteNULL(context.communities, intel_community_context, ncommunities);

    IOSafeDeleteNULL(context.pads, intel_pad_context, npins);
}

void VoodooGPIOIntel::intel_pinctrl_suspend() {
    struct intel_pad_context *pads = context.pads;
    for (int i = 0; i < npins; i++) {
        const struct pinctrl_pin_desc *desc = &pins[i];
        IOVirtualAddress padcfg;
        uint32_t val;

        pads[i].saved = intel_pinctrl_should_save(desc->number);
        if (!pads[i].saved)
            continue;

        padcfg = intel_get_padcfg(desc->number, PADCFG0);
        if (!padcfg)
            continue;

        val = readl(padcfg);
        pads[i].padcfg0 = val & ~PADCFG0_GPIORXSTATE;

        padcfg = intel_get_padcfg(desc->number, PADCFG1);
        if (!padcfg)
            continue;

        val = readl(padcfg);
        pads[i].padcfg1 = val;

        padcfg = intel_get_padcfg(desc->number, PADCFG2);
        if (padcfg)
            pads[i].padcfg2 = readl(padcfg);
    }

    struct intel_community_context *communityContexts = context.communities;
    for (int i = 0; i < ncommunities; i++) {
        struct intel_community *community = &communities[i];
        IOVirtualAddress base = 0;

        base = community->regs + community->ie_offset;
        for (unsigned int gpp = 0; gpp < community->ngpps; ++gpp) {
            const auto& group = community->gpps[gpp];
            const UInt32 managed = group.gpio_base < 0 ? 0 : intel_gpio_is_requested(group.gpio_base, group.size);
            communityContexts[i].intmask[gpp] = readl(base + group.reg_num * 4) & ~managed;
            if (community->hostown_offset)
                communityContexts[i].hostown[gpp] = readl(community->regs + community->hostown_offset + group.reg_num * 4);
        }
    }
}

void VoodooGPIOIntel::intel_gpio_irq_init() {
    for (size_t i = 0; i < ncommunities; i++) {
        struct intel_community *community = &communities[i];
        IOVirtualAddress base = community->regs;

        for (unsigned gpp = 0; gpp < community->ngpps; gpp++) {
            /* Mask and clear all interrupts */
            writel(0, base + community->ie_offset + community->gpps[gpp].reg_num * 4);
            writel(static_cast<UInt32>(GENMASK(community->gpps[gpp].size - 1, 0)), base + community->is_offset + community->gpps[gpp].reg_num * 4);
        }
    }
}

UInt32 VoodooGPIOIntel::intel_gpio_is_requested(int base, unsigned int size) {
    UInt32 requested = 0;

    for (unsigned int pin_offset = 0; pin_offset < size; pin_offset++) {
        UInt32 gpio_pin = base + pin_offset;
        SInt32 hw_pin = intel_gpio_to_pin(gpio_pin, nullptr, nullptr);
        if (hw_pin < 0)
            continue;

        for (unsigned int registered_idx = 0; registered_idx < registered_pin_list->getCount(); registered_idx++) {
            OSNumber* registered_pin = OSDynamicCast(OSNumber, registered_pin_list->getObject(registered_idx));
            if (registered_pin && registered_pin->unsigned32BitValue() == hw_pin) {
                requested |= BIT(pin_offset);
                break;
            }
        }
    }

    return requested;
}

void VoodooGPIOIntel::intel_pinctrl_resume() {
    /* Mask all interrupts */
    intel_gpio_irq_init();

    struct intel_pad_context *pads = context.pads;
    for (int i = 0; i < npins; i++) {
        const unsigned pin = pins[i].number;

        /* If the firmware mangled the register too much, the saved value tells that it was a direct IRQ */
        if (!pads[i].saved || !(intel_pinctrl_should_save(pin) || intel_gpio_is_direct_irq(pads[i].padcfg0)))
            continue;

        const UInt32 saved[] = {pads[i].padcfg0, pads[i].padcfg1, pads[i].padcfg2};
        for (unsigned n = 0; n < 3; n++) {
            const auto padcfg = intel_get_padcfg(pin, n * 4);
            if (padcfg)
                intel_gpio_update_reg(padcfg, n ? ~0U : ~PADCFG0_GPIORXSTATE, saved[n]);
        }
    }

    for (int i = 0; i < ncommunities; i++) {
        struct intel_community *community = &communities[i];
        for (unsigned gpp = 0; gpp < community->ngpps; ++gpp) {
            const auto& group = community->gpps[gpp];
            const UInt32 managed = group.gpio_base < 0 ? 0 : intel_gpio_is_requested(group.gpio_base, group.size);
            // Requested pins stay masked here; armPin() below unmasks them once their pad checks out
            intel_gpio_update_reg(community->regs + community->ie_offset + group.reg_num * 4, ~0U,
                                  context.communities[i].intmask[gpp] & ~managed);
            if (community->hostown_offset)
                intel_gpio_update_reg(community->regs + community->hostown_offset + group.reg_num * 4, managed,
                                      context.communities[i].hostown[gpp]);
        }
    }

    for (unsigned i = 0; i < registered_pin_list->getCount(); ++i) {
        const unsigned pin = static_cast<OSNumber*>(registered_pin_list->getObject(i))->unsigned32BitValue();
        auto* comm = intel_get_community(pin);
        auto& state = comm->irqState[pin - comm->pin_base];
        if (state.requested && armPin(pin, state) != kIOReturnSuccess)
            IOLog("%s::GPIO %u remains masked after wake\n", getName(), pin);
    }
}

bool VoodooGPIOIntel::init(OSDictionary* properties) {
    if (!IOService::init(properties))
        return false;

    memset(&context, 0, sizeof(intel_pinctrl_context));

    return true;
}

bool VoodooGPIOIntel::start(IOService *provider) {
    if (!pins || !npins || !communities || !ncommunities) {
        IOLog("%s::Missing Platform Data! Aborting!\n", getName());
        return false;
    }

    if (!IOService::start(provider))
        return false;

    // The platform tables stay untouched: work on a copy
    const struct intel_community *soc_communities = communities;
    communities = IONew(intel_community, ncommunities);
    if (!communities) {
        ncommunities = 0;
        return false;
    }
    memcpy(communities, soc_communities, ncommunities * sizeof(intel_community));

    isInterruptBusy = true;

    workLoop = IOWorkLoop::workLoop();
    if (!workLoop) {
        IOLog("%s::Failed to set workloop!\n", getName());
        stop(provider);
        return false;
    }

    command_gate = IOCommandGate::commandGate(this);
    if (!command_gate || (workLoop->addEventSource(command_gate) != kIOReturnSuccess)) {
        IOLog("%s Could not open command gate\n", getName());
        stop(provider);
        return false;
    }

    IOLog("%s::VoodooGPIO Init!\n", getName());

    for (int i = 0; i < ncommunities; i++) {
        IOLog("%s::VoodooGPIO Initializing Community %d\n", getName(), i);
        intel_community *community = &communities[i];

        if (!community->is_offset)
            community->is_offset = GPI_IS;

        community->regs = 0;
        community->pad_regs = 0;

        community->mmap = provider->mapDeviceMemoryWithIndex(community->barno);
        if (!community->mmap) {
            IOLog("%s:VoodooGPIO error mapping community %d\n", getName(), i);
            stop(provider);
            return false;
        }

        IOVirtualAddress regs = community->mmap->getVirtualAddress();
        community->regs = regs;

        /*
         * Determine community features based on the revision.
         * A value of all ones means the device is not present.
         */
        const UInt32 value = readl(regs + REVID);
        if (value == ~0U) {
            IOLog("%s::Community %d does not respond\n", getName(), i);
            stop(provider);
            return false;
        }
        const UInt32 revision = (value & REVID_MASK) >> REVID_SHIFT;
        if (revision >= 0x92) {
            community->features |= PINCTRL_FEATURE_DEBOUNCE;
            community->features |= PINCTRL_FEATURE_1K_PD;
        }
        if (revision >= 0x110)
            community->features |= PINCTRL_FEATURE_3BIT_PAD_OWN;

        /* Read offset of the pad configuration registers */
        UInt32 padbar = readl(regs + PADBAR);

        community->pad_regs = regs + padbar;

        if (!intel_pinctrl_add_padgroups(community)) {
            IOLog("%s::Error adding padgroups to community %d\n", getName(), i);
            stop(provider);
            return false;
        }
    }

    for (int i = 0; i < ncommunities; i++) {
        communities[i].pinInterruptActionOwners = IONew(OSObject*, communities[i].npins);
        if (!communities[i].pinInterruptActionOwners) {
            IOLog("%s::Error allocating pinInterruptActionOwners for community %d\n", getName(), i);
            stop(provider);
            return false;
        }
        memset(communities[i].pinInterruptActionOwners, 0, sizeof(OSObject *) * communities[i].npins);

        communities[i].pinInterruptAction = IONew(IOInterruptAction, communities[i].npins);
        if (!communities[i].pinInterruptAction) {
            IOLog("%s::Error allocating pinInterruptAction for community %d\n", getName(), i);
            stop(provider);
            return false;
        }
        memset(communities[i].pinInterruptAction, 0, sizeof(IOInterruptAction) * communities[i].npins);

        communities[i].interruptTypes = IONew(unsigned, communities[i].npins);
        if (!communities[i].interruptTypes) {
            IOLog("%s::Error allocating interruptTypes for community %d\n", getName(), i);
            stop(provider);
            return false;
        }
        memset(communities[i].interruptTypes, 0, sizeof(unsigned) * communities[i].npins);

        communities[i].irqState = IONew(intel_irq_state, communities[i].npins);
        if (!communities[i].irqState) {
            IOLog("%s::Error allocating irqState for community %d\n", getName(), i);
            stop(provider);
            return false;
        }
        memset(communities[i].irqState, 0, sizeof(intel_irq_state) * communities[i].npins);

        communities[i].pinInterruptRefcons = IONew(void *, communities[i].npins);
        if (!communities[i].pinInterruptRefcons) {
            IOLog("%s::Error allocating pinInterruptRefcons for community %d\n", getName(), i);
            stop(provider);
            return false;
        }
        memset(communities[i].pinInterruptRefcons, 0, sizeof(void *) * communities[i].npins);
    }
    registered_pin_list = OSArray::withCapacity(2);
    if (!registered_pin_list) {
        stop(provider);
        return false;
    }

    if (!intel_pinctrl_pm_init()) {
        stop(provider);
        return false;
    }

    // The firmware may leave GPI_IE bits set; nobody would acknowledge those interrupts
    intel_gpio_irq_init();

    isInterruptBusy = false;
    controllerIsAwake = true;

    registerService();

    // Declare an array of two IOPMPowerState structures (kMyNumberOfStates = 2).

#define kMyNumberOfStates 2

    static IOPMPowerState myPowerStates[kMyNumberOfStates];
    // Zero-fill the structures.
    bzero(myPowerStates, sizeof(myPowerStates));
    // Fill in the information about your device's off state:
    myPowerStates[0].version = 1;
    myPowerStates[0].capabilityFlags = kIOPMPowerOff;
    myPowerStates[0].outputPowerCharacter = kIOPMPowerOff;
    myPowerStates[0].inputPowerRequirement = kIOPMPowerOff;
    // Fill in the information about your device's on state:
    myPowerStates[1].version = 1;
    myPowerStates[1].capabilityFlags = kIOPMPowerOn;
    myPowerStates[1].outputPowerCharacter = kIOPMPowerOn;
    myPowerStates[1].inputPowerRequirement = kIOPMPowerOn;

    PMinit();
    provider->joinPMtree(this);

    registerPowerDriver(this, myPowerStates, kMyNumberOfStates);

    return true;
}

void VoodooGPIOIntel::stop(IOService *provider) {
    IOLog("%s::VoodooGPIO stop!\n", getName());

    if (command_gate && command_gate->getWorkLoop()) {
        gated([&]() -> IOReturn {
            stopping = true;
            if (parentIRQ) {
                parentIRQ->disable();
                if (controllerIsAwake) {
                    for (unsigned i = 0; i < registered_pin_list->getCount(); ++i) {
                        const auto* number = static_cast<OSNumber*>(registered_pin_list->getObject(i));
                        intel_gpio_irq_mask_unmask(number->unsigned32BitValue(), true);
                    }
                }
                workLoop->removeEventSource(parentIRQ);
                OSSafeReleaseNULL(parentIRQ);
            }
            return kIOReturnSuccess;
        });
    }

    intel_pinctrl_pm_release();

    for (int i = 0; i < ncommunities; i++) {
        if (communities[i].gpps_alloc) {
            IOSafeDeleteNULL(communities[i].gpps, intel_padgroup, communities[i].ngpps);
        }

        IOSafeDeleteNULL(communities[i].pinInterruptActionOwners, OSObject*, communities[i].npins);
        IOSafeDeleteNULL(communities[i].pinInterruptAction, IOInterruptAction, communities[i].npins);
        IOSafeDeleteNULL(communities[i].interruptTypes, unsigned, communities[i].npins);
        IOSafeDeleteNULL(communities[i].irqState, intel_irq_state, communities[i].npins);
        IOSafeDeleteNULL(communities[i].pinInterruptRefcons, void*, communities[i].npins);
        OSSafeReleaseNULL(communities[i].mmap);
    }

    IOSafeDeleteNULL(communities, intel_community, ncommunities);
    ncommunities = 0;

    OSSafeReleaseNULL(registered_pin_list);
    PMstop();

    IOService::stop(provider);
}

void VoodooGPIOIntel::free() {
    if (command_gate && command_gate->getWorkLoop())
        workLoop->removeEventSource(command_gate);
    OSSafeReleaseNULL(command_gate);
    OSSafeReleaseNULL(workLoop);
    VoodooGPIO::free();
}

IOReturn VoodooGPIOIntel::setPowerState(unsigned long powerState, IOService* whatDevice) {
    if (whatDevice == this) {
        gated([&]() -> IOReturn {
            const bool awake = powerState != 0;
            if (controllerIsAwake == awake)
                return kIOReturnSuccess;
            controllerIsAwake = awake;
            if (awake) {
                intel_pinctrl_resume();
            } else {
                if (parentIRQ)
                    parentIRQ->disable();
                intel_pinctrl_suspend();
                for (unsigned i = 0; i < registered_pin_list->getCount(); ++i) {
                    unsigned pin = static_cast<OSNumber*>(registered_pin_list->getObject(i))->unsigned32BitValue();
                    auto* comm = intel_get_community(pin);
                    auto& state = comm->irqState[pin - comm->pin_base];
                    intel_gpio_irq_mask_unmask(pin, true);
                    state.armed = false;
                }
                // Includes pins typed before registration.
                for (unsigned i = 0; i < ncommunities; ++i)
                    for (unsigned n = 0; n < communities[i].npins; ++n)
                        communities[i].irqState[n].verified = false;
                armedCount = 0;
            }
            return kIOReturnSuccess;
        });
    }
    return kIOPMAckImplied;
}

IOReturn VoodooGPIOIntel::ensureParentIRQ() {
    if (parentIRQ)
        return kIOReturnSuccess;
    auto* source = new GPIOParentInterrupt;
    if (!source)
        return kIOReturnNoMemory;
    if (!source->attachTo(this, dispatchIRQ, getProvider())) {
        source->release();
        return kIOReturnNoInterrupt;
    }
    source->disable();
    IOReturn ret = workLoop->addEventSource(source);
    if (ret != kIOReturnSuccess) {
        source->release();
        return ret;
    }
    parentIRQ = source;
    return kIOReturnSuccess;
}

IOReturn VoodooGPIOIntel::armPin(unsigned pin, intel_irq_state& state) {
    if (state.armed)
        return kIOReturnSuccess;
    auto* comm = intel_get_community(pin);
    unsigned type = comm->interruptTypes[pin - comm->pin_base];
    if (!type || (!state.verified && !intel_gpio_irq_set_type(pin, type))) {
        intel_gpio_irq_mask_unmask(pin, true);
        return kIOReturnIOError;
    }
    state.verified = true;
    if (!armedCount) {
        IOReturn ret = parentIRQ->setLine(true);
        if (ret != kIOReturnSuccess)
            return ret;
    }
    intel_gpio_irq_mask_unmask(pin, false);
    ++armedCount;
    state.armed = true;
    return kIOReturnSuccess;
}

IOReturn VoodooGPIOIntel::disarmPin(unsigned pin, intel_irq_state& state) {
    if (!state.armed)
        return !armedCount && controllerIsAwake && parentIRQ && parentIRQ->retryMask
            ? parentIRQ->setLine(false) : kIOReturnSuccess;
    intel_gpio_irq_mask_unmask(pin, true);
    state.armed = false;
    --armedCount;
    return armedCount ? kIOReturnSuccess : parentIRQ->setLine(false);
}

IOReturn VoodooGPIOIntel::getInterruptType(int pin, int* result) {
    if (!result)
        return kIOReturnBadArgument;
    return gated([&]() -> IOReturn {
        intel_community* comm;
        int hw = intel_gpio_to_pin(pin, &comm, nullptr);
        if (hw < 0)
            return kIOReturnNoInterrupt;
        unsigned type = comm->interruptTypes[hw - comm->pin_base];
        *result = type & IRQ_TYPE_LEVEL_MASK ? kIOInterruptTypeLevel : kIOInterruptTypeEdge;
        return kIOReturnSuccess;
    });
}

IOReturn VoodooGPIOIntel::registerInterrupt(int pin, OSObject* target, IOInterruptAction handler, void* refcon) {
    if (!target || !handler)
        return kIOReturnBadArgument;
    return gated([&]() -> IOReturn {
        intel_community* comm;
        int hw = intel_gpio_to_pin(pin, &comm, nullptr);
        if (hw < 0)
            return kIOReturnNoInterrupt;
        unsigned n = hw - comm->pin_base;
        if (comm->pinInterruptActionOwners[n])
            return kIOReturnNoResources;
        auto* number = OSNumber::withNumber(hw, 32);
        if (!number)
            return kIOReturnNoMemory;
        bool added = registered_pin_list->setObject(number);
        number->release();
        if (!added)
            return kIOReturnNoMemory;
        IOReturn ret = ensureParentIRQ();
        if (ret != kIOReturnSuccess) {
            registered_pin_list->removeObject(registered_pin_list->getCount() - 1);
            return ret;
        }
        if (controllerIsAwake)
            intel_gpio_irq_mask_unmask(hw, true);
        comm->pinInterruptRefcons[n] = refcon;
        comm->pinInterruptAction[n] = handler;
        comm->pinInterruptActionOwners[n] = target;
        return kIOReturnSuccess;
    });
}

IOReturn VoodooGPIOIntel::unregisterInterrupt(int pin) {
    return gated([&]() -> IOReturn {
        intel_community* comm;
        int hw = intel_gpio_to_pin(pin, &comm, nullptr);
        if (hw < 0)
            return kIOReturnNoInterrupt;
        unsigned n = hw - comm->pin_base;
        if (!comm->pinInterruptActionOwners[n])
            return kIOReturnNoInterrupt;
        IOReturn ret = disarmPin(hw, comm->irqState[n]);
        if (!controllerIsAwake) {
            for (unsigned i = 0; i < npins; ++i)
                if (pins[i].number == static_cast<unsigned>(hw))
                    context.pads[i].saved = false;
        }
        comm->irqState[n] = {};
        comm->pinInterruptActionOwners[n] = nullptr;
        comm->pinInterruptAction[n] = nullptr;
        comm->pinInterruptRefcons[n] = nullptr;
        comm->interruptTypes[n] = IRQ_TYPE_NONE;
        for (unsigned i = 0; i < registered_pin_list->getCount(); ++i) {
            auto* number = static_cast<OSNumber*>(registered_pin_list->getObject(i));
            if (number->unsigned32BitValue() == static_cast<unsigned>(hw)) {
                registered_pin_list->removeObject(i);
                break;
            }
        }
        // checkForWork() still owns its current call frame during a callback.
        // Keep an idle source in that case; it can be reused or removed at stop.
        if (!registered_pin_list->getCount() && !dispatching && parentIRQ) {
            workLoop->removeEventSource(parentIRQ);
            OSSafeReleaseNULL(parentIRQ);
        }
        return ret;
    });
}

IOReturn VoodooGPIOIntel::enableInterrupt(int pin) {
    return gated([&]() -> IOReturn {
        intel_community* comm;
        int hw = intel_gpio_to_pin(pin, &comm, nullptr);
        if (hw < 0 || !comm->pinInterruptActionOwners[hw - comm->pin_base])
            return kIOReturnNoInterrupt;
        auto& state = comm->irqState[hw - comm->pin_base];
        if (controllerIsAwake) {
            IOReturn ret = armPin(hw, state);
            if (ret != kIOReturnSuccess)
                return ret;
        }
        state.requested = true;
        return kIOReturnSuccess;
    });
}

IOReturn VoodooGPIOIntel::disableInterrupt(int pin) {
    return gated([&]() -> IOReturn {
        intel_community* comm;
        int hw = intel_gpio_to_pin(pin, &comm, nullptr);
        if (hw < 0 || !comm->pinInterruptActionOwners[hw - comm->pin_base])
            return kIOReturnNoInterrupt;
        auto& state = comm->irqState[hw - comm->pin_base];
        state.requested = false;
        return disarmPin(hw, state);
    });
}

IOReturn VoodooGPIOIntel::setInterruptTypeForPin(int pin, int type) {
    if (type != IRQ_TYPE_EDGE_RISING && type != IRQ_TYPE_EDGE_FALLING && type != IRQ_TYPE_EDGE_BOTH &&
        type != IRQ_TYPE_LEVEL_HIGH && type != IRQ_TYPE_LEVEL_LOW)
        return kIOReturnBadArgument;
    return gated([&]() -> IOReturn {
        intel_community* comm;
        int hw = intel_gpio_to_pin(pin, &comm, nullptr);
        if (hw < 0)
            return kIOReturnNoInterrupt;
        unsigned n = hw - comm->pin_base;
        auto& state = comm->irqState[n];
        if (!controllerIsAwake)
            return kIOReturnNotReady;
        if (state.verified && comm->interruptTypes[n] == static_cast<unsigned>(type))
            return kIOReturnSuccess;
        const bool rearm = state.armed;
        IOReturn ret = disarmPin(hw, state);
        state.verified = false;
        comm->interruptTypes[n] = IRQ_TYPE_NONE;
        if (ret != kIOReturnSuccess)
            return ret;
        state.verified = intel_gpio_irq_set_type(hw, type);
        if (!state.verified) {
            intel_gpio_irq_mask_unmask(hw, true);
            return kIOReturnIOError;
        }
        comm->interruptTypes[n] = type;
        return (rearm || state.requested) ? armPin(hw, state) : kIOReturnSuccess;
    });
}

/* intel_gpio_irq() with the level and edge flow handlers of pinctrl-intel's IRQ chip */
void VoodooGPIOIntel::dispatchIRQ(OSObject* owner, IOInterruptEventSource*, int) {
    auto* gpio = static_cast<VoodooGPIOIntel*>(owner);
    if (!gpio->controllerIsAwake || gpio->stopping)
        return;
    gpio->dispatching = true;
    for (unsigned i = 0; i < gpio->ncommunities; i++) {
        intel_community* community = &gpio->communities[i];
        for (unsigned g = 0; g < community->ngpps; g++) {
            const intel_padgroup* group = &community->gpps[g];
            const IOVirtualAddress is = community->regs + community->is_offset + group->reg_num * 4;
            const UInt32 pending = readl(is) & readl(community->regs + community->ie_offset + group->reg_num * 4);

            for (unsigned bit = 0; pending && bit < group->size; bit++) {
                if (!(pending & BIT(bit)))
                    continue;
                const unsigned pin = group->base + bit;
                const unsigned n = pin - community->pin_base;
                OSObject* target = community->pinInterruptActionOwners[n];
                if (!target || !community->irqState[n].armed) {
                    // Nobody will ever handle it: keep it quiet
                    gpio->intel_gpio_irq_mask_unmask(pin, true);
                    continue;
                }
                // Level: masked while the client runs. Edge: acknowledged first, so a new edge is not lost
                const bool level = community->interruptTypes[n] & IRQ_TYPE_LEVEL_MASK;
                if (level)
                    gpio->intel_gpio_irq_mask_unmask(pin, true);
                else
                    writel(static_cast<UInt32>(BIT(bit)), is);

                community->pinInterruptAction[n](target, community->pinInterruptRefcons[n], gpio,
                                                 group->gpio_base + bit);

                // Unless the client disabled or unregistered it meanwhile
                if (level && community->irqState[n].armed)
                    gpio->intel_gpio_irq_mask_unmask(pin, false);
            }
        }
    }
    gpio->dispatching = false;
}

IOReturn VoodooGPIOIntel::callPlatformFunction(const OSSymbol *functionName, bool waitForFunction,
                                               void *param1, void *param2, void *param3, void *param4) {
    if (!functionName || !functionName->isEqualTo(kVoodooGPIOQueryPinIRQType))
        return VoodooGPIO::callPlatformFunction(functionName, waitForFunction, param1, param2, param3, param4);

    auto *state = static_cast<UInt32 *>(param3);
    if (!state)
        return kIOReturnBadArgument;
    const int pin = static_cast<int>(reinterpret_cast<uintptr_t>(param1));
    const unsigned type = static_cast<unsigned>(reinterpret_cast<uintptr_t>(param2));

    // Only reads registers: unlike intel_gpio_irq_set_type() it does not take HOSTSW ownership or
    // write PADCFG0, so asking does not change the pad.
    return gated([&]() -> IOReturn {
        int hw = intel_gpio_to_pin(pin, nullptr, nullptr);
        if (hw < 0)
            return kIOReturnNoInterrupt;
        if (!controllerIsAwake)
            return kIOReturnNotReady;
        const auto reg = intel_get_padcfg(hw, PADCFG0);
        if (!reg || !intel_pad_owned_by_host(hw)) {
            *state = kVoodooGPIOPinIRQNotHostOwned;
        } else {
            const UInt32 current = readl(reg);
            const bool matches = (current & PADCFG0_IRQ_TYPE_MASK) == intel_gpio_irq_type_bits(type);
            *state = (matches || intel_pad_is_unlocked(hw)) ? kVoodooGPIOPinIRQUsable : kVoodooGPIOPinIRQPadLocked;
            IOLog("%s::GPIO %d (pad %d): PADCFG0 %#x, lock %d, IRQ type %#x %s\n", getName(), pin, hw, current,
                  intel_pad_locked(hw), type, *state == kVoodooGPIOPinIRQUsable ? "usable" : "cannot be programmed");
        }
        return kIOReturnSuccess;
    });
}
