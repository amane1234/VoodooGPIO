//
//  VoodooGPIOAMD.cpp
//  VoodooGPIO
//
//  Created by Visual on 6/3/23.
//  Copyright © 2017 CoolStar. All rights reserved.
//  Copyright © 2023 Visual/Noot Inc/ChefKiss Inc. All rights reserved.
//

#include "VoodooGPIOAMD.hpp"
#include <libkern/OSAtomic.h>

#define GPIO_LINE_DIRECTION_IN	1
#define GPIO_LINE_DIRECTION_OUT	0

/*
 * Missed-EOI workaround (see enableInterrupt()).
 *
 * The GPIO controller waits for an end-of-interrupt (WAKE_INT_MASTER_REG bit 29) after every
 * interrupt it delivers. Clients (VoodooI2CHID) mask the controller's interrupt vector around
 * each report read, and a delivery that happens while the vector is masked never reaches
 * do_amd_gpio_irq_handler(), so nobody sends its EOI and the controller never raises another
 * interrupt (the touchpad dies until reboot).
 *
 *  inHandler       > 0 while do_amd_gpio_irq_handler() is running.
 *  handlerEntries  number of times the handler was entered.
 */

/* Longest wait for INTERRUPT_ENABLE to read back, in steps of 10 us (debounce settles in ~900 us) */
#define ENABLE_POLL_STEPS 500

/*
 * Pin registers are changed both from the interrupt handler and from client threads, so every
 * read-modify-write holds this lock. It is never held across a client callback.
 */
#define LOCKED(statement) do {                                                  \
        IOInterruptState state_ = IOSimpleLockLockDisableInterrupt(lock);       \
        statement;                                                              \
        IOSimpleLockUnlockEnableInterrupt(lock, state_);                        \
    } while (0)

OSDefineMetaClassAndStructors(VoodooGPIOAMD, VoodooGPIO);

void VoodooGPIOAMD::amd_gpio_update(unsigned pin, UInt32 clear, UInt32 set) {
    LOCKED(writel((readl(base + pin * 4) & ~clear) | set, base + pin * 4));
}

void VoodooGPIOAMD::amd_gpio_irq_enable(unsigned pin) {
    amd_gpio_update(pin, 0, BIT(INTERRUPT_ENABLE_OFF) | BIT(INTERRUPT_MASK_OFF));
}

void VoodooGPIOAMD::amd_gpio_irq_disable(unsigned pin) {
    amd_gpio_update(pin, BIT(INTERRUPT_ENABLE_OFF) | BIT(INTERRUPT_MASK_OFF), 0);
}

void VoodooGPIOAMD::amd_gpio_irq_mask(unsigned pin) {
    amd_gpio_update(pin, BIT(INTERRUPT_MASK_OFF), 0);
}

void VoodooGPIOAMD::amd_gpio_irq_unmask(unsigned pin) {
    amd_gpio_update(pin, 0, BIT(INTERRUPT_MASK_OFF));
}

void VoodooGPIOAMD::amd_gpio_irq_eoi() {
    LOCKED(writel(readl(base + WAKE_INT_MASTER_REG) | EOI_MASK, base + WAKE_INT_MASTER_REG));
}

int VoodooGPIOAMD::amd_gpio_irq_set_type(unsigned pin, unsigned int type) {
    int ret = 0;

    IOInterruptState state = IOSimpleLockLockDisableInterrupt(lock);
    UInt32 pin_reg = readl(this->base + pin*4);

    switch (type & IRQ_TYPE_SENSE_MASK) {
    case IRQ_TYPE_EDGE_RISING:
        pin_reg &= ~BIT(LEVEL_TRIG_OFF);
        pin_reg &= ~(ACTIVE_LEVEL_MASK << ACTIVE_LEVEL_OFF);
        pin_reg |= ACTIVE_HIGH << ACTIVE_LEVEL_OFF;
        break;
    case IRQ_TYPE_EDGE_FALLING:
        pin_reg &= ~BIT(LEVEL_TRIG_OFF);
        pin_reg &= ~(ACTIVE_LEVEL_MASK << ACTIVE_LEVEL_OFF);
        pin_reg |= ACTIVE_LOW << ACTIVE_LEVEL_OFF;
        break;
    case IRQ_TYPE_EDGE_BOTH:
        pin_reg &= ~BIT(LEVEL_TRIG_OFF);
        pin_reg &= ~(ACTIVE_LEVEL_MASK << ACTIVE_LEVEL_OFF);
        pin_reg |= BOTH_EADGE << ACTIVE_LEVEL_OFF;
        break;
    case IRQ_TYPE_LEVEL_HIGH:
        pin_reg |= LEVEL_TRIGGER << LEVEL_TRIG_OFF;
        pin_reg &= ~(ACTIVE_LEVEL_MASK << ACTIVE_LEVEL_OFF);
        pin_reg |= ACTIVE_HIGH << ACTIVE_LEVEL_OFF;
        break;
    case IRQ_TYPE_LEVEL_LOW:
        pin_reg |= LEVEL_TRIGGER << LEVEL_TRIG_OFF;
        pin_reg &= ~(ACTIVE_LEVEL_MASK << ACTIVE_LEVEL_OFF);
        pin_reg |= ACTIVE_LOW << ACTIVE_LEVEL_OFF;
        break;
    case IRQ_TYPE_NONE:
        break;
    default:
        ret = -1;
    }

    pin_reg |= CLR_INTR_STAT << INTERRUPT_STS_OFF;
    /*
     * A write to a debounce register can block status generation for all pins for a while, during which
     * INTERRUPT_ENABLE reads as 0. As pinctrl-amd does: enable the pin (masked), wait for the bit to read
     * back, then write the wanted value, all under the lock.
     */
    writel((pin_reg | BIT(INTERRUPT_ENABLE_OFF)) & ~BIT(INTERRUPT_MASK_OFF), this->base + pin*4);
    bool settled = false;
    for (int i = 0; i < ENABLE_POLL_STEPS && !settled; i++) {
        settled = readl(this->base + pin*4) & BIT(INTERRUPT_ENABLE_OFF);
        if (!settled)
            IODelay(10);
    }
    if (!settled)
        ret = -1;
    writel(pin_reg, this->base + pin*4);
    IOSimpleLockUnlockEnableInterrupt(lock, state);

    return ret;
}

#define PIN_IRQ_PENDING	(BIT(INTERRUPT_STS_OFF) | BIT(WAKE_STS_OFF))

bool VoodooGPIOAMD::do_amd_gpio_irq_handler(int irq) {
    UInt32 i, irqnr;
    bool ret = false;
    UInt32 regval;
    UInt64 status, mask;

    /* Read the wake status */
    status = readl(this->base + WAKE_INT_STATUS_REG1);
    status <<= 32;
    status |= readl(this->base + WAKE_INT_STATUS_REG0);

    /* Bit 0-45 contain the relevant status bits */
    status &= (1ULL << 46) - 1;
    UInt32* regs = (UInt32*)this->base;
    for (mask = 1, irqnr = 0; status; mask <<= 1, regs += 4, irqnr += 4) {
        if (!(status & mask))
            continue;

        status &= ~mask;

        /* Each status bit covers four pins */
        for (i = 0; i < 4; i++) {
            regval = readl((IOVirtualAddress)(regs + i));

            /* caused wake on resume context for shared IRQ */
            if (irq < 0 && (regval & BIT(WAKE_STS_OFF))) {
                TryLog("%s::VoodooGPIO Waking due to GPIO %d: 0x%x\n", this->getName(), irqnr + i, regval);
                return true;
            }

            if (!(regval & PIN_IRQ_PENDING) ||
                !(regval & BIT(INTERRUPT_MASK_OFF)))
                continue;

            UInt32 pin = irqnr + i;
            if (pin >= this->nirqs)
                break;

            if (OSObject *owner = this->pinInterruptActionOwners[pin]) {
                // Level: masked while the client runs, unmasked unless it disabled the pin meanwhile
                const bool level = this->interruptTypes[pin] & IRQ_TYPE_LEVEL_MASK;
                if (level)
                    this->amd_gpio_irq_mask(pin);
                this->pinInterruptAction[pin](owner, this->pinInterruptRefcons[pin], this, pin);
                if (level && this->pinEnabled[pin])
                    this->amd_gpio_irq_unmask(pin);
            }

            /* Clear interrupt.
             * We must read the pin register again, in case the
             * value was changed while executing
             * generic_handle_domain_irq() above.
             * If we didn't find a mapping for the interrupt,
             * disable it in order to avoid a system hang caused
             * by an interrupt storm.
             */
            const bool spurious = !this->pinInterruptActionOwners[pin];
            LOCKED(
                regval = readl((IOVirtualAddress)(regs + i));
                if (spurious)
                    regval &= ~BIT(INTERRUPT_MASK_OFF);
                writel(regval, (IOVirtualAddress)(regs + i))
            );
            if (spurious)
                TryLog("%s::VoodooGPIO: Disabling spurious GPIO IRQ %d\n", this->getName(), pin);

            ret = true;
        }
    }
    /* did not cause wake on resume context for shared IRQ */
    if (irq < 0)
        return false;

    this->amd_gpio_irq_eoi();

    return ret;
}

void VoodooGPIOAMD::amd_gpio_irq_init() {
    UInt32 pin_reg, mask;
    int i;

    // Like pinctrl-amd only wake bits are cleared; an interrupt left on by the firmware is masked as spurious
    mask = BIT(WAKE_CNTRL_OFF_S0I3) | BIT(WAKE_CNTRL_OFF_S3) | BIT(WAKE_CNTRL_OFF_S4);

    for (i = 0; i < this->npins; i++) {
        const unsigned pin = this->pins[i].number;
        pin_reg = readl(this->base + pin * 4);
        pin_reg &= ~mask;
        writel(pin_reg, this->base + pin * 4);
    }
}

/* As pinctrl-amd: only pins in use are saved and restored */
int VoodooGPIOAMD::amd_gpio_suspend() {
    const UInt32 wake_mask = BIT(WAKE_CNTRL_OFF_S0I3) | BIT(WAKE_CNTRL_OFF_S3);

    for (size_t i = 0; i < this->npins; i++) {
        const unsigned pin = this->pins[i].number;
        if (!this->pinInterruptActionOwners[pin])
            continue;

        this->saved_regs[i] = readl(this->base + pin * 4) & ~PIN_IRQ_PENDING;

        // Mask interrupts that are not a wake source, and clear debounce, which can keep the system from waking
        UInt32 clear = DB_CNTRl_MASK << DB_CNTRL_OFF;
        if (!(this->saved_regs[i] & wake_mask))
            clear |= BIT(INTERRUPT_MASK_OFF);
        amd_gpio_update(pin, clear, 0);
    }

    return 0;
}

int VoodooGPIOAMD::amd_gpio_resume() {
    for (size_t i = 0; i < this->npins; i++) {
        const unsigned pin = this->pins[i].number;
        if (!this->pinInterruptActionOwners[pin])
            continue;

        this->saved_regs[i] |= readl(this->base + pin * 4) & PIN_IRQ_PENDING;
        LOCKED(writel(this->saved_regs[i], this->base + pin * 4));
    }

    return 0;
}

void VoodooGPIOAMD::InterruptOccurred(void *refCon, IOService *nub, int source) {
    OSIncrementAtomic(&handlerEntries);
    OSIncrementAtomic(&inHandler);
    this->do_amd_gpio_irq_handler(source);
    OSDecrementAtomic(&inHandler);
}

/**
 * @param pin 'Software' pin number (i.e. GpioInt)
 * @param interruptType variable to store interrupt type for specified GPIO pin.
 */
IOReturn VoodooGPIOAMD::getInterruptType(int pin, int *interruptType) {
    if (!isValidPin(pin))
        return kIOReturnNoInterrupt;
    if (!interruptType)
        return kIOReturnBadArgument;

    // The pin's own type once a client has set it; the controller's line until then
    if (interruptTypes[pin] == IRQ_TYPE_NONE)
        return this->getProvider()->getInterruptType(0, interruptType);

    *interruptType = interruptTypes[pin] & IRQ_TYPE_LEVEL_MASK ? kIOInterruptTypeLevel : kIOInterruptTypeEdge;
    return kIOReturnSuccess;
}

/**
 * @param pin 'Software' pin number (i.e. GpioInt).
 */
IOReturn VoodooGPIOAMD::registerInterrupt(int pin, OSObject *target, IOInterruptAction handler, void *refcon) {
    if (!isValidPin(pin))
        return kIOReturnNoInterrupt;
    if (!target || !handler)
        return kIOReturnBadArgument;

    IOLog("%s::Registering GPIO IRQ pin 0x%02X\n", this->getName(), pin);

    if (this->pinInterruptActionOwners[pin])
        return kIOReturnNoResources;

    this->pinInterruptRefcons[pin] = refcon;
    this->pinInterruptAction[pin] = handler;
    this->pinInterruptActionOwners[pin] = target;

    if (registeredCount == 0) {
        IOReturn ret = this->getProvider()->registerInterrupt(0, this, OSMemberFunctionCast(IOInterruptAction, this, &VoodooGPIOAMD::InterruptOccurred));
        if (ret != kIOReturnSuccess) {
            this->pinInterruptActionOwners[pin] = nullptr;
            this->pinInterruptAction[pin] = nullptr;
            this->pinInterruptRefcons[pin] = nullptr;
            return ret;
        }
    }
    ++registeredCount;

    return kIOReturnSuccess;
}

/**
 * @param pin 'Software' pin number (i.e. GpioInt).
 */
IOReturn VoodooGPIOAMD::unregisterInterrupt(int pin) {
    if (!isValidPin(pin) || !this->pinInterruptActionOwners[pin])
        return kIOReturnNoInterrupt;

    IOLog("%s::Unregistering GPIO IRQ pin 0x%02X\n", this->getName(), pin);

    this->disableInterrupt(pin);

    this->pinInterruptActionOwners[pin] = NULL;
    this->pinInterruptAction[pin] = NULL;
    this->interruptTypes[pin] = IRQ_TYPE_NONE;
    this->pinInterruptRefcons[pin] = NULL;

    if (--registeredCount == 0) {
        getProvider()->disableInterrupt(0);
        return getProvider()->unregisterInterrupt(0);
    }

    return kIOReturnSuccess;
}

/**
 * @param pin 'Software' pin number (i.e. GpioInt).
 */
IOReturn VoodooGPIOAMD::enableInterrupt(int pin) {
    if (!isValidPin(pin) || !this->pinInterruptActionOwners[pin])
        return kIOReturnNoInterrupt;

    // The trigger was programmed by setInterruptTypeForPin(); clients enable after every read
    this->pinEnabled[pin] = true;
    this->amd_gpio_irq_enable(pin);
    IOReturn ret = this->getProvider()->enableInterrupt(0);

    /*
     * If an interrupt was delivered while the vector was disabled, the handler never ran and
     * never signalled EOI, and the GPIO controller will not raise another interrupt until it
     * gets one (WAKE_INT_MASTER_REG bit 29 reads 0 while an EOI is outstanding, 1 when idle).
     * Done after the vector is enabled again so a re-raised interrupt is delivered normally.
     */
    if (!(readl(this->base + WAKE_INT_MASTER_REG) & EOI_MASK)) {
        /*
         * An EOI is outstanding. While the touchpad is being swiped a new delivery is usually
         * already in flight here (its handler is running or about to run and will send the EOI
         * itself, measured: about 40% of calls). A swallowed delivery has no handler coming.
         * Give a handler up to ~1 ms to show up before deciding.
         */
        SInt32 entries0 = handlerEntries;
        bool inFlight = (inHandler != 0);
        for (int i = 0; !inFlight && i < 100; i++) {
            IODelay(10);
            if (handlerEntries != entries0 || inHandler != 0 ||
                (readl(this->base + WAKE_INT_MASTER_REG) & EOI_MASK))
                inFlight = true;
        }

        if (!inFlight)
            this->amd_gpio_irq_eoi();
    }

    return ret;
}

/**
 * @param pin 'Software' pin number (i.e. GpioInt).
 */
IOReturn VoodooGPIOAMD::disableInterrupt(int pin) {
    if (!isValidPin(pin))
        return kIOReturnNoInterrupt;

    this->amd_gpio_irq_disable(pin);
    this->pinEnabled[pin] = false;
    // As in pinctrl-amd only the pin is turned off; the shared vector stays on
    return kIOReturnSuccess;
}

/**
 * @param pin 'Software' pin number (i.e. GpioInt).
 * @param type Interrupt type to set for specified pin.
 */
IOReturn VoodooGPIOAMD::setInterruptTypeForPin(int pin, int type) {
    if (!isValidPin(pin))
        return kIOReturnNoInterrupt;
    if (type != IRQ_TYPE_EDGE_RISING && type != IRQ_TYPE_EDGE_FALLING && type != IRQ_TYPE_EDGE_BOTH &&
        type != IRQ_TYPE_LEVEL_HIGH && type != IRQ_TYPE_LEVEL_LOW)
        return kIOReturnBadArgument;

    // Written at once, as pinctrl-amd does; while asleep there is nothing to write to
    if (!controllerIsAwake)
        return kIOReturnNotReady;
    this->interruptTypes[pin] = type;
    if (this->amd_gpio_irq_set_type(pin, type))
        return kIOReturnIOError;
    return kIOReturnSuccess;
}

bool VoodooGPIOAMD::start(IOService *provider) {
    this->pins = kerncz_pins;
    this->npins = ARRAY_SIZE(kerncz_pins);
    this->groups = kerncz_groups;
    this->ngroups = ARRAY_SIZE(kerncz_groups);
    this->functions = pmx_functions;
    this->nfunctions = ARRAY_SIZE(pmx_functions);

    this->nirqs = 0;
    for (size_t i = 0; i < this->npins; i++)
        this->nirqs = max(this->nirqs, this->pins[i].number + 1);

    IOLog("%s::Loading GPIO Data for AMD\n", this->getName());

    if (!IOService::start(provider))
        return false;

    this->isInterruptBusy = true;

    workLoop = IOWorkLoop::workLoop();
    if (!workLoop) {
        IOLog("%s::Failed to set workloop!\n", getName());
        stop(provider);
        return false;
    }

    this->command_gate = IOCommandGate::commandGate(this);
    if (!this->command_gate || (this->workLoop->addEventSource(this->command_gate) != kIOReturnSuccess)) {
        IOLog("%s Could not open command gate\n", this->getName());
        stop(provider);
        return false;
    }

    IOLog("%s::VoodooGPIO Init!\n", this->getName());

    this->lock = IOSimpleLockAlloc();
    if (!this->lock) {
        stop(provider);
        return false;
    }

    this->saved_regs = IONew(UInt32, this->npins);
    if (!this->saved_regs) {
        IOLog("%s::Failed to allocate saved_regs!\n", this->getName());
        stop(provider);
        return false;
    }
    memset(this->saved_regs, 0, sizeof(UInt32) * this->npins);

    this->mmap = provider->mapDeviceMemoryWithIndex(0);
    if (!this->mmap) {
        IOLog("%s:VoodooGPIO error mapping base 0\n", this->getName());
        stop(provider);
        return false;
    }
    this->base = this->mmap->getVirtualAddress();

    this->isInterruptBusy = false;
    this->controllerIsAwake = true;

    this->pinInterruptActionOwners = IONew(OSObject*, this->nirqs);
    if (!this->pinInterruptActionOwners) {
        IOLog("%s::Failed to allocate pinInterruptActionOwners!\n", this->getName());
        stop(provider);
        return false;
    }
    memset(this->pinInterruptActionOwners, 0, sizeof(OSObject*) * this->nirqs);

    this->pinInterruptAction = IONew(IOInterruptAction, this->nirqs);
    if (!this->pinInterruptAction) {
        IOLog("%s::Failed to allocate pinInterruptAction!\n", this->getName());
        stop(provider);
        return false;
    }
    memset(this->pinInterruptAction, 0, sizeof(IOInterruptAction) * this->nirqs);

    this->interruptTypes = IONew(unsigned, this->nirqs);
    if (!this->interruptTypes) {
        IOLog("%s::Failed to allocate interruptTypes!\n", this->getName());
        stop(provider);
        return false;
    }
    memset(this->interruptTypes, 0, sizeof(unsigned) * this->nirqs);

    this->pinEnabled = IONew(bool, this->nirqs);
    if (!this->pinEnabled) {
        stop(provider);
        return false;
    }
    memset(this->pinEnabled, 0, sizeof(bool) * this->nirqs);

    this->pinInterruptRefcons = IONew(void *, this->nirqs);
    if (!this->pinInterruptRefcons) {
        IOLog("%s::Failed to allocate pinInterruptRefcons!\n", this->getName());
        stop(provider);
        return false;
    }
    memset(this->pinInterruptRefcons, 0, sizeof(void *) * this->nirqs);

    this->amd_gpio_irq_init();

    this->registerService();

    // Declare an array of two IOPMPowerState structures (kMyNumberOfStates = 2).

#define kMyNumberOfStates 2

    static IOPMPowerState myPowerStates[kMyNumberOfStates];
    // Zero-fill the structures.
    bzero (myPowerStates, sizeof(myPowerStates));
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

    this->PMinit();
    provider->joinPMtree(this);

    this->registerPowerDriver(this, myPowerStates, kMyNumberOfStates);

    return true;
}

void VoodooGPIOAMD::stop(IOService *provider) {
    IOLog("%s::VoodooGPIO stop!\n", this->getName());

    // Silence the pins and drop the vector before the registers and tables go away
    if (registeredCount) {
        IOLog("%s::Interrupt has not been unregistered by client\n", this->getName());
        for (unsigned pin = 0; pin < nirqs; pin++)
            if (pinInterruptActionOwners[pin])
                amd_gpio_irq_disable(pin);
        this->getProvider()->disableInterrupt(0);
        this->getProvider()->unregisterInterrupt(0);
        registeredCount = 0;
    }

    OSSafeReleaseNULL(mmap);

    IOSafeDeleteNULL(this->saved_regs, UInt32, this->npins);
    IOSafeDeleteNULL(this->pinEnabled, bool, this->nirqs);
    IOSafeDeleteNULL(this->pinInterruptActionOwners, OSObject*, this->nirqs);
    IOSafeDeleteNULL(this->pinInterruptAction, IOInterruptAction, this->nirqs);
    IOSafeDeleteNULL(this->interruptTypes, unsigned, this->nirqs);
    IOSafeDeleteNULL(this->pinInterruptRefcons, void*, this->nirqs);
    if (lock) {
        IOSimpleLockFree(lock);
        lock = nullptr;
    }
    nirqs = 0;  // every later client call is rejected

    this->PMstop();

    IOService::stop(provider);
}

// The work loop outlives stop(): getWorkLoop() would otherwise wait for one forever
void VoodooGPIOAMD::free() {
    if (command_gate && workLoop)
        workLoop->removeEventSource(command_gate);
    OSSafeReleaseNULL(command_gate);
    OSSafeReleaseNULL(workLoop);
    VoodooGPIO::free();
}

IOReturn VoodooGPIOAMD::setPowerState(unsigned long powerState, IOService *whatDevice) {
    if (whatDevice != this)
        return kIOPMAckImplied;

    if (powerState == 0) {
        this->controllerIsAwake = false;

        this->amd_gpio_suspend();
        IOLog("%s::Going to Sleep!\n", this->getName());
    } else {
        if (!this->controllerIsAwake) {
            this->controllerIsAwake = true;

            this->amd_gpio_resume();
            IOLog("%s::Woke up from Sleep!\n", this->getName());
        } else {
            IOLog("%s::GPIO Controller is already awake! Not reinitializing.\n", this->getName());
        }
    }
    return kIOPMAckImplied;
}
