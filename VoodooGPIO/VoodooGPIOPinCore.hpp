//
//  VoodooGPIOPinCore.hpp
//  VoodooGPIO
//
//  The bookkeeping that gpiolib and irqchip do for a Linux pinctrl driver and IOKit does not: who owns
//  which pin, its trigger type, whether it is enabled, and what to do around a client's handler.
//  The controller driver ("Chip") only touches hardware.
//

#ifndef VoodooGPIOPinCore_hpp
#define VoodooGPIOPinCore_hpp

#include "VoodooGPIO.hpp"
#include "VoodooGPIOCore.h"

struct gpio_pin_state {
    OSObject *owner;            // nullptr: nobody has registered the pin
    IOInterruptAction action;
    void *refcon;
    unsigned type;              // IRQ_TYPE_*
    bool enabled;
};

// vg_pins_* work on this table: VoodooGPIOCoreRust/src/pins.rs declares the same layout
static_assert(offsetof(gpio_pin_state, action) == sizeof(void *) && offsetof(gpio_pin_state, refcon) == 2 * sizeof(void *) &&
              offsetof(gpio_pin_state, type) == 3 * sizeof(void *) && sizeof(gpio_pin_state) == 4 * sizeof(void *),
              "gpio_pin_state layout");

/*
 * Chip provides, for pins below the count given to init():
 *   void irqEnable(unsigned pin), irqDisable(pin), irqMask(pin), irqUnmask(pin);
 *   int irqSetType(unsigned pin, unsigned type);    // 0 on success
 *
 * The lock only protects the table. It is never held while the Chip or a client is called.
 */
template <class Chip>
class GPIOPinCore {
public:
    bool init(unsigned count) {
        lock = IOSimpleLockAlloc();
        pins = IONew(gpio_pin_state, count);
        if (!lock || !pins)
            return false;
        memset(pins, 0, sizeof(gpio_pin_state) * count);
        npins = count;
        return true;
    }

    /* Every later call is rejected */
    void release() {
        IOSafeDeleteNULL(pins, gpio_pin_state, npins);
        npins = 0;
        registered = 0;
        if (lock) {
            IOSimpleLockFree(lock);
            lock = nullptr;
        }
    }

    unsigned size() const { return npins; }
    unsigned claimedCount() const { return registered; }
    bool isValid(int pin) const { return pin >= 0 && static_cast<unsigned>(pin) < npins; }
    bool isClaimed(int pin) const { return isValid(pin) && pins[pin].owner; }
    unsigned type(unsigned pin) const { return pins[pin].type; }
    bool isEnabled(unsigned pin) const { return pins[pin].enabled; }

    IOReturn claim(int pin, OSObject *target, IOInterruptAction action, void *refcon) {
        // There is no lock after release()
        if (!isValid(pin))
            return kIOReturnNoInterrupt;

        IOInterruptState state = IOSimpleLockLockDisableInterrupt(lock);
        const int result = vg_pins_claim(pins, npins, pin, target, reinterpret_cast<void *>(action), refcon);
        if (result == VG_PIN_CLAIMED)
            ++registered;
        IOSimpleLockUnlockEnableInterrupt(lock, state);

        switch (result) {
        case VG_PIN_CLAIMED: return kIOReturnSuccess;
        case VG_PIN_TAKEN:   return kIOReturnNoResources;
        case VG_PIN_BAD_ARG: return kIOReturnBadArgument;
        default:             return kIOReturnNoInterrupt;
        }
    }

    /* Gives a claimed pin back; the caller has already disabled it */
    void unclaim(unsigned pin) {
        IOInterruptState state = IOSimpleLockLockDisableInterrupt(lock);
        vg_pins_unclaim(pins, npins, pin);
        --registered;
        IOSimpleLockUnlockEnableInterrupt(lock, state);
    }

    void enable(Chip *chip, unsigned pin) {
        pins[pin].enabled = true;
        chip->irqEnable(pin);
    }

    /* Enabled without touching the hardware: for while it sleeps */
    void markEnabled(unsigned pin) { pins[pin].enabled = true; }

    void disable(Chip *chip, unsigned pin) {
        chip->irqDisable(pin);
        pins[pin].enabled = false;
    }

    IOReturn setType(Chip *chip, unsigned pin, unsigned type) {
        pins[pin].type = type;
        return chip->irqSetType(pin, type) ? kIOReturnIOError : kIOReturnSuccess;
    }

    /*
     * Runs the client of a pending pin. A level interrupt stays masked while the client runs and is unmasked
     * afterwards, unless the client disabled the pin meanwhile.
     */
    void handle(Chip *chip, unsigned pin, IOService *nub) {
        // Owner, action and refcon must belong together
        IOInterruptState state = IOSimpleLockLockDisableInterrupt(lock);
        const gpio_pin_state client = pins[pin];
        IOSimpleLockUnlockEnableInterrupt(lock, state);
        if (!client.owner)
            return;

        const bool level = client.type & IRQ_TYPE_LEVEL_MASK;
        if (level)
            chip->irqMask(pin);
        client.action(client.owner, client.refcon, nub, pin);
        if (level && pins[pin].enabled)
            chip->irqUnmask(pin);
    }

private:
    gpio_pin_state *pins = nullptr;
    unsigned npins {0};
    unsigned registered {0};
    IOSimpleLock *lock = nullptr;
};

#endif /* VoodooGPIOPinCore_hpp */
