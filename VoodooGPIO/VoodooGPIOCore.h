//
//  VoodooGPIOCore.h
//  VoodooGPIO
//
//  The calculations of the Intel and AMD drivers on register values and pin numbers, and the table of claimed
//  pins, with no IOKit and no register access. Implemented in VoodooGPIOCoreRust/; the drivers keep the MMIO,
//  the locks and the calls to clients.
//

#ifndef VoodooGPIOCore_h
#define VoodooGPIOCore_h

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Intel ---- */

/**
 * struct intel_padgroup - Hardware pad group information
 * @reg_num: GPI_IS register number
 * @base: Starting pin of this group
 * @size: Size of this group (maximum is 32).
 * @gpio_base: Starting GPIO base of this group (%0 if matches with @base,
 *             and %-1 if no GPIO mapping should be created)
 * @padown_num: PAD_OWN register number (assigned by the core driver)
 *
 * If pad groups of a community are not the same size, use this structure
 * to specify them.
 */
struct intel_padgroup {
    uint32_t reg_num;
    uint32_t base;
    uint32_t size;
    int32_t gpio_base;
    uint32_t padown_num;
};

/* The PINCTRL_FEATURE_* bits a community of this revision has */
uint32_t vg_intel_revision_features(uint32_t revision);

/* Fills the ngpps groups of a community, from the platform's table or, without one, in steps of gpp_size.
 * False if a group is larger than 32 pins. */
bool vg_intel_fill_padgroups(struct intel_padgroup *groups, size_t ngpps, const struct intel_padgroup *given,
                             uint32_t pin_base, uint32_t gpp_size, size_t npins, uint32_t gpp_num_padown_regs);

/* Index of the group that holds the hardware pin, -1 if none does */
int32_t vg_intel_group_of_pin(const struct intel_padgroup *groups, size_t ngpps, uint32_t pin);
/* The hardware pin of a GPIO number and the index of its group, -1 if this community does not map it */
int32_t vg_intel_gpio_to_pin(const struct intel_padgroup *groups, size_t ngpps, uint32_t gpio, size_t *group);

/* Offset of a pad configuration register from pad_regs, UINT32_MAX if a pad of this community has no such one */
uint32_t vg_intel_padcfg_offset(uint32_t features, uint32_t padno, uint32_t reg);

/* The PAD_OWN register (offset from regs) and the bits that are 0 when the host owns the pad. group is NULL
 * only with PINCTRL_FEATURE_3BIT_PAD_OWN. */
void vg_intel_padown_field(uint32_t features, uint32_t padown_offset, uint32_t padno,
                           const struct intel_padgroup *group, uint32_t pin, uint32_t *offset, uint32_t *mask);

/* PAD_LOCKED (1) and PAD_LOCKED_TX (2) of a pad from its two lock registers */
int vg_intel_pad_lock(uint32_t cfglock, uint32_t cfglocktx, uint32_t gpp_offset);

/* PADCFG0 as an interrupt of this type needs it: GPIO mode, input only, not routed elsewhere */
uint32_t vg_intel_padcfg0_for_irq(uint32_t before, uint32_t type);
/* Whether the bits an interrupt of this type cannot work without are as they should be */
bool vg_intel_padcfg0_matches(uint32_t value, uint32_t type);
/* Whether the firmware routed this pad straight to the IOxAPIC */
bool vg_intel_is_direct_irq(uint32_t padcfg0);

/* ---- AMD ---- */

/* The pin register for an interrupt of this type, with the status bit cleared. -1 for an unknown type. */
int vg_amd_irq_type_bits(uint32_t pin_reg, uint32_t type, uint32_t *out);
/* The wake status bits that count, from both registers */
uint64_t vg_amd_wake_status(uint32_t reg1, uint32_t reg0);
/* The next group of four pins with a status bit, -1 when done; clears the bit */
int vg_amd_next_status_group(uint64_t *status);
/* A pin whose interrupt is pending and unmasked */
bool vg_amd_pin_pending(uint32_t pin_reg);
/* Bits to clear in the pin register of a claimed pin before sleep */
uint32_t vg_amd_suspend_clear(uint32_t saved);
/* The pin register to write after sleep */
uint32_t vg_amd_resume_value(uint32_t saved, uint32_t current, bool enabled);
/* Wake bits to clear at start; keep_s4: without _AEI the S4 bits are the firmware's */
uint32_t vg_amd_init_clear(bool keep_s4);

/* ---- The table of claimed pins (gpio_pin_state of VoodooGPIOPinCore.hpp) ---- */

#define VG_PIN_CLAIMED  0
#define VG_PIN_INVALID  1
#define VG_PIN_BAD_ARG  2
#define VG_PIN_TAKEN    3

int vg_pins_claim(void *pins, uint32_t count, int32_t pin, void *owner, void *action, void *refcon);
void vg_pins_unclaim(void *pins, uint32_t count, uint32_t pin);

#ifdef __cplusplus
}
#endif

#endif /* VoodooGPIOCore_h */
