//! Intel pad controllers: pad groups, register offsets and PADCFG0 bits, as pinctrl-intel computes them

use core::ffi::c_int;
use core::mem::MaybeUninit;

const FEATURE_DEBOUNCE: u32 = 1;
const FEATURE_1K_PD: u32 = 2;
const FEATURE_3BIT_PAD_OWN: u32 = 4;

const RXEVCFG_SHIFT: u32 = 25;
const RXEVCFG_MASK: u32 = 3 << RXEVCFG_SHIFT;
const RXEVCFG_LEVEL: u32 = 0;
const RXEVCFG_EDGE: u32 = 1;
const RXEVCFG_DISABLED: u32 = 2;
const RXEVCFG_EDGE_BOTH: u32 = 3;
const RXINV: u32 = 1 << 23;
const GPIROUTIOXAPIC: u32 = 1 << 20;
const GPIROUTSCI: u32 = 1 << 19;
const GPIROUTSMI: u32 = 1 << 18;
const GPIROUTNMI: u32 = 1 << 17;
const PMODE_SHIFT: u32 = 10;
const PMODE_MASK: u32 = 0xF << PMODE_SHIFT;
const PMODE_GPIO: u32 = 0;
const GPIORXDIS: u32 = 1 << 9;
const GPIOTXDIS: u32 = 1 << 8;
/// The bits an interrupt cannot work without
const IRQ_TYPE_MASK: u32 = RXEVCFG_MASK | RXINV | PMODE_MASK | GPIORXDIS;

// linuxirq.h
const IRQ_TYPE_EDGE_RISING: u32 = 1;
const IRQ_TYPE_EDGE_FALLING: u32 = 2;
const IRQ_TYPE_EDGE_BOTH: u32 = 3;
const IRQ_TYPE_LEVEL_LOW: u32 = 8;
const IRQ_TYPE_LEVEL_MASK: u32 = 4 | 8;

#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct intel_padgroup {
    pub reg_num: u32,
    pub base: u32,
    pub size: u32,
    pub gpio_base: i32,
    pub padown_num: u32,
}

#[no_mangle]
pub extern "C" fn vg_intel_revision_features(revision: u32) -> u32 {
    let mut features = 0;
    if revision >= 0x92 {
        features |= FEATURE_DEBOUNCE | FEATURE_1K_PD;
    }
    if revision >= 0x110 {
        features |= FEATURE_3BIT_PAD_OWN;
    }
    features
}

fn fill_padgroups(
    groups: &mut [MaybeUninit<intel_padgroup>],
    given: Option<&[intel_padgroup]>,
    pin_base: u32,
    gpp_size: u32,
    npins: usize,
    padown_regs: u32,
) -> bool {
    let mut padown_num = 0u32;
    // Pins of this community not yet given to a group
    let mut remaining = npins;
    for (i, slot) in groups.iter_mut().enumerate() {
        let mut group = match given.and_then(|given| given.get(i)) {
            Some(given) => *given,
            None => {
                let size = (gpp_size as usize).min(remaining);
                remaining -= size;
                intel_padgroup {
                    reg_num: i as u32,
                    base: pin_base.wrapping_add((i as u32).wrapping_mul(gpp_size)),
                    size: size as u32,
                    gpio_base: 0,
                    padown_num: 0,
                }
            }
        };
        if group.size > 32 {
            return false;
        }
        // The GPIO numbers are the pin numbers unless the table says otherwise
        if group.gpio_base == 0 {
            group.gpio_base = group.base as i32;
        }
        group.padown_num = padown_num;
        // Older hardware has a fixed number of PAD_OWN registers per group, whatever its size
        padown_num += if padown_regs != 0 { padown_regs } else { (group.size * 4 + 31) / 32 };
        slot.write(group);
    }
    true
}

fn group_of_pin(groups: &[intel_padgroup], pin: u32) -> Option<usize> {
    groups.iter().position(|g| pin >= g.base && pin < g.base.wrapping_add(g.size))
}

/// (hardware pin, group index)
fn gpio_to_pin(groups: &[intel_padgroup], gpio: u32) -> Option<(u32, usize)> {
    groups.iter().enumerate().find_map(|(i, g)| {
        let first = u32::try_from(g.gpio_base).ok()?; // negative: no GPIO numbers
        (gpio >= first && gpio < first.wrapping_add(g.size)).then(|| (g.base.wrapping_add(gpio - first), i))
    })
}

#[no_mangle]
pub extern "C" fn vg_intel_padcfg_offset(features: u32, padno: u32, reg: u32) -> u32 {
    let nregs: u32 = if features & FEATURE_DEBOUNCE != 0 { 4 } else { 2 };
    if reg >= nregs * 4 {
        return u32::MAX;
    }
    reg.wrapping_add(padno.wrapping_mul(nregs * 4))
}

#[no_mangle]
pub extern "C" fn vg_intel_pad_lock(cfglock: u32, cfglocktx: u32, gpp_offset: u32) -> c_int {
    let bit = 1u32.wrapping_shl(gpp_offset);
    c_int::from(cfglock & bit != 0) | c_int::from(cfglocktx & bit != 0) << 1
}

/// RXEVCFG and RXINV for an interrupt type, as intel_gpio_irq_type() chooses them
fn irq_type_bits(irq_type: u32) -> u32 {
    let rxevcfg = if irq_type & IRQ_TYPE_EDGE_BOTH == IRQ_TYPE_EDGE_BOTH {
        RXEVCFG_EDGE_BOTH
    } else if irq_type & (IRQ_TYPE_EDGE_FALLING | IRQ_TYPE_EDGE_RISING) != 0 {
        RXEVCFG_EDGE
    } else if irq_type & IRQ_TYPE_LEVEL_MASK != 0 {
        RXEVCFG_LEVEL
    } else {
        RXEVCFG_DISABLED
    };
    let invert = irq_type == IRQ_TYPE_EDGE_FALLING || irq_type == IRQ_TYPE_LEVEL_LOW;
    (rxevcfg << RXEVCFG_SHIFT) | if invert { RXINV } else { 0 }
}

#[no_mangle]
pub extern "C" fn vg_intel_padcfg0_for_irq(before: u32, irq_type: u32) -> u32 {
    let cleared = before & !(IRQ_TYPE_MASK | GPIROUTIOXAPIC | GPIROUTSCI | GPIROUTSMI | GPIROUTNMI);
    cleared | (PMODE_GPIO << PMODE_SHIFT) | GPIOTXDIS | irq_type_bits(irq_type)
}

#[no_mangle]
pub extern "C" fn vg_intel_padcfg0_matches(value: u32, irq_type: u32) -> bool {
    value & IRQ_TYPE_MASK == irq_type_bits(irq_type)
}

#[no_mangle]
pub extern "C" fn vg_intel_is_direct_irq(padcfg0: u32) -> bool {
    padcfg0 & GPIROUTIOXAPIC != 0
        && padcfg0 & GPIORXDIS == 0
        && padcfg0 & GPIOTXDIS != 0
        && (padcfg0 & PMODE_MASK) >> PMODE_SHIFT == PMODE_GPIO
}

// ---- C ABI over arrays: a pointer and its length become a slice here, the only unsafe code of this module ----

/// # Safety
/// `groups` is NULL or points to `count` groups.
unsafe fn slice<'a>(groups: *const intel_padgroup, count: usize) -> &'a [intel_padgroup] {
    if groups.is_null() {
        &[]
    } else {
        // SAFETY: the caller's contract
        unsafe { core::slice::from_raw_parts(groups, count) }
    }
}

/// # Safety
/// `groups` is NULL or has room for `ngpps` groups (new memory will do), `given` is NULL or has as many elsewhere.
#[no_mangle]
pub unsafe extern "C" fn vg_intel_fill_padgroups(
    groups: *mut MaybeUninit<intel_padgroup>,
    ngpps: usize,
    given: *const intel_padgroup,
    pin_base: u32,
    gpp_size: u32,
    npins: usize,
    gpp_num_padown_regs: u32,
) -> bool {
    if groups.is_null() {
        return false;
    }
    // SAFETY: the caller's contract
    let (groups, given) = unsafe {
        (core::slice::from_raw_parts_mut(groups, ngpps), (!given.is_null()).then(|| slice(given, ngpps)))
    };
    fill_padgroups(groups, given, pin_base, gpp_size, npins, gpp_num_padown_regs)
}

/// # Safety
/// As for slice().
#[no_mangle]
pub unsafe extern "C" fn vg_intel_group_of_pin(groups: *const intel_padgroup, ngpps: usize, pin: u32) -> i32 {
    // SAFETY: the caller's contract
    group_of_pin(unsafe { slice(groups, ngpps) }, pin).map_or(-1, |i| i as i32)
}

/// # Safety
/// As for slice().
#[no_mangle]
pub unsafe extern "C" fn vg_intel_gpio_to_pin(
    groups: *const intel_padgroup,
    ngpps: usize,
    gpio: u32,
    group: &mut MaybeUninit<usize>,
) -> i32 {
    // SAFETY: the caller's contract
    match gpio_to_pin(unsafe { slice(groups, ngpps) }, gpio) {
        Some((pin, index)) => {
            group.write(index);
            pin as i32
        }
        None => -1,
    }
}

#[no_mangle]
pub extern "C" fn vg_intel_padown_field(
    features: u32,
    padown_offset: u32,
    padno: u32,
    group: Option<&intel_padgroup>,
    pin: u32,
    offset: &mut MaybeUninit<u32>,
    mask: &mut MaybeUninit<u32>,
) {
    let (at, bits) = padown_field(features, padown_offset, padno, group, pin);
    offset.write(at);
    mask.write(bits);
}

fn padown_field(features: u32, padown_offset: u32, padno: u32, group: Option<&intel_padgroup>, pin: u32) -> (u32, u32) {
    // New hardware has one PAD_OWN register per pad, older one four bits of a register per group
    match group {
        Some(group) if features & FEATURE_3BIT_PAD_OWN == 0 => {
            let gpp_offset = pin.wrapping_sub(group.base);
            let at = padown_offset.wrapping_add(group.padown_num.wrapping_mul(4)).wrapping_add(gpp_offset / 8 * 4);
            (at, 0xF << (gpp_offset % 8 * 4))
        }
        _ => (padown_offset.wrapping_add(padno.wrapping_mul(4)), 7),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn groups_and_numbers() {
        let mut filled = [MaybeUninit::new(intel_padgroup::default()); 3];
        assert!(fill_padgroups(&mut filled, None, 10, 24, 60, 0));
        let mut groups = [intel_padgroup::default(); 3];
        // SAFETY: every slot was initialised above
        groups.copy_from_slice(&filled.map(|g| unsafe { g.assume_init() }));
        assert_eq!(groups[2], intel_padgroup { reg_num: 2, base: 58, size: 12, gpio_base: 58, padown_num: 6 });
        assert_eq!(group_of_pin(&groups, 34), Some(1));
        assert_eq!(group_of_pin(&groups, 70), None);
        groups[1].gpio_base = -1;
        assert_eq!(gpio_to_pin(&groups, 34), None);
        assert_eq!(gpio_to_pin(&groups, 58), Some((58, 2)));
    }

    #[test]
    fn padcfg() {
        // inverted level, GPIO input only
        assert_eq!(vg_intel_padcfg0_for_irq((1 << 10) | (1 << 9) | (1 << 20), IRQ_TYPE_LEVEL_LOW), (1 << 23) | (1 << 8));
        assert_eq!(vg_intel_padcfg_offset(0, 3, 8), u32::MAX);
        assert_eq!(vg_intel_padcfg_offset(FEATURE_DEBOUNCE, 3, 8), 56);
    }
}
