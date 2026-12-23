//! The AMD pin registers, as pinctrl-amd uses them

use core::ffi::c_int;

const LEVEL_TRIG: u32 = 1 << 8;
const ACTIVE_LEVEL_OFF: u32 = 9;
const ACTIVE_LEVEL_MASK: u32 = 3 << ACTIVE_LEVEL_OFF;
const ACTIVE_HIGH: u32 = 0;
const ACTIVE_LOW: u32 = 1 << ACTIVE_LEVEL_OFF;
const BOTH_EDGES: u32 = 2 << ACTIVE_LEVEL_OFF;
const INTERRUPT_ENABLE: u32 = 1 << 11;
const INTERRUPT_MASK: u32 = 1 << 12;
const WAKE_S0I3: u32 = 1 << 13;
const WAKE_S3: u32 = 1 << 14;
const WAKE_S4: u32 = 1 << 15;
const DEBOUNCE_CONTROL: u32 = 3 << 5;
const INTERRUPT_STATUS: u32 = 1 << 28;
const WAKE_STATUS: u32 = 1 << 29;
const PENDING: u32 = INTERRUPT_STATUS | WAKE_STATUS;

fn irq_type_bits(pin_reg: u32, irq_type: u32) -> Option<u32> {
    let edge = |active| (pin_reg & !(LEVEL_TRIG | ACTIVE_LEVEL_MASK)) | active;
    let level = |active| (pin_reg & !ACTIVE_LEVEL_MASK) | LEVEL_TRIG | active;
    // linuxirq.h: IRQ_TYPE_SENSE_MASK
    let reg = match irq_type & 0xF {
        1 => edge(ACTIVE_HIGH),
        2 => edge(ACTIVE_LOW),
        3 => edge(BOTH_EDGES),
        4 => level(ACTIVE_HIGH),
        8 => level(ACTIVE_LOW),
        0 => pin_reg,
        _ => return None,
    };
    Some(reg)
}

/// An unknown type leaves the trigger bits as they are: the status bit is cleared all the same
#[no_mangle]
pub unsafe extern "C" fn vg_amd_irq_type_bits(pin_reg: u32, irq_type: u32, out: *mut u32) -> c_int {
    let bits = irq_type_bits(pin_reg, irq_type);
    // SAFETY: `out` is writable
    unsafe { out.write(bits.unwrap_or(pin_reg) | INTERRUPT_STATUS) };
    if bits.is_some() {
        0
    } else {
        -1
    }
}

#[no_mangle]
pub extern "C" fn vg_amd_wake_status(reg1: u32, reg0: u32) -> u64 {
    // Bits 0 to 45 are status bits
    (u64::from(reg1) << 32 | u64::from(reg0)) & ((1 << 46) - 1)
}

fn next_status_group(status: &mut u64) -> Option<u32> {
    if *status == 0 {
        return None;
    }
    let group = status.trailing_zeros();
    *status &= *status - 1;
    Some(group)
}

#[no_mangle]
pub unsafe extern "C" fn vg_amd_next_status_group(status: *mut u64) -> c_int {
    // SAFETY: `status` is readable and writable
    next_status_group(unsafe { &mut *status }).map_or(-1, |group| group as c_int)
}

#[no_mangle]
pub extern "C" fn vg_amd_pin_pending(pin_reg: u32) -> bool {
    pin_reg & PENDING != 0 && pin_reg & INTERRUPT_MASK != 0
}

/// Mask interrupts that are not a wake source, and clear debounce, which can keep the system from waking
#[no_mangle]
pub extern "C" fn vg_amd_suspend_clear(saved: u32) -> u32 {
    if saved & (WAKE_S0I3 | WAKE_S3) != 0 {
        DEBOUNCE_CONTROL
    } else {
        DEBOUNCE_CONTROL | INTERRUPT_MASK
    }
}

/// The client may have enabled or disabled the pin since suspend saved it
#[no_mangle]
pub extern "C" fn vg_amd_resume_value(saved: u32, current: u32, enabled: bool) -> u32 {
    let value = saved | (current & PENDING);
    if enabled {
        value | INTERRUPT_ENABLE | INTERRUPT_MASK
    } else {
        value & !(INTERRUPT_ENABLE | INTERRUPT_MASK)
    }
}

#[no_mangle]
pub extern "C" fn vg_amd_init_clear(keep_s4: bool) -> u32 {
    if keep_s4 {
        WAKE_S0I3 | WAKE_S3
    } else {
        WAKE_S0I3 | WAKE_S3 | WAKE_S4
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn types_and_status() {
        assert_eq!(irq_type_bits(0, 8), Some(LEVEL_TRIG | ACTIVE_LOW));
        assert_eq!(irq_type_bits(LEVEL_TRIG | ACTIVE_LOW | 0x80, 1), Some(0x80));
        assert_eq!(irq_type_bits(0, 5), None);
        let mut status = vg_amd_wake_status(u32::MAX, 0b101);
        assert_eq!(next_status_group(&mut status), Some(0));
        assert_eq!(next_status_group(&mut status), Some(2));
        assert_eq!(next_status_group(&mut status), Some(32));
    }
}
