//! Who owns which pin: the table of GPIOPinCore (VoodooGPIOPinCore.hpp). The C++ template holds the lock
//! around these calls and runs the clients.

use core::ffi::{c_int, c_void};

pub const VG_PIN_CLAIMED: c_int = 0;
pub const VG_PIN_INVALID: c_int = 1;
pub const VG_PIN_BAD_ARG: c_int = 2;
pub const VG_PIN_TAKEN: c_int = 3;

/// `gpio_pin_state`; VoodooGPIOPinCore.hpp asserts the layout
#[repr(C)]
#[derive(Clone, Copy)]
pub struct gpio_pin_state {
    pub owner: *mut c_void, // NULL: nobody has registered the pin
    pub action: *mut c_void,
    pub refcon: *mut c_void,
    pub irq_type: u32,
    pub enabled: bool,
}

const FREE: gpio_pin_state = gpio_pin_state {
    owner: core::ptr::null_mut(),
    action: core::ptr::null_mut(),
    refcon: core::ptr::null_mut(),
    irq_type: 0,
    enabled: false,
};

fn claim(pins: &mut [gpio_pin_state], pin: i32, owner: *mut c_void, action: *mut c_void, refcon: *mut c_void) -> c_int {
    let Some(state) = usize::try_from(pin).ok().and_then(|pin| pins.get_mut(pin)) else {
        return VG_PIN_INVALID;
    };
    if owner.is_null() || action.is_null() {
        return VG_PIN_BAD_ARG;
    }
    if !state.owner.is_null() {
        return VG_PIN_TAKEN;
    }
    // The type set before the claim stays
    state.owner = owner;
    state.action = action;
    state.refcon = refcon;
    VG_PIN_CLAIMED
}

/// # Safety
/// `pins` is NULL or points to `count` entries, and the caller keeps others away for the call.
unsafe fn table<'a>(pins: *mut c_void, count: u32) -> &'a mut [gpio_pin_state] {
    if pins.is_null() {
        &mut []
    } else {
        // SAFETY: the caller's contract
        unsafe { core::slice::from_raw_parts_mut(pins.cast(), count as usize) }
    }
}

#[no_mangle]
pub unsafe extern "C" fn vg_pins_claim(
    pins: *mut c_void,
    count: u32,
    pin: i32,
    owner: *mut c_void,
    action: *mut c_void,
    refcon: *mut c_void,
) -> c_int {
    // SAFETY: the header's contract
    claim(unsafe { table(pins, count) }, pin, owner, action, refcon)
}

#[no_mangle]
pub unsafe extern "C" fn vg_pins_unclaim(pins: *mut c_void, count: u32, pin: u32) {
    // SAFETY: the header's contract
    if let Some(state) = unsafe { table(pins, count) }.get_mut(pin as usize) {
        *state = FREE;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_owner_per_pin() {
        let mut pins = [FREE; 2];
        let mut x = 0u8;
        let p: *mut c_void = core::ptr::addr_of_mut!(x).cast();
        assert_eq!(claim(&mut pins, -1, p, p, p), VG_PIN_INVALID);
        assert_eq!(claim(&mut pins, 2, p, p, p), VG_PIN_INVALID);
        assert_eq!(claim(&mut pins, 1, core::ptr::null_mut(), p, p), VG_PIN_BAD_ARG);
        assert_eq!(claim(&mut pins, 1, p, p, p), VG_PIN_CLAIMED);
        assert_eq!(claim(&mut pins, 1, p, p, p), VG_PIN_TAKEN);
    }
}
