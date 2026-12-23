//! Who owns which pin: the table of GPIOPinCore (VoodooGPIOPinCore.hpp). The C++ template holds the lock
//! around these calls and runs the clients.

use core::ffi::{c_int, c_void};

pub const VG_PIN_CLAIMED: c_int = 0;
pub const VG_PIN_BAD_ARG: c_int = 1;
pub const VG_PIN_TAKEN: c_int = 2;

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

fn claim(state: &mut gpio_pin_state, owner: *mut c_void, action: *mut c_void, refcon: *mut c_void) -> c_int {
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

#[no_mangle]
pub extern "C" fn vg_pins_claim(state: &mut gpio_pin_state, owner: *mut c_void, action: *mut c_void, refcon: *mut c_void) -> c_int {
    claim(state, owner, action, refcon)
}

#[no_mangle]
pub extern "C" fn vg_pins_unclaim(state: &mut gpio_pin_state) {
    *state = FREE;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_owner_per_pin() {
        let mut state = FREE;
        let mut x = 0u8;
        let p: *mut c_void = core::ptr::addr_of_mut!(x).cast();
        assert_eq!(claim(&mut state, core::ptr::null_mut(), p, p), VG_PIN_BAD_ARG);
        assert_eq!(claim(&mut state, p, p, p), VG_PIN_CLAIMED);
        assert_eq!(claim(&mut state, p, p, p), VG_PIN_TAKEN);
    }
}
