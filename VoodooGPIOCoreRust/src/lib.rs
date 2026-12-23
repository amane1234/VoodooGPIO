//! The calculations of VoodooGPIO (VoodooGPIOCore.h): register values, pad and pin numbers and the table of
//! claimed pins. No register access, no IOKit: the C++ drivers do both. `no_std`, allocates nothing, has no
//! globals; `panic=abort` with a trapping panic handler.
#![cfg_attr(not(test), no_std)]
#![allow(non_camel_case_types, clippy::missing_safety_doc)]
#![deny(unsafe_op_in_unsafe_fn)]

pub mod amd;
pub mod intel;
pub mod pins;

#[cfg(not(test))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    // Nothing above should panic. Should one slip in, trap (a kernel panic with a fault address) instead of hanging.
    #[cfg(target_arch = "x86_64")]
    unsafe {
        core::arch::asm!("ud2", options(noreturn))
    }
    #[cfg(not(target_arch = "x86_64"))]
    loop {}
}
