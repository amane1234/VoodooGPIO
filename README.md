Original code for AMD GPIO section was a complete disaster, even after some fixes. 

## Building

The register and pin calculations of the Intel and AMD drivers are written in Rust ([VoodooGPIOCoreRust](VoodooGPIOCoreRust/)); register access, locks and IOKit stay in C++. Besides Xcode and MacKernelSDK (two directories above this one), building needs a Rust toolchain with the kext target: `rustup target add x86_64-apple-darwin`. Host tests: `make -C Tests test`.
