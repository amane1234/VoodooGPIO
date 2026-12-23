#!/bin/sh
# Builds target/obj/voodoo_gpio_core.o: one object with the vg_* functions of VoodooGPIOCore.h and nothing else,
# the file to link into the kext.
#
#   ./build-object.sh                              # for the host (tests)
#   TARGET=x86_64-apple-darwin ./build-object.sh   # for the kext (needs: rustup target add x86_64-apple-darwin)
#
# It fails if the object needs a symbol other than the memory functions of libkern: a panic, unwinding,
# formatting or 128-bit division helper would mean a change pulled in the Rust runtime.
set -eu
cd "$(dirname "$0")"
mkdir -p target/obj
out=target/obj/voodoo_gpio_core.o
rm -f "$out"
# cargo does not run rustc again for an unchanged crate, and then no object is written
touch src/lib.rs
# no-redzone: interrupts in the kernel run on the same stack and overwrite what is below rsp
cargo rustc --release --lib --crate-type=staticlib ${TARGET:+--target "$TARGET"} -- \
    -C lto=fat -C embed-bitcode=yes -C no-redzone=yes --emit=obj="$out"
undefined=$(nm -u "$out" | awk '{print $NF}' | sort -u)
echo "undefined symbols: $(echo $undefined | tr '\n' ' ')"
for symbol in $undefined; do
    case $symbol in
        memset|memcpy|memmove|memcmp|bcmp|___bzero|_memset|_memcpy|_memmove|_memcmp|_bcmp) ;;
        *) echo "unexpected undefined symbol: $symbol" >&2; exit 1 ;;
    esac
done
echo "exported symbols: $(nm -g --defined-only "$out" | awk '{print $NF}' | sort | tr '\n' ' ')"
