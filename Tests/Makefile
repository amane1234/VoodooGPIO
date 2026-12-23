# Host tests: the driver sources against a mock IOKit and fake registers. `make test`
CXX ?= clang++
SRC := ../VoodooGPIO
BUILD := build
# The drivers predate these warnings
FLAGS := -std=c++17 -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=all -Wno-everything -Imock -I$(SRC)

# The binary is rebuilt every time: with make's one-second timestamps a stale one could pass for a new source
.PHONY: test clean FORCE
test: $(BUILD)/driver_tests
	ASAN_OPTIONS=detect_leaks=0 ./$(BUILD)/driver_tests

RUST := ../VoodooGPIOCoreRust
RUST_OBJ := $(RUST)/target/obj/voodoo_gpio_core.o

$(BUILD)/driver_tests: DriverTests.cpp mock/mock.h $(shell find $(SRC) -name '*.cpp' -o -name '*.hpp' -o -name '*.h') FORCE
	mkdir -p $(BUILD)
	$(RUST)/build-object.sh
	$(CXX) $(FLAGS) DriverTests.cpp $(shell find $(SRC) -name '*.cpp') $(RUST_OBJ) -o $@

clean:
	rm -rf $(BUILD)
