# Host tests: the driver sources against a mock IOKit and fake registers. `make test`
CXX ?= clang++
SRC := ../VoodooGPIO
BUILD := build
# The drivers predate these warnings
FLAGS := -std=c++17 -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=all -Wno-everything -Imock -I$(SRC)

test: $(BUILD)/driver_tests
	ASAN_OPTIONS=detect_leaks=0 ./$(BUILD)/driver_tests

$(BUILD)/driver_tests: DriverTests.cpp mock/mock.h $(shell find $(SRC) -name '*.cpp' -o -name '*.hpp' -o -name '*.h')
	mkdir -p $(BUILD)
	$(CXX) $(FLAGS) DriverTests.cpp $(shell find $(SRC) -name '*.cpp') -o $@

clean:
	rm -rf $(BUILD)
