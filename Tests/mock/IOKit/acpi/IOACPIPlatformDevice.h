#pragma once
#include "mock.h"

struct IOACPIPlatformDevice : IOService {
    bool hasAEI = false;
    IOReturn validateObject(const char* name) { return hasAEI && !strcmp(name, "_AEI") ? kIOReturnSuccess : kIOReturnError; }
};
