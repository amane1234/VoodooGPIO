// Just enough of IOKit to compile the driver sources on the host and run them against fake registers.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>
#include <algorithm>

typedef uint32_t UInt32; typedef int32_t SInt32; typedef uint64_t UInt64; typedef uint8_t UInt8;
typedef uintptr_t IOVirtualAddress;
typedef int IOReturn;
enum { kIOReturnSuccess = 0, kIOReturnError = 1, kIOReturnNoInterrupt, kIOReturnNoResources, kIOReturnNoMemory,
       kIOReturnBadArgument, kIOReturnNotReady, kIOReturnIOError, kIOReturnUnsupported };
enum { kIOInterruptTypeEdge = 0, kIOInterruptTypeLevel = 1, kIOPMPowerOn = 2, kIOPMAckImplied = 0 };

inline void (*mockOnWrite)(uint32_t, uintptr_t) = nullptr;
#define VOODOOGPIO_WRITE_HOOK(value, addr) do { if (mockOnWrite) mockOnWrite((value), (addr)); } while (0)

#define IOLog(...) do { if (getenv("MOCK_LOG")) printf(__VA_ARGS__); } while (0)
#define IODelay(us) do { mockDelay(); } while (0)
inline void (*mockOnDelay)() = nullptr;
inline void mockDelay() { if (mockOnDelay) mockOnDelay(); }
inline unsigned max(unsigned a, unsigned b) { return a > b ? a : b; }
inline bool ml_get_interrupts_enabled() { return true; }
inline void thread_block(int) {}
template <class T> T min(T a, size_t b) { return a < (T)b ? a : (T)b; }
// As in the kernel, a zero-sized allocation fails
#define IONew(type, n) ((n) ? static_cast<type*>(calloc((n), sizeof(type))) : nullptr)
#define IODelete(p, type, n) ::free(p)
inline void bzero_(void* p, size_t n) { memset(p, 0, n); }

struct OSDictionary {};
struct OSSymbol { const char* s; bool isEqualTo(const char* o) const { return !strcmp(s, o); } };
struct OSObject {
    int refs = 1;
    virtual ~OSObject() {}
    void retain() { ++refs; }
    void release() { if (!--refs) free(); }
    virtual void free() { delete this; }
};
#define OSDeclareDefaultStructors(c) public: c() = default;
#define OSDeclareAbstractStructors(c) public: c() = default;
#define OSDefineMetaClassAndStructors(c, s)
#define OSDefineMetaClassAndAbstractStructors(c, s)
#define OSDynamicCast(c, o) dynamic_cast<c*>(o)
#define OSSafeReleaseNULL(p) do { if (p) { (p)->release(); (p) = nullptr; } } while (0)
#define OSMemberFunctionCast(type, self, fn) mockCast<type>(fn)
template <class To, class From> To mockCast(From f) { To t; static_assert(sizeof(From) >= sizeof(To), ""); memcpy(&t, &f, sizeof(To)); return t; }
inline SInt32 OSIncrementAtomic(volatile SInt32* p) { return (*p)++; }
inline SInt32 OSDecrementAtomic(volatile SInt32* p) { return (*p)--; }

struct OSNumber : OSObject {
    UInt32 v;
    static OSNumber* withNumber(UInt64 v, int) { auto* n = new OSNumber; n->v = (UInt32)v; return n; }
    UInt32 unsigned32BitValue() const { return v; }
};
struct OSArray : OSObject {
    std::vector<OSObject*> a;
    static OSArray* withCapacity(unsigned) { return new OSArray; }
    unsigned getCount() const { return (unsigned)a.size(); }
    OSObject* getObject(unsigned i) const { return i < a.size() ? a[i] : nullptr; }
    bool setObject(OSObject* o) { o->retain(); a.push_back(o); return true; }
    void removeObject(unsigned i) { a[i]->release(); a.erase(a.begin() + i); }
};
struct IOSimpleLock { int held = 0; };
typedef int IOInterruptState;
inline IOSimpleLock* IOSimpleLockAlloc() { return new IOSimpleLock; }
inline void IOSimpleLockFree(IOSimpleLock* l) { delete l; }
inline IOInterruptState IOSimpleLockLockDisableInterrupt(IOSimpleLock* l) { if (l->held++) abort(); return 0; }
inline void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock* l, IOInterruptState) { --l->held; }

struct IOMemoryMap : OSObject {
    std::vector<uint32_t>* mem;
    IOVirtualAddress getVirtualAddress() const { return (IOVirtualAddress)mem->data(); }
};
struct IOService;
typedef void (*IOInterruptAction)(OSObject*, void*, IOService*, int);
struct IOPMPowerState { unsigned long version, capabilityFlags, outputPowerCharacter, inputPowerRequirement, pad[8]; };
struct IOWorkLoop;

struct IOService : OSObject {
    IOService* provider = nullptr;
    // provider side
    std::map<int, std::vector<uint32_t>> bars;
    bool lineEnabled = false, lineRegistered = false;
    int lineDisables = 0;
    OSObject* lineTarget = nullptr; IOInterruptAction lineAction = nullptr;

    virtual bool init(OSDictionary*) { return true; }
    virtual bool start(IOService* p) { provider = p; return true; }
    virtual void stop(IOService*) {}
    virtual IOWorkLoop* getWorkLoop() const { return nullptr; }
    virtual IOReturn setPowerState(unsigned long, IOService*) { return 0; }
    virtual IOReturn callPlatformFunction(const OSSymbol*, bool, void*, void*, void*, void*) { return kIOReturnUnsupported; }
    virtual IOReturn getInterruptType(int, int* t) { *t = kIOInterruptTypeLevel; return 0; }
    virtual IOReturn registerInterrupt(int, OSObject* t, IOInterruptAction a, void* = nullptr) { lineRegistered = true; lineTarget = t; lineAction = a; return 0; }
    virtual IOReturn unregisterInterrupt(int) { lineRegistered = false; return 0; }
    virtual IOReturn enableInterrupt(int) { lineEnabled = true; return 0; }
    virtual IOReturn disableInterrupt(int) { lineEnabled = false; ++lineDisables; return 0; }
    IOMemoryMap* mapDeviceMemoryWithIndex(int i) {
        auto& m = bars[i];
        if (m.empty()) return nullptr;
        auto* map = new IOMemoryMap; map->mem = &m; return map;
    }
    const char* getName() const { return "mock"; }
    IOService* getProvider() const { return provider; }
    void registerService() {}
    void PMinit() {} void PMstop() {}
    void joinPMtree(IOService*) {}
    void registerPowerDriver(IOService*, IOPMPowerState*, unsigned long) {}
};
#define bzero(p, n) memset((p), 0, (n))

struct IOEventSource : OSObject {
    IOWorkLoop* loop = nullptr;
    IOWorkLoop* getWorkLoop() const { return loop; }
};
struct IOWorkLoop : OSObject {
    static IOWorkLoop* workLoop() { return new IOWorkLoop; }
    IOReturn addEventSource(IOEventSource* s) { s->retain(); s->loop = this; return 0; }
    IOReturn removeEventSource(IOEventSource* s) { s->loop = nullptr; s->release(); return 0; }
};
struct IOCommandGate : IOEventSource {
    typedef IOReturn (*Action)(OSObject*, void*, void*, void*, void*);
    OSObject* owner;
    static IOCommandGate* commandGate(OSObject* o) { auto* g = new IOCommandGate; g->owner = o; return g; }
    IOReturn runAction(Action a, void* x = 0, void* y = 0, void* z = 0, void* w = 0) { return a(owner, x, y, z, w); }
};
struct IOInterruptEventSource : IOEventSource {
    typedef void (*Action)(OSObject*, IOInterruptEventSource*, int);
    IOService* provider = nullptr; int intIndex = 0; bool enabled = false, explicitDisable = false;
    OSObject* owner = nullptr; Action action = nullptr;
    bool init(OSObject* o, Action a, IOService* p, int i) { owner = o; action = a; provider = p; intIndex = i; return true; }
    void disable() { enabled = false; }
};
