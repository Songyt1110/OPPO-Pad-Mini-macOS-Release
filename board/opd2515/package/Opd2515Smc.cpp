// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515 / SM8845P): stand-in for Apple's SMC, so that System Settings > Battery offers all three energy modes.
// What it answers and why: Opd2515SmcProto.h. macOS keeps the chosen mode itself; opd-tuned passes it on (kern.opd2515.power_mode).
//
// IOUSBHostFamily would take any AppleSMC for Apple's own class when the device tree's product node has "usb-c-smc-pwr" (ours has not);
// then nothing is published.
#include "Opd2515SmcProto.h"

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/OSKextLib.h>
#include <mach/kmod.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
void opd2515_smc_static_init(void) __asm__("__GLOBAL__sub_I_Opd2515Smc.cpp");
void sm8845_usbcon_printf(const char *fmt, ...) __printflike(1, 2);
void opd2515_smc_publish(void);
}

class AppleSMC : public IOService {
    OSDeclareDefaultStructors(AppleSMC)
};
OSDefineMetaClassAndStructors(AppleSMC, IOService)

class AppleSMCClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleSMCClient)

    static IOReturn sNothing(OSObject *, void *, IOExternalMethodArguments *) { return kIOReturnSuccess; }
    static IOReturn sCall(OSObject *, void *, IOExternalMethodArguments *a) {
        return opd2515_smc::answer(static_cast<const uint8_t *>(a->structureInput), a->structureInputSize,
                                   static_cast<uint8_t *>(a->structureOutput), a->structureOutputSize) ? kIOReturnSuccess : kIOReturnBadArgument;
    }

public:
    bool initWithTask(task_t owner, void *token, UInt32 type) override {
        // Type 1: IOKit.framework and powerd. Type 0 (brightness, thermal services) finds no SMC, as before.
        if (type != 1u || !IOUserClient::initWithTask(owner, token, type)) return false;
        setProperty("IOUserClientDefaultLocking", kOSBooleanTrue);
        return true;
    }
    bool start(IOService *provider) override { return OSDynamicCast(AppleSMC, provider) != nullptr && IOUserClient::start(provider); }
    IOReturn clientClose(void) override {
        if (getProvider() != nullptr) terminate();
        return kIOReturnSuccess;
    }
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *, OSObject *, void *) override {
        static const IOExternalMethodDispatch kMethods[3] = {
            { &AppleSMCClient::sNothing, 0, 0, 0, 0 },   // open
            { &AppleSMCClient::sNothing, 0, 0, 0, 0 },   // close
            { &AppleSMCClient::sCall, 0, kIOUCVariableStructureSize, 0, kIOUCVariableStructureSize },
        };
        if (selector >= 3u) return kIOReturnUnsupported;
        return IOUserClient::externalMethod(selector, args, const_cast<IOExternalMethodDispatch *>(&kMethods[selector]), this, nullptr);
    }
};
OSDefineMetaClassAndStructors(AppleSMCClient, IOUserClient)

extern "C" void opd2515_smc_publish(void) {
    static bool tried = false;
    if (tried) return;
    tried = true;
    IORegistryEntry *product = IORegistryEntry::fromPath("/product", gIODTPlane);
    const bool taken = product && product->getProperty("usb-c-smc-pwr") != nullptr;
    OSSafeReleaseNULL(product);
    IOService *parent = IOService::getResourceService();
    void *handle = (taken || !parent) ? nullptr : OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { sm8845_usbcon_printf("[smc] energy modes: not published (%s)\r\n", taken ? "usb-c-smc-pwr" : "no parent"); return; }
    opd2515_smc_static_init();
    if (OSMetaClass::postModLoad(handle) != 0) { sm8845_usbcon_printf("[smc] energy modes: postModLoad failed\r\n"); return; }
    AppleSMC *svc = OSTypeAlloc(AppleSMC);
    bool attached = false;
    if (svc && svc->init() && (attached = svc->attach(parent)) && svc->start(parent)) {
        svc->setProperty("IOUserClientClass", "AppleSMCClient");
        svc->registerService();
        sm8845_usbcon_printf("[smc] energy modes: High Power offered to macOS\r\n");
    } else {
        if (attached) svc->detach(parent);
        sm8845_usbcon_printf("[smc] energy modes: publish failed\r\n");
    }
    OSSafeReleaseNULL(svc);
}
