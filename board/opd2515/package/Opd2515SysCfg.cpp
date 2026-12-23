// SPDX-License-Identifier: BSD-2-Clause-Patent
// MobileGestalt asks the service AppleDiagnosticDataAccessReadOnly for the factory data block ("SysCfg") and waits 5 s for the service to
// appear, once per process. The tablet has no such data, and Apple's own driver for it (it is in the kernel collection) finds no memory to
// serve. Publish an instance of Apple's class with an empty block (24 bytes 0xff): the wait ends at once and the answer is "nothing there".
// Found by yzddmr6/onepluspad-2pro-macos (d16d71c2, BSD-2-Clause-Patent). Off with the boot argument opd-syscfg=0.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <libkern/OSKextLib.h>
#include <pexpert/pexpert.h>
#include <string.h>

namespace {

const char kClass[] = "AppleDiagnosticDataAccessReadOnly";
const char kBundle[] = "com.apple.driver.AppleDiagnosticDataAccessReadOnly";

void publish(void *, wait_result_t) {
    const OSSymbol *name = OSSymbol::withCString(kClass);
    for (unsigned t = 0; name && t < 150u && !OSMetaClass::getMetaClassWithName(name); ++t) {
        if (t % 10u == 0u) (void)OSKextLoadKextWithIdentifier(kBundle);   // its class only exists once it is loaded
        IOSleep(200);
    }
    uint8_t blank[24];
    memset(blank, 0xff, sizeof(blank));
    OSObject *object = name ? OSMetaClass::allocClassWithName(name) : nullptr;
    IOService *service = OSDynamicCast(IOService, object);
    IOService *parent = IOService::getResourceService();
    OSData *data = OSData::withBytes(blank, sizeof(blank));
    const bool ok = service && parent && data && service->init() && service->setProperty("AppleDiagnosticDataSysCfg", data) && service->attach(parent);
    if (ok) service->registerService();
    else OSSafeReleaseNULL(object);
    IOLog("opd2515: SysCfg service %s\n", ok ? "published" : "not published");
    OSSafeReleaseNULL(data);
    OSSafeReleaseNULL(name);
    thread_terminate(current_thread());
}

}  // namespace

extern "C" void opd2515_syscfg_publish(void) {
    unsigned on = 1;
    if (PE_parse_boot_argn("opd-syscfg", &on, sizeof(on)) && !on) return;
    thread_t thread = THREAD_NULL;
    if (kernel_thread_start(publish, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
