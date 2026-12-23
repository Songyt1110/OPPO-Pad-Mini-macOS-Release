// SPDX-License-Identifier: BSD-2-Clause-Patent
// MobileGestalt asks the service AppleDiagnosticDataAccessReadOnly for the factory data block ("SysCfg") and waits 5 s for the service to
// appear, once per process. The tablet has no such data and Apple's driver for it is not in this kernel collection. A service of that class
// name with an empty block (24 bytes 0xff) ends the wait at once; the answer is "nothing there".
// Found by yzddmr6/onepluspad-2pro-macos (d16d71c2, BSD-2-Clause-Patent). Off with the boot argument opd-syscfg=0.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <pexpert/pexpert.h>
#include <string.h>

class AppleDiagnosticDataAccessReadOnly : public IOService {
    OSDeclareDefaultStructors(AppleDiagnosticDataAccessReadOnly)
};
#define super IOService
OSDefineMetaClassAndStructors(AppleDiagnosticDataAccessReadOnly, IOService)

extern "C" void opd2515_syscfg_publish(void) {
    unsigned on = 1;
    if (PE_parse_boot_argn("opd-syscfg", &on, sizeof(on)) && !on) return;
    uint8_t blank[24];
    memset(blank, 0xff, sizeof(blank));
    IOService *parent = IOService::getResourceService();
    OSData *data = OSData::withBytes(blank, sizeof(blank));
    AppleDiagnosticDataAccessReadOnly *service = OSTypeAlloc(AppleDiagnosticDataAccessReadOnly);
    const bool ok = service && parent && data && service->init() && service->setProperty("AppleDiagnosticDataSysCfg", data) && service->attach(parent);
    if (ok) service->registerService();
    else OSSafeReleaseNULL(service);
    IOLog("opd2515: SysCfg service %s\n", ok ? "published" : "not published");
    OSSafeReleaseNULL(data);
}
