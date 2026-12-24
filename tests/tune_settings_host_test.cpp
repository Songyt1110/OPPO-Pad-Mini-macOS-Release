// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gate C host test (ASan+UBSan) of tools/tablet/opd-tuned/opd-settings.h: which values the settings daemon sends, against a driver that keeps
// what it was told when the daemon starts again.
#undef NDEBUG
#include <cassert>
#include <cstdio>

#include "../tools/tablet/opd-tuned/opd-settings.h"

namespace {

// One value of the driver and one run of the daemon.
struct Driver { long v = 0; bool refuses = false; unsigned writes = 0u; };
struct Daemon {
    long now = 0, stock = 0;
    int taken = 0;
    void look(Driver &d, const char *file, int settled) {
        const long want = opdSetting(file, "cpu.temp", 0, 101, stock);
        if (!opdMustSend(want, now, taken, settled, stock)) return;
        d.writes++;
        if (!d.refuses) d.v = want;
        now = want;
        taken = !d.refuses;
    }
};

void testRestart() {
    Driver d;
    Daemon first;
    first.look(d, "cpu.temp 100\n", 0);
    assert(d.v == 100);
    // It ends; the settings go back to stock meanwhile. The next run used to believe that the driver had the stock value.
    Daemon second;
    second.look(d, "", 1);
    assert(d.v == 0);
    const unsigned n = d.writes;
    second.look(d, "", 1);
    assert(d.writes == n);              // once
}

void testBoot() {
    // While the system starts the driver has the stock value for sure and its parts are not all there: only what differs is sent.
    Driver d;
    Daemon a;
    a.look(d, "cpu.wall 100\n", 0);
    assert(d.writes == 0u);
    a.look(d, "cpu.wall 100\n", 1);
    assert(d.writes == 1u);
}

void testRefused() {
    Driver d;
    d.v = 100;
    d.refuses = true;
    Daemon a;
    a.now = 100;
    a.look(d, "", 1);
    assert(d.v == 100 && d.writes == 1u);
    d.refuses = false;
    a.look(d, "", 1);                   // at the next change of any setting
    assert(d.v == 0);
}

} // namespace

int main() {
    testRestart();
    testBoot();
    testRefused();
    printf("tune_settings_host_test: ALL PASSED\n");
    return 0;
}
