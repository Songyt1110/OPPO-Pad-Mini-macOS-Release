// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
// Gate C macOS host test for OPDUnlockSystem.h HidTouchModeGuard opt-in VM Mock Bridge
// (`OPD_UNLOCK_MOCK_HID_PATH`): verifies standard spaced/reordered JSON parsing, atomic
// read/write round-trip, symlink rejection (root safety), and non-ENOENT error propagation.

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <unistd.h>

#include "../tools/tablet/OPDUnlock/OPDUnlockSystem.h"

int main() {
    char dirTmpl[] = "/tmp/opd-unlock-mock-XXXXXX";
    char *td = mkdtemp(dirTmpl);
    assert(td != nullptr);
    const std::string dir(td);
    const std::string mockPath = dir + "/hid.json";
    const std::string symTarget = dir + "/target.txt";
    const std::string symPath = dir + "/evil_link.json";

    // 1. Fresh missing file (ENOENT) defaults cleanly to kModeTrackpad.
    assert(setenv("OPD_UNLOCK_MOCK_HID_PATH", mockPath.c_str(), 1) == 0);
    opd_unlock_sys::HidTouchModeGuard guard;
    uint32_t mode = 99u;
    opd2515_touch::GestureConfig cfg = {};
    assert(guard.readMode(mode, &cfg));
    assert(mode == opd2515_touch::kModeTrackpad);

    // 2. Standard Python-formatted JSON with spaces & reordered keys parses accurately!
    {
        std::ofstream f(mockPath);
        f << "{ \"dyn_vol\": 0, \"rot\": 270, \"mode\": 1, \"rot_lock\": 1, \"auto_rot\": 0 }\n";
    }
    assert(guard.readMode(mode, &cfg));
    assert(mode == 1u);
    assert(cfg.displayRotation == 3u); // 270 / 90
    assert(!cfg.autoRotateEnable);
    assert(cfg.rotationLocked);
    assert(!cfg.dynamicVolumeKeys);

    // 3. Atomic writeMode + writeRotation round-trip preserves fields.
    assert(guard.writeMode(opd2515_touch::kModeTouch));
    assert(guard.writeRotation(90u, true, false, true));
    assert(guard.readMode(mode, &cfg));
    assert(mode == opd2515_touch::kModeTouch);
    assert(cfg.displayRotation == 1u);
    assert(cfg.autoRotateEnable);
    assert(!cfg.rotationLocked);
    assert(cfg.dynamicVolumeKeys);

    // 4. Root symlink safety: symlink target MUST NOT be read or overwritten!
    {
        std::ofstream tf(symTarget);
        tf << "DO_NOT_TOUCH\n";
    }
    assert(symlink(symTarget.c_str(), symPath.c_str()) == 0);
    assert(setenv("OPD_UNLOCK_MOCK_HID_PATH", symPath.c_str(), 1) == 0);
    assert(!guard.readMode(mode, &cfg));
    assert(!guard.writeMode(opd2515_touch::kModeTouch));
    {
        std::ifstream tf(symTarget);
        std::string content;
        std::getline(tf, content);
        assert(content == "DO_NOT_TOUCH");
    }

    // 5. Directory path (EISDIR, non-ENOENT) MUST fail rather than silently returning defaults.
    assert(setenv("OPD_UNLOCK_MOCK_HID_PATH", dir.c_str(), 1) == 0);
    assert(!guard.readMode(mode, &cfg));

    unsetenv("OPD_UNLOCK_MOCK_HID_PATH");
    unlink(mockPath.c_str());
    unlink(symPath.c_str());
    unlink(symTarget.c_str());
    rmdir(dir.c_str());

    std::printf("PASS: unlock_mock_hid_host_test (5/5 suites: ENOENT, spaced/reordered JSON, atomic R/W, symlink block, EISDIR)\n");
    return 0;
}
