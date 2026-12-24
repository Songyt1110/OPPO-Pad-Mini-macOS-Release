# SPDX-License-Identifier: BSD-2-Clause-Patent
# Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
"""Regression cases for XNU sysctl retry and internal syscall return codes."""
from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import preflight_audit as audit


class SysctlErrnoAuditTest(unittest.TestCase):
    def scan(self, files: dict[str, str]) -> list[str]:
        with tempfile.TemporaryDirectory() as tmp:
            package = Path(tmp)
            for name, source in files.items():
                path = package / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(source)
            return audit._audit_sysctl_eagain(package)

    def test_current_package(self):
        self.assertEqual(audit._audit_sysctl_eagain(audit.PKG_DIR), [])

    def test_sysctl_proc_follows_seventh_argument_and_its_helpers(self):
        for token in ("EAGAIN", "EWOULDBLOCK", "ERESTART", "EJUSTRETURN"):
            with self.subTest(token=token):
                errors = self.scan({
                    "nodes.c": """
SYSCTL_PROC(_kern, OID_AUTO, display, CTLTYPE_INT | CTLFLAG_RW,
            get_context(1, 2), sizeof(int), &control, "I", "Display, status");
static int display(void) { return EAGAIN; }
""",
                    "control.c": "int control(HANDLER_ARGS) { return result(); }",
                    "result.h": f"inline errno_t result(void) {{ return {token}; }}",
                })
                self.assertEqual(len(errors), 1)
                self.assertIn(f"result.h:1: result() uses {token}", errors[0])

    def test_callbacks_and_error_mappers(self):
        for name in ("sysctlIdleRequest", "rejectIdle", "finishWakeWithoutTransition", "renderError"):
            with self.subTest(name=name):
                errors = self.scan({"driver.cpp": f"""static int {name}(int why)
{{
    if (!why) {{ return 0; }}
    return why == Invalid ? EINVAL :
        EAGAIN;
}}
"""})
                self.assertEqual(len(errors), 1)
                self.assertIn("driver.cpp:5", errors[0])
                self.assertIn(name, errors[0])
                self.assertIn("EAGAIN", errors[0])

    def test_c_handler_and_errno_variable(self):
        errors = self.scan({"nested/bt.c": """
static int qbt_sysctl_handler(struct sysctl_oid *oid, void *arg, int n,
                              struct sysctl_req *req) {
    int err = EAGAIN;
    return err;
}
"""})
        self.assertEqual(len(errors), 1)
        self.assertIn("nested/bt.c:4", errors[0])

    def test_indirect_return_across_files(self):
        errors = self.scan({
            "handler.cpp": "int sysctlExample() { return enqueue(); }",
            "worker.cpp": 'extern "C" int enqueue() { return failure<int>(); }',
            "inc/result.h": "template<class T> inline int failure() { return EAGAIN; }",
        })
        self.assertEqual(len(errors), 1)
        self.assertIn("inc/result.h:1", errors[0])
        self.assertIn("failure", errors[0])

    def test_handler_signature_and_darwin_alias(self):
        errors = self.scan({"handler.c": "int example(SYSCTL_HANDLER_ARGS) { return EWOULDBLOCK; }"})
        self.assertEqual(len(errors), 1)
        self.assertIn("EWOULDBLOCK", errors[0])

    def test_registered_handler_and_template_callback(self):
        errors = self.scan({"driver.cpp": """
int readValue() { return busy ? EAGAIN : 0; }
int setValue(int n) { return -EAGAIN; }
void install() {
    oid.oid_handler = readValue;
    regChild(sysctlSleepControl<int, getValue, setValue>);
}
"""})
        self.assertEqual(len(errors), 2)
        self.assertIn("readValue", errors[0])
        self.assertIn("setValue", errors[1])

    def test_safe_handling_and_unrelated_io(self):
        self.assertEqual(self.scan({"driver.cpp": """
int sysctlRead(int err) {
    // return EAGAIN;
    log("} return EAGAIN;");
    /* { return EAGAIN; */
    switch (err) { case EAGAIN: return EBUSY; }
    if (ERESTART == err || err == EJUSTRETURN) return EINTR;
    return err == EWOULDBLOCK ? EBUSY : err;
}
int bt_cdev_read() { return EAGAIN; }
int suspend() { return -EAGAIN; }
"""}), [])


if __name__ == "__main__":
    unittest.main()
