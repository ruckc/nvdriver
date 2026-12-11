"""Order of the GM107 boost attachment inside the legacy bring-up.

The kernel glue cannot be linked in a host test, so this checks the source of
`boot_maxwell_pascal_pre_gsp_inner` (src/nvidia/kernel/adapter_start.rs):

- a clock state kept from an earlier session is resolved (`gm107_boost_resolve`)
  right after the register lock is taken, before every engine stage and before
  the runtime is activated; a failure returns from the bring-up there;
- the session's own boost (`gm107_boost_start`) stays after the runtime
  activation, and it does not take or resolve a kept state.

The decisions themselves are unit-tested in nv_rs_core (gm107_p0_attach).
"""
import re
import unittest
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[2] / "src/nvidia/kernel/adapter_start.rs"


def function_body(text, name):
    start = text.index(f"fn {name}(")
    following = re.search(r"\n(?:#\[[^\n]*\]\n|///[^\n]*\n)*(?:pub(?:\([a-z]+\))? )?(?:unsafe )?fn ", text[start + 1:])
    return text[start:start + 1 + following.start()] if following else text[start:]


class Gm107BoostResolveOrderTests(unittest.TestCase):
    def setUp(self):
        self.text = SOURCE.read_text()
        self.bringup = function_body(self.text, "boot_maxwell_pascal_pre_gsp_inner")

    def test_kept_state_is_resolved_before_any_engine_stage(self):
        body = self.bringup
        lock = body.index("lease.lock_register_io()")
        resolve = body.index("gm107_boost_resolve(lease, &mut guard)?;")
        self.assertEqual(body.count("gm107_boost_resolve("), 1)
        self.assertLess(lock, resolve)
        # Nothing but comments and the cfg attribute between the lock and the resolution.
        between = body[body.index(";", lock) + 1:resolve]
        code = [line.strip() for line in between.splitlines()
                if line.strip() and not line.strip().startswith(("//", "#[cfg"))]
        self.assertEqual(code, [])
        for stage in ("acr_bootstrap_plan(", "pmu_pri_reset_mmio(", "exec_legacy_mmio_ops(",
                      "activate_legacy_runtime("):
            self.assertIn(stage, body)
            self.assertLess(resolve, body.index(stage), stage)

    def test_fresh_boost_stays_after_runtime_activation(self):
        body = self.bringup
        activate = body.index("activate_legacy_runtime(")
        start = body.index("gm107_boost_start(lease)")
        park = body.index("nv_rs_runtime_park_wait(pci)")
        stop = body.index("gm107_boost_stop(lease, &mut gm107_boost)")
        deactivate = body.index("deactivate_runtime(pci)")
        self.assertEqual(body.count("gm107_boost_start("), 1)
        self.assertTrue(activate < start < park < stop < deactivate)

    def test_boost_step_cannot_resolve_an_earlier_state(self):
        start = function_body(self.text, "gm107_boost_start")
        for forbidden in ("take_retained_gm107_p0", "resolve", "with_retained", ".verify(", ".stop("):
            self.assertNotIn(forbidden, start.split("{", 1)[1], forbidden)
        self.assertIn("Attachment::new(enabled, generation)", start)
        resolve = function_body(self.text, "gm107_boost_resolve")
        self.assertIn("take_retained_gm107_p0()", resolve)
        self.assertNotIn("nv_rs_gm107_p0_boost()", resolve)
        self.assertNotIn(".start(", resolve)


if __name__ == "__main__":
    unittest.main()
