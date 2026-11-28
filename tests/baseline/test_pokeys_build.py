"""Regression check: lost ACKs must not trigger vendor-level motion replay."""
import importlib.util
import json
from pathlib import Path
import subprocess
import unittest

ROOT = Path(__file__).resolve().parents[1]


class VendorPatchTests(unittest.TestCase):
    @unittest.skipUnless((ROOT / "native/bin/pokeys-transport-test.exe").exists(), "Native transport test not built")
    def test_compiled_transport_never_retransmits_lost_ack(self):
        # This binary binds and connects exclusively to 127.0.0.1. The mock TCP
        # peer never ACKs either packet, and counts all bytes actually received.
        result = subprocess.run([str(ROOT / "native/bin/pokeys-transport-test.exe")],
                                capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        report = json.loads(result.stdout)
        self.assertEqual(report["peer"], "127.0.0.1")
        self.assertEqual(report["standard_bytes"], 64)
        self.assertEqual(report["multipart_bytes"], 512)
        self.assertIn('stage=send ',report['send_error'])
        self.assertIn('wsa=10038 ',report['send_error'])
        self.assertIn('tx=1/-1 ',report['send_error'])
        self.assertEqual(len(report["cases"]), 39)
        for case in report["cases"]:
            with self.subTest(case=case["name"]):
                self.assertTrue(case["passed"], case)
                self.assertEqual(case["result"], case["expected"])
                self.assertEqual(case["request_bytes"], 512 if case["name"].startswith("multipart") else 64)
                diagnostic=case['diagnostic']
                self.assertIn('tx=1/', diagnostic)
                self.assertIn('wsa=0', diagnostic)
                if case['expected']==0:
                    self.assertIn('stage=ok ', diagnostic)
                    self.assertIn('bytes=64 ', diagnostic)
                if case['name']=='status_bad_id':
                    self.assertIn('stage=header_id ', diagnostic)
                if case['name']=='status_bad_echo':
                    self.assertIn('stage=status_echo ', diagnostic)
                if case['name']=='multipart_bad_checksum':
                    self.assertIn('stage=checksum ', diagnostic)
                if case['name']=='status_partial_close':
                    self.assertIn('stage=recv_closed ', diagnostic)
                    self.assertIn('bytes=32 ', diagnostic)
                if case['name'] in ('status_late_reply','status_whole_deadline','multipart_slow_drip'):
                    self.assertRegex(diagnostic,r'stage=(select_timeout|select_ready_late|before_select_deadline|recv_late) ')
                if case['name'] in ('idle_ready_late_full','idle_recv_late_full'):
                    self.assertIn('idle_final=1', diagnostic)
                    self.assertLess(case['elapsed_us'], 150000)
                if case['name']=='idle_ready_late_partial':
                    self.assertIn('stage=idle_late_partial ', diagnostic)
                    self.assertIn('bytes=32 ', diagnostic)
                    self.assertIn('sel=1/1 recv=1/32 ', diagnostic)
                if case['name'] in ('idle_ready_over_age','idle_whole_age_includes_send','idle_recv_over_age'):
                    self.assertIn('stage=idle_age_limit ', diagnostic)
                if case['name']=='idle_ready_bad_checksum':
                    self.assertIn('stage=checksum ', diagnostic)
                if case['name']=='idle_ready_bad_id':
                    self.assertIn('stage=header_id ', diagnostic)
                if case['name']=='idle_ready_bad_echo':
                    self.assertIn('stage=status_echo ', diagnostic)
                if case['name'] in ('motion_status_ready_late','multipart_ready_late'):
                    self.assertIn('stage=select_ready_late ', diagnostic)
                    self.assertIn('bytes=0 ', diagnostic)
                    self.assertIn('sel=1/1 recv=0/0 ', diagnostic)
                if case['name'] in ('multipart_bounded_ready','multipart_bounded_recv'):
                    self.assertIn('motion_final=1',diagnostic)
                    self.assertLess(case['elapsed_us'],50000)
                    self.assertEqual(len(case['select_waits_us']),1)
                    self.assertLessEqual(case['select_waits_us'][0],20000)
                if case['name']=='multipart_bounded_partial':
                    self.assertIn('stage=motion_late_partial ',diagnostic)
                    self.assertIn('sel=1/1 recv=1/32 ',diagnostic)
                if case['name'] in ('multipart_bounded_over_age','multipart_bounded_recv_over_age'):
                    self.assertIn('stage=motion_ready_age_limit ',diagnostic)
                if case['name'] in ('status_cannot_borrow_motion_budget','multipart_no_budget_late'):
                    self.assertIn('stage=select_ready_late ',diagnostic)
                    self.assertIn('recv=0/0 ',diagnostic)
                if case['name']=='idle_fragments_keep_deadline':
                    self.assertIn('bytes=32 ', diagnostic)
                    self.assertIn('stage=select_timeout ', diagnostic)
                if 'early_select_zero' in case['name'] or 'early_zero_deadline' in case['name']:
                    waits=case['select_waits_us']
                    self.assertGreaterEqual(len(waits),3)
                    self.assertLessEqual(waits[0],20000)
                    self.assertLess(waits[1],waits[0]-500)
                    self.assertLess(waits[2],waits[1]-500)
                    if 'deadline' in case['name']:
                        self.assertEqual(case['select_zero_returns'],3)
                        self.assertEqual(len(waits),3)  # No fourth wait after expiry.
                        self.assertIn('stage=select_timeout ',diagnostic)
                        self.assertIn('bytes=0 ',diagnostic)
                        self.assertIn('sel=3/0 recv=0/0 ',diagnostic)
                    else:
                        self.assertEqual(case['select_zero_returns'],2)

    def test_exact_upstream_transport_guards(self):
        spec = importlib.util.spec_from_file_location("pokeys_build", ROOT / "native/pokeys_build.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        paths = module.patched_sources()
        sockets = next(p for p in paths if p.name == "PoKeysLibCoreSockets.c").read_text()
        usb = next(p for p in paths if p.name == "PoKeysLibCore.c").read_text()
        self.assertNotIn("if (retries2++ > device->sendRetries)", sockets)
        self.assertEqual(sockets.count("if (retries2++ >= device->sendRetries)"), 3)
        self.assertEqual(sockets.count("result = PK_ReceiveEthernetResponse(device);"), 2)
        self.assertIn("(char *)device->response + received, 64 - received", sockets)
        self.assertIn("remaining = deadline - now", sockets)
        self.assertIn('device->socketTimeout == 100 && device->connectionParam == PK_ConnectionParam_TCP', sockets)
        self.assertIn('now - PK_TransportDiagnostic.started_us >= 150000u', sockets)
        self.assertNotIn('PK_TransportTestDelay', sockets)
        self.assertNotIn('PK_TransportTestSelect', sockets)
        self.assertEqual(sockets.count("if (nrOfDetectedBoards >= 16) break;"), 2)
        self.assertNotIn("while (retries++ < 2)", usb)
        self.assertEqual(usb.count("while (retries++ < 1)"), 2)
        self.assertIn("hid_read_timeout(devHandle, device->response, 65, 20)", usb)
        # At zero retries, the condition is true on the first failure.
        retries, configured = 0, 0
        self.assertTrue(retries >= configured)

    def test_unknown_vendor_revision_fails_the_patch(self):
        spec = importlib.util.spec_from_file_location("pokeys_build", ROOT / "native/pokeys_build.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with self.assertRaisesRegex(RuntimeError, "Vendor source changed"):
            module.replace_exact("changed vendor", "original vendor", "patched vendor", 1)
        original = (ROOT / "vendor/PoKeysLib/PoKeysLibCoreSockets.c").read_text(encoding="utf-8-sig")
        with self.assertRaisesRegex(RuntimeError, "response reader changed"):
            module.patch_response_reader(original.replace("if (result == 0 || result == -1)", "if (result < 1)"))


if __name__ == "__main__":
    unittest.main()
