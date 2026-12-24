from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts/control"))
from gearbox_client import Gearbox


class DiscoveryTests(unittest.TestCase):
    def setUp(self):
        self.now=0.
        self.gb=Gearbox.__new__(Gearbox)
        self.gb._machines={}
        self.gb.machines=Mock()
        self.row={"machine_id":"kubota","addr":"test-address","did":"test-did"}
        self.error=RuntimeError("operation timed out after 5s")
        clock=patch("gearbox_client.time.monotonic",side_effect=lambda:self.now)
        sleeper=patch("gearbox_client.time.sleep",side_effect=self.advance)
        wall=patch("gearbox_client.time.time",side_effect=AssertionError("use monotonic time"))
        for mock in (clock,sleeper,wall):
            mock.start()
            self.addCleanup(mock.stop)

    def advance(self,seconds):
        self.now+=seconds

    def timeout(self):
        self.advance(5)
        raise self.error

    def test_slow_loading_survives_transport_timeout(self):
        def listing():
            if self.gb.machines.call_count==1:
                self.timeout()
            return [] if self.gb.machines.call_count==2 else [self.row]
        self.gb.machines.side_effect=listing
        machine=self.gb.machine("kubota",timeout=90)
        self.assertEqual(machine.addr,"test-address")
        self.assertEqual(machine.did,"test-did")
        self.assertEqual(self.gb.machines.call_count,3)
        self.assertIs(self.gb.machine("kubota"),machine)
        self.assertEqual(self.gb.machines.call_count,3)

    def test_timeout_at_deadline_does_not_start_another_query(self):
        self.gb.machines.side_effect=self.timeout
        with self.assertRaisesRegex(RuntimeError,"did not appear within 5s") as raised:
            self.gb.machine("kubota",timeout=5)
        self.assertIs(raised.exception.__cause__,self.error)
        self.assertEqual(self.gb.machines.call_count,1)
        self.assertEqual(self.now,5)
        self.assertFalse(self.gb._machines)

    def test_absent_machine_uses_one_shared_polling_deadline(self):
        self.gb.machines.return_value=[]
        with self.assertRaisesRegex(RuntimeError,"did not appear within 0.5s"):
            self.gb.machine("kubota",timeout=.5)
        self.assertEqual(self.gb.machines.call_count,3)
        self.assertEqual(self.now,.5)

    def test_non_timeout_transport_failure_is_not_hidden(self):
        self.gb.machines.side_effect=RuntimeError("access denied")
        with self.assertRaisesRegex(RuntimeError,"access denied"):
            self.gb.machine("kubota",timeout=90)
        self.assertEqual(self.gb.machines.call_count,1)
        self.assertEqual(self.now,0)

    def test_provided_listing_needs_no_transport(self):
        machine=self.gb.machine("kubota",listing=[self.row])
        self.assertEqual(machine.addr,"test-address")
        self.gb.machines.assert_not_called()

    def test_zero_budget_still_allows_one_immediate_lookup(self):
        self.gb.machines.return_value=[self.row]
        self.assertEqual(self.gb.machine("kubota",timeout=0).namespace,"kubota")
        self.assertEqual(self.gb.machines.call_count,1)

    def test_interruption_propagates_without_retry(self):
        self.gb.machines.side_effect=KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            self.gb.machine("kubota",timeout=90)
        self.assertEqual(self.gb.machines.call_count,1)


if __name__=="__main__":
    unittest.main()
