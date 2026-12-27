"""Linux PTY smoke test, no hardware or third-party packages required."""
import json
import os
from pathlib import Path
import pty
import signal
import subprocess
import sys
import tempfile
import time
import unittest

import gpib_log


def rows(log, count):
    for _ in range(300):
        if log.exists():
            lines = log.read_bytes().splitlines(keepends=True)
            if len(lines) >= count and lines[-1].endswith(b"\n"):
                return [json.loads(line) for line in lines]
        time.sleep(0.01)
    raise RuntimeError("no complete record received")


class ReceiverTest(unittest.TestCase):
    def test_snapshot_without_ring_sequence(self):
        snap = gpib_log.parse(b"G1 epoch=7 us=10 ev=SNAPSHOT id=1 reason=IFC wait=NDAC")
        self.assertEqual(snap["wait"], "NDAC")
        self.assertNotIn("seq", snap)
        with self.assertRaises((KeyError, ValueError)):
            gpib_log.parse(b"G1 epoch=7 us=10 ev=STALL action=2")

    def test_late_block_ack(self):
        sample = Path(__file__).with_name("resource_ack.txt")
        frames = [gpib_log.parse(line) for line in sample.read_bytes().splitlines()]
        self.assertEqual([f["seq"] for f in frames if "seq" in f], list(range(18)))
        self.assertEqual([f["ba"] for f in frames if f["ev"] == "HEARTBEAT"], [1, 0])
        events = {f["ev"]: f for f in frames}
        self.assertEqual(events["MBX_WAIT"]["age_us"], 12000)
        self.assertEqual(events["ACK_WAIT"]["kind"], 2)
        self.assertEqual(events["ACK_WAIT"]["us"] - events["BLOCK_READY"]["us"], 1000000)
        self.assertEqual(events["ACK_REJECT"]["gen"], events["BLOCK_HOLD"]["gen"])

    def test_api_query(self):
        sample = Path(__file__).with_name("api_query.txt")
        frames = [gpib_log.parse(line) for line in sample.read_bytes().splitlines()]
        self.assertEqual([f["req"] for f in frames if f["ev"] == "API_OWNER"], [4, 5])
        self.assertEqual([f["req"] for f in frames if f["ev"] == "API_RELEASE"], [4, 5])
        failure, = [f for f in frames if f["ev"] == "API_FAIL"]
        self.assertEqual((failure["req"], failure["reason"]), (5, "TIMEOUT"))
        self.assertEqual(failure["visa_hint_name"], "VI_ERROR_TMO")
        self.assertNotIn("visa_status", failure)
        snapshot, = [f for f in frames if f["ev"] == "SNAPSHOT"]
        self.assertEqual(snapshot["wait"], "DAV")

    def test_module_error(self):
        sample = Path(__file__).with_name("module_error.txt")
        frames = [gpib_log.parse(line) for line in sample.read_bytes().splitlines()]
        self.assertEqual([f["seq"] for f in frames], list(range(len(frames))))
        error, = [f for f in frames if f["ev"] == "SCPI_ERROR"]
        self.assertEqual((error["code"], error["msg"], error["offset"]), (-222, 1, 21))
        self.assertEqual(frames[error["seq"] - 1]["header"], "*ESE")
        self.assertEqual(frames[error["seq"] + 1]["mss"], 1)
        self.assertEqual([f["sent"] for f in frames if f["ev"] == "MSG_OUT"], [0, 1, 3])
        self.assertEqual(frames[-1]["stb"], 0)

    def test_bad_control_frame_keeps_receiver_and_sequence_alive(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "gpib.jsonl"
            sample = (b"G1 epoch=3 us=1 seq=7 lost=0 ev=RESULT\n"
                      b"G1 epoch=3 us=2 ev=HEARTBEAT seq=bad\n"
                      b"G1 epoch=3 us=3 ev=SNAPSHOT seq=99 lost=0\n"
                      b"G1 epoch=3 us=4 ev=HEARTBEAT lost=1\n"
                      b"G1 epoch=3 us=5 ev=HEARTBEAT\n"
                      b"G1 epoch=3 us=6 seq=8 lost=0 ev=RESULT\n"
                      b"G1 epoch=3 us=7 seq=9")
            subprocess.run([sys.executable, gpib_log.__file__, "-", str(log)],
                           input=sample, check=True, timeout=5)
            data = [r["data"] for r in rows(log, 7)]
            self.assertEqual([d["ev"] for d in data],
                             ["RESULT", "BAD_LINE", "BAD_LINE", "BAD_LINE",
                              "HEARTBEAT", "RESULT", "TRUNCATED"])
            self.assertNotIn("seq_restart", data[5])
            self.assertNotIn("observed_gap", data[5])

    def test_serial_hangup(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "gpib.jsonl"
            master, slave = pty.openpty()
            task = subprocess.Popen([sys.executable, gpib_log.__file__,
                                     os.ttyname(slave), str(log)], stderr=subprocess.PIPE)
            try:
                rows(log, 1)
                os.write(master, b"G1 epoch=7 us=1 ev=HEARTBEAT\n")
                rows(log, 2)
                os.close(master)
                master = None
                _, err = task.communicate(timeout=5)
                self.assertNotEqual(task.returncode, 0)
                self.assertNotIn(b"Traceback", err)
                self.assertEqual(rows(log, 3)[2]["data"]["ev"], "DISCONNECTED")
            finally:
                if task.poll() is None:
                    task.kill()
                    task.communicate()
                if master is not None:
                    os.close(master)
                os.close(slave)

    def test_serial(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "gpib.jsonl"
            master, slave = pty.openpty()
            task = subprocess.Popen([sys.executable, gpib_log.__file__,
                                     os.ttyname(slave), str(log)])
            try:
                self.assertEqual(rows(log, 1)[0]["data"]["ev"], "OPEN")
                os.write(master, b"broken\n" + b"x"*500 + b"\nG1 epoch=3 us=81 seq=2 ")
                os.write(master, b"lost=0 ev=RESULT reason=TIMEOUT visa_hint=VI_ERROR_TMO "
                         b"code=0xBFFF0015\r\nG1 epoch=3 us=90 seq=7 lost=3 "
                         b"ev=VISA tag=20 visa_status=0xBFFF005F\r\n"
                         b"G1 epoch=3 us=1000000 ev=HEARTBEAT\r\n")
                data = [r["data"] for r in rows(log, 6)]
                self.assertEqual([d["ev"] for d in data[1:]], [
                    "BAD_LINE", "BAD_LINE", "RESULT", "VISA", "HEARTBEAT"])
                self.assertNotIn("visa_status", data[3])
                self.assertEqual(data[4]["observed_gap"], 4)
                self.assertEqual(data[4]["visa_name"], "VI_ERROR_NLISTENERS")
                gpib_log.record_visa(log, "viRead", -1073807339, 20)
                host = rows(log, 7)[6]
                self.assertEqual(host["source"], "visa_host")
                self.assertEqual(host["data"]["visa_status"], "0xBFFF0015")
                self.assertEqual(host["data"]["visa_name"], "VI_ERROR_TMO")
            finally:
                task.send_signal(signal.SIGINT)
                task.wait(timeout=3)
                os.close(master)
                os.close(slave)
            self.assertEqual(task.returncode, 0)


if __name__ == "__main__":
    unittest.main()
