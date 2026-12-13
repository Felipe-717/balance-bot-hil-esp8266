import unittest

import numpy as np

from robot import HILCommunicationError, HILLink


class FakeSerial:
    def __init__(self, replies):
        self.replies = list(replies)
        self.written = []
        self.timeout = 0.1
        self.closed = False

    def write(self, data):
        self.written.append(data)
        return len(data)

    def flush(self):
        pass

    def readline(self):
        return self.replies.pop(0) if self.replies else b""

    def close(self):
        self.closed = True


class HILProtocolTests(unittest.TestCase):
    def test_sends_state_and_accepts_matching_reply(self):
        port = FakeSerial([b"boot log\r\n", b"A,1,2.5,0\r\n"])
        link = HILLink("unused", serial_port=port)
        force, sequence, latency = link.command([0.1, -0.2, 0.03, 0.4])
        self.assertEqual((force, sequence), (2.5, 1))
        self.assertGreaterEqual(latency, 0)
        self.assertEqual(port.written, [b"S,1,0.1,-0.2,0.03,0.4\n"])

    def test_rejects_timeout_sequence_status_and_unsafe_force(self):
        for reply in (b"", b"A,2,1,0\n", b"A,1,1,3\n", b"A,1,11,0\n", b"A,1,nan,0\n"):
            with self.subTest(reply=reply):
                link = HILLink("unused", serial_port=FakeSerial([reply]))
                with self.assertRaises(HILCommunicationError):
                    link.command(np.zeros(4))

    def test_rejects_invalid_state_before_writing(self):
        port = FakeSerial([])
        link = HILLink("unused", serial_port=port)
        with self.assertRaises(ValueError):
            link.command([0, float("nan"), 0, 0])
        self.assertEqual(port.written, [])

    def test_selects_model_with_acknowledged_sequence(self):
        port = FakeSerial([b"R,1,3D,0,experimental\n", b"A,2,1.2,0\n"])
        link = HILLink("unused", serial_port=port)
        self.assertEqual(link.select_model("3D"), "experimental")
        self.assertEqual(link.command(np.zeros(4))[0], 1.2)
        self.assertEqual(port.written[0], b"M,1,3D\n")

    def test_rejects_unavailable_or_wrong_model(self):
        for reply in (b"", b"R,1,2D,3,unavailable\n", b"R,2,3D,0,experimental\n"):
            with self.subTest(reply=reply):
                link = HILLink("unused", serial_port=FakeSerial([reply]))
                with self.assertRaises(HILCommunicationError):
                    link.select_model("3D")

    def test_legacy_firmware_is_accepted_only_for_2d(self):
        link = HILLink("unused", serial_port=FakeSerial([b"A,0,0.000000,1\n"]))
        self.assertEqual(link.select_model("2D"), "legacy")
        link = HILLink("unused", serial_port=FakeSerial([b"A,0,0.000000,1\n"]))
        with self.assertRaises(HILCommunicationError):
            link.select_model("3D")


if __name__ == "__main__":
    unittest.main()
