"""Wire checks without a model or subprocess."""

import unittest

import three_pipe as pipe


class Wire(unittest.TestCase):
    def test_header(self):
        self.assertEqual(pipe.header("纸".encode(), 1, "4.1.0", "4.1.0"), b"J02MJB014.1.0\0\0\0\3\0\0\0\1")
        self.assertEqual(pipe.header(b"x", 192 << 20, "4.1.0", "4.1.0")[-4:], b"\x0c\0\0\0")
        for bad in (0, True, -1, (192 << 20) + 1):
            with self.assertRaisesRegex(ValueError, "binary length"):
                pipe.header(b"x", bad, "4.1.0", "4.1.0")
        for bad in (b"", b"a\0b", b"x" * ((1 << 20) + 1)):
            with self.assertRaisesRegex(ValueError, "initial length"):
                pipe.header(bad, 1, "4.1.0", "4.1.0")

    def test_version(self):
        for a, b in (("4.1.1", "4.1.0"), ("4.1.0", "4.1.1"), ("4.1.1", "4.1.1")):
            with self.assertRaisesRegex(ValueError, "engine version"):
                pipe.header(b"x", 1, a, b)

    def test_response(self):
        pins = [bytes([i]) * 32 for i in range(3)]
        reply = b"".join(pins)
        pipe.compare(reply, *pins)
        for bad in (reply[:-1], reply + b"x", reply * 2):
            with self.assertRaisesRegex(ValueError, "reply length"):
                pipe.compare(bad, *pins)
        for offset, field in enumerate(("assembly", "home", "paper")):
            changed = bytearray(reply)
            changed[offset * 32] ^= 1
            with self.assertRaisesRegex(ValueError, field):
                pipe.compare(bytes(changed), *pins)

    def test_multiple_differences(self):
        with self.assertRaisesRegex(ValueError, "assembly, home, paper"):
            pipe.compare(bytes(96), *(b"x" * 32 for _ in range(3)))

    def test_precommit(self):
        with self.assertRaisesRegex(ValueError, "transport commitment"):
            pipe.transfer(b"altered", bytes(32))
