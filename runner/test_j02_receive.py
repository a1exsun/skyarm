"""Synthetic wire records. Never submit mock data to the binary model loader."""

import hashlib
import io
import unittest

from runner import j02_receive as wire


def packet(xml=b"a", model=b"b"):
    return b"J02MJB014.1.0" + len(xml).to_bytes(4, "big") + len(model).to_bytes(4, "big") + xml + model


def digest(data):
    return hashlib.sha256(data).hexdigest()


class ShortReader(io.BytesIO):
    def read(self, n):
        return super().read(min(n, 2))


class TestReceive(unittest.TestCase):
    def test_binary_and_utf8_short_reads(self):
        initial = "原纸\r\n"
        binary = b"\0\xff\x01"
        data = packet(initial.encode(), binary)
        self.assertEqual(wire.unpack(ShortReader(data), digest(data)), (initial, binary))

    def test_pin_precedes_decoding_and_loading(self):
        data = packet(b"\xff")
        for pin in (digest(packet()), digest(data).upper(), True, None, "f" * 63):
            with self.assertRaisesRegex(ValueError, "invalid private model delivery"):
                wire.receive(io.BytesIO(data), pin)

    def test_exact_lengths_and_one_envelope(self):
        data = packet()
        for bad in (
            b"",
            data[:-1],
            data + b"x",
            data + data,
            packet(b""),
            packet(model=b""),
            packet(b"\xff"),
            packet(b"\0"),
            data.replace(b"4.1.0", b"4.1.1"),
            b"X" + data[1:],
            data[:13] + (wire.MAX_XML + 1).to_bytes(4, "big") + data[17:],
            data[:17] + (wire.MAX_MODEL + 1).to_bytes(4, "big") + data[21:],
        ):
            with self.assertRaises(ValueError):
                wire.unpack(io.BytesIO(bad), digest(bad))
