import random
import unittest
import wban_packet as w


class TestPacket(unittest.TestCase):
    def rand_samples(self, t, n):
        if t == w.TYPE_PPG:
            return [(random.randrange(2**18), random.randrange(2**18)) for _ in range(n)]
        if t == w.TYPE_IMU:
            return [tuple(random.randrange(-32768, 32768) for _ in range(6)) for _ in range(n)]
        return [(random.randrange(4096),) for _ in range(n)]

    def test_roundtrip_all_types(self):
        for t, n in [(w.TYPE_PPG, 20), (w.TYPE_IMU, 16), (w.TYPE_SEMG, 100), (w.TYPE_ECG, 100)]:
            s = self.rand_samples(t, n)
            raw = w.pack_packet(2, t, 65535, 4_000_000_000, s)
            self.assertLessEqual(len(raw), w.MAX_NOTIFY)
            d = w.unpack_packet(raw)
            self.assertEqual((d["node_id"], d["type"], d["seq"], d["t0_us"], d["n"]), (2, t, 65535, 4_000_000_000, n))
            self.assertEqual(d["samples"], s)

    def test_header_is_9_bytes(self):
        self.assertEqual(w.HEADER.size, 9)

    def test_max_samples(self):
        self.assertEqual(w.MAX_SAMPLES, {0: 39, 1: 19, 2: 117, 3: 117})
        with self.assertRaises(ValueError):
            w.pack_packet(1, w.TYPE_IMU, 0, 0, self.rand_samples(w.TYPE_IMU, 20))

    def test_bad_size(self):
        raw = w.pack_packet(1, w.TYPE_SEMG, 0, 0, [(1,), (2,)])
        with self.assertRaises(ValueError):
            w.unpack_packet(raw[:-1])

    def test_loss_counter_with_wrap(self):
        c = w.LossCounter()
        for s in [65534, 65535, 0, 2, 3]:      # perdeu o seq=1
            c.update(1, w.TYPE_SEMG, s)
        self.assertEqual(c.lost[(1, w.TYPE_SEMG)], 1)
        self.assertAlmostEqual(c.loss_ratio(1, w.TYPE_SEMG), 1 / 6)

    def test_time_unwrap(self):
        u = w.TimeUnwrapper()
        self.assertEqual(u.unwrap(1, 4_294_000_000), 4_294_000_000)
        self.assertEqual(u.unwrap(1, 1000), 1000 + 2**32)


if __name__ == "__main__":
    unittest.main()
