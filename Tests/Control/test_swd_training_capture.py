import unittest
from struct import pack, pack_into

from Tools import swd_training_capture as capture


class TraceWriter:
    def __init__(self):
        self.rows = []

    def writerow(self, row):
        self.rows.append(row)


class RingReaderTests(unittest.TestCase):
    def setUp(self):
        self.frames = [bytes(capture.MIT.size) for _ in range(4)]
        self.writer = TraceWriter()

    def read(self, address, size):
        return b"".join(self.frames)[address:address + size]

    def publish(self, sequence, time_ms, *, torn=False):
        frame = pack("<BBH5f", 6, 1, sequence & 0xFFFF, -3.0, 0.5, -0.25, 0.0, 0.0)
        self.frames[(sequence - 1) % 4] = capture.MIT.pack(sequence, time_ms, 0x101, frame, sequence ^ torn)

    def reader(self, head=0):
        return capture.RingReader(self.read, 0, capture.MIT.size, 4, head, self.writer, capture.mit_row)

    def test_wrapped_slots_are_read_in_sequence(self):
        reader = self.reader(2)
        for sequence in range(3, 7):
            self.publish(sequence, sequence * 5)
        reader.drain(6)
        self.assertEqual([row[0] for row in self.writer.rows], [3, 4, 5, 6])
        self.assertEqual(self.writer.rows[0][1:7], (15, "0x101", 3, -3.0, 0.5, -0.25))
        self.assertEqual(reader.stats()["overwritten"], 0)

    def test_torn_record_is_retried_without_duplicate_rows(self):
        reader = self.reader()
        self.publish(1, 5)
        self.publish(2, 10, torn=True)
        reader.drain(2)
        self.assertEqual(reader.cursor, 1)
        self.publish(2, 10)
        reader.drain(2)
        self.assertEqual([row[0] for row in self.writer.rows], [1, 2])
        self.assertEqual(reader.stats()["read_retries"], 1)

    def test_overwritten_records_are_reported(self):
        reader = self.reader()
        for sequence in range(3, 7):
            self.publish(sequence, sequence * 5)
        reader.drain(6)
        self.assertEqual(reader.stats()["overwritten"], 2)
        self.assertEqual([row[0] for row in self.writer.rows], [3, 4, 5, 6])

    def test_sequence_and_timestamp_roll_over(self):
        last_sequence = capture.UINT32_MASK
        reader = self.reader(last_sequence - 1)
        self.publish(last_sequence, last_sequence - 3)
        self.publish(0, 1)
        self.publish(1, 6)
        reader.drain(1)
        self.assertEqual([row[0] for row in self.writer.rows], [last_sequence, 0, 1])
        self.assertEqual(reader.stats()["max_interval_ms"], 5)

    def test_detect_target_reset(self):
        with self.assertRaisesRegex(RuntimeError, "went backwards"):
            self.reader(99).drain(1)


class ObservationTests(unittest.TestCase):
    def test_joint_directions_from_header(self):
        for published, expected in (((1, -1), (1, -1)), ((0, 0), (-1, 1))):
            with self.subTest(published=published):
                header = capture.HEADER.pack(*capture.ABI, 100, 50, *published, 0, 0, 0, 0)
                self.assertEqual(capture.read_header(lambda address, size: header), ((100, 50), expected))

    def test_signed_fields_validity_and_joint_velocity(self):
        sample = bytearray(capture.OBSERVATION.size)
        pack_into("<I", sample, 8, (1 << 0) | (1 << 2))
        pack_into("<fiii", sample, 24 * 4, -32.5, -96000, -10, 0)
        values = capture.observation_row(sample, (9.6, 9.6), (1, -1))
        row = dict(zip(capture.OBSERVATION_FIELDS, values))
        self.assertEqual(len(row), len(capture.OBSERVATION_FIELDS))
        self.assertEqual(row["left_joint_deg"], -32.5)
        self.assertEqual(row["left_current_ca"], -10)
        self.assertEqual(row["left_load_cnm"], 0)
        self.assertEqual(row["left_joint_rpm"], -10.0)
        self.assertIsNone(row["right_joint_rpm"])
        self.assertIsNone(row["imu_ms"])
        self.assertIsNone(row["left_policy_torque_nm"])


if __name__ == "__main__":
    unittest.main()
