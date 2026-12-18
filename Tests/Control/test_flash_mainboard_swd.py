import argparse
from pathlib import Path
from struct import pack_into
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch
from zlib import crc32

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "Tools"))
import flash_mainboard_swd as swd


class FactoryProgrammingTests(unittest.TestCase):
    def setUp(self):
        self.app = b"application" * 100
        self.boot = b"bootloader" * 100
        self.version = 0x00010014
        self.writes = {}

    def write(self, address, data):
        self.writes[address] = data

    def test_factory_writes_partitions_and_two_matching_records(self):
        end, record = swd.program_factory(self.write, self.app, self.boot, self.version, None)

        self.assertEqual(list(self.writes), [swd.APP, swd.BOOT, *swd.RECORDS])
        self.assertEqual(self.writes[swd.APP], self.app.ljust(swd.SLOT, b"\xff"))
        self.assertEqual(self.writes[swd.BOOT], self.boot.ljust(swd.APP, b"\xff"))
        records = {address: self.writes[address] for address in swd.RECORDS}
        expected = (2, 0, len(self.app), crc32(self.app), self.version)
        self.assertEqual(swd.latest_record(records), (end, expected))
        self.assertEqual(swd.decode_record(record), expected)
        self.assertEqual(swd.decode_record(records[swd.RECORDS[0]]), (1, *expected[1:]))

    def test_cancels_pending_install_and_handles_sequence_wrap(self):
        old = (swd.MASK, 2, 256, 0x12345678, 0x00010010)
        writer = Mock()
        swd.program_factory(writer, self.app, self.boot, self.version, (swd.RECORDS[0], old))

        cancel_address, cancel = writer.call_args_list[0].args
        self.assertEqual(cancel_address, swd.RECORDS[1])
        self.assertEqual(swd.decode_record(cancel), (0, 0, *old[2:]))
        self.assertEqual([c.args[0] for c in writer.call_args_list],
                         [swd.RECORDS[1], swd.APP, swd.BOOT, *swd.RECORDS])
        self.assertEqual(swd.decode_record(writer.call_args.args[1])[0], 2)

    def test_verification_failure_stops_before_startup_record_writes(self):
        def write(address, data):
            if address == swd.BOOT:
                raise RuntimeError("Readback failed")
            self.write(address, data)

        with self.assertRaisesRegex(RuntimeError, "Readback failed"):
            swd.program_factory(write, self.app, self.boot, self.version, None)
        self.assertEqual(list(self.writes), [swd.APP])

    def test_factory_bootloader_can_be_verified_by_later_app_update(self):
        swd.verify_bootloader(self.boot.ljust(swd.APP, b"\xff"), self.boot)
        with self.assertRaisesRegex(RuntimeError, "differs"):
            swd.verify_bootloader(self.boot.ljust(swd.APP, b"\xff"), b"bad")


class FactoryInputTests(unittest.TestCase):
    def test_prebuilt_and_check_only_modes_do_not_rebuild(self):
        boot = Path("boot.bin")
        app = Path("app.bin")
        for factory, check, requested_boot, requested_app, expected in (
            (False, False, None, None, (swd.DEFAULT_APP_IMAGE, None)),
            (True, True, None, None, (swd.DEFAULT_APP_IMAGE, swd.DEFAULT_BOOT_IMAGE)),
            (True, False, boot, app, (app, boot)),
        ):
            args = argparse.Namespace(factory=factory, check_image=check, image=requested_app,
                                      boot_image=requested_boot, keil=None)
            with patch.object(swd, "find_keil") as find_keil:
                self.assertEqual(swd.select_images(args), expected)
                find_keil.assert_not_called()

    def test_factory_default_builds_both_keil_projects(self):
        args = argparse.Namespace(factory=True, check_image=False, image=None, boot_image=None, keil=None)
        with (TemporaryDirectory() as work, patch.object(swd, "ROOT", Path(work)),
              patch.object(swd, "find_keil", return_value=Path("UV4.exe")),
              patch.object(swd, "rebuild_keil") as build):
            self.assertEqual(swd.select_images(args), (swd.DEFAULT_APP_IMAGE, swd.DEFAULT_BOOT_IMAGE))
        self.assertEqual([call.args[1:4] for call in build.call_args_list],
                         [(swd.BOOT_PROJECT, "MCXA175 Bootloader", swd.DEFAULT_BOOT_IMAGE),
                          (swd.APP_PROJECT, "X2MCXA175 Release", swd.DEFAULT_APP_IMAGE)])

    def test_rejects_swapped_images(self):
        app = bytearray(256)
        pack_into("<2I", app, 0, 0x2001E000, swd.APP + 33)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "app.bin"
            path.write_bytes(app)
            self.assertEqual(swd.read_image(path), app)
            with self.assertRaisesRegex(ValueError, "Bootloader vector"):
                swd.read_image(path, swd.BOOT, swd.APP)


if __name__ == "__main__":
    unittest.main()
