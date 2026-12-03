import unittest

from tools.release_metadata import ota_slot_size, release_flash_files


class ReleaseMetadataTest(unittest.TestCase):
    def test_recovery_image_uses_build_offsets_and_excludes_factory_data(self):
        files = [
            ("0x0", "bootloader/bootloader.bin"),
            ("0xe000", "partition_table/partition-table.bin"),
            ("0x1e000", "ota_data_initial.bin"),
            ("0x30000", "wall_env_idf.bin"),
        ]
        metadata = {
            name: {"offset": offset, "file": filename}
            for name, (offset, filename) in zip(
                ("bootloader", "partition-table", "otadata", "app"), files
            )
        }
        metadata["flash_files"] = dict(files, **{"0xf000": "factory.bin"})
        self.assertEqual(release_flash_files(metadata), files)
        metadata["app"]["offset"] = "0x20000"
        with self.assertRaises(ValueError):
            release_flash_files(metadata)

    def test_ota_image_must_fit_the_smaller_slot(self):
        table = (
            "# Name, Type, SubType, Offset, Size, Flags\n"
            "nvs,data,nvs,0x10000,48K,\n"
            "left,app,ota_0,0x20000,2M,\n"
            "right,app,ota_1,0x220000,0x1C0000,\n"
        )
        self.assertEqual(ota_slot_size(table), 0x1C0000)

    def test_ota_requires_two_application_slots(self):
        with self.assertRaises(ValueError):
            ota_slot_size("left,app,ota_0,0x20000,1920K,\n")
