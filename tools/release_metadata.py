"""Read packaging settings from the selected ESP-IDF build."""

import csv
import json
import subprocess
import sys
from pathlib import Path


def read_flash_metadata(build_dir):
    return json.loads((build_dir / "flasher_args.json").read_text())


def release_flash_files(metadata):
    # The public recovery image contains only the bootloader and application
    # infrastructure. Never copy arbitrary flash entries such as factory data.
    files = []
    for name in ("bootloader", "partition-table", "otadata", "app"):
        entry = metadata[name]
        offset = entry["offset"]
        filename = entry["file"]
        if metadata["flash_files"].get(offset) != filename:
            raise ValueError(f"flash metadata disagrees about the {name} image")
        files.append((offset, filename))
    return files


def merge_release(build_dir, output, readme, board, version):
    metadata = read_flash_metadata(build_dir)
    files = release_flash_files(metadata)
    target_offset = files[0][0]
    chip = metadata["extra_esptool_args"]["chip"]
    settings = metadata["flash_settings"]
    command = [sys.executable, "-m", "esptool", "--chip", chip, "merge_bin"]
    for key in ("flash_mode", "flash_freq", "flash_size"):
        command.extend([f"--{key}", settings[key]])
    command.extend(["--target-offset", target_offset, "--output", str(output.resolve())])
    for offset, filename in files:
        command.extend([offset, filename])
    subprocess.run(command, cwd=build_dir, check=True)

    flash = f"esptool.py --chip {chip} -p <PORT> -b 460800 --before default_reset --after hard_reset"
    contents = "".join(f"  {offset:<8} {Path(filename).name}\n" for offset, filename in files)
    readme.write_text(
        f"WALL-Env {version} {board} full flash image\n\n"
        f"Flash command:\n  {flash} write_flash {target_offset} {output.name}\n\n"
        f"This merged image contains:\n{contents}"
    )


def ota_slot_size(partition_csv):
    sizes = {}
    rows = csv.reader(line for line in partition_csv.splitlines() if not line.startswith("#"))
    for row in rows:
        if len(row) < 5 or row[1] != "app" or row[2] not in {"ota_0", "ota_1"}:
            continue
        size = row[4].upper()
        if size.endswith(("K", "M")):
            multiplier = 1024 if size.endswith("K") else 1024 * 1024
            sizes[row[2]] = int(size[:-1], 0) * multiplier
        else:
            sizes[row[2]] = int(size, 0)
    if sizes.keys() != {"ota_0", "ota_1"} or min(sizes.values()) <= 0:
        raise ValueError("build must have usable ota_0 and ota_1 application slots")
    return min(sizes.values())


def ota_fields(build_dir):
    config = json.loads((build_dir / "config/sdkconfig.json").read_text())
    build = json.loads((build_dir / "project_description.json").read_text())
    partition_tool = Path(build["idf_path"]) / "components/partition_table/gen_esp32part.py"
    metadata = read_flash_metadata(build_dir)
    partition_file = build_dir / metadata["partition-table"]["file"]
    partition_csv = subprocess.check_output(
        [sys.executable, str(partition_tool), "--quiet", str(partition_file)], text=True
    )
    return config["DEVICE_VENDOR_ID"], config["DEVICE_PRODUCT_ID"], ota_slot_size(partition_csv)


def main():
    command, path, *args = sys.argv[1:]
    build_dir = Path(path)
    try:
        if command == "merge":
            output, readme, board, version = args
            merge_release(build_dir, Path(output), Path(readme), board, version)
        elif command == "ota":
            print(*ota_fields(build_dir))
        else:
            raise ValueError(f"unknown packaging command {command!r}")
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as err:
        raise SystemExit(f"{command}: {build_dir}: {err}") from err


if __name__ == "__main__":
    main()
