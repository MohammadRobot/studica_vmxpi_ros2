#!/usr/bin/env python3
"""Stage LiDAR license/linkage metadata and any ARM64 shared runtime libraries."""
import argparse
import json
from pathlib import Path
import shutil

from inspect_runtime_libraries import elf_machine, sha256


def stage(sdk_prefix, install, license_path):
    sdk = Path(sdk_prefix).resolve(strict=True)
    install = Path(install).resolve(strict=True)
    license_path = Path(license_path)
    if not license_path.is_file() or not license_path.read_bytes().strip():
        raise ValueError('SDK license is required')
    libraries = sorted((sdk / 'lib').glob('libydlidar_sdk.so*'))
    archive = sdk / 'lib/libydlidar_sdk.a'
    if not libraries:
        if not archive.is_file() or archive.is_symlink():
            raise ValueError('expected YDLidar runtime or static archive is missing')
        with archive.open('rb') as stream:
            if stream.read(8) != b'!<arch>\n':
                raise ValueError('invalid YDLidar static archive')
    resolved = {}
    for path in libraries:
        target = path.resolve(strict=True)
        if not target.is_relative_to(sdk / 'lib') or target.parent != sdk / 'lib':
            raise ValueError('SDK library link escapes its library directory')
        if elf_machine(target) != 183:
            raise ValueError('SDK runtime must be AArch64 ELF')
        resolved[path.name] = target
    library_dir = install / 'lib'
    license_dir = install / 'share/studica_vmxpi_ros2/vendor/ydlidar_sdk'
    if library_dir.is_symlink() or license_dir.exists() or license_dir.is_symlink():
        raise ValueError('unsafe or existing runtime destination')
    for parent in license_dir.parents:
        if parent == install:
            break
        if parent.is_symlink():
            raise ValueError('runtime destination traverses a symlink')
    for name in set(resolved) | {p.name for p in resolved.values()}:
        destination = library_dir / name
        if destination.exists() or destination.is_symlink():
            raise ValueError('runtime library destination already exists')
    library_dir.mkdir(exist_ok=True)
    license_dir.mkdir(parents=True)
    for target in set(resolved.values()):
        shutil.copyfile(target, library_dir / target.name)
        (library_dir / target.name).chmod(0o644)
    for name, target in resolved.items():
        if name != target.name:
            (library_dir / name).symlink_to(target.name)
    shutil.copyfile(license_path, license_dir / 'LICENSE')
    report = {'schema_version': 1, 'runtime_tested': False,
              'libraries': {name: sha256(target) for name, target in sorted(resolved.items())},
              'license_sha256': sha256(license_path),
              'linkage': 'shared' if libraries else 'static_archive_available',
              'static_archive_sha256': None if libraries else sha256(archive)}
    (license_dir / 'inventory.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk-prefix', type=Path, required=True)
    parser.add_argument('--install-prefix', type=Path, required=True)
    parser.add_argument('--license', type=Path, required=True)
    args = parser.parse_args()
    try:
        stage(args.sdk_prefix, args.install_prefix, args.license)
    except (OSError, ValueError) as error:
        parser.exit(2, f'LiDAR staging rejected: {error}\n')


if __name__ == '__main__':
    main()
