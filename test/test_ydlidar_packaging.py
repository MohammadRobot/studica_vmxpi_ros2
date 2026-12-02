"""Synthetic SDK staging fixtures; no ARM executable is run."""
import importlib.util
from pathlib import Path
import struct

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def staging(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / 'scripts'))
    spec = importlib.util.spec_from_file_location('stage_sdk', ROOT / 'scripts/stage_ydlidar_runtime.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    sdk, install = tmp_path / 'sdk', tmp_path / 'install'
    (sdk / 'lib').mkdir(parents=True)
    install.mkdir()
    license_path = sdk / 'LICENSE.txt'
    license_path.write_text('Synthetic fixture license\n')
    return module, sdk, install, license_path


def elf(path, machine=183):
    header = bytearray(64)
    header[:6] = b'\x7fELF\x02\x01'
    struct.pack_into('<HH', header, 16, 3, machine)
    path.write_bytes(header)


def test_static_link_metadata_and_license_without_archive_payload(staging):
    module, sdk, install, license_path = staging
    (sdk / 'lib/libydlidar_sdk.a').write_bytes(b'!<arch>\nfixture')
    report = module.stage(sdk, install, license_path)
    assert report['linkage'] == 'static_archive_available'
    assert not list(install.rglob('*.a'))
    assert (install / 'share/studica_vmxpi_ros2/vendor/ydlidar_sdk/LICENSE').read_bytes() == license_path.read_bytes()
    with pytest.raises(ValueError, match='existing'):
        module.stage(sdk, install, license_path)


def test_shared_library_alias_is_relocatable(staging):
    module, sdk, install, license_path = staging
    elf(sdk / 'lib/libydlidar_sdk.so.1')
    (sdk / 'lib/libydlidar_sdk.so').symlink_to('libydlidar_sdk.so.1')
    report = module.stage(sdk, install, license_path)
    assert report['linkage'] == 'shared'
    assert (install / 'lib/libydlidar_sdk.so').readlink() == Path('libydlidar_sdk.so.1')
    assert (install / 'lib/libydlidar_sdk.so').resolve().is_relative_to(install)


@pytest.mark.parametrize('case', ['missing', 'wrong_arch', 'escape', 'destination_link', 'license'])
def test_reject_invalid_sdk_before_writing(staging, case, tmp_path):
    module, sdk, install, license_path = staging
    if case != 'missing':
        elf(sdk / 'lib/libydlidar_sdk.so', 62 if case == 'wrong_arch' else 183)
    if case == 'escape':
        outside = tmp_path / 'outside.so'
        elf(outside)
        (sdk / 'lib/libydlidar_sdk.so').unlink()
        (sdk / 'lib/libydlidar_sdk.so').symlink_to(outside)
    elif case == 'destination_link':
        (install / 'lib').symlink_to(sdk / 'lib', target_is_directory=True)
    elif case == 'license':
        license_path.unlink()
    with pytest.raises(ValueError):
        module.stage(sdk, install, license_path)
    assert not (install / 'share').exists()
