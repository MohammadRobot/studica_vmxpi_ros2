"""ELF fixture tests; no binary execution, native library load or physical access."""
import importlib.util
from pathlib import Path
import struct

import pytest

SPEC = importlib.util.spec_from_file_location(
    'runtime_libraries', Path(__file__).resolve().parents[1] / 'scripts/inspect_runtime_libraries.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def elf(path, machine=183):
    path.parent.mkdir(parents=True, exist_ok=True)
    data = bytearray(64)
    data[:6] = b'\x7fELF\x02\x01'
    struct.pack_into('<H', data, 16, 3)
    struct.pack_into('<H', data, 18, machine)
    path.write_bytes(data)
    return path


def fixture(tmp_path):
    install, system = tmp_path / 'install', tmp_path / 'system'
    executable = elf(install / 'lib/pkg/node')
    library = elf(system / 'libvendor.so')

    def read(path):
        return {'needed': ['libvendor.so'] if path == executable else [], 'search_paths': []}
    return install, system, executable, library, read


def test_closure_and_content_binding(tmp_path):
    install, system, executable, library, read = fixture(tmp_path)
    report = MODULE.inspect(install, {'system': system}, read)
    assert report['runtime_tested'] is False
    assert report['artifacts']['install/lib/pkg/node']['needed'] == {'libvendor.so': 'system/libvendor.so'}
    assert report['artifacts']['system/libvendor.so']['sha256'] == MODULE.sha256(library)
    old = report['artifacts']['install/lib/pkg/node']['sha256']
    executable.write_bytes(executable.read_bytes() + b'changed')
    assert MODULE.inspect(install, {'system': system}, read)['artifacts']['install/lib/pkg/node']['sha256'] != old


def test_missing_dependency(tmp_path):
    install, system, _, library, read = fixture(tmp_path)
    library.unlink()
    with pytest.raises(MODULE.InventoryError, match='missing dependency'):
        MODULE.inspect(install, {'system': system}, read)


def test_wrong_dependency_architecture(tmp_path):
    install, system, _, library, read = fixture(tmp_path)
    elf(library, 62)
    with pytest.raises(MODULE.InventoryError, match='architecture'):
        MODULE.inspect(install, {'system': system}, read)


def test_conflicting_libraries(tmp_path):
    install, system, _, _, read = fixture(tmp_path)
    elf(install / 'lib/libvendor.so')
    with pytest.raises(MODULE.InventoryError, match='ambiguous'):
        MODULE.inspect(install, {'system': system}, read)


def test_symlink_escape(tmp_path):
    install, system, _, library, read = fixture(tmp_path)
    outside = elf(tmp_path / 'outside/libvendor.so')
    library.unlink()
    library.symlink_to(outside)
    with pytest.raises(MODULE.InventoryError, match='escapes'):
        MODULE.inspect(install, {'system': system}, read)


def test_parser_rejects_invalid_binary(tmp_path):
    path = elf(tmp_path / 'fake.so')
    path.write_bytes(b'invalid ELF input')
    with pytest.raises(MODULE.InventoryError, match='readelf rejected'):
        MODULE.dynamic_entries(path)


def test_parser_reads_real_host_binary_without_execution():
    # This is the metadata of an existing host ELF, not a target/ARM64 test.
    result = MODULE.dynamic_entries(Path('/usr/bin/true'))
    assert 'libc.so.6' in result['needed']


def test_yaml_development_link_requires_both_sonames(tmp_path):
    install, system, executable, _, _ = fixture(tmp_path)
    ros = tmp_path / 'ros'
    runtime = elf(ros / 'libyaml.so')
    other = elf(system / 'libyaml-0.so.2.0.6')
    alias = system / 'libyaml.so'
    alias.symlink_to(other.name)
    names = {runtime: 'libyaml.so', other: 'libyaml-0.so.2'}

    def read(path):
        return {'needed': ['libyaml.so'] if path == executable else [],
                'soname': names.get(path), 'search_paths': []}

    roots = {'system': system, 'ros': ros}
    result = MODULE.inspect(install, roots, read)
    assert result['artifacts']['install/lib/pkg/node']['needed'] == {'libyaml.so': 'ros/libyaml.so'}
    names[other] = 'libyaml.so'
    with pytest.raises(MODULE.InventoryError, match='ambiguous'):
        MODULE.inspect(install, roots, read)
    names[other] = 'libyaml-0.so.2'
    elf(install / 'lib/libyaml.so')
    with pytest.raises(MODULE.InventoryError, match='ambiguous'):
        MODULE.inspect(install, roots, read)


@pytest.mark.parametrize('isolated', [True, False])
def test_rosidl_staging_only_links_matching_generated_code(tmp_path, isolated):
    import shutil
    import subprocess

    # Reproduce Humble's pre-install RUNPATH copy without loading either binary.
    stage = tmp_path / 'stage'
    prefix = stage / 'example' if isolated else stage
    name = 'libexample__rosidl_generator_py.so'
    original = prefix / 'lib' / name
    duplicate = prefix / 'local/lib/python3.10/dist-packages/example' / name
    original.parent.mkdir(parents=True)
    duplicate.parent.mkdir(parents=True)
    subprocess.run(['cc', '-shared', '-fPIC', '-Wl,-rpath,/tmp/example-build',
                    '-x', 'c', '-', '-o', str(duplicate)], check=True,
                   input=b'int example(void) { return 42; }')
    script = tmp_path / 'install.cmake'
    script.write_text('file(RPATH_REMOVE FILE "library.so")')
    # Run the install transform from a controlled scratch directory.
    scratch = tmp_path / 'library.so'
    shutil.copyfile(duplicate, scratch)
    subprocess.run(['cmake', '-P', str(script)], cwd=tmp_path, check=True)
    scratch.rename(original)
    before = duplicate.read_bytes()
    duplicate.write_bytes(before + b'different')
    with pytest.raises(MODULE.InventoryError, match='conflicting ROSIDL'):
        MODULE.normalize_rosidl(stage)
    assert not duplicate.is_symlink()
    duplicate.write_bytes(before)
    MODULE.normalize_rosidl(stage)
    assert duplicate.is_symlink() and duplicate.resolve() == original
    moved = stage.rename(tmp_path / 'relocated')
    assert (moved / duplicate.relative_to(stage)).resolve() == moved / original.relative_to(stage)
    assert MODULE.dynamic_entries(moved / original.relative_to(stage))['search_paths'] == []
