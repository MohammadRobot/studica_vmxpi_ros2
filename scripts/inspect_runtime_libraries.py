#!/usr/bin/env python3
"""Inventory ELF dependencies without executing binaries or loading vendor libraries."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import tempfile


class InventoryError(ValueError):
    pass


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def elf_machine(path):
    with path.open('rb') as stream:
        header = stream.read(64)
    if header[:4] != b'\x7fELF':
        return None
    if len(header) < 64 or header[4] != 2 or header[5] not in (1, 2):
        raise InventoryError(f'invalid or non-64-bit ELF: {path}')
    order = '<H' if header[5] == 1 else '>H'
    if struct.unpack(order, header[16:18])[0] not in (2, 3):
        raise InventoryError(f'ELF is not an executable/shared object: {path}')
    return struct.unpack(order, header[18:20])[0]


def dynamic_entries(path):
    # readelf parses bytes; unlike ldd it does not invoke an ELF interpreter.
    result = subprocess.run(['/usr/bin/readelf', '--wide', '--dynamic', str(path)],
                            capture_output=True, text=True, timeout=20,
                            env=dict(os.environ, LC_ALL='C'), check=False)
    if result.returncode:
        raise InventoryError(f'readelf rejected {path.name}: {result.stderr[:200]}')
    entries = {'needed': [], 'search_paths': []}
    for kind, value in re.findall(r'\((NEEDED|RPATH|RUNPATH|SONAME)\).*?\[([^\]]*)\]', result.stdout):
        if kind == 'SONAME':
            entries['soname'] = value
        elif kind == 'NEEDED':
            if not value or '/' in value or value in ('.', '..'):
                raise InventoryError('DT_NEEDED must be a library basename')
            entries['needed'].append(value)
        else:
            entries['search_paths'].append({'kind': kind, 'value': value})
    return entries


def normalize_rosidl(staged):
    """Link verified Humble Python generator copies in a private packaging tree."""
    staged = Path(staged).resolve(strict=True)
    for duplicate in staged.rglob('lib*__rosidl_generator_py.so'):
        package = duplicate.parent.name
        if (duplicate.is_symlink() or duplicate.parent.parent.name not in ('dist-packages', 'site-packages')
                or duplicate.name != f'lib{package}__rosidl_generator_py.so'):
            continue
        # Humble installs the Python package under [local/]lib/pythonX.Y/.
        prefix = duplicate.parents[4]
        if prefix.name == 'local':
            prefix = prefix.parent
        canonical = prefix / 'lib' / duplicate.name
        if (not prefix.is_relative_to(staged) or not canonical.is_file()
                or canonical.resolve() != canonical or duplicate.resolve() != duplicate):
            raise InventoryError(f'invalid ROSIDL library pair: {duplicate}')
        if dynamic_entries(canonical)['search_paths']:
            raise InventoryError(f'non-relocatable ROSIDL library: {canonical}')
        # Apply the same CMake install transformation to a disposable copy.
        # A shared build ID alone cannot establish identical binary content.
        with tempfile.TemporaryDirectory() as temporary:
            scratch = Path(temporary)
            shutil.copyfile(duplicate, scratch / 'copy.so')
            (scratch / 'strip.cmake').write_text('file(RPATH_REMOVE FILE "copy.so")\n')
            subprocess.run(['/usr/bin/cmake', '-P', 'strip.cmake'], cwd=scratch,
                           capture_output=True, check=True, timeout=20)
            if sha256(scratch / 'copy.so') != sha256(canonical):
                raise InventoryError(f'conflicting ROSIDL library: {duplicate}')
        link = duplicate.with_suffix('.so.staging')
        link.symlink_to(os.path.relpath(canonical, duplicate.parent))
        link.replace(duplicate)


def yaml_runtime(roots, matches, reader):
    """Distinguish Humble's libyaml.so from Ubuntu's differently named development alias."""
    if len(matches) != 2 or 'system' not in roots or 'ros' not in roots:
        return None
    ros = roots['ros'] / 'libyaml.so'
    alias = roots['system'] / 'libyaml.so'
    if not alias.is_symlink() or ros.is_symlink():
        return None
    target = alias.resolve(strict=True)
    if (matches != {ros, target} or target.parent != roots['system']
            or not target.name.startswith('libyaml-0.so.2.')
            or reader(ros).get('soname') != 'libyaml.so'
            or reader(target).get('soname') != 'libyaml-0.so.2'):
        return None
    return ros


def inspect(install, external_roots, dynamic_reader=dynamic_entries, expected_machine=183):
    """Check dependency availability, not dynamic-loader or hardware correctness."""
    install = Path(install).resolve(strict=True)
    roots = {'install': install}
    for label, root in external_roots.items():
        if not re.fullmatch(r'[a-z][a-z0-9_-]*', label) or label == 'install':
            raise InventoryError('invalid external root label')
        roots[label] = Path(root).resolve(strict=True)
    if any(not root.is_dir() for root in roots.values()):
        raise InventoryError('all roots must be directories')

    def identify(path):
        for label, root in roots.items():
            if path.is_relative_to(root):
                return label + '/' + path.relative_to(root).as_posix()
        raise InventoryError(f'library symlink escapes approved roots: {path}')

    libraries = {}
    initial = set()
    for label, root in roots.items():
        for path in sorted(root.rglob('*')):
            if not path.is_file():
                continue
            resolved = path.resolve(strict=True)
            if label == 'install':
                identify(resolved)
                if elf_machine(resolved) is not None:
                    initial.add(resolved)
            if '.so' in path.name:
                libraries.setdefault(path.name, set()).add(resolved)
    if not initial:
        raise InventoryError('install contains no ELF runtime artifacts')
    records, pending = {}, sorted(initial)
    while pending:
        path = pending.pop()
        identity = identify(path)
        if identity in records:
            continue
        if elf_machine(path) != expected_machine:
            raise InventoryError(f'wrong ELF architecture: {identity}')
        entries = dynamic_reader(path)
        dependencies = {}
        for name in entries['needed']:
            matches = libraries.get(name, set())
            if not matches:
                raise InventoryError(f'missing dependency {name} required by {identity}')
            dependency = next(iter(matches)) if len(matches) == 1 else None
            if dependency is None and name == 'libyaml.so':
                dependency = yaml_runtime(roots, matches, dynamic_reader)
            if dependency is None:
                raise InventoryError(f'ambiguous dependency {name} required by {identity}')
            dependencies[name] = identify(dependency)
            pending.append(dependency)
        records[identity] = {'sha256': sha256(path), 'needed': dependencies,
                             'search_paths': entries['search_paths']}
    return {'schema_version': 1, 'evidence_scope': 'static_elf_dependency_availability',
            'elf_machine': expected_machine, 'runtime_tested': False, 'activation_authorized': False,
            'artifacts': {key: records[key] for key in sorted(records)}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--install-prefix', type=Path, required=True)
    parser.add_argument('--stage-prefix', type=Path, help='create a fresh relocatable install copy')
    parser.add_argument('--library-root', action='append', default=[], metavar='LABEL=PATH')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        roots = {}
        for item in args.library_root:
            label, path = item.split('=', 1)
            if label in roots:
                raise InventoryError('duplicate root label')
            roots[label] = path
        install = args.install_prefix.resolve(strict=True)
        if args.stage_prefix:
            if args.stage_prefix.resolve().is_relative_to(install):
                raise InventoryError('staging directory must be outside the install')
            install = shutil.copytree(install, args.stage_prefix, symlinks=True)
            normalize_rosidl(install)
        report = inspect(install, roots)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, indent=2, sort_keys=True)
            stream.write('\n')
        print(f'Static inventory: {len(report["artifacts"])} ELF artifacts; runtime testing pending')
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        parser.exit(2, f'runtime inventory rejected: {error}\n')


if __name__ == '__main__':
    main()
