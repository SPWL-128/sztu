#!/usr/bin/env python3
"""Verify that the CPU mapping, localization and navigation overlay is self-contained."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import importlib
import json
import os
from pathlib import Path
import re
import subprocess

from ament_index_python.packages import get_package_prefix


ROOT = Path(__file__).resolve().parents[1]
CPU_PREFIX = ROOT / 'install_cpu'
FASTLIO_PREFIX = ROOT / 'install_fastlio'
NAV_PREFIX = ROOT / 'install_navigation'
PREFIXES = (CPU_PREFIX, FASTLIO_PREFIX, NAV_PREFIX)
SYSTEM_PREFIXES = (Path('/usr/lib'), Path('/lib'), Path('/opt/ros/humble'))


def inside(path, directory):
    return path == directory or directory in path.parents


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='write the inspected paths and errors as JSON')
    parser.add_argument('--map', type=Path, default=ROOT / 'maps/fastlio_20260921_212438.pcd',
                        help='PCD resource to require; defaults to the bundled Building map')
    args = parser.parse_args()
    report = {'workspace': str(ROOT), 'packages': {}, 'python_modules': {}, 'libraries': {}}
    errors = []

    def check(condition, message):
        if not condition:
            errors.append(message)

    for prefix in PREFIXES:
        check((prefix / 'setup.bash').is_file(), f'Missing overlay: {prefix}; run scripts/build_navigation.sh')

    expected = {
        # A clean build puts these in install_fastlio.  Accept install_navigation
        # too, so the audit remains valid if an earlier all-packages build left
        # a duplicate overlay there; both are part of this workspace.
        'livox_ros_driver2': (FASTLIO_PREFIX, NAV_PREFIX),
        'fast_lio': (FASTLIO_PREFIX, NAV_PREFIX),
        'quadrotor_msgs': (NAV_PREFIX,),
        'waypoint_generator': (NAV_PREFIX,),
        'jie_map_msgs': (NAV_PREFIX,),
        'jie_octomap': (NAV_PREFIX,),
        'octo_planner': (NAV_PREFIX,),
        'open3d_loc': (NAV_PREFIX,),
        'plan_env': (NAV_PREFIX,),
        'path_searching': (NAV_PREFIX,),
        'bspline_opt': (NAV_PREFIX,),
        'traj_utils': (NAV_PREFIX,),
        'ego_planner': (NAV_PREFIX,),
        'quadruped_navigation': (NAV_PREFIX,),
    }
    for package, allowed_prefixes in expected.items():
        try:
            actual = Path(get_package_prefix(package)).resolve()
        except Exception as exc:
            errors.append(f'Cannot resolve {package}: {exc}')
            continue
        report['packages'][package] = str(actual)
        allowed_paths = tuple(prefix / package for prefix in allowed_prefixes)
        check(actual in allowed_paths,
              f'{package} resolved outside this deployment overlay: {actual}')

    for name in ('numpy', 'yaml', 'open3d', 'PyQt5', 'vtk'):
        try:
            module = importlib.import_module(name)
            location = Path(module.__file__).resolve()
            report['python_modules'][name] = str(location)
            check(any(inside(location, prefix) for prefix in SYSTEM_PREFIXES + PREFIXES),
                  f'Non-distribution Python dependency: {name}: {location}')
        except Exception as exc:
            errors.append(f'Cannot import {name}: {exc}')

    map_path = args.map if args.map.is_absolute() else ROOT / args.map
    check(map_path.is_file(), f'Missing default navigation map: {map_path}')
    if map_path.is_file():
        report['default_map'] = {'path': str(map_path), 'bytes': map_path.stat().st_size}

    elfs = set()
    for prefix in (FASTLIO_PREFIX, NAV_PREFIX):
        if not prefix.is_dir():
            continue
        for path in prefix.rglob('*'):
            if not path.is_file() or ('.so' not in path.name and not os.access(path, os.X_OK)):
                continue
            try:
                with path.open('rb') as stream:
                    if stream.read(4) == b'\x7fELF':
                        elfs.add(path.resolve())
            except OSError as exc:
                errors.append(f'Cannot inspect {path}: {exc}')

    banned = re.compile(r'lib(?:torch_cuda|c10_cuda|cuda\.|cudart|cudnn|cublas|nvrtc|nvidia)')

    def dependencies(path):
        result = subprocess.run(['ldd', str(path)], capture_output=True, text=True)
        return path, result.returncode, result.stdout + result.stderr

    allowed = PREFIXES + (Path(os.environ.get('LIBTORCH_ROOT', ROOT / '.deps/libtorch-cpu-2.3.0')).resolve(),) + SYSTEM_PREFIXES
    with ThreadPoolExecutor(max_workers=4) as pool:
        for path, code, output in pool.map(dependencies, sorted(elfs)):
            check(code == 0, f'Cannot inspect ELF dependencies: {path}')
            check('not found' not in output, f'Missing shared library for {path}:\n{output}')
            check(not banned.search(output), f'CUDA/NVIDIA dependency in {path}')
            libraries = re.findall(r'=> (/\S+)', output)
            report['libraries'][str(path)] = libraries
            for library in libraries:
                resolved = Path(library).resolve()
                check(any(inside(resolved, prefix) for prefix in allowed),
                      f'External library: {path} -> {resolved}')

    report['elf_count'] = len(elfs)
    report['errors'] = errors
    if args.output:
        args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    for error in errors:
        print('FAIL:', error)
    if errors:
        raise SystemExit(1)
    print(f'PASS: {len(expected)} navigation packages, {len(elfs)} ELF files and default PCD map')
    print('PASS: no CUDA dependency, external workspace library, or user-site Python dependency')


if __name__ == '__main__':
    main()
