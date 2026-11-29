#!/usr/bin/env python3
"""Check the CPU install, including libraries loaded by Gazebo at runtime."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import importlib
import importlib.util
import json
import os
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    prefix = root / 'install_cpu'
    torch_root = Path(os.environ.get('LIBTORCH_ROOT', root / '.deps/libtorch-cpu-2.3.0')).resolve()
    report = {'workspace': str(root), 'python_modules': {}, 'libraries': {}, 'resources': []}
    errors = []

    def check(condition, message):
        if not condition:
            errors.append(message)

    def inside(path, directory):
        return path == directory or directory in path.parents

    packages = ('unitree_guide', 'unitree_controller', 'unitree_legged_control',
                'unitree_legged_msgs', 'unitree_gazebo', 'a1_description', 'livox_laser_simulation')
    for package in packages:
        actual = Path(get_package_prefix(package)).resolve()
        check(actual == prefix / package, f'{package} resolved outside this install: {actual}')

    for name in ('rclpy', 'numpy', 'transforms3d', 'tf_transformations', 'sensor_msgs_py',
                 'unitree_legged_msgs.msg', 'unitree_guide.msg'):
        module = importlib.import_module(name)
        location = Path(module.__file__).resolve()
        report['python_modules'][name] = str(location)
        check(any(inside(location, p) for p in (prefix, Path('/usr/lib'), Path('/opt/ros/humble'))),
              f'Non-distribution Python dependency: {name}: {location}')

    script = prefix / 'unitree_guide/lib/unitree_guide/pointcloud2livox.py'
    spec = importlib.util.spec_from_file_location('cpu_pointcloud_probe', script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    report['pointcloud_message_type'] = module.CustomMsg.__module__
    check(module.CustomMsg.__module__.startswith('unitree_guide.'),
          'Pointcloud converter unexpectedly depends on an external Livox workspace')

    guide = Path(get_package_share_directory('unitree_guide'))
    gazebo = Path(get_package_share_directory('unitree_gazebo'))
    robot = Path(get_package_share_directory('a1_description'))
    for filename in ('policy_act_inference_stair.pt', 'policy_act_inference_plane.pt'):
        check((guide / 'models' / filename).is_file(), f'Missing policy: {filename}')

    urdf = subprocess.check_output(['xacro', str(robot / 'xacro/robot.xacro'), 'DEBUG:=false'], text=True)
    trees = [ET.fromstring(urdf), ET.parse(gazebo / 'worlds/Building.world').getroot(),
             ET.parse(gazebo / 'models/Building/model.sdf').getroot()]
    search_models = [gazebo / 'models', Path('/usr/share/gazebo-11/models')]
    for tree in trees:
        for element in tree.iter():
            candidates = [element.get('filename', '')]
            if element.tag in ('uri', 'csv_file_name', 'parameters'):
                candidates.append((element.text or '').strip())
            for value in candidates:
                resolved = None
                if value.startswith('package://'):
                    package, relative = value[10:].split('/', 1)
                    resolved = Path(get_package_share_directory(package)) / relative
                elif value.startswith('model://'):
                    relative = value[8:]
                    resolved = next((p / relative for p in search_models if (p / relative).exists()), None)
                    check(resolved is not None, f'Model requires cache/download: {value}')
                elif value.startswith('file://'):
                    resolved = Path('/usr/share/gazebo-11') / value[7:]
                elif value.startswith('/'):
                    resolved = Path(value)
                    check(inside(resolved.resolve(), prefix), f'External robot resource: {value}')
                if resolved is not None:
                    check(resolved.exists(), f'Missing resource: {resolved}')
                    report['resources'].append(str(resolved))

    # Shared libraries in the install include generated Python message bindings.
    elfs = set()
    for path in prefix.rglob('*'):
        if path.is_file() and ('.so' in path.name or os.access(path, os.X_OK)):
            with path.open('rb') as stream:
                if stream.read(4) == b'\x7fELF':
                    elfs.add(path.resolve())
    plugin_names = {'libgazebo_ros_init.so', 'libgazebo_ros_factory.so', 'libgazebo_ros_force_system.so'}
    # RMW is also loaded with dlopen, so it is absent from junior_ctrl's ldd.
    plugin_names.add('librmw_cyclonedds_cpp.so')
    for tree in trees:
        plugin_names.update(e.attrib['filename'] for e in tree.iter('plugin') if 'filename' in e.attrib)
    plugin_dirs = [p / 'lib' for p in prefix.iterdir() if p.is_dir()]
    plugin_dirs += [Path('/opt/ros/humble/lib'), Path('/usr/lib/x86_64-linux-gnu/gazebo-11/plugins')]
    for name in sorted(plugin_names):
        path = next((p / name for p in plugin_dirs if (p / name).is_file()), None)
        check(path is not None, f'Missing Gazebo plugin: {name}')
        if path:
            elfs.add(path.resolve())

    def dependencies(path):
        result = subprocess.run(['ldd', str(path)], capture_output=True, text=True)
        return path, result.returncode, result.stdout + result.stderr

    banned = re.compile(r'lib(?:torch_cuda|c10_cuda|cuda\.|cudart|cudnn|cublas|nvrtc|nvidia)')
    with ThreadPoolExecutor(max_workers=4) as pool:
        for path, code, output in pool.map(dependencies, sorted(elfs)):
            check(code == 0, f'Cannot inspect ELF dependencies: {path}')
            check('not found' not in output, f'Missing shared library for {path}:\n{output}')
            check(not banned.search(output), f'CUDA/NVIDIA dependency in {path}')
            libraries = re.findall(r'=> (/\S+)', output)
            report['libraries'][str(path)] = libraries
            for library in libraries:
                resolved = Path(library).resolve()
                allowed = (prefix, torch_root, Path('/usr/lib'), Path('/lib'), Path('/opt/ros/humble'))
                check(any(inside(resolved, p) for p in allowed), f'External library: {path} -> {resolved}')
    report['errors'] = errors
    report['elf_count'] = len(elfs)
    if args.output:
        args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    for error in errors:
        print('FAIL:', error)
    if errors:
        raise SystemExit(1)
    print(f'PASS: {len(packages)} packages, {len(elfs)} ELF files, robot/world resources and Python imports')
    print('PASS: no CUDA dependency, old workspace library, or user-site Python dependency')


if __name__ == '__main__':
    main()
