#!/usr/bin/env python3
"""Create a relocatable Ubuntu 22.04 CPU simulation and navigation source bundle."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tarfile


ROOT = Path(__file__).resolve().parents[1]
TORCH_ARCHIVE = '.deps/downloads/libtorch-cxx11-abi-2.3.0-cpu.zip'
TORCH_SHA256 = 'f60009d2a74b6c8bdb174e398c70d217b7d12a4d3d358cd1db0690b32f6e193b'

# Deliberately list the source trees required at runtime/build time. This avoids
# silently copying unrelated CUDA/PCT-planner workspaces into a CPU deployment.
SOURCE_DIRS = [
    'src/Mid360_imu_sim',
    'src/livox_ros_driver2',
    'src/fast_lio',
    'src/open3d_loc',
    'src/jie_3d_nav',
    'src/planner',
    'src/quadruped_navigation',
    'src/uav_simulator/Utils/quadrotor_msgs',
    'src/uav_simulator/Utils/waypoint_generator',
    'src/unitree_guide/models',
    'src/unitree_guide/unitree_guide/unitree_guide',
    'src/unitree_guide/unitree_ros/unitree_controller',
    'src/unitree_guide/unitree_ros/unitree_gazebo',
    'src/unitree_guide/unitree_ros/unitree_legged_control',
    'src/unitree_guide/unitree_ros/robots/a1_description',
    'src/unitree_guide/unitree_ros_to_real/unitree_legged_msgs',
]
DEFAULT_MAPS = ('maps/fastlio_20260921_212438.pcd',)
DOCS = (
    'docs/cpu_deployment.md',
    'docs/cpu_migration.md',
    'docs/global_planning_lab.md',
    'docs/cpu_dependency_audit.md',
    'docs/fastlio_mapping.md',
    'docs/navigation_manual_check.md',
    'docs/navigation_stairs_diagnosis.md',
    'docs/pcd_navigation.md',
    'docs/rl_keyboard_stairs.md',
)


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def copy_map(source, dest):
    source = source.resolve()
    if not source.is_file():
        raise SystemExit(f'PCD map does not exist: {source}')
    try:
        relative = source.relative_to(ROOT)
    except ValueError:
        relative = Path('maps') / source.name
    target = dest / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)
    return str(relative)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path,
                        default=ROOT / 'dist/unitree-navigation-cpu-ubuntu22.04-amd64')
    parser.add_argument('--map', action='append', type=Path, default=[], metavar='PCD',
                        help='add a PCD map (can be supplied more than once)')
    parser.add_argument('--without-default-map', action='store_true',
                        help='do not include the Building verification PCD')
    parser.add_argument('--stage-only', action='store_true',
                        help='prepare an unpacked workspace for relocation tests')
    args = parser.parse_args()
    dest = args.output.resolve()
    archive = dest.with_name(dest.name + '.tar.gz')
    if dest.exists() or archive.exists():
        raise SystemExit(f'Output already exists; choose another --output: {dest}')

    source_torch = ROOT / TORCH_ARCHIVE
    if not source_torch.is_file() or sha256(source_torch) != TORCH_SHA256:
        raise SystemExit('Missing/invalid pinned LibTorch archive; run scripts/install_libtorch_cpu.sh first.')

    dest.mkdir(parents=True)
    ignore = shutil.ignore_patterns('.git', '__pycache__', '*.pyc', 'build', 'install', 'log', 'library')
    for relative in SOURCE_DIRS + ['scripts', 'deploy']:
        source = ROOT / relative
        if not source.is_dir():
            raise SystemExit(f'Missing source required by the bundle: {source}')
        shutil.copytree(source, dest / relative, ignore=ignore)
    for relative in ('auto.sh', 'README.md', *DOCS):
        source = ROOT / relative
        if source.is_file():
            target = dest / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
    for license_path in ROOT.glob('LICENSE*'):
        if license_path.is_file():
            shutil.copy2(license_path, dest / license_path.name)

    deployment_doc = (ROOT / 'docs/cpu_migration.md').read_text()
    for doc in DOCS:
        deployment_doc = deployment_doc.replace(f']({Path(doc).name})', f']({doc})')
    (dest / 'DEPLOYMENT.md').write_text(deployment_doc)
    (dest / TORCH_ARCHIVE).parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source_torch, dest / TORCH_ARCHIVE)
    (dest / '.deps/COLCON_IGNORE').touch()

    map_sources = [] if args.without_default_map else [ROOT / item for item in DEFAULT_MAPS]
    map_sources.extend(args.map)
    copied_maps = []
    for map_source in dict.fromkeys(map_sources):
        copied_maps.append(copy_map(map_source, dest))

    revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    changes = subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, text=True).strip()
    manifest = {
        'release_version': (ROOT / 'deploy/RELEASE_VERSION').read_text().strip(),
        'created_utc': datetime.now(timezone.utc).isoformat(),
        'base_git_commit': revision,
        'includes_working_tree_changes': bool(changes),
        'platform': 'Ubuntu 22.04 amd64; ROS 2 Humble; Python 3.10',
        'scope': ('A1 Gazebo Classic CPU RL, FAST-LIO2 mapping, Open3D PCD localization, '
                  'jie OctoMap/global planning and EGO-based navigation'),
        'libtorch': {'version': '2.3.0+cpu cxx11 ABI', 'archive': TORCH_ARCHIVE,
                     'sha256': TORCH_SHA256},
        'apt_dependencies': 'deploy/apt-packages.txt (download using installer; no .deb files bundled)',
        'source_directories': SOURCE_DIRS,
        'pcd_maps': copied_maps,
    }
    (dest / 'manifest.json').write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + '\n')
    files = sorted(p for p in dest.rglob('*') if p.is_file())
    (dest / 'SHA256SUMS').write_text(''.join(f'{sha256(p)}  {p.relative_to(dest)}\n' for p in files))
    print(f'Prepared {dest}; {len(files)} files', flush=True)
    if not args.stage_only:
        with tarfile.open(archive, 'w:gz', compresslevel=1) as out:
            out.add(dest, arcname=dest.name)
        checksum = archive.with_name(archive.name + '.sha256')
        checksum.write_text(f'{sha256(archive)}  {archive.name}\n')
        print(f'Bundle: {archive} ({archive.stat().st_size / 1024**2:.1f} MiB)')
        print(f'Checksum: {checksum}')


if __name__ == '__main__':
    main()
