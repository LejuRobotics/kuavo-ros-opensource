#!/usr/bin/env python3
"""Install the isolated 4Pro dependency prefix from a full control checkout."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import tempfile

from build_workspace import inputs, digest
from prepare_workspace import prepare
from prepare_sdk_messages import prepare_sdk_messages
import release_bundle

PACKAGES = ('kuavo_common', 'kuavo_solver', 'hardware_node', 'humanoid_interface',
            'humanoid_estimation', 'kuavo_estimation', 'humanoid_interface_drake', 'humanoid_wbc')
FLAGS = ('-DCMAKE_BUILD_TYPE=Release', '-DCMAKE_ASM_COMPILER=/usr/bin/as',
         '-Dpybind11_DIR=/opt/drake/lib/cmake/pybind11', '-DOPENLET_EXPORT_4PRO=OFF')


def fingerprint(root):
    source = inputs(root)
    source.pop('installed/4pro/release.json', None)
    # Install-only resources and SDK Python files also invalidate cached exports.
    directories = ('kuavo_common', 'kuavo_solver', 'kuavo-ros-control-lejulib',
                   'kuavo_humanoid_sdk', *(('humanoid-control/' + name) for name in
                   ('humanoid_interface', 'humanoid_estimation', 'humanoid_interface_drake', 'humanoid_wbc')))
    for base in (root / 'src', root / 'src/openlet_4pro_overlay/src'):
        for directory in directories:
            for path in (base / directory).rglob('*'):
                if path.is_file() and '__pycache__' not in path.parts and path.suffix != '.pyc':
                    source[str(path.relative_to(root))] = digest(path)

    for name in ('src/robot_competition/scripts/install_4pro.py',
                 'src/robot_competition/cmake/install_4pro.cmake.in'):
        source[name] = hashlib.sha256((root / name).read_bytes()).hexdigest()
    data = dict(source=source, architecture=platform.machine(), flags=FLAGS,
                environment={key: os.environ.get(key, "") for key in
                             ("CFLAGS", "CXXFLAGS", "CPPFLAGS", "LDFLAGS",
                              "CMAKE_TOOLCHAIN_FILE", "ROBOT_VERSION", "PROJECT_VERSION_VAR")},
                compiler=subprocess.check_output(['gcc', '-dumpfullversion']).decode().strip(),
                packages=hashlib.sha256(subprocess.check_output(
                    ['dpkg-query', '-W', '-f=${Package}=${Version}\n'])).hexdigest())
    return hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()


def reusable(root, prefix, expected):
    try:
        release_bundle.validate(root, prefix)
        return json.loads((prefix / 'release.json').read_text()).get('input_digest') == expected
    except (OSError, ValueError, RuntimeError):
        return False


def publish(bundle, prefix, previous):
    prefix.parent.mkdir(parents=True, exist_ok=True)
    if prefix.exists():
        prefix.rename(previous)
    try:
        bundle.rename(prefix)
    except OSError:
        if previous.exists():
            previous.rename(prefix)
        raise


def install(root, binary, prefix):
    root, binary, prefix = (Path(p).resolve() for p in (root, binary, prefix))
    if platform.machine() != 'x86_64' or not release_bundle.native(root):
        raise RuntimeError('4Pro dependency export requires full x86_64 control sources')
    if prefix != root / 'installed/4pro':
        raise RuntimeError('4Pro dependency export must target the workspace installed/4pro prefix')
    expected = fingerprint(root)
    if reusable(root, prefix, expected):
        # A documentation-only commit can reuse the binaries with fresh provenance.
        release_bundle.create(root, prefix, input_digest=expected)
        print('[4Pro install] verified dependency bundle reused', flush=True)
        return
    binary.mkdir(parents=True, exist_ok=True)
    # The normal CI cleans the parent build space. No private source view is
    # created in the user's .competition directory or exported source checkout.
    with tempfile.TemporaryDirectory(prefix='openlet-4pro-', dir=binary) as directory:
        workspace = Path(directory)
        view = prepare(root, workspace / 'view')
        def missing_links(directory, names):
            missing = [name for name in names if (Path(directory) / name).is_symlink()
                       and not (Path(directory) / name).exists()]
            for name in missing:
                print('[4Pro install] source snapshot omits existing broken link: ' +
                      str(Path(directory) / name), flush=True)
            return missing
        shutil.copytree(view, workspace / 'src', symlinks=False, ignore=missing_links)
        shutil.rmtree(view)
        env = dict(os.environ)
        for key in ('CMAKE_PREFIX_PATH', 'ROS_PACKAGE_PATH', 'PYTHONPATH', 'PKG_CONFIG_PATH',
                    'LD_LIBRARY_PATH', 'DESTDIR', 'MAKEFLAGS', 'MFLAGS', 'MAKE'):
            env.pop(key, None)
        env['LD_LIBRARY_PATH'] = '/opt/drake/lib'
        env['CC'], env['CXX'] = 'ccache gcc', 'ccache g++'
        (Path.home() / '.config/lejuconfig').mkdir(parents=True, exist_ok=True)
        def run(args, extra=None):
            subprocess.run(['bash', '-c', 'source /opt/ros/noetic/setup.bash; exec "$@"', 'bash',
                            *map(str, args)], cwd=workspace, env=dict(env, **(extra or {})), check=True)
        # Mark the nested workspace before Catkin searches enclosing directories.
        (workspace / '.catkin_tools/profiles').mkdir(parents=True)
        run(['catkin', 'init', '--workspace', workspace])
        run(['catkin', 'config', '--workspace', workspace, '--source-space', workspace / 'src',
             '--build-space', workspace / 'build', '--devel-space', workspace / 'devel',
             '--log-space', workspace / 'logs', '--link-devel', '--no-install', '--install-space', prefix,
             '--extend', '/opt/ros/noetic', '--cmake-args', *FLAGS])
        run(['catkin', 'build', '--workspace', workspace, *PACKAGES, 'kuavo_msgs', 'ocs2_msgs',
             '--no-status', '-j2'])
        staging = workspace / 'stage'
        for package in ('catkin_tools_prebuild', *PACKAGES):
            run(['cmake', '--install', workspace / 'build' / package], {'DESTDIR': str(staging)})
        bundle = staging / prefix.relative_to('/')
        prepare_sdk_messages(root, workspace / 'devel', bundle / 'sdk')
        for ignore in bundle.rglob('.gitignore'):
            ignore.unlink()
        for cache in list(bundle.rglob('__pycache__')):
            shutil.rmtree(cache)
        (bundle / 'CATKIN_IGNORE').touch()
        libraries = [p for p in (bundle / 'lib').rglob('*') if p.is_file() and
                     ('.so' in p.suffixes or p.suffix == '.a')]
        if libraries:
            run(['strip', '--strip-unneeded', *libraries])
        if fingerprint(root) != expected:
            raise RuntimeError('Producer inputs changed during 4Pro dependency export')
        release_bundle.create(root, bundle, input_digest=expected)
        release_bundle.validate(root, bundle)
        publish(bundle, prefix, workspace / 'previous-bundle')
    print('[4Pro install] dependency bundle installed and verified: ' + str(prefix), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('root', type=Path)
    parser.add_argument('binary', type=Path)
    parser.add_argument('prefix', type=Path)
    args = parser.parse_args()
    install(args.root, args.binary, args.prefix)
