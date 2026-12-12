"""Check the launch files and Python code loaded by the Panda simulation."""
import sys
from importlib.util import find_spec
from pathlib import Path

DEMO = 'franka_learning_demos'


def differences(source, prefix, demo_dir):
    """Compare file contents even when a checkout preserves timestamps."""
    name = source.name
    copies = [
        ('launch', '**/*.launch.py', prefix / 'share' / name / 'launch'),
        ('scripts', '[!.]*', prefix / 'lib' / name),
    ]
    if name == DEMO:
        copies.append((name, '*.py', demo_dir))
    for folder, pattern, destination in copies:
        for path in (source / folder).glob(pattern):
            if not path.is_file():
                continue
            installed = destination / path.relative_to(source / folder)
            if not installed.is_file() or installed.read_bytes() != path.read_bytes():
                yield path.relative_to(source)


def main():
    from ament_index_python.packages import get_package_prefix

    packages = Path(__file__).resolve().parents[2] / 'packages'
    spec = find_spec(DEMO)
    if not spec or not spec.origin:
        sys.exit(f'找不到画圆模块，请运行 ./panda build {DEMO}')
    stale = []
    for name in ('franka_bringup', 'franka_moveit_config', DEMO):
        prefix = Path(get_package_prefix(name))
        changed = sorted(differences(packages / name, prefix, Path(spec.origin).parent))
        if changed:
            stale.append(name)
            for path in changed:
                print(f'安装副本缺失或与源码不同  {name}/{path}', file=sys.stderr)
    if stale:
        sys.exit('请重新编译后再检查：./panda build ' + ' '.join(stale))
    print('正常  启动文件、配套脚本和画圆 Python 模块与源码一致')


if __name__ == '__main__':
    main()
