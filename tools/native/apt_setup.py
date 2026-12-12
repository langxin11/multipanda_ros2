"""Ubuntu Noble 上的 Jazzy 安装预检与临时镜像选择。"""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from email.utils import parsedate_to_datetime
import os
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import monotonic

MIRRORS = {
    'ustc': 'https://mirrors.ustc.edu.cn',
    'tuna': 'https://mirrors.tuna.tsinghua.edu.cn',
    'huawei': 'https://repo.huaweicloud.com',
}
ROS_KEY = Path('/usr/share/keyrings/ros2-archive-keyring.gpg')
UBUNTU_KEY = Path('/usr/share/keyrings/ubuntu-archive-keyring.gpg')
ESM = Path('/etc/apt/sources.list.d')
INSTALL = ['install', '--no-remove', '--no-install-recommends']


def output(*args):
    return subprocess.check_output(args, text=True).strip()


def inspect_system():
    versions = sorted(p.parent.name for p in Path('/opt/ros').glob('*/setup.bash'))
    print('已安装的 ROS 发行版：' + ('、'.join(versions) or '未检测到'))
    targets = output('apt-get', 'indextargets', '--no-release-info', '--format',
                     '$(SITE) $(RELEASE) $(COMPONENT)', 'Identifier: Packages')
    entries = [line.split() for line in targets.splitlines()]
    missing = [suite for suite in ('noble', 'noble-updates', 'noble-security', 'noble-backports')
               if not any(row[1:] == [suite, 'main'] for row in entries)]
    if not any(row[1:] == ['noble', 'universe'] for row in entries):
        missing.append('universe')
    if missing:
        print('系统源未检测到 ' + '、'.join(missing) + '。建议选择 auto 临时补齐索引。')
    return any('/ros2/ubuntu' in row[0] for row in entries if row)


def probe(name, ros_key):
    """同时验证 Ubuntu 更新索引和 ROS 索引，排除返回网页的代理。"""
    start = monotonic()
    dates = []
    for path, key in [('ubuntu/dists/noble-security', UBUNTU_KEY),
                      ('ubuntu/dists/noble-updates', UBUNTU_KEY),
                      ('ros2/ubuntu/dists/noble', ros_key)]:
        try:
            data = subprocess.check_output(
                ['curl', '-fsSL', '--proto', '=https', '--max-time', '8', '--max-filesize',
                 '1048576', f'{MIRRORS[name]}/{path}/InRelease'], stderr=subprocess.DEVNULL)
            subprocess.run(['gpgv', '--keyring', str(key), '-'], input=data, check=True,
                           stderr=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
        except subprocess.CalledProcessError as exc:
            return None, f'{path} 的 {exc.cmd[0]} 失败，退出码 {exc.returncode}'
        date = re.search(rb'^Date: (.+)$', data, re.MULTILINE)
        if not date:
            return None, f'{path} 缺少日期'
        dates.append(parsedate_to_datetime(date[1].decode('ascii')))
    elapsed = monotonic() - start
    # 优先使用较新的安全、更新和 ROS 索引，同步进度一致时才比较速度。
    rank = tuple(-date.timestamp() for date in dates) + (elapsed,)
    return rank, f'签名通过，安全索引 {dates[0]:%m-%d %H:%M} UTC，耗时 {elapsed:.2f} 秒'


def choose(mirror, key):
    if mirror == 'system':
        return mirror
    names = list(MIRRORS) if mirror in ('ask', 'auto') else [mirror]
    print('检查国内镜像的签名索引…')
    available = {}
    with ThreadPoolExecutor(max_workers=3) as pool:
        for name, (rank, reason) in zip(names, pool.map(lambda n: probe(n, key), names)):
            if rank is not None:
                available[name] = rank
            print(f'  {name}  {MIRRORS[name]}  {reason}')
    if mirror == 'ask':
        mirror = input('本次使用哪个源？[回车=auto 临时镜像 / system 系统源 / '
                       'ustc / tuna / huawei / q 取消] ').strip() or 'auto'
        if mirror == 'system':
            return mirror
        if mirror == 'q':
            raise SystemExit('已取消。')
    if mirror == 'auto' and available:
        return min(available, key=available.get)
    if mirror not in available:
        raise SystemExit('所选镜像无法使用。请检查网络、代理和系统时间，或指定 --mirror system。')
    return mirror


def sources(name, key):
    base = MIRRORS[name]
    return f"""Types: deb
URIs: {base}/ubuntu
Suites: noble noble-updates noble-security noble-backports
Components: main restricted universe multiverse
Architectures: amd64
Targets: Packages
Signed-By: {UBUNTU_KEY}

Types: deb
URIs: {base}/ros2/ubuntu
Suites: noble
Components: main
Architectures: amd64
Targets: Packages
Signed-By: {key}
"""


def source_options(file):
    return ['-o', f'Dir::Etc::sourcelist={file}', '-o', 'Dir::Etc::sourceparts=-',
            '-o', 'APT::Get::List-Cleanup=false', '-o', 'Acquire::Languages=none']


def refresh(options, *, sudo=False):
    subprocess.run((['sudo'] if sudo else []) + ['apt-get', *options, '-q', 'update',
                   '--error-on=any', '-o', 'Acquire::Retries=2', '-o', 'Acquire::https::Timeout=15'],
                   check=True)


def check_options(tmp, text, esm):
    """只写临时索引。非特权进程不用系统认证文件，ESM 复用已有缓存。"""
    source = tmp / 'mirror.sources'
    source.write_text(text)
    lists = tmp / 'lists'
    (lists / 'partial').mkdir(parents=True)
    config = tmp / 'check.conf'
    config.write_text(''.join(f'#clear APT::Update::{hook};\n' for hook in
                              ('Pre-Invoke', 'Post-Invoke', 'Post-Invoke-Success')))
    options = source_options(source) + ['-c', str(config), '-o', f'Dir::State::lists={lists}/',
                                        '-o', 'Dir::Cache::pkgcache=', '-o', 'Dir::Cache::srcpkgcache=']
    refresh(options)
    if esm:
        source.write_text(text + esm)
        for index in Path('/var/lib/apt/lists').glob('esm.ubuntu.com_*'):
            (lists / index.name).symlink_to(index)
    return options


@contextmanager
def install_options(text):
    if not text:
        yield []
        return
    # sudo apt-get 只读取 root 拥有的临时文件，保留其他源的缓存和配置。
    path = output('sudo', 'mktemp', '/run/multipanda-XXXXXXXX.sources')
    try:
        subprocess.run(['sudo', 'tee', path], input=text, text=True,
                       stdout=subprocess.DEVNULL, check=True)
        yield source_options(path)
    finally:
        subprocess.run(['sudo', 'unlink', path], check=True)


def plan(options, packages, *, sudo=False):
    cmd = ['apt-get', *options, '-s', *INSTALL, *packages]
    if sudo:
        cmd = ['sudo', 'LC_ALL=C', *cmd]
    result = subprocess.run(cmd, env={**os.environ, 'LC_ALL': 'C'}, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True)
    if result.returncode:
        print(result.stdout[-3500:], file=sys.stderr)
        raise SystemExit('依赖解析失败。请检查 noble-updates、Ubuntu Pro 和 apt-mark showhold，'
                         '或换用 ./panda setup --check --mirror auto。未执行依赖安装。')
    summary = re.search(r'(\d+) upgraded, (\d+) newly installed, (\d+) to remove', result.stdout)
    if summary:
        print('APT 模拟结果：升级 {} 个，新装 {} 个，移除 {} 个。'.format(*summary.groups()))
    else:
        print('APT 依赖解析通过。')


def main(mode, mirror, deb, *packages):
    check = mode == '--check'
    existing = inspect_system()
    if mirror == 'ask':
        if check:
            mirror = 'auto'
        elif not sys.stdin.isatty():
            mirror = 'system'
    with TemporaryDirectory(prefix='panda-apt-') as folder:
        tmp = Path(folder)
        key = ROS_KEY
        if not key.exists() and not (check and mirror == 'system'):
            subprocess.run(['dpkg-deb', '-x', deb, folder], check=True)
            key = tmp / ROS_KEY.relative_to('/')
        selected = choose(mirror, key)
        print('本次软件源：' + selected)
        esm = ''.join('\n' + p.read_text().strip() + '\n' for p in sorted(ESM.glob('ubuntu-esm-*.sources')))
        if check:
            options = [] if selected == 'system' else check_options(tmp, sources(selected, key), esm)
            if not options:
                print('仅检查系统已有的 APT 索引。')
            plan(options, packages)
            return
        if not ROS_KEY.exists() and not existing:
            subprocess.run(['sudo', 'dpkg', '-i', deb], check=True)
        text = ''
        if selected != 'system':
            if not ROS_KEY.exists():
                raise SystemExit('已有自定义 ROS 源但缺少官方密钥，请使用 --mirror system。')
            text = sources(selected, ROS_KEY) + esm
        with install_options(text) as options:
            refresh(options, sudo=True)
            plan(options, packages, sudo=True)
            subprocess.run(['sudo', 'apt-get', *options, *INSTALL, *packages], check=True)


if __name__ == '__main__':
    try:
        main(*sys.argv[1:])
    except subprocess.CalledProcessError as exc:
        raise SystemExit(f'命令 {exc.cmd[0]} 失败（{exc.returncode}）。请检查上方报错、软件源签名、'
                         '网络或 sudo 权限，修复后可重跑 ./panda setup。')
    except (OSError, ValueError) as exc:
        raise SystemExit(f'无法检查系统依赖：{exc}')
    except (KeyboardInterrupt, EOFError):
        raise SystemExit('已取消。')
