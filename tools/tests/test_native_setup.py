"""原生安装入口的离线测试。不会调用 sudo 或安装软件包。"""
import fcntl
import hashlib
import io
import os
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
from env import apt_setup as apt
from env.check_install import differences


class InstallCheck(unittest.TestCase):
    def test_missing_or_outdated_launch_and_scripts(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            source = root / 'franka_bringup'
            prefix = root / 'install'
            launch = Path('launch/sim/franka_sim.launch.py')
            script = Path('scripts/sim_joint_state_publisher')
            for relative, installed in [
                (launch, prefix / 'share' / source.name / launch),
                (script, prefix / 'lib' / source.name / script.name),
            ]:
                original = source / relative
                original.parent.mkdir(parents=True)
                original.write_text('new')
                self.assertEqual(list(differences(source, prefix, None)), [relative])
                installed.parent.mkdir(parents=True)
                installed.write_text('old')
                os.utime(installed, ns=(original.stat().st_atime_ns, original.stat().st_mtime_ns))
                self.assertEqual(list(differences(source, prefix, None)), [relative])
                installed.write_text('new')
                self.assertEqual(list(differences(source, prefix, None)), [])

    def test_demo_module_checked_but_live_yaml_excluded(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            source = root / 'franka_learning_demos'
            module = Path(source.name) / 'circle_demo.py'
            (source / source.name).mkdir(parents=True)
            (source / module).write_text('new')
            (source / 'config').mkdir()
            (source / 'config/circle_sim.yaml').write_text('radius: 0.04')
            installed = root / 'site-packages' / source.name
            installed.mkdir(parents=True)
            self.assertEqual(list(differences(source, root, installed)), [module])
            (installed / module.name).symlink_to(source / module)
            self.assertEqual(list(differences(source, root, installed)), [])


class AptSetup(unittest.TestCase):
    def test_real_posix_lock_not_just_file_presence(self):
        with tempfile.NamedTemporaryFile() as lock, patch.object(apt, 'LOCKS', (lock.name,)):
            self.assertIsNone(apt.apt_lock_holder())
            fcntl.lockf(lock, fcntl.LOCK_EX)
            self.assertEqual(apt.apt_lock_holder(), (str(os.getpid()), lock.name))
            fcntl.lockf(lock, fcntl.LOCK_UN)
            self.assertIsNone(apt.apt_lock_holder())

    def test_refresh_retries_once_when_an_updater_wins_the_race(self):
        busy = ('903731', '/var/lib/apt/lists/lock')
        error = subprocess.CalledProcessError(100, ['sudo', 'apt-get'])
        with patch.object(apt, 'apt_lock_holder', side_effect=[busy, busy, None]), \
             patch.object(apt, 'sleep') as sleep, redirect_stdout(io.StringIO()), \
             patch.object(subprocess, 'run', side_effect=[error, None]) as run:
            apt.refresh([], sudo=True)
            sleep.assert_called_once()
            self.assertEqual(run.call_count, 2)
            self.assertEqual(run.call_args_list[0], run.call_args_list[1])

    def test_wait_timeout_and_unrelated_error(self):
        with patch.object(apt, 'apt_lock_holder', return_value=('42', 'lock')), \
             patch.object(apt, 'monotonic', side_effect=[0, apt.LOCK_TIMEOUT]), \
             self.assertRaisesRegex(SystemExit, '等待超时.*42'):
            apt.wait_for_apt()
        with patch.object(apt, 'apt_lock_holder', return_value=None), \
             patch.object(subprocess, 'run', side_effect=subprocess.CalledProcessError(100, ['apt-get'])) as run:
            with self.assertRaises(subprocess.CalledProcessError):
                apt.refresh([], sudo=True)
            self.assertEqual(run.call_count, 1)

    def test_auto_prefers_current_security_index_then_speed(self):
        ranks = {'ustc': (-10, -8, -6, 0.7), 'tuna': (-10, -8, -6, 0.9),
                 'huawei': (-9, -8, -6, 0.1)}
        with patch.object(apt, 'probe', side_effect=lambda name, _: (ranks[name], 'ok')), \
             redirect_stdout(io.StringIO()):
            self.assertEqual(apt.choose('auto', apt.ROS_KEY), 'ustc')
            self.assertEqual(apt.choose('tuna', apt.ROS_KEY), 'tuna')

    def test_reject_bad_signature(self):
        with patch.object(subprocess, 'check_output', return_value=b'not signed'), \
             patch.object(subprocess, 'run', side_effect=subprocess.CalledProcessError(1, ['gpgv'])), \
             self.assertRaises(SystemExit), redirect_stdout(io.StringIO()):
            apt.choose('auto', apt.ROS_KEY)

    def test_system_check_uses_cache_only(self):
        with patch.object(apt, 'inspect_system'), patch.object(subprocess, 'run') as run, \
             patch.object(apt, 'wait_for_apt', side_effect=AssertionError('预检不等待系统锁')):
            run.return_value.returncode = 0
            run.return_value.stdout = '0 upgraded, 3 newly installed, 0 to remove'
            with redirect_stdout(io.StringIO()):
                apt.main('--check', 'system', '', 'ros-jazzy-desktop')
            self.assertEqual(run.call_count, 1)
            self.assertEqual(run.call_args.args[0], ['apt-get', '-s', *apt.INSTALL, 'ros-jazzy-desktop'])

    def test_check_uses_temporary_signed_sources_and_retains_esm(self):
        with tempfile.TemporaryDirectory() as folder:
            tmp = Path(folder)
            with patch.object(apt, 'refresh') as update:
                options = apt.check_options(tmp, apt.sources('ustc', apt.ROS_KEY), '\n# ESM marker\n')
            update.assert_called_once_with(options)
            self.assertIn('Dir::Etc::sourceparts=-', options)
            self.assertIn(f'Dir::State::lists={tmp}/lists/', options)
            text = (tmp / 'mirror.sources').read_text()
            for required in ['noble-updates', 'noble-security', 'universe', 'ESM marker',
                             str(apt.UBUNTU_KEY), str(apt.ROS_KEY)]:
                self.assertIn(required, text)

    def test_failed_plan_stops_before_install_and_cleans_up(self):
        with patch.object(apt, 'ROS_KEY', Path(__file__)), patch.object(apt, 'inspect_system'), \
             patch.object(apt, 'wait_for_apt'), \
             patch.object(apt, 'choose', return_value='ustc'), patch.object(apt, 'refresh'), \
             patch.object(apt, 'output', return_value='/run/temp.sources'), \
             patch.object(apt, 'plan', side_effect=SystemExit(1)), patch.object(subprocess, 'run') as run:
            with self.assertRaises(SystemExit), redirect_stdout(io.StringIO()):
                apt.main('install', 'ustc', '', 'ros-jazzy-desktop')
            self.assertEqual([call.args[0] for call in run.call_args_list], [
                ['sudo', 'tee', '/run/temp.sources'], ['sudo', 'unlink', '/run/temp.sources']])

    def test_cli_dry_run_invalid_options_and_docker(self):
        cli = TOOLS.parent / 'panda'
        result = subprocess.run([cli, 'setup', '--mirror', 'auto', '--dry-run'],
                                env={'PATH': os.defpath}, text=True, capture_output=True, check=True)
        self.assertIn('ros-jazzy-moveit', result.stdout.splitlines())
        for args in [('setup', '--check', '--mirror', 'bad'), ('setup', '--check', '--mirror'),
                     ('setup', '--dry-run', '--check'), ('--docker', 'setup', '--check')]:
            result = subprocess.run(
                [cli, *args], capture_output=True, env={'PATH': os.defpath}, check=False
            )
            self.assertEqual(result.returncode, 2, args)


class Download(unittest.TestCase):
    def test_resume_and_corrupt_cache(self):
        with tempfile.TemporaryDirectory() as folder:
            data = b'0123456789' * 1024
            src = Path(folder) / 'payload'
            src.write_bytes(data)
            dest = Path(folder) / 'downloads' / 'archive'
            dest.parent.mkdir()
            cmd = ['bash', '-ec', 'source "$1"; ws=$2; download archive "$3" "$4"',
                   'test', TOOLS / 'env/download.bash', folder, src.as_uri(),
                   hashlib.sha256(data).hexdigest()]
            for partial in [data[:100], b'wrong', data]:
                dest.write_bytes(b'bad cache')
                dest.with_suffix('.part').write_bytes(partial)
                subprocess.run(cmd, check=True, capture_output=True)
                self.assertEqual(dest.read_bytes(), data)
            src.unlink()
            subprocess.run(cmd, check=True, capture_output=True)  # 断网复用
            src.write_bytes(b'tampered')
            dest.unlink()
            self.assertNotEqual(subprocess.run(cmd, capture_output=True, check=False).returncode, 0)
            self.assertFalse(dest.exists())


if __name__ == '__main__':
    unittest.main()
