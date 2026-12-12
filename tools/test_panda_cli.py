"""CLI 路由回归测试。使用临时工作区，不依赖 ROS、Docker 或实际设备。"""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class PandaCLI(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.repo = Path(tmp.name) / 'panda project'
        tools = self.repo / 'tools'
        tools.mkdir(parents=True)
        shutil.copy2(ROOT / 'panda', self.repo)
        (tools / 'workspace.bash').write_text(
            'repo=$(dirname "$0")\nws="$repo/.jazzy_ws"\n'
            'load_panda_workspace() { export PATH="$repo/tools:$PATH"; }\n')
        for name in ('ros2', 'build_jazzy'):
            stub = tools / name
            stub.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
            stub.chmod(0o755)
        docker = self.repo / 'run'
        shutil.copy2(tools / 'ros2', docker)

    def cli(self, *args, expected=0):
        result = subprocess.run([self.repo / 'panda', *args], cwd=self.repo.parent,
                                env={'PATH': os.defpath}, capture_output=True, text=True)
        self.assertEqual(result.returncode, expected, result.stderr)
        return result.stdout.splitlines()

    def test_sim_routes(self):
        for dual in (False, True):
            for moveit in (False, True):
                flags = (['--dual'] if dual else []) + (['--moveit'] if moveit else [])
                result = self.cli('sim', '--headless', *flags)
                self.assertIn('ROS_DOMAIN_ID=181', result[0])
                prefix = 'dual_' if dual else ''
                self.assertIn(f'sim_{prefix}moveit.launch.py' if moveit
                              else f'{prefix}franka_sim.launch.py', result)
                self.assertIn('no_render:=true', result)
                self.assertIn('use_rviz:=false', result)

    def test_demo_is_simulation_only(self):
        self.assertEqual(self.cli('demo', 'circle', '--headless'),
                         ['launch', 'franka_learning_demos', 'circle.launch.py',
                          f'config_file:={self.repo}/packages/franka_learning_demos/config/circle_sim.yaml',
                          'gui:=false', 'keep_alive:=false'])
        self.cli('demo', 'circle', '--real', expected=2)
        self.cli('sim', '--real', expected=2)

    def test_mujoco_debug_logging_is_opt_in(self):
        for args in [('sim',), ('sim', '--dual', '--moveit'), ('demo', 'circle')]:
            self.assertNotIn('verbose:=true', self.cli(*args))
            result = self.cli(*args, '--verbose', '--headless')
            self.assertIn('verbose:=true', result)
            self.assertIn('gui:=false' if args[0] == 'demo' else 'headless:=true', result)
            self.cli(*args, '--verbose', '--real', expected=2)

    def test_build(self):
        self.assertEqual(self.cli('build', 'franka_hardware'),
                         ['--packages-up-to', 'franka_hardware'])

    def test_docker_passes_arguments_without_shell_expansion(self):
        args = ['ros2', 'param', 'get', 'some name', '$(false)']
        self.assertEqual(self.cli('--docker', *args), ['--', './src/panda', *args])
        self.assertEqual(self.cli('run', '--docker', str(self.repo / 'tools/ros2'), 'a b'),
                         ['--', './src/panda', 'run', 'src/tools/ros2', 'a b'])


if __name__ == '__main__':
    unittest.main()
