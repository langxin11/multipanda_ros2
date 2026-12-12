"""CLI 路由回归测试。使用临时工作区，不依赖 ROS、Docker 或实际设备。"""
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


class PandaCLI(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.repo = Path(tmp.name) / 'panda project'
        tools = self.repo / 'tools'
        env_dir = tools / 'env'
        env_dir.mkdir(parents=True)
        shutil.copy2(ROOT / 'panda', self.repo)
        shutil.copy2(ROOT / 'tools/env/gpu.bash', env_dir)
        (env_dir / 'workspace.bash').write_text(
            'repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)\n'
            'ws="$repo/.jazzy_ws"\n'
            'load_panda_workspace() { export PATH="$repo/tools:$PATH"; }\n')
        for stub in (tools / 'ros2', env_dir / 'build_jazzy'):
            stub.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
            stub.chmod(0o755)
        docker = self.repo / 'run'
        shutil.copy2(tools / 'ros2', docker)

    def cli(self, *args, expected=0):
        result = subprocess.run([self.repo / 'panda', *args], cwd=self.repo.parent,
                                env={'PATH': os.defpath, 'DISPLAY': ':77'}, capture_output=True,
                                text=True, check=False)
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

    def test_gpu_route(self):
        for args in [('demo', 'circle'), ('sim', '--dual', '--moveit')]:
            self.cli(*args, '--headless', '--gpu', expected=2)
            self.cli('--docker', *args, '--gpu', expected=2)

        # Use a cached mock renderer even on machines with no GL or GPU.
        bindir = self.repo / '.jazzy_ws/deps/virtualgl/opt/VirtualGL/bin'
        bindir.mkdir(parents=True)
        probe = bindir / 'glxinfo'
        probe.write_text('#!/bin/bash\necho "OpenGL renderer string: llvmpipe"\n')
        probe.chmod(0o755)
        shutil.copy2(probe, self.repo / 'tools/glxinfo')
        vgl = bindir / 'vglrun'
        shutil.copy2(probe, vgl)
        self.cli('demo', 'circle', '--gpu', expected=1)
        self.assertNotIn('--launch-prefix', self.cli('demo', 'circle'))
        vgl.write_text('#!/bin/bash\necho "OpenGL renderer string: Mesa Intel(R) Graphics"\n')
        for args in [('demo', 'circle'), ('sim', '--gpu')]:
            result = self.cli(*args)
            self.assertEqual(result[result.index('--launch-prefix-filter') + 1], '^mujoco_node$')
            self.assertIn('-d egl -c proxy', result[result.index('--launch-prefix') + 1])
        self.assertNotIn('--launch-prefix', self.cli('demo', 'circle', '--headless'))
        shutil.copy2(vgl, self.repo / 'tools/glxinfo')
        self.assertNotIn('--launch-prefix', self.cli('sim', '--gpu'))

    def test_build(self):
        self.assertEqual(self.cli('build', 'franka_hardware'),
                         ['--packages-up-to', 'franka_hardware'])

    def test_docker_passes_arguments_without_shell_expansion(self):
        args = ['ros2', 'param', 'get', 'some name', '$(false)']
        self.assertEqual(self.cli('--docker', *args), ['--', './src/panda', *args])
        self.assertEqual(self.cli('run', '--docker', str(self.repo / 'tools/ros2'), 'a b'),
                         ['--', './src/panda', 'run', 'src/tools/ros2', 'a b'])

    def test_verify_and_analyze_routes(self):
        for rel, tag in [
            ('tools/verify/verify_jazzy.py', 'verify_jazzy'),
            ('tools/verify/verify_circle_demo.py', 'verify_circle'),
            ('tools/ctl/analyze_switch.py', 'analyze_switch'),
            ('packages/franka_learning_demos/franka_learning_demos/report.py', 'analyze_circle'),
        ]:
            path = self.repo / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(f'import sys; print("{tag}", *sys.argv[1:])\n')
        (self.repo / 'packages/franka_learning_demos/franka_learning_demos/__init__.py').write_text('')

        self.assertEqual(self.cli('verify', '--scenario', 'single'),
                         ['verify_jazzy --scenario single'])
        self.assertEqual(self.cli('verify', 'circle', '--circle-only'),
                         ['verify_circle --circle-only'])
        self.assertEqual(self.cli('analyze', 'switch', 'experiments/mode_switch/run1'),
                         ['analyze_switch experiments/mode_switch/run1'])
        self.assertEqual(self.cli('analyze', 'circle', 'experiments/circle/run1', '--no-plots'),
                         ['analyze_circle experiments/circle/run1 --no-plots'])
        self.cli('analyze', expected=2)
        self.cli('analyze', 'circle', expected=2)
        self.cli('analyze', 'unknown', 'dir', expected=2)
        self.cli('--docker', 'analyze', 'switch', 'dir', expected=2)


if __name__ == '__main__':
    unittest.main()
