#!/usr/bin/env python3
"""Build offline factory overlays with synthetic development artifacts; no boot or ROS."""
import importlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import yaml

from test_release_bundle import COMMIT, RELEASE_VERSION, ReleaseFixture

ROOT = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT))
factory = importlib.import_module('assemble_factory_root')
assemble = factory.assemble
STATUS_UNIT = factory.STATUS_UNIT
status = importlib.import_module('factory_status').status
InstallationError = importlib.import_module('install_inactive_release').InstallationError
boot_fixture = importlib.import_module('prepare_factory_boot_fixture')

INPUTS = ROOT / 'contracts/robot-configuration-v1'


class FactoryRootTest(unittest.TestCase):

    def fixture(self, root):
        application = root / 'application'
        application.mkdir()
        app = ReleaseFixture(application)
        app.build()
        maintenance = root / 'maintenance'
        maintenance.mkdir()
        recovery = ReleaseFixture(maintenance)
        recovery.build()
        return app, recovery

    def assemble(self, output, application, maintenance, **kwargs):
        return assemble(output, INPUTS / 'device.example.json', INPUTS / 'calibration.example.json',
                        kwargs.get('model', 'stack_4wd'), application.output,
                        kwargs.get('application_commit', COMMIT), maintenance.output,
                        kwargs.get('maintenance_commit', COMMIT), network=kwargs.get('network'),
                        studica_rt_headless=kwargs.get('studica_rt_headless', False))

    def test_rt_headless_policy_masks_only_the_legacy_service(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            app, maintenance = self.fixture(root)
            output = root / 'headless'
            receipt = self.assemble(output, app, maintenance, studica_rt_headless=True)
            units = output / 'etc/systemd/system'
            self.assertEqual(receipt['studica_rt_headless_unit_masks'], ['brltty.service'])
            self.assertEqual(os.readlink(units / 'brltty.service'), '/dev/null')
            self.assertFalse(os.path.lexists(units / 'systemd-udev-settle.service'))
            self.assertFalse(os.path.lexists(units / 'systemd-udevd.service'))
            generic = root / 'generic'
            receipt = self.assemble(generic, app, maintenance)
            self.assertNotIn('studica_rt_headless_unit_masks', receipt)
            self.assertFalse(os.path.lexists(generic / 'etc/systemd/system/brltty.service'))

    def test_independent_artifacts_and_status_only_boot(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            app, recovery = self.fixture(root)
            output = root / 'image'
            report = self.assemble(output, app, recovery)
            app_path = output / 'opt/studica/releases' / RELEASE_VERSION
            maintenance = output / 'opt/studica/maintenance'
            self.assertTrue((app_path / 'metadata/DO_NOT_ACTIVATE').is_file())
            self.assertTrue((maintenance / 'metadata/DO_NOT_ACTIVATE').is_file())
            self.assertFalse(maintenance.is_symlink())
            self.assertFalse(os.path.samefile(app_path / 'install/setup.bash',
                                              maintenance / 'install/setup.bash'))
            self.assertFalse((output / 'opt/studica/current').exists())
            self.assertFalse(report['activation_authorized'])
            self.assertFalse(report['bootable_os_present'])
            self.assertFalse(report['cryptographic_signature_verified'])
            self.assertEqual(status(output)['state'], 'UNCOMMISSIONED')
            process = subprocess.run(
                ['/usr/bin/python3', str(output / 'usr/local/lib/studica/factory_status.py'),
                 '--root', str(output)], env={'PATH': '/usr/bin:/bin'},
                capture_output=True, text=True, check=True, timeout=5)
            self.assertEqual(json.loads(process.stdout)['state'], 'UNCOMMISSIONED')
            status_command = output / 'usr/local/bin/studica-robot-status'
            snapshot = subprocess.run(
                ['/usr/bin/python3', '-B', str(status_command), '--root', str(output)],
                env={'PATH': '/usr/bin:/bin'}, capture_output=True, text=True, check=True, timeout=5)
            report_status = json.loads(snapshot.stdout)
            self.assertEqual(report_status['state'], 'UNCOMMISSIONED')
            self.assertEqual(report_status['identity']['domain_id'], 78)
            self.assertEqual(report_status['release']['factory_version_declared'], RELEASE_VERSION)
            self.assertFalse(report_status['motion_authorized'])
            self.assertIsNone(report_status['runtime']['ready_disarmed'])

            self.assertTrue((output / 'etc/studica-factory-uncommissioned').is_file())
            for name in ('studica-minimal.service', 'studica-minimal-recovery.service',
                         'studica-minimal-activate@.service'):
                unit = (output / 'etc/systemd/system' / name).read_text()
                self.assertIn('ConditionPathExists=!/etc/studica-factory-uncommissioned', unit)
            wants = output / 'etc/systemd/system/multi-user.target.wants'
            self.assertEqual([p.name for p in wants.iterdir()], [STATUS_UNIT])
            self.assertEqual((wants / STATUS_UNIT).readlink(), Path('../' + STATUS_UNIT))
            status_unit = (output / 'etc/systemd/system' / STATUS_UNIT).read_text()
            self.assertIn('TimeoutStartSec=30', status_unit.splitlines())
            self.assertIn('PrivateNetwork=yes', status_unit.splitlines())
            self.assertIn('DynamicUser=yes', status_unit.splitlines())
            selection = json.loads((output / 'etc/studica/model-selection.json').read_text())
            self.assertEqual(selection['configuration_sha256'], report['configuration_sha256'])
            self.assertFalse(selection['motion_authorized'])
            self.assertEqual(report['maintenance']['source_commit'], COMMIT)

    def test_factory_embeds_network_review_without_installing_connection_profiles(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            app, recovery = self.fixture(root)
            output = root / 'image'
            network = ROOT / 'contracts/network-configuration-v1/network.example.json'
            report = self.assemble(output, app, recovery, network=network)
            self.assertFalse(report['network_review']['activation_authorized'])
            self.assertEqual(report['network_review']['device_id'], report['device_id'])
            self.assertTrue((output / 'etc/studica/network-review/candidates/wifi.nmconnection').is_file())
            self.assertFalse((output / 'etc/NetworkManager').exists())
            self.assertEqual(status(output)['state'], 'UNCOMMISSIONED')

    def test_boot_fixture_copies_policy_but_replaces_hardware_execution(self):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / 'seed'
            boot_fixture.prepare(output)
            config = yaml.safe_load((output / 'user-data').read_text())
            self.assertEqual(yaml.safe_load((output / 'network-config').read_text()),
                             {'version': 2, 'ethernets': {}})
            self.assertNotIn('network', config)
            self.assertNotIn('datasource_list', config)
            files = {item['path']: item['content'] for item in config['write_files']}
            for name in boot_fixture.UNITS:
                unit = files['/etc/systemd/system/' + name]
                original = (ROOT / 'deployment/minimal' / name).read_text()
                original_lines = [line for line in original.splitlines() if not line.startswith('ExecStart=')]
                fixture_lines = [line for line in unit.splitlines() if not line.startswith('ExecStart=')]
                self.assertEqual(original_lines, fixture_lines)
                self.assertIn('ExecStart=/usr/local/lib/studica-fixture/never-run.sh', unit)
            self.assertNotIn('/opt/studica/current/install', str(config))
            self.assertEqual(config['runcmd'][1][2:],
                             ['studica-factory-status.service', 'studica-boot-assert.service'])

    def test_existing_destination_preserved(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            app, recovery = self.fixture(root)
            output = root / 'image'
            output.mkdir()
            sentinel = output / 'calibration'
            sentinel.write_text('preserve')
            with self.assertRaisesRegex(ValueError, 'new directory'):
                self.assemble(output, app, recovery)
            self.assertEqual(sentinel.read_text(), 'preserve')

    def test_bad_maintenance_commit_no_output(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            app, recovery = self.fixture(root)
            output = root / 'image'
            with self.assertRaises(InstallationError):
                self.assemble(output, app, recovery, maintenance_commit='b' * 40)
            self.assertFalse(output.exists())

    def test_pending_model_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            app, recovery = self.fixture(root)
            output = root / 'image'
            with self.assertRaisesRegex(ValueError, 'available reviewed profile'):
                self.assemble(output, app, recovery, model='shanghai_x_drive')
            self.assertFalse(output.exists())

    def test_status_fails_closed_without_receipt_or_with_current(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            self.assertEqual(status(root)['state'], 'BLOCKED')
            app, recovery = self.fixture(root)
            output = root / 'image'
            self.assemble(output, app, recovery)
            (output / 'opt/studica/current').symlink_to('releases/missing')
            self.assertEqual(status(output)['state'], 'BLOCKED')
            self.assertFalse(status(output)['activation_authorized'])


if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]])
