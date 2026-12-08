"""Declared PROTO failures must be visible before scene/output startup."""
import hashlib
import io
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import MagicMock, patch
import urllib.error

from eo_runtime import assets, preflight
from eo_runtime.paths import set_project_root

ROOT = Path(__file__).resolve().parents[1]
set_project_root(ROOT)
from eo_cli import check_world_assets, configure, run_example
HEADER = '#VRML_SIM R2025a utf8\n'
URL = 'https://example.invalid/Floor.proto'


class WorldAssetsTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        (self.root / 'config').mkdir()
        (self.root / 'config/assets.json').write_text(json.dumps(dict(schema_version=1, network_timeout_s=6.0)), encoding="utf-8")
        self.world = self.root / 'worlds/test.wbt'
        self.world.parent.mkdir()
        self.cache = self.root / 'cache'
        self.cache.mkdir()
        self.world.write_text(HEADER, encoding="utf-8")

    def inspect(self, **kwargs):
        return assets.inspect_world_assets(self.root, [self.world], cache_dir=self.cache,
                                           allow_network=False, **kwargs)

    def remote(self):
        self.world.write_text(HEADER + f'EXTERNPROTO "{URL}"\n', encoding="utf-8")
        return self.cache / hashlib.sha1(URL.encode()).hexdigest()

    def test_recursive_local_dependencies_deduplicate_and_terminate_cycles(self):
        a = self.world.parent / 'a.proto'
        b = self.world.parent / 'b.proto'
        self.world.write_text(HEADER + 'EXTERNPROTO "a.proto"\nEXTERNPROTO "b.proto"\n', encoding="utf-8")
        a.write_text(HEADER + 'EXTERNPROTO "b.proto"\n', encoding="utf-8")
        b.write_text(HEADER + 'EXTERNPROTO "a.proto"\n', encoding="utf-8")
        result = self.inspect()
        self.assertTrue(result['ok'])
        self.assertEqual(result['checked_local_files'], 3)

    def test_missing_local_proto_fails_with_physical_consequence(self):
        self.world.write_text(HEADER + 'EXTERNPROTO "Floor.proto"\n', encoding="utf-8")
        result = self.inspect()
        self.assertFalse(result['ok'])
        self.assertIn('vehicle may fall', result['dependencies'][-1]['detail'])

    def test_comments_and_quoted_strings_are_not_declarations(self):
        self.world.write_text(HEADER + '# EXTERNPROTO "missing.proto"\nWorldInfo { info [ "EXTERNPROTO missing" ] }\n', encoding="utf-8")
        self.assertTrue(self.inspect()['ok'])

    def test_unquoted_or_empty_declarations_fail(self):
        for declaration in ('EXTERNPROTO', 'EXTERNPROTO Missing', 'EXTERNPROTO ""'):
            with self.subTest(declaration=declaration):
                self.world.write_text(HEADER + declaration, encoding="utf-8")
                self.assertFalse(self.inspect()['ok'])

    def test_valid_url_keyed_cache_works_offline_without_network_or_writes(self):
        cached = self.remote()
        cached.write_text(HEADER + 'PROTO Floor [] { Group {} }\n', encoding="utf-8")
        original = cached.read_bytes()
        with patch.object(assets.urllib.request, 'urlopen') as request:
            report = self.inspect()
            request.assert_not_called()
        self.assertTrue(report['ok'])
        self.assertEqual(report['dependencies'][-1]['status'], 'cached')
        self.assertEqual(cached.read_bytes(), original)
        self.assertEqual(list(self.cache.iterdir()), [cached])

    def test_empty_or_html_cache_entry_fails_without_repair_or_network_bypass(self):
        cached = self.remote()
        for contents in (b'', b'<html>download error</html>'):
            with self.subTest(contents=contents):
                cached.write_bytes(contents)
                with patch.object(assets.urllib.request, 'urlopen') as request:
                    report = assets.inspect_world_assets(self.root, [self.world], cache_dir=self.cache)
                    request.assert_not_called()
                self.assertFalse(report['ok'])
                self.assertEqual(report['dependencies'][-1]['status'], 'invalid_cache')
                self.assertEqual(cached.read_bytes(), contents)

    def test_offline_cache_miss_explains_missing_ground(self):
        self.remote()
        report = self.inspect()
        self.assertFalse(report['ok'])
        self.assertEqual(report['dependencies'][-1]['status'], 'not_cached')
        self.assertIn('vehicle may fall', report['dependencies'][-1]['consequence'])

    @staticmethod
    def response(status):
        response = MagicMock()
        response.status = status
        response.__enter__.return_value = response
        return response

    def test_http_head_checks_availability_without_populating_cache(self):
        self.remote()
        with patch.object(assets.urllib.request, 'urlopen', return_value=self.response(200)) as request:
            report = assets.inspect_world_assets(self.root, [self.world], cache_dir=self.cache, timeout_s=1.25)
        self.assertTrue(report['ok'])
        self.assertEqual(request.call_args.args[0].get_method(), 'HEAD')
        self.assertEqual(request.call_args.kwargs['timeout'], 1.25)
        self.assertEqual(list(self.cache.iterdir()), [])

    def test_head_not_supported_uses_bounded_range_get(self):
        for status in (405, 501):
            with self.subTest(status=status), patch.object(assets.urllib.request, 'urlopen', side_effect=[
                    urllib.error.HTTPError(URL, status, 'unsupported', {}, None), self.response(206)]) as request:
                ok, _ = assets._available(URL, 1.0)
                self.assertTrue(ok)
                retry = request.call_args.args[0]
                self.assertEqual(retry.get_method(), 'GET')
                self.assertEqual(retry.get_header('Range'), 'bytes=0-0')

    def test_http_error_and_timeout_are_reported_as_unavailable(self):
        self.remote()
        for error in (urllib.error.HTTPError(URL, 404, 'missing', {}, None), TimeoutError('timed out')):
            with self.subTest(error=error), patch.object(assets.urllib.request, 'urlopen', side_effect=error):
                report = assets.inspect_world_assets(self.root, [self.world], cache_dir=self.cache)
                self.assertFalse(report['ok'])
                self.assertEqual(report['dependencies'][-1]['status'], 'unavailable')

    def test_webots_url_uses_selected_installation_and_local_recursion(self):
        home = self.root / 'selected_webots'
        proto = home / 'projects/Floor.proto'
        proto.parent.mkdir(parents=True)
        proto.write_text(HEADER, encoding="utf-8")
        self.world.write_text(HEADER + 'EXTERNPROTO "webots://projects/Floor.proto"\n', encoding="utf-8")
        self.assertFalse(self.inspect()['ok'])
        self.assertTrue(self.inspect(webots_home=home)['ok'])
        proto.unlink()
        self.assertFalse(self.inspect(webots_home=home)['ok'])

    def test_file_urls_and_url_escaped_local_names_are_resolved(self):
        proto = self.root / 'floor with spaces.proto'
        proto.write_text(HEADER, encoding="utf-8")
        self.world.write_text(HEADER + f'EXTERNPROTO "{proto.as_uri()}"\n', encoding="utf-8")
        self.assertTrue(self.inspect()['ok'])
        self.world.write_text(HEADER + 'EXTERNPROTO "../floor%20with%20spaces.proto"\n', encoding="utf-8")
        self.assertTrue(self.inspect()['ok'])

    def test_invalid_config_and_timeout_fail_before_network(self):
        path = self.root / 'config/assets.json'
        valid = dict(schema_version=1, network_timeout_s=6.0)
        for raw in ({}, dict(valid, extra=1), dict(valid, schema_version=True),
                    dict(valid, network_timeout_s=True), dict(valid, network_timeout_s=float('nan')),
                    dict(valid, network_timeout_s=0), dict(valid, network_timeout_s=31)):
            with self.subTest(raw=raw):
                path.write_text(json.dumps(raw), encoding="utf-8")
                with self.assertRaises(ValueError):
                    self.inspect()
        path.write_text(json.dumps(valid), encoding="utf-8")
        with self.assertRaises(ValueError):
            self.inspect(timeout_s=float('inf'))

    def test_cli_reports_miss_and_refuses_to_overwrite_json(self):
        self.remote()
        output = self.root / 'report.json'
        argv = ['check_world_assets', str(self.world), '--cache-dir', str(self.cache), '--no-network', '--write-json', str(output)]
        with patch.object(check_world_assets, 'project_root', return_value=self.root), \
                patch.object(sys, 'argv', argv), patch('sys.stdout', new_callable=io.StringIO):
            self.assertEqual(check_world_assets.main(), 1)
            before = output.read_bytes()
            with patch('sys.stderr', new_callable=io.StringIO), self.assertRaises(SystemExit) as error:
                check_world_assets.main()
            self.assertEqual(error.exception.code, 2)
            self.assertEqual(output.read_bytes(), before)
        self.assertFalse(json.loads(before)['ok'])

    def test_real_asset_failure_stops_launcher_before_output_or_scene(self):
        for name in ('config', 'worlds'):
            shutil.copytree(ROOT / name, self.root / name, dirs_exist_ok=True,
                            ignore=shutil.ignore_patterns('.*', '*.wbproj'))
        (self.root / 'protos/generated').mkdir(parents=True)
        (self.root / 'protos/generated/AnimatedMavic.proto').write_text(HEADER, encoding="utf-8")
        # EoSensorTower and EoVehicleImu are deliberately absent in this copy, regardless of cache/network.
        output = self.root / 'must_not_exist'
        argv = ['run_example', 'single_drone', '--output', str(output)]
        original_inspect = assets.inspect_world_assets
        with patch.object(sys, 'argv', argv), patch.object(run_example, 'ROOT', self.root), \
                patch.object(configure, 'read_local', return_value={'webots_home':'/unused'}), \
                patch.object(preflight, 'check_controller_python'), \
                patch.object(assets, 'inspect_world_assets', side_effect=lambda root, worlds, **kwargs:
                             original_inspect(root, worlds, cache_dir=self.cache, allow_network=False, **kwargs)), \
                patch.object(run_example.subprocess, 'Popen') as start, \
                patch('sys.stderr', new_callable=io.StringIO) as diagnostic:
            with self.assertRaises(SystemExit) as error:
                run_example.main()
            self.assertEqual(error.exception.code, 2)
            self.assertIn('World assets unavailable before launch', diagnostic.getvalue())
            self.assertIn('EoSensorTower.proto', diagnostic.getvalue())
            self.assertIn('EoVehicleImu.proto', diagnostic.getvalue())
            self.assertIn('the vehicle IMU cannot load', diagnostic.getvalue())
            start.assert_not_called()
        self.assertFalse(output.exists())


if __name__ == '__main__':
    unittest.main()
