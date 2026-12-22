"""Infrastructure tests only. No test invokes a real model or scores its ability."""
import asyncio
import copy
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault('MUJOCO_GL', 'egl')

from robot_bench.agent_harness.config import DEFAULT, ROOT, load_plan, private_output
from robot_bench.agent_harness.codex import command, event_metadata, execute, routing_settings
from robot_bench.agent_harness.runner import comparison, final_sweep, run_matrix, snapshot, verify_hashes
from robot_bench.agent_harness.service import Service


class PlanTests(unittest.TestCase):
    def test_exact_model_and_smoke_budget(self):
        plan = load_plan(models=['inkling-2-mini', 'another-local-model'], smoke=True)
        self.assertEqual([m['model'] for m in plan['models']], ['inkling-2-mini', 'another-local-model'])
        self.assertEqual(plan['cases'], ['roller_remove'])
        self.assertEqual(plan['budgets']['development_episodes'], 3)
        self.assertTrue(plan['inherit_codex_model_config'])
        with self.assertRaises(ValueError):
            load_plan(models=['inkling-2-mini', 'inkling-2-mini'])

    def test_invalid_config_and_public_output_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'config.json'
            for value in ({'budgets': {'development_episodes': 81}},
                          {'provider': {'base_url': 'https://user:secret@example.com/v1'}},
                          {'provider': {'base_url': 'http://localhost:8000/v1', 'wire_api': 'chat'}},
                          {'cases': ['not_a_case']}):
                path.write_text(json.dumps(value))
                with self.assertRaises(ValueError):
                    load_plan(path)
        with self.assertRaises(ValueError):
            private_output(ROOT / 'docs/results')

    def test_only_selected_model_routing_is_inherited(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            (home / 'config.toml').write_text('''model = "some-other-model"
model_provider = "local"
model_reasoning_effort = "high"
developer_instructions = "UNRELATED_INSTRUCTIONS"
[mcp_servers.private]
command = "private-tool"
[model_providers.local]
name = "Local"
base_url = "http://localhost:8000/v1"
wire_api = "responses"
env_key = "LOCAL_MODEL_TOKEN"
[model_providers.unused]
name = "UNRELATED_PROVIDER"
''')
            with patch.dict(os.environ, {'CODEX_HOME': tmp}):
                settings = routing_settings(DEFAULT)
                self.assertEqual(set(settings), {'model_provider', 'model_providers'})
                self.assertEqual(set(settings['model_providers']), {'local'})
                args = command('/usr/bin/codex', {'model': 'inkling-2-mini'}, home / 'solver', home / 'runtime', DEFAULT)
            self.assertEqual(args[args.index('--model') + 1], 'inkling-2-mini')
            config = (home / 'runtime/codex/config.toml').read_text()
            self.assertNotIn('UNRELATED', config)
            self.assertNotIn('some-other-model', config)
            try:
                import tomllib
            except ImportError:
                import tomli as tomllib
            self.assertEqual(tomllib.loads(config), settings)

    def test_metadata_exports_no_message_content(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            events = [{'type': 'item.completed', 'item': {'type': 'reasoning', 'text': 'SYNTHETIC_PRIVATE_MARKER'}},
                      {'type': 'thread.started', 'thread_id': 'not-a-valid-uuid'},
                      {'type': 'turn.completed', 'usage': {'input_tokens': 30, 'output_tokens': 2, 'unexpected': 'SYNTHETIC_PRIVATE_MARKER'}}]
            (path / 'events.private.jsonl').write_text('\n'.join(map(json.dumps, events)))
            result = event_metadata(path)
            self.assertTrue(result['turn_completed'])
            self.assertEqual(result['usage'], {'input_tokens': 30, 'output_tokens': 2})
            self.assertNotIn('SYNTHETIC_PRIVATE_MARKER', json.dumps(result))
            (path / 'events.private.jsonl').write_text(json.dumps({'type': 'error', 'message': 'model_not_found SYNTHETIC_PRIVATE_MARKER'}))
            self.assertEqual(event_metadata(path)['error_category'], 'model_unavailable')

    def test_model_errors_have_no_score_and_protocols_stay_separate(self):
        common = {'requested_model': 'inkling-2-mini', 'reasoning_effort': None, 'protocol_id': 'a'}
        complete = common | {'status': 'complete', 'score': 0, 'total': 1,
                             'results': [{'case': 'roller_remove', 'accepted_success': False}]}
        rows = [complete, common | {'status': 'model_unavailable', 'score': None},
                complete | {'protocol_id': 'b'}]
        groups = comparison(rows)
        self.assertEqual(len(groups), 2)
        self.assertEqual(groups[0]['scores'], [0])
        self.assertEqual(groups[0]['completed'], 1)

    def test_submission_includes_helpers_and_detects_changes(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            work = base / 'solver'
            work.mkdir()
            for name in ('controller.py', 'helper.py', 'connection.json'):
                (work / name).write_text('fixture')
            (work / 'scratch').mkdir()
            (work / 'scratch/view.png').write_bytes(b'fixture')
            hashes = snapshot(work, base / 'frozen')
            self.assertEqual(set(hashes), {'controller.py', 'helper.py'})
            (base / 'frozen/helper.py').write_text('changed')
            with self.assertRaises(RuntimeError):
                verify_hashes(base / 'frozen', hashes)


class FakeEvaluation:
    def __init__(self, output):
        self.fingerprint, self.results, self.renderer = {}, [], None
        self.active = False

    def finish(self):
        self.active = False
        return {}

    def command(self, message):
        if message['command'] == 'reset':
            self.active = True
        return {}


class GatewayTests(unittest.IsolatedAsyncioTestCase):
    async def test_concurrent_resets_do_not_exceed_budget(self):
        plan = load_plan(smoke=True)
        plan['budgets']['development_episodes'] = 1
        with tempfile.TemporaryDirectory() as tmp:
            async with Service(Path(tmp) / 'dev', plan, factory=FakeEvaluation) as service:
                results = await asyncio.gather(*[service.dispatch({'command': 'reset', 'case': 'roller_remove'}) for _ in range(3)], return_exceptions=True)
                self.assertEqual(sum(isinstance(r, ValueError) for r in results), 2)
                self.assertEqual(service.resets, 1)
                service.deadline = time.monotonic() - 1
                with self.assertRaises(ValueError):
                    await service.dispatch({'command': 'move', 'seconds': .02})
                await service.dispatch({'command': 'finish'})

    async def test_final_assignment_and_forbidden_actions(self):
        plan = load_plan(smoke=True)
        with tempfile.TemporaryDirectory() as tmp:
            async with Service(Path(tmp) / 'final', plan, final=True, factory=FakeEvaluation) as service:
                for message in ({'command': 'reset', 'case': 'roller_remove'}, {'command': 'release', 'part': 'roller'}):
                    with self.assertRaises(ValueError):
                        await service.dispatch(message)
                service.assign('roller_remove')
                await service.dispatch({'command': 'reset', 'case': 'roller_remove'})
                with self.assertRaises(ValueError):
                    await service.dispatch({'command': 'reset', 'case': 'roller_remove'})

    async def test_hard_process_timeout(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = await execute([sys.executable, '-c', 'import time; time.sleep(30)'], Path(tmp), .1)
            self.assertTrue(result['timed_out'])
            self.assertNotEqual(result['returncode'], 0)
            self.assertLess(result['wall_seconds'], 5)


@unittest.skipUnless(os.environ.get('ROBOT_HARNESS_INTEGRATION') == '1', 'Set ROBOT_HARNESS_INTEGRATION=1 for real MuJoCo + bubblewrap + EGL tests')
class PhysicsIntegrationTests(unittest.IsolatedAsyncioTestCase):
    async def test_matrix_reporting_and_resume_with_mock_codex(self):
        # Mock ONLY the model request. Exercise real host lifecycle and physics.
        (ROOT / '.cache').mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(prefix='harness-matrix-fixture-', dir=ROOT / '.cache') as tmp:
            output = Path(tmp) / 'run'
            plan = load_plan(models=['fixture-model', 'unavailable-fixture'], smoke=True)
            plan.update(renderer='egl', inherit_codex_model_config=False,
                        provider={'base_url': 'http://127.0.0.1:9/v1', 'wire_api': 'responses'})
            code = '''import argparse
from yam_client import Client
p=argparse.ArgumentParser(); p.add_argument('--case'); args=p.parse_args()
c=Client(); c.call('reset',case=args.case); c.call('move',seconds=.02); c.call('finish')
'''

            async def fake_probe(model, *args):
                return {'availability': 'accepted' if model['model'] == 'fixture-model' else 'model_unavailable'}

            async def fake_execute(args, directory, timeout, prompt=None, extra_env=None):
                if prompt is None:
                    return await execute(args, directory, timeout)
                (directory / 'solver/controller.py').write_text(code)
                (directory / 'events.private.jsonl').write_text(json.dumps({'type': 'turn.completed', 'usage': {}}))
                return {'returncode': 0, 'timed_out': False, 'wall_seconds': 0}

            with patch('robot_bench.agent_harness.runner.probe', side_effect=fake_probe) as probe_mock, \
                 patch('robot_bench.agent_harness.runner.execute', side_effect=fake_execute):
                rows = await run_matrix(plan, output)
                self.assertEqual([r['status'] for r in rows], ['complete', 'model_unavailable'])
                self.assertEqual([r['score'] for r in rows], [0, None])
                self.assertTrue(rows[0]['replay_verified'])
                self.assertTrue((output / 'comparison.md').is_file())
                resumed = await run_matrix(plan, output, resume=True)
                self.assertEqual(resumed, rows)
                self.assertEqual(probe_mock.call_count, 2)
                changed = copy.deepcopy(plan)
                changed['budgets']['development_seconds'] += 1
                with self.assertRaises(ValueError):
                    await run_matrix(changed, output, resume=True)

    async def test_frozen_noop_fixture_and_independent_replay(self):
        # This deliberately failing controller checks plumbing, never model ability.
        (ROOT / '.cache').mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(prefix='harness-fixture-', dir=ROOT / '.cache') as tmp:
            base = Path(tmp)
            solver = base / 'solver'
            solver.mkdir()
            shutil.copy2(ROOT / 'scripts/yam_client.py', solver / 'yam_client.py')
            (solver / 'helper.py').write_text('FIXTURE = True\n')
            (solver / 'scratch').mkdir()
            (solver / 'scratch/fixture.png').write_bytes(b'old observation')
            (solver / 'controller.py').write_text('''import argparse
import errno
from pathlib import Path
from yam_client import Client
from helper import FIXTURE
p = argparse.ArgumentParser(); p.add_argument('--case'); args = p.parse_args()
try:
    Path('helper.py').write_text('changed')
except OSError as e:
    assert e.errno in (errno.EROFS, errno.EACCES)
else:
    raise AssertionError('Frozen helper was writable')
c = Client(); c.call('reset', case=args.case)
c.call('move', seconds=.02)
assert not Path('scratch/fixture.png').exists()
c.render('scratch/fixture.png')
assert Path('scratch/fixture.png').read_bytes().startswith(bytes.fromhex('89504e47'))
c.call('finish')
''')
            hashes = snapshot(solver, base / 'policy')
            plan = load_plan(smoke=True)
            plan['renderer'] = os.environ.get('ROBOT_HARNESS_TEST_RENDERER', 'egl')
            plan['cases'] = ['roller_remove', 'end_cap_remove']
            from robot_bench.contact_server import ContactEvaluation
            before = ContactEvaluation.hash_sources()
            # Exercise development -> close renderer -> fresh final renderer,
            # including optional RTX runtime reinitialization in one process.
            async with Service(base / 'development', plan) as development:
                await development.dispatch({'command': 'reset', 'case': 'roller_remove'})
                await development.dispatch({'command': 'move', 'seconds': .02})
                image = await development.dispatch({'command': 'render'})
                self.assertTrue(image['png_base64'].startswith('iVBOR'))
                await development.dispatch({'command': 'finish'})
            rows = await final_sweep(plan, base / 'final', base / 'policy', hashes)
            self.assertEqual([r['case'] for r in rows], plan['cases'])
            self.assertTrue(all(r['returncode'] == 0 and not r['accepted_success'] and not r['gateway_rejections'] for r in rows), rows)
            verification = json.loads((base / 'final/replay_verification.json').read_text())
            self.assertTrue(verification['all_outcomes_match'])
            self.assertEqual(before, ContactEvaluation.hash_sources())


if __name__ == '__main__':
    unittest.main()
