"""Validated, explicit experiment plans. Model names are never substituted."""
import copy
import hashlib
import json
from pathlib import Path
import re
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parents[2]
CASES = ['roller_remove', 'roller_install', 'end_cap_remove', 'end_cap_install',
         'scraper_remove', 'scraper_install', 'water_tank_remove', 'water_tank_install',
         'water_tank_lid_remove', 'water_tank_lid_install']
DEFAULT = {
    'schema_version': 1, 'models': [{'model': 'inkling-2-mini', 'reasoning_effort': None}],
    'repetitions': 1, 'cases': CASES, 'renderer': 'rtx',
    'budgets': {'development_seconds': 1200, 'development_episodes': 80,
                'final_case_seconds': 600, 'probe_seconds': 90},
    'codex': 'codex', 'solver_python': 'current', 'provider': None,
    'model_catalog_json': None,
    'inherit_codex_model_config': True,
}


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def load_plan(path=None, models=None, smoke=False):
    plan = copy.deepcopy(DEFAULT)
    supplied = json.loads(Path(path).read_text()) if path else {}
    if not isinstance(supplied, dict) or set(supplied) - set(DEFAULT):
        raise ValueError('Unknown experiment configuration fields')
    for key, value in supplied.items():
        if key == 'budgets':
            if not isinstance(value, dict) or set(value) - set(plan[key]):
                raise ValueError('Unknown budget fields')
            plan[key].update(value)
        else:
            plan[key] = value
    if models:
        plan['models'] = [{'model': name, 'reasoning_effort': None} for name in models]
    if smoke:
        plan['cases'] = ['roller_remove']
        plan['repetitions'] = 1
        plan['budgets'].update(development_seconds=120, development_episodes=3, final_case_seconds=60)
    if plan['schema_version'] != 1 or plan['renderer'] not in ('rtx', 'egl'):
        raise ValueError('Use schema_version=1 and renderer=rtx or egl')
    if type(plan['inherit_codex_model_config']) is not bool:
        raise ValueError('inherit_codex_model_config must be boolean')
    if type(plan['repetitions']) is not int or not 1 <= plan['repetitions'] <= 20:
        raise ValueError('repetitions must be in [1, 20]')
    if not isinstance(plan['cases'], list) or not plan['cases'] or len(set(plan['cases'])) != len(plan['cases']) or set(plan['cases']) - set(CASES):
        raise ValueError('cases must contain unique contact-v2 case names')
    if not isinstance(plan['models'], list) or not plan['models']:
        raise ValueError('At least one explicit model is required')
    for entry in plan['models']:
        if not isinstance(entry, dict) or set(entry) - {'model', 'reasoning_effort'}:
            raise ValueError('Model entries contain model and optional reasoning_effort')
        if not isinstance(entry.get('model'), str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.:/-]{0,127}', entry['model']):
            raise ValueError('Invalid model name')
        effort = entry.setdefault('reasoning_effort', None)
        if effort is not None and effort not in ('none', 'minimal', 'low', 'medium', 'high', 'xhigh', 'max'):
            raise ValueError('Invalid reasoning_effort; support also depends on the selected model')
    if len({digest(m) for m in plan['models']}) != len(plan['models']):
        raise ValueError('Duplicate model/effort entries; use repetitions instead')
    for key, value in plan['budgets'].items():
        limit = 80 if key == 'development_episodes' else 7200
        if type(value) is not int or not 1 <= value <= limit:
            raise ValueError(f'{key} must be an integer in [1, {limit}]')
    for key in ('codex', 'solver_python'):
        if not isinstance(plan[key], str) or not plan[key]:
            raise ValueError(f'{key} must be an executable path/name')
    provider = plan['provider']
    if provider is not None:
        if not isinstance(provider, dict) or set(provider) - {'base_url', 'env_key', 'wire_api'}:
            raise ValueError('provider accepts base_url, optional env_key, and wire_api=responses')
        url = urlsplit(provider.get('base_url', ''))
        if url.scheme not in ('http', 'https') or not url.hostname or url.username or url.password or url.query or url.fragment:
            raise ValueError('Use an HTTP(S) provider URL without credentials/query/fragment')
        if provider.setdefault('wire_api', 'responses') != 'responses':
            raise ValueError('This harness requires the Codex Responses API, including streaming tool calls')
        key = provider.get('env_key')
        if key is not None and (not isinstance(key, str) or not re.fullmatch('[A-Za-z_][A-Za-z0-9_]*', key)):
            raise ValueError('env_key is an environment variable name, not a credential value')
    if plan['model_catalog_json'] is not None and not isinstance(plan['model_catalog_json'], str):
        raise ValueError('model_catalog_json must be a local file path')
    return plan


def private_output(path):
    path = Path(path).resolve()
    if not path.is_relative_to(ROOT / '.cache') or path == ROOT / '.cache':
        raise ValueError('Run output must be under the repository .cache/ directory')
    return path
