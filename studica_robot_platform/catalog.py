"""Versioned ground-robot catalog and offline selection; no runtime authority."""
import datetime
import json
from pathlib import Path
import re

from studica_robot_platform.configuration import compose, digest, exact
from studica_robot_platform.profile_names import canonical_profile_name, resolve_profile_directory

SCHEMA = 'studica.robot-catalog/1'
SELECTION_SCHEMA = 'studica.model-selection/1'
IDENTIFIER = re.compile(r'[a-z][a-z0-9_-]{0,63}')
FAMILIES = {'diff', 'diff_4wd', 'mecanum', 'omni', None}


def load_catalog(path):
    catalog = json.loads(Path(path).read_text(encoding='utf-8'))
    exact(catalog, ['schema', 'review_date', 'models'], 'catalog')
    if catalog['schema'] != SCHEMA:
        raise ValueError('unsupported catalog schema')
    if not isinstance(catalog['review_date'], str):
        raise ValueError('invalid catalog review date')
    datetime.date.fromisoformat(catalog['review_date'])
    if not isinstance(catalog['models'], list) or not catalog['models']:
        raise ValueError('catalog models must be a nonempty list')
    ids = set()
    for entry in catalog['models']:
        exact(entry, ['model_id', 'name', 'kind', 'product_code', 'profile_id',
                      'drive_family_hint', 'source_url'], 'model')
        name = entry['model_id']
        if not isinstance(name, str) or not IDENTIFIER.fullmatch(name) or name in ids:
            raise ValueError('invalid or duplicate model identity')
        ids.add(name)
        if not isinstance(entry['name'], str) or not entry['name'].strip():
            raise ValueError('model name must be nonempty')
        if entry['kind'] not in ('robot', 'kit', 'reference'):
            raise ValueError('invalid model kind')
        profile = entry['profile_id']
        if profile is not None and (not isinstance(profile, str) or not IDENTIFIER.fullmatch(profile)):
            raise ValueError('invalid model profile')
        if entry['kind'] == 'kit' and profile is not None:
            raise ValueError('a configurable kit must have an explicit reviewed model entry')
        if entry['drive_family_hint'] not in FAMILIES:
            raise ValueError('invalid drive family')
        if entry['product_code'] is not None and (
                not isinstance(entry['product_code'], str)
                or not re.fullmatch(r'[0-9A-Z]{1,20}', entry['product_code'])):
            raise ValueError('invalid product code')
        url = entry['source_url']
        if entry['kind'] == 'reference':
            if url is not None or entry['product_code'] is not None:
                raise ValueError('reference profiles do not identify commercial products')
        elif not isinstance(url, str) or not url.startswith('https://www.studica.co/'):
            raise ValueError('vendor model must have a Studica catalog reference')
    return catalog


def available(profile_root, profile_id):
    if profile_id is None:
        return False
    root = Path(profile_root).resolve()
    path = resolve_profile_directory(root, profile_id)
    # Colcon --symlink-install links individual YAML assets back to source.
    # The selected profile directory must stay in the explicit trusted root;
    # file availability follows the same layout accepted by compose().
    return (path.resolve().is_relative_to(root) and
            all((path / name).is_file()
                for name in ('robot_profile.yaml', 'robot_controllers.yaml')))


def describe(catalog, profile_root):
    entries = []
    for entry in catalog['models']:
        exists = available(profile_root, entry['profile_id'])
        status = ('offline_candidate' if exists else
                  'profile_unavailable' if entry['profile_id'] else 'model_pending')
        entries.append({**entry, 'configuration_status': status,
                        'qualification': 'unqualified', 'motion_authorized': False})
    return {'schema': SCHEMA, 'review_date': catalog['review_date'],
            'catalog_sha256': digest(catalog), 'models': entries}


def select(catalog, model_id, device, calibration, profile_root, validator_path):
    """Bind reviewed selection to the existing v1 configuration digest."""
    entry = next((item for item in catalog['models'] if item['model_id'] == model_id), None)
    if entry is None:
        raise ValueError('unknown model')
    if not available(profile_root, entry['profile_id']):
        raise ValueError('model has no available reviewed profile')
    requested_profile = device.get('robot_profile') if isinstance(device, dict) else None
    if (not isinstance(requested_profile, str)
            or canonical_profile_name(requested_profile)
            != canonical_profile_name(entry['profile_id'])
            or resolve_profile_directory(profile_root, requested_profile)
            != resolve_profile_directory(profile_root, entry['profile_id'])):
        raise ValueError('device profile differs from model selection; review explicit migration')
    inputs, configuration = compose(profile_root, device, calibration, validator_path)
    if configuration['drive']['layout'] != entry['drive_family_hint']:
        raise ValueError('catalog drive family differs from validated profile')
    selection = {
        'schema': SELECTION_SCHEMA, 'evidence_scope': 'offline_selection',
        'model_id': model_id, 'profile_id': configuration['profile_id'],
        'catalog_sha256': digest(catalog), 'model_sha256': digest(entry),
        'device_id': configuration['device_id'],
        'configuration_sha256': configuration['configuration_sha256'],
        'qualification': 'unqualified', 'motion_authorized': False,
    }
    return inputs, configuration, selection
