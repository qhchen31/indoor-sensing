"""Resolve offline policy and preserve the identities of all effective inputs."""
import hashlib
from pathlib import Path

import yaml


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def contained(root, path):
    root = Path(root).resolve()
    value = (root / path).resolve()
    if not value.is_relative_to(root):
        raise PermissionError(f'path escapes allowed root: {path}')
    return value


def load_profile(repo_root, dataset_id, profile=None):
    root = Path(repo_root).resolve()
    path = Path(profile).resolve() if profile else root / 'offline/profiles/offline.yaml'
    policy = yaml.safe_load(path.read_text())
    if policy.get('contract') != {'version': '0.3.0', 'schema_major': 2,
                                 'interface_package': 'indoor_sensing_msgs',
                                 'source_manifest': 'config/manifest.yaml'}:
        raise ValueError('unsupported offline contract identity')
    if (policy.get('mode') != 'offline_synthetic'
            or policy.get('input_policy') != 'immutable_datasets'
            or policy.get('paths_relative_to') != 'repository_root'
            or policy.get('execution', {}).get('hardware_nodes') != 'forbidden'
            or policy.get('execution', {}).get('runtime_performance_acceptance') != 'none'):
        raise ValueError('unsupported execution policy')
    if policy.get('tracks', {}).get('estimate', {}).get('truth_access') != 'denied':
        raise ValueError('estimate truth access must remain denied')
    registry_path = root / 'offline/profiles/datasets.yaml'
    entries = yaml.safe_load(registry_path.read_text())['datasets']
    if len({d['id'] for d in entries}) != len(entries):
        raise ValueError('duplicate dataset ID')
    matches = [d for d in entries if d['id'] == dataset_id]
    if len(matches) != 1:
        raise ValueError(f'unknown dataset_id: {dataset_id}')
    entry = matches[0]
    dataset = contained(root / 'datasets', Path(entry['path']).relative_to('datasets'))
    effective = {'format_version': 1, 'policy': policy, 'dataset': entry,
                 'policy_sha256': sha256(path), 'registry_sha256': sha256(registry_path)}
    return root, dataset, effective


def write_yaml(path, value):
    Path(path).write_text(yaml.safe_dump(value, sort_keys=False, allow_unicode=True))
