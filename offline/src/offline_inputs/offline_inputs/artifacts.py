"""Atomic run status used when one offline stage hands off to the next."""
import os
import subprocess

import yaml

from .config import sha256, write_yaml


def completed_archive(run):
    manifest = yaml.safe_load((run / 'run_manifest.yaml').read_text())
    truth_policy = {'estimate': 'denied', 'reference': 'allowed_and_labeled'}
    if (not isinstance(manifest, dict) or manifest.get('format_version') != 1
            or manifest.get('completed') is not True or manifest.get('status') != 'READY_FOR_TEST'
            or manifest.get('run_id') != run.name or manifest.get('track') not in truth_policy
            or manifest.get('truth_access') != truth_policy[manifest['track']]):
        raise ValueError(f'invalid completed archive manifest: {run.name}')
    if sha256(run / 'outputs.mcap') != manifest.get('outputs_sha256'):
        raise ValueError(f'archive changed since completion: {run.name}')
    return manifest


def finalize_manifest(output, manifest):
    temporary = output / 'run_manifest.tmp.yaml'
    write_yaml(temporary, manifest)
    os.replace(temporary, output / 'run_manifest.yaml')


def close_worker(child):
    if child.poll() is None:
        child.terminate()
        try:
            child.wait(timeout=10)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
    child.stdin.close()
    child.stdout.close()
