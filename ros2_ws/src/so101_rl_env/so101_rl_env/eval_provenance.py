"""ACT 評価の出所記録と正式公開資格を扱う。"""

from pathlib import Path

from .task_registry import file_sha256

PURPOSES = ("formal", "fixed_diagnostic", "development", "partial")
PASS_LINE = 0.83


def code_fingerprints(paths):
    """コードファイルのパスごとに SHA-256 を記録する。"""
    fingerprints = {}
    for path in paths:
        try:
            digest = file_sha256(Path(path))
        except OSError:
            digest = None
        fingerprints[str(path)] = digest
    return fingerprints


def build_provenance(
        *, argv, purpose, tasks_path, tasks_sha256, n_tasks_planned,
        dataset_root, dataset_repo_id, dataset_root_explicit,
        dataset_repo_id_explicit, checkpoint, code_fingerprints,
        python_version, venv_prefix, dependencies, cpu_count,
        n_action_steps_config, n_action_steps_effective, observation_mode,
        close_head_enabled, started_utc, ended_utc, wall_time_s, n_results,
        object_definition=None, object_definition_repo_commit=None):
    """評価で収集した値をそのまま返す。"""
    return locals()


def formal_qualification(
        *, registry_verification, max_tasks_used, checkpoint_exists,
        device_is_cpu, results_complete):
    """正式公開の資格と、資格を満たさない理由を返す。"""
    reasons = []
    if not registry_verification['ok']:
        reasons.append('registry_mismatch')
        reasons.extend(f'registry:{reason}'
                       for reason in registry_verification['reasons'])
    if max_tasks_used:
        reasons.append('partial_execution')
    if not checkpoint_exists:
        reasons.append('checkpoint_missing')
    if not device_is_cpu:
        reasons.append('device_not_cpu')
    if not results_complete:
        reasons.append('results_incomplete')
    return {'qualified': not reasons, 'reasons': reasons}


def official_outcome(successes, episodes):
    """正式評価の合否を返す。"""
    if episodes == 0:
        raise ValueError('正式評価には1件以上の結果が必要です')
    return {'successes': successes, 'episodes': episodes,
            'pass_line': PASS_LINE, 'pass': successes / episodes >= PASS_LINE}
