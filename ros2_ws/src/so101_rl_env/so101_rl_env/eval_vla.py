"""SmolVLA の画像方策をシミュレーションで評価し、トレースを保存する。

固定の単一視点を camera1 に渡し、残りは SmolVLA の空カメラで扱う。状態には環境の関節角 (rad) をそのまま渡す。事前学習時の
単位との差は後段の微調整で吸収する前提とし、疎通確認では扱わない。
--dataset-root と --dataset-repo-id は記録スキーマ互換のために受け取る。
前処理の統計はチェックポイントに同梱されたものを使う。

"""

import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
from statistics import mean
import sys
import time

from . import task_registry
from .eval_provenance import PASS_LINE, PURPOSES, build_provenance, code_fingerprints
from .task_registry import file_sha256

BACKBONE_REVISION = '4cde9d208e19519c36917aa170fffc7e381aa0ad'


# 版 2: 条件に gate_discard_chunk / image_size / device を明示必須で追加した。
# 値そのものはここで決めず、登録に書かれた値を実行時と照合するだけである。
FORMAL_SCHEMA_VERSION = 2
CODE_FILE_NAMES = ('eval_vla.py', 'act_common.py', 'render_episode.py', 'task_templates.py')
_CONDITION_KEYS = ('action_mode', 'language', 'template', 'inference_seed',
                   'close_gate_radius', 'gate_discard_chunk', 'image_size', 'device')
_SHA256 = re.compile(r'[0-9a-f]{64}')


def _code_paths():
    """provenance に記録するコードファイルのパスを、重い依存を読み込まずに返す。"""
    package_dir = Path(__file__).resolve().parent
    return [package_dir / name for name in CODE_FILE_NAMES]


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f'JSON キーが重複しています: {key}')
        result[key] = value
    return result


def _reject_constant(value):
    raise ValueError(f'非有限の JSON 定数です: {value}')


def _finite_float(value):
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f'非有限の JSON 数値です: {value}')
    return result


def _is_sha256(value):
    return isinstance(value, str) and _SHA256.fullmatch(value) is not None


def _is_sha_map(value):
    return (isinstance(value, dict) and bool(value)
            and all(isinstance(k, str) and bool(k) and _is_sha256(v)
                    for k, v in value.items()))


def _exact_keys(data, keys, label):
    missing = [key for key in keys if key not in data]
    if missing:
        raise ValueError(f'{label} に必須キーがありません: {missing}')
    extra = sorted(set(data) - set(keys))
    if extra:
        raise ValueError(f'{label} に未知のキーがあります: {extra}')


def _is_text(value):
    return isinstance(value, str) and bool(value) and value == value.strip()


def load_formal_registration(path):
    """正式評価の登録ファイルを読み、形式を検証して返す。形式不正は ValueError。"""
    try:
        data = json.loads(Path(path).expanduser().read_text(encoding='utf-8'),
                          object_pairs_hook=_unique_object,
                          parse_constant=_reject_constant, parse_float=_finite_float)
    except (OSError, ValueError) as exc:
        raise ValueError(f'登録ファイルを読めません: {exc}') from exc
    if not isinstance(data, dict):
        raise ValueError('登録ファイルはオブジェクトで指定してください')
    if type(data.get('schema_version')) is not int \
            or data['schema_version'] != FORMAL_SCHEMA_VERSION:
        raise ValueError(
            f'schema_version は {FORMAL_SCHEMA_VERSION} のみ対応です: '
            f'{data.get("schema_version")!r}')
    sections = ('checkpoint_sha256', 'task_set', 'conditions', 'pass_line', 'code_sha256')
    _exact_keys(data, ('schema_version', *sections), '登録ファイル')
    if not _is_sha_map(data['checkpoint_sha256']):
        raise ValueError('checkpoint_sha256 はファイル名から SHA-256 への空でない対応で指定してください')
    if not _is_sha_map(data['code_sha256']):
        raise ValueError('code_sha256 はファイル名から SHA-256 への空でない対応で指定してください')
    if set(data['code_sha256']) != set(CODE_FILE_NAMES):
        raise ValueError(f'code_sha256 のキーは {list(CODE_FILE_NAMES)} にしてください')
    for section, keys in (('task_set', ('set_id', 'sha256')),
                          ('conditions', _CONDITION_KEYS),
                          ('pass_line', ('value', 'min_successes'))):
        if not isinstance(data[section], dict):
            raise ValueError(f'{section} はオブジェクトで指定してください')
        _exact_keys(data[section], keys, section)
    for name in data['checkpoint_sha256']:
        parts = Path(name).parts
        if (Path(name).is_absolute() or not parts or '..' in parts or '\x00' in name
                or '\\' in name or name != Path(name).as_posix()):
            raise ValueError(f'checkpoint_sha256 の名前が不正です: {name!r}')
    if not _is_text(data['task_set']['set_id']) or not _is_sha256(data['task_set']['sha256']):
        raise ValueError('task_set は非空の set_id と小文字 64 桁の sha256 で指定してください')
    conditions = data['conditions']
    for key in ('action_mode', 'language', 'template', 'device'):
        if not _is_text(conditions[key]):
            raise ValueError(f'conditions.{key} は非空文字列で指定してください')
    if type(conditions['inference_seed']) is not int:
        raise ValueError('conditions.inference_seed は整数で指定してください')
    if type(conditions['gate_discard_chunk']) is not bool:
        raise ValueError('conditions.gate_discard_chunk は真偽値で明示してください')
    if type(conditions['image_size']) is not int or conditions['image_size'] <= 0:
        raise ValueError('conditions.image_size は正の整数で指定してください')
    radius = conditions['close_gate_radius']
    if radius is not None and not (
            type(radius) in (int, float) and math.isfinite(radius) and radius > 0):
        raise ValueError('conditions.close_gate_radius は null または正の数値で指定してください')
    if conditions['gate_discard_chunk'] and radius is None:
        raise ValueError('gate_discard_chunk には close_gate_radius が必要です')
    if type(data['pass_line']['value']) not in (int, float) \
            or not math.isfinite(data['pass_line']['value']):
        raise ValueError('pass_line.value は有限の数値で指定してください')
    if type(data['pass_line']['min_successes']) is not int \
            or data['pass_line']['min_successes'] < 0:
        raise ValueError('pass_line.min_successes は 0 以上の整数で指定してください')
    return data


def checkpoint_file_hashes(checkpoint):
    """チェックポイント配下の全通常ファイルの相対パスと SHA-256 を返す。

    登録された名前だけを測ると未登録ファイルの混入や登録漏れを通すため、
    実在する全ファイルを列挙し、過不足は formal_mismatches で止める。
    読めないファイルは None（不一致扱い）にする。
    """
    root = Path(checkpoint).expanduser()
    hashes = {}
    for path in sorted(root.rglob('*')):
        if path.is_file():
            try:
                hashes[path.relative_to(root).as_posix()] = file_sha256(path)
            except OSError:
                hashes[path.relative_to(root).as_posix()] = None
    return hashes


def code_hashes_by_name(paths):
    """コードファイルのベース名ごとの SHA-256 を返す。"""
    return {Path(path).name: digest
            for path, digest in code_fingerprints(paths).items()}


def formal_mismatches(registration, observed):
    """登録と実行時の観測値の食い違いを、理由の一覧で返す（空なら一致）。

    observed のキー: registry_given, registry_set, registry_error, verification,
    tasks_sha256, max_tasks, seed, action_mode, language, template, close_gate_radius,
    gate_discard_chunk, image_size, device,
    checkpoint_is_dir, checkpoint_hashes, code_hashes。
    """
    reasons = []
    task_set = registration['task_set']
    if not observed['registry_given']:
        reasons.append('registry_not_given')
    else:
        if observed.get('registry_error'):
            reasons.append(f'registry_error: {observed["registry_error"]}')
        if observed['registry_set'] != task_set['set_id']:
            reasons.append(
                f'set_id_mismatch: {observed["registry_set"]!r} != {task_set["set_id"]!r}')
        verification = observed.get('verification')
        if verification is None and not observed.get('registry_error'):
            reasons.append('registry_verification_missing')
        if verification is not None and not verification['ok']:
            reasons.extend(f'registry:{r}' for r in verification['reasons']
                           or ['verification_failed'])
    if observed['tasks_sha256'] != task_set['sha256']:
        reasons.append('task_set_sha256_mismatch')
    if observed['max_tasks'] is not None:
        reasons.append('max_tasks_not_allowed')
    conditions = registration['conditions']
    if observed['seed'] is None:
        reasons.append('seed_not_given')
    elif type(observed['seed']) is not int:
        reasons.append(f"seed_mismatch: {observed['seed']!r} は整数ではありません")
    elif observed['seed'] != conditions['inference_seed']:
        reasons.append(
            f'seed_mismatch: {observed["seed"]} != {conditions["inference_seed"]}')
    for key in ('action_mode', 'language', 'template', 'close_gate_radius',
                'gate_discard_chunk', 'image_size', 'device'):
        if key == 'gate_discard_chunk' and type(observed[key]) is not bool:
            reasons.append(f'gate_discard_chunk_mismatch: {observed[key]!r} は真偽値ではありません')
        elif key == 'image_size' and type(observed[key]) is not int:
            reasons.append(f'image_size_mismatch: {observed[key]!r} は整数ではありません')
        elif key == 'close_gate_radius' and observed[key] is not None \
                and type(observed[key]) not in (int, float):
            reasons.append(f'close_gate_radius_mismatch: {observed[key]!r} は数値ではありません')
        elif observed[key] != conditions[key]:
            reasons.append(f'{key}_mismatch: {observed[key]!r} != {conditions[key]!r}')
    if not observed['checkpoint_is_dir']:
        reasons.append('checkpoint_not_local_dir')
    else:
        for name, expected in registration['checkpoint_sha256'].items():
            actual = observed['checkpoint_hashes'].get(name)
            if actual is None:
                reasons.append(f'checkpoint_file_missing: {name}')
            elif actual != expected:
                reasons.append(f'checkpoint_sha256_mismatch: {name}')
        reasons.extend(f'checkpoint_file_unregistered: {name}' for name in
                       sorted(set(observed['checkpoint_hashes'])
                              - set(registration['checkpoint_sha256'])))
    for name, expected in registration['code_sha256'].items():
        actual = observed['code_hashes'].get(name)
        if actual is None:
            reasons.append(f'code_file_missing: {name}')
        elif actual != expected:
            reasons.append(f'code_sha256_mismatch: {name}')
    reasons.extend(f'code_file_unregistered: {name}' for name in
                   sorted(set(observed['code_hashes']) - set(registration['code_sha256'])))
    return reasons


def build_formal_outcome(registration, successes, episodes, n_tasks_planned):
    """検証を通った正式評価の資格と公式結果を組み立てる。"""
    if episodes != n_tasks_planned:
        return {'qualified': False, 'reasons': ['results_incomplete']}, None
    pass_line = registration['pass_line']
    outcome = {
        'successes': successes,
        'episodes': episodes,
        'pass_line': pass_line['value'],
        'pass': successes >= pass_line['min_successes'],
    }
    return {'qualified': True, 'reasons': []}, outcome


def _formal_precheck(args, registration, verification, registry_error):
    """重い依存の読み込み前に、登録との食い違いがあれば SystemExit で止める。"""
    try:
        tasks_sha256 = file_sha256(args.tasks)
    except OSError:
        tasks_sha256 = None
    checkpoint_is_dir = Path(args.checkpoint).expanduser().is_dir()
    reasons = formal_mismatches(registration, {
        'registry_given': args.registry is not None,
        'registry_set': args.registry_set,
        'registry_error': registry_error,
        'verification': verification,
        'tasks_sha256': tasks_sha256,
        'max_tasks': args.max_tasks,
        'seed': args.seed,
        'action_mode': args.action_mode,
        'language': args.language,
        'template': args.template,
        'close_gate_radius': args.close_gate_radius,
        'gate_discard_chunk': args.gate_discard_chunk,
        'image_size': args.image_size,
        'device': args.device,
        'checkpoint_is_dir': checkpoint_is_dir,
        'checkpoint_hashes': (
            checkpoint_file_hashes(args.checkpoint)
            if checkpoint_is_dir else {}),
        'code_hashes': code_hashes_by_name(_code_paths()),
    })
    if reasons:
        raise SystemExit('formal_mismatch: ' + '; '.join(reasons))


def _camera_keys(input_features):
    """データに存在し、方策が宣言するカメラ入力だけを返す。"""
    return tuple(key for key in ('observation.images.camera1',) if key in input_features)


def _task_instruction(task, template_id='base', lang='ja'):
    from .task_templates import instruction_text

    return instruction_text(task, template_id, lang)


def _effective_template_id(task, default='base'):
    """行の template_id を優先し、なければ既定（--template）を返す。"""
    return task.get('template_id', default)


def _check_template_ids(tasks, default='base'):
    """全タスクの実効 template_id が既知であることを確認する。"""
    from .task_templates import TEMPLATE_IDS

    unknown = sorted({_effective_template_id(task, default) for task in tasks}
                     - set(TEMPLATE_IDS))
    if unknown:
        raise SystemExit(
            f'unknown_template_id: {unknown}（使えるのは {list(TEMPLATE_IDS)}）')


def _add_instruction_options(parser):
    from .task_templates import TRAIN_TEMPLATE_IDS

    parser.add_argument('--language', choices=('ja', 'en'), default='ja')
    parser.add_argument('--template', choices=TRAIN_TEMPLATE_IDS, default='base')


def _rounded_list(values):
    """trace 用に、配列を小数4桁へ丸めた float のリスト（コピー）にする。"""
    return [round(float(v), 4) for v in values]


def apply_close_gate(action, distance, radius):
    """対象が半径より遠いときの閉じ指令を抑止し、(行動, 抑止の有無) を返す。"""
    if radius is None:
        return action, False
    from .act_common import GRIPPER_DIM

    if not (action[GRIPPER_DIM] > 0 and distance > radius):
        return action, False
    gated = action.copy()
    gated[GRIPPER_DIM] = 0.0
    return gated, True


def discard_action_chunk(policy):
    """方策が保持する行動チャンクを破棄し、破棄した行動数を返す。

    閉じゲートが閉じを抑止したステップで呼び、次ステップの
    select_action で再推論させるための実行規則。保持チャンクの
    置き場（lerobot の _queues['action']）が無い場合は、規則を
    適用できないため例外にする（黙って続行しない）。
    """
    queues = getattr(policy, '_queues', None)
    if not isinstance(queues, dict) or 'action' not in queues:
        raise RuntimeError(
            '行動チャンクの保持先が見つかりません（policy._queues[action]）')
    queue = queues['action']
    discarded = len(queue)
    queue.clear()
    return discarded


def _render_observation(renderer, env, color):
    import numpy as np
    import torch

    from . import render_episode

    frame = render_episode.Frame(
        index=env.steps, timestamp=env.steps / 50.0,
        joints=env.q.copy(), position=env.object_pos.copy(), color=color,
        relative=env.object_pos - env.tcp(), attached=env.attached,
    )
    image = torch.from_numpy(renderer.render(frame)).permute(2, 0, 1).float() / 255.0
    return image, torch.from_numpy(env.q.astype(np.float32))


def _observation_batch(camera_keys, observation, instruction):
    image, state = observation
    return {**dict.fromkeys(camera_keys, image), 'observation.state': state,
            'task': instruction}


def _load_policy(checkpoint, device):
    from huggingface_hub import snapshot_download
    from lerobot.policies.factory import make_pre_post_processors
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

    checkpoint_dir = Path(checkpoint).expanduser()
    checkpoint_path = (str(checkpoint_dir.resolve()) if checkpoint_dir.is_dir()
                       else snapshot_download(checkpoint))
    config = SmolVLAPolicy.config_class.from_pretrained(checkpoint_path)
    backbone_dir = Path(config.vlm_model_name).expanduser()
    if backbone_dir.is_dir():
        backbone_path = str(backbone_dir.resolve())
    else:
        download_options = {'revision': BACKBONE_REVISION, 'ignore_patterns': ['onnx/*']}
        backbone_path = snapshot_download(
            config.vlm_model_name, local_files_only=True, **download_options)
    config.vlm_model_name = backbone_path
    config.device = device
    camera_keys = _camera_keys(config.input_features)
    if not camera_keys:
        raise ValueError('チェックポイントに observation.images.camera1 がありません')
    # 配布 base は camera2/3 を宣言するが empty_cameras は 0。
    legacy_keys = ('observation.images.camera2', 'observation.images.camera3')
    if config.empty_cameras == 0:
        config.empty_cameras = sum(key in config.input_features for key in legacy_keys)
    policy = SmolVLAPolicy.from_pretrained(checkpoint_path, config=config).eval()
    preprocessor, postprocessor = make_pre_post_processors(
        policy.config,
        pretrained_path=checkpoint_path,
        preprocessor_overrides={
            'tokenizer_processor': {'tokenizer_name': backbone_path},
            'device_processor': {'device': device},
        },
    )
    return policy, preprocessor, postprocessor, camera_keys


def _placed_zone_distances(placed, task):
    """配置後の対象物位置から各色置き場中心までの水平距離 [m] を返す。"""
    import numpy as np

    from .pickplace import ZONES, task_zone_center

    zone_color = task.get('zone_color', task['color'])
    target_center = task_zone_center(task)
    distances = {}
    for name, center in ZONES.items():
        ref = target_center if name == zone_color else center
        distances[name] = float(np.hypot(placed[0] - ref[0], placed[1] - ref[1]))
    return distances


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--tasks', required=True)
    parser.add_argument('--dataset-root',
                        default='~/so101_il_datasets/pick_place_sim_v10')
    parser.add_argument('--dataset-repo-id', default='pick_place_sim_v10')
    parser.add_argument('--purpose', choices=PURPOSES, default='fixed_diagnostic')
    parser.add_argument('--formal-registration')
    parser.add_argument('--registry')
    parser.add_argument('--registry-set', default='fixed')
    parser.add_argument('--out', required=True)
    parser.add_argument('--max-tasks', type=int)
    parser.add_argument('--action-mode', choices=('absolute', 'delta'), default='absolute')
    _add_instruction_options(parser)
    parser.add_argument('--seed', type=int)
    parser.add_argument('--close-gate-radius', type=float,
                        help='閉じ指令を許す観測上の距離 [m]')
    parser.add_argument('--gate-discard-chunk', action='store_true',
                        help='閉じゲートが抑止したステップで保持中の行動チャンクを'
                             '破棄し、次ステップで再推論する')
    parser.add_argument('--image-size', type=int, default=256)
    parser.add_argument('--device', default='cuda')
    command_line = sys.argv.copy() if argv is None else [sys.argv[0], *argv]
    args = parser.parse_args(command_line[1:])
    if args.gate_discard_chunk and args.close_gate_radius is None:
        parser.error('--gate-discard-chunk には --close-gate-radius が必要です')
    started_utc = datetime.now(timezone.utc).isoformat()
    started_monotonic = time.monotonic()
    cli_options = {arg.partition('=')[0] for arg in command_line[1:]}

    formal = args.purpose == 'formal'
    # 役割の取り違えと上書きは、重い依存を読む前に止める。参考評価に渡された
    # 登録を黙って無視すると、照合したつもりの参考結果が残ってしまう。
    if not formal and args.formal_registration is not None:
        raise SystemExit('formal_registration_unexpected: '
                         '--formal-registration は --purpose formal のときだけ使えます')
    output = Path(args.out).expanduser()
    input_paths = [Path(value).expanduser() for value in
                   (args.tasks, args.registry, args.formal_registration) if value]
    if output.resolve() in {path.resolve() for path in input_paths} or (
            output.exists() and any(path.exists() and output.samefile(path)
                                    for path in input_paths)):
        raise SystemExit('output_is_input: --out が入力ファイルと同一です')
    if formal and (output.exists() or output.is_symlink()):
        raise SystemExit('formal_output_exists: '
                         '正式評価は既存の --out を上書きしません')
    registration = None
    if formal:
        if args.formal_registration is None:
            raise SystemExit('formal_registration_missing: --formal-registration が必要です')
        try:
            registration = load_formal_registration(args.formal_registration)
        except ValueError as exc:
            raise SystemExit(f'formal_registration_invalid: {exc}') from exc

    entry = None
    verification = None
    registry_error = None
    if args.registry is not None:
        try:
            registry = task_registry.load_registry(args.registry)
            entry = registry['task_sets'].get(args.registry_set)
            if entry is None:
                raise ValueError(f'タスク集合 {args.registry_set!r} は未登録です')
            verification = task_registry.verify_task_file(args.tasks, entry)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            if not formal:
                raise SystemExit(f'registry_mismatch: {exc}') from exc
            registry_error = str(exc)
        if verification is not None and not verification['ok'] and not formal:
            reasons = ', '.join(f'registry:{r}' for r in verification['reasons'])
            raise SystemExit(f'registry_mismatch: {reasons}')
    if formal:
        _formal_precheck(args, registration, verification, registry_error)

    raw_tasks = Path(args.tasks).expanduser().read_bytes()
    tasks_sha256 = hashlib.sha256(raw_tasks).hexdigest()
    if (verification is not None
            and tasks_sha256 != verification['observed_sha256']):
        raise SystemExit('registry_mismatch: タスクファイルが照合後に変更されました')

    import lerobot
    import numpy as np
    import torch
    import transformers

    from . import act_common, render_episode, task_templates
    from .object_definition_client import load_resolved_tasks
    from .pickplace import PickPlaceEnv, color_fields

    if entry is not None:
        tasks, object_provenance = load_resolved_tasks(
            task_path=args.tasks, registry_entry=entry)
    else:
        tasks, object_provenance = load_resolved_tasks(task_path=args.tasks)
    if args.max_tasks is not None:
        tasks = tasks[:args.max_tasks]
    _check_template_ids(tasks, args.template)

    policy, preprocessor, postprocessor, camera_keys = _load_policy(
        args.checkpoint, args.device)
    n_action_steps_config = policy.config.n_action_steps

    env = PickPlaceEnv()
    results = []
    with render_episode.EpisodeRenderer(size=args.image_size) as renderer, torch.no_grad():
        for index, task in enumerate(tasks):
            env.reset(task)
            policy.reset()
            color = task['color']
            template_id = _effective_template_id(task, args.template)
            instruction = _task_instruction(task, template_id, args.language)
            trace = {'dist': [], 'dist_xy': [], 'dz': [], 'grip': [],
                     'action': [], 'q': [], 'gate': [], 'chunk_discard': []}
            grasp_events = []
            chunk_discard_steps = 0
            while True:
                step = env.steps
                q_observed = _rounded_list(env.q)
                observation = _render_observation(renderer, env, color)
                batch = preprocessor(_observation_batch(camera_keys, observation, instruction))
                if args.seed is not None:
                    step_seed = args.seed * 100000 + step
                    torch.manual_seed(step_seed)
                    torch.cuda.manual_seed_all(step_seed)
                action = postprocessor(policy.select_action(batch))
                action = action.squeeze(0).cpu().numpy().astype(float)
                if args.action_mode == 'absolute':
                    action = act_common.delta_from_absolute(action, env.q)
                distance = float(np.linalg.norm(env.object_pos - env.tcp()))
                action, suppressed = apply_close_gate(
                    action, distance, args.close_gate_radius)
                discarded = 0
                if suppressed and args.gate_discard_chunk:
                    discarded = discard_action_chunk(policy)
                    chunk_discard_steps += 1
                action_taken = _rounded_list(action)
                _, terminated, truncated, info = env.step(action)

                relative = np.asarray(info['tcp']) - np.asarray(info['object_pos'])
                dist = round(float(np.linalg.norm(relative)), 4)
                dist_xy = round(float(np.linalg.norm(relative[:2])), 4)
                dz = round(float(relative[2]), 4)
                trace['dist'].append(dist)
                trace['dist_xy'].append(dist_xy)
                trace['dz'].append(dz)
                trace['grip'].append(round(float(env.q[act_common.GRIPPER_DIM]), 4))
                trace['action'].append(action_taken)
                trace['q'].append(q_observed)
                trace['gate'].append(int(suppressed))
                trace['chunk_discard'].append(discarded)
                if info.get('grasp_event'):
                    grasp_events.append({
                        'step': step, 'dist': dist, 'dist_xy': dist_xy,
                        'dz': dz, 'attached_after': bool(info['attached']),
                    })
                if terminated or truncated:
                    break
            result = act_common.judge_rollout_for_task(
                env, task, any(event['attached_after'] for event in grasp_events))
            placed = env.object_pos
            distances = _placed_zone_distances(placed, task)
            placed_zone = min(distances, key=distances.__getitem__)
            result.update(final_object_pos=placed.tolist(), placed_zone=placed_zone,
                          placed_zone_dist_m=distances[placed_zone], instruction=instruction,
                          template_id=template_id, language=args.language,
                          gate_suppressed_steps=sum(trace['gate']),
                          chunk_discard_steps=chunk_discard_steps,
                          chunk_discarded_actions=sum(trace['chunk_discard']))
            result.update(index=index, **color_fields(task), block_pos=task['block_pos'].tolist(),
                          trace=trace, grasp_events=grasp_events)
            results.append(result)
            print(f"task {index}: success={result['success']} "
                  f"stage={result['failure_stage']} steps={result['steps']}", flush=True)

    successes = sum(result['success'] for result in results)
    episodes = len(results)
    provenance = build_provenance(
        argv=command_line,
        purpose=args.purpose,
        tasks_path=args.tasks,
        tasks_sha256=tasks_sha256,
        n_tasks_planned=len(tasks),
        dataset_root=os.path.expanduser(args.dataset_root),
        dataset_repo_id=args.dataset_repo_id,
        dataset_root_explicit='--dataset-root' in cli_options,
        dataset_repo_id_explicit='--dataset-repo-id' in cli_options,
        checkpoint=args.checkpoint,
        code_fingerprints=code_fingerprints(
            [__file__, act_common.__file__, render_episode.__file__, task_templates.__file__]),
        python_version=sys.version,
        venv_prefix=sys.prefix,
        dependencies={'torch': torch.__version__, 'numpy': np.__version__,
                      'lerobot': getattr(lerobot, '__version__', None),
                      'transformers': transformers.__version__},
        cpu_count=os.cpu_count(),
        n_action_steps_config=n_action_steps_config,
        n_action_steps_effective=policy.config.n_action_steps,
        observation_mode={'policy': 'smolvla', 'image_size': args.image_size,
                          'camera': 'fixed_camera1_with_empty_cameras',
                          'empty_cameras': policy.config.empty_cameras,
                          'inference_seed': args.seed,
                          'language': args.language, 'template': args.template,
                          'action_mode': args.action_mode, 'state_unit': 'rad',
                          'device': args.device,
                          'close_gate_radius_m': args.close_gate_radius,
                          'gate_discard_chunk': bool(args.gate_discard_chunk)},
        close_head_enabled=False,
        started_utc=started_utc,
        ended_utc=datetime.now(timezone.utc).isoformat(),
        wall_time_s=time.monotonic() - started_monotonic,
        n_results=episodes,
        object_definition=object_provenance['object_definition'],
        object_definition_repo_commit=object_provenance[
            'object_definition_repo_commit'],
    )
    pass_line = PASS_LINE
    qualification = {'qualified': False, 'reasons': ['not_formal']}
    official_outcome = None
    if formal:
        pass_line = registration['pass_line']['value']
        qualification, official_outcome = build_formal_outcome(
            registration, successes, episodes, len(tasks))
    summary = {
        'successes': successes,
        'episodes': episodes,
        'success_rate': successes / episodes if episodes else 0.0,
        'failure_breakdown': dict(Counter(
            result['failure_stage'] for result in results if not result['success'])),
        'mean_steps': mean(result['steps'] for result in results) if episodes else None,
        'pass_line': pass_line,
        'pass': official_outcome['pass'] if official_outcome else None,
        'formal': args.max_tasks is None,
        'checkpoint': args.checkpoint,
        'tasks': args.tasks,
        'purpose': args.purpose,
        'close_gate_radius_m': args.close_gate_radius,
        'gate_discard_chunk': bool(args.gate_discard_chunk),
        'provenance': provenance,
        'formal_qualification': qualification,
        'official_outcome': official_outcome,
    }
    if formal:
        summary['formal_registration'] = registration
    with Path(args.out).expanduser().open('w', encoding='utf-8') as output:
        json.dump({'summary': summary, 'results': results}, output, indent=2, ensure_ascii=False)
    print('wrote', args.out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
