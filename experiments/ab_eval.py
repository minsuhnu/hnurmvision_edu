#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""配对 A/B 非回归评测器（experiments/ab_eval.py）。

同一场景、同一仿真器二进制/配置与同一 bench 口径下，对 baseline 与一个或多个
candidate 臂做"交替顺序、多 round、每 round 多 attempt"的配对评测，输出
JSON + Markdown 证据与一行最终判定（VERDICT=PASS / VERDICT=REGRESS）。

设计边界：
- 只编排 experiments/run.sh（其内部调用 experiments/bench.py），不修改被测代码/配置，
  不编译、不训练、不直接启动仿真器；每个 session 就是一次 bench 官方闭环调用。
- run.sh 负责 ROS 2 / 接口 / LD_LIBRARY_PATH 等环境设置（与 scripts/run_final_acceptance_20261127.sh
  的调用方式一致）；本工具的臂环境变量通过 bench.py 的 --env 传入（bench 会过滤父进程 RM_* 变量）。
- 判定口径、样本量、噪声依据与 GPU 隔离要求见 docs/ab_protocol.md。

典型用法：
  # JSON 臂文件
  python3 experiments/ab_eval.py --out /tmp/ab_20261130 --mode opencv --phase far \
      --arms /tmp/ab_arms.json

  # 内联臂
  python3 experiments/ab_eval.py --out /tmp/ab_20261130 --mode opencv --phase translation \
      --arm base=binary:/tmp/training_baseline,tracking:configs/lesson05_tracking.yaml \
      --arm cand=binary:build/training,tracking:configs/lesson05_tracking.yaml,env:RM_HISTORY_MS=2600

  # 只打印将执行的命令（不启动 bench/仿真器）
  python3 experiments/ab_eval.py ... --dry-run

臂 JSON 形态（--arms 文件；也接受内联 JSON 或裸数组）：
  {
    "arms": [
      {"name": "baseline", "binary": "/tmp/training_baseline",
       "tracking": "configs/lesson05_tracking.yaml",
       "env": {}, "sim_binary": "simulation/simulator/target/release/daedalus",
       "note": "f03332a"},
      {"name": "candidate", "binary": "build/training",
       "tracking": "configs/lesson05_tracking.yaml",
       "env": {"RM_HISTORY_MS": "2600"},
       "sim_binary": "simulation/simulator/target/release/daedalus"}
    ]
  }

退出码：0=PASS，1=REGRESS，2=用法/输入/编排错误，130=用户中断。
"""

import argparse
import datetime
import hashlib
import json
import math
import os
import re
import shlex
import shutil
import signal
import statistics
import subprocess
import sys
import time
from pathlib import Path

try:
    import fcntl
except ImportError:  # 非 POSIX 环境只失去评测互斥；bench 自身的 --lock 仍然生效
    fcntl = None

ROOT = Path(__file__).resolve().parents[1]
RUNNER = ROOT / "experiments" / "run.sh"
BENCH = ROOT / "experiments" / "bench.py"
DEFAULT_TRACKING = ROOT / "configs" / "lesson05_tracking.yaml"
DEFAULT_SIM_YAML = ROOT / "configs" / "simulation.yaml"
DEFAULT_SIM = ROOT / "simulation" / "simulator" / "target" / "release" / "daedalus"
EVAL_LOCK_PATH = Path("/tmp/rm_ab_eval.lock")
SCENE_SLOT = {"static": 0, "translation": 1, "rotation": 2}
OFFICIAL_WEIGHTS = {"near": 20, "far": 20, "translation": 25, "rotation": 35}

# phase -> bench 参数映射必须与 scripts/run_final_acceptance_20261127.sh 完全一致。
PHASE_SPECS = {
    "near": {
        "scenes": ["static"],
        "sim_sets": [("training.targets_x", "-8.0")],
        "distance_m": 3.0,
        "label": "静止 3 m（targets_x=-8.0）",
        "noise_key": "near",
    },
    "far": {
        "scenes": ["static"],
        "sim_sets": [("training.targets_x", "-5.0")],
        "distance_m": 6.0,
        "label": "静止 6 m（targets_x=-5.0）",
        "noise_key": "far",
    },
    "translation": {
        "scenes": ["translation"],
        "sim_sets": [
            ("training.targets_x", "-6.5"),
            ("training.translation_amplitude", "0.5"),
            ("training.translation_period", "3.14159265"),
        ],
        "distance_m": 4.5,
        "label": "平移 4.5 m（targets_x=-6.5，A=0.5 m，T=pi）",
        "noise_key": "translation",
    },
    "rotation": {
        "scenes": ["rotation"],
        "sim_sets": [
            ("training.targets_x", "-6.5"),
            ("training.rotation_speed", "2.0"),
        ],
        "distance_m": 4.5,
        "label": "旋转 4.5 m（targets_x=-6.5，omega=2.0）",
        "noise_key": "rotation",
    },
}

# 历史单发/单会话极差（运营方给定，2026-11-24..27 证据汇总；详见 docs/ab_protocol.md 与
# docs/environment_matrix.md:317、docs/part2a_optimization_report.md:96,174）。
NOISE_REFERENCE = {
    "near": {"range_dps": 0.5, "label": "近静止历史单发极差 <= 0.5 DPS", "recommended_rounds": 2},
    "far": {"range_dps": 16.9, "label": "远静止历史单发极差可达 16.9 DPS", "recommended_rounds": 3},
    "translation": {
        "range_dps": 9.9,
        "range_low_dps": 5.5,
        "label": "平移历史单发极差 5.5-9.9 DPS",
        "recommended_rounds": 3,
    },
    "rotation": {"range_dps": 6.5, "label": "旋转历史单发极差 6.5 DPS", "recommended_rounds": 3},
}

SCENE_LABELS = {
    "static": "静止（仿真器默认场景参数）",
    "translation": "平移（仿真器默认场景参数）",
    "rotation": "旋转（仿真器默认场景参数）",
}

CHECK_LABELS = {
    "attempts_valid": "attempt 全有效",
    "mean_drop": "mean DPS 非回归",
    "best_drop": "best DPS 非回归",
    "hit_rate_drop": "命中率非回归",
}

ARM_KEYS = {"name", "binary", "tracking", "env", "sim_binary", "weights", "pose_python", "note"}
_BT = chr(96)
_FENCE = _BT * 3

_EPILOG = r"""
臂字段（--arms JSON 或 --arm 内联）：
  name        必填，臂名（字母/数字/._-，用于 run 目录）
  binary      必填，被测 training 二进制路径（相对路径按仓库根解析）
  tracking    可选，tracking YAML；默认 --tracking（configs/lesson05_tracking.yaml）
  env         可选，KEY=VALUE 对象；经 bench.py 的 --env 注入被测进程
  sim_binary  可选，仿真器二进制；默认 --sim（target/release/daedalus）
  weights     可选（hybrid），覆盖该臂的 pose 权重
  pose_python 可选（hybrid），覆盖该臂的 CUDA python
  note        可选，自由文本（写入证据）

内联臂格式：--arm NAME=binary:PATH[,tracking:PATH][,env:KEY=VALUE]...[,sim_binary:PATH]
  （值内不要包含逗号；env 可重复出现以注入多个变量）

判定：PASS 需同时满足（阈值可配置）
  1) baseline 与所有 candidate 的全部 attempt 有效且 session 完整；
  2) candidate mean DPS >= baseline mean - --max-mean-drop（默认 1.5）；
  3) candidate best DPS >= baseline best - --max-best-drop（默认 1.0）；
  4) 若给出 --max-hit-drop-pt，candidate 命中率 >= baseline - 该阈值。
任一 candidate 不满足 => VERDICT=REGRESS。

示例：
  python3 experiments/ab_eval.py --out /tmp/ab_near --mode opencv --phase near --rounds 2 \
      --arms /tmp/ab_arms.json
  python3 experiments/ab_eval.py --out /tmp/ab_far --mode hybrid --phase far \
      --arm base=binary:/tmp/training_baseline,tracking:configs/lesson05_tracking_hybrid.yaml \
      --arm cand=binary:build/training,tracking:configs/lesson05_tracking_hybrid.yaml,env:RM_HYBRID_ASYNC=1 \
      --gpu-guard --gpu-min-free-mb 1500 --dry-run
"""

_LOG_HANDLE = None


def log(*parts):
    """同时写 stdout 与输出目录下的 eval.log。"""
    line = " ".join(str(part) for part in parts)
    print(line, flush=True)
    if _LOG_HANDLE is not None:
        print(line, file=_LOG_HANDLE, flush=True)


def _iso_now():
    return datetime.datetime.now().astimezone().isoformat(timespec="seconds")


def _number(value):
    """把 bench JSON / nvidia-smi 输出转成有限 float；失败返回 None。"""
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)):
        number = float(value)
    elif isinstance(value, str) and value.strip():
        try:
            number = float(value.strip())
        except ValueError:
            return None
    else:
        return None
    return number if math.isfinite(number) else None


def _fmt_dps(value):
    number = _number(value)
    return "—" if number is None else format(number, ".2f")


def _fmt_signed(value):
    number = _number(value)
    return "—" if number is None else format(number, "+.2f")


def _file_sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _resolve_repo_path(value):
    path = Path(value).expanduser()
    if not path.is_absolute():
        path = ROOT / path
    return path.resolve()


def _display_path(path):
    try:
        return str(Path(path).resolve().relative_to(ROOT))
    except (ValueError, OSError):
        return str(path)


class EvalError(RuntimeError):
    """用法/输入/编排层面的错误（退出码 2）。"""


# ---------------------------------------------------------------------------
# 参数与臂加载
# ---------------------------------------------------------------------------

def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        prog="experiments/ab_eval.py",
        description="配对 A/B 非回归评测器：baseline vs candidate（交替顺序、多 round 取高）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=_EPILOG,
    )
    parser.add_argument("--out", type=Path, required=True,
                        help="证据输出目录（必须不存在或为空，拒绝覆盖历史证据）")
    parser.add_argument("--mode", choices=("opencv", "hybrid"), default="opencv",
                        help="被测检测策略（bench --detector）；默认 opencv")
    scene_group = parser.add_mutually_exclusive_group(required=True)
    scene_group.add_argument("--phase", choices=tuple(PHASE_SPECS),
                             help="官方四项 phase；bench 参数映射与 run_final_acceptance_20261127.sh 完全一致")
    scene_group.add_argument("--scene", choices=tuple(SCENE_LABELS),
                             help="只选 bench 场景，使用仿真器默认场景参数（非官方距离口径）")
    parser.add_argument("--targets-x", default=None,
                        help="覆盖 training.targets_x（--scene 时用于指定距离；--phase 时改写官方映射会告警）")
    parser.add_argument("--sim-set", action="append", default=[], metavar="SECTION.KEY=VALUE",
                        help="追加 simulation/config.toml 覆盖（可重复；--phase 下不应改写官方映射键）")
    parser.add_argument("--arms", default=None, metavar="JSON_FILE_OR_JSON",
                        help="臂定义 JSON 文件（或内联 JSON / 裸数组 / {arms:[...]}）")
    parser.add_argument("--arm", action="append", default=[], metavar="NAME=key:value,...",
                        help="内联臂定义（可重复）；细节见 --help 末尾")
    parser.add_argument("--rounds", type=int, default=2,
                        help="round 数（默认 2）；相邻 round 臂顺序交替：A,B,B,A...")
    parser.add_argument("--attempts", type=int, default=2,
                        help="每 round 每臂的 bench --attempts（默认 2，即每个 20 s 窗口）")
    parser.add_argument("--attempt-retries", type=int, default=1,
                        help="bench --attempt-retries（默认 1，与官方验收脚本一致）")
    parser.add_argument("--seconds", type=float, default=20.0,
                        help="每个计分窗口秒数（默认 20，官方口径）")
    parser.add_argument("--baseline", default=None,
                        help="baseline 臂名；默认第一个臂")
    parser.add_argument("--max-mean-drop", "--max-mean-drop-dps", dest="max_mean_drop_dps",
                        type=float, default=1.5,
                        help="允许的 mean DPS 下降（默认 1.5）")
    parser.add_argument("--max-best-drop", "--max-best-drop-dps", dest="max_best_drop_dps",
                        type=float, default=1.0,
                        help="允许的 best DPS 下降（默认 1.0）")
    parser.add_argument("--max-hit-drop-pt", dest="max_hit_drop_pt", type=float, default=None,
                        help="可选：允许的命中率下降（百分点）；默认不启用")
    parser.add_argument("--record", action=argparse.BooleanOptionalAction, default=True,
                        help="bench --record（默认开启，与官方验收一致；--no-record 关闭）")
    parser.add_argument("--tracking", type=Path, default=DEFAULT_TRACKING,
                        help="臂未指定 tracking 时的默认 tracking YAML")
    parser.add_argument("--sim-yaml", type=Path, default=DEFAULT_SIM_YAML,
                        help="bench --sim-yaml（training 进程的 IO/计分配置模板）")
    parser.add_argument("--sim", type=Path, default=DEFAULT_SIM,
                        help="臂未指定 sim_binary 时的默认仿真器二进制")
    parser.add_argument("--weights", type=Path, default=None,
                        help="全局 pose 权重（hybrid；默认使用 bench.py 内置默认值）")
    parser.add_argument("--pose-python", type=Path, default=None,
                        help="全局 CUDA python（hybrid；默认使用 bench.py 内置默认值）")
    parser.add_argument("--env", action="append", default=[], metavar="KEY=VALUE",
                        help="所有臂共用的环境变量（臂 env 覆盖同名全局项）")
    parser.add_argument("--gpu-guard", action=argparse.BooleanOptionalAction, default=False,
                        help="每个 session 前检查 GPU 无其它计算进程且空闲显存达标（hybrid 强烈建议开启）")
    parser.add_argument("--gpu-min-free-mb", type=int, default=1024,
                        help="GPU guard 要求的最小空闲显存 MiB（默认 1024；8 GB 卡建议 1500）")
    parser.add_argument("--run-timeout", type=float, default=0.0,
                        help="单个 bench session 超时秒数；0=自动（默认）")
    parser.add_argument("--eval-lock", action=argparse.BooleanOptionalAction, default=True,
                        help="持有 /tmp/rm_ab_eval.lock 防止两个 A/B 评测器并发（默认开启）")
    parser.add_argument("--dry-run", action="store_true",
                        help="只打印将执行的命令并写 dry_run_plan.json，不启动 bench/仿真器")
    return parser.parse_args(argv)


def _validate_args(args):
    if args.rounds < 1:
        raise EvalError("--rounds 必须 >= 1")
    if args.attempts < 1:
        raise EvalError("--attempts 必须 >= 1")
    if args.attempt_retries < 0:
        raise EvalError("--attempt-retries 必须 >= 0")
    if not (args.seconds > 0 and math.isfinite(args.seconds)):
        raise EvalError("--seconds 必须为正数")
    for flag, value in (("--max-mean-drop", args.max_mean_drop_dps),
                        ("--max-best-drop", args.max_best_drop_dps),
                        ("--max-hit-drop-pt", args.max_hit_drop_pt)):
        if value is None:
            if flag == "--max-hit-drop-pt":
                continue
            raise EvalError(flag + " 不能为空")
        if not math.isfinite(value) or value < 0:
            raise EvalError(flag + " 必须是非负数")
    if args.gpu_min_free_mb < 0:
        raise EvalError("--gpu-min-free-mb 必须是非负数")
    if args.run_timeout < 0:
        raise EvalError("--run-timeout 必须 >= 0")


def _parse_env_specs(specs):
    env = {}
    for spec in specs:
        key, separator, value = spec.partition("=")
        key = key.strip()
        if not separator or not key:
            raise EvalError("--env 需要 KEY=VALUE 形式: " + spec)
        if "\n" in value:
            raise EvalError("--env 值不能包含换行: " + spec)
        env[key] = value
    return env


def _parse_sim_set_specs(specs):
    pairs = []
    for spec in specs:
        key, separator, value = spec.partition("=")
        key = key.strip()
        value = value.strip()
        if not separator or "." not in key:
            raise EvalError("--sim-set 需要 SECTION.KEY=VALUE 形式: " + spec)
        pairs.append((key, value))
    return pairs


def _compose_sim_sets(defaults, targets_x, extras):
    ordered = []
    index = {}

    def put(key, value):
        if key in index:
            ordered[index[key]] = (key, value)
        else:
            index[key] = len(ordered)
            ordered.append((key, value))

    for key, value in defaults:
        put(key, value)
    if targets_x is not None:
        put("training.targets_x", str(targets_x))
    for key, value in extras:
        put(key, value)
    return ordered


def resolve_scene(args):
    """把 --phase/--scene/--targets-x/--sim-set 解析成一份 bench 场景定义。"""
    extras = _parse_sim_set_specs(args.sim_set)
    if args.phase:
        spec = PHASE_SPECS[args.phase]
        defaults = [(key, value) for key, value in spec["sim_sets"]]
        sim_sets = _compose_sim_sets(defaults, args.targets_x, extras)
        effective = dict(sim_sets)
        mapping_exact = all(effective.get(key) == value for key, value in defaults)
        scene = {
            "mode": "phase",
            "phase": args.phase,
            "scene": None,
            "slug": args.phase,
            "scenes": list(spec["scenes"]),
            "bench_scenes_arg": ",".join(spec["scenes"]),
            "sim_sets": [list(pair) for pair in sim_sets],
            "label": spec["label"],
            "official_phase": True,
            "mapping_exact": mapping_exact,
            "item_weight": OFFICIAL_WEIGHTS[args.phase],
            "official_weights": dict(OFFICIAL_WEIGHTS),
            "distance_m": spec["distance_m"],
            "noise_key": spec["noise_key"],
        }
    else:
        sim_sets = _compose_sim_sets([], args.targets_x, extras)
        effective = dict(sim_sets)
        noise_key = args.scene
        if args.scene == "static":
            target = effective.get("training.targets_x")
            target_value = _number(target)
            if target_value is not None and abs(target_value + 5.0) < 1e-9:
                noise_key = "far"
            else:
                noise_key = "near"
        scene = {
            "mode": "scene",
            "phase": None,
            "scene": args.scene,
            "slug": args.scene,
            "scenes": [args.scene],
            "bench_scenes_arg": args.scene,
            "sim_sets": [list(pair) for pair in sim_sets],
            "label": SCENE_LABELS[args.scene],
            "official_phase": False,
            "mapping_exact": None,
            "item_weight": None,
            "official_weights": dict(OFFICIAL_WEIGHTS),
            "distance_m": None,
            "noise_key": noise_key,
        }
    scene["noise"] = dict(NOISE_REFERENCE[scene["noise_key"]])
    return scene


def _parse_inline_arm(spec):
    name, separator, rest = spec.partition("=")
    name = name.strip()
    if not separator or not name:
        raise EvalError("--arm 需要 NAME=key:value[,key:value...] 形式: " + spec)
    arm = {"name": name, "env": {}}
    rest = rest.strip()
    if rest.startswith("{"):
        try:
            payload = json.loads(rest)
        except json.JSONDecodeError as error:
            raise EvalError("--arm " + name + " 的内联 JSON 无法解析: " + str(error))
        if not isinstance(payload, dict):
            raise EvalError("--arm " + name + " 的内联 JSON 必须是对象")
        payload.pop("name", None)
        arm.update(payload)
        return arm
    for item in [chunk for chunk in rest.split(",") if chunk.strip()]:
        key, colon, value = item.partition(":")
        key = key.strip()
        value = value.strip()
        if not colon or not key:
            raise EvalError("--arm 字段需要 key:value: " + item)
        if key == "env":
            env_key, equals, env_value = value.partition("=")
            env_key = env_key.strip()
            if not equals or not env_key:
                raise EvalError("--arm env 需要 KEY=VALUE: " + item)
            arm["env"][env_key] = env_value
        elif key in ("binary", "tracking", "sim_binary", "weights", "pose_python", "note"):
            arm[key] = value
        else:
            raise EvalError(
                "未知臂字段 " + key + "；可用: binary/tracking/env/sim_binary/weights/pose_python/note")
    return arm


def _expand_arm_payload(payload):
    if isinstance(payload, list):
        return payload
    if isinstance(payload, dict):
        if "arms" in payload:
            inner = payload["arms"]
            if not isinstance(inner, list):
                raise EvalError("--arms JSON 的 arms 字段必须是数组")
            return inner
        arms = []
        for name, spec in payload.items():
            if not isinstance(spec, dict):
                raise EvalError("--arms JSON 中臂 " + str(name) + " 必须是对象")
            item = dict(spec)
            item.setdefault("name", str(name))
            arms.append(item)
        return arms
    raise EvalError("--arms JSON 顶层必须是数组、{arms:[...]} 或 name->arm 对象")


def load_arm_specs(args):
    raw = []
    if args.arms:
        source = args.arms.strip()
        path = Path(args.arms).expanduser()
        if path.is_file():
            source = path.read_text(encoding="utf-8")
        elif not source.startswith(("{", "[")):
            raise EvalError("--arms 需要存在的 JSON 文件路径或内联 JSON: " + args.arms)
        try:
            payload = json.loads(source)
        except json.JSONDecodeError as error:
            raise EvalError("--arms JSON 无法解析: " + str(error))
        raw.extend(_expand_arm_payload(payload))
    for spec in args.arm:
        raw.append(_parse_inline_arm(spec))
    if len(raw) < 2:
        raise EvalError("至少需要两个臂（当前 " + str(len(raw)) + " 个）；用 --arms FILE 或重复 --arm NAME=...")
    return raw


def normalize_arms(raw, args):
    arms = []
    seen = set()
    for index, spec in enumerate(raw):
        if not isinstance(spec, dict):
            raise EvalError("每个臂必须是 JSON 对象")
        unknown = sorted(set(spec) - ARM_KEYS)
        if unknown:
            raise EvalError("臂 " + str(spec.get("name", index)) + " 含未知字段: " + ", ".join(unknown))
        name = str(spec.get("name") or ("arm" + str(index + 1))).strip()
        if not re.fullmatch(r"[A-Za-z0-9._-]+", name):
            raise EvalError("臂名只允许字母/数字/._-: " + repr(name))
        if name in seen:
            raise EvalError("臂名重复: " + name)
        seen.add(name)
        binary = spec.get("binary")
        if not binary:
            raise EvalError("臂 " + name + " 缺少 binary")
        env = spec.get("env") or {}
        if not isinstance(env, dict):
            raise EvalError("臂 " + name + " 的 env 必须是对象")
        clean_env = {}
        for key, value in env.items():
            key = str(key)
            value = str(value)
            if not key or "=" in key or any(ch.isspace() for ch in key):
                raise EvalError("臂 " + name + " 的 env 变量名非法: " + repr(key))
            if "\n" in value:
                raise EvalError("臂 " + name + " 的 env 值不能包含换行: " + key)
            clean_env[key] = value
        weights = spec.get("weights") or args.weights
        pose_python = spec.get("pose_python") or args.pose_python
        arms.append({
            "name": name,
            "binary": str(_resolve_repo_path(binary)),
            "tracking": str(_resolve_repo_path(spec.get("tracking") or args.tracking)),
            "sim_binary": str(_resolve_repo_path(spec.get("sim_binary") or args.sim)),
            "env": clean_env,
            "weights": str(_resolve_repo_path(weights)) if weights else None,
            "pose_python": str(_resolve_repo_path(pose_python)) if pose_python else None,
            "note": str(spec.get("note") or ""),
        })
    baseline = args.baseline or arms[0]["name"]
    if baseline not in seen:
        raise EvalError("--baseline " + baseline + " 不在臂列表中: " + ", ".join(sorted(seen)))
    return arms, baseline


# ---------------------------------------------------------------------------
# 预检、输出目录、命令构造
# ---------------------------------------------------------------------------

def preflight(arms, args, scene, dry_run):
    problems = []
    warnings = []
    for label, path in (("experiments/run.sh", RUNNER),
                        ("experiments/bench.py", BENCH),
                        ("sim-yaml", args.sim_yaml)):
        if not Path(path).is_file():
            problems.append("缺少必需文件 " + label + ": " + str(path))
    for arm in arms:
        binary = Path(arm["binary"])
        tracking = Path(arm["tracking"])
        sim_binary = Path(arm["sim_binary"])
        if not tracking.is_file():
            problems.append("臂 " + arm["name"] + " 的 tracking 不存在: " + str(tracking))
        if not sim_binary.is_file():
            problems.append("臂 " + arm["name"] + " 的 sim_binary 不存在: " + str(sim_binary))
        elif not os.access(sim_binary, os.X_OK):
            problems.append("臂 " + arm["name"] + " 的 sim_binary 不可执行: " + str(sim_binary))
        if not binary.is_file():
            message = "臂 " + arm["name"] + " 的 binary 不存在: " + str(binary)
            if dry_run:
                warnings.append(message + "（dry-run 不启动，忽略）")
            else:
                problems.append(message)
        elif not os.access(binary, os.X_OK):
            message = "臂 " + arm["name"] + " 的 binary 不可执行: " + str(binary)
            if dry_run:
                warnings.append(message + "（dry-run 不启动，忽略）")
            else:
                problems.append(message)
        if arm["weights"] and not Path(arm["weights"]).is_file():
            problems.append("臂 " + arm["name"] + " 的 weights 不存在: " + arm["weights"])
        if arm["pose_python"] and not Path(arm["pose_python"]).is_file():
            problems.append("臂 " + arm["name"] + " 的 pose_python 不存在: " + arm["pose_python"])
    if args.mode == "hybrid":
        if not any(arm["weights"] for arm in arms) and not args.weights:
            warnings.append("hybrid：未显式传 --weights，将使用 experiments/bench.py 内置默认权重"
                            "（仓库外文件，必须存在且记录 SHA-256）")
        if not any(arm["pose_python"] for arm in arms) and not args.pose_python:
            warnings.append("hybrid：未显式传 --pose-python，将使用 bench.py 内置默认 CUDA python 环境")
    if not os.environ.get("DISPLAY"):
        if dry_run:
            warnings.append("DISPLAY 未设置（dry-run 只检查命令；真实运行会因无法操作 X11 窗口而失败）")
        else:
            problems.append("DISPLAY 未设置：bench 需要 X11 才能操作仿真器窗口，请在图形会话内运行")
    return problems, warnings


def prepare_out_dir(path):
    out = Path(path).expanduser().resolve()
    if out.exists():
        if not out.is_dir():
            raise EvalError("--out 不是目录: " + str(out))
        if any(out.iterdir()):
            raise EvalError("输出目录已存在且非空（拒绝覆盖历史证据）: " + str(out))
    else:
        out.mkdir(parents=True)
    (out / "runs").mkdir(exist_ok=True)
    (out / "logs").mkdir(exist_ok=True)
    return out


def _format_seconds(value):
    return format(value, "g")


def build_command(arm, args, scene, run_dir):
    """构造与官方验收一致的 bench 调用（经 experiments/run.sh 注入 ROS 环境）。"""
    command = [
        "bash", "experiments/run.sh",
        "--out", str(run_dir),
        "--detector", args.mode,
        "--seconds", _format_seconds(args.seconds),
        "--attempts", str(args.attempts),
        "--attempt-retries", str(args.attempt_retries),
        "--lock",
    ]
    if args.record:
        command.append("--record")
    command += [
        "--binary", arm["binary"],
        "--tracking", arm["tracking"],
        "--sim-yaml", str(args.sim_yaml),
        "--sim", arm["sim_binary"],
        "--scenes", scene["bench_scenes_arg"],
    ]
    for key, value in scene["sim_sets"]:
        command += ["--sim-set", key + "=" + value]
    if arm["weights"]:
        command += ["--weights", arm["weights"]]
    if arm["pose_python"]:
        command += ["--pose-python", arm["pose_python"]]
    env = dict(args.global_env)
    env.update(arm["env"])
    for key in sorted(env):
        command += ["--env", key + "=" + env[key]]
    return command


def _auto_timeout(args):
    return max(180.0, 90.0 + args.attempts * (args.seconds + 20.0) * 1.5)


# ---------------------------------------------------------------------------
# 执行 bench session
# ---------------------------------------------------------------------------

def _stop_process_group(process):
    def signal_group(sig):
        if process.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(process.pid), sig)
        except (ProcessLookupError, PermissionError):
            try:
                process.send_signal(sig)
            except ProcessLookupError:
                pass

    signal_group(signal.SIGINT)
    try:
        return process.wait(timeout=25)
    except subprocess.TimeoutExpired:
        pass
    signal_group(signal.SIGTERM)
    try:
        return process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pass
    signal_group(signal.SIGKILL)
    try:
        return process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pass
    return process.returncode


def _sweep_run_dir(run_dir):
    """极端情况下清理仍指向本次 run 目录的 bench 子进程（bench 自己也会 sweep）。"""
    killed = []
    try:
        needle = str(Path(run_dir).resolve()).encode()
    except OSError:
        return killed
    me = os.getpid()
    roles = ("experiments/gt_logger.py", "training", "daedalus", "record_x11", "pose_gpu_server")
    try:
        entries = list(Path("/proc").iterdir())
    except OSError:
        return killed
    for entry in entries:
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == me:
            continue
        try:
            environ = (entry / "environ").read_bytes()
        except (PermissionError, FileNotFoundError, ProcessLookupError):
            continue
        if needle not in environ:
            continue
        try:
            cmdline = (entry / "cmdline").read_bytes().replace(b"\x00", b" ").decode(errors="replace").strip()
        except (PermissionError, FileNotFoundError, ProcessLookupError):
            cmdline = ""
        if not any(role in cmdline for role in roles):
            continue
        try:
            os.kill(pid, signal.SIGKILL)
            killed.append({"pid": pid, "cmdline": cmdline})
        except ProcessLookupError:
            pass
    return killed


def run_session(command, run_dir, log_path, timeout_s):
    run_dir = Path(run_dir)
    log_path = Path(log_path)
    if run_dir.exists():
        raise EvalError("run 目录已存在（bench 拒绝覆盖）: " + str(run_dir))
    run_dir.parent.mkdir(parents=True, exist_ok=True)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    started_at = _iso_now()
    started = time.monotonic()
    env = dict(os.environ)
    for key in ("WAYLAND_DISPLAY", "WAYLAND_SOCKET"):
        env.pop(key, None)
    timed_out = False
    rc = None
    launch_error = None
    try:
        with log_path.open("w", encoding="utf-8") as handle:
            process = subprocess.Popen(
                command, cwd=str(ROOT), env=env,
                stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                rc = process.wait(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                timed_out = True
                log("  超时（" + format(timeout_s, ".0f") + " s）：停止 bench 进程组")
                rc = _stop_process_group(process)
            except KeyboardInterrupt:
                log("  收到中断：向 bench 进程组发送 SIGINT，等待其清理")
                _stop_process_group(process)
                raise
            finally:
                if process.poll() is None:
                    _stop_process_group(process)
    except OSError as error:
        launch_error = str(error)
        log("  无法启动 bench session: " + launch_error)
    killed = []
    if rc != 0 or timed_out:
        killed = _sweep_run_dir(run_dir)
        if killed:
            log("  已清理遗留进程: " + str(len(killed)))
    return {
        "command": [str(part) for part in command],
        "cwd": str(ROOT),
        "run_dir": str(run_dir),
        "log": str(log_path),
        "started_at": started_at,
        "finished_at": _iso_now(),
        "elapsed_seconds": round(time.monotonic() - started, 2),
        "returncode": rc,
        "timed_out": timed_out,
        "launch_error": launch_error,
        "killed_leftovers": killed,
    }


# ---------------------------------------------------------------------------
# 解析 bench 证据
# ---------------------------------------------------------------------------

def _choose_score_row(payload, scene_name):
    """从 bench F9 导出的 targets 数组里挑出本次 scene 的计分行。"""
    if not isinstance(payload, dict):
        return None
    targets = payload.get("targets")
    if not isinstance(targets, list) or not targets:
        return None
    rows = [row for row in targets if isinstance(row, dict)]
    slot = SCENE_SLOT.get(scene_name)
    if slot is not None and slot < len(rows):
        row = rows[slot]
        test_seconds = _number(row.get("test_seconds"))
        if test_seconds is not None and test_seconds > 0:
            return row
    positive = [row for row in rows if (_number(row.get("test_seconds")) or 0.0) > 0]
    if len(positive) == 1:
        return positive[0]
    return None


def _recover_score_row(run_dir, stem, scene_name, run_attempt):
    """run_summary 缺 score 时，尝试从 run 目录里的 *_scores.json 恢复面板原始行。"""
    candidates = []
    if isinstance(run_attempt, dict) and run_attempt.get("scores_json"):
        candidates.append(Path(str(run_attempt["scores_json"])))
    candidates.append(run_dir / (stem + "_scores.json"))
    candidates.append(run_dir / "scores" / (stem + "_scores.json"))
    try:
        candidates.extend(sorted(run_dir.glob(stem + "*_scores.json")))
    except OSError:
        pass
    scores_dir = run_dir / "scores"
    if scores_dir.is_dir():
        try:
            candidates.extend(sorted(scores_dir.glob(stem + "*_scores.json")))
        except OSError:
            pass
    seen = set()
    for path in candidates:
        try:
            key = str(path.resolve())
        except OSError:
            key = str(path)
        if key in seen:
            continue
        seen.add(key)
        try:
            if not path.is_file():
                continue
            with path.open(encoding="utf-8") as handle:
                payload = json.load(handle)
        except (OSError, json.JSONDecodeError):
            continue
        row = _choose_score_row(payload, scene_name)
        if row is not None:
            return dict(row), str(path)
    return None, None


def _attempt_validity(score, flags, seconds):
    reasons = []
    status = score.get("status")
    dps = _number(score.get("dps"))
    shots = _number(score.get("shots"))
    hits = _number(score.get("hits"))
    accuracy = _number(score.get("accuracy_percent"))
    off_target = _number(score.get("off_target"))
    test_seconds = _number(score.get("test_seconds"))
    if status != "ok":
        reasons.append("status=" + str(status))
    if dps is None:
        reasons.append("dps 缺失")
    if test_seconds is None:
        reasons.append("test_seconds 缺失")
    else:
        lower = max(1.0, seconds - 2.0)
        upper = seconds + 2.5
        if not (lower <= test_seconds <= upper):
            reasons.append("test_seconds=" + format(test_seconds, ".2f") + " 越界")
    if shots is None or shots < 0:
        reasons.append("shots 非法")
    if hits is None or hits < 0:
        reasons.append("hits 非法")
    if shots is not None and hits is not None and hits > shots + 1e-6:
        reasons.append("hits>shots")
    if shots is not None and off_target is not None and off_target > shots + 1e-6:
        reasons.append("off_target>shots")
    if shots is not None and shots > 0 and hits is not None and accuracy is not None:
        expected = 100.0 * hits / shots
        if abs(accuracy - expected) > 1.0:
            reasons.append("accuracy 与 hits/shots 不一致")
    if accuracy is not None and not (0.0 <= accuracy <= 100.0 + 1e-6):
        reasons.append("accuracy 越界")
    if flags.get("scored_ok") is False:
        reasons.append("scored_ok=false")
    if flags.get("other_slots_clean") is False:
        reasons.append("other_slots_clean=false")
    return (not reasons), reasons


def _attempt_number(stem):
    match = re.search(r"_(\d+)(?:_r\d+)?$", stem or "")
    return int(match.group(1)) if match else None


def _build_attempt(round_no, arm_name, session_index, scene_name, seconds, stem, entry,
                   run_attempt, run_dir, source):
    score = dict(entry) if isinstance(entry, dict) else {}
    recovered_row = None
    recovered_path = None
    if _number(score.get("dps")) is None:
        recovered_row, recovered_path = _recover_score_row(run_dir, stem, scene_name, run_attempt)
        if recovered_row is not None:
            for key in ("shots", "hits", "accuracy_percent", "dps", "off_target",
                        "test_seconds", "damage", "target"):
                if score.get(key) is None and recovered_row.get(key) is not None:
                    score[key] = recovered_row[key]
            if not score.get("status"):
                score["status"] = "ok"
            source = source + "+scores_json"
    flags = {
        "scored_ok": None,
        "other_slots_clean": None,
        "bench_retries": [],
        "scores_json": recovered_path,
        "panel_png": None,
        "bench_failures": [],
    }
    if isinstance(run_attempt, dict):
        flags.update({
            "scored_ok": run_attempt.get("scored_ok"),
            "other_slots_clean": run_attempt.get("other_slots_clean"),
            "bench_retries": run_attempt.get("retries") or [],
            "scores_json": run_attempt.get("scores_json") or recovered_path,
            "panel_png": run_attempt.get("panel_png"),
            "bench_failures": run_attempt.get("failures") or [],
        })
    valid, reasons = _attempt_validity(score, flags, seconds)
    attempt_no = int(_number(score.get("attempt")) or _attempt_number(stem) or 0)
    return {
        "round": round_no,
        "arm": arm_name,
        "session_index": session_index,
        "scene": scene_name,
        "attempt": attempt_no,
        "stem": stem,
        "status": score.get("status"),
        "dps": _number(score.get("dps")),
        "hits": _number(score.get("hits")),
        "shots": _number(score.get("shots")),
        "accuracy_percent": _number(score.get("accuracy_percent")),
        "off_target": _number(score.get("off_target")),
        "test_seconds": _number(score.get("test_seconds")),
        "valid": valid,
        "invalid_reasons": reasons,
        "score_source": recovered_path or source,
        "scored_ok": flags["scored_ok"],
        "other_slots_clean": flags["other_slots_clean"],
        "bench_retries": flags["bench_retries"],
        "raw_summary": entry,
        "raw_scores_row": recovered_row,
    }


_SCORE_FILE_RE = re.compile(
    r"^(?P<scene>static|translation|rotation)_(?P<attempt>\d+)(?:_r(?P<retry>\d+))?_scores\.json$")


def _scan_scores(round_no, arm_name, session_index, scene_name, seconds, run_dir):
    """run_summary 没有 scores 时，从 *_scores.json 重建 attempt 列表（兼容旧证据布局）。"""
    paths = []
    try:
        paths.extend(sorted(run_dir.glob("*_scores.json")))
    except OSError:
        pass
    scores_dir = run_dir / "scores"
    if scores_dir.is_dir():
        try:
            paths.extend(sorted(scores_dir.glob("*_scores.json")))
        except OSError:
            pass
    chosen = {}
    for path in paths:
        match = _SCORE_FILE_RE.match(path.name)
        if not match:
            continue
        attempt_no = int(match.group("attempt"))
        retry = match.group("retry")
        rank = (0, 0) if retry is None else (1, int(retry))
        previous = chosen.get(attempt_no)
        if previous is not None and previous[0] >= rank:
            continue
        try:
            payload = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        row = _choose_score_row(payload, scene_name)
        if row is None:
            continue
        chosen[attempt_no] = (rank, row, path)
    attempts = []
    for attempt_no in sorted(chosen):
        _rank, row, path = chosen[attempt_no]
        entry = {"status": "ok", "attempt": attempt_no}
        for key in ("shots", "hits", "accuracy_percent", "dps", "off_target",
                    "test_seconds", "damage", "target"):
            if key in row:
                entry[key] = row[key]
        stem = path.name[:-len("_scores.json")]
        attempts.append(_build_attempt(round_no, arm_name, session_index, scene_name,
                                       seconds, stem, entry, None, run_dir, "scores_json_scan"))
    return attempts


def read_bench_session(run_dir, scene_name, seconds, round_no, arm_name, session_index):
    """读取一个 bench run 的 run_summary.json（必要时回退 run.json / *_scores.json）。"""
    run_dir = Path(run_dir)
    summary_path = run_dir / "run_summary.json"
    run_json_path = run_dir / "run.json"
    summary = None
    run_json = None
    errors = []
    if summary_path.is_file():
        try:
            summary = json.loads(summary_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as error:
            errors.append("run_summary.json 不可读: " + str(error))
    else:
        errors.append("缺少 run_summary.json")
    if run_json_path.is_file():
        try:
            run_json = json.loads(run_json_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as error:
            errors.append("run.json 不可读: " + str(error))
    run_attempts = {}
    if isinstance(run_json, dict):
        for item in run_json.get("attempts") or []:
            if isinstance(item, dict) and item.get("stem"):
                run_attempts[str(item["stem"])] = item
    attempts = []
    scores = summary.get("scores") if isinstance(summary, dict) else None
    if isinstance(scores, dict) and scores:
        for stem, entry in scores.items():
            stem = str(stem)
            attempts.append(_build_attempt(round_no, arm_name, session_index, scene_name,
                                           seconds, stem, entry, run_attempts.get(stem),
                                           run_dir, "run_summary"))
    elif run_attempts:
        errors.append("run_summary 无 scores；已从 run.json attempts 重建")
        for stem, item in run_attempts.items():
            entry = item.get("score") if isinstance(item, dict) else None
            entry = dict(entry) if isinstance(entry, dict) else {}
            entry.setdefault("status", item.get("status"))
            attempts.append(_build_attempt(round_no, arm_name, session_index, scene_name,
                                           seconds, stem, entry, item, run_dir, "run_json"))
    else:
        attempts = _scan_scores(round_no, arm_name, session_index, scene_name, seconds, run_dir)
        if attempts:
            errors.append("run_summary 无 scores；已从 *_scores.json 重建")
    attempts.sort(key=lambda attempt: (attempt.get("attempt") or 0, attempt.get("stem") or ""))
    meta = {
        "run_summary": str(summary_path) if summary_path.is_file() else None,
        "run_json": str(run_json_path) if run_json_path.is_file() else None,
        "errors": errors,
        "summary_ok": None,
        "attempts_total": None,
        "attempts_ok": None,
        "training_restarts": None,
        "lock_wait_seconds": None,
        "wall_seconds": None,
        "detector": None,
        "bench_failures": [],
        "notes": [],
        "process_returns": {},
    }
    if isinstance(summary, dict):
        meta.update({
            "summary_ok": summary.get("ok"),
            "attempts_total": summary.get("attempts_total"),
            "attempts_ok": summary.get("attempts_ok"),
            "training_restarts": len(summary.get("training_restarts") or []),
            "lock_wait_seconds": summary.get("lock_wait_seconds"),
            "wall_seconds": summary.get("wall_seconds"),
            "detector": summary.get("detector"),
            "bench_failures": summary.get("failures") or [],
            "notes": summary.get("notes") or [],
            "process_returns": summary.get("process_returns") or {},
            "scenes": summary.get("scenes"),
            "attempts_per_scene": summary.get("attempts_per_scene"),
            "seconds_per_window": summary.get("seconds_per_window"),
        })
    return attempts, meta


# ---------------------------------------------------------------------------
# 汇总、配对与判定
# ---------------------------------------------------------------------------

def summarize_attempts(attempts):
    valid = [attempt for attempt in attempts
             if attempt.get("valid") and _number(attempt.get("dps")) is not None]
    dps_values = [float(attempt["dps"]) for attempt in valid]
    hits = 0
    shots = 0
    off_target = 0
    accuracies = []
    for attempt in valid:
        value = _number(attempt.get("hits"))
        if value is not None:
            hits += int(round(value))
        value = _number(attempt.get("shots"))
        if value is not None:
            shots += int(round(value))
        value = _number(attempt.get("off_target"))
        if value is not None:
            off_target += int(round(value))
        value = _number(attempt.get("accuracy_percent"))
        if value is not None:
            accuracies.append(value)
    best = max(dps_values) if dps_values else None
    mean = statistics.fmean(dps_values) if dps_values else None
    if len(dps_values) >= 2:
        std = statistics.stdev(dps_values)
    else:
        std = 0.0 if dps_values else None
    return {
        "n_attempts": len(attempts),
        "n_valid": len(valid),
        "best": best,
        "mean": mean,
        "std": std,
        "min": min(dps_values) if dps_values else None,
        "max": max(dps_values) if dps_values else None,
        "hits": hits if valid else None,
        "shots": shots if valid else None,
        "hit_rate_percent": (100.0 * hits / shots) if shots else None,
        "mean_accuracy_percent": statistics.fmean(accuracies) if accuracies else None,
        "off_target": off_target if valid else None,
        "dps_values": dps_values,
    }


def summarize_arm(arm, sessions, args):
    own = [session for session in sessions if session["arm"] == arm["name"]]
    attempts = [attempt for session in own for attempt in session["attempts"]]
    expected = args.rounds * args.attempts
    stats = summarize_attempts(attempts)
    all_valid = (
        len(own) == args.rounds
        and all(session.get("complete") for session in own)
        and stats["n_attempts"] == expected
        and stats["n_valid"] == expected
    )
    per_round = []
    for round_no in range(1, args.rounds + 1):
        round_sessions = [session for session in own if session["round"] == round_no]
        round_attempts = [attempt for session in round_sessions for attempt in session["attempts"]]
        per_round.append({
            "round": round_no,
            "session_complete": bool(round_sessions) and all(s.get("complete") for s in round_sessions),
            "summary": summarize_attempts(round_attempts),
        })
    result = {
        "name": arm["name"],
        "inputs": {
            "binary": arm["binary"],
            "tracking": arm["tracking"],
            "env": arm["env"],
            "sim_binary": arm["sim_binary"],
            "weights": arm["weights"],
            "pose_python": arm["pose_python"],
            "note": arm["note"],
        },
        "expected_attempts": expected,
        "sessions": len(own),
        "all_attempts_valid": all_valid,
        "per_round": per_round,
    }
    result.update(stats)
    return result


def compare(baseline_result, candidate_result, args):
    checks = []
    expected = baseline_result["expected_attempts"]
    attempts_valid = bool(baseline_result["all_attempts_valid"] and candidate_result["all_attempts_valid"])
    checks.append({
        "name": "attempts_valid",
        "ok": attempts_valid,
        "detail": ("baseline 有效 " + str(baseline_result["n_valid"]) + "/" + str(expected) +
                   "（session 全完成=" + str(baseline_result["all_attempts_valid"]) + "）；candidate 有效 " +
                   str(candidate_result["n_valid"]) + "/" + str(expected) +
                   "（session 全完成=" + str(candidate_result["all_attempts_valid"]) + "）"),
    })
    baseline_best = baseline_result["best"]
    candidate_best = candidate_result["best"]
    baseline_mean = baseline_result["mean"]
    candidate_mean = candidate_result["mean"]
    delta_best = (candidate_best - baseline_best) if (baseline_best is not None and candidate_best is not None) else None
    delta_mean = (candidate_mean - baseline_mean) if (baseline_mean is not None and candidate_mean is not None) else None
    checks.append({
        "name": "best_drop",
        "threshold": -args.max_best_drop_dps,
        "observed": delta_best,
        "ok": delta_best is not None and delta_best >= -args.max_best_drop_dps,
        "detail": "Δbest=" + _fmt_signed(delta_best) + " DPS，要求 >= -" + _format_seconds(args.max_best_drop_dps),
    })
    checks.append({
        "name": "mean_drop",
        "threshold": -args.max_mean_drop_dps,
        "observed": delta_mean,
        "ok": delta_mean is not None and delta_mean >= -args.max_mean_drop_dps,
        "detail": "Δmean=" + _fmt_signed(delta_mean) + " DPS，要求 >= -" + _format_seconds(args.max_mean_drop_dps),
    })
    delta_hit = None
    if args.max_hit_drop_pt is not None:
        baseline_rate = baseline_result["hit_rate_percent"]
        candidate_rate = candidate_result["hit_rate_percent"]
        delta_hit = (candidate_rate - baseline_rate) if (
            baseline_rate is not None and candidate_rate is not None) else None
        checks.append({
            "name": "hit_rate_drop",
            "threshold": -args.max_hit_drop_pt,
            "observed": delta_hit,
            "ok": delta_hit is not None and delta_hit >= -args.max_hit_drop_pt,
            "detail": "Δ命中率=" + _fmt_signed(delta_hit) + " pt，要求 >= -" + _format_seconds(args.max_hit_drop_pt),
        })
    paired_rounds = []
    for round_no in range(1, args.rounds + 1):
        baseline_round = baseline_result["per_round"][round_no - 1]
        candidate_round = candidate_result["per_round"][round_no - 1]
        baseline_summary = baseline_round["summary"]
        candidate_summary = candidate_round["summary"]
        round_delta_best = (candidate_summary["best"] - baseline_summary["best"]) if (
            baseline_summary["best"] is not None and candidate_summary["best"] is not None) else None
        round_delta_mean = (candidate_summary["mean"] - baseline_summary["mean"]) if (
            baseline_summary["mean"] is not None and candidate_summary["mean"] is not None) else None
        paired_rounds.append({
            "round": round_no,
            "baseline_complete": baseline_round["session_complete"],
            "candidate_complete": candidate_round["session_complete"],
            "baseline_best": baseline_summary["best"],
            "candidate_best": candidate_summary["best"],
            "baseline_mean": baseline_summary["mean"],
            "candidate_mean": candidate_summary["mean"],
            "delta_best": round_delta_best,
            "delta_mean": round_delta_mean,
        })
    best_deltas = [item["delta_best"] for item in paired_rounds if item["delta_best"] is not None]
    mean_deltas = [item["delta_mean"] for item in paired_rounds if item["delta_mean"] is not None]
    paired_delta_best = statistics.fmean(best_deltas) if best_deltas else None
    paired_delta_mean = statistics.fmean(mean_deltas) if mean_deltas else None
    if len(mean_deltas) >= 2:
        paired_delta_std = statistics.stdev(mean_deltas)
    else:
        paired_delta_std = 0.0 if mean_deltas else None
    passed = all(check["ok"] for check in checks)
    return {
        "baseline": baseline_result["name"],
        "candidate": candidate_result["name"],
        "delta_best": delta_best,
        "delta_mean": delta_mean,
        "delta_hit_rate_pt": delta_hit,
        "paired_rounds": paired_rounds,
        "paired_delta_best": paired_delta_best,
        "paired_delta_mean": paired_delta_mean,
        "paired_delta_std": paired_delta_std,
        "checks": checks,
        "passed": passed,
        "reasons": [check["name"] for check in checks if not check["ok"]],
    }


def _session_completeness(session, args):
    reasons = []
    bench = session["bench"]
    attempts = session["attempts"]
    if session.get("launch_error"):
        reasons.append("无法启动 bench: " + str(session["launch_error"]))
    if session["timed_out"]:
        reasons.append("bench 超时")
    if session["returncode"] != 0:
        reasons.append("bench 返回码 " + str(session["returncode"]))
    if bench.get("summary_ok") is not True:
        reasons.append("run_summary.ok=" + str(bench.get("summary_ok")))
    if bench.get("attempts_total") != args.attempts:
        reasons.append("attempts_total=" + str(bench.get("attempts_total")) + " != " + str(args.attempts))
    if bench.get("attempts_ok") != args.attempts:
        reasons.append("attempts_ok=" + str(bench.get("attempts_ok")) + " != " + str(args.attempts))
    if len(attempts) != args.attempts:
        reasons.append("解析到 " + str(len(attempts)) + " 个 attempt != " + str(args.attempts))
    invalid = [attempt for attempt in attempts if not attempt.get("valid")]
    for attempt in invalid:
        reasons.append("无效 attempt " + str(attempt.get("stem")) + ": " +
                       "; ".join(attempt.get("invalid_reasons") or ["?"]))
    for error in bench.get("errors") or []:
        reasons.append(str(error))
    return (not reasons), reasons


def evaluate(args, arms, scene, out):
    sessions = []
    order_log = []
    total = args.rounds * len(arms)
    index = 0
    started = time.monotonic()
    for round_no in range(1, args.rounds + 1):
        order = list(arms) if round_no % 2 == 1 else list(reversed(arms))
        order_log.append({"round": round_no, "order": [arm["name"] for arm in order]})
        for arm in order:
            index += 1
            run_dir = out / "runs" / ("r" + format(round_no, "02d")) / arm["name"] / scene["slug"]
            log_path = out / "logs" / ("r" + format(round_no, "02d") + "_" + arm["name"] + "_" +
                                       scene["slug"] + ".log")
            command = build_command(arm, args, scene, run_dir)
            timeout_s = args.run_timeout if args.run_timeout > 0 else _auto_timeout(args)
            log("")
            log("[" + str(index) + "/" + str(total) + "] round " + str(round_no) + "/" +
                str(args.rounds) + " arm=" + arm["name"] + " scene=" + scene["slug"] +
                " timeout=" + format(timeout_s, ".0f") + "s")
            log("  " + shlex.join(command))
            gpu = None
            if args.gpu_guard:
                gpu = gpu_snapshot()
                enforce_gpu_guard(gpu, args.gpu_min_free_mb)
            run_meta = run_session(command, run_dir, log_path, timeout_s)
            attempts, bench_meta = read_bench_session(
                run_dir, scene["scenes"][0], args.seconds, round_no, arm["name"], index)
            session = {
                "round": round_no,
                "arm": arm["name"],
                "order_index": index,
                "scene": scene["slug"],
                "phase": scene.get("phase"),
                "run_dir": run_meta["run_dir"],
                "log": run_meta["log"],
                "command": run_meta["command"],
                "cwd": run_meta["cwd"],
                "started_at": run_meta["started_at"],
                "finished_at": run_meta["finished_at"],
                "elapsed_seconds": run_meta["elapsed_seconds"],
                "returncode": run_meta["returncode"],
                "timed_out": run_meta["timed_out"],
                "launch_error": run_meta.get("launch_error"),
                "killed_leftovers": run_meta["killed_leftovers"],
                "gpu": gpu,
                "bench": bench_meta,
                "attempts": attempts,
                "stats": summarize_attempts(attempts),
            }
            session["complete"], session["complete_reasons"] = _session_completeness(session, args)
            sessions.append(session)
            stats = session["stats"]
            log("  结果: rc=" + str(session["returncode"]) +
                " summary_ok=" + str(bench_meta.get("summary_ok")) +
                " attempt=" + str(stats["n_valid"]) + "/" + str(args.attempts) +
                " best=" + _fmt_dps(stats["best"]) +
                " mean=" + _fmt_dps(stats["mean"]) +
                " 耗时=" + str(session["elapsed_seconds"]) + "s")
            if not session["complete"]:
                log("  警告: session 不完整/无效: " + "；".join(session["complete_reasons"]))
    return sessions, order_log, time.monotonic() - started


def run_dry_run(args, arms, scene, out):
    plan = []
    index = 0
    total = args.rounds * len(arms)
    log("")
    log("Dry-run：以下命令按执行顺序排列（未启动 bench/仿真器）")
    for round_no in range(1, args.rounds + 1):
        order = list(arms) if round_no % 2 == 1 else list(reversed(arms))
        for arm in order:
            index += 1
            run_dir = out / "runs" / ("r" + format(round_no, "02d")) / arm["name"] / scene["slug"]
            log_path = out / "logs" / ("r" + format(round_no, "02d") + "_" + arm["name"] + "_" +
                                       scene["slug"] + ".log")
            command = build_command(arm, args, scene, run_dir)
            plan.append({
                "round": round_no,
                "order_index": index,
                "arm": arm["name"],
                "run_dir": str(run_dir),
                "log": str(log_path),
                "command": command,
            })
            log("")
            log("[" + str(index) + "/" + str(total) + "] round " + str(round_no) + "/" +
                str(args.rounds) + " arm=" + arm["name"])
            log("  cd " + shlex.quote(str(ROOT)) + " && " + shlex.join(command))
    payload = {
        "schema": "rm-ab-dry-run/v1",
        "generated_at": _iso_now(),
        "argv": sys.argv,
        "mode": args.mode,
        "scene": scene,
        "rounds": args.rounds,
        "attempts_per_arm_per_round": args.attempts,
        "seconds": args.seconds,
        "sessions_total": len(plan),
        "commands": plan,
    }
    write_json(out / "dry_run_plan.json", payload)
    log("")
    log("DRY_RUN: 共 " + str(len(plan)) + " 个 bench session（" + str(len(arms)) + " 臂 x " +
        str(args.rounds) + " round）；未执行任何命令。")
    log("DRY_RUN: 计划已写入 " + str(out / "dry_run_plan.json"))
    return payload


# ---------------------------------------------------------------------------
# 冻结输入 / git / GPU
# ---------------------------------------------------------------------------

def freeze_inputs(arms, args):
    cache = {}

    def record(role, path):
        key = str(Path(path).resolve())
        entry = cache.get(key)
        if entry is None:
            entry = {"path": str(path), "sha256": None, "size": None, "roles": []}
            if Path(path).is_file():
                try:
                    entry["sha256"] = _file_sha256(path)
                    entry["size"] = Path(path).stat().st_size
                except OSError as error:
                    entry["error"] = str(error)
            else:
                entry["missing"] = True
            cache[key] = entry
        entry["roles"].append(role)

    for role, path in (
            ("tool", Path(__file__)),
            ("runner", RUNNER),
            ("bench", BENCH),
            ("sim_yaml", args.sim_yaml),
            ("sim_config", ROOT / "simulation/simulator/config.toml"),
            ("fastdds_profile", ROOT / "configs/fastdds_local.xml")):
        record(role, path)
    for arm in arms:
        record("arm[" + arm["name"] + "].binary", arm["binary"])
        record("arm[" + arm["name"] + "].tracking", arm["tracking"])
        record("arm[" + arm["name"] + "].sim_binary", arm["sim_binary"])
        if arm["weights"]:
            record("arm[" + arm["name"] + "].weights", arm["weights"])
        if arm["pose_python"]:
            record("arm[" + arm["name"] + "].pose_python", arm["pose_python"])
    return {"files": list(cache.values())}


def _git(*command):
    try:
        completed = subprocess.run(["git", "-C", str(ROOT), *command],
                                   capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.SubprocessError):
        return ""
    return completed.stdout.strip() if completed.returncode == 0 else ""


def git_info():
    return {
        "head": _git("rev-parse", "HEAD"),
        "branch": _git("rev-parse", "--abbrev-ref", "HEAD"),
        "status_porcelain": _git("status", "--porcelain"),
    }


def gpu_snapshot():
    executable = shutil.which("nvidia-smi")
    if executable is None:
        return None
    snapshot = {"at": _iso_now(), "gpus": [], "compute_apps": [], "errors": []}
    try:
        query = subprocess.run(
            [executable, "--query-gpu=index,name,memory.total,memory.used,memory.free,utilization.gpu",
             "--format=csv,noheader,nounits"],
            capture_output=True, text=True, timeout=8)
        if query.returncode != 0:
            snapshot["errors"].append(query.stderr.strip() or ("rc=" + str(query.returncode)))
        else:
            for line in query.stdout.splitlines():
                parts = [part.strip() for part in line.split(",")]
                if len(parts) >= 6:
                    snapshot["gpus"].append({
                        "index": parts[0],
                        "name": parts[1],
                        "memory_total_mb": _number(parts[2]),
                        "memory_used_mb": _number(parts[3]),
                        "memory_free_mb": _number(parts[4]),
                        "utilization_percent": _number(parts[5]),
                    })
        apps = subprocess.run(
            [executable, "--query-compute-apps=pid,process_name,used_memory",
             "--format=csv,noheader,nounits"],
            capture_output=True, text=True, timeout=8)
        if apps.returncode == 0:
            for line in apps.stdout.splitlines():
                parts = [part.strip() for part in line.split(",")]
                if len(parts) >= 3 and parts[0]:
                    snapshot["compute_apps"].append({
                        "pid": parts[0],
                        "process_name": parts[1],
                        "used_memory_mb": _number(parts[2]),
                    })
    except (OSError, subprocess.SubprocessError) as error:
        snapshot["errors"].append(str(error))
    return snapshot


def enforce_gpu_guard(snapshot, min_free_mb):
    if snapshot is None:
        log("  警告: 未找到 nvidia-smi，GPU guard 跳过")
        return
    apps = snapshot.get("compute_apps") or []
    if apps:
        raise EvalError("GPU 上已有其它计算进程，拒绝在争抢状态下评测: " +
                        json.dumps(apps, ensure_ascii=False))
    free_values = [gpu.get("memory_free_mb") for gpu in (snapshot.get("gpus") or [])
                   if gpu.get("memory_free_mb") is not None]
    if free_values and max(free_values) < min_free_mb:
        raise EvalError("GPU 空闲显存不足: max free=" + format(max(free_values), ".0f") +
                        " MiB < 阈值 " + str(min_free_mb) + " MiB")
    if not free_values:
        log("  警告: nvidia-smi 未返回显存信息，GPU guard 仅做进程检查")


def acquire_eval_lock():
    if fcntl is None:
        return None
    handle = EVAL_LOCK_PATH.open("w")
    try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        log("  另一个 A/B 评测器持有 " + str(EVAL_LOCK_PATH) + "，等待其结束...")
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX)
    handle.write(str(os.getpid()) + "\n")
    handle.flush()
    return handle


def release_eval_lock(handle):
    if handle is None:
        return
    try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_UN)
    except OSError:
        pass
    handle.close()


# ---------------------------------------------------------------------------
# 报告输出
# ---------------------------------------------------------------------------

def _json_safe(value):
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    if isinstance(value, Path):
        return str(value)
    return value


def write_json(path, payload):
    text = json.dumps(_json_safe(payload), indent=2, ensure_ascii=False, allow_nan=False)
    Path(path).write_text(text + "\n", encoding="utf-8")


def _code(text):
    return _BT + str(text) + _BT


def write_markdown(path, result):
    scene = result["scene"]
    protocol = result["protocol"]
    thresholds = result["thresholds"]
    lines = []

    def add(text=""):
        lines.append(text)

    add("# A/B 非回归评测报告（" + result["mode"] + " / " + scene["label"] + "）")
    add()
    add("- 生成时间：" + result["generated_at"])
    add("- **判定：VERDICT=" + result["verdict"] + "**")
    candidates = ", ".join(_code(name) for name in result["comparisons"])
    add("- 基线臂：" + _code(protocol["baseline_arm"]) + "；候选臂：" + candidates)
    add("- 协议：rounds=" + str(protocol["rounds"]) +
        "，每 round 每臂 attempts=" + str(protocol["attempts_per_arm_per_round"]) +
        " x " + _format_seconds(protocol["seconds"]) + " s" +
        "，attempt-retries=" + str(protocol["attempt_retries"]) +
        "，--lock 开启，--record " + ("开启" if protocol["record"] else "关闭"))
    add("- 场景：" + scene["label"] + "；bench scenes=" + _code(scene["bench_scenes_arg"]) +
        "；sim-set：" + (", ".join(_code(key + "=" + value) for key, value in scene["sim_sets"])
                         if scene["sim_sets"] else "（无，使用仿真器默认）"))
    if result.get("git"):
        git = result["git"]
        add("- git：HEAD " + _code((git.get("head") or "?")[:12]) +
            "（" + (git.get("branch") or "?") + "）")
    add("- 执行顺序：" + "；".join(
        "R" + str(item["round"]) + ": " + " -> ".join(item["order"]) for item in protocol["order"]))
    if result.get("warnings"):
        add()
        add("> 警告：")
        for warning in result["warnings"]:
            add("> - " + warning)
    add()
    add("## 1. 输入冻结（SHA-256）")
    add()
    add("| 角色 | 路径 | SHA-256 |")
    add("|---|---|---|")
    for entry in result["inputs"]["files"]:
        digest = entry.get("sha256")
        if digest:
            digest_text = _code(digest[:16] + "…")
        elif entry.get("missing"):
            digest_text = "缺失"
        else:
            digest_text = "不可读"
        add("| " + ", ".join(entry.get("roles") or []) + " | " + entry["path"] + " | " + digest_text + " |")
    add()
    add("## 2. 每臂结果（全部有效 attempt 汇总）")
    add()
    add("| 臂 | 有效/总数 | best DPS | mean DPS | std | 命中率 | 命中/发射 | 会话数 |")
    add("|---|---:|---:|---:|---:|---:|---:|---:|")
    for arm in result["arms"].values():
        hit_rate = format(arm["hit_rate_percent"], ".2f") + "%" if arm["hit_rate_percent"] is not None else "—"
        shots_text = (str(arm["hits"]) + "/" + str(arm["shots"])) if arm["shots"] is not None else "—"
        add("| " + arm["name"] + " | " + str(arm["n_valid"]) + "/" + str(arm["n_attempts"]) +
            " | " + _fmt_dps(arm["best"]) + " | " + _fmt_dps(arm["mean"]) +
            " | " + _fmt_dps(arm["std"]) + " | " + hit_rate + " | " + shots_text +
            " | " + str(arm["sessions"]) + " |")
    add()
    add("## 3. 配对差值（按 round）")
    for candidate, comparison in result["comparisons"].items():
        add()
        add("### " + _code(comparison["baseline"]) + " -> " + _code(candidate))
        add()
        add("| round | baseline best/mean | candidate best/mean | Δbest | Δmean |")
        add("|---|---:|---:|---:|---:|")
        for item in comparison["paired_rounds"]:
            add("| R" + str(item["round"]) +
                " | " + _fmt_dps(item["baseline_best"]) + " / " + _fmt_dps(item["baseline_mean"]) +
                " | " + _fmt_dps(item["candidate_best"]) + " / " + _fmt_dps(item["candidate_mean"]) +
                " | " + _fmt_signed(item["delta_best"]) + " | " + _fmt_signed(item["delta_mean"]) + " |")
        add()
        add("聚合：Δbest = " + _fmt_signed(comparison["delta_best"]) + " DPS，Δmean = " +
            _fmt_signed(comparison["delta_mean"]) + " DPS；配对均值 Δmean = " +
            _fmt_signed(comparison["paired_delta_mean"]) + " ± " +
            _fmt_dps(comparison["paired_delta_std"]) + " DPS。")
        add()
        add("| 检查项 | 要求 | 实测 | 结果 |")
        add("|---|---|---|---|")
        for check in comparison["checks"]:
            label = CHECK_LABELS.get(check["name"], check["name"])
            if check["name"] == "attempts_valid":
                requirement = "全部 attempt 有效且 session 完整"
            elif check["name"] == "mean_drop":
                requirement = "Δmean >= -" + _format_seconds(thresholds["max_mean_drop_dps"]) + " DPS"
            elif check["name"] == "best_drop":
                requirement = "Δbest >= -" + _format_seconds(thresholds["max_best_drop_dps"]) + " DPS"
            else:
                requirement = "Δ命中率 >= -" + _format_seconds(thresholds["max_hit_drop_pt"]) + " pt"
            add("| " + label + " | " + requirement + " | " + check["detail"] +
                " | " + ("通过" if check["ok"] else "未通过") + " |")
        add()
        if comparison["passed"]:
            add("**该候选结论：通过（非回归）**")
        else:
            add("**该候选结论：未通过 -> REGRESS**（原因：" +
                ", ".join(comparison["reasons"]) + "）")
    add()
    add("## 4. 逐 attempt 原始数据")
    add()
    add("| round | 臂 | attempt / stem | status | DPS | 命中/发射 | 命中率% | 时长 s | 有效 | 备注 |")
    add("|---|---|---|---|---:|---:|---:|---:|---|---|")
    for session in result["sessions"]:
        for attempt in session["attempts"]:
            hit_rate = (format(100.0 * attempt["hits"] / attempt["shots"], ".2f")
                        if attempt.get("hits") is not None and attempt.get("shots") else "—")
            note = "; ".join(attempt.get("invalid_reasons") or [])
            add("| R" + str(attempt["round"]) + " | " + attempt["arm"] + " | " +
                str(attempt["attempt"]) + " / " + str(attempt["stem"]) + " | " +
                str(attempt["status"]) + " | " +
                _fmt_dps(attempt["dps"]) + " | " +
                (str(int(attempt["hits"])) + "/" + str(int(attempt["shots"]))
                 if attempt.get("hits") is not None and attempt.get("shots") is not None else "—") +
                " | " + hit_rate + " | " + _fmt_dps(attempt["test_seconds"]) + " | " +
                ("是" if attempt["valid"] else "否") + " | " + note + " |")
    add()
    add("## 5. 口径与噪声提示")
    add()
    noise = scene.get("noise") or {}
    add("- 本项历史单发波动参考：" + str(noise.get("label", "—")) +
        "；建议 rounds >= " + str(noise.get("recommended_rounds", "?")) +
        "（本次 " + str(protocol["rounds"]) + "）。")
    add("- 判定是固定 guard band 的非劣检验（mean/best 阈值），不是统计显著性检验；" +
        "best 为全部有效 attempt 取高（默认 4 次），与官方 best-of-2 不同，但两臂同口径故 Δ 仍可比较。")
    add("- baseline 与 candidate 必须使用同一仿真器二进制/配置（本报告 §1 已记录 SHA-256）；" +
        "不同仿真器命中判定版本的分数不可混表，见 docs/simulator_hit_detection_fix.md。")
    add("- 完整评测口径、最小样本量、噪声阈值依据与 GPU 隔离要求见 docs/ab_protocol.md。")
    add()
    add("## 6. 复现与产物")
    add()
    add(_FENCE + "bash")
    add("cd " + str(ROOT))
    add(shlex.join(sys.argv))
    add(_FENCE)
    add()
    for label, key in (("JSON 结果", "result"), ("Markdown 报告", "report"),
                       ("冻结输入/执行记录", "provenance"), ("评测日志", "eval_log"),
                       ("各 session 证据", "runs_dir"), ("各 session stdout/stderr", "logs_dir")):
        add("- " + label + "：" + result["artifacts"][key])
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def print_summary(result, out):
    log("")
    log("== 每臂结果（全部有效 attempt 汇总） ==")
    for arm in result["arms"].values():
        rate = format(arm["hit_rate_percent"], ".1f") + "%" if arm["hit_rate_percent"] is not None else "—"
        shots = str(arm["hits"]) + "/" + str(arm["shots"]) if arm["shots"] is not None else "—"
        log("  " + arm["name"] + ": 有效 " + str(arm["n_valid"]) + "/" + str(arm["n_attempts"]) +
            "  best=" + _fmt_dps(arm["best"]) + "  mean=" + _fmt_dps(arm["mean"]) +
            " ± " + _fmt_dps(arm["std"]) + "  命中率=" + rate + "  命中/发射=" + shots)
    log("")
    log("== 配对差值 ==")
    for candidate, comparison in result["comparisons"].items():
        log("  " + comparison["baseline"] + " -> " + candidate +
            ": Δbest=" + _fmt_signed(comparison["delta_best"]) +
            " DPS, Δmean=" + _fmt_signed(comparison["delta_mean"]) + " DPS")
        pair_text = "；".join(
            "R" + str(item["round"]) + ": Δbest=" + _fmt_signed(item["delta_best"]) +
            "/Δmean=" + _fmt_signed(item["delta_mean"])
            for item in comparison["paired_rounds"])
        log("    按 round：" + pair_text)
    log("")
    log("== 非回归判定（阈值：Δmean >= -" + _format_seconds(result["thresholds"]["max_mean_drop_dps"]) +
        " DPS，Δbest >= -" + _format_seconds(result["thresholds"]["max_best_drop_dps"]) +
        " DPS，attempt 全有效） ==")
    for candidate, comparison in result["comparisons"].items():
        if comparison["passed"]:
            log("  " + candidate + ": 通过")
        else:
            log("  " + candidate + ": 未通过（" + ", ".join(comparison["reasons"]) + "）")
    if result["warnings"]:
        log("")
        log("警告：")
        for warning in result["warnings"]:
            log("  - " + warning)
    log("")
    log("报告: " + str(out / "AB_REPORT.md"))
    log("JSON: " + str(out / "ab_result.json"))


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------

def main(argv=None):
    global _LOG_HANDLE
    args = parse_args(argv)
    try:
        _validate_args(args)
        args.sim_yaml = _resolve_repo_path(args.sim_yaml)
        args.global_env = _parse_env_specs(args.env)
        scene = resolve_scene(args)
        arms, baseline = normalize_arms(load_arm_specs(args), args)
        warnings = []
        if not scene["official_phase"]:
            warnings.append("--scene 使用仿真器默认场景参数，不是官方 phase 映射（口径与官方四项不同，"
                            "见 docs/ab_protocol.md）")
        if scene["official_phase"] and not scene["mapping_exact"]:
            warnings.append("phase 映射已被 --targets-x/--sim-set 改写，不再与 "
                            "scripts/run_final_acceptance_20261127.sh 完全一致")
        recommended = (scene.get("noise") or {}).get("recommended_rounds")
        if recommended is not None and args.rounds < recommended:
            warnings.append("本项历史单发波动较大，建议 --rounds >= " + str(recommended) +
                            "（当前 " + str(args.rounds) + "）；当前判定是固定 guard band 的非劣检验，"
                            "不代表统计显著")
        problems, preflight_warnings = preflight(arms, args, scene, args.dry_run)
        warnings.extend(preflight_warnings)
        if problems:
            raise EvalError("\n".join(problems))
        out = prepare_out_dir(args.out)
        _LOG_HANDLE = (out / "eval.log").open("w", encoding="utf-8")
        log("A/B 评测开始: " + _iso_now())
        log("  模式=" + args.mode + "  场景=" + scene["label"] + "  rounds=" + str(args.rounds) +
            "  attempts/round=" + str(args.attempts) + "  seconds=" + _format_seconds(args.seconds) +
            "  baseline=" + baseline)
        log("  臂: " + ", ".join(arm["name"] for arm in arms))
        log("  输出: " + str(out))
        for warning in warnings:
            log("  警告: " + warning)
        if args.dry_run:
            run_dry_run(args, arms, scene, out)
            return 0
        started = time.monotonic()
        gpu_before = gpu_snapshot()
        if args.gpu_guard:
            enforce_gpu_guard(gpu_before, args.gpu_min_free_mb)
        lock_handle = None
        try:
            if args.eval_lock:
                lock_handle = acquire_eval_lock()
            sessions, order_log, eval_seconds = evaluate(args, arms, scene, out)
        finally:
            release_eval_lock(lock_handle)
        gpu_after = gpu_snapshot()
        frozen = freeze_inputs(arms, args)
        git = git_info()
        arm_results = {arm["name"]: summarize_arm(arm, sessions, args) for arm in arms}
        comparisons = {}
        for arm in arms:
            if arm["name"] == baseline:
                continue
            comparisons[arm["name"]] = compare(arm_results[baseline], arm_results[arm["name"]], args)
        verdict = "PASS" if comparisons and all(item["passed"] for item in comparisons.values()) else "REGRESS"
        elapsed = time.monotonic() - started
        result = {
            "schema": "rm-ab-eval/v1",
            "generated_at": _iso_now(),
            "tool": {
                "path": _display_path(Path(__file__)),
                "sha256": _file_sha256(Path(__file__)),
            },
            "argv": sys.argv,
            "cwd": str(Path.cwd()),
            "mode": args.mode,
            "scene": scene,
            "protocol": {
                "rounds": args.rounds,
                "attempts_per_arm_per_round": args.attempts,
                "attempt_retries": args.attempt_retries,
                "seconds": args.seconds,
                "lock": True,
                "record": bool(args.record),
                "order": order_log,
                "baseline_arm": baseline,
                "official_weights": OFFICIAL_WEIGHTS,
                "official_rule": "每项 2 attempts x 20 s 取高；DPS=有效伤害/时长；权重 20/20/25/35",
            },
            "thresholds": {
                "max_mean_drop_dps": args.max_mean_drop_dps,
                "max_best_drop_dps": args.max_best_drop_dps,
                "max_hit_drop_pt": args.max_hit_drop_pt,
            },
            "global_env": args.global_env,
            "git": git,
            "inputs": frozen,
            "arms": arm_results,
            "order": order_log,
            "sessions": sessions,
            "all_attempts": [attempt for session in sessions for attempt in session["attempts"]],
            "comparisons": comparisons,
            "verdict": verdict,
            "exit_code": 0 if verdict == "PASS" else 1,
            "warnings": warnings,
            "elapsed_seconds": round(elapsed, 2),
            "gpu_before": gpu_before,
            "gpu_after": gpu_after,
            "artifacts": {
                "result": str(out / "ab_result.json"),
                "report": str(out / "AB_REPORT.md"),
                "provenance": str(out / "provenance.json"),
                "eval_log": str(out / "eval.log"),
                "runs_dir": str(out / "runs"),
                "logs_dir": str(out / "logs"),
            },
        }
        provenance = {
            "schema": "rm-ab-provenance/v1",
            "generated_at": result["generated_at"],
            "argv": sys.argv,
            "cwd": result["cwd"],
            "mode": args.mode,
            "scene": scene,
            "protocol": result["protocol"],
            "thresholds": result["thresholds"],
            "arms": {arm["name"]: arm_results[arm["name"]]["inputs"] for arm in arms},
            "git": git,
            "inputs": frozen,
            "gpu": {"before": gpu_before, "after": gpu_after},
            "sessions": [{
                "round": session["round"],
                "arm": session["arm"],
                "run_dir": session["run_dir"],
                "log": session["log"],
                "returncode": session["returncode"],
                "complete": session["complete"],
                "bench_ok": session["bench"].get("summary_ok"),
                "lock_wait_seconds": session["bench"].get("lock_wait_seconds"),
                "training_restarts": session["bench"].get("training_restarts"),
            } for session in sessions],
            "elapsed_seconds": result["elapsed_seconds"],
            "host": {
                "node": os.uname().nodename,
                "python": sys.version.split()[0],
                "kernel": os.uname().release,
            },
        }
        write_json(out / "provenance.json", provenance)
        write_json(out / "ab_result.json", result)
        write_markdown(out / "AB_REPORT.md", result)
        log("")
        log("评测完成，耗时 " + str(round(eval_seconds, 1)) + " s；结果、报告与 provenance 已写入 " + str(out))
        print_summary(result, out)
        log("VERDICT=" + verdict)
        return 0 if verdict == "PASS" else 1
    except EvalError as error:
        print("错误: " + str(error), file=sys.stderr, flush=True)
        return 2
    except KeyboardInterrupt:
        print("已中断：未生成判定；保留输出目录内已有证据。", file=sys.stderr, flush=True)
        return 130
    finally:
        if _LOG_HANDLE is not None:
            _LOG_HANDLE.close()
            _LOG_HANDLE = None


if __name__ == "__main__":
    sys.exit(main())
