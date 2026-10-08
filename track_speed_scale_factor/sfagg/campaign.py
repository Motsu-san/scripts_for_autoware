#!/usr/bin/env python3
"""sfagg.campaign — 数カ月キャンペーンの日次自動処理の中身 (実装 #13)。

設計: docs/localization/campaign/campaign_automation_plan.md

    campaign_<name>.yaml ──▶ CampaignConfig
    results/campaigns/<name>/state.json ──▶ CampaignState
    1 日 = 9 ステップ (weather → download → extract → aggregate → road →
                       sigma → decide → report → cleanup)

**このモジュールは計算をしない。** 既存の CLI を subprocess で呼ぶ段取りだけを持つ。
新しい観測量も新しい判定も増やさない (増やすと Phase A-D の検証を通っていない数字が
台帳に載る)。ここにあるのは「どの順で・どの引数で・どこに出すか」と、
その状態を落ちても再開できる形で残すこと。

## なぜ Python か

日付ループ・走行ごとの分岐・状態 JSON を bash で書くと保守できない
(`phase_c_acquire_day.sh` は 1 日・固定区間・固定パスでちょうど限界だった)。
構造 (ステップ・状態ファイル・空き容量の確認) だけ向こうから借りている。

## 独立した母集団

キャンペーンは生 bag を読む。生 pose と replay pose は混ぜられない
(Phase D 実施記録 §10.2、`pose_source` が fatal) ので、作業ディレクトリは
`results/campaigns/<name>/` に閉じ、**既存の `results/runs/` には一切触らない**。

## 冪等

各ステップは「出力があれば何もしない」。`state.json` はその記録であって
真実ではない (state を消しても出力から再開できる)。`--redo DAY:STEP` は
state を消すだけで、出力は各ステップが上書きする。
"""

from __future__ import annotations

import datetime as dt
import fnmatch
import json
import os
import shlex
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Mapping, Optional, Sequence

SCHEMA_VERSION = 1

JST = dt.timezone(dt.timedelta(hours=9))

# 1 日の処理。順序そのものが仕様なので、ここを唯一の定義とする
# (CLI の `--from-step` / `--redo` / `--status` はすべてこの並びを参照する)。
DAY_STEPS: tuple[str, ...] = (
    "weather",     # 気象データ (処理の前。前夜の雨を見落とさないため 2 日前から)
    "download",    # log-file search -> pull-filtered-rosbag
    "extract",     # Stage 1
    "aggregate",   # Stage 2
    "road",        # 路面判定
    "sigma",       # σ̂ と c(N)
    "decide",      # 判定 (dry-run 固定)
    "report",      # 1 日 1 行
    "cleanup",     # bag の削除
)

# 日次処理より前に 1 回だけ回る段。
SETUP_PHASES: tuple[str, ...] = ("sections", "baseline")

# SF 用のトピック。`pull-filtered-rosbag --topics` に渡す。
# Phase D 実施記録 §10.1 の表がそのまま出どころで、合わせて 6.8 MB/分。
SF_TOPICS: tuple[str, ...] = (
    "/localization/pose_estimator/pose",
    "/localization/pose_estimator/pose_with_covariance",
    "/localization/pose_estimator/initial_pose_with_covariance",
    "/vehicle/status/velocity_status",
    "/sensing/imu/imu_data",
    "/j6/can/status/t2_status",
    "/sensing/vehicle_velocity_converter/twist_with_covariance",
    "/sensing/speed_scale_estimator/debug_info",
    "/tf_static",
)

# 1 回の `pull-filtered-rosbag` に入れられる量。**実測でサーバの挙動を確定させた
# (2026-10-08)**:
#
#   10 分割 (100,609,608,904 B = 93.70 GiB) -> 即座に拒否 (0.9 s、ダウンロード前)
#     Error: total uncompressed file size of the log files [93 GB]
#            exceeds the limit [80 GB]. Splitting into multiple filtered rosbags
#    9 分割 (88.40 GiB) -> 同じく拒否 (表示 [88 GB])
#
# **サーバは GiB (2^30) で計算して「GB」と表示している** (93.70 GiB -> "93 GB"、
# 88.40 GiB -> "88 GB" で一致)。したがって実際の上限は **80 GiB = 85,899,345,920 B**
# であって 80e9 B ではない。同期バリデーションなので、超えた要求は課金も時間も
# 使わずに弾かれる。
#
# 判定は**本数ではなくサイズ**で行う。実測では 1 分割が非圧縮 11.6 GB (平均) で、
# 走行あたりの分割数は中央値 9・最大 61。本数で切ると上限を超えるか余らせる。
PULL_SIZE_LIMIT_BYTES = 80 * 2 ** 30          # サーバの上限そのもの
DEFAULT_MAX_REQUEST_BYTES = 78 * 2 ** 30      # 既定。2.5% の安全マージン

# `issues.jsonl` の kind。**ここに無い kind を書かない** (集計表が作れなくなる)。
ISSUE_KINDS: tuple[str, ...] = (
    "download_fail", "missing_topic", "no_loop_run", "fingerprint_split",
    "weather_missing", "disk_low", "blocked_reason", "slow_step",
    "step_fail", "no_sections", "baseline_pending", "bag_unreadable",
    # 期間を通じた同一性 (実装 #13b)
    "identity_change", "vehicle_id_changed", "map_version_mismatch",
    # 走行 (セッション) 単位のダウンロード
    "split_missing", "session_clipped", "bag_time_gap", "oversize_split",
    # 構成変更の間接的な証人 (Phase D 実施記録 §10.5)
    "regress_gap_band",
)

# 期間を通じて監視する項目。**`firmware_release_id` は入れない** —— 実測で
# 日ごとに変わる (07-21/23 は null、以降は日ごとに別値) ので、入れると毎日
# 課題が出て本物の変化が埋もれる。記録だけする。
WATCH_KEYS: tuple[str, ...] = (
    "area_map_version_id", "autoware_version", "catalog_id",
    "environment_id", "vehicle_id")


class CampaignError(RuntimeError):
    """設定が読めない / 作業ディレクトリが作れない / 段取りが組めない。"""


# ---------------------------------------------------------------------------
# 設定
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Bootstrap:
    """区間定義とベースラインの立ち上げ条件 (計画書 §フェーズ 1-2)。"""

    section_days: int = 3          # K: 区間定義に使う先頭の日数
    n_base: int = 7                # ベースライン凍結に要る乾いた走行の本数
    baseline_min_days: int = 2     # そのうち別日が何日要るか
    criteria: dict = field(default_factory=dict)   # Stage A の閾値 (現行の meta.criteria)
    groups: Optional[dict] = None  # 手で決めた群 {name: [section_id, ...]}

    @classmethod
    def from_doc(cls, doc: Optional[dict]) -> "Bootstrap":
        d = dict(doc or {})
        return cls(
            section_days=int(d.get("section_days", 3)),
            n_base=int(d.get("n_base", 7)),
            baseline_min_days=int(d.get("baseline_min_days", 2)),
            criteria=dict(d.get("criteria") or {}),
            groups=d.get("groups"),
        )


@dataclass(frozen=True)
class Watch:
    """期間を通じて監視する項目 (実装 #13b)。

    **変化を見つけても既定では止めない** (`on_change="record"`)。SF に効くのは
    PCD (点群) 地図だが、`area_map_version_id` は LL2 を含む版 ID なので
    「PCD が変わったか」を直接は表さない。実測では同じ environment の中で
    3 か月に 10 回更新されており、版が上がるたびに止めると測定が進まない。
    → 記録して後から切り分けられるようにするのが現時点の最善で、
       **PCD 地図の変更検知そのものは今後の課題** (2026-10-08 ユーザー決定)。
    """

    expect: dict = field(default_factory=dict)   # 期待値。空なら初日の値を採る
    on_change: str = "record"                    # record / stop

    @classmethod
    def from_doc(cls, doc: Optional[dict]) -> "Watch":
        d = dict(doc or {})
        on = str(d.pop("on_change", "record"))
        if on not in ("record", "stop"):
            raise CampaignError(f"watch.on_change は record / stop: {on}")
        return cls(expect={k: v for k, v in d.items() if v is not None}, on_change=on)


@dataclass(frozen=True)
class CampaignConfig:
    """`campaign_<name>.yaml`。**バージョン管理下に置く。**"""

    name: str
    path: Path
    project_id: str
    vehicle_ids: tuple[str, ...]
    days: tuple[str, ...]              # "YYYY-MM-DD" の並び
    map_file: Path
    workspace: Path                    # results/campaigns/<name>/
    bootstrap: Bootstrap
    vehicle_param: Optional[Path] = None
    weather_station: str = "a0371"     # 羽田
    min_free_gb: int = 60
    keep_bags: bool = False
    # 1 回の要求に入れる非圧縮サイズの上限 (本数ではない)。`None` で無制限。
    max_request_bytes: Optional[int] = DEFAULT_MAX_REQUEST_BYTES
    topics: tuple[str, ...] = SF_TOPICS
    # 走行サイト。**webauto の environment_id** で、sfagg の environment_id
    # (LL2 の degenerate_area = トンネル内/外) とは別物。
    webauto_environment_ids: tuple[str, ...] = ()
    watch: Watch = field(default_factory=Watch)
    delta_ms: Optional[float] = None   # P7: 現行値を引き継いで凍結する
    estimator: str = "regress_arc"
    day_window: tuple[str, str] = ("00:00:00", "23:59:59")   # 1 日の検索範囲 (JST)

    # -- 作業ディレクトリ ------------------------------------------------
    @property
    def sections_dir(self) -> Path:
        return self.workspace / "sections"

    @property
    def baseline_dir(self) -> Path:
        return self.workspace / "baseline"

    @property
    def runs_dir(self) -> Path:
        return self.workspace / "runs"

    @property
    def weather_dir(self) -> Path:
        return self.workspace / "weather"

    @property
    def bags_dir(self) -> Path:
        return self.workspace / "bags"

    @property
    def reports_dir(self) -> Path:
        return self.workspace / "reports"

    @property
    def ledger_path(self) -> Path:
        return self.workspace / "ledger" / "sf_ledger.csv"

    @property
    def policy_path(self) -> Path:
        return self.workspace / "policy.yaml"

    @property
    def state_path(self) -> Path:
        return self.workspace / "state.json"

    @property
    def issues_path(self) -> Path:
        return self.workspace / "issues.jsonl"

    @property
    def report_path(self) -> Path:
        return self.workspace / "campaign_report.md"

    @property
    def lock_path(self) -> Path:
        return self.workspace / ".lock"

    def day_dirs(self, day: str) -> dict:
        return {"bags": self.bags_dir / day, "logs": self.workspace / "logs" / day}

    # -- 読み込み --------------------------------------------------------
    @classmethod
    def load(cls, path, workspace: Optional[Path] = None) -> "CampaignConfig":
        import yaml  # noqa: PLC0415

        p = Path(path).expanduser().resolve()
        try:
            doc = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
        except OSError as e:
            raise CampaignError(f"campaign yaml が読めない: {e}") from e
        if not isinstance(doc, dict):
            raise CampaignError(f"campaign yaml の形が読めない: {p}")

        # `url:` が書かれていれば Console の URL から埋める。**yaml の明示値が優先**
        # (URL は出発点で、あとから手で絞り込めるようにするため)。
        if doc.get("url"):
            for k, v in parse_console_url(str(doc["url"])).items():
                doc.setdefault(k, v)

        # 車両は複数書ける (**車両そのままに ID が変わることがある**)。単数も受ける。
        vehicle_ids = tuple(str(v) for v in (
            doc.get("vehicle_ids") or ([doc["vehicle_id"]] if doc.get("vehicle_id")
                                       else [])))
        env_ids = tuple(str(v) for v in (doc.get("webauto_environment_ids") or ()))

        missing = [k for k in ("name", "project_id", "map_file") if not doc.get(k)]
        if not vehicle_ids:
            missing.append("vehicle_ids")
        if missing:
            raise CampaignError(f"campaign yaml に必須項目が無い: {', '.join(missing)}")

        days = expand_days(doc.get("days"), doc.get("date_from"), doc.get("date_to"))
        if not days:
            raise CampaignError(
                "対象日が決まらない。`days:` の一覧か `date_from:` / `date_to:` を書くこと")

        ws = Path(workspace).expanduser() if workspace else (
            Path(doc["workspace"]).expanduser() if doc.get("workspace")
            else p.parent / "results" / "campaigns" / str(doc["name"]))
        win = doc.get("day_window") or {}
        return cls(
            name=str(doc["name"]),
            path=p,
            project_id=str(doc["project_id"]),
            vehicle_ids=vehicle_ids,
            days=days,
            map_file=Path(doc["map_file"]).expanduser(),
            workspace=ws.resolve(),
            bootstrap=Bootstrap.from_doc(doc.get("bootstrap")),
            vehicle_param=(Path(doc["vehicle_param"]).expanduser()
                           if doc.get("vehicle_param") else None),
            weather_station=str(doc.get("weather_station", "a0371")),
            min_free_gb=int(doc.get("min_free_gb", 60)),
            keep_bags=bool(doc.get("keep_bags", False)),
            max_request_bytes=(None if doc.get("max_request_bytes", "") is None
                               else int(doc.get("max_request_bytes")
                                        or DEFAULT_MAX_REQUEST_BYTES)),
            topics=tuple(doc.get("topics") or SF_TOPICS),
            webauto_environment_ids=tuple(env_ids),
            watch=Watch.from_doc(doc.get("watch")),
            delta_ms=(float(doc["delta_ms"]) if doc.get("delta_ms") is not None
                      else None),
            estimator=str(doc.get("estimator", "regress_arc")),
            day_window=(str(win.get("from", "00:00:00")),
                        str(win.get("to", "23:59:59"))),
        )

    def mkdirs(self) -> None:
        for d in (self.workspace, self.sections_dir, self.baseline_dir, self.runs_dir,
                  self.weather_dir, self.bags_dir, self.reports_dir,
                  self.ledger_path.parent, self.workspace / "logs"):
            d.mkdir(parents=True, exist_ok=True)

    # -- 立ち上げの区切り ------------------------------------------------
    @property
    def section_days(self) -> tuple[str, ...]:
        """区間定義に使う先頭 K 日。"""
        return self.days[:max(0, self.bootstrap.section_days)]

    @property
    def measurement_days(self) -> tuple[str, ...]:
        """ベースラインと判定に使える日 (区間を選んだ日を**外した**残り)。

        区間を選んだのと同じ走行をベースラインに使うと選択の偏りが入る
        (計画書 §フェーズ 2)。外すのは日単位。
        """
        return self.days[len(self.section_days):]


def expand_days(days, date_from, date_to) -> tuple[str, ...]:
    """`days:` の一覧、または `date_from` / `date_to` を "YYYY-MM-DD" の並びにする。"""
    if days:
        out = []
        for d in days:
            out.append(_norm_day(d))
        return tuple(dict.fromkeys(out))
    if not (date_from and date_to):
        return ()
    a = dt.date.fromisoformat(_norm_day(date_from))
    b = dt.date.fromisoformat(_norm_day(date_to))
    if b < a:
        raise CampaignError(f"date_to が date_from より前: {a} > {b}")
    return tuple((a + dt.timedelta(days=i)).isoformat()
                 for i in range((b - a).days + 1))


def _norm_day(v) -> str:
    """"20260721" / date / "2026-07-21" を "2026-07-21" にそろえる。"""
    if isinstance(v, dt.date):
        return v.isoformat()
    s = str(v).strip()
    if len(s) == 8 and s.isdigit():
        return f"{s[:4]}-{s[4:6]}-{s[6:]}"
    return dt.date.fromisoformat(s).isoformat()


# ---------------------------------------------------------------------------
# 状態
# ---------------------------------------------------------------------------
OK, FAILED, SKIPPED, PENDING = "ok", "failed", "skipped", "pending"


@dataclass
class CampaignState:
    """`state.json`。`{day: {step: {status, ts, rc, outputs, elapsed_s}}}`。

    **真実は出力ファイルのほうで、これはその記録**。state を消しても各ステップが
    自分の出力を見て skip するので、やり直しにはならない。
    """

    path: Path
    doc: dict = field(default_factory=dict)

    @classmethod
    def load(cls, path) -> "CampaignState":
        p = Path(path)
        if p.exists():
            try:
                doc = json.loads(p.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError) as e:
                raise CampaignError(f"state.json が壊れている: {p} ({e})") from e
            if not isinstance(doc, dict):
                raise CampaignError(f"state.json の形が読めない: {p}")
        else:
            doc = {"schema_version": SCHEMA_VERSION, "days": {}, "phases": {}}
        doc.setdefault("days", {})
        doc.setdefault("phases", {})
        return cls(path=p, doc=doc)

    def save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(self.doc, ensure_ascii=False, indent=1) + "\n",
                       encoding="utf-8")
        tmp.replace(self.path)       # 書きかけの state を残さない

    # -- 日次 ------------------------------------------------------------
    def step(self, day: str, step: str) -> dict:
        return (self.doc["days"].get(day) or {}).get(step) or {}

    def status(self, day: str, step: str) -> str:
        return str(self.step(day, step).get("status") or PENDING)

    def done(self, day: str, step: str) -> bool:
        return self.status(day, step) in (OK, SKIPPED)

    def record(self, day: str, step: str, status: str, rc: int = 0,
               outputs: Optional[Sequence[str]] = None, elapsed_s: float = 0.0,
               note: str = "") -> None:
        self.doc["days"].setdefault(day, {})[step] = {
            "status": status, "rc": int(rc),
            "ts": dt.datetime.now(JST).isoformat(timespec="seconds"),
            "elapsed_s": round(float(elapsed_s), 2),
            "outputs": list(outputs or []),
            **({"note": note} if note else {}),
        }

    def clear(self, day: str, step: Optional[str] = None) -> bool:
        """`--redo` 用。消せたら True。"""
        if day not in self.doc["days"]:
            return False
        if step is None:
            del self.doc["days"][day]
            return True
        return self.doc["days"][day].pop(step, None) is not None

    # -- 立ち上げ段 ------------------------------------------------------
    def phase(self, name: str) -> dict:
        return self.doc["phases"].get(name) or {}

    def phase_done(self, name: str) -> bool:
        return str(self.phase(name).get("status") or PENDING) in (OK, SKIPPED)

    def record_phase(self, name: str, status: str, **kw) -> None:
        self.doc["phases"][name] = {
            "status": status,
            "ts": dt.datetime.now(JST).isoformat(timespec="seconds"), **kw}


# ---------------------------------------------------------------------------
# issues
# ---------------------------------------------------------------------------
class IssueLog:
    """`issues.jsonl`。**課題出しがこのキャンペーンの目的**なので、
    異常はすべて構造化して残す (計画書 §再開と無人運転)。"""

    def __init__(self, path, dry_run: bool = False) -> None:
        self.path = Path(path)
        self.dry_run = dry_run
        self.buffer: list[dict] = []

    def add(self, day: str, step: str, kind: str, detail: str, **extra) -> dict:
        if kind not in ISSUE_KINDS:
            # 知らない kind を黙って受けると `--status` の集計表から漏れる。
            raise CampaignError(f"未知の issue kind: {kind} (ISSUE_KINDS に足すこと)")
        rec = {"ts": dt.datetime.now(JST).isoformat(timespec="seconds"),
               "day": day, "step": step, "kind": kind, "detail": detail, **extra}
        self.buffer.append(rec)
        if not self.dry_run:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        return rec

    def read(self) -> list[dict]:
        if not self.path.exists():
            return list(self.buffer)
        out = []
        for line in self.path.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                continue
        return out

    def histogram(self) -> dict:
        h: dict = {}
        for r in self.read():
            h[str(r.get("kind"))] = h.get(str(r.get("kind")), 0) + 1
        return dict(sorted(h.items(), key=lambda kv: -kv[1]))


# ---------------------------------------------------------------------------
# コマンド実行
# ---------------------------------------------------------------------------
@dataclass
class CommandResult:
    argv: list[str]
    rc: int
    stdout: str
    stderr: str
    elapsed_s: float
    log_path: Optional[Path] = None

    @property
    def ok(self) -> bool:
        return self.rc == 0


class Runner:
    """subprocess の薄い包み。`--dry-run` では**実行せずに argv を記録する**。"""

    def __init__(self, dry_run: bool = False, verbose: bool = True,
                 timeout_s: Optional[float] = None) -> None:
        self.dry_run = dry_run
        self.verbose = verbose
        self.timeout_s = timeout_s
        self.planned: list[list[str]] = []

    def run(self, argv: Sequence[str], log_path: Optional[Path] = None,
            cwd: Optional[Path] = None, timeout_s: Optional[float] = None
            ) -> CommandResult:
        argv = [str(a) for a in argv]
        self.planned.append(argv)
        if self.verbose:
            print(f"    $ {' '.join(shlex.quote(a) for a in argv)}")
        if self.dry_run:
            return CommandResult(argv, 0, "", "", 0.0, None)
        t0 = time.time()
        try:
            p = subprocess.run(argv, capture_output=True, text=True, cwd=cwd,
                               timeout=timeout_s or self.timeout_s)
            rc, out, err = p.returncode, p.stdout, p.stderr
        except subprocess.TimeoutExpired as e:
            rc, out, err = 124, (e.stdout or ""), (e.stderr or "") + "\n(timeout)"
        except OSError as e:
            rc, out, err = 127, "", str(e)
        el = time.time() - t0
        if log_path is not None:
            log_path.parent.mkdir(parents=True, exist_ok=True)
            log_path.write_text(
                f"$ {' '.join(shlex.quote(a) for a in argv)}\n"
                f"# rc={rc}  elapsed={el:.1f}s\n\n{out}\n--- stderr ---\n{err}\n",
                encoding="utf-8")
        return CommandResult(argv, rc, out, err, el, log_path)


def free_gb(path) -> Optional[float]:
    """空き容量 [GB]。読めなければ None (読めないことを理由に止めない)。"""
    try:
        st = os.statvfs(str(path))
    except OSError:
        return None
    return st.f_bavail * st.f_frsize / 1e9


# ---------------------------------------------------------------------------
# Mobility Observer の URL から検索条件を取る
# ---------------------------------------------------------------------------
def parse_console_url(url: str) -> dict:
    """Console の URL -> `{project_id, vehicle_ids, webauto_environment_ids,
    date_from, date_to}`。

    実例:

        https://console.mob.tier4.jp/projects/x2_dev/rosbag?...
          &from_ts=1774969200&to_ts=1791414451
          &query=project_id:(x2_dev)
                 vehicle_id:(e14508f0-...,383ab402-...)
                 environment_id:(ce963c1f-...)

    **`urllib.parse` で正しくデコードしてから分解する。** 既存の
    `rosbag_download_filter_merge.sh` は生の URL に
    `vehicle_id%3A%28([^%)]+)%29` を当てており、除外文字に `%` を含むため
    **`%2C` 区切りの 2 つ目以降の vehicle_id を黙って捨てる**。上の URL を
    あちらに渡すと `383ab402-…` のデータが落ちる (エラーにはならない)。
    """
    import re  # noqa: PLC0415
    import urllib.parse  # noqa: PLC0415

    u = urllib.parse.urlparse(str(url))
    q = urllib.parse.parse_qs(u.query)
    out: dict = {}

    m = re.search(r"/projects/([^/]+)", u.path)
    if m:
        out["project_id"] = m.group(1)

    query = urllib.parse.unquote_plus(q.get("query", [""])[0])
    for key, dest in (("project_id", None),
                      ("vehicle_id", "vehicle_ids"),
                      ("environment_id", "webauto_environment_ids")):
        m = re.search(rf"\b{key}:\(([^)]*)\)", query)
        if not m:
            continue
        vals = [v.strip() for v in m.group(1).split(",") if v.strip()]
        if dest:
            out[dest] = vals
        elif vals:
            out.setdefault("project_id", vals[0])

    for src, dest in (("from_ts", "date_from"), ("to_ts", "date_to")):
        if src in q:
            try:
                ts = int(q[src][0])
            except (TypeError, ValueError):
                continue
            out[dest] = dt.datetime.fromtimestamp(ts, JST).date().isoformat()
    return out


# ---------------------------------------------------------------------------
# webauto の段取り (実行はしない。argv を組むだけ)
# ---------------------------------------------------------------------------
def search_argv(cfg: CampaignConfig, day: str, page_token: str = "",
                bbox: Optional[Sequence[float]] = None,
                page_size: int = 100, pad_min: int = 0) -> list[str]:
    """`webauto data log-file search` の argv。

    JSON で受けるのは、テキスト出力を剥がすのが脆いのと、`next_page_token` が
    要るため (1 日は数百本になるので `--page-size` で黙って切れる)。
    """
    argv = [
        "webauto", "data", "log-file", "search", "--output", "json",
        "--project-id", cfg.project_id, "--file-types", "rosbag",
        "--page-size", str(page_size),
        # **車両は複数渡せる** (ID が変わっても同じ車両として追う)。
        "--vehicle-ids", ",".join(cfg.vehicle_ids),
        "--datetime-from", _shift(day, cfg.day_window[0], -pad_min),
        "--datetime-to", _shift(day, cfg.day_window[1], +pad_min),
    ]
    # 走行サイトで絞る。**地図バージョンでは絞れない** (サーバにその
    # オプションが無く、`area_map_version_id` はレスポンスにしか出ない)
    # ので、地図は `filter_by_map_version()` でクライアント側で弾く。
    if cfg.webauto_environment_ids:
        argv += ["--environment-ids", ",".join(cfg.webauto_environment_ids)]
    if bbox:
        argv += ["--geo-bbox", ",".join(f"{v:.6f}" for v in bbox)]
    if page_token:
        argv += ["--page-token", page_token]
    return argv


def _shift(day: str, hhmmss: str, minutes: int) -> str:
    """`day` の `hhmmss` を `minutes` 分ずらした ISO8601 (JST)。"""
    t = dt.datetime.fromisoformat(f"{day}T{hhmmss}") + dt.timedelta(minutes=minutes)
    return t.strftime("%Y-%m-%dT%H:%M:%S+09:00")


def pull_argv(cfg: CampaignConfig, log_file_ids: Sequence[str], target_dir: Path
              ) -> list[str]:
    """`webauto data log-file pull-filtered-rosbag` の argv。

    1 回の要求は**展開後 80 GB 以下**で、同じ Project / Environment / Vehicle に
    限られる。本数の上限は `cfg.splits_per_request` が持つ。
    """
    return [
        "webauto", "data", "log-file", "pull-filtered-rosbag",
        "--project-id", cfg.project_id,
        "--log-file-ids", ",".join(log_file_ids),
        "--topics", ",".join(cfg.topics),
        "--target-dir", str(target_dir),
    ]


def parse_search_json(text: str) -> tuple[list[dict], str]:
    """`log-file search --output json` -> (エントリ, next_page_token)。

    スキーマが変わったら**黙ってゼロ件にせず例外にする** (既存の
    `rosbag_download_filter_merge.sh` が踏んだ轍)。
    """
    try:
        doc = json.loads(text)
    except json.JSONDecodeError as e:
        raise CampaignError(f"log-file search の JSON が読めない: {e}") from e
    if not isinstance(doc, dict) or "log_files" not in doc:
        keys = ", ".join(sorted(doc)) if isinstance(doc, dict) else type(doc).__name__
        raise CampaignError(
            f"log-file search の JSON の形が違う (top-level: {keys})。"
            "webauto の版が変わった可能性がある")
    out = []
    for r in doc.get("log_files") or []:
        if not isinstance(r, dict):
            continue
        name = r.get("log_file_name") or r.get("file_name") or ""
        fid = r.get("id") or ""
        if not (name and fid):
            continue
        out.append({
            "id": str(fid),
            "name": str(name),
            "start_timestamp": r.get("start_timestamp"),
            "end_timestamp": r.get("end_timestamp"),
            # 1 回の要求に入れられる量を測る素 (本数ではなくこれで切る)。
            "uncompressed_file_size": int(r.get("uncompressed_file_size") or 0),
            "file_size": int(r.get("file_size") or 0),
            "vehicle_id": r.get("vehicle_id"),
            "catalog_id": r.get("catalog_id"),
            "area_map_id": r.get("area_map_id"),
            "environment_id": r.get("environment_id"),
            # 版の 3 項目。設計 §6.4 (b)「取得日ごとに地図版・Autoware 版・
            # 最終キャリブ日を残す」をこれで自動的に満たす。
            "autoware_version": r.get("autoware_version"),
            "area_map_version_id": r.get("area_map_version_id"),
            "firmware_release_id": r.get("firmware_release_id"),
            "reference_lat_lon": r.get("reference_lat_lon"),
        })
    return out, str(doc.get("next_page_token") or "")


def split_index(name: str) -> Optional[int]:
    """`..._p0900_7.mcap` -> 7。分からなければ None。"""
    stem = name.rsplit("/", 1)[-1]
    for suffix in (".mcap", ".db3", ".zst"):
        if stem.endswith(suffix):
            stem = stem[: -len(suffix)]
    tail = stem.rsplit("_", 1)[-1]
    return int(tail) if tail.isdigit() else None


# ---------------------------------------------------------------------------
# 走行 (録画セッション) — ダウンロードの単位
# ---------------------------------------------------------------------------
# webauto の log-file は 60 s ごとの分割で、名前は
#   `<vehicle-id>_<YYYY-MM-DD-HH-MM-SS>_p0900_<split index>.mcap`
# **最後のアンダースコアより前が録画セッション (1 走行) の識別子**で、同じ走行の
# 全分割で共通。既存の `rosbag_download_filter_merge.sh` (`build_session_index()`)
# と同じ規則にしてある (規則を 2 つ持たない)。
#
# なぜ走行単位でなければならないか — 一律に N 本ずつ切ると:
#   (a) 1 走行が複数ファイルに分裂し、区間の通過がファイル境界で消える
#       (07-30 で実際に踏んだ。入口と出口が別ファイルに分かれると、
#        どちらでも「入口から出口まで連続した pose」が揃わない)
#   (b) **別々の走行が 1 ファイルに結合される**。時間的に飛んだ mcap ができる
#   (c) run_id が走行開始時刻にならない (Phase B/C/D の ID とずれる)


def session_key(log_file_name: str) -> str:
    """log-file 名 -> 録画セッションの識別子。`name.rsplit("_", 1)[0]`。"""
    return str(log_file_name).rsplit("/", 1)[-1].rsplit("_", 1)[0]


_SESSION_TS_RE = r"(\d{4})-(\d{2})-(\d{2})-(\d{2})-(\d{2})-(\d{2})"


def session_start(key: str) -> Optional[dt.datetime]:
    """session key から録画開始時刻を読む。**run_id の唯一の出どころ。**"""
    import re  # noqa: PLC0415

    m = re.search(_SESSION_TS_RE, str(key))
    return dt.datetime(*(int(x) for x in m.groups())) if m else None


@dataclass(frozen=True)
class Session:
    """1 走行ぶんの log-file。`entries` は split_index 昇順。"""

    key: str
    start: Optional[dt.datetime]
    entries: tuple[dict, ...]

    @property
    def run_id(self) -> str:
        """`MMDD_hhmmss` (Phase B/C/D と同じ規則)。"""
        if self.start is not None:
            return run_id_from_time(self.start)
        import re  # noqa: PLC0415
        return re.sub(r"[^0-9A-Za-z_.-]", "_", self.key)[-32:]

    @property
    def indices(self) -> tuple[int, ...]:
        return tuple(i for i in (split_index(e["name"]) for e in self.entries)
                     if i is not None)

    @property
    def total_bytes(self) -> int:
        return sum(int(e.get("uncompressed_file_size") or 0) for e in self.entries)

    def __len__(self) -> int:
        return len(self.entries)


def group_log_files(entries: Sequence[dict]) -> list[Session]:
    """`log-file search` の結果を走行ごとにまとめる。

    走行内は **split_index 昇順** (名前の辞書順だと `p0900_10` が `p0900_2` の
    前に来る)。走行間は `(start, key)` 順。
    """
    buckets: dict[str, list[dict]] = {}
    for e in entries:
        buckets.setdefault(session_key(e.get("name", "")), []).append(e)
    out = []
    for key, rows in buckets.items():
        rows.sort(key=lambda r: (split_index(r["name"]) if split_index(r["name"])
                                 is not None else -1, r["name"]))
        out.append(Session(key=key, start=session_start(key), entries=tuple(rows)))
    out.sort(key=lambda s: (s.start or dt.datetime.max, s.key))
    return out


def session_requests(session: Session, hit_ids: Optional[Iterable[str]] = None, *,
                     pad: int = 1, max_bytes: Optional[int] = DEFAULT_MAX_REQUEST_BYTES,
                     fill_holes: int = 2) -> list[list[str]]:
    """1 走行を `pull-filtered-rosbag` の要求 (log_file_id の列) に割る。

    * `hit_ids` が `None` ならその走行の全分割。bbox で絞った日は当たった分割の
      **前後 `pad` 本**も採る (窓が分割の境界をまたぐ場合に備える)。範囲は
      **その走行の中にクリップ**される (別の走行の分割を拾わない)。
    * `fill_holes` 本以下の穴は埋める。飛び飛びの分割を 1 本に結合すると時間の
      ギャップができ、Stage 1 が偽の窓を作りうるため (下の注記)。
    * 切る基準は **`uncompressed_file_size` の合計**。本数ではない ——
      サーバの上限は 80 GiB で、1 分割は平均 11.6 GB・走行あたり中央値 9 分割
      なので、本数で切ると超えるか余らせる。

    **結合後の時間ギャップについて**: `sfagg.sections.gated_blocks()` は塊を
    pose 配列の **インデックス差**で切っており時刻差では切らないので、ギャップは
    素通りして `coverage ≈ 1.0` の偽窓ができうる。`max_pose_gap_s = 0.5 s` が
    P2 で落とすので**誤った x̂ は台帳に載らない**が、Stage 1 は最長の塊 1 本しか
    採らないため**本物の通過が偽窓に置き換わって消える**。`fill_holes` はその
    発生を減らすための緩和で、根治 (`max_block_gap_s`) は別実装 #14。
    """
    if pad < 0:
        raise CampaignError(f"pad は 0 以上: {pad}")
    by_index = {}
    for e in session.entries:
        i = split_index(e["name"])
        if i is not None:
            by_index[i] = e
    if not by_index:
        return [[e["id"] for e in session.entries]] if session.entries else []

    known = sorted(by_index)
    if hit_ids is None:
        want = set(known)
    else:
        hits = set(hit_ids)
        want = set()
        lo, hi = known[0], known[-1]
        for i, e in by_index.items():
            if e["id"] in hits:
                # **その走行の index 範囲でクリップ**する。
                want.update(j for j in range(i - pad, i + pad + 1) if lo <= j <= hi)
        want &= set(known)
        if not want:
            return []
        # 小さい穴を埋める (ギャップを減らす)。
        if fill_holes > 0:
            ordered = sorted(want)
            for a, b in zip(ordered, ordered[1:]):
                if 1 < b - a <= fill_holes + 1:
                    want.update(j for j in range(a + 1, b) if j in by_index)

    picked = [by_index[i] for i in sorted(want)]
    if max_bytes is None:
        return [[e["id"] for e in picked]]

    out: list[list[str]] = []
    cur: list[str] = []
    cur_bytes = 0
    for e in picked:
        n = int(e.get("uncompressed_file_size") or 0)
        if cur and cur_bytes + n > max_bytes:
            out.append(cur)
            cur, cur_bytes = [], 0
        cur.append(e["id"])
        cur_bytes += n
    if cur:
        out.append(cur)
    return out


def oversize_entries(session: Session, max_bytes: Optional[int]) -> list[dict]:
    """単独で上限を超える分割。要求に入れた時点で必ず失敗するので先に名指しする。"""
    if max_bytes is None:
        return []
    return [e for e in session.entries
            if int(e.get("uncompressed_file_size") or 0) > max_bytes]


def session_integrity(session: Session, window_from: Optional[dt.datetime] = None,
                      window_to: Optional[dt.datetime] = None) -> dict:
    """走行の分割の欠けを見る。**入力は bbox をかけていない 1 日分の検索結果**。

    欠けには 2 種類あり、見る対象で区別する:

    | 見る対象 | 穴の意味 |
    |---|---|
    | ダウンロードした分割 | bbox で意図的に間引いた結果。**正常** |
    | **bbox 無しの検索結果**の index 列 | サーバ側の取りこぼし。**異常** |

    先頭の欠け (`first > 0`) は、録画開始が検索窓より前なら日またぎ (正常)、
    そうでなければ異常。**末尾の欠けは原理的に区別できない** (録画長が
    分からない) ので、判定を主張せず `last` と本数だけ残す。
    """
    idx = session.indices
    if not idx:
        return {"first": None, "last": None, "count": 0, "holes": [],
                "clipped_head": False, "clipped_tail": None}
    first, last = idx[0], idx[-1]
    holes = sorted(set(range(first, last + 1)) - set(idx))
    clipped_head = False
    if first > 0:
        # 録画開始が窓より前なら、先頭が切れているのは正常。
        clipped_head = bool(window_from and session.start
                            and session.start < window_from)
    clipped_tail = None          # 判定できない
    if window_to is not None and session.entries:
        last_start = _parse_ts(session.entries[-1].get("start_timestamp"))
        if last_start is not None:
            clipped_tail = (window_to - last_start).total_seconds() <= 60.0
    return {"first": first, "last": last, "count": len(idx), "holes": holes,
            "clipped_head": clipped_head, "clipped_tail": clipped_tail,
            "head_missing": bool(first > 0 and not clipped_head)}


def _parse_ts(v) -> Optional[dt.datetime]:
    """ISO8601 (`2026-07-30T07:15:40.237Z`、小数桁は不定) -> naive JST。"""
    if not v:
        return None
    import re  # noqa: PLC0415

    s = str(v).replace("Z", "+00:00")
    s = re.sub(r"\.(\d{1,6})\d*(?=[+-])",
               lambda m: "." + m.group(1).ljust(6, "0"), s)
    try:
        return dt.datetime.fromisoformat(s).astimezone(JST).replace(tzinfo=None)
    except ValueError:
        return None


def run_dirs_in_day(day_dir) -> list[tuple[str, list[Path]]]:
    """`bags/<day>/<run_id>/**/*.mcap` を走行ごとに集める。

    `pull-filtered-rosbag` の出力は `$target_dir/$filtered_rosbag_id/{file_name}`
    で **UUID のサブディレクトリが 1 段挟まる**ので再帰で探す。
    `sfagg.bagio` の `_files_in_bag_dir()` は非再帰なので、**走行ディレクトリを
    そのまま `--bag` に渡すことはできない** (ファイルを列挙して渡すこと)。

    ファイルは**時刻順**に並べる。UUID 順に渡すと `bagio._merge()` が
    stamp の逆転を数えて `n_reordered` が数万件になり、QoS 異常の指標として
    読めなくなる。
    """
    d = Path(day_dir)
    if not d.is_dir():
        return []
    out = []
    for run_dir in sorted(x for x in d.iterdir() if x.is_dir()):
        files = sorted(run_dir.rglob("*.mcap")) + sorted(run_dir.rglob("*.db3"))
        if not files:
            continue
        files.sort(key=lambda p: (bag_time_span(p)[0] or dt.datetime.max, p.name))
        out.append((run_dir.name, files))
    return out


# ---------------------------------------------------------------------------
# 期間を通じた同一性 (実装 #13b)
# ---------------------------------------------------------------------------
def identity_of(entries: Sequence[dict]) -> dict:
    """その日の検索結果から、監視する項目の**値の集合**を取る。

    `firmware_release_id` は含めない (日ごとに変わるので監視にならない)。
    """
    out: dict = {}
    for k in WATCH_KEYS:
        out[k] = sorted({str(e[k]) for e in entries if e.get(k)})
    # 記録だけする項目。
    out["firmware_release_id"] = sorted(
        {str(e["firmware_release_id"]) for e in entries if e.get("firmware_release_id")})
    return out


def compare_identity(base: Mapping, today: Mapping) -> list[str]:
    """基準と比べて変わった項目を人が読める形で返す。**空なら変化なし。**"""
    out = []
    for k in WATCH_KEYS:
        a = set(base.get(k) or [])
        b = set(today.get(k) or [])
        if not b or a == b:
            continue
        added = sorted(b - a)
        if added:
            out.append(f"{k}: {sorted(a)} に無い値が出た -> {added}")
    return out


def filter_by_map_version(entries: Sequence[dict], want: Optional[str]
                          ) -> tuple[list[dict], list[dict]]:
    """地図版で絞る。`(採る, 落とす)`。

    **サーバ側に地図版の絞り込みが無い** (`--environment-ids` は走行サイトで
    あって地図版ではなく、`area_map_version_id` はレスポンスにしか出ない) ので、
    ここが唯一の防波堤。実測では同じ environment の中で 3 か月に 10 版あり、
    **1 日の中で 2 版が混ざる日もある** (08-04 / 09-16 / 09-24 / 09-25) ため、
    日単位ではなく **log-file 単位**で判定する。
    """
    if not want:
        return list(entries), []
    keep, drop = [], []
    for e in entries:
        (keep if str(e.get("area_map_version_id") or "") == str(want) else drop).append(e)
    return keep, drop


# ---------------------------------------------------------------------------
# 区間の bbox (ダウンロードの絞り込み用)
# ---------------------------------------------------------------------------
def sections_bbox(sections_yaml, margin_deg: float = 0.0005
                  ) -> Optional[tuple[float, float, float, float]]:
    """sections.yaml の区間を囲む緯度経度の箱 `(left, bottom, right, top)`。

    `log-file search --geo-bbox` に渡す。区間の座標が MGRS / map 座標系のときは
    緯度経度が引けないので None を返す (そのときは 1 日分すべてを取る)。
    """
    import yaml  # noqa: PLC0415

    p = Path(sections_yaml).expanduser()
    if not p.exists():
        return None
    doc = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    lats: list[float] = []
    lons: list[float] = []
    for sec in doc.get("sections") or []:
        for key in ("lat_lon", "latlon", "geo"):
            for pt in (sec.get(key) or []):
                if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                    lats.append(float(pt[0]))
                    lons.append(float(pt[1]))
    if not lats:
        return None
    return (min(lons) - margin_deg, min(lats) - margin_deg,
            max(lons) + margin_deg, max(lats) + margin_deg)


# ---------------------------------------------------------------------------
# 走行 ID と群
# ---------------------------------------------------------------------------
_TS_RE = r"(\d{4})-(\d{2})-(\d{2})-(\d{2})-(\d{2})-(\d{2})"


def bag_time_span(path) -> tuple[Optional[dt.datetime], Optional[dt.datetime]]:
    """bag のファイル名から `(開始, 終了)` を読む。分からなければ `(None, None)`。

    `pull-filtered-rosbag` の出力は
    `filtered_<vehicle>_<開始>_<終了>_p0900_0.mcap` でタイムスタンプが 2 つ、
    車両の生 bag は `<vehicle>_<開始>_p0900_N.mcap` で 1 つ。
    """
    import re  # noqa: PLC0415

    found = re.findall(_TS_RE, Path(path).name)
    if not found:
        return None, None
    def to_dt(g):
        return dt.datetime(*(int(x) for x in g))
    a = to_dt(found[0])
    b = to_dt(found[1]) if len(found) > 1 else None
    return a, b


def run_id_from_time(when: dt.datetime) -> str:
    """`MMDD_hhmmss` (Phase B と同じ規則)。"""
    return when.strftime("%m%d_%H%M%S")


def run_id_from_bag(path) -> str:
    """bag のファイル名から `MMDD_hhmmss` を作る (Phase B と同じ規則)。

    `filtered_<vehicle>_2026-07-30-16-06-40_2026-07-30-16-13-40_p0900_0.mcap`
    -> `0730_160640`
    """
    stem = Path(path).name
    import re  # noqa: PLC0415

    m = re.search(r"(\d{4})-(\d{2})-(\d{2})-(\d{2})-(\d{2})-(\d{2})", stem)
    if m:
        _, mo, da, hh, mm, ss = m.groups()
        return f"{mo}{da}_{hh}{mm}{ss}"
    m = re.search(r"(\d{8})[_-](\d{6})", stem)
    if m:
        return f"{m.group(1)[4:]}_{m.group(2)}"
    return Path(path).stem


def group_of_run(passes_csv, groups: dict) -> list[str]:
    """passes.csv を見て、通過のあった群を返す (`phase_b_process_replay_list.sh` と同規則)。

    `groups` は `{群名: [section_id, ...]}`。1 走行が複数の群に入ることはあるが、
    実運用では方向で分かれるのでたいてい 1 つ。
    """
    import csv  # noqa: PLC0415

    p = Path(passes_csv)
    if not p.exists():
        return []
    found: set[str] = set()
    with p.open(encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            if str(row.get("found")).lower() in ("true", "1"):
                found.add(str(row.get("section_id")))
    return [g for g, ids in sorted(groups.items()) if found & set(ids)]


def sections_of(sections_yaml) -> list[str]:
    import yaml  # noqa: PLC0415

    doc = yaml.safe_load(Path(sections_yaml).read_text(encoding="utf-8")) or {}
    return [str(s.get("section_id")) for s in (doc.get("sections") or [])
            if s.get("section_id")]


def discover_groups(workspace_sections: Path) -> dict:
    """`sections/sections_<group>.yaml` から `{群名: [section_id, ...]}`。"""
    out: dict = {}
    for p in sorted(Path(workspace_sections).glob("sections_*.yaml")):
        name = p.stem[len("sections_"):]
        if not name:
            continue
        try:
            ids = sections_of(p)
        except (OSError, ValueError):
            continue
        if ids:
            out[name] = ids
    return out


# ---------------------------------------------------------------------------
# ベースラインの立ち上げ条件
# ---------------------------------------------------------------------------
def baseline_ready(runs: Sequence[dict], n_base: int, min_days: int) -> tuple[bool, str]:
    """乾いた走行が `n_base` 本以上かつ別日 `min_days` 日以上そろったか。

    `runs` は `{run_id, day, verdict, p2}` の並び。判定は計画書 §フェーズ 2 そのまま。
    """
    usable = [r for r in runs
              if r.get("p2", True) and str(r.get("verdict", "乾")) in ("乾", "要注意")]
    days = {str(r.get("day")) for r in usable}
    ok = len(usable) >= n_base and len(days) >= min_days
    return ok, (f"乾いた走行 {len(usable)} / {n_base} 本、"
                f"別日 {len(days)} / {min_days} 日")


def select_days(all_days: Sequence[str], only: Optional[Sequence[str]] = None,
                until: Optional[str] = None) -> list[str]:
    """`--days` / `--until` を当てた対象日。`--days` は glob も受ける。"""
    days = list(all_days)
    if only:
        picked: list[str] = []
        for spec in only:
            s = str(spec)
            if any(c in s for c in "*?["):
                picked += [d for d in days if fnmatch.fnmatch(d, s)]
            else:
                d = _norm_day(s)
                if d not in days:
                    raise CampaignError(f"--days の {s} はキャンペーンの対象日に無い")
                picked.append(d)
        days = [d for d in days if d in set(picked)]
    if until:
        u = _norm_day(until)
        days = [d for d in days if d <= u]
    return days


def steps_from(step: Optional[str]) -> list[str]:
    """`--from-step` 以降のステップ。"""
    if not step:
        return list(DAY_STEPS)
    if step not in DAY_STEPS:
        raise CampaignError(
            f"--from-step が不正: {step} (使えるのは {', '.join(DAY_STEPS)})")
    return list(DAY_STEPS[DAY_STEPS.index(step):])


def parse_redo(spec: str) -> tuple[str, Optional[str]]:
    """`--redo DAY:STEP` / `--redo DAY` -> `(day, step|None)`。"""
    s = str(spec)
    day, _, step = s.partition(":")
    day = _norm_day(day)
    if step and step not in DAY_STEPS and step not in SETUP_PHASES:
        raise CampaignError(f"--redo のステップが不正: {step}")
    return day, (step or None)
