#!/usr/bin/env python3
"""数カ月キャンペーンの日次自動処理を無人で回す (実装 #13)。

設計: docs/localization/campaign/campaign_automation_plan.md

    campaign_<name>.yaml
        │
     [sections]  先頭 K 日で Stage A/B を回して区間を決める (1 回だけ)
     [baseline]  K 日を**外した**走行で σ̂ のベースラインを凍結する (群ごとに 1 回)
        │
     1 日ずつ: weather → download → extract → aggregate → road
                       → sigma → decide → report → cleanup
        │
    results/campaigns/<name>/{sections,baseline,runs,ledger,reports,
                              state.json,issues.jsonl,campaign_report.md}

**新しい計算はしない。** 各段は既存の CLI を subprocess で呼ぶだけで、観測量も
判定式も Phase A-D で検証したものがそのまま動く。目的は実車で自動起動させる運用を
見据えた**動作検証と課題出し**で、異常はすべて `issues.jsonl` に構造化して残る。

**判定は dry-run 固定。** `sf_decide.py --apply` は持たせていない (計画書 §日次処理 6)。
`proposed` が出たら提案を保存するだけで、適用はしない。

使い方:
    sf_campaign.py --config campaign_odaiba.yaml --dry-run      # 計画を出す
    sf_campaign.py --config campaign_odaiba.yaml                # 通す
    sf_campaign.py --config campaign_odaiba.yaml --days 2026-10-01 --from-step extract
    sf_campaign.py --config campaign_odaiba.yaml --redo 2026-10-01:decide
    sf_campaign.py --config campaign_odaiba.yaml --status       # 進捗と課題の集計

終了コード: 0 = 全部通った / 1 = 失敗した日がある / 2 = 設定が読めない・段取りが組めない
"""

from __future__ import annotations

import argparse
import concurrent.futures as cf
import csv
import datetime as dt
import json
import shutil
import signal
import sys
import time
from dataclasses import replace
from pathlib import Path
from typing import Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import campaign as camp  # noqa: E402
from sfagg import decide as sfdecide  # noqa: E402  (n_base: auto の日内 σ̂)
from sfagg import mapdigest  # noqa: E402  (PCD ダイジェストの登録状況チェック)
from sfagg import sections as sfsec  # noqa: E402  (区間の geometry_sha256)
from sfagg import stats  # noqa: E402  (n_base_for_target)

HERE = Path(__file__).resolve().parent


# ---------------------------------------------------------------------------
# 終了シグナル
# ---------------------------------------------------------------------------
def install_signal_handlers() -> None:
    """SIGTERM / SIGINT を `KeyboardInterrupt` に寄せる。

    無人で回す (cron / systemd / タイムアウト) と SIGTERM で止められる。
    既定のハンドラはプロセスを即終了させるので `finally` が走らず、
    **lock ファイルが残り、state.json も書かれない**。寄せておけば
    「中断されたが、済んだところまでは state に残っていて再開できる」になる。
    """
    def handler(signum, _frame):
        raise KeyboardInterrupt(f"signal {signum}")

    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            signal.signal(sig, handler)
        except (ValueError, OSError):
            pass        # メインスレッド以外では設定できない。致命ではない


# ---------------------------------------------------------------------------
# 二重起動の防止
# ---------------------------------------------------------------------------
class Lock:
    """`flock` で二重起動を防ぐ。無人で cron から回す前提なので必須。"""

    def __init__(self, path: Path, enabled: bool = True) -> None:
        self.path = path
        self.enabled = enabled
        self._fh = None

    def __enter__(self) -> "Lock":
        if not self.enabled:
            return self
        import fcntl  # noqa: PLC0415

        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = self.path.open("w")
        try:
            fcntl.flock(self._fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self._fh.close()
            raise camp.CampaignError(
                f"同じキャンペーンが既に動いている (lock: {self.path})") from None
        self._fh.write(f"{time.time()}\n")
        self._fh.flush()
        return self

    def __exit__(self, *exc) -> None:
        if self._fh is not None:
            self._fh.close()
            self.path.unlink(missing_ok=True)


# ---------------------------------------------------------------------------
# 本体
# ---------------------------------------------------------------------------
class Campaign:
    def __init__(self, cfg: camp.CampaignConfig, runner: camp.Runner,
                 state: camp.CampaignState, issues: camp.IssueLog,
                 stop_on_fail: bool = False, slow_step_s: float = 1800.0,
                 forced: Optional[set] = None, no_bbox: bool = False) -> None:
        self.cfg = cfg
        self.run = runner
        self.state = state
        self.issues = issues
        self.stop_on_fail = stop_on_fail
        self.slow_step_s = slow_step_s
        # `--redo` で名指しされた (day, step)。**出力があっても作り直す。**
        # state を消すだけだと、各段の「出力があれば skip」で何も起きない
        # (やり直しを頼んだのに黙って skip されるのが一番たちが悪い)。
        self.forced: set = set(forced or ())
        # 区間 bbox での絞り込みを止める。δ の測り直しなど、**走行まるごと**が
        # 要る処理のために 1 日を取り直すときに使う (bbox で絞ると区間の周りの
        # 分割しか落ちないので、走行全体を使う lag が回せない)。
        self.no_bbox: bool = no_bbox
        self.groups: dict = camp.discover_groups(cfg.sections_dir)

    def _forced(self, day: str, step: str) -> bool:
        return (day, step) in self.forced or (day, None) in self.forced

    # -- 小道具 ----------------------------------------------------------
    def log_path(self, day: str, step: str) -> Path:
        return self.cfg.workspace / "logs" / day / f"{step}.log"

    def _record(self, day: str, step: str, status: str, rc: int = 0,
                outputs: Sequence[str] = (), elapsed: float = 0.0,
                note: str = "") -> None:
        self.state.record(day, step, status, rc=rc, outputs=outputs,
                          elapsed_s=elapsed, note=note)
        if not self.run.dry_run:
            self.state.save()
        if elapsed > self.slow_step_s:
            self.issues.add(day, step, "slow_step",
                            f"{step} に {elapsed / 60:.0f} 分かかった", elapsed_s=elapsed)

    def _check_disk(self, day: str, step: str) -> bool:
        have = camp.free_gb(self.cfg.workspace)
        if have is None:
            return True
        if have < self.cfg.min_free_gb:
            self.issues.add(day, step, "disk_low",
                            f"空き {have:.0f} GB < 要求 {self.cfg.min_free_gb} GB",
                            free_gb=round(have, 1))
            return False
        return True

    def _py(self, script: str, *args) -> list[str]:
        return [sys.executable, str(HERE / script), *[str(a) for a in args]]

    # ==================================================================
    # 立ち上げ 0 — δ の実測
    # ==================================================================
    def delta_json(self) -> Path:
        return self.cfg.sections_dir / "delta.json"

    def measured_delta(self) -> Optional[dict]:
        """実測した δ。無ければ None。"""
        f = self.delta_json()
        if not f.exists():
            return None
        try:
            return json.loads(f.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None

    def phase_delta(self) -> bool:
        """δ を **区間定義の前に、K 日ぶんの走行から** 測る (計画書 P7 の解除)。

        **なぜここか。** δ は `sections.yaml` の `meta.aggregation.delta_ms` に
        しか置き場所が無く (`AggregationParams` は `FATAL_KEYS` の `aggregation`)、
        そこに書けるのは Stage B の出力を作る段だけ。一方 δ の測定は区間に依存
        しない (走行まるごとのヨー増分・弧長・車輪速を使う) ので、**K 日の bag が
        揃った時点で測れる**。したがって「bag を取る -> δ を測る -> 区間を決める」
        の順になる。必要なトピック (pose / velocity_status / imu_data) は
        `SF_TOPICS` の 9 本に全部入っているので、追加の収録は要らない。

        **2 日目以降は測らない。** `delta.json` があれば skip する (出力が真実、
        という既存の方針)。測り直しは `--redo delta` の手動トリガだけ。
        車両が変わっても自動では測り直さず、`delta_stale` を出すに留める
        —— δ が変われば `config_fingerprint` が割れて母集団が切れるので、
        いつ切るかは人が決めることにしてある。
        """
        print("\n=== δ の実測 ===")
        forced = self._forced("-", "delta")
        if not self.cfg.measure_delta:
            print(f"  campaign.yaml が δ={self.cfg.delta_ms} ms で凍結している (測らない)")
            self.state.record_phase("delta", camp.SKIPPED)
            return True
        have = self.measured_delta()
        if have and not forced:
            print(f"  済み: δ={have['delta_ms']:.1f} ms "
                  f"({have['n_runs']} 走行, {have.get('measured_at', '')})")
            return True

        self._acquire_section_days()
        bags = self._bags_for_days(self.section_days())
        if not bags and not self.run.dry_run:
            self.issues.add("-", "delta", "delta_measure_fail",
                            f"δ を測る {len(self.section_days())} 日に走行が無い")
            self.state.record_phase("delta", camp.FAILED)
            self.state.save()
            return False

        out = self.delta_json()
        argv = self._py("sf_delta_identity.py", "lag", "--json", out)
        for rid, path in bags:
            argv += ["--bag", f"{rid}={path}"]
        r = self.run.run(argv, log_path=self.cfg.workspace / "logs" / "delta.log")
        if self.run.dry_run:
            return True
        if not r.ok or not out.exists():
            self.issues.add("-", "delta", "delta_measure_fail",
                            f"sf_delta_identity.py lag が exit={r.rc}")
            self.state.record_phase("delta", camp.FAILED, rc=r.rc)
            self.state.save()
            return False

        doc = self.measured_delta() or {}
        # 測った時点の車両を残す。日次の `delta_stale` はこれと突き合わせる。
        doc["vehicle_ids"] = sorted(self.cfg.vehicle_ids)
        doc["section_days"] = list(self.section_days())
        out.write_text(json.dumps(doc, ensure_ascii=False, indent=1) + "\n",
                       encoding="utf-8")
        sd = doc.get("sd_ms")
        print(f"  δ = {doc['delta_ms']:.1f} ms "
              + (f"(sd {sd:.1f}, SE {doc['se_ms']:.1f}, {doc['n_runs']} 走行)"
                 if sd is not None else f"({doc['n_runs']} 走行。sd は出ない)")
              + f" / pose_source={','.join(doc.get('pose_source') or ['?'])}")
        if forced:
            # 測り直した = この日から別の母集団。過去は再処理しない (ユーザー決定)。
            self.issues.add("-", "delta", "delta_remeasured",
                            f"δ を測り直した -> {doc['delta_ms']:.1f} ms。"
                            "これ以降の走行は fingerprint が別になる",
                            delta_ms=doc["delta_ms"])
        self.state.record_phase("delta", camp.OK, outputs=[str(out)])
        self.state.save()
        return True

    # ==================================================================
    # 立ち上げ 1 — 区間定義
    # ==================================================================
    def phase_sections(self) -> bool:
        """Stage A -> 群分け -> Stage B。先頭 K 日の走行で 1 回だけ。"""
        print("\n=== 区間定義 (Stage A/B) ===")
        if self.state.phase_done("sections") and self.groups:
            print(f"  済み: {', '.join(self.groups)}")
            # **δ はここでも突き合わせる。** 区間が済んでいても δ を測り直した
            # 直後はこの経路で返るので、ここで書かないと `--redo delta` が
            # sections.yaml に届かない (下の `out.exists()` 側と同じ理由)。
            for g in sorted(self.groups):
                out = self.cfg.sections_dir / f"sections_{g}.yaml"
                if out.exists():
                    self._write_delta_into_sections(out)
            return True
        cand = self.cfg.sections_dir / "candidates.yaml"
        if not cand.exists():
            argv = self._py("extract_sf_measurement_sections.py",
                            self.cfg.map_file, "-o", cand)
            for key, flag in (("max_grade", "--max-grade"),
                              ("min_radius", "--min-radius"),
                              ("min_clearance", "--min-clearance"),
                              ("min_deg_clearance", "--min-deg-clearance"),
                              ("min_speed_limit", "--min-speed-limit"),
                              ("min_length", "--min-length"),
                              ("sample_step", "--sample-step"),
                              ("grade_window", "--grade-window"),
                              ("curv_span", "--curv-span")):
                if key in self.cfg.bootstrap.criteria:
                    argv += [flag, str(self.cfg.bootstrap.criteria[key])]
            if self.cfg.bootstrap.criteria.get("use_a6") is False:
                argv += ["--no-a6"]
            r = self.run.run(argv, log_path=self.cfg.workspace / "logs" / "stage_a.log")
            if not r.ok and not self.run.dry_run:
                self.issues.add("-", "sections", "step_fail",
                                f"Stage A が exit={r.rc}")
                self.state.record_phase("sections", camp.FAILED, rc=r.rc)
                self.state.save()
                return False

        # **区間定義に使う K 日の bag は、ここで取りに行く。**
        # 日次ループは区間が決まってからしか回らないので、ここで落とさないと
        # 「bag が無いから区間が決まらない / 区間が無いから bag を落とさない」で
        # 永久に立ち上がらない (2026-10-08 の実走で踏んだ)。
        self._acquire_section_days()

        bags = self._bags_for_days(self.section_days())
        if not bags and not self.run.dry_run:
            self.issues.add("-", "sections", "no_loop_run",
                            f"区間定義に使う {len(self.section_days())} 日に走行が無い")
            self.state.record_phase("sections", camp.FAILED)
            self.state.save()
            return False

        # **1 回目の Stage B は「どの走行がどこを通ったか」を知るためだけに回す**
        # (`passes_probe.csv`、出力 yaml は捨てる)。この表が
        #   (a) 群そのもの (`bootstrap.groups` が無ければ自動で決める)
        #   (b) 走行の群への振り分け
        # の両方の材料になる。(b) が要るのは、全走行を混ぜて Stage B を回すと
        # rollup が `and` (全走行の NG 理由の和集合) なので逆方向の走行の
        # `no_gated_pose` が B1 として効き、**通った走行が全部合格でも区間が落ちる**
        # ため (2026-10-08 の実走: sf_101 は 7/7 合格なのに 19 走行で回すと B1 で棄却)。
        probe = self._probe_passes(cand, bags)
        if not self._decide_groups(probe):
            return False
        by_group = camp.runs_by_group(probe, self.groups) if not self.run.dry_run else {}
        if by_group:
            n_out = len([rid for rid, _ in bags
                         if not any(rid in v for v in by_group.values())])
            print("  走行の振り分け: "
                  + " / ".join(f"{g} {len(v)}" for g, v in sorted(by_group.items()))
                  + f" / 周回外 {n_out}")

        made = []
        for g in sorted(self.groups):
            out = self.cfg.sections_dir / f"sections_{g}.yaml"
            if out.exists():
                # **δ だけは毎回突き合わせる。** ここで `continue` する前に書かないと、
                # 一度 yaml ができた後に δ を測り直しても反映されない
                # (`--redo` は state を消すだけで、出力ファイルは残るため)。
                self._write_delta_into_sections(out)
                made.append(str(out))
                continue
            g_bags = [(rid, path) for rid, path in bags
                      if rid in set(by_group.get(g, []))] or bags
            if not by_group.get(g) and not self.run.dry_run:
                self.issues.add("-", "sections", "no_loop_run",
                                f"群 {g} を走った走行が K 日に 1 本も無い")
            print(f"  {g}: {len(g_bags)} / {len(bags)} 走行で Stage B")
            argv = self._py("rescore_sf_sections_arc.py", cand,
                            "--map", self.cfg.map_file, "-o", out,
                            "--pass-report", self.cfg.sections_dir / f"passes_{g}.csv")
            # ロールアップは**群ごとの Stage B にだけ**渡す。probe (passes_probe.csv)
            # は群分けの材料を作るだけで採否には使わないので、既定のままでよい。
            if self.cfg.bootstrap.rollup != "and":
                argv += ["--rollup", self.cfg.bootstrap.rollup]
            for rid, path in g_bags:
                argv += ["--bag", f"{rid}={path}"]
            r = self.run.run(argv, log_path=self.cfg.workspace / "logs" / f"stage_b_{g}.log")
            if not r.ok and not self.run.dry_run:
                self.issues.add("-", "sections", "step_fail", f"Stage B ({g}) exit={r.rc}")
                continue
            if out.exists() and not camp.sections_of(out):
                self.issues.add("-", "sections", "no_sections",
                                f"群 {g} の区間が 0 本。この群は止める")
                continue
            self._write_delta_into_sections(out)
            made.append(str(out))
        self.state.record_phase("sections", camp.OK if made else camp.FAILED,
                                outputs=made)
        if not self.run.dry_run:
            self.state.save()
            self.groups = camp.discover_groups(self.cfg.sections_dir) or self.groups
        return bool(made) or self.run.dry_run

    def _write_delta_into_sections(self, sections_yaml: Path) -> None:
        """`campaign.yaml` の δ を `meta.aggregation.delta_ms` に書く (P7 の引き継ぎ)。

        **δ は観測量の一部**で、`sections.yaml` の `meta.aggregation` にしか置き場所が
        無い (`AggregationParams` は `FATAL_KEYS` の `aggregation`)。Stage 1 がそこから
        読んで実際に当て、`passes.csv` の `delta_ms_applied` に残し、Stage 2 が
        突き合わせる。`rescore_sf_sections_arc.py --delta-ms` は x̂ に QC 列を併記する
        だけで meta には書かないので、**ここで書かないと δ は一度も当たらない**。

        効き方は小さくない。07-14〜07-22 の実測で、δ=45.9 ms を当てると
        NE の σ̂ が 0.0700% -> 0.0366% に下がり c(N) 0.0374% を満たすようになった
        (Δ も +0.0297% -> +0.0021% で、無補正の「ドリフト」はほぼ δ のアーティファクト)。
        感度は Δv/D に比例 = **区間長に反比例**するので、短い区間ほど効く。
        """
        delta_ms, origin = self.delta_for_sections()
        if delta_ms is None or self.run.dry_run:
            return
        import yaml  # noqa: PLC0415

        doc = yaml.safe_load(Path(sections_yaml).read_text(encoding="utf-8")) or {}
        agg = (doc.setdefault("meta", {}).setdefault("aggregation", {}))
        if agg.get("delta_ms") == delta_ms:
            return
        was = agg.get("delta_ms")
        agg["delta_ms"] = float(delta_ms)
        agg["delta_model"] = self.cfg.delta_model
        Path(sections_yaml).write_text(
            yaml.safe_dump(doc, allow_unicode=True, sort_keys=False), encoding="utf-8")
        print(f"  {Path(sections_yaml).name}: δ={delta_ms:.4g} ms "
              f"({self.cfg.delta_model}, {origin}) を meta.aggregation に書いた"
              + (f"  [{was} から差し替え]" if was is not None else ""))

    def delta_for_sections(self) -> tuple[Optional[float], str]:
        """`sections.yaml` に書く δ と、その出どころ。**実測が凍結値に優先する。**"""
        m = self.measured_delta()
        if m and m.get("delta_ms") is not None:
            return float(m["delta_ms"]), f"実測 {m.get('n_runs', '?')} 走行"
        if self.cfg.delta_ms is not None:
            return float(self.cfg.delta_ms), "campaign.yaml の凍結値"
        return None, "無し"

    def _probe_passes(self, cand: Path, bags: Sequence[tuple]) -> Path:
        """(走行 x 候補区間) の通過表を作る。Stage B を全走行で 1 回回すだけ。"""
        probe = self.cfg.sections_dir / "passes_probe.csv"
        if not probe.exists() and not self.run.dry_run:
            argv = self._py("rescore_sf_sections_arc.py", cand,
                            "--map", self.cfg.map_file,
                            "-o", self.cfg.sections_dir / "sections_probe.yaml",
                            "--pass-report", probe)
            for rid, path in bags:
                argv += ["--bag", f"{rid}={path}"]
            self.run.run(argv,
                         log_path=self.cfg.workspace / "logs" / "stage_b_probe.log")
        return probe

    def _decide_groups(self, probe: Path) -> bool:
        """群を決める。`bootstrap.groups` の手書きが最優先、無ければ自動。"""
        if self.cfg.bootstrap.groups:
            self.groups = dict(self.cfg.bootstrap.groups)
            print(f"  群は campaign.yaml の指定を使う: {', '.join(self.groups)}")
            return True
        if self.run.dry_run:
            # 計画を出すだけなので、通過表はまだ無い。後ろの段が見えるように仮の 1 群。
            self.groups = {"g1": []}
            print("  群は通過表から自動で決める (いまは計画のみ)")
            return True
        groups, outside = camp.auto_groups(
            probe, min_runs=self.cfg.bootstrap.min_group_runs)
        if not groups:
            self.issues.add("-", "sections", "no_sections",
                            "通過表から群が 1 つも出せなかった "
                            "(どの走行も区間を通っていない / 走行が少なすぎる)")
            self.state.record_phase("sections", camp.FAILED, note="群が決まらない")
            self.state.save()
            return False
        self.groups = groups
        print("  群を通過表から自動で決めた: "
              + " / ".join(f"{g} ({len(ids)} 区間)" for g, ids in sorted(groups.items()))
              + (f" / 周回外 {len(outside)} 走行" if outside else ""))
        for g, ids in sorted(groups.items()):
            print(f"    {g}: {', '.join(ids[:8])}" + (" …" if len(ids) > 8 else ""))
        return True

    # -- 区間定義に使う日 -------------------------------------------------
    def section_days(self) -> list[str]:
        """区間定義に使う日。**走行のある日を先頭から K 日**。

        `cfg.section_days` は暦日の先頭 K 日をそのまま返すが、実データでは
        **190 日中 128 日が走行なし**（平日のみ・土日ゼロ）なので、
        `date_from` が走行の無い日だと「区間定義に使う 1 日に走行が無い」で
        立ち上げが即失敗する。期間の先頭を 1 日ずらすだけで直るような失敗を
        人に押しつけないよう、**走行が見つかるまで前に進む**。

        一度決まったら `sections/section_days.json` に凍結する ——
        ベースラインからこの日を外す判定が後の日まで効き続けるので、
        実行ごとに変わってはいけない。
        """
        f = self.cfg.sections_dir / "section_days.json"
        if f.exists():
            try:
                return [str(d) for d in json.loads(f.read_text(encoding="utf-8"))]
            except (OSError, ValueError):
                pass
        return list(self.cfg.section_days)

    def _freeze_section_days(self, days: Sequence[str]) -> None:
        f = self.cfg.sections_dir / "section_days.json"
        if self.run.dry_run or f.exists():
            return
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text(json.dumps(list(days), ensure_ascii=False) + "\n", encoding="utf-8")

    def _acquire_section_days(self) -> bool:
        """区間定義に使う K 日の `weather` / `download` だけを先に回す。

        各段は冪等で、済んだことは `state.json` に残る。したがってこのあとの
        日次ループでは同じ日が `済み (skip)` になり、二重に落とすことはない。
        **`extract` 以降はここでは回さない** —— 区間がまだ無いので回せないし、
        区間が決まってから日次ループが同じ日を頭から処理する。

        **走行の無い日は数えない。** 期間の先頭が土日や連休だと K 日ぶん
        空振りするので、走行が見つかった日だけを数えて K 日に達するまで進む。
        """
        ok = True
        want = max(1, self.cfg.bootstrap.section_days)
        got: list[str] = []
        frozen = self.cfg.sections_dir / "section_days.json"
        if self.cfg.bootstrap.section_day_list:
            # **名指しされた日だけを使う。** 走行が無ければ前に進まない
            # (選んだ日に走行が無いのは設定の誤りなので、黙って別の日に
            # すり替えると「どの日で区間を決めたか」が分からなくなる)。
            candidates = list(self.cfg.bootstrap.section_day_list)
            want = len(candidates)
        elif frozen.exists():
            candidates = self.section_days()
        else:
            candidates = list(self.cfg.days)
        for day in candidates:
            if len(got) >= want:
                break
            if (camp.run_dirs_in_day(self.cfg.bags_dir / day)
                    and not self._forced(day, "download")):
                got.append(day)
                continue
            print(f"  {day}: 区間定義に使う bag が無いので先に取りに行く")
            for step in ("weather", "download"):
                if self.state.done(day, step) and not self._forced(day, step):
                    print(f"    [{step}] 済み (skip)")
                    continue
                t0 = time.time()
                try:
                    if getattr(self, f"step_{step}")(day) is False:
                        ok = False
                except camp.CampaignError as e:
                    print(f"    [{step}] 失敗: {e}")
                    self.issues.add(day, step, "step_fail", str(e))
                    self._record(day, step, camp.FAILED,
                                 elapsed=time.time() - t0, note=str(e))
                    ok = False
                    break
            if camp.run_dirs_in_day(self.cfg.bags_dir / day):
                got.append(day)
            elif self.cfg.bootstrap.section_day_list:
                self.issues.add(day, "download", "no_loop_run",
                                "区間定義に名指しした日に走行が無い")
                print(f"    ! 区間定義に名指しした日だが走行が無い")
            else:
                print(f"    走行が無いので区間定義には数えない")
        if got:
            self._freeze_section_days(got)
            if list(got) != list(self.cfg.days[:want]):
                print(f"  区間定義に使う日: {', '.join(got)} "
                      f"(走行のある日を先頭から {want} 日)")
        return ok

    def _bags_for_days(self, days: Sequence[str]) -> list[tuple[str, str]]:
        """その日の bag を **走行 (セッション) ごと** に `(run_id, --bag の値)` で返す。

        1 回の `pull-filtered-rosbag` = 1 ファイルで、80 GB の上限があるので
        **1 回の走行が複数ファイルに分かれる**。これを 1 本ずつ別の走行として
        Stage 1 に渡すと、区間の通過がファイルの境界で切れて消える
        (07-30 の 2 ファイルで実際に踏んだ)。走行ディレクトリ
        (`bags/<day>/<run_id>/`) がそのまま走行の単位で、`run_dirs_in_day()` が
        中のファイルを時刻順に集め、`--bag a.mcap,b.mcap` の形で 1 走行として渡す。
        **`--bag <走行ディレクトリ>` は使えない** —— `pull-filtered-rosbag` の
        出力は `$target_dir/$filtered_rosbag_id/{file_name}` で UUID の 1 段
        ネストが挟まるが、`bagio._files_in_bag_dir()` は非再帰のため。

        `--dry-run` で 1 本も無いときは**仮の 1 本**を返す。計画を出すのが目的なので、
        ここで空を返すと download より後ろのステップが 1 つも見えなくなる。
        """
        out: list[tuple[str, str]] = []
        for day in days:
            # 走行ディレクトリ (`bags/<day>/<run_id>/`) が走行の定義。
            # 落としたファイル名から推定する必要はない。
            for rid, files in camp.run_dirs_in_day(self.cfg.bags_dir / day):
                out.append((rid, ",".join(str(p) for p in files)))
        if not out and self.run.dry_run:
            for day in days:
                mmdd = day[5:7] + day[8:10]
                out.append((f"{mmdd}_HHMMSS",
                            str(self.cfg.bags_dir / day / "(未取得).mcap")))
        return out

    # ==================================================================
    # 立ち上げ 2 — ベースライン
    # ==================================================================
    def phase_baseline(self) -> bool:
        """群ごとに、条件がそろった時点で凍結する。そろわなければ保留のまま進む。"""
        print("\n=== ベースライン ===")
        if not self.groups:
            print("  区間がまだ無いので保留")
            return False
        # `n_base: auto` は policy の target を使うので、先に policy を用意する。
        if not self.run.dry_run:
            self._ensure_policy()
        all_frozen = True
        for g in sorted(self.groups):
            out = self.cfg.baseline_dir / f"{g}.json"
            # **`--redo baseline` を効かせる。** state を消すだけだと、ここの
            # 「出力があれば skip」で黙って飛ばされる (`main()` の `forced` の注記)。
            if out.exists() and not self._forced("-", "baseline"):
                print(f"  {g}: 凍結済み {out.name}")
                continue
            runs = self._runs_for_baseline(g)
            n_base = self._resolve_n_base(g, runs)
            if n_base is None:
                all_frozen = False
                continue
            ok, why = camp.baseline_ready(runs, n_base,
                                          self.cfg.bootstrap.baseline_min_days)
            if not ok:
                print(f"  {g}: 保留 ({why})")
                self.issues.add("-", "baseline", "baseline_pending", f"{g}: {why}")
                all_frozen = False
                continue
            # **資格 (`baseline_usable`) と選抜 (`baseline_select`) は別物。**
            # 渡す並びは資格フィルタの**部分集合**で、資格を満たさない走行は
            # 決して入らない。全部渡していた頃は半年で 184 本が入り、判定群が
            # 空になった (2026-10-09)。
            use = camp.baseline_select(runs, n_base,
                                       self.cfg.bootstrap.baseline_min_days)
            # **policy を渡す。** epochs: と population.pcd_digest を読んで、母集団の鍵の
            # 後ろ 2 軸 (pcd_digest / epoch_id) をベースラインに凍結させる。渡さないと
            # 両方 "-" (= どの軸でも比較しない) で固まり、**古いベースラインを新エポックの
            # 走行に使う事故**を防げなくなる (設計書 §6.4.4)。
            argv = self._py("sf_sigma_run.py", "--write-baseline", out,
                            "--label", g, "--policy", self.cfg.policy_path,
                            "--baseline-runs", *[r["path"] for r in use])
            # **凍結時の気温を baseline に残す** (`x_hat_runs_tcorr`)。判定時に road_state から
            # 引き直す形にすると、別キャンペーン由来のベースラインで run_id が引けない。
            # `phase_baseline` は日次ループの前にも呼ばれ、そのときはまだ road_*.json が無い。
            road_all = self.cfg.workspace / "road_state.json"
            if road_all.exists():
                argv += ["--road-state", str(road_all)]
                tc = self._temp_correction()
                if tc is not None:
                    argv += ["--temp-beta-per-k", repr(tc["beta_t_per_k"]),
                             "--temp-ref-c", repr(tc["t_ref_c"])]
            r = self.run.run(argv, log_path=self.cfg.workspace / "logs" / f"baseline_{g}.log")
            if not r.ok and not self.run.dry_run:
                self.issues.add("-", "baseline", "step_fail",
                                f"ベースライン ({g}) exit={r.rc}")
                all_frozen = False
                continue
            print(f"  {g}: 凍結した ({len(use)} 本 / 候補 {len(runs)} 本、"
                  f"別日 {len({r['day'] for r in use})} 日、N_base={n_base})")
        self.state.record_phase("baseline", camp.OK if all_frozen else camp.PENDING)
        if not self.run.dry_run:
            self.state.save()
        return all_frozen

    def _temp_correction(self) -> Optional[dict]:
        """`policy.yaml` の `population.temperature_correction`。正本は policy 側。

        **ベースラインの凍結にも同じ係数を使う。** 判定群とベースラインで係数が違うと
        `population_issues` が exit 2 で止める (それが正しい挙動) ので、ここで揃えておく。
        """
        import yaml  # noqa: PLC0415

        try:
            doc = yaml.safe_load(self.cfg.policy_path.read_text(encoding="utf-8")) or {}
        except (OSError, yaml.YAMLError):
            return None
        return sfdecide.normalize_temp_spec((doc.get("population") or {}).get("temperature_correction"))

    def _policy_target(self) -> float:
        """`policy.yaml` の `decision.target` (σ_eff の目標)。正本は policy 側。"""
        import yaml  # noqa: PLC0415

        try:
            doc = yaml.safe_load(self.cfg.policy_path.read_text(encoding="utf-8")) or {}
        except (OSError, yaml.YAMLError):
            return 0.0002
        return float((doc.get("decision") or {}).get("target") or 0.0002)

    def _resolve_n_base(self, group: str, runs: Sequence[dict]) -> Optional[int]:
        """`bootstrap.n_base`。`"auto"` なら実測 σ̂ から決める。

        σ_eff は (1/N + 1/N_base) にしか依存しない = N と N_base は対称なので、
        総走行数 N + N_base の最小化から `N_base = ⌈2(σ̂/target)²⌉`
        (`sfagg.stats.n_base_for_target`)。σ̂ は**日内**の残差 σ_w を使う ——
        判定群を複数日から引くと σ̂ に日間変動と摩耗ドリフトが乗り、
        実測で日内の 3.3 倍 (0.14% 対 0.042%) になる。N_base を決めたいのは
        「走行間の再現性」に対してなので日内が正しい。

        **測れなければ既定値にフォールバックしない。** 黙って 7 で凍結すると、
        根拠のない N_base が台帳に載る。
        """
        want = self.cfg.bootstrap.n_base
        if want != "auto":
            return int(want)
        usable = camp.baseline_usable(runs)
        # 日ごとの x̂ をまとめ、一元配置の残差 σ_w を出す (`decide.day_groups`)。
        # `_date` は `decide.run_date()` が最初に見るキー (baseline.json から
        # 復元した走行と同じ経路)。bag の start_ns を読み直す必要はない。
        cur = [{"run_id": r["run_id"], "_date": r.get("day"),
                "x_hat_run": r.get("x_hat_run")}
               for r in usable if r.get("x_hat_run") is not None]
        dg = sfdecide.day_groups(cur) if cur else {"within_day_std": None}
        sw = dg.get("within_day_std")
        target = self._policy_target()
        n = stats.n_base_for_target(sw, target) if sw else None
        if n is None:
            why = (f"{group}: 日内 σ̂ を測れないので N_base を決められない "
                   f"(日内 2 本以上の日が無い。候補 {len(usable)} 本)")
            print(f"  {why}")
            self.issues.add("-", "baseline", "baseline_pending", why)
            return None
        lo, hi = 3, int(self.cfg.bootstrap.n_base_max)
        n_clamped = min(max(n, lo), hi)
        detail = (f"{group}: 日内 σ̂={sw * 100:.4f}% / target={target * 100:.3f}% "
                  f"-> N_base={n}" + (f" (上限 {hi} に丸めた)" if n_clamped != n else ""))
        print(f"  {detail}")
        self.issues.add("-", "baseline", "n_base_auto", detail)
        rec = self.cfg.baseline_dir / "n_base_auto.json"
        try:
            doc = json.loads(rec.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            doc = {}
        doc[group] = {"within_day_sigma": sw, "target": target,
                      "n_base_raw": n, "n_base": n_clamped,
                      "n_base_max": hi, "n_days": dg.get("n_days"),
                      "n_runs_considered": len(cur),
                      "between_day_std": dg.get("between_day_std")}
        rec.parent.mkdir(parents=True, exist_ok=True)
        rec.write_text(json.dumps(doc, ensure_ascii=False, indent=1) + "\n",
                       encoding="utf-8")
        return n_clamped

    def _runs_for_baseline(self, group: str) -> list[dict]:
        """ベースライン候補。**区間を選んだ K 日は外す** (選択の偏りを避ける)。"""
        road = self._road_state()
        out = []
        for p in sorted((self.cfg.runs_dir / group).glob("*.run.json")):
            rid = p.name.split(".")[0]
            try:
                doc = json.loads(p.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                continue
            info = road.get(rid) or {}
            day = self._day_of_run(rid)
            # **区間を選んだ日は必ず外す。** 以前は road_state からしか日を
            # 引けず、`road` 段より前は空文字になって `if day and ...` が
            # 素通りしていた (= 区間定義日の走行がベースラインに入りうる)。
            if day and day in set(self.section_days()):
                continue
            out.append({"run_id": rid, "path": str(p), "day": day,
                        # `n_base: auto` が日内 σ̂ を測るのに使う。
                        "x_hat_run": doc.get("x_hat_run"),
                        # **路面が引けなければ「不明」。乾に丸めない。**
                        # 計画書 §日次処理 0 の「取得失敗なら路面は不明として扱い、
                        # 判定群には入れない」が設計で、既定を "乾" にすると
                        # 気象が取れなかった日の走行がベースラインに入る。
                        "verdict": info.get("verdict") or "不明",
                        "p2": bool(doc.get("p2_verdict", False))})
        return out

    def _road_state(self) -> dict:
        """これまでに書いた road_*.json を 1 つにまとめる。

        **結果をキャッシュする。** `_day_of_run()` が走行 1 本ごとにこれを呼ぶので、
        毎回読み直すと レポート 1 行あたり「走行数 x 群数」回ぶん road_*.json を
        全部パースすることになる。半年ぶん (191 ファイル / 約 20 MB、走行 600 本)
        では 1 日のレポートに数分かかり、全日の再集計が実質終わらない
        (2026-10-09 に実測)。

        キャッシュの鍵はファイルの (名前, mtime_ns, サイズ) の一覧。glob + stat
        だけなので中身を読むより桁違いに安く、`step_road` が新しい日を書いた
        直後でも**取りこぼさない**。
        """
        paths = sorted(self.cfg.workspace.glob("road_*.json"))
        sig = tuple((p.name, st.st_mtime_ns, st.st_size)
                    for p, st in ((p, p.stat()) for p in paths))
        cached = getattr(self, "_road_cache", None)
        if cached is not None and cached[0] == sig:
            return cached[1]
        merged: dict = {}
        for p in paths:
            try:
                merged.update((json.loads(p.read_text(encoding="utf-8"))
                               .get("runs") or {}))
            except (OSError, json.JSONDecodeError):
                continue
        self._road_cache = (sig, merged)
        return merged

    # ==================================================================
    # 日次 9 ステップ
    # ==================================================================
    def do_day(self, day: str, steps: Sequence[str]) -> bool:
        print(f"\n=== {day} ===")
        okall = True
        for step in steps:
            if self.state.done(day, step):
                print(f"  [{step}] 済み (skip)")
                continue
            fn = getattr(self, f"step_{step}")
            t0 = time.time()
            try:
                ok = fn(day)
            except camp.CampaignError as e:
                print(f"  [{step}] 失敗: {e}")
                self.issues.add(day, step, "step_fail", str(e))
                self._record(day, step, camp.FAILED, elapsed=time.time() - t0,
                             note=str(e))
                okall = False
                if self.stop_on_fail:
                    raise
                break
            if ok is False:
                okall = False
                if self.stop_on_fail:
                    raise camp.CampaignError(f"{day}:{step} で失敗 (--stop-on-fail)")
                break
        return okall

    # -- 0. weather ------------------------------------------------------
    def step_weather(self, day: str) -> bool:
        """**処理の前に**取得日ぶんの気象データを落とす。

        2 日前から取るのは、`hours_since_rain` が CSV の先頭より前を「降雨なし」と
        読むため (当日ぶんだけだと前夜の雨を見落として「乾」と誤判定する)。
        """
        out = self.cfg.weather_dir / f"jma_{self.cfg.weather_station}_{day.replace('-', '')}.csv"
        if out.exists() and not self._forced(day, "weather"):
            self._record(day, "weather", camp.SKIPPED, outputs=[str(out)])
            print("  [weather] 済み")
            return True
        t0 = time.time()
        argv = self._py("fetch_jma_weather.py", "--date", day,
                        "--station", self.cfg.weather_station,
                        "-o", self.cfg.weather_dir)
        if self._forced(day, "weather"):
            argv += ["--force"]
        r = self.run.run(argv, log_path=self.log_path(day, "weather"))
        el = time.time() - t0
        if r.rc == 2:
            # 取得失敗。その日の路面は「不明」として扱い、判定群には入れない。
            self.issues.add(day, "weather", "weather_missing",
                            "気象データを取れなかった。この日の路面は不明として扱う")
            self._record(day, "weather", camp.FAILED, rc=r.rc, elapsed=el)
            print("  [weather] 取得できず (路面は不明として続行)")
            return True            # 止めない。路面不明として下流が落とす
        if r.rc == 1:
            self.issues.add(day, "weather", "weather_missing",
                            "気象データに欠けがある (CSV は書かれた)")
        self._record(day, "weather", camp.OK, rc=r.rc, outputs=[str(out)], elapsed=el)
        print(f"  [weather] OK ({el:.0f}s)")
        return True

    # -- 1. download -----------------------------------------------------
    def step_download(self, day: str) -> bool:
        """`log-file search` -> 走行ごとに `pull-filtered-rosbag`。

        **ダウンロードの単位は走行 (録画セッション)**。一律に N 本ずつ切ると
        1 走行が分裂して区間の通過が消え、逆に別の走行が 1 ファイルに結合される
        (どちらも 07-30 で踏んだ／設計上そうなる)。log-file 名の session key で
        まとめてから、走行ごとに要求する。

        区間が決まっていればその bbox で絞り、当たった分割とその前後 1 本を取る。
        区間定義に使う K 日は、区間がまだ無いので 1 日分すべてを取る。
        """
        dest_day = self.cfg.bags_dir / day
        if self.run.dry_run:
            for b in (self._bboxes() or [None]):
                self._search(day, b)
            self.run.run(camp.pull_argv(self.cfg, ["<log-file-id>, ..."],
                                        dest_day / "<run_id>"), log_path=None)
            print("  [download] (dry-run) 検索 -> 走行ごとに要求")
            return True
        if not self._check_disk(day, "download"):
            self._record(day, "download", camp.FAILED, note="空き容量不足")
            return False

        t0 = time.time()
        # 索引は **bbox 無し**で作る。欠けの判定 (意図的な間引き vs 取りこぼし) に
        # は絞っていない全体が要る。窓を前後に広げるのは日またぎ走行のため。
        all_entries = self._search(day, None, pad_min=30)
        if not all_entries:
            # **走行が無い日は正常** (実測で 190 日中 128 日)。課題にしない。
            self._record(day, "download", camp.SKIPPED, elapsed=time.time() - t0,
                         note="この日は走行なし")
            print("  [download] この日は走行なし")
            return True

        # 地図版はサーバ側で絞れないのでここで扱う。1 日の中で混ざる日がある。
        want_map = self._want_map_version(all_entries)
        seen_map = sorted({str(e.get("area_map_version_id")) for e in all_entries
                           if e.get("area_map_version_id")})
        if self.cfg.watch.map_version == "ignore":
            # **落とさない。** 期間を通じて 1 母集団として回す運用
            # (`watch.map_version: ignore`)。版が違うこと自体は記録する ——
            # 後から x̂ の系統差を切り分けられる材料はこれしか無いため。
            off = [v for v in seen_map if want_map and v != str(want_map)]
            if off:
                self.issues.add(day, "download", "map_version_mismatch",
                                f"期待と違う地図版だが **落とさずに処理する** "
                                f"(watch.map_version=ignore。期待 {want_map} / 実際 {off})")
                print(f"  ! 地図版が基準と違う: {off} (落とさず処理する)")
        else:
            all_entries, dropped = camp.filter_by_map_version(all_entries, want_map)
            if dropped:
                self.issues.add(day, "download", "map_version_mismatch",
                                f"期待と違う地図版の log-file を {len(dropped)} 件外した "
                                f"(期待 {want_map} / 実際 "
                                f"{sorted({str(e.get('area_map_version_id')) for e in dropped})})")
        self._check_map_registry(day, seen_map)
        if not all_entries:
            self._record(day, "download", camp.SKIPPED, elapsed=time.time() - t0,
                         note="期待する地図版の走行が無い")
            print("  [download] 期待する地図版の走行が無い")
            return True

        self._check_identity(day, all_entries)
        self._write_day_meta(day, all_entries, self._bboxes())

        win_from = dt.datetime.fromisoformat(f"{day}T{self.cfg.day_window[0]}")
        win_to = dt.datetime.fromisoformat(f"{day}T{self.cfg.day_window[1]}")

        sessions = camp.group_log_files(all_entries)
        # **取得対象は `day_window` の中に始まった走行だけ。** 索引用の検索は
        # `pad_min` で前後に広げているが、それは「日またぎ走行の全分割を見て
        # 欠けを判定する」ためで、取得対象を広げるためではない。日付だけで
        # 判定すると、`day_window` を絞っても pad の範囲の走行まで落ちてしまう
        # (実データで踏んだ: 16:00-16:20 の指定で 15:32 開始の走行が入った)。
        # 前日に始まって当日にまたいだ走行は、前日の処理に属する。
        sessions = [s for s in sessions
                    if s.start is None or win_from <= s.start <= win_to]
        hit_ids = self._hit_ids(day)
        rc_all, n_req, n_sess = 0, 0, 0
        # 要求はまず全部並べてから、**まとめて並列に投げる** (実測 2026-10-08)。
        # サーバは要求ごとに元の rosbag を走査するので、待ち時間は走査バイト数に
        # 比例し、落ちてくるファイルの大きさとは関係ない。並列数を上げても
        # **1 要求あたりの所要は変わらない** (76.9 GiB -> 324 s が 8 並列でも
        # そのまま) ので、スループットは並列数にほぼ比例する。
        jobs: list[tuple] = []          # (sess, i, part, dest, n_reqs)
        plans: dict[str, tuple] = {}    # run_id -> (sess, reqs, integ, dest)
        for sess in sessions:
            dest = dest_day / sess.run_id
            if (dest.exists() and any(dest.rglob("*.mcap"))
                    and camp.run_meta_ok(dest)
                    and not self._forced(day, "download")):
                # **`run_meta.json` の `download_ok` まで見て済みと判断する。**
                # mcap の有無だけだと、複数要求に割れた走行を途中で中断したときに
                # 「半分だけ落ちた走行」を済みと誤判定して、二度と取りに行かなくなる。
                # 存在だけでも足りない —— 下の `_write_run_meta()` は失敗時も
                # `download_ok: false` で書く (分割の内訳を障害解析に残すため) ので、
                # 存在チェックでは失敗走行が永久に skip される
                # (2026-09-16 の `0916_114125` が実際に踏んだ)。
                n_sess += 1
                continue
            integ = camp.session_integrity(sess, win_from, win_to)
            self._report_integrity(day, sess, integ)
            for e in camp.oversize_entries(sess, self.cfg.max_request_bytes):
                self.issues.add(day, "download", "oversize_split",
                                f"{sess.run_id}: 分割 1 本が上限を超える "
                                f"({int(e['uncompressed_file_size'])/2**30:.1f} GiB)",
                                run_id=sess.run_id)
            reqs = camp.session_requests(
                sess, hit_ids, max_bytes=self.cfg.max_request_bytes)
            if not reqs:
                continue
            n_sess += 1
            dest.mkdir(parents=True, exist_ok=True)
            plans[sess.run_id] = (sess, reqs, integ, dest)
            for i, part in enumerate(reqs):
                jobs.append((sess, i, part, dest, len(reqs)))
        n_req = len(jobs)
        failed: dict[str, int] = {}

        def pull(job) -> None:
            sess, i, part, dest, n = job
            r = self.run.run(camp.pull_argv(self.cfg, part, dest),
                             log_path=self.log_path(
                                 day, f"download_{sess.run_id}_{i}"))
            if not r.ok:
                failed[sess.run_id] = r.rc
                self.issues.add(day, "download", "download_fail",
                                f"{sess.run_id} の要求 {i + 1}/{n} が "
                                f"exit={r.rc} ({len(part)} 本): {r.stderr[:200]}",
                                run_id=sess.run_id)

        par = max(1, int(self.cfg.download_parallel))
        if jobs:
            if par == 1:
                for job in jobs:
                    pull(job)
            else:
                with cf.ThreadPoolExecutor(max_workers=par) as ex:
                    list(ex.map(pull, jobs))
        # `run_meta.json` は**その走行の要求が全部済んでから**書く。失敗した走行にも
        # 書く (分割の内訳・要求バイト数が障害解析の材料になる) が、そのときは
        # `download_ok: false` にして、上の skip 判定がもう一度取りに行けるようにする。
        for rid, (sess, reqs, integ, dest) in plans.items():
            rc = failed.get(rid, 0)
            if rc:
                rc_all = rc
            self._write_run_meta(day, sess, reqs, hit_ids, integ, dest, rc == 0)

        el = time.time() - t0
        # **`.mcap` だけ数えない。** `pull-filtered-rosbag` の出力は入力の形式に
        # 従うので、4〜7 月の `.db3.zst` の走行では `.db3` が返る (実測 2026-10-08)。
        # mcap だけ数えると「11 本落ちたのに 0 ファイル」と出て、取得できたのか
        # 判断できなくなる。`run_dirs_in_day()` は両方を拾う。
        got = len([p for p in dest_day.rglob("*")
                   if p.suffix in (".mcap", ".db3")])
        self._record(day, "download", camp.OK if rc_all == 0 else camp.FAILED,
                     rc=rc_all, outputs=[str(dest_day)], elapsed=el)
        print(f"  [download] 走行 {n_sess} 本 / 要求 {n_req} 回 -> {got} ファイル "
              f"({el / 60:.1f} 分)")
        return rc_all == 0

    # -- download の小道具 ------------------------------------------------
    def _check_map_registry(self, day: str, seen: Sequence[str]) -> None:
        """その日の地図版が `map_digests.yaml` に登録済みか見る（実装計画 §S5）。

        **ここでは止めない。** 止めるのは判定側 (`sf_decide.py` の `pcd_digest: require`)
        で、取得は毎日・登録は人の明示操作、という分担にしてある
        （日次処理が 358 MB の `webauto map area-map pull` を勝手に始めないため）。
        """
        geoms = []
        for p in sorted(self.cfg.sections_dir.glob("sections_g*.yaml")):
            try:
                geoms.append(sfsec.load_sections(p).geometry_sha256)
            except Exception:                                  # noqa: BLE001
                continue
        reg = mapdigest.load_registry()
        miss = [v for v in seen
                if not all(mapdigest.registry_get(reg, v, g) for g in (geoms or [None]))]
        if not miss:
            return
        self.issues.add(day, "download", "map_version_unregistered",
                        f"PCD ダイジェストが未登録の地図版がある: {sorted(miss)}。"
                        f"`python3 sf_map_digest.py --pull <版 ID> --sections "
                        f"{self.cfg.sections_dir}/sections_g*.yaml` で登録する "
                        "(判定側 pcd_digest: require なら blocked になる)")
        print(f"  ! PCD ダイジェスト未登録の地図版: {sorted(miss)} "
              "(sf_map_digest.py で登録する。ここでは止めない)")

    def _want_map_version(self, entries: Sequence[dict]) -> Optional[str]:
        """期待する地図版。campaign.yaml の明示 > 基準ファイル > その日の最頻値。"""
        want = self.cfg.watch.expect.get("area_map_version_id")
        if want:
            return str(want)
        base = self._identity_baseline()
        if base and base.get("area_map_version_id"):
            return str(base["area_map_version_id"][0])
        vals = [str(e.get("area_map_version_id")) for e in entries
                if e.get("area_map_version_id")]
        return max(set(vals), key=vals.count) if vals else None

    def _identity_baseline(self) -> Optional[dict]:
        p = self.cfg.workspace / "identity_baseline.json"
        if not p.exists():
            return None
        try:
            return json.loads(p.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return None

    def _check_identity(self, day: str, entries: Sequence[dict]) -> None:
        """初日の値を基準に凍結し、以後それと比べる。**既定では止めない。**

        SF に効くのは PCD (点群) 地図だが、`area_map_version_id` は LL2 を含む
        版 ID なので「PCD が変わったか」を直接は表さない。版が上がるたびに
        止めると測定が進まない (実測で 3 か月に 10 版) ので、**記録して後から
        切り分けられるようにする**のが現時点の最善。PCD の検知は今後の課題。
        """
        today = camp.identity_of(entries)
        base = self._identity_baseline()
        if base is None:
            p = self.cfg.workspace / "identity_baseline.json"
            p.write_text(json.dumps({"day": day, **today}, ensure_ascii=False,
                                    indent=1) + "\n", encoding="utf-8")
            print(f"  [download] 同一性の基準を凍結した "
                  f"(地図版 {today.get('area_map_version_id')})")
            return
        for line in camp.compare_identity(base, today):
            # `map_version: ignore` のときは地図版が変わるのが**前提**なので、
            # ここでは出さない (同じことを `map_version_mismatch` が日ごとに
            # 記録している)。二重に出すと `--status` の集計で他の課題が埋もれる。
            if (self.cfg.watch.map_version == "ignore"
                    and line.startswith("area_map_version_id")):
                continue
            kind = ("vehicle_id_changed" if line.startswith("vehicle_id")
                    else "identity_change")
            self.issues.add(day, "download", kind, line)
            print(f"  ! 同一性の変化: {line}")
        self._check_delta_stale(day, today)
        if self.cfg.watch.on_change == "stop":
            changed = [ln for ln in camp.compare_identity(base, today)
                       if not (self.cfg.watch.map_version == "ignore"
                               and ln.startswith("area_map_version_id"))]
            if changed:
                raise camp.CampaignError(
                    "watch.on_change=stop なので中断する (--allow-identity-change で続行)")

    def _check_delta_stale(self, day: str, today: dict) -> None:
        """δ を測った車両と、その日の車両が違わないか。**自動では測り直さない。**

        δ は `AggregationParams` = fatal なので、測り直せば必ず
        `config_fingerprint` が割れて母集団が切れる。どこで切るかは人が決める
        ことなので、ここは**材料を出すだけ**にしてある (`--redo delta` が実行経路)。
        ツール README の「δ は構成の属性。ルート・車両が変われば測り直す」が根拠。
        """
        m = self.measured_delta()
        if not m or not m.get("vehicle_ids"):
            return
        seen = set(today.get("vehicle_id") or [])
        known = set(m["vehicle_ids"])
        new = sorted(seen - known)
        if not new:
            return
        self.issues.add(day, "download", "delta_stale",
                        f"δ ({m['delta_ms']:.1f} ms) は車両 {sorted(known)} で測った値だが、"
                        f"この日の走行には {new} が居る。測り直すなら --redo delta",
                        delta_ms=m["delta_ms"])
        print(f"  ! δ が車両と合っていない: {new} (測り直しは --redo delta)")

    def _report_integrity(self, day: str, sess, integ: dict) -> None:
        if integ.get("holes"):
            self.issues.add(day, "download", "split_missing",
                            f"{sess.run_id}: 分割 {integ['holes']} が検索結果に無い "
                            "(サーバ側の取りこぼしの疑い)", run_id=sess.run_id)
        if integ.get("head_missing"):
            self.issues.add(day, "download", "split_missing",
                            f"{sess.run_id}: split 0 が無いのに録画開始は窓の中 "
                            f"(first={integ['first']})", run_id=sess.run_id)
        elif integ.get("clipped_head"):
            self.issues.add(day, "download", "session_clipped",
                            f"{sess.run_id}: 録画が検索窓より前に始まっている "
                            "(日またぎ。正常)", run_id=sess.run_id)

    def _write_run_meta(self, day: str, sess, reqs, hit_ids, integ, dest: Path,
                        ok: bool) -> None:
        """走行ごとのメタ。**`hit_indices` と `requested_indices` を分けて残す**。

        これが無いと、数カ月後に分割の欠けを見たとき「bbox で間引いた」のか
        「サーバが取りこぼした」のかを区別できなくなる。
        """
        by_id = {e["id"]: e for e in sess.entries}
        req_ids = [i for part in reqs for i in part]
        req_idx = sorted(x for x in (camp.split_index(by_id[i]["name"])
                                     for i in req_ids if i in by_id) if x is not None)
        hit_idx = sorted(x for x in (camp.split_index(e["name"]) for e in sess.entries
                                     if hit_ids and e["id"] in hit_ids)
                         if x is not None) if hit_ids else None
        contiguous = (len(req_idx) <= 1
                      or req_idx == list(range(req_idx[0], req_idx[-1] + 1)))
        if not contiguous:
            self.issues.add(day, "download", "bag_time_gap",
                            f"{sess.run_id}: 要求した分割が飛んでいる {req_idx}。"
                            "結合 mcap に時間のギャップができる", run_id=sess.run_id)
        doc = {
            "day": day, "run_id": sess.run_id, "session_key": sess.key,
            "session_start": sess.start.isoformat() if sess.start else None,
            "all_indices": list(sess.indices),
            "hit_indices": hit_idx,
            "requested_indices": req_idx,
            "contiguous": contiguous,
            "requests": reqs,
            "n_requests": len(reqs),
            "request_bytes": [sum(int(by_id[i]["uncompressed_file_size"])
                                  for i in part if i in by_id) for part in reqs],
            "integrity": integ,
            "download_ok": ok,
            "autoware_version": sorted({str(e.get("autoware_version"))
                                        for e in sess.entries if e.get("autoware_version")}),
            "area_map_version_id": sorted({str(e.get("area_map_version_id"))
                                           for e in sess.entries
                                           if e.get("area_map_version_id")}),
            "firmware_release_id": sorted({str(e.get("firmware_release_id"))
                                           for e in sess.entries
                                           if e.get("firmware_release_id")}),
            "vehicle_id": sorted({str(e.get("vehicle_id")) for e in sess.entries
                                  if e.get("vehicle_id")}),
        }
        dest.mkdir(parents=True, exist_ok=True)
        (dest / "run_meta.json").write_text(
            json.dumps(doc, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")

    def _bboxes(self) -> list[tuple]:
        """**群ごと**の bbox。区間が決まる前は空 (= 絞らない)。

        群ごとに持つのが要点。以前は「最初に非 None を返した群の箱」1 つだけを
        返していたので、bbox が効き出した瞬間に**他の群の走行が全部落ちる**。
        群は route 上の別の場所にあるのが普通なので、1 つの箱に合併すると
        その間の無関係な分割まで当たってしまう。検索は JSON を返すだけで
        費用がほぼゼロなので、**群ごとに検索して結果を OR** するほうが狭い。
        """
        out = []
        for g in sorted(self.groups):
            b = camp.sections_bbox(self.cfg.sections_dir / f"sections_{g}.yaml")
            if b:
                out.append(b)
        return out

    def _hit_ids(self, day: str) -> Optional[set]:
        """bbox に当たった log-file の id。絞らないときは None。"""
        if self.no_bbox:
            return None
        boxes = self._bboxes()
        if not boxes:
            return None
        hits: set = set()
        for b in boxes:
            hits |= {e["id"] for e in self._search(day, b)}
        return hits

    def _search(self, day: str, bbox, pad_min: int = 0) -> list[dict]:
        """その日の log-file を検索する。

        `pad_min` は検索窓を前後に広げる分 [分]。日またぎの走行を**走行として**
        見るために索引用の検索で使う (search は JSON だけなので費用はほぼゼロ)。
        """
        entries: list[dict] = []
        token = ""
        while True:
            r = self.run.run(camp.search_argv(self.cfg, day, token, bbox,
                                              pad_min=pad_min),
                             log_path=None)
            if self.run.dry_run:
                return []
            if not r.ok:
                raise camp.CampaignError(f"log-file search が exit={r.rc}: {r.stderr[:200]}")
            page, token = camp.parse_search_json(r.stdout)
            entries += page
            if not token:
                break
        # **(session key, split_index) 順**。`start_timestamp` 無しの辞書順だと
        # 同じ走行の中で `p0900_10` が `p0900_2` より前に来る。
        entries.sort(key=lambda e: (camp.session_key(e["name"]),
                                    camp.split_index(e["name"]) if
                                    camp.split_index(e["name"]) is not None else -1))
        return entries

    def _write_day_meta(self, day: str, entries: Sequence[dict], bboxes) -> None:
        """取得日ごとのメタ。**版の 3 項目**を毎回残す (Phase D §10.5 (b))。

        `bboxes` は**群ごと**の箱の一覧 (絞っていなければ空)。1 つに合併すると
        どの群がどこを見ていたか後から分からなくなるので、並べて残す。
        """
        def uniq(key):
            return sorted({str(e.get(key)) for e in entries if e.get(key)})

        doc = {
            "day": day, "n_log_files": len(entries),
            "geo_bbox": [list(b) for b in (bboxes or [])] or None,
            "autoware_version": uniq("autoware_version"),
            "area_map_version_id": uniq("area_map_version_id"),
            "firmware_release_id": uniq("firmware_release_id"),
            "log_files": [{k: e.get(k) for k in ("id", "name", "start_timestamp")}
                          for e in entries],
        }
        if self.run.dry_run:
            return
        p = self.cfg.workspace / "logs" / day / "day_meta.json"
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(doc, ensure_ascii=False, indent=1) + "\n",
                     encoding="utf-8")
        # 版が 1 日の中で割れていたら、それ自体が課題。
        for key in ("autoware_version", "area_map_version_id", "firmware_release_id"):
            if len(doc[key]) > 1:
                self.issues.add(day, "download", "fingerprint_split",
                                f"{key} が 1 日の中で割れている: {doc[key]}")

    # -- 2. extract (Stage 1) --------------------------------------------
    def step_extract(self, day: str) -> bool:
        """セッションの bag ごとに、全群の sections で Stage 1 を回す。

        通過のあった群に置く (`phase_b_process_replay_list.sh` と同じ規則)。
        """
        if not self.groups:
            raise camp.CampaignError("区間がまだ無い")
        bags = self._bags_for_days([day])
        if not bags and not self.run.dry_run:
            # **走行が無い日は正常** (実測で 190 日中 128 日が土日・非稼働日)。
            # 課題にすると本物の異常が埋もれるので、skip として残すだけにする。
            self._record(day, "extract", camp.SKIPPED, note="この日は走行なし")
            print("  [extract] この日は走行なし")
            return True
        t0 = time.time()
        outputs: list[str] = []
        n_fail = 0
        for rid, path in bags:
            for g in sorted(self.groups):
                outdir = self.cfg.runs_dir / g
                if ((outdir / f"{rid}.passes.csv").exists()
                        and not self._forced(day, "extract")):
                    continue
                argv = self._py("sf_extract_run.py", "--bag", path,
                                "--sections", self.cfg.sections_dir / f"sections_{g}.yaml",
                                "--map", self.cfg.map_file, "--run-id", rid,
                                "-o", outdir)
                if self.cfg.vehicle_param:
                    argv += ["--vehicle-param", self.cfg.vehicle_param]
                r = self.run.run(argv, log_path=self.log_path(day, f"extract_{rid}_{g}"))
                # **`sf_extract_run.py` の exit 1 は「失敗」とは限らない。**
                # 「渡した区間を全部は見つけられなかった」でも 1 を返すので、
                # 双方向のルートでは**逆方向の走行が必ず 1 になる**。これを失敗に
                # すると毎日およそ半分が step_fail になり、`do_day()` が break して
                # aggregate 以降が走らない (2026-10-08 の実走で踏んだ)。
                # 本物の失敗は「bag が読めない」と「必須トピックが無い」だけ。
                # どの群も通らなかった走行は `_prune_runs_without_passes()` が
                # `no_loop_run` (周回外) として拾う。
                if "BagError" in (r.stderr or ""):
                    n_fail += 1
                    self.issues.add(day, "extract", "bag_unreadable",
                                    f"{rid} / {g} が exit={r.rc}", run_id=rid, group=g)
                    continue
                if "必須欠落" in (r.stdout or ""):
                    n_fail += 1
                    self.issues.add(day, "extract", "missing_topic",
                                    f"{rid}: 必須トピックが欠けている", run_id=rid)
                    continue
                if r.rc not in (0, 1):
                    n_fail += 1
                    self.issues.add(day, "extract", "step_fail",
                                    f"{rid} / {g} が exit={r.rc}", run_id=rid, group=g)
                    continue
                outputs.append(str(outdir / f"{rid}.passes.csv"))
        # 通過の無かった走行は周回外。bag が小さいのでこれで判定する (P6)。
        self._prune_runs_without_passes(day)
        el = time.time() - t0
        self._record(day, "extract", camp.OK if n_fail == 0 else camp.FAILED,
                     outputs=outputs, elapsed=el)
        n_files = sum(len(path.split(",")) for _, path in bags)
        print(f"  [extract] {len(bags)} 走行 ({n_files} ファイル) x "
              f"{len(self.groups)} 群 -> {len(outputs)} passes "
              f"({el / 60:.1f} 分, 失敗 {n_fail})")
        return n_fail == 0

    def _prune_runs_without_passes(self, day: str) -> None:
        """どの群にも通過が無い走行を数えて記録する (周回外の検出)。"""
        if self.run.dry_run:
            return
        for rid, _ in self._bags_for_days([day]):
            hit = any(camp.group_of_run(self.cfg.runs_dir / g / f"{rid}.passes.csv",
                                        {g: self.groups[g]})
                      for g in self.groups)
            if not hit:
                self.issues.add(day, "extract", "no_loop_run",
                                f"{rid}: どの群の区間も通っていない (周回外)", run_id=rid)

    # -- 3. aggregate (Stage 2) ------------------------------------------
    def step_aggregate(self, day: str) -> bool:
        t0 = time.time()
        outputs: list[str] = []
        n_fail = 0
        for g in sorted(self.groups):
            outdir = self.cfg.runs_dir / g
            # **その日の走行だけを見る。** 以前は `outdir.glob("*.passes.csv")` で
            # ディレクトリ全体を見ていたので、`--redo <day>` で `_forced` が立つと
            # **キャンペーン全体を再集計し、その全部をその日の出力として
            # state に記録**していた (2026-10-09 に 09-16 で踏んだ。1,230 件)。
            # 判定群を state から組み立てる `_run_jsons()` がそれを読むので、
            # その日の母集団が全期間に化け、日次 σ̂ が全期間 σ̂ と同じ値になる。
            ex = self.state.step(day, "extract")
            day_csv = [Path(o) for o in (ex.get("outputs") or [])
                       if str(o).startswith(str(outdir) + "/")
                       and str(o).endswith(".passes.csv")]
            if not day_csv:
                # state に extract の記録が無い / 失われている日は、**run_id の日付で絞って**
                # 拾う (`run_id` は `MMDD_hhmmss`)。
                #
                # **ディレクトリ全体を見てはいけない。** 走行ゼロの日が
                # `outdir.glob("*.passes.csv")` でキャンペーン全体を拾い、その全部を
                # その日の出力として state に記録してしまう。前方向に 1 回流すだけなら
                # 「まだ何も無い」ので無害だが、**済んだワークスペースで回し直すと
                # 最初の走行ゼロ日が 1,230 件を飲み、以降 63 日の出力が全部 0 になる**
                # (2026-10-14 のクリーン再実行で実際に踏んだ)。
                # 判定群を state から組む `_run_jsons()` がそれを読むので、
                # その日の母集団が全期間に化け、日次 σ̂ が全期間 σ̂ と同じ値になる。
                #
                # 記録が「0 本」でも拾いに行くのは、**原本の state が実態と食い違う日が
                # 実在する**ため (05-29 は `extract: この日は走行なし` なのに passes.csv が
                # 10 本あり、元の実行はこのフォールバックで拾っていた)。
                day_csv = sorted(outdir.glob(f"{day[5:7]}{day[8:10]}_*.passes.csv"))
            todo = [p for p in sorted(day_csv)
                    if self._forced(day, "aggregate")
                    or not p.with_name(p.name.replace(".passes.csv",
                                                      ".run.json")).exists()]
            if not todo and self.run.dry_run:
                todo = [outdir / f"{rid}.passes.csv"
                        for rid, _ in self._bags_for_days([day])]
            if not todo:
                continue
            argv = self._py("sf_aggregate_run.py", "--sections",
                            self.cfg.sections_dir / f"sections_{g}.yaml",
                            "--estimator", self.cfg.estimator, "-o", outdir, "-q",
                            # 走行ごとの車両メタ (地図版・車両 ID) を run.json に載せる。
                            # bag が消えても `run_meta.json` は残るので、この経路は
                            # cleanup 後の再集計でも効く。
                            "--run-meta-dir", self.cfg.bags_dir,
                            "--passes", *[str(p) for p in todo])
            r = self.run.run(argv, log_path=self.log_path(day, f"aggregate_{g}"))
            # **exit 1 は「P2 で棄却された走行がある」で、正常**
            # (`sf_aggregate_run.py` 自身がそう書いている)。双方向のルートでは
            # 逆方向の走行が必ず棄却されるので、1 を失敗にすると毎日落ちる。
            # 本物の異常は exit 2 (設定・入力が読めない)。
            if r.rc not in (0, 1):
                n_fail += 1
                self.issues.add(day, "aggregate", "step_fail", f"{g} が exit={r.rc}")
                continue
            outputs += [str(p).replace(".passes.csv", ".run.json") for p in todo
                        if Path(str(p).replace(".passes.csv", ".run.json")).exists()]
        self._check_fingerprints(day)
        el = time.time() - t0
        self._record(day, "aggregate", camp.OK if n_fail == 0 else camp.FAILED,
                     outputs=outputs, elapsed=el)
        print(f"  [aggregate] {len(outputs)} run.json ({el:.0f}s, 失敗 {n_fail})")
        return n_fail == 0

    def _check_fingerprints(self, day: str) -> None:
        """群の中で `(config_fingerprint, estimator)` が割れていないか。

        割れたら**混ぜてはいけない**ので、黙って平均される前に課題として出す。
        """
        if self.run.dry_run:
            return
        from sfagg import config as sfcfg  # noqa: PLC0415

        for g in sorted(self.groups):
            docs = []
            for p in sorted((self.cfg.runs_dir / g).glob("*.run.json")):
                try:
                    docs.append(json.loads(p.read_text(encoding="utf-8")))
                except (OSError, json.JSONDecodeError):
                    continue
            if len(sfcfg.group_runs(docs)) > 1:
                self.issues.add(day, "aggregate", "fingerprint_split",
                                f"群 {g} の中で構成が割れた: "
                                + " / ".join(sfcfg.explain_groups(docs))[:400],
                                group=g)

    # -- 4. road ---------------------------------------------------------
    def step_road(self, day: str) -> bool:
        out = self.cfg.workspace / f"road_{day}.json"
        t0 = time.time()
        # **走行が 1 本も無い日は skip。** 実データでは 191 日中 128 日が
        # 走行なし (平日のみ・土日ゼロ) で、`phase_c_weather_join.py` は
        # 突き合わせる run.json が無いと exit 1 を返す。これを失敗として
        # 記録すると `step_fail` が 100 件以上積み上がり、**本物の異常が
        # 課題一覧に埋もれる**。走行が無いのは正常系なので数えない。
        # `Path.glob()` は**ジェネレータなので常に truthy**。中身の有無を見るには
        # もう 1 段 any() が要る (これを忘れて skip が効いていなかった)。
        # `--dry-run` では run.json が無くて当たり前なので skip しない
        # (9 ステップ全部の計画を出すのが dry-run の役目)。
        if not self.run.dry_run and not any(
                any((self.cfg.runs_dir / g).glob("*.run.json"))
                for g in sorted(self.groups)):
            self._record(day, "road", camp.SKIPPED, elapsed=time.time() - t0,
                         note="run.json がまだ無い")
            print("  [road] 走行が無いので skip")
            return True
        argv = self._py("phase_c_weather_join.py",
                        "--csv", *[str(p) for p in
                                   sorted(self.cfg.weather_dir.glob("jma_*.csv"))]
                        or [str(self.cfg.weather_dir / "none.csv")],
                        "--write-road-state", out)
        for g in sorted(self.groups):
            argv += ["--runs", f"{g}={self.cfg.runs_dir / g}/*.run.json"]
        r = self.run.run(argv, log_path=self.log_path(day, "road"))
        el = time.time() - t0
        if not r.ok:
            self.issues.add(day, "road", "step_fail", f"路面判定が exit={r.rc}")
            self._record(day, "road", camp.FAILED, rc=r.rc, elapsed=el)
            return False
        # **policy.yaml から参照できる固定の名前でも置く。** `sf_decide.py` の
        # population.road_state は 1 本のパスしか受けないので、日ごとに名前が
        # 変わる road_<day>.json は policy に書けない。中身は毎回すべての走行を
        # 含む (phase_c_weather_join に全群の run.json を渡しているため) ので、
        # 最新のものがそのまま使える。
        if out.exists():
            shutil.copyfile(out, self.cfg.workspace / "road_state.json")
        self._record(day, "road", camp.OK, outputs=[str(out)], elapsed=el)
        print(f"  [road] OK ({el:.0f}s)")
        return True

    # -- 5. sigma --------------------------------------------------------
    def _run_jsons(self, group: str, days: Sequence[str]) -> list[str]:
        """その群の `*.run.json` のうち、`days` の走行だけ。

        **glob (`runs/<g>/*.run.json`) を使わない。** glob は実行時に存在する
        走行を全部拾うので、日次ループ中は「その日まで」で正しいが、
        **あとから全日を `--redo` すると全日が同じ母集団を見る**
        (181 日ぶんの σ̂ が同じ値になる)。state に残した出力から組み立てれば、
        再実行しても日次ループと同じ母集団を再現できる。

        `.run.json` を出すのは **`aggregate` 段**。`extract` 段の出力は
        `.passes.csv` なので、そちらを見ると常に空になる。
        """
        want = set(days)
        pref = str(self.cfg.runs_dir / group) + "/"
        out: list[str] = []
        for d in sorted(want):
            for o in (self.state.step(d, "aggregate").get("outputs") or []):
                if str(o).startswith(pref) and str(o).endswith(".run.json"):
                    out.append(str(o))
        return sorted(set(out))

    def step_sigma(self, day: str) -> bool:
        """群ごとに σ̂ と c(N)。ベースライン凍結前は skip。

        **2 通りの母集団で出す。**

        * `sigma_<g>_<day>.json`  —— その日までの全日。日間変動と摩耗ドリフト込み。
        * `sigma_day_<g>_<day>.json` —— その日だけ。走行間の再現性。

        実測で**全期間の sd は日内の 3.3 倍** (0.139〜0.150% 対 0.041〜0.047%)
        なので、どちらの σ̂ を見ているかを取り違えると完了条件の解釈を誤る。
        """
        t0 = time.time()
        outputs: list[str] = []
        pending = []
        upto = [d for d in self.cfg.days if d <= day]
        for g in sorted(self.groups):
            base = self.cfg.baseline_dir / f"{g}.json"
            if not base.exists() and not self.run.dry_run:
                pending.append(g)
                continue
            road = self.cfg.workspace / f"road_{day}.json"
            for tag, scope in (("", upto), ("day_", [day])):
                runs = self._run_jsons(g, scope)
                if not runs and not self.run.dry_run:
                    continue
                out = self.cfg.reports_dir / f"sigma_{tag}{g}_{day}.json"
                argv = self._py("sf_sigma_run.py", "--baseline", base,
                                "--runs",
                                *(runs or [f"{self.cfg.runs_dir / g}/*.run.json"]),
                                "--sections",
                                self.cfg.sections_dir / f"sections_{g}.yaml",
                                "--json", out)
                if road.exists() or self.run.dry_run:
                    argv += ["--road-state", road]
                r = self.run.run(argv,
                                 log_path=self.log_path(day, f"sigma_{tag}{g}"))
                if r.rc not in (0, 1):
                    self.issues.add(day, "sigma", "step_fail",
                                    f"{g}{' (日次)' if tag else ''} が exit={r.rc}")
                    continue
                outputs.append(str(out))
        el = time.time() - t0
        if pending:
            print(f"  [sigma] ベースライン未凍結のため skip: {', '.join(pending)}")
            self._record(day, "sigma", camp.SKIPPED, outputs=outputs, elapsed=el,
                         note=f"baseline 未凍結: {','.join(pending)}")
            return True
        self._record(day, "sigma", camp.OK, outputs=outputs, elapsed=el)
        # 1 群につき 2 本 (その日まで / その日だけ) 出るので、群数ではなく本数。
        print(f"  [sigma] {len(outputs)} 本 / {len(self.groups)} 群 ({el:.0f}s)")
        return True

    # -- 6. decide -------------------------------------------------------
    def _ensure_policy(self) -> None:
        """`policy.yaml` が無ければ雛形から作る (群とパスは自分のものに差し替える)。

        判定の中身 (k、min_runs、デッドバンド…) は**雛形がすべて決める**。
        キャンペーンが勝手に決めてよい値ではないので、雛形が無ければ作らない。
        """
        if self.cfg.policy_path.exists() or not self.cfg.policy_template:
            return
        import yaml  # noqa: PLC0415

        tpl = Path(self.cfg.policy_template).expanduser()
        if not tpl.exists():
            self.issues.add("-", "decide", "step_fail",
                            f"policy の雛形が無い: {tpl}")
            return
        doc = yaml.safe_load(tpl.read_text(encoding="utf-8")) or {}
        doc["groups"] = {g: {"baseline": f"baseline/{g}.json",
                             "runs": [f"runs/{g}/*.run.json"],
                             "sections": f"sections/sections_{g}.yaml"}
                         for g in sorted(self.groups)}
        doc.setdefault("population", {})["road_state"] = "road_state.json"
        self.cfg.policy_path.write_text(
            "# sf_campaign.py が " + tpl.name + " から作った。\n"
            "# 群とパスだけ差し替えてあり、判定の中身は雛形のまま。\n"
            + yaml.safe_dump(doc, allow_unicode=True, sort_keys=False),
            encoding="utf-8")
        print(f"  [decide] policy.yaml を {tpl.name} から作った")

    def step_decide(self, day: str) -> bool:
        """**dry-run 固定。** `--apply` は持たせない (計画書 §日次処理 6)。

        **判定群は「その日まで」に限る。** `policy.yaml` の `runs:` は glob なので、
        そのまま `sf_decide.py` に読ませると**実行時に存在する走行を全部拾う**。
        日次ループ中はたまたま「その日まで」と一致するが、**あとから全日を
        `--redo` すると 191 日すべてが同じ母集団で判定される**
        (実測: 全日が N=181/229・Δ −0.0955%/−0.1040% の同値になっていた。
        結果評価 §H)。`step_sigma()` が ⑤b で塞いだのと同じ穴で、decide 段には
        反映されていなかった。`_run_jsons()` の結果を `--runs <g>=<path>` で渡して塞ぐ。

        走行が 1 本も無い群には `--runs <g>=` (空) を渡す。**省くと policy の
        glob に戻ってしまう**ので、空は空として明示する。
        """
        out = self.cfg.reports_dir / f"decide_{day}.json"

        def _skip(note: str) -> bool:
            """skip して **古い出力を消す**。

            skip は「判定しなかった」であって「前回の判定が今も有効」ではない。
            残しておくと下流 (`sf_wear_trend.py` や目視) が前回の値を現在値として
            読む。2026-10-09 に実際に踏んだ —— 母集団バグを直して再集計したとき、
            走行 0 本で skip した 5 日だけ**バグ時代の Δ = −0.0955% が残った**。
            """
            print(f"  [decide] {note}")
            if not self.run.dry_run and out.exists():
                out.unlink()
            self._record(day, "decide", camp.SKIPPED, note=note)
            return True

        if not self.run.dry_run:
            self._ensure_policy()
        if not self.cfg.policy_path.exists() and not self.run.dry_run:
            return _skip("policy.yaml が無い")
        if not self.run.dry_run and not any(
                (self.cfg.baseline_dir / f"{g}.json").exists() for g in self.groups):
            return _skip("ベースライン未凍結")
        t0 = time.time()
        upto = [d for d in self.cfg.days if d <= day]
        run_args: list[str] = []
        n_runs = 0
        for g in sorted(self.groups):
            # 走行 0 本でも `--runs <g>=` を渡す (空を明示する)。dry-run でも
            # 同じ経路を通す —— ここだけ glob に戻すと、計画表示と実行で
            # 母集団が変わってしまう。
            paths = self._run_jsons(g, upto)
            n_runs += len(paths)
            run_args += [a for p in (paths or [""]) for a in ("--runs", f"{g}={p}")]
        # **どの群にも走行が無い日は判定しない。** 判定する材料が無いだけなので
        # `blocked` (= この判定群では判定できない) ですらない。`step_sigma()` が
        # 走行 0 本の日を飛ばすのと揃える。台帳とレポートに中身の無い行が
        # 191 日ぶん積むのも防ぐ。
        # **`--dry-run` では飛ばさない。** dry-run は state を読まないので
        # `_run_jsons()` が必ず空になる。ここで飛ばすと「9 ステップ全部の計画を出す」
        # という dry-run の役目が果たせない (計画書 §検証 3)。
        if not n_runs and not self.run.dry_run:
            return _skip("まだ走行が 1 本も無い")
        argv = self._py("sf_decide.py", "--policy", self.cfg.policy_path,
                        "--ledger", self.cfg.ledger_path, "--json", out,
                        "--report", self.cfg.reports_dir, "--emit-proposal",
                        "-o", self.cfg.reports_dir / f"proposal_{day}", *run_args)
        before = out.stat().st_mtime_ns if out.exists() else -1
        r = self.run.run(argv, log_path=self.log_path(day, "decide"))
        el = time.time() - t0
        # exit は action そのもの: 0 none / 1 proposed / 3 escalated / 4 blocked
        action = {0: "none", 1: "proposed", 3: "escalated", 4: "blocked"}.get(r.rc)
        # **rc=1 は両義的。** `proposed` と、Python の未捕捉例外が同じ 1 になる。
        # 落ちたのを「提案が出た」と読むと、台帳にもレポートにも嘘が残る
        # (2026-10-09 に実際に踏んだ)。**出力 json が書かれたかで見分ける。**
        wrote = (not self.run.dry_run
                 and out.exists() and out.stat().st_mtime_ns != before)
        if action is not None and not wrote and not self.run.dry_run:
            self.issues.add(day, "decide", "step_fail",
                            f"判定が exit={r.rc} を返したが {out.name} を書いていない"
                            "（例外で落ちた疑い）")
            self._record(day, "decide", camp.FAILED, rc=r.rc, elapsed=el)
            return False
        if action is None:
            self.issues.add(day, "decide", "step_fail", f"判定が exit={r.rc}")
            self._record(day, "decide", camp.FAILED, rc=r.rc, elapsed=el)
            return False
        if action == "blocked":
            self.issues.add(day, "decide", "blocked_reason",
                            "判定できない (N 不足 / 単日 / σ̂ > c(N))")
        self._record(day, "decide", camp.OK, rc=r.rc, outputs=[str(out)],
                     elapsed=el, note=action)
        print(f"  [decide] action={action} ({el:.0f}s)")
        return True

    # -- 7. report -------------------------------------------------------
    def step_report(self, day: str) -> bool:
        """`campaign_report.md` に 1 日 1 行を追記する。"""
        row = self._report_row(day)
        if not self.run.dry_run:
            p = self.cfg.report_path
            if not p.exists():
                p.write_text(
                    f"# キャンペーン `{self.cfg.name}` — 日次の記録\n\n"
                    f"> `sf_campaign.py` が 1 日 1 行で追記する。"
                    f"判定は **dry-run 固定**（`--apply` は持たせていない）。\n\n"
                    "| 日 | bag | 走行 | 群ごとの採否 | 路面 | σ̂ / c(N) | 日次 σ̂ "
                    "| Δ / デッドバンド "
                    "| action | 所要 | ピーク使用 | 課題 |\n"
                    "|---|---|---|---|---|---|---|---|---|---|---|---|\n", encoding="utf-8")
            text = p.read_text(encoding="utf-8")
            marker = f"| {day} |"
            if marker in text:   # 冪等: 同じ日の行は差し替える
                lines = [ln for ln in text.splitlines() if not ln.startswith(marker)]
                p.write_text("\n".join(lines) + "\n" + row + "\n", encoding="utf-8")
            else:
                with p.open("a", encoding="utf-8") as f:
                    f.write(row + "\n")
        self._check_section_yield(day)
        self._record(day, "report", camp.OK, outputs=[str(self.cfg.report_path)])
        print(f"  [report] 追記した")
        return True

    def _found_any(self, group: str, rid: str) -> bool:
        """その走行が、その群の区間を 1 本でも**通ったか** (`found=True` があるか)。

        Stage 1 は全群の sections で回すので、`runs/<g>/` には**逆方向の走行や
        周回外の走行の run.json も入る**。採用率の分母をこれで割ると
        「その日たまたま逆方向が多かった」が採用率の低下に化けるので、
        **その群を実際に走った走行だけ**を分母にする。
        """
        f = self.cfg.runs_dir / group / f"{rid}.passes.csv"
        try:
            with f.open(encoding="utf-8") as fh:
                r = csv.DictReader(fh)
                return any(str(row.get("found")).lower() in ("true", "1") for row in r)
        except OSError:
            return False

    def _section_yield(self, day: str) -> dict:
        """その日の群ごとの `(P2 を通った走行, その群を走った走行)`。

        **区間の採用率**そのもの。`section_days=1` で区間を決めている以上、
        「初日はたまたま通っただけ」を見張る必要があるので、日次でこれを見る。
        """
        out = {}
        for g in sorted(self.groups):
            runs = [p for p in (self.cfg.runs_dir / g).glob("*.run.json")
                    if self._run_day(p) == day
                    and self._found_any(g, p.name.split(".")[0])]
            out[g] = (len([p for p in runs if self._p2(p)]), len(runs))
        return out

    def _yield_baseline_from_sections(self) -> Optional[dict]:
        """採用率の基準を **区間を選んだときの値** から作る。

        `sections_<g>.yaml` の `meta.stage_b_rollup.<mode>` に
        「その区間集合で P2 を通った走行 / 全走行」が残っている。
        **区間はその比率で採られた**のだから、期待される採用率はこれ。

        日次の 1 日目を基準にすると、たまたま走行が 3 本しか無い日に当たって
        1/3 = 33% のような値で凍結される（実測で踏んだ）。
        """
        import yaml  # noqa: PLC0415

        rate, n = {}, {}
        for g in sorted(self.groups):
            p = self.cfg.sections_dir / f"sections_{g}.yaml"
            if not p.exists():
                continue
            try:
                m = (yaml.safe_load(p.read_text(encoding="utf-8")) or {}).get("meta", {})
            except (OSError, ValueError):
                continue
            r = m.get("stage_b_rollup") or {}
            blk = r.get(str(r.get("mode") or "and")) or {}
            tot, ok = r.get("n_runs"), blk.get("runs_passing_p2")
            if not tot or ok is None:
                continue
            rate[g], n[g] = float(ok) / float(tot), int(tot)
        if not rate:
            return None
        return {"day": "区間定義時", "rate": rate, "n": n,
                "source": "sections_<g>.yaml の stage_b_rollup"}

    def _check_section_yield(self, day: str) -> None:
        """採用率が落ちていないか (`section_days=1` の安全網)。**測定は止めない。**

        区間を 1 日で決めるのは実測の裏づけがある (Stage B の rollup は `and` な
        ので走行を足しても区間は増えず、経路上の候補は群ごとに 4 本しか無い) が、
        **その 1 日が異常な日だった**場合だけは K を増やさないと分からない。
        そこを日数ではなくこの QC で見る —— 初日の採用率を凍結し、そこから
        `section_yield_drop_pt` 以上落ちるか、`section_yield_min` 未満が 2 日
        続いたら課題に出す。地図版の扱いと同じで、記録して続ける。
        """
        if self.run.dry_run:
            return
        today = {g: (ok, n) for g, (ok, n) in self._section_yield(day).items() if n}
        if not today:
            return
        f = self.cfg.sections_dir / "section_yield_baseline.json"
        base = {}
        if f.exists():
            try:
                base = json.loads(f.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                base = {}
        if not base.get("rate"):
            base = self._yield_baseline_from_sections() or {
                "day": day, "rate": {g: ok / n for g, (ok, n) in today.items()},
                "n": {g: n for g, (_ok, n) in today.items()}}
            f.write_text(json.dumps(base, ensure_ascii=False, indent=1) + "\n",
                         encoding="utf-8")
            print("  [report] 採用率の基準を凍結した: "
                  + " / ".join(f"{g} {base['rate'][g]:.0%} ({base['n'][g]} 本)"
                               for g in sorted(base["rate"]))
                  + f"  [{base.get('source', 'この日')}]")
            return
        low = base.setdefault("low_streak", {})
        for g, (ok, n) in sorted(today.items()):
            # **走行が少ない日は数えない。** 3 本で 1/3 のような値は
            # 二項のばらつきそのもので、区間の劣化とは区別できない
            # (実測: g1 の採用率は 20〜100% の間で日ごとに振れる)。
            if n < self.cfg.bootstrap.section_yield_min_runs:
                continue
            rate = ok / n
            ref = base["rate"].get(g)
            lim = self.cfg.bootstrap.section_yield_min
            low[g] = (low.get(g, 0) + 1) if rate < lim else 0
            if ref is not None and ref - rate >= self.cfg.bootstrap.section_yield_drop_pt:
                self.issues.add(day, "report", "section_yield_drop",
                                f"{g}: 採用率 {rate:.0%} ({ok}/{n})。"
                                f"初日 {ref:.0%} から {100 * (ref - rate):.0f} pt 落ちた",
                                group=g, rate=rate, baseline_rate=ref)
            elif low[g] >= 2:
                self.issues.add(day, "report", "section_yield_drop",
                                f"{g}: 採用率 {rate:.0%} ({ok}/{n}) が "
                                f"{lim:.0%} 未満で {low[g]} 日続いている",
                                group=g, rate=rate, streak=low[g])
        f.write_text(json.dumps(base, ensure_ascii=False, indent=1) + "\n",
                     encoding="utf-8")

    def _report_row(self, day: str) -> str:
        st = (self.state.doc["days"].get(day) or {})
        elapsed = sum(float(v.get("elapsed_s") or 0) for v in st.values())
        # **bag は消えている前提で数える。** `keep_bags: false` だと cleanup 後に
        # bag ファイルが無くなるので、`_bags_for_days()` は 0 を返す。あとから
        # report をやり直したときに実測値が 0 に書き換わってしまうので、
        # 走行ごとに残る `run_meta.json` の数を使う (これが「その日に取った走行」)。
        n_bags = len(self._bags_for_days([day]))
        kept = (self.cfg.bags_dir / day)
        if kept.is_dir():
            n_bags = max(n_bags, sum(1 for _ in kept.glob("*/run_meta.json")))
        road = self._road_state()
        verdicts: dict = {}
        for rid, info in road.items():
            if str(info.get("day")) == day:
                v = str(info.get("verdict"))
                verdicts[v] = verdicts.get(v, 0) + 1
        yields = self._section_yield(day)
        per_group = [f"{g} {ok}/{n}" for g, (ok, n) in sorted(yields.items())]
        # 「走行」列は**周回内の本数** = どれかの群を走った走行。群ごとの分母の
        # 和ではない (両方の群を通る走行があれば二重に数えてしまう)。
        in_loop = set()
        for g in sorted(self.groups):
            for p in (self.cfg.runs_dir / g).glob("*.run.json"):
                rid = p.name.split(".")[0]
                if self._run_day(p) == day and self._found_any(g, rid):
                    in_loop.add(rid)
        n_runs = len(in_loop)
        sigma = self._sigma_summary(day)
        sigma_day = self._sigma_summary(day, tag="day_")
        decide = str(st.get("decide", {}).get("note") or "—")
        issues_today = len([i for i in self.issues.read() if i.get("day") == day])
        free = camp.free_gb(self.cfg.workspace)
        return (f"| {day} | {n_bags} | {n_runs} | {' / '.join(per_group) or '—'} "
                f"| {', '.join(f'{k} {v}' for k, v in sorted(verdicts.items())) or '—'} "
                f"| {sigma} | {sigma_day} | {self._delta_summary(day)} | {decide} "
                f"| {elapsed / 60:.1f} 分 | {'' if free is None else f'空き {free:.0f} GB'} "
                f"| {issues_today} |")

    def _run_day(self, run_json: Path) -> str:
        return self._day_of_run(run_json.name.split(".")[0])

    def _day_of_run(self, rid: str) -> str:
        """走行 ID -> 日付 `YYYY-MM-DD`。

        第 1 の材料は `road_*.json` だが、**`road` 段より前は空になる**。
        そのまま空を返すと「区間定義日をベースラインから外す」フィルタが
        素通りし、レポートの件数もどの日にも計上されない。
        run_id は `MMDD_hhmmss` なので、`cfg.days` の中で月日が一致する日に
        当てれば年も決まる (同じ月日が 2 度来ることは期間内に無い)。
        """
        day = str((self._road_state().get(rid) or {}).get("day") or "")
        if day:
            return day
        mmdd = rid[:4]
        if len(mmdd) == 4 and mmdd.isdigit():
            for d in self.cfg.days:
                if d[5:7] + d[8:10] == mmdd:
                    return d
        return ""

    def _p2(self, run_json: Path) -> bool:
        try:
            return bool(json.loads(run_json.read_text(encoding="utf-8"))
                        .get("p2_verdict"))
        except (OSError, json.JSONDecodeError):
            return False

    # ★ σ̂ / c(N) / Δ / デッドバンドは **`evaluation` の下に、割合 (無次元) で**
    #   入っている (`sf_sigma_run.py` / `sf_decide.py` の出力はどちらも同じ形)。
    #   以前は最上位の `sigma_run_pct` などを見ていたので、**どの日も空欄**だった。
    @staticmethod
    def _eval_of(path: Path, group: Optional[str] = None) -> dict:
        try:
            d = json.loads(Path(path).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return {}
        if group is not None:
            d = (d.get("groups") or {}).get(group) or {}
        ev = d.get("evaluation")
        return ev if isinstance(ev, dict) else {}

    def _sigma_summary(self, day: str, tag: str = "") -> str:
        """`tag=""` はその日までの全日、`tag="day_"` はその日だけの母集団。

        2 つは**別物**。実測で全期間 sd は日内の 3.3 倍 (0.139〜0.150% 対
        0.041〜0.047%) で、全期間側には日間変動と摩耗ドリフトが乗っている。
        日次側は走行間の再現性で、`n_base: auto` が N_base を決めるのに使う量と
        同じ土俵。
        """
        parts = []
        for g in sorted(self.groups):
            ev = self._eval_of(self.cfg.reports_dir / f"sigma_{tag}{g}_{day}.json")
            s = ev.get("sigma_used")
            c = ev.get("c_n")
            # **判定群が空なら σ̂ を出さない。** 路面フィルタで全走行が落ちた日
            # (雨中など) でも `sigma_used` にはベースライン側の値が残るので、
            # そのまま出すと「その日の再現性」に見えてしまう。
            if s is None or not ev.get("n"):
                continue
            parts.append(f"{g} {float(s) * 100:.4f}%"
                         + (f" / {float(c) * 100:.4f}%" if c is not None else "")
                         + ("" if ev.get("point_ok") else " ✗"))
        return " ; ".join(parts) or "—"

    def _delta_summary(self, day: str) -> str:
        p = self.cfg.reports_dir / f"decide_{day}.json"
        if not p.exists():
            return "—"
        parts = []
        for g in sorted(self.groups):
            ev = self._eval_of(p, g)
            delta, band = ev.get("delta"), ev.get("dead_band")
            if delta is None:
                continue
            parts.append(f"{g} {float(delta) * 100:+.4f}%"
                         + (f" / ±{float(band) * 100:.4f}%" if band is not None else ""))
        return " ; ".join(parts) or "—"

    # -- 8. cleanup ------------------------------------------------------
    def step_cleanup(self, day: str) -> bool:
        """`keep_bags=false` なら bag を消す。passes / trace は残るので再集計できる。"""
        d = self.cfg.bags_dir / day
        if self.cfg.keep_bags:
            self._record(day, "cleanup", camp.SKIPPED, note="keep_bags=true")
            print("  [cleanup] keep_bags=true なので残す")
            return True
        n = 0
        freed = 0
        if d.exists() and not self.run.dry_run:
            for p in list(d.rglob("*.mcap")) + list(d.rglob("*.db3")):
                freed += p.stat().st_size
                p.unlink()
                n += 1
        self._record(day, "cleanup", camp.OK, note=f"{n} ファイル削除")
        print(f"  [cleanup] {n} ファイル削除 ({freed / 1e9:.1f} GB)")
        return True


# ---------------------------------------------------------------------------
# --status
# ---------------------------------------------------------------------------
def print_status(cfg: camp.CampaignConfig, state: camp.CampaignState,
                 issues: camp.IssueLog) -> None:
    print(f"キャンペーン {cfg.name}   {cfg.days[0]} 〜 {cfg.days[-1]} "
          f"({len(cfg.days)} 日)")
    print(f"作業ディレクトリ {cfg.workspace}")
    print(f"\n立ち上げ: "
          + " / ".join(f"{k}={state.phase(k).get('status', 'pending')}"
                       for k in camp.SETUP_PHASES))
    head = "日          " + " ".join(f"{s[:4]:>5s}" for s in camp.DAY_STEPS)
    print(f"\n{head}")
    mark = {camp.OK: "  ok ", camp.FAILED: " FAIL", camp.SKIPPED: " skip",
            camp.PENDING: "   . "}
    n_done = 0
    for day in cfg.days:
        cells = [mark.get(state.status(day, s), "   ? ") for s in camp.DAY_STEPS]
        if all(state.done(day, s) for s in camp.DAY_STEPS):
            n_done += 1
        print(f"{day}  " + " ".join(cells))
    print(f"\n完了 {n_done} / {len(cfg.days)} 日")
    h = issues.histogram()
    print(f"\n課題 {sum(h.values())} 件" + ("" if h else " (なし)"))
    for kind, n in h.items():
        print(f"  {n:4d}  {kind}")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="キャンペーンの日次自動処理 (実装 #13)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--config", required=True, type=Path, help="campaign_<name>.yaml")
    ap.add_argument("--workspace", type=Path, default=None,
                    help="作業ディレクトリ (既定は yaml の workspace)")
    ap.add_argument("--days", nargs="+", default=None, metavar="DAY",
                    help="この日だけ回す (glob 可)")
    ap.add_argument("--until", default=None, metavar="DAY", help="この日までで止める")
    ap.add_argument("--from-step", default=None, choices=camp.DAY_STEPS,
                    help="このステップから始める")
    ap.add_argument("--redo", action="append", default=None, metavar="DAY[:STEP]",
                    help="state を消してやり直す (複数可)")
    ap.add_argument("--dry-run", action="store_true",
                    help="実行せずに、呼ぶコマンドを並べるだけ")
    ap.add_argument("--status", action="store_true", help="進捗と課題の集計を出す")
    ap.add_argument("--stop-on-fail", action="store_true",
                    help="1 日が失敗したら止める (既定は記録して翌日へ)")
    ap.add_argument("--skip-setup", action="store_true",
                    help="区間定義とベースラインを飛ばす (済んでいる前提)")
    ap.add_argument("--allow-identity-change", action="store_true",
                    help="watch.on_change=stop でも、同一性が変わった日を止めずに続ける")
    ap.add_argument("--no-bbox", action="store_true",
                    help="区間 bbox で絞らず 1 日分すべてを取る "
                         "(δ の測り直しなど、走行まるごとが要るとき)")
    ap.add_argument("--no-lock", action="store_true", help="flock を使わない")
    ap.add_argument("--slow-step-min", type=float, default=30.0,
                    help="これを超えた段を slow_step として課題に出す [分]")
    return ap


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    install_signal_handlers()
    try:
        cfg = camp.CampaignConfig.load(args.config, args.workspace)
    except (camp.CampaignError, ValueError) as e:
        print(f"エラー: {e}", file=sys.stderr)
        return 2

    cfg.mkdirs()
    state = camp.CampaignState.load(cfg.state_path)
    issues = camp.IssueLog(cfg.issues_path, dry_run=args.dry_run)

    if args.status:
        print_status(cfg, state, issues)
        return 0

    try:
        days = camp.select_days(cfg.days, args.days, args.until)
        steps = camp.steps_from(args.from_step)
        forced: set = set()
        for spec in (args.redo or []):
            day, step = camp.parse_redo(spec)
            if step in camp.SETUP_PHASES:
                state.doc["phases"].pop(step, None)
                # **`forced` にも入れる。** state を消すだけだと、各段の
                # 「出力があれば skip」で黙って飛ばされる (日次段で 10-08 に
                # 踏んだのと同じ穴)。頼んだやり直しが起きないのが一番たちが悪い。
                forced.add((day, step))
                print(f"やり直す: 立ち上げ段 {step}  (出力があっても作り直す)")
                continue
            # state を消し、**出力があっても作り直す**ことを覚えておく。
            state.clear(day, step)
            forced.add((day, step))
            print(f"やり直す: {day}{':' + step if step else ' (全ステップ)'}"
                  "  (出力があっても作り直す)")
        if args.redo and not args.dry_run:
            state.save()
    except camp.CampaignError as e:
        print(f"エラー: {e}", file=sys.stderr)
        return 2

    if args.allow_identity_change:
        cfg = replace(cfg, watch=camp.Watch(expect=cfg.watch.expect,
                                            on_change="record"))
    runner = camp.Runner(dry_run=args.dry_run)
    c = Campaign(cfg, runner, state, issues, stop_on_fail=args.stop_on_fail,
                 slow_step_s=args.slow_step_min * 60, forced=forced,
                 no_bbox=args.no_bbox)

    print(f"キャンペーン {cfg.name}: {len(days)} 日 x {len(steps)} ステップ"
          + ("  [dry-run]" if args.dry_run else ""))

    rc = 0
    try:
        with Lock(cfg.lock_path, enabled=not args.no_lock and not args.dry_run):
            if not args.skip_setup:
                # 区間定義とベースラインは、済んでいなければ**止める**
                # (未完了のまま日次に進むと母集団が作れない)。
                # δ は区間より先。sections.yaml に書けるのが Stage B の段だけなので、
                # ここで測っておかないと「δ 無しの区間」が凍結されてしまう。
                if not c.phase_delta() and not args.dry_run:
                    print("δ を測れなかったので中断", file=sys.stderr)
                    return 1
                if not c.phase_sections() and not args.dry_run:
                    print("区間定義が終わっていないので中断", file=sys.stderr)
                    return 1
                c.phase_baseline()
            for day in days:
                if not c.do_day(day, steps):
                    rc = 1
            if not args.skip_setup:
                # 日次で走行が増えたので、保留だったベースラインを再試行する。
                c.phase_baseline()
    except camp.CampaignError as e:
        print(f"エラー: {e}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        # ここに来たということは lock の `__exit__` が走っている (= lock は外れた)。
        if not args.dry_run:
            state.save()
        print("\n中断された。済んだところまで state に残した。"
              "同じコマンドで再開できる。", file=sys.stderr)
        return 1

    if args.dry_run:
        print(f"\n[dry-run] 呼ぶコマンド {len(runner.planned)} 本")
    else:
        print_status(cfg, state, issues)
    return rc


if __name__ == "__main__":
    sys.exit(main())
