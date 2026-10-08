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
import datetime as dt
import json
import signal
import sys
import time
from dataclasses import replace
from pathlib import Path
from typing import Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import campaign as camp  # noqa: E402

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
                 forced: Optional[set] = None) -> None:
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
    # 立ち上げ 1 — 区間定義
    # ==================================================================
    def phase_sections(self) -> bool:
        """Stage A -> 群分け -> Stage B。先頭 K 日の走行で 1 回だけ。"""
        print("\n=== 区間定義 (Stage A/B) ===")
        if self.state.phase_done("sections") and self.groups:
            print(f"  済み: {', '.join(self.groups)}")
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
                return False

        # 群は campaign.yaml が決めていればそれを使う (計画書 §フェーズ 1)。
        if self.cfg.bootstrap.groups:
            self.groups = dict(self.cfg.bootstrap.groups)
            print(f"  群は campaign.yaml の指定を使う: {', '.join(self.groups)}")
        else:
            print("  ! 群の自動決定は未実装。campaign.yaml に bootstrap.groups を書くこと")
            self.issues.add("-", "sections", "no_sections",
                            "群の自動決定が未実装なので bootstrap.groups が要る")
            self.state.record_phase("sections", camp.FAILED,
                                    note="bootstrap.groups が無い")
            return False

        bags = self._bags_for_days(self.cfg.section_days)
        if not bags and not self.run.dry_run:
            self.issues.add("-", "sections", "no_loop_run",
                            f"区間定義に使う {len(self.cfg.section_days)} 日の bag が無い")
            self.state.record_phase("sections", camp.FAILED)
            return False

        made = []
        for g in sorted(self.groups):
            out = self.cfg.sections_dir / f"sections_{g}.yaml"
            if out.exists():
                made.append(str(out))
                continue
            argv = self._py("rescore_sf_sections_arc.py", cand,
                            "--map", self.cfg.map_file, "-o", out,
                            "--pass-report", self.cfg.sections_dir / f"passes_{g}.csv")
            for rid, path in bags:
                argv += ["--bag", f"{rid}={path}"]
            r = self.run.run(argv, log_path=self.cfg.workspace / "logs" / f"stage_b_{g}.log")
            if not r.ok and not self.run.dry_run:
                self.issues.add("-", "sections", "step_fail", f"Stage B ({g}) exit={r.rc}")
                continue
            if out.exists() and not camp.sections_of(out):
                self.issues.add("-", "sections", "no_sections",
                                f"群 {g} の区間が 0 本。この群は止める")
                continue
            made.append(str(out))
        self.state.record_phase("sections", camp.OK if made else camp.FAILED,
                                outputs=made)
        if not self.run.dry_run:
            self.state.save()
            self.groups = camp.discover_groups(self.cfg.sections_dir) or self.groups
        return bool(made) or self.run.dry_run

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
        all_frozen = True
        for g in sorted(self.groups):
            out = self.cfg.baseline_dir / f"{g}.json"
            if out.exists():
                print(f"  {g}: 凍結済み {out.name}")
                continue
            runs = self._runs_for_baseline(g)
            ok, why = camp.baseline_ready(runs, self.cfg.bootstrap.n_base,
                                          self.cfg.bootstrap.baseline_min_days)
            if not ok:
                print(f"  {g}: 保留 ({why})")
                self.issues.add("-", "baseline", "baseline_pending", f"{g}: {why}")
                all_frozen = False
                continue
            argv = self._py("sf_sigma_run.py", "--write-baseline", out,
                            "--label", g, "--baseline-runs",
                            *[r["path"] for r in runs])
            r = self.run.run(argv, log_path=self.cfg.workspace / "logs" / f"baseline_{g}.log")
            if not r.ok and not self.run.dry_run:
                self.issues.add("-", "baseline", "step_fail",
                                f"ベースライン ({g}) exit={r.rc}")
                all_frozen = False
                continue
            print(f"  {g}: 凍結した ({len(runs)} 本)")
        self.state.record_phase("baseline", camp.OK if all_frozen else camp.PENDING)
        if not self.run.dry_run:
            self.state.save()
        return all_frozen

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
            day = str(info.get("day") or "")
            if day and day in set(self.cfg.section_days):
                continue
            out.append({"run_id": rid, "path": str(p), "day": day,
                        "verdict": info.get("verdict", "乾"),
                        "p2": bool(doc.get("p2_verdict", False))})
        return out

    def _road_state(self) -> dict:
        """これまでに書いた road_*.json を 1 つにまとめる。"""
        merged: dict = {}
        for p in sorted(self.cfg.workspace.glob("road_*.json")):
            try:
                merged.update((json.loads(p.read_text(encoding="utf-8"))
                               .get("runs") or {}))
            except (OSError, json.JSONDecodeError):
                continue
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
            self._search(day, self._bbox())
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

        # 地図版はサーバ側で絞れないのでここで弾く。1 日の中で混ざる日がある。
        want_map = self._want_map_version(all_entries)
        all_entries, dropped = camp.filter_by_map_version(all_entries, want_map)
        if dropped:
            self.issues.add(day, "download", "map_version_mismatch",
                            f"期待と違う地図版の log-file を {len(dropped)} 件外した "
                            f"(期待 {want_map} / 実際 "
                            f"{sorted({str(e.get('area_map_version_id')) for e in dropped})})")
        if not all_entries:
            self._record(day, "download", camp.SKIPPED, elapsed=time.time() - t0,
                         note="期待する地図版の走行が無い")
            print("  [download] 期待する地図版の走行が無い")
            return True

        self._check_identity(day, all_entries)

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
        hit_ids = ({e["id"] for e in self._search(day, self._bbox())}
                   if self._bbox() else None)
        rc_all, n_req, n_sess = 0, 0, 0
        for sess in sessions:
            dest = dest_day / sess.run_id
            if (dest.exists() and any(dest.rglob("*.mcap"))
                    and not self._forced(day, "download")):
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
            ok = True
            for i, part in enumerate(reqs):
                n_req += 1
                r = self.run.run(camp.pull_argv(self.cfg, part, dest),
                                 log_path=self.log_path(
                                     day, f"download_{sess.run_id}_{i}"))
                if not r.ok:
                    rc_all, ok = r.rc, False
                    self.issues.add(day, "download", "download_fail",
                                    f"{sess.run_id} の要求 {i + 1}/{len(reqs)} が "
                                    f"exit={r.rc} ({len(part)} 本): {r.stderr[:200]}",
                                    run_id=sess.run_id)
            self._write_run_meta(day, sess, reqs, hit_ids, integ, dest, ok)

        el = time.time() - t0
        got = len(list(dest_day.rglob("*.mcap")))
        self._record(day, "download", camp.OK if rc_all == 0 else camp.FAILED,
                     rc=rc_all, outputs=[str(dest_day)], elapsed=el)
        print(f"  [download] 走行 {n_sess} 本 / 要求 {n_req} 回 -> {got} ファイル "
              f"({el / 60:.1f} 分)")
        return rc_all == 0

    # -- download の小道具 ------------------------------------------------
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
            kind = ("vehicle_id_changed" if line.startswith("vehicle_id")
                    else "identity_change")
            self.issues.add(day, "download", kind, line)
            print(f"  ! 同一性の変化: {line}")
        if self.cfg.watch.on_change == "stop" and camp.compare_identity(base, today):
            raise camp.CampaignError(
                "watch.on_change=stop なので中断する (--allow-identity-change で続行)")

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

    def _bbox(self):
        for g in sorted(self.groups):
            b = camp.sections_bbox(self.cfg.sections_dir / f"sections_{g}.yaml")
            if b:
                return b
        return None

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

    def _write_day_meta(self, day: str, entries: Sequence[dict], bbox) -> None:
        """取得日ごとのメタ。**版の 3 項目**を毎回残す (Phase D §10.5 (b))。"""
        def uniq(key):
            return sorted({str(e.get(key)) for e in entries if e.get(key)})

        doc = {
            "day": day, "n_log_files": len(entries),
            "geo_bbox": list(bbox) if bbox else None,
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
                if not r.ok:
                    n_fail += 1
                    kind = ("bag_unreadable" if "BagError" in (r.stderr or "")
                            else "step_fail")
                    self.issues.add(day, "extract", kind,
                                    f"{rid} / {g} が exit={r.rc}", run_id=rid, group=g)
                    continue
                if "必須欠落" in (r.stdout or ""):
                    self.issues.add(day, "extract", "missing_topic",
                                    f"{rid}: 必須トピックが欠けている", run_id=rid)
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
            todo = [p for p in sorted(outdir.glob("*.passes.csv"))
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
                            "--passes", *[str(p) for p in todo])
            r = self.run.run(argv, log_path=self.log_path(day, f"aggregate_{g}"))
            if not r.ok:
                n_fail += 1
                self.issues.add(day, "aggregate", "step_fail", f"{g} が exit={r.rc}")
                continue
            outputs += [str(p).replace(".passes.csv", ".run.json") for p in todo]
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
        self._record(day, "road", camp.OK, outputs=[str(out)], elapsed=el)
        print(f"  [road] OK ({el:.0f}s)")
        return True

    # -- 5. sigma --------------------------------------------------------
    def step_sigma(self, day: str) -> bool:
        """群ごとに σ̂ と c(N)。ベースライン凍結前は skip。"""
        t0 = time.time()
        outputs: list[str] = []
        pending = []
        for g in sorted(self.groups):
            base = self.cfg.baseline_dir / f"{g}.json"
            if not base.exists() and not self.run.dry_run:
                pending.append(g)
                continue
            out = self.cfg.reports_dir / f"sigma_{g}_{day}.json"
            argv = self._py("sf_sigma_run.py", "--baseline", base,
                            "--runs", f"{self.cfg.runs_dir / g}/*.run.json",
                            "--sections", self.cfg.sections_dir / f"sections_{g}.yaml",
                            "--json", out)
            road = self.cfg.workspace / f"road_{day}.json"
            if road.exists() or self.run.dry_run:
                argv += ["--road-state", road]
            r = self.run.run(argv, log_path=self.log_path(day, f"sigma_{g}"))
            if r.rc not in (0, 1):
                self.issues.add(day, "sigma", "step_fail", f"{g} が exit={r.rc}")
                continue
            outputs.append(str(out))
        el = time.time() - t0
        if pending:
            print(f"  [sigma] ベースライン未凍結のため skip: {', '.join(pending)}")
            self._record(day, "sigma", camp.SKIPPED, outputs=outputs, elapsed=el,
                         note=f"baseline 未凍結: {','.join(pending)}")
            return True
        self._record(day, "sigma", camp.OK, outputs=outputs, elapsed=el)
        print(f"  [sigma] {len(outputs)} 群 ({el:.0f}s)")
        return True

    # -- 6. decide -------------------------------------------------------
    def step_decide(self, day: str) -> bool:
        """**dry-run 固定。** `--apply` は持たせない (計画書 §日次処理 6)。"""
        if not self.cfg.policy_path.exists() and not self.run.dry_run:
            print("  [decide] policy.yaml が無いので skip")
            self._record(day, "decide", camp.SKIPPED, note="policy.yaml が無い")
            return True
        if not self.run.dry_run and not any(
                (self.cfg.baseline_dir / f"{g}.json").exists() for g in self.groups):
            print("  [decide] ベースライン未凍結のため skip")
            self._record(day, "decide", camp.SKIPPED, note="baseline 未凍結")
            return True
        out = self.cfg.reports_dir / f"decide_{day}.json"
        t0 = time.time()
        argv = self._py("sf_decide.py", "--policy", self.cfg.policy_path,
                        "--ledger", self.cfg.ledger_path, "--json", out,
                        "--report", self.cfg.reports_dir, "--emit-proposal",
                        "-o", self.cfg.reports_dir / f"proposal_{day}")
        r = self.run.run(argv, log_path=self.log_path(day, "decide"))
        el = time.time() - t0
        # exit は action そのもの: 0 none / 1 proposed / 3 escalated / 4 blocked
        action = {0: "none", 1: "proposed", 3: "escalated", 4: "blocked"}.get(r.rc)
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
                    "| 日 | bag | 走行 | 群ごとの採否 | 路面 | σ̂ / c(N) | Δ / デッドバンド "
                    "| action | 所要 | ピーク使用 | 課題 |\n"
                    "|---|---|---|---|---|---|---|---|---|---|---|\n", encoding="utf-8")
            text = p.read_text(encoding="utf-8")
            marker = f"| {day} |"
            if marker in text:   # 冪等: 同じ日の行は差し替える
                lines = [ln for ln in text.splitlines() if not ln.startswith(marker)]
                p.write_text("\n".join(lines) + "\n" + row + "\n", encoding="utf-8")
            else:
                with p.open("a", encoding="utf-8") as f:
                    f.write(row + "\n")
        self._record(day, "report", camp.OK, outputs=[str(self.cfg.report_path)])
        print(f"  [report] 追記した")
        return True

    def _report_row(self, day: str) -> str:
        st = (self.state.doc["days"].get(day) or {})
        elapsed = sum(float(v.get("elapsed_s") or 0) for v in st.values())
        n_bags = len(self._bags_for_days([day]))
        road = self._road_state()
        verdicts: dict = {}
        for rid, info in road.items():
            if str(info.get("day")) == day:
                v = str(info.get("verdict"))
                verdicts[v] = verdicts.get(v, 0) + 1
        per_group = []
        n_runs = 0
        for g in sorted(self.groups):
            n = len([p for p in (self.cfg.runs_dir / g).glob("*.run.json")
                     if self._run_day(p) == day])
            ok = len([p for p in (self.cfg.runs_dir / g).glob("*.run.json")
                      if self._run_day(p) == day and self._p2(p)])
            n_runs = max(n_runs, n)
            per_group.append(f"{g} {ok}/{n}")
        sigma = self._sigma_summary(day)
        decide = str(st.get("decide", {}).get("note") or "—")
        issues_today = len([i for i in self.issues.read() if i.get("day") == day])
        free = camp.free_gb(self.cfg.workspace)
        return (f"| {day} | {n_bags} | {n_runs} | {' / '.join(per_group) or '—'} "
                f"| {', '.join(f'{k} {v}' for k, v in sorted(verdicts.items())) or '—'} "
                f"| {sigma} | {self._delta_summary(day)} | {decide} "
                f"| {elapsed / 60:.1f} 分 | {'' if free is None else f'空き {free:.0f} GB'} "
                f"| {issues_today} |")

    def _run_day(self, run_json: Path) -> str:
        return (self._road_state().get(run_json.name.split(".")[0]) or {}).get("day", "")

    def _p2(self, run_json: Path) -> bool:
        try:
            return bool(json.loads(run_json.read_text(encoding="utf-8"))
                        .get("p2_verdict"))
        except (OSError, json.JSONDecodeError):
            return False

    def _sigma_summary(self, day: str) -> str:
        parts = []
        for g in sorted(self.groups):
            p = self.cfg.reports_dir / f"sigma_{g}_{day}.json"
            if not p.exists():
                continue
            try:
                d = json.loads(p.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                continue
            s = d.get("sigma_run_pct") or d.get("sigma_hat_pct")
            c = d.get("c_n_pct") or d.get("c_N_pct")
            if s is not None:
                parts.append(f"{g} {float(s):.4f}%"
                             + (f" / {float(c):.4f}%" if c is not None else ""))
        return " ; ".join(parts) or "—"

    def _delta_summary(self, day: str) -> str:
        p = self.cfg.reports_dir / f"decide_{day}.json"
        if not p.exists():
            return "—"
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return "—"
        parts = []
        for g, v in sorted((d.get("groups") or {}).items()):
            delta = v.get("delta_pct")
            band = v.get("deadband_pct") or v.get("k_sigma_eff_pct")
            if delta is not None:
                parts.append(f"{g} {float(delta):+.4f}%"
                             + (f" / ±{float(band):.4f}%" if band is not None else ""))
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
                print(f"やり直す: 立ち上げ段 {step}")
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
                 slow_step_s=args.slow_step_min * 60, forced=forced)

    print(f"キャンペーン {cfg.name}: {len(days)} 日 x {len(steps)} ステップ"
          + ("  [dry-run]" if args.dry_run else ""))

    rc = 0
    try:
        with Lock(cfg.lock_path, enabled=not args.no_lock and not args.dry_run):
            if not args.skip_setup:
                # 区間定義とベースラインは、済んでいなければ**止める**
                # (未完了のまま日次に進むと母集団が作れない)。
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
