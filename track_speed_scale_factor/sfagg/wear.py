"""sfagg.wear — キャンペーン出力から「経時トレンド」を読む層。

資料: docs/localization/campaign/campaign_result_evaluation.md

`sfagg.decide` が **1 回の判定**（ベースライン対判定群）を担うのに対し、ここは
**半年の並び**を担う。扱うのは 3 つ:

    段差 (step)   整備イベントのような離散変化。前後の窓で Welch 検定
    傾き (slope)  摩耗。**暦日ではなく累積走行距離**に対して回帰する
    日内 (within) 暖機ドリフト。日平均を引いた偏差で見る（季節・地図・摩耗が落ちる）

**原因の型は「% が揃うか、絶対量が揃うか」で分かれる**（結果評価 §C）。
区間長 D が違う複数区間で同じ段差を見たとき:

    場所固定のオフセット変化（工事・遮蔽・地図）  x̂ への効きは Δ/D → **絶対量**が揃う
    δ（stamp オフセット）の変化                   ∝ Δv/D       → 同じく 1/D 依存
    車輪側の乗算的変化（タイヤ・適用 SF）          一定比        → **%** が揃う

この判別が `step_identity()`。段差が出たら必ず通すこと。

**季節気温を「暦日」と同居させてはいけない**（結果評価 §G）。日付・地図エポックと交絡していて、
摩耗の傾きを食う。

**ただし「気温をモデルに入れるな」ではない**（2026-10-13 に改訂）。
`docs/localization/report/investigations/wear_slope_temperature_confound.md` のとおり、
**符号が反転する 2 区間（前半は気温が距離とともに上がり、後半は下がる）をまたぐ共通係数**
なら距離と分離できる。βT ≈ **+0.09 %/10K** は実在し、窓長掃引・窓位置掃引で**車輪側**と確定した。
これを入れないと前半の傾きが +0.04 %/1,000 km と公称摩耗 −0.05 の逆向きに出る。
判定側の補正は `sfagg.decide.apply_temp_correction`（`policy.yaml` の
`population.temperature_correction` で切り替え）。
"""

from __future__ import annotations

import csv
import datetime as _dt
import glob
import json
import math
import os
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Iterable, Optional, Sequence

from . import runmeta              # 走行ごとの車両側メタ (車両 ID・地図版・Autoware 版)
from .decide import DRY_VERDICTS   # 路面の正本は判定系。**ここで別定義しない**

# 路面方針。語彙は `sfagg.decide` / `sf_sigma_run.py` と同じ。
#   default  乾 + 要注意（雨中・ウェットを落とす）
#   strict   乾のみ
#   all      全部残す（比較用。段差検定や回帰には使わない）
#
# **以前ここは `WET_VERDICTS = ("雨中",)` で雨中しか落としていなかった**ため、
# 経時トレンドだけが濡れた路面を集計に入れていた（2026-10-09 に是正）。降雨の効果は
# 実測で x̂ に +0.09% 乗る（`sfagg/campaign.py` の baseline_usable 注記）ので、
# 判定系と同じ母集団で見ないと段差も傾きもその分だけ動く。
ROAD_POLICIES: tuple[str, ...] = ("default", "strict", "all")


def keep_verdicts_for(policy: str) -> Optional[tuple[str, ...]]:
    """路面方針 -> **残す** verdict の組。`all` は None（絞らない）。"""
    if policy == "all":
        return None
    try:
        return DRY_VERDICTS[policy]
    except KeyError:
        raise ValueError(f"未知の路面方針: {policy!r}（{'/'.join(ROAD_POLICIES)}）") from None


def road_label(policy: str) -> str:
    """レポート見出し用の表示。"""
    keep = keep_verdicts_for(policy)
    return f"{policy}（全部）" if keep is None else f"{policy}（{'・'.join(keep)}）"


def in_road_policy(verdict: Optional[str], keep: Optional[Sequence[str]]) -> bool:
    """`verdict` を主集計に入れるか。

    **路面判定が無い走行（`verdict is None`）は落とさない。** `--road-state` を
    通していないキャンペーンを黙って空にしないため（load_passes の約束）。
    """
    if keep is None or verdict is None:
        return True
    return verdict in set(keep)


def filter_road(passes: Iterable["Pass"], policy: str = "default") -> list["Pass"]:
    """読み込み済みの通過を路面方針で絞る（主集計母集団を作る）。"""
    keep = keep_verdicts_for(policy)
    return [p for p in passes if in_road_policy(p.verdict, keep)]


def apply_temp_correction(passes: Iterable["Pass"], beta_t_per_k: float,
                          t_ref_c: float) -> tuple[list["Pass"], list[str]]:
    """気温補正を**通過ごとに**当てる。戻り値は `(補正後の通過, 気温が無い run_id)`。

        x̂_corr = x̂ − βT · (T − T_ref)

    **摩耗の傾きを読むには補正が要る。** 生のままだと前半（04〜07 月）の傾きが
    +0.04 %/1,000 km と公称摩耗 −0.05 の逆向きに出る —— 季節昇温 15.4 K × βT が
    同じ大きさで逆符号に乗っているため（`wear_slope_temperature_confound.md` §4）。

    **日平均に当ててはいけない。** 通過ごとに当ててから日平均を取る
    （同 §4.1）。日平均に当てると、1 日の中で通過数が違う区間の重みが変わる。

    **T_ref は傾きに効かない**（定数シフト）。効くのは図の絶対値だけなので、
    判定側（`sfagg.decide.apply_temp_correction`）と同じ値を使えば読み合わせができる。

    気温が引けない通過は**落とす**（部分集合を作らない）。`--road-state` を通していない
    キャンペーンでは全部落ちるので、呼ぶ側が件数を見て止めること。
    """
    out: list[Pass] = []
    missing: list[str] = []
    for p in passes:
        if p.temp_c is None:
            missing.append(p.run_id)
            continue
        out.append(replace(p, x_hat=p.x_hat - beta_t_per_k * (p.temp_c - t_ref_c)))
    return out, sorted(set(missing))


# ---------------------------------------------------------------------------
# 読み込み
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Pass:
    """1 区間通過。`passes.csv` の 1 行 ＋ 路面・車両・地図版。"""

    run_id: str
    group: str
    section_id: str
    day: str
    mid: Optional[_dt.datetime]       # 走行の中央時刻（路面判定が持っている）
    x_hat: float
    temp_c: Optional[float]
    verdict: Optional[str]
    p2: bool
    vehicle: Optional[str]
    map_version: Optional[str]
    qc: dict                          # ndt_* / regress_resid_rms_m / lat_off_med_m / v_mean

    @property
    def date(self) -> _dt.date:
        return _dt.date.fromisoformat(self.day)


# `passes.csv` から拾う QC 列。**段差の切り分けに使う独立の証人**（結果評価 §D）。
QC_COLUMNS: tuple[str, ...] = (
    "ndt_long_mean", "ndt_long_absmax", "ndt_lat_absmax",
    "ndt_step_resid_std_mm", "ndt_step_resid_p95_mm",
    "regress_resid_rms_m", "lat_off_med_m", "v_mean", "a_long_p90", "coverage",
)


def _f(v) -> Optional[float]:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def load_road_state(campaign: Path) -> dict:
    """`road_state.json` の `runs`（run_id -> 路面・気温・日付）。無ければ空。"""
    p = Path(campaign) / "road_state.json"
    if not p.exists():
        return {}
    doc = json.loads(p.read_text(encoding="utf-8"))
    return doc.get("runs") or {}


def load_run_meta(campaign: Path) -> dict:
    """run_id -> {vehicle, map_version, autoware, firmware}。

    **`logs/<day>/day_meta.json` を使ってはいけない。** あれは「その日の log-file 検索が
    見た版」で、**実際に使った版ではない**（結果評価 §B。09-24 がこれで 2 版に見えていた）。
    実際に落とした走行の `run_meta.json` だけが「その走行が使った版」を知っている。

    **読み込みの実体は `sfagg.runmeta`。** 判定側（エポック・地図ダイジェスト）も同じ
    ファイルを読むので、glob と「値がリストで入っている」の扱いを 1 か所に寄せてある。
    ここが返すのは本モジュールの旧来のキー名（`vehicle` / `map_version` / …）。
    """
    return {rid: {"vehicle": m.get("vehicle_id"),
                  "map_version": m.get("area_map_version_id"),
                  "autoware": m.get("autoware_version"),
                  "firmware": m.get("firmware_release_id"),
                  "day": m.get("day")}
            for rid, m in runmeta.load_campaign(campaign).items()}


def load_p2(campaign: Path) -> dict:
    """run_id -> p2_verdict。`run.json` は群ごとに出るので (group, run_id) で持つ。"""
    out: dict[tuple[str, str], bool] = {}
    for p in glob.glob(str(Path(campaign) / "runs" / "*" / "*.run.json")):
        try:
            d = json.loads(Path(p).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        g = Path(p).parent.name
        rid = d.get("run_id")
        if rid:
            out[(g, str(rid))] = bool(d.get("p2_verdict"))
    return out


def load_passes(campaign: Path, *, column: str = "x_hat_regress_arc",
                keep_verdicts: Optional[Sequence[str]] = DRY_VERDICTS["default"],
                require_p2: bool = True) -> list[Pass]:
    """`runs/<g>/*.passes.csv` を読み、路面・車両・地図版を結合する。

    既定で**雨中とウェットを落とし、P2 不合格の走行を落とす** —— Stage 3 の判定群と
    同じ条件にそろえるため（Phase C §2.4、`sfagg.decide.DRY_VERDICTS`、完了条件 §14.1）。
    `keep_verdicts=None` で路面による絞り込みをやめる（比較用の日平均を出すとき）。
    `--road-state` を通していないキャンペーンでは路面が付かないので、その場合は落とさない。
    """
    campaign = Path(campaign)
    road, meta, p2 = load_road_state(campaign), load_run_meta(campaign), load_p2(campaign)
    out: list[Pass] = []
    for path in sorted(glob.glob(str(campaign / "runs" / "*" / "*.passes.csv"))):
        group = Path(path).parent.name
        with open(path, newline="", encoding="utf-8") as fh:
            for row in csv.DictReader(fh):
                if str(row.get("found", "")).strip().lower() not in ("true", "1"):
                    continue
                x = _f(row.get(column))
                if x is None:
                    continue
                rid = str(row.get("run_id", ""))
                rd = road.get(rid) or {}
                verdict = rd.get("verdict")
                if not in_road_policy(verdict, keep_verdicts):
                    continue
                ok = p2.get((group, rid))
                if require_p2 and ok is False:
                    continue
                mid = None
                if rd.get("mid"):
                    try:
                        mid = _dt.datetime.fromisoformat(str(rd["mid"]))
                    except ValueError:
                        mid = None
                mr = meta.get(rid) or {}
                day = rd.get("day") or mr.get("day")
                if not day:
                    continue
                out.append(Pass(
                    run_id=rid, group=group, section_id=str(row.get("section_id", "")),
                    day=str(day), mid=mid, x_hat=x, temp_c=_f(rd.get("temp_c")),
                    verdict=verdict, p2=bool(ok), vehicle=mr.get("vehicle"),
                    map_version=mr.get("map_version"),
                    qc={k: _f(row.get(k)) for k in QC_COLUMNS}))
    return out


class Odometer:
    """日 -> 累積走行距離 [km]。測定日の間は線形内挿する。

    オドメーターは 1 Hz・0.1 km 分解能なので、日ごとに 1 点あれば足りる。
    **標本の外は外挿しない**（端の値で止める）。外挿すると、端の測定日の
    $\\hat{x}$ が実在しない距離に対応づいて傾きが歪む。
    """

    def __init__(self, points: Iterable[tuple[_dt.date, float]]):
        self.points = sorted({d: k for d, k in points}.items())
        if not self.points:
            raise ValueError("オドメーターの標本が空")

    @classmethod
    def from_csv(cls, path: Path) -> "Odometer":
        rows = []
        with open(path, newline="", encoding="utf-8") as fh:
            for row in csv.DictReader(r for r in fh if not r.lstrip().startswith("#")):
                d, km = row.get("day"), _f(row.get("odometer_km"))
                if d and km is not None:
                    rows.append((_dt.date.fromisoformat(d.strip()), km))
        return cls(rows)

    @classmethod
    def from_runs(cls, campaign: Path) -> Optional["Odometer"]:
        """`run.json` の `odometer_km_start` から作る（作業 2 の配線が済んだ後の経路）。"""
        rows: list[tuple[_dt.date, float]] = []
        meta = load_run_meta(Path(campaign))
        for p in glob.glob(str(Path(campaign) / "runs" / "*" / "*.run.json")):
            try:
                d = json.loads(Path(p).read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                continue
            km = _f(d.get("odometer_km_start"))
            day = (meta.get(str(d.get("run_id"))) or {}).get("day")
            if km is not None and day:
                rows.append((_dt.date.fromisoformat(day), km))
        return cls(rows) if rows else None

    def km(self, day: _dt.date) -> float:
        pts = self.points
        if day <= pts[0][0]:
            return pts[0][1]
        if day >= pts[-1][0]:
            return pts[-1][1]
        for (d0, k0), (d1, k1) in zip(pts, pts[1:]):
            if d0 <= day <= d1:
                span = (d1 - d0).days or 1
                return k0 + (k1 - k0) * ((day - d0).days / span)
        return pts[-1][1]                                   # 到達しない

    @property
    def span_km(self) -> float:
        return self.points[-1][1] - self.points[0][1]

    @property
    def span_days(self) -> int:
        return (self.points[-1][0] - self.points[0][0]).days


# ---------------------------------------------------------------------------
# 統計
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Fit:
    slope: float
    se: float
    n: int
    x_span: float

    @property
    def t(self) -> float:
        return self.slope / self.se if self.se else float("nan")


def ols(xs: Sequence[float], ys: Sequence[float]) -> Optional[Fit]:
    """単回帰。n < 3 なら None（SE が出ない）。"""
    n = len(xs)
    if n < 3 or n != len(ys):
        return None
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((a - mx) ** 2 for a in xs)
    if sxx <= 0:
        return None
    slope = sum((a - mx) * (b - my) for a, b in zip(xs, ys)) / sxx
    res = [b - (my + slope * (a - mx)) for a, b in zip(xs, ys)]
    s2 = sum(e * e for e in res) / (n - 2)
    return Fit(slope, math.sqrt(s2 / sxx), n, max(xs) - min(xs))


@dataclass(frozen=True)
class Step:
    before: float
    after: float
    n_before: int
    n_after: int
    se: float

    @property
    def delta(self) -> float:
        return self.after - self.before

    @property
    def t(self) -> float:
        return self.delta / self.se if self.se else float("nan")


def welch(before: Sequence[float], after: Sequence[float]) -> Optional[Step]:
    """前後 2 窓の平均差（Welch）。**隣接日の差で段差を見てはいけない** ——
    1 日ぶんのばらつきがそのまま段差に見える（結果評価 §A で実際に踏んだ）。"""
    n1, n2 = len(before), len(after)
    if n1 < 2 or n2 < 2:
        return None
    m1, m2 = sum(before) / n1, sum(after) / n2
    v1 = sum((x - m1) ** 2 for x in before) / (n1 - 1)
    v2 = sum((x - m2) ** 2 for x in after) / (n2 - 1)
    return Step(m1, m2, n1, n2, math.sqrt(v1 / n1 + v2 / n2))


def daily_means(passes: Iterable[Pass], *, section: Optional[str] = None,
                group: Optional[str] = None) -> list[tuple[_dt.date, float, int]]:
    """日ごとの平均 x̂。区間か群で絞れる。"""
    acc: dict[str, list[float]] = {}
    for p in passes:
        if section and p.section_id != section:
            continue
        if group and p.group != group:
            continue
        acc.setdefault(p.day, []).append(p.x_hat)
    return [(_dt.date.fromisoformat(d), sum(v) / len(v), len(v))
            for d, v in sorted(acc.items())]


def in_window(passes: Iterable[Pass], lo: str, hi: str) -> list[Pass]:
    return [p for p in passes if lo <= p.day <= hi]


def step_identity(steps: dict[str, Step], lengths: dict[str, float]) -> dict:
    """段差の原因の型を「% が揃うか絶対量が揃うか」で判別する（結果評価 §C）。

    区間長 D が違う複数区間で同じ段差を見たとき、
    **車輪側の乗算的変化なら % が揃い、場所固定のオフセット変化なら絶対量が揃う。**
    ばらつきの小さいほうを答えとして返す。判定には**2 区間以上**と、
    **区間長が実際に違うこと**が要る（同じ長さなら区別できない）。
    """
    secs = [s for s in steps if s in lengths and steps[s] is not None]
    if len(secs) < 2:
        return {"verdict": "判定不能", "reason": "区間が 2 つ未満"}
    pct = {s: steps[s].delta for s in secs}
    absolute = {s: steps[s].delta * lengths[s] for s in secs}
    if len(set(round(lengths[s], 3) for s in secs)) < 2:
        return {"verdict": "判定不能", "reason": "区間長が全部同じ（% と絶対量が比例する）"}

    def spread(d: dict[str, float]) -> float:
        v = [abs(x) for x in d.values()]
        return (max(v) - min(v)) / (sum(v) / len(v)) if sum(v) else float("inf")

    s_pct, s_abs = spread(pct), spread(absolute)
    verdict = ("車輪側（タイヤ実効半径・適用 SF）" if s_pct < s_abs
               else "場所固定（環境・地図・δ）")
    return {"verdict": verdict, "spread_pct": s_pct, "spread_abs": s_abs,
            "pct": pct, "absolute_m": absolute,
            "reason": f"% のばらつき {s_pct:.0%} 対 絶対量 {s_abs:.0%}"}


def within_day(passes: Iterable[Pass], *, group: Optional[str] = None) -> Optional[dict]:
    """日内偏差モデル: (x̂ − 日平均) ~ 経過時間 + 日内気温偏差。

    日平均を引くので**季節・地図版・車両・摩耗がすべて落ちる**。残るのは日内の効果だけ。
    実測では主因が経過時間（暖機、+0.009 %/h）で、気温は従（結果評価 §G）。
    """
    # **区間ごとに中心化する。** 群で束ねると、2 区間ある群（g1 = sf_044 + sf_102）で
    # 区間間の固定オフセットがそのまま残差に乗り、日内 sd が 2 倍に膨らむ。
    by_day: dict[tuple[str, str, str], list[Pass]] = {}
    for p in passes:
        if group and p.group != group:
            continue
        if p.mid is None:
            continue
        by_day.setdefault((p.group, p.day, p.section_id), []).append(p)
    rows: list[tuple[float, float, float]] = []       # (Δ分, ΔT, Δx̂)
    for v in by_day.values():
        if len(v) < 3:
            continue
        v = sorted(v, key=lambda r: r.mid)
        t0 = v[0].mid
        mins = [(r.mid - t0).total_seconds() / 60.0 for r in v]
        temps = [r.temp_c for r in v]
        if any(t is None for t in temps):
            continue
        mx = sum(r.x_hat for r in v) / len(v)
        mm = sum(mins) / len(mins)
        mt = sum(temps) / len(temps)
        rows += [(m - mm, t - mt, r.x_hat - mx) for m, t, r in zip(mins, temps, v)]
    if len(rows) < 10:
        return None
    return {"n": len(rows),
            "elapsed_only": ols([r[0] for r in rows], [r[2] for r in rows]),
            "temp_only": ols([r[1] for r in rows], [r[2] for r in rows]),
            "both": _ols2([(r[0], r[1]) for r in rows], [r[2] for r in rows])}


def _ols2(xs: Sequence[tuple[float, float]], ys: Sequence[float]) -> Optional[dict]:
    """説明変数 2 つの最小二乗（切片つき）。正規方程式を直接解く。"""
    n = len(xs)
    if n < 4:
        return None
    k = 3
    X = [[1.0, a, b] for a, b in xs]
    A = [[sum(X[i][p] * X[i][q] for i in range(n)) for q in range(k)] for p in range(k)]
    rhs = [sum(X[i][p] * ys[i] for i in range(n)) for p in range(k)]
    M = [A[i][:] + [1.0 if i == j else 0.0 for j in range(k)] + [rhs[i]] for i in range(k)]
    for i in range(k):
        piv = max(range(i, k), key=lambda r: abs(M[r][i]))
        M[i], M[piv] = M[piv], M[i]
        if M[i][i] == 0:
            return None
        M[i] = [c / M[i][i] for c in M[i]]
        for r in range(k):
            if r != i:
                f = M[r][i]
                M[r] = [c - f * d for c, d in zip(M[r], M[i])]
    inv = [row[k:2 * k] for row in M]
    beta = [row[2 * k] for row in M]
    res = [ys[i] - sum(beta[p] * X[i][p] for p in range(k)) for i in range(n)]
    s2 = sum(e * e for e in res) / (n - k)
    return {"intercept": beta[0], "n": n, "resid_sd": math.sqrt(s2),
            "elapsed": Fit(beta[1], math.sqrt(s2 * inv[1][1]), n, 0.0),
            "temp": Fit(beta[2], math.sqrt(s2 * inv[2][2]), n, 0.0)}


# ---------------------------------------------------------------------------
# 気温係数 βT（判定側の凍結値を検算するための実測）
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class BetaT:
    """気温係数の実測。`beta_t` は **%/10K**（`policy.yaml` の `beta_t_per_k` は 1/K なので 1000 倍違う）。"""

    beta_t: float
    se: float
    n: int
    source: str

    @property
    def per_k(self) -> float:
        """`policy.yaml` の `beta_t_per_k` と同じ単位 [1/K]。"""
        return self.beta_t / 1000.0


def _lstsq(X: Sequence[Sequence[float]], y: Sequence[float]
           ) -> Optional[tuple[list[float], list[float]]]:
    """切片を含めない一般の最小二乗。`(係数, SE)`。解けなければ None。"""
    n = len(y)
    k = len(X[0]) if n else 0
    if n <= k or k == 0:
        return None
    A = [[sum(X[i][p] * X[i][q] for i in range(n)) for q in range(k)] for p in range(k)]
    b = [sum(X[i][p] * y[i] for i in range(n)) for p in range(k)]
    M = [A[i][:] + [1.0 if i == j else 0.0 for j in range(k)] + [b[i]] for i in range(k)]
    for i in range(k):
        piv = max(range(i, k), key=lambda r: abs(M[r][i]))
        M[i], M[piv] = M[piv], M[i]
        if abs(M[i][i]) < 1e-18:
            return None
        M[i] = [c / M[i][i] for c in M[i]]
        for r in range(k):
            if r != i:
                f = M[r][i]
                M[r] = [c - f * d for c, d in zip(M[r], M[i])]
    inv = [row[k:2 * k] for row in M]
    beta = [row[2 * k] for row in M]
    res = [y[i] - sum(beta[p] * X[i][p] for p in range(k)) for i in range(n)]
    s2 = sum(e * e for e in res) / (n - k)
    return beta, [math.sqrt(s2 * inv[j][j]) for j in range(k)]


def beta_t_joint(series: dict[str, Sequence[tuple[str, float, float, float]]],
                 segments: Sequence[tuple[str, str]]) -> Optional[BetaT]:
    """**共通 βT ＋ 区間×期間ごとの切片と摩耗**の同時推定。

    `series` は `{section_id: [(day, km, x̄, T̄), ...]}`。`segments` は `[(lo, hi), ...]`。
    **2 つ以上の期間が要る** —— 1 期間だけだと気温と距離が交絡して分離できない
    （前半は気温が距離とともに上がり、後半は下がる、という符号の反転が識別の源）。
    """
    if len(segments) < 2:
        return None
    cols: list[tuple[str, int]] = []
    rows: list[tuple[int, float, float, float]] = []   # (col_idx, km0 からの距離, T, x)
    base: dict[tuple[str, int], float] = {}
    for sid, items in sorted(series.items()):
        for si, (lo, hi) in enumerate(segments):
            inseg = [r for r in items if lo <= r[0] <= hi]
            if len(inseg) < 3:
                continue
            cols.append((sid, si))
            base[(sid, si)] = min(r[1] for r in inseg)
    idx = {c: i for i, c in enumerate(cols)}
    if len(cols) < 2:
        return None
    for sid, items in sorted(series.items()):
        for si, (lo, hi) in enumerate(segments):
            if (sid, si) not in idx:
                continue
            for day, km, x, T in items:
                if lo <= day <= hi:
                    rows.append((idx[(sid, si)], (km - base[(sid, si)]) / 1000.0, T, x))
    k = 2 * len(cols) + 1
    X, y = [], []
    for ci, dkm, T, x in rows:
        row = [0.0] * k
        row[ci] = 1.0                      # 区間×期間の切片
        row[len(cols) + ci] = dkm          # 区間×期間の摩耗 [1/1,000 km]
        row[-1] = T                        # 共通 βT
        X.append(row)
        y.append(x)
    fit = _lstsq(X, y)
    if fit is None:
        return None
    beta, se = fit
    return BetaT(beta[-1] * 1000, se[-1] * 1000, len(rows),
                 f"前後 {len(segments)} 区間の同時推定（区間×期間 {len(cols)} 組）")


def beta_t_pairs(series: dict[str, Sequence[tuple[str, float, float, float]]],
                 max_dkm: float = 80.0,
                 events: Sequence[str] = ()) -> Optional[BetaT]:
    """**近傍日ペア**だけで引く βT。季節トレンドを一切使わないので `beta_t_joint` と独立。

    km 昇順に並べた隣接測定日のうち `|Δkm| ≤ max_dkm` の組の気温差だけを使い、
    `Δx̄ = βT·ΔT + b_s·Δkm` を切片なしで解く（`b_s` は区間ごと）。
    `events` をまたぐ組は落とす（段差が Δx̄ に乗るため）。
    """
    sids = sorted(series)
    X, y, n = [], [], 0
    for si, sid in enumerate(sids):
        rows = sorted(series[sid], key=lambda r: r[1])
        for a, b in zip(rows, rows[1:]):
            if abs(b[1] - a[1]) > max_dkm:
                continue
            if any(a[0] < e <= b[0] for e in events):
                continue
            row = [0.0] * (1 + len(sids))
            row[0] = b[3] - a[3]                      # ΔT
            row[1 + si] = (b[1] - a[1]) / 1000.0      # Δkm
            X.append(row)
            y.append(b[2] - a[2])
            n += 1
    if n < len(sids) + 3:
        return None
    fit = _lstsq(X, y)
    if fit is None:
        return None
    beta, se = fit
    return BetaT(beta[0] * 1000, se[0] * 1000, n,
                 f"近傍日ペア {n} 組（Δkm ≤ {max_dkm:.0f} km、季節トレンドを使わない）")


def section_lengths(campaign: Path) -> dict[str, float]:
    """`sections/sections_<g>.yaml` の `length_m`。"""
    import yaml                                         # noqa: PLC0415
    out: dict[str, float] = {}
    for p in sorted(glob.glob(str(Path(campaign) / "sections" / "sections_*.yaml"))):
        doc = yaml.safe_load(Path(p).read_text(encoding="utf-8")) or {}
        for s in doc.get("sections") or ():
            sid, L = s.get("section_id"), _f(s.get("length_m"))
            if sid and L:
                out[str(sid)] = L
    return out


def transitions(passes: Iterable[Pass], key: str) -> list[tuple[str, object, object]]:
    """`key`（`map_version` / `vehicle`）が変わった測定日の一覧。"""
    seen: dict[str, set] = {}
    for p in passes:
        seen.setdefault(p.day, set()).add(getattr(p, key))
    out, prev = [], None
    for day in sorted(seen):
        cur = tuple(sorted(x for x in seen[day] if x is not None))
        if prev is not None and cur != prev and cur:
            out.append((day, prev, cur))
        if cur:
            prev = cur
    return out


def load_sigma_series(campaign: Path) -> dict:
    """`reports/sigma_[day_]<g>_<date>.json` -> {group: {day: {...}}} を 2 系列。

    `sigma_<g>_<day>` は**その日までの累積**、`sigma_day_<g>_<day>` は**その日だけ**。
    実測で累積は日内の約 3 倍（0.15% 対 0.05%）で、取り違えると完了条件の解釈を誤る。
    """
    out = {"cumulative": {}, "daily": {}}
    for p in sorted(glob.glob(str(Path(campaign) / "reports" / "sigma_*.json"))):
        name = Path(p).stem[len("sigma_"):]
        kind = "daily" if name.startswith("day_") else "cumulative"
        if kind == "daily":
            name = name[len("day_"):]
        group, _, day = name.rpartition("_")
        if not group or not day:
            continue
        try:
            ev = (json.loads(Path(p).read_text(encoding="utf-8")).get("evaluation") or {})
        except (OSError, json.JSONDecodeError):
            continue
        if ev.get("sigma_used") is None or not ev.get("n"):
            continue              # 判定群が空の日は σ̂ を出さない（ベースラインの値が残る）
        out[kind].setdefault(group, {})[day] = {
            "sigma": _f(ev.get("sigma_used")), "c_n": _f(ev.get("c_n")),
            "n": ev.get("n"), "point_ok": bool(ev.get("point_ok"))}
    return out


def load_delta_series(campaign: Path) -> dict:
    """`reports/decide_<date>.json` -> {group: {day: {delta, dead_band, n}}}。

    **全日で同じ値なら母集団バグを疑うこと**（結果評価 §H）。`policy.yaml` の
    `runs:` は glob なので、`--runs` で絞らずに回すと全日が同じ母集団で判定される。
    """
    out: dict[str, dict] = {}
    for p in sorted(glob.glob(str(Path(campaign) / "reports" / "decide_*.json"))):
        day = Path(p).stem[len("decide_"):]
        try:
            doc = json.loads(Path(p).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        for g, v in (doc.get("groups") or {}).items():
            ev = v.get("evaluation") or {}
            # **NaN も落とす。** 判定群が空の群は Δ = x̄_cur − x̄_base が NaN になる
            # (x̄_cur が無い)。`is None` だけで弾くと NaN がすり抜ける。
            delta = _f(ev.get("delta"))
            if delta is None:
                continue
            out.setdefault(g, {})[day] = {
                "delta": delta, "dead_band": _f(ev.get("dead_band")),
                "n": ev.get("n"), "n_days": ev.get("n_days")}
    return out


def delta_is_frozen(series: dict) -> dict:
    """Δ の時系列が**動いているか**。動いていなければ母集団バグ（§H）の疑い。"""
    out = {}
    for g, days in series.items():
        vals = {round(v["delta"], 12) for v in days.values()}
        out[g] = {"n_days": len(days), "n_distinct": len(vals),
                  "frozen": len(days) > 1 and len(vals) == 1}
    return out
