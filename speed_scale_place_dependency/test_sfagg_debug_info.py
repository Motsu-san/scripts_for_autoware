#!/usr/bin/env python3
"""sfagg.debug_info の自己テスト。合成 debug_info 文字列で回す (ROS も実 bag も不要)。

実データでは踏めない / 踏んでも気づけない経路をここで押さえる:

    - **ノードの文言をこのファイルに凍結して**、15 通りの棄却理由すべてが理由名と
      context に分解できること。上流の文言が変わればここが落ちる
    - 旧文言 (「Velocity report timestamp mismatch」) も同じ理由名に落ちること。
      過去 bag が読めなくなるのを防ぐ
    - `TimeDifferenceTooLarge` の `cascaded` 判定が「直前が非採択」で立つこと
    - **`NdtStabilityUnavailable` の context 空 (0.000/0.000) をゲート閾値として
      拾わないこと** — 拾うと `max_stamp_lag = 0` と誤報する
    - `{:.3f}` 丸めを織り込んだ `compare_gates` が 0.0105 vs 0.011 を ok にし、
      本当に変わった値 (0.15 -> 0.25) を mismatch にすること
    - ticks.csv の書き -> 読みで値が往復すること (bag を捨てた後の一次資料)
    - `enable_ndt_stability_check: false` の bag (NDT 補正が厳密に 0) を
      フラグ推定が False と言い、`environment_id` 側は **不明のまま** にすること

    python3 test_sfagg_debug_info.py
"""

from __future__ import annotations

import shutil
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import debug_info as sfdbg  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


# ---------------------------------------------------------------------------
# ノードの文言 (speed_scale_estimator_processor.cpp:70-124 の fmt 出力を凍結)
# ---------------------------------------------------------------------------
UPDATED = (
    "Updated:\n"
    "Estimated speed scale factor: 1.0005461758249645\n"
    "Std. dev.: 0.2134064680127118\n"
    "Velocity from pose: 6.296121949367022\n"
    "Velocity from wheel: 6.257793070618945\n"
    "Velocity from wheel (point sample): 6.323358058929443\n"
    "Longitudinal acceleration: 0.3600717076918447\n"
    "Kalman gain: 0.014249720910294224\n"
    "NDT correction (longitudinal, lateral): (0.05588529185115476, 0.009900490520521998)\n"
    "Environment id: 0"
)

# 理由名 -> (文言本体, 期待する context)
REJECTS: dict[str, tuple[str, dict]] = {
    "PoseEmpty": ("Pose is empty", {}),
    "ImuEmpty": ("IMU is empty", {}),
    "VelocityReportEmpty": ("Velocity report is empty", {}),
    "WaitingForNextPose": ("Waiting for next pose", {}),
    "TimeDifferenceTooLarge": (
        "Time difference is too large, time_diff: 0.600, threshold: 0.500",
        {"ctx_time_diff": 0.6, "ctx_time_diff_threshold": 0.5}),
    "VelocityReportTimestampMismatch": (
        "Velocity report does not cover the pose interval, stamp_diff: 0.310, threshold: 0.200",
        {"ctx_stamp_diff": 0.31, "ctx_stamp_diff_threshold": 0.2}),
    "ImuTimestampMismatch": (
        "IMU timestamp mismatch, stamp_diff: 0.250, threshold: 0.200",
        {"ctx_stamp_diff": 0.25, "ctx_stamp_diff_threshold": 0.2}),
    "AngularVelocityTooHigh": (
        "Angular velocity is too high (IMU), angular velocity: -0.024, "
        "max angular velocity: 0.011",
        {"ctx_angular_velocity": -0.024, "ctx_max_angular_velocity": 0.011}),
    "VelocityTooHigh": (
        "Pose velocity is too high, velocity: 18.200, max velocity: 17.000",
        {"ctx_velocity": 18.2, "ctx_velocity_threshold": 17.0}),
    "VelocityTooLow": (
        "Pose velocity is too low, velocity: 0.064, min velocity: 6.000",
        {"ctx_velocity": 0.064, "ctx_velocity_threshold": 6.0}),
    "VelocityReportTooSmall": (
        "Wheel velocity is too small: 0.000", {"ctx_velocity": 0.0}),
    "NdtStabilityUnavailable": (
        "NDT correction does not cover the pose interval, stamp_diff: 0.400, threshold: 0.200",
        {"ctx_stamp_diff": 0.4, "ctx_stamp_diff_threshold": 0.2}),
    "NdtCorrectionTooLarge": (
        "NDT correction is too large, longitudinal: 0.151 (threshold: 0.150), "
        "lateral: 0.042 (threshold: 0.250)",
        {"ctx_ndt_long": 0.151, "ctx_ndt_long_threshold": 0.15,
         "ctx_ndt_lat": 0.042, "ctx_ndt_lat_threshold": 0.25}),
    "EnvironmentIdUnavailable": (
        "Environment id is unavailable, stamp_diff: 0.900, threshold: 0.200",
        {"ctx_stamp_diff": 0.9, "ctx_stamp_diff_threshold": 0.2}),
    "DegenerateEnvironment": (
        "Degenerate environment, environment_id: 1", {"ctx_environment_id": 1}),
    "UnknownFailureReason": ("Unknown failure reason", {}),
}

# `enable_*_check` が false のノードの Updated 出力 (補正と env が厳密に 0 で出る)。
UPDATED_NO_CHECKS = (
    "Updated:\n"
    "Estimated speed scale factor: 0.996\n"
    "Std. dev.: 0.2\n"
    "Velocity from pose: 9.5\n"
    "Velocity from wheel: 9.53\n"
    "Velocity from wheel (point sample): 9.54\n"
    "Longitudinal acceleration: 0.1\n"
    "Kalman gain: 0.014\n"
    "NDT correction (longitudinal, lateral): (0, 0)\n"
    "Environment id: 0"
)


def reject(body: str, last_sf: float = 0.9959749935162547) -> str:
    return f"Not updated: {body}\nEstimated speed scale factor: {last_sf}"


def stream(texts, t0_ns: int = 1_739_412_638_102_122_786, dt_ns: int = 300_000_000,
           run_id: str = "synth") -> sfdbg.TickStream:
    return sfdbg.parse_stream(
        [(t0_ns + i * dt_ns, x) for i, x in enumerate(texts)], run_id=run_id)


# ---------------------------------------------------------------------------
# 1. Updated のパース
# ---------------------------------------------------------------------------
def test_updated() -> None:
    print("[1] Updated (成功時 10 行)")
    p = sfdbg.parse_debug_info(UPDATED)
    check("reason は Accepted", p["reason"] == sfdbg.REASON_ACCEPTED)
    check("accepted は True", p["accepted"] is True)
    check("kf_sf は丸めずに拾う", p["kf_sf"] == 1.0005461758249645, repr(p["kf_sf"]))
    check("kf_std", p["kf_std"] == 0.2134064680127118)
    check("v_pose", p["v_pose"] == 6.296121949367022)
    check("v_wheel_win は窓平均側", p["v_wheel_win"] == 6.257793070618945)
    # 「Velocity from wheel」が「Velocity from wheel (point sample)」の接頭辞なので、
    # 前方一致で拾うと 2 つが混ざる。行キーの完全一致で分けていることの確認。
    check("v_wheel_point は点サンプル側 (接頭辞衝突なし)",
          p["v_wheel_point"] == 6.323358058929443)
    check("a_long", p["a_long"] == 0.3600717076918447)
    check("kalman_gain", p["kalman_gain"] == 0.014249720910294224)
    check("ndt_long / ndt_lat は 1 行 2 値から分解",
          (p["ndt_long"], p["ndt_lat"]) == (0.05588529185115476, 0.009900490520521998))
    check("environment_id は int", isinstance(p["environment_id"], int)
          and p["environment_id"] == 0)
    check("採択ティックに last_sf は入らない", "last_sf" not in p)

    # 上流が行を足しても既知の行だけ拾って壊れない。
    p2 = sfdbg.parse_debug_info(UPDATED + "\nSome new field: 42")
    check("未知の行が増えても既知の行だけ拾う", p2 == p, str(p2))


# ---------------------------------------------------------------------------
# 2. 棄却理由 15 通り
# ---------------------------------------------------------------------------
def test_rejects() -> None:
    print("\n[2] 棄却理由 (ノードの文言を凍結)")
    for name, (body, ctx) in REJECTS.items():
        p = sfdbg.parse_debug_info(reject(body))
        got = {k: v for k, v in p.items()
               if k not in ("reason", "accepted", "last_sf")}
        ok = p["reason"] == name and got == ctx and p["accepted"] is False
        check(name, ok, "" if ok else f"reason={p['reason']} ctx={got} 期待 {ctx}")
    check("ノードの理由 15 通りを網羅",
          set(REJECTS) - {"UnknownFailureReason"} == set(sfdbg.NODE_REASONS),
          f"{len(sfdbg.NODE_REASONS)} 通り")

    p = sfdbg.parse_debug_info(reject("Pose is empty", last_sf=1))
    check("last_sf は 2 行目から (棄却ティックでも KF が追える)", p["last_sf"] == 1.0)

    # 旧版 (autoware_universe 81294f7089 以前) の文言。過去 bag が読めなくなるのを防ぐ。
    old = sfdbg.parse_debug_info(reject(
        "Velocity report timestamp mismatch, stamp_diff: 0.310, threshold: 0.200"))
    check("旧文言も同じ理由名に落ちる",
          old["reason"] == "VelocityReportTimestampMismatch"
          and old["ctx_stamp_diff_threshold"] == 0.2)

    unk = sfdbg.parse_debug_info(reject("Some brand new gate, value: 1.000"))
    check("知らない文言は Unknown (ノードの Unknown failure reason とは別)",
          unk["reason"] == sfdbg.REASON_UNKNOWN)
    check("空メッセージでも例外にしない",
          sfdbg.parse_debug_info("")["reason"] == sfdbg.REASON_UNKNOWN)


def test_templates() -> None:
    print("\n[3] 文言の雛形 (数値を抜いた fingerprint)")
    t = sfdbg.reason_template(reject(REJECTS["AngularVelocityTooHigh"][0]))
    check("実測値が抜けて雛形になる",
          t == "Angular velocity is too high (IMU), angular velocity: {}, "
               "max angular velocity: {}", t)
    a = sfdbg.reason_template(reject(
        "Angular velocity is too high (IMU), angular velocity: -0.024, "
        "max angular velocity: 0.011"))
    b = sfdbg.reason_template(reject(
        "Angular velocity is too high (IMU), angular velocity: 0.311, "
        "max angular velocity: 0.011"))
    check("走行が違っても同じ雛形になる (毎走行変わる生文言は使えない)", a == b)
    check("Updated は 1 行に潰す",
          sfdbg.reason_template(UPDATED) == "Updated:")


# ---------------------------------------------------------------------------
# 4. cascaded
# ---------------------------------------------------------------------------
def test_cascade() -> None:
    print("\n[4] TimeDifferenceTooLarge の cascaded 判定")
    tdl = reject(REJECTS["TimeDifferenceTooLarge"][0])
    low = reject(REJECTS["VelocityTooLow"][0])
    # 採択 -> TDL は「本当に pose が飛んだ」、棄却 -> TDL は二次的な結果。
    st = stream([UPDATED, tdl, low, tdl, UPDATED])
    flags = [t.cascaded for t in st]
    check("直前が採択の TDL は cascaded にしない", flags[1] is False)
    check("直前が棄却の TDL は cascaded", flags[3] is True)
    check("TDL 以外は常に False", flags[0] is False and flags[2] is False
          and flags[4] is False)
    c = st.cascade()
    want = {"n_time_diff_too_large": 2, "n_cascaded": 1, "frac": 0.5}
    check("cascade() の割合", c == want, str(c))
    check("TDL が無ければ frac は None",
          stream([UPDATED, low]).cascade()["frac"] is None)
    check("先頭ティックの TDL は cascaded にしない (直前が無い)",
          stream([tdl])[0].cascaded is False)


# ---------------------------------------------------------------------------
# 5. ヒストグラムと accept_rate
# ---------------------------------------------------------------------------
def test_histogram() -> None:
    print("\n[5] ヒストグラム / accept_rate")
    texts = [UPDATED] * 3 + [reject(REJECTS["VelocityTooLow"][0])] * 2 \
        + [reject(REJECTS["PoseEmpty"][0])]
    st = stream(texts)
    check("accept_rate", abs(st.accept_rate - 0.5) < 1e-12, f"{st.accept_rate}")
    hist = st.reason_histogram()
    check("件数", hist == {"Accepted": 3, "PoseEmpty": 1, "VelocityTooLow": 2}, str(hist))
    # ゲート評価順で並ぶので、レポートで「どの段で落ちたか」が読める。
    check("並びは GATE_ORDER 順 (採択 -> ゲート評価順)",
          list(hist) == ["Accepted", "PoseEmpty", "VelocityTooLow"], str(list(hist)))
    check("空ストリームで accept_rate は None",
          stream([]).accept_rate is None)


def test_window_and_kf() -> None:
    print("\n[6] 窓の切り出しと KF トレンド")
    t0, dt = 1_000_000_000_000, 300_000_000
    st = stream([UPDATED, reject(REJECTS["VelocityTooLow"][0], last_sf=0.997),
                 UPDATED], t0_ns=t0, dt_ns=dt)
    w = st.in_window(t0, t0 + dt)
    check("両端を含む", [t.tick_idx for t in w] == [0, 1], str([t.tick_idx for t in w]))
    check("窓外は入らない", st.in_window(t0 + 10 * dt, t0 + 11 * dt) == [])
    k = st.kf_trend()
    # 棄却ティックの last_sf も含めて通す。KF は棄却中も値を持っているので、
    # 採択だけ拾うとトレンドに穴が空く。
    check("kf_trend は棄却ティックの last_sf も含む", k["n"] == 3, str(k))
    check("sf_min は棄却側の 0.997", abs(k["sf_min"] - 0.997) < 1e-12, str(k["sf_min"]))
    check("Tick.sf は採択なら kf_sf / 棄却なら last_sf",
          st.ticks[0].sf == 1.0005461758249645 and st.ticks[1].sf == 0.997)


# ---------------------------------------------------------------------------
# 7. ゲート閾値の実測抽出
# ---------------------------------------------------------------------------
def test_observed_gates() -> None:
    print("\n[7] ゲート閾値の実測抽出")
    st = stream([reject(body) for body, _ in REJECTS.values()] + [UPDATED])
    g = st.observed_gates()
    want = {"max_pose_lag": 0.5, "max_stamp_lag": 0.2, "max_angular_velocity": 0.011,
            "max_speed": 17.0, "min_speed": 6.0,
            "max_ndt_longitudinal_correction": 0.15,
            "max_ndt_lateral_correction": 0.25}
    check("7 つすべて抽出できる", g == want, str(g))
    check("未観測は None",
          stream([UPDATED]).observed_gates()
          == {p: None for p in sfdbg.GATE_PARAMS})

    # `NdtStabilityUnavailable` は「窓に NDT 補正が 1 件も無い」ときも出るが、
    # そのとき context は既定値のままなので 0.000/0.000 になる。これを閾値として
    # 拾うと max_stamp_lag = 0 と誤報する。
    empty = reject("NDT correction does not cover the pose interval, "
                   "stamp_diff: 0.000, threshold: 0.000")
    st2 = stream([empty] * 5)
    check("context 空の NdtStabilityUnavailable を閾値として拾わない",
          st2.observed_gates()["max_stamp_lag"] is None,
          str(st2.observed_gates()["max_stamp_lag"]))
    check("context 空の件数は別に数える", st2.ndt_stability_no_sample() == 5)
    check("context 空でも理由名は付く",
          st2.reason_histogram() == {"NdtStabilityUnavailable": 5})

    # 同じ max_stamp_lag が 4 つの理由から観測できる。食い違い = 運行中の書き換え。
    st3 = stream([reject(REJECTS["ImuTimestampMismatch"][0]),
                  reject("Environment id is unavailable, stamp_diff: 0.900, "
                         "threshold: 0.500")])
    cf = st3.gate_conflicts()
    check("閾値の食い違いを検出", len(cf) == 1 and cf[0]["param"] == "max_stamp_lag"
          and cf[0]["values"] == [0.2, 0.5], str(cf))
    check("食い違いは warnings にも出る",
          any("max_stamp_lag" in w for w in st3.warnings), str(st3.warnings))
    check("食い違いが無ければ conflicts は空", st.gate_conflicts() == [])


def test_compare_gates() -> None:
    print("\n[8] yaml との突合 ({:.3f} 丸めの織り込み)")
    obs = {"max_angular_velocity": 0.011, "max_ndt_lateral_correction": 0.25,
           "max_pose_lag": 0.5}
    yaml_vals = {"max_angular_velocity": 0.0105, "max_ndt_lateral_correction": 0.25,
                 "max_pose_lag": 0.5, "min_speed": 6.0}
    r = sfdbg.compare_gates(obs, yaml_vals)
    # ここが誤報の本体。0.0105 は {:.3f} で 0.011 と出るので素の != では毎回落ちる。
    check("0.0105 vs 観測 0.011 は ok",
          r["params"]["max_angular_velocity"]["status"] == "ok")
    check("観測が無い項目は unobserved (mismatch ではない)",
          r["params"]["min_speed"]["status"] == "unobserved")
    check("一致は ok", r["params"]["max_pose_lag"]["status"] == "ok")
    check("全体 ok", r["ok"] is True and r["n_mismatch"] == 0, str(r["n_mismatch"]))

    # 実際に起きた事故: max_ndt_lateral_correction が 0.15 -> 0.25 にずれていた。
    bad = sfdbg.compare_gates(obs, {**yaml_vals, "max_ndt_lateral_correction": 0.15})
    check("本当に変わった値は mismatch",
          bad["params"]["max_ndt_lateral_correction"]["status"] == "mismatch"
          and bad["ok"] is False)
    check("丸め幅の外側 (0.0105 vs 0.012) は mismatch",
          sfdbg.compare_gates({"max_angular_velocity": 0.012},
                              {"max_angular_velocity": 0.0105}
                              )["params"]["max_angular_velocity"]["status"] == "mismatch")


def test_node_params_yaml() -> None:
    print("\n[9] speed_scale_estimator.yaml の読み出し")
    tmp = Path(tempfile.mkdtemp(prefix="sfdbg_"))
    try:
        p = tmp / "speed_scale_estimator.yaml"
        p.write_text(
            "/**:\n  ros__parameters:\n    update_interval: 0.3\n"
            "    max_pose_lag: 0.5\n    max_stamp_lag: 0.2\n"
            "    max_angular_velocity: 0.0105\n    max_speed: 17.0\n"
            "    min_speed: 6.0\n"
            "    max_ndt_longitudinal_correction: 0.15\n"
            "    max_ndt_lateral_correction: 0.25\n"
            "    allowed_environment_ids: [0]\n", encoding="utf-8")
        got = sfdbg.node_params_from_yaml(p)
        check("GATE_PARAMS だけ拾う", set(got) == set(sfdbg.GATE_PARAMS), str(sorted(got)))
        check("値", got["max_angular_velocity"] == 0.0105 and got["min_speed"] == 6.0)
        flat = tmp / "flat.yaml"
        flat.write_text("min_speed: 6.0\n", encoding="utf-8")
        check("素の dict 形式でも読める",
              sfdbg.node_params_from_yaml(flat) == {"min_speed": 6.0})
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ---------------------------------------------------------------------------
# 10. env / フラグ推定
# ---------------------------------------------------------------------------
def test_env_and_flags() -> None:
    print("\n[10] environment_id とフラグ推定")
    st = stream([UPDATED, reject(REJECTS["DegenerateEnvironment"][0])])
    check("採択 / 棄却の env_id",
          st.environment_ids() == {"accepted": [0], "rejected": [1]},
          str(st.environment_ids()))
    f = st.flags_implied()
    check("NDT 補正が非ゼロなら stability check は on",
          f["enable_ndt_stability_check"] is True)
    check("DegenerateEnvironment があれば degenerate check は on",
          f["enable_degenerate_environment_check"] is True)

    # enable_ndt_stability_check: false の bag。補正が **厳密に 0** で出る。
    off = stream([UPDATED_NO_CHECKS] * 4)
    fo = off.flags_implied()
    check("補正が厳密に 0 なら stability check は off と判別できる",
          fo["enable_ndt_stability_check"] is False)
    # env は false でも 0 で出るので「常に通常環境だった」と区別できない。
    # ここで False を返すと「実機は env を見ていない」と誤断定してしまう。
    check("env 側は証拠が無ければ False と断定せず不明 (None)",
          fo["enable_degenerate_environment_check"] is None)
    check("ティックが無ければ両方不明",
          stream([]).flags_implied()["enable_ndt_stability_check"] is None)


def test_tick_timing() -> None:
    print("\n[11] タイマの回り方")
    t0, dt = 1_000_000_000_000, 300_000_000
    # 5 本目のティックが落ちた列 (間隔が 1 つだけ 2 倍になる)。
    steps = [0, 1, 2, 3, 5, 6]
    st = sfdbg.parse_stream([(t0 + k * dt, UPDATED) for k in steps], run_id="synth")
    t = st.tick_timing()
    check("間隔の中央値が update_interval の実測",
          abs(t["dt_median_s"] - 0.3) < 1e-9, str(t["dt_median_s"]))
    check("落ちたティックを数える", t["n_dt_over_1_5x"] == 1, str(t))
    check("最小間隔は落ちの影響を受けない", abs(t["dt_min_s"] - 0.3) < 1e-9,
          str(t["dt_min_s"]))
    check("ticks.csv は丸めずに往復する (KF 軌跡を後から再現できる)",
          sfdbg._fmt_cell(1.0005461758249645) == "1.0005461758249645")
    check("1 本しか無ければ None", sfdbg.parse_stream([(t0, UPDATED)]).tick_timing()
          ["dt_median_s"] is None)


# ---------------------------------------------------------------------------
# 12. ticks.csv の往復
# ---------------------------------------------------------------------------
def test_csv_roundtrip() -> None:
    print("\n[12] ticks.csv の書き -> 読み (bag を捨てた後の一次資料)")
    tmp = Path(tempfile.mkdtemp(prefix="sfdbg_"))
    try:
        texts = [UPDATED] + [reject(b) for b, _ in REJECTS.values()] + [UPDATED]
        st = stream(texts, run_id="run1")
        for gz in (True, False):
            path = tmp / ("run1.ticks.csv.gz" if gz else "run1.ticks.csv")
            n = sfdbg.write_ticks_csv(path, st.ticks)
            back = sfdbg.read_ticks_csv(path)
            tag = "gz" if gz else "plain"
            check(f"行数 ({tag})", n == len(st) == len(back), f"{n} / {len(back)}")
            same_rows = st.rows() == back.rows()
            check(f"全列が往復する ({tag})", same_rows)
            if not same_rows:
                for a, b in zip(st.rows(), back.rows()):
                    if a != b:
                        print(f"     差分: {[k for k in a if a[k] != b[k]]}")
                        break
            check(f"summary の主要項目が一致 ({tag})",
                  (back.reason_histogram() == st.reason_histogram()
                   and back.observed_gates() == st.observed_gates()
                   and back.accept_rate == st.accept_rate
                   and back.cascade() == st.cascade()
                   and back.kf_trend() == st.kf_trend()
                   and back.environment_ids() == st.environment_ids()))
        check("run_id が CSV から復元される",
              sfdbg.read_ticks_csv(tmp / "run1.ticks.csv").run_id == "run1")
        # 列が足りない CSV は静かに壊れるのではなく例外にする。
        broken = tmp / "broken.csv"
        broken.write_text("tick_idx,reason\n0,Accepted\n", encoding="utf-8")
        try:
            sfdbg.read_ticks_csv(broken)
            check("列不足は例外", False)
        except sfdbg.DebugInfoError:
            check("列不足は例外", True)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_summary_shape() -> None:
    print("\n[13] summary (meta.json に入る形)")
    st = stream([UPDATED] * 3 + [reject(REJECTS["VelocityTooLow"][0])])
    s = st.summary()
    want = {"topic", "n_ticks", "n_accepted", "accept_rate", "reason_histogram",
            "reason_histogram_note", "observed_gates", "observed_gates_note",
            "gate_conflicts", "reason_templates", "unknown", "tick_timing",
            "cascade", "environment_ids", "flags_implied", "kf_trend",
            "ndt_stability_no_sample", "warnings"}
    check("キーが揃っている", set(s) == want, str(sorted(set(s) ^ want)))
    import json  # noqa: PLC0415  meta.json に入れられることの確認
    check("JSON に落ちる (meta.json に入る)",
          isinstance(json.dumps(s, ensure_ascii=False), str))
    check("設計 §出力 4 の 3 項目がここから取れる",
          s["reason_histogram"] and s["accept_rate"] == 0.75
          and "max_angular_velocity" in s["observed_gates"])
    check("雛形は理由ごとに 1 つ",
          set(s["reason_templates"]) == {"Accepted", "VelocityTooLow"})


def test_from_run() -> None:
    print("\n[14] RunData から (debug_info が無い bag)")

    class _Run:
        run_id = "no_debug"

        def get(self, key):
            return None

    # debug_info は任意トピック。無いことを「異常」にしてはいけない (V8④)。
    check("debug_info が無ければ None を返す (例外にしない)",
          sfdbg.from_run(_Run()) is None)


# ---------------------------------------------------------------------------
def main() -> int:
    test_updated()
    test_rejects()
    test_templates()
    test_cascade()
    test_histogram()
    test_window_and_kf()
    test_observed_gates()
    test_compare_gates()
    test_node_params_yaml()
    test_env_and_flags()
    test_tick_timing()
    test_csv_roundtrip()
    test_summary_shape()
    test_from_run()

    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全て OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
