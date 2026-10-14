#!/usr/bin/env python3
"""sfagg.decide の自己テスト（Phase D Step 0: 統計層の一本化の回帰）。

    python3 test_sfagg_decide.py

設計: docs/localization/phase_D/phase_d_execution_plan.md §2.2 / §4

見るもの:

    R0  **移設で数値が動いていないこと。** `sf_sigma_run.py` を Phase C の 09-17 と
        同じ引数で走らせ、凍結してある `phase_c_sigma_run_{sw,ne}_20260917_dry.json` と
        `generated_at` 以外が完全一致すること。走行データが無い環境では skip する
    R1  `apply_road_state` — 計画 §2.4 の路面ルール（雨中・ウェットは default でも strict でも
        外す / 要注意は default では残る / 路面判定が無い走行は残して報告 / ベースライン側は
        絞らず `wet_base` で返すだけ）
    R2  `split_accept` — P2 棄却は理由つきで落ちる。`x_hat_run_latcorr` が無い run.json は
        **棄却ではなく SystemExit**（古い Stage 2 の出力は再集計が正しい対処）
    R3  `evaluate` の内部整合 — σ_eff = σ̂·√(1/N+1/N_base)、デッドバンド = k·σ_eff、
        完了条件 = 点推定 ∧ 別日、σ̂ の出どころが F で切り替わること
    R4  `day_groups` — 日ごとの群平均・日間 std・日内 std（プール）
    R6  `group_action` — **V11**: `blocked`（N 不足 / 単日 / σ̂ > c(N)）が `none` と
        区別されること。`escalated`（|Δ| > max_step）と `proposed` の境目
    R7  `merge_groups` — 計画 §2.6: 門番（差の検定）・逆分散加重・blocked の伝播・符号違い
    R8  `bias_note` — Δ に残る x̂_base 由来の偏りの注記（計画 §2.5、申し送り 2）
    R9  **気温補正**（2026-10-13）— `normalize_temp_spec` の検証、`apply_temp_correction` が
        主列を動かさないこと、**区間ごとに当てても走行代表値に当てても等価**であること、
        基準温度 `t_ref_c` を動かしても Δ と σ̂ が変わらないこと、気温欠損は列ごと None、
        `population_issues` が係数の食い違いと「補正なしで凍結したベースライン」を弾くこと

ROS 不要。R0 以外は合成データだけで閉じる。
"""

from __future__ import annotations

import io
import json
import math
import sys
from contextlib import redirect_stdout, redirect_stderr
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import decide as sfd  # noqa: E402
from sfagg import stats as sfst  # noqa: E402

HERE = Path(__file__).resolve().parent
_FAILED: list[str] = []
_SKIPPED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def skip(name: str, why: str) -> None:
    print(f"  -- {name}  skip: {why}")
    _SKIPPED.append(name)


def mkrun(rid: str, x: float, *, p2: bool = True, date_ns: int | None = None,
          latcorr: float | None = None, gap: float | None = None) -> dict:
    """run.json の最小形（decide が見る鍵だけ）。"""
    r: dict = {"run_id": rid, "x_hat_run": x, "p2_verdict": p2,
               "estimator": "regress_arc", "config_fingerprint": "f" * 64,
               "sections_used": ["sf_044", "sf_102"], "regress_gap": gap,
               "aggregation": {"delta_ms": 45.9}, "_path": f"{rid}.run.json", "_sha256": ""}
    if latcorr is not None:
        r["x_hat_run_latcorr"] = latcorr
    if date_ns is not None:
        r["inputs"] = {"stage1_bags": {"start_ns": date_ns}}
    return r


# ---------------------------------------------------------------------------
def test_r0_frozen_outputs() -> None:
    """R0 — 移設前の出力 JSON と完全一致すること。"""
    print("\n[R0] 統計層の移設で数値が動いていないこと（Phase C 09-17 の凍結出力との突合）")
    import sf_sigma_run as cli
    for g in ("sw", "ne"):
        frozen = HERE / "results" / "analysis" / "phase_c" / f"phase_c_sigma_run_{g}_20260917_dry.json"
        runs = HERE / "results" / "runs" / f"runs_{g}53_pb"
        base = HERE / "results" / "baseline" / f"baseline_{g}.json"
        road = HERE / "results" / "analysis" / "phase_c" / "phase_c_road_state_20260917.json"
        sections = HERE / "results" / "sections" / f"sf_measurement_sections_{g}_a4_53_a9_53.yaml"
        if not (frozen.exists() and runs.is_dir() and base.exists() and road.exists()):
            skip(f"R0 {g}", "凍結出力か走行データが無い")
            continue
        out = HERE / f".tmp_decide_{g}.json"
        buf = io.StringIO()
        with redirect_stdout(buf), redirect_stderr(buf):
            rc = cli.main(["--baseline", str(base), "--runs", str(runs / "*.run.json"),
                           "--sections", str(sections), "--road-state", str(road),
                           "--label", g, "--json", str(out)])
        got = json.loads(out.read_text(encoding="utf-8"))
        want = json.loads(frozen.read_text(encoding="utf-8"))
        out.unlink(missing_ok=True)
        # `generated_at` は毎回動く。`baseline` / `road_state` は渡したパスがそのまま入るので
        # 基底名で比べる（テストは絶対パスで呼ぶ、09-17 は相対パスで呼んだ）。
        for d in (got, want):
            d.pop("generated_at", None)
            for k in ("baseline", "road_state"):
                if d.get(k):
                    d[k] = Path(d[k]).name
        diff = [k for k in set(got) | set(want) if got.get(k) != want.get(k)]
        check(f"R0 {g} 完全一致（exit {rc}）", not diff,
              "" if not diff else f"食い違う鍵: {diff}")


def test_r1_road_state() -> None:
    print("\n[R1] apply_road_state — 計画 §2.4 の路面ルール")
    cur = [mkrun("dry1", 0.9977), mkrun("caution1", 0.9976), mkrun("wet1", 0.9975),
           mkrun("rain1", 0.9974), mkrun("unknown1", 0.9973)]
    base = [mkrun("b1", 0.9977), mkrun("bwet", 0.9970)]
    road = {"runs": {
        "dry1": {"verdict": "乾", "hours_since_rain": None},
        "caution1": {"verdict": "要注意", "hours_since_rain": 30.0},
        "wet1": {"verdict": "ウェット", "hours_since_rain": 3.0},
        "rain1": {"verdict": "雨中", "hours_since_rain": 0.0},
        "bwet": {"verdict": "雨中", "hours_since_rain": 0.0},
    }}
    kept, rej, missing, wet_base = sfd.apply_road_state(cur, base, road, "default")
    ids = [str(r["run_id"]) for r in kept]
    check("R1 default: 乾・要注意は残る", ids == ["dry1", "caution1", "unknown1"], f"{ids}")
    check("R1 default: 雨中・ウェットは棄却", sorted(r[0] for r in rej) == ["rain1", "wet1"],
          f"{[r[0] for r in rej]}")
    check("R1 棄却理由に路面判定と方針が出る",
          all("計画 §2.4" in r[1] and "--wet-policy default" in r[1] for r in rej))
    check("R1 路面判定が無い走行は残して報告", missing == ["unknown1"] and "unknown1" in ids)
    check("R1 ベースラインは絞らず wet_base で返す", wet_base == ["bwet"] and len(base) == 2)

    kept_s, rej_s, _, _ = sfd.apply_road_state(cur, base, road, "strict")
    ids_s = [str(r["run_id"]) for r in kept_s]
    check("R1 strict: 要注意も外れる", ids_s == ["dry1", "unknown1"], f"{ids_s}")
    check("R1 strict の棄却は 3 本", len(rej_s) == 3)

    kept_n, rej_n, miss_n, wb_n = sfd.apply_road_state(cur, base, None, "default")
    check("R1 road=None なら素通り",
          len(kept_n) == len(cur) and not rej_n and not miss_n and not wb_n)


def test_r2_split_accept() -> None:
    print("\n[R2] split_accept — P2 棄却と、古い Stage 2 の出力の扱い")
    runs = [mkrun("ok1", 0.9977), mkrun("ng1", 0.9976, p2=False), mkrun("nan1", float("nan"))]
    runs[1]["p2_failed_sections"] = ["sf_102"]
    runs[1]["p2_gate_histogram"] = {"coverage": 1}
    ok, rej = sfd.split_accept(runs)
    check("R2 P2 合格だけ通る", [str(r["run_id"]) for r in ok] == ["ok1"])
    check("R2 棄却理由に区間とゲートが出る",
          any(r[0] == "ng1" and "sf_102" in r[1] and "coverage" in r[1] for r in rej))
    check("R2 x̂ が有限でない走行も棄却", any(r[0] == "nan1" for r in rej))

    old = [mkrun("old1", 0.9977)]                       # x_hat_run_latcorr が無い
    try:
        sfd.split_accept(old, "x_hat_run_latcorr")
        check("R2 補正列が無い run.json は SystemExit", False, "例外が飛ばなかった")
    except SystemExit as e:
        check("R2 補正列が無い run.json は SystemExit（棄却ではない）",
              "再集計" in str(e), f"{e}")


def test_r3_evaluate() -> None:
    print("\n[R3] evaluate の内部整合")
    nb, n = 7, 22
    xb = [0.9977 + 0.0003 * math.sin(i) for i in range(nb)]
    xc = [0.9972 + 0.0004 * math.sin(i * 1.7) for i in range(n)]
    ev = sfd.evaluate(xb, xc, target=2e-4, ci_level=0.90, min_runs=3,
                      f_level=0.95, k=2.5, n_days=4)
    check("R3 σ_eff = σ̂·√(1/N+1/N_base)",
          math.isclose(ev["sigma_eff_pooled"],
                       ev["sigma_used"] * math.sqrt(1 / n + 1 / nb), rel_tol=1e-12))
    check("R3 デッドバンド = k·σ_eff",
          math.isclose(ev["dead_band"], 2.5 * ev["sigma_eff_pooled"], rel_tol=1e-12))
    check("R3 c(N) = 目標/√(1/N+1/N_base)",
          math.isclose(ev["c_n"], 2e-4 / math.sqrt(1 / n + 1 / nb), rel_tol=1e-12))
    check("R3 完了条件 = 点推定 ∧ 別日",
          ev["complete_ok"] == bool(ev["point_ok"] and ev["multi_day"]))
    check("R3 Δ = x̄_cur − x̂_base",
          math.isclose(ev["delta"], sum(xc) / n - sum(xb) / nb, rel_tol=1e-9))
    check("R3 F が通っていれば σ̂ はプール",
          (ev["sigma_used_source"] == "pooled") == bool(ev["f_ok"] is not False))

    # F を意図的に破る（判定群の分散をベースラインの 10 倍にする）
    xc2 = [0.9972 + 0.004 * math.sin(i * 1.7) for i in range(n)]
    ev2 = sfd.evaluate(xb, xc2, target=2e-4, ci_level=0.90, min_runs=3,
                       f_level=0.95, k=2.5, n_days=4)
    check("R3 F が破れたら σ̂ は非プール（判定群だけの std）",
          ev2["f_ok"] is False and ev2["sigma_used_source"] == "nonpooled")
    check("R3 非プールの σ̂ は判定群の std",
          math.isclose(ev2["sigma_used"], ev2["sigma_cur"]["sigma_run_raw"], rel_tol=1e-12))

    # 判定群が無いとき（現状値の読み）
    ev0 = sfd.evaluate(xb, [], target=2e-4, ci_level=0.90, min_runs=3,
                       f_level=0.95, k=2.5, n_days=0)
    # N=0 でもプールの式は成立する（df = N_base−1、σ̂ = s_base ちょうど）ので `source` は
    # "pooled" のままになる。値がベースライン単群と一致していることを見る。
    check("R3 N=0 の σ̂ はベースライン単群と一致",
          math.isclose(ev0["sigma_used"], ev0["sigma_base"]["sigma_run_raw"], rel_tol=1e-12)
          and ev0["sigma_used_df"] == nb - 1, f"{ev0['sigma_used_source']}")
    check("R3 N=0 では完了条件は未達（点推定も別日も立たない）",
          ev0["complete_ok"] is False and ev0["point_ok"] is False)
    check("R3 到達限界 c(∞) = 目標·√N_base",
          math.isclose(ev0["c_inf"], 2e-4 * math.sqrt(nb), rel_tol=1e-12))


def test_r4_day_groups() -> None:
    print("\n[R4] day_groups — 日ごとの群平均と日内 / 日間 std")
    day1 = 1_784_000_000_000_000_000            # 2026-07-23 相当（日付そのものは問わない）
    day2 = day1 + 86_400 * 10**9
    cur = [mkrun("a", 0.9970, date_ns=day1), mkrun("b", 0.9974, date_ns=day1),
           mkrun("c", 0.9980, date_ns=day2), mkrun("d", 0.9984, date_ns=day2)]
    dg = sfd.day_groups(cur)
    check("R4 日数 2", dg["n_days"] == 2, f"{sorted(dg['days'])}")
    means = [v["mean"] for v in dg["days"].values()]
    check("R4 群平均", all(math.isclose(m, e, rel_tol=1e-12)
                          for m, e in zip(means, [0.9972, 0.9982])), f"{means}")
    check("R4 日間 std は群平均の std",
          math.isclose(dg["between_day_std"], sfst.np.std(means, ddof=1), rel_tol=1e-9))
    # 2 日とも日内 std が同じ（0.0004/√2）なので、プールしてもその値になる
    within = float(sfst.np.std([0.9970, 0.9974], ddof=1))
    check("R4 日内 std はプール", math.isclose(dg["within_day_std"], within, rel_tol=1e-9),
          f"{dg['within_day_std']} vs {within}")
    check("R4 1 日しか無ければ日間 std は None",
          sfd.day_groups(cur[:2])["between_day_std"] is None)


def test_r5_band_check() -> None:
    print("\n[R5] band_check — regress_gap の帯")
    band = {"lo_pct": -0.069, "hi_pct": -0.0328}
    cur = [mkrun("in", 0.9977, gap=-0.045), mkrun("out", 0.9977, gap=-0.10),
           mkrun("none", 0.9977, gap=None)]
    rows = sfd.band_check(cur, band)
    check("R5 帯の内外を判定", [r["inside"] for r in rows] == [True, False, None],
          f"{[r['inside'] for r in rows]}")
    check("R5 帯が無ければ判定しない",
          all(r["inside"] is None for r in sfd.band_check(cur, None)))


def test_r6_group_action() -> None:
    print("\n[R6] group_action — V11: blocked と none の区別（計画 §2.4）")
    nb = 7

    def ev_of(xc, n_days=4):
        xb = [0.9977 + 0.0003 * math.sin(i) for i in range(nb)]
        return sfd.evaluate(xb, xc, target=2e-4, ci_level=0.90, min_runs=3,
                            f_level=0.95, k=2.5, n_days=n_days)

    # 差が無い判定群（σ̂ が c(N) の下）
    quiet = [0.9977 + 0.0003 * math.sin(i * 1.7) for i in range(22)]
    a, why = sfd.group_action(ev_of(quiet))
    check("R6 差が小さければ none", a == sfd.ACTION_NONE, f"{a}: {why}")

    # Δ を故意に大きくする（デッドバンドの外、max_step の内）
    loud = [x - 0.0010 for x in quiet]
    a, why = sfd.group_action(ev_of(loud))
    check("R6 |Δ| > k·σ_eff なら proposed", a == sfd.ACTION_PROPOSED, f"{a}: {why}")

    # max_step 超え
    a, why = sfd.group_action(ev_of([x - 0.010 for x in quiet]), max_step=0.005)
    check("R6 |Δ| > max_step なら escalated", a == sfd.ACTION_ESCALATED, f"{a}: {why}")

    # N 不足
    a, why = sfd.group_action(ev_of(quiet[:2]))
    check("R6 N < min_runs は blocked（none ではない）",
          a == sfd.ACTION_BLOCKED and "min_runs" in why, f"{a}: {why}")

    # 単日
    a, why = sfd.group_action(ev_of(quiet, n_days=1))
    check("R6 単日は blocked（完了条件『N に別日を含む』）",
          a == sfd.ACTION_BLOCKED and "日ぶん" in why, f"{a}: {why}")

    # σ̂ > c(N)：判定群のばらつきを大きくする
    noisy = [0.9977 + 0.0020 * math.sin(i * 1.7) for i in range(22)]
    ev = ev_of(noisy)
    a, why = sfd.group_action(ev)
    check("R6 σ̂ > c(N) は blocked（差が無いのではなく判定できない）",
          a == sfd.ACTION_BLOCKED and "c(N)" in why, f"{a}: {why}")
    check("R6 blocked の理由に必要 N か到達限界が出る",
          ("本" in why) or ("到達限界" in why), why)
    a2, _ = sfd.group_action(ev, require_sigma_le_c_n=False)
    check("R6 require_sigma_le_c_n=False なら判定に進む", a2 != sfd.ACTION_BLOCKED, f"{a2}")


def test_r7_merge_groups() -> None:
    print("\n[R7] merge_groups — 計画 §2.6（差の検定で門番して逆分散加重）")
    k = 2.5

    def ev(delta, sigma_eff, n=22, n_days=4):
        return {"delta": delta, "sigma_eff_pooled": sigma_eff, "n": n, "n_days": n_days,
                "k": k, "dead_band": k * sigma_eff}

    ok = (sfd.ACTION_NONE, "")
    # 09-17 の実データ（計画 §0.2）
    evals = {"sw": ev(-4.590e-4, 1.9085e-4), "ne": ev(-2.153e-6, 1.8654e-4)}
    mg = sfd.merge_groups(evals, {"sw": ok, "ne": ok}, k=k)
    check("R7 門番を通る（差 0.0457% < 判定幅 0.0667%）", mg["gate_ok"] is True,
          f"{mg['pairs']}")
    check("R7 合流 Δ は逆分散加重", math.isclose(mg["delta"], -2.25e-4, abs_tol=2e-6),
          f"{100 * mg['delta']:+.4f}%")
    check("R7 合流 σ_eff = 1/√Σ(1/σ²)",
          math.isclose(mg["sigma_eff"], 1 / math.sqrt(1 / 1.9085e-4 ** 2 + 1 / 1.8654e-4 ** 2),
                       rel_tol=1e-9))
    check("R7 合流して none", mg["action"] == sfd.ACTION_NONE and mg["significant"] is False,
          f"{mg['action']}")

    # 片群だけ動いた（Phase C の SW ステップ −0.094%）
    evals2 = {"sw": ev(-9.4e-4, 1.9085e-4), "ne": ev(-2.153e-6, 1.8654e-4)}
    mg2 = sfd.merge_groups(evals2, {"sw": ok, "ne": ok}, k=k)
    check("R7 片群だけ 0.094% 動いたら門番が落ちて escalated",
          mg2["gate_ok"] is False and mg2["action"] == sfd.ACTION_ESCALATED, f"{mg2['action']}")
    check("R7 escalated の理由に群名と差が出る",
          "sw" in mg2["reason"] and "ne" in mg2["reason"], mg2["reason"])

    # 両群が同符号・同程度に動いた（車両側のドリフト）
    evals3 = {"sw": ev(-6.0e-4, 1.9085e-4), "ne": ev(-5.5e-4, 1.8654e-4)}
    mg3 = sfd.merge_groups(evals3, {"sw": ok, "ne": ok}, k=k)
    check("R7 両群が同じ向きに動けば proposed",
          mg3["gate_ok"] is True and mg3["action"] == sfd.ACTION_PROPOSED, f"{mg3['action']}")

    # blocked の伝播
    mg4 = sfd.merge_groups(evals, {"sw": (sfd.ACTION_BLOCKED, "σ̂ > c(N)"), "ne": ok}, k=k)
    check("R7 片群が blocked なら合流しない",
          mg4["action"] == sfd.ACTION_BLOCKED and mg4["blocked_groups"] == ["sw"],
          f"{mg4['action']}")
    check("R7 blocked のとき合流 Δ は出さない", not math.isfinite(mg4["delta"]))

    # 符号違い
    mg5 = sfd.merge_groups({"sw": ev(-5.0e-4, 1.9e-4), "ne": ev(+4.0e-4, 1.9e-4)},
                           {"sw": ok, "ne": ok}, k=k)
    check("R7 符号が食い違ったら記録する（門番は別）", mg5["sign_mismatch"] is True)


def test_r8_bias_note() -> None:
    print("\n[R8] bias_note — Δ に残る x̂_base 由来の偏り（計画 §2.5）")
    lines = sfd.bias_note(-4.59e-4, [-0.03, -0.02])
    check("R8 3 行出る", len(lines) == 3, f"{lines}")
    check("R8 偏りを引いた実効 Δ が出る",
          "-0.0259" in lines[2] and "-0.0159" in lines[2], lines[2])
    check("R8 偏りが未設定なら何も出さない", sfd.bias_note(-4.59e-4, None) == [])


def test_r9_temp_correction() -> None:
    # --- 設定の検証 ---
    check("R9 None は補正なし", sfd.normalize_temp_spec(None) is None)
    ok = sfd.normalize_temp_spec({"beta_t_per_k": 9.0e-5, "t_ref_c": 20.8, "source": "s"})
    check("R9 正常な spec", ok == {"beta_t_per_k": 9.0e-5, "t_ref_c": 20.8, "source": "s"}, str(ok))
    check("R9 t_ref_c の既定は 0",
          sfd.normalize_temp_spec({"beta_t_per_k": 1e-4})["t_ref_c"] == 0.0)
    for bad, why in (({"t_ref_c": 1.0}, "beta_t_per_k 無し"), (9e-5, "辞書でない"),
                     ({"beta_t_per_k": "abc"}, "数値でない"),
                     ({"beta_t_per_k": float("nan")}, "非有限")):
        try:
            sfd.normalize_temp_spec(bad)
            check(f"R9 不正な spec は SystemExit（{why}）", False, "通ってしまった")
        except SystemExit:
            check(f"R9 不正な spec は SystemExit（{why}）", True)

    spec = {"beta_t_per_k": 9.0e-5, "t_ref_c": 20.8}
    road = {"runs": {"a": {"temp_c": 30.8}, "b": {"temp_c": 20.8}, "c": {"temp_c": None}}}

    # --- 主列を動かさない / 値が式どおり ---
    runs = [mkrun("a", 0.998), mkrun("b", 0.997)]
    out, miss = sfd.apply_temp_correction(runs, road, spec)
    check("R9 x_hat_run は 1 ビットも動かない",
          out[0]["x_hat_run"] == 0.998 and out[1]["x_hat_run"] == 0.997)
    check("R9 x̂_tcorr = x̂ − βT·(T − T_ref)（加算）",
          abs(out[0]["x_hat_run_tcorr"] - (0.998 - 9.0e-5 * 10.0)) < 1e-15,
          str(out[0]["x_hat_run_tcorr"]))
    check("R9 基準温度ちょうどなら恒等", out[1]["x_hat_run_tcorr"] == 0.997)
    check("R9 気温が無ければ列ごと None（部分集合を作らない）",
          sfd.apply_temp_correction([mkrun("c", 0.996)], road, spec)[0][0]["x_hat_run_tcorr"] is None)
    check("R9 気温が無い走行は missing で返る",
          sfd.apply_temp_correction([mkrun("c", 0.996)], road, spec)[1] == ["c"])
    check("R9 spec=None なら主列と同値・定義は空に縮退",
          sfd.apply_temp_correction([mkrun("a", 0.998)], road, None)[0][0] == dict(
              sfd.apply_temp_correction([mkrun("a", 0.998)], road, None)[0][0],
              x_hat_run_tcorr=0.998, temperature_correction={}))

    # --- **区間ごとに当てても走行代表値に当てても等価**（Stage 3 で当ててよい根拠）---
    w, xs, T = [0.6153846153846154, 0.38461538461538464], [0.9981, 0.9975], 30.8
    c = 9.0e-5 * (T - 20.8)
    per_section = sum(wi * (xi - c) for wi, xi in zip(w, xs))
    per_run = sum(wi * xi for wi, xi in zip(w, xs)) - c
    check("R9 区間ごとの補正と走行代表値への補正が等価", abs(per_section - per_run) < 1e-15,
          f"{per_section!r} vs {per_run!r}")

    # --- 基準温度の取り方に Δ と σ̂ が依らない ---
    base = [mkrun("b1", 0.9980), mkrun("b2", 0.9982)]
    cur = [mkrun("c1", 0.9970), mkrun("c2", 0.9974)]
    rd = {"runs": {"b1": {"temp_c": 21.0}, "b2": {"temp_c": 22.0},
                   "c1": {"temp_c": 30.0}, "c2": {"temp_c": 33.0}}}
    got = []
    for tref in (0.0, 20.8, 30.0):
        sp = {"beta_t_per_k": 9.0e-5, "t_ref_c": tref}
        b2, _ = sfd.apply_temp_correction([dict(r) for r in base], rd, sp)
        c2, _ = sfd.apply_temp_correction([dict(r) for r in cur], rd, sp)
        xb = [sfd.x_of(r, "x_hat_run_tcorr") for r in b2]
        xc = [sfd.x_of(r, "x_hat_run_tcorr") for r in c2]
        ev = sfd.evaluate(xb, xc, target=2e-4, ci_level=0.90, min_runs=1,
                          f_level=0.95, k=2.5, n_days=2)
        got.append((round(ev["delta"], 12), round(ev["sigma_used"], 12)))
    check("R9 t_ref_c を動かしても Δ と σ̂ が変わらない", len(set(got)) == 1, str(got))

    # --- 母集団検査 ---
    a = mkrun("a", 0.998); a["temperature_correction"] = dict(spec)
    b = mkrun("b", 0.998); b["temperature_correction"] = {"beta_t_per_k": 8.0e-5, "t_ref_c": 20.8}
    bad = [i for i in sfd.population_issues([a], [b], None, "x_hat_run_tcorr") if "気温補正" in i]
    check("R9 係数が違う走行は母集団検査で落ちる", len(bad) == 1, str(bad))
    check("R9 同じ係数なら通る",
          not [i for i in sfd.population_issues([a], [a], None, "x_hat_run_tcorr") if "気温補正" in i])
    nospec = [i for i in sfd.population_issues([a], [a], {"kind": "sf_baseline"}, "x_hat_run_tcorr")
              if "temperature_correction" in i]
    check("R9 補正なしで凍結したベースラインは弾く", len(nospec) == 1, str(nospec))
    bd = {"kind": "sf_baseline", "temperature_correction": dict(spec)}
    check("R9 定義が一致するベースラインは通る",
          not [i for i in sfd.population_issues([a], [a], bd, "x_hat_run_tcorr")
               if "temperature_correction" in i])

    # --- split_accept に注入列を渡したら実装の誤用として落ちる ---
    try:
        sfd.split_accept([mkrun("a", 0.998)], "x_hat_run_tcorr")
        check("R9 split_accept に注入列を渡すと ValueError", False, "通ってしまった")
    except ValueError:
        check("R9 split_accept に注入列を渡すと ValueError", True)

    # --- build_baseline が 3 キーを書く ---
    frozen = sfd.build_baseline(out, "t")
    check("R9 baseline に x_hat_runs_tcorr / x_hat_base_tcorr / temperature_correction",
          all(k in frozen for k in ("x_hat_runs_tcorr", "x_hat_base_tcorr", "temperature_correction")))
    check("R9 baseline の x_hat_base は主列のまま",
          abs(frozen["x_hat_base"] - (0.998 + 0.997) / 2) < 1e-15)


def test_r10_exit_codes() -> None:
    """`sf_decide.py` の終了コードが docstring の規約どおりであること（2026-10-14）。

    **`raise SystemExit("エラー: …")` は Python では exit 1。**
    だがこのスクリプトの 1 は `proposed`（提案あり）なので、母集団が割れて止まったのに
    「書き換えを提案した」と読まれる。意味が正反対になるので `_main()` が 2 に直す。
    """
    print("\n[R10] 終了コードの規約")
    import subprocess  # noqa: PLC0415

    here = Path(__file__).resolve().parent
    bad = here / "_r10_bad_policy.yaml"
    bad.write_text("schema_version: 1\n", encoding="utf-8")          # groups: が無い
    try:
        r = subprocess.run([sys.executable, str(here / "sf_decide.py"),
                            "--policy", str(bad), "--no-ledger"],
                           capture_output=True, text=True, check=False)
        check("設定が不正なら exit 2（1 = proposed と取り違えない）", r.returncode == 2,
              f"rc={r.returncode}")
        check("理由が stderr に出る", "groups" in r.stderr, r.stderr.strip()[:80])
        r2 = subprocess.run([sys.executable, str(here / "sf_decide.py"), "--help"],
                            capture_output=True, text=True, check=False)
        check("--help は 0 のまま（argparse の SystemExit は通す）", r2.returncode == 0)
    finally:
        bad.unlink(missing_ok=True)


def test_r11_policy_template() -> None:
    """テンプレート `policy_odaiba_shinagawa.yaml` の既定（2026-10-14）。

    **気温補正は既定で有効。** 新しいキャンペーンはこのテンプレートから
    `policy.yaml` を作るので、ここが無効だと補正なしで回り始める。
    補正しないと σ̂ に季節昇温が乗り、実測では完了条件が通らなくなる
    （整備イベントで切った判定群で 0.055% → 0.069%）。
    """
    print("\n[R11] policy テンプレートの既定")
    import yaml  # noqa: PLC0415

    p = Path(__file__).resolve().parent / "policy_odaiba_shinagawa.yaml"
    doc = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    pop = doc.get("population") or {}
    tc = pop.get("temperature_correction")
    check("気温補正が既定で有効", isinstance(tc, dict) and tc.get("beta_t_per_k") is not None,
          str(tc))
    check("係数は +0.090 %/10K", tc and abs(float(tc["beta_t_per_k"]) - 9.0e-5) < 1e-12,
          str(tc and tc.get("beta_t_per_k")))
    check("T_ref はベースラインの走行時気温",
          tc and abs(float(tc["t_ref_c"]) - 20.8) < 1e-9)
    check("**road_state が併記されている**（気温の出どころが無いと判定群が空になる）",
          bool(pop.get("road_state")), str(pop.get("road_state")))
    check("normalize_temp_spec を通る", sfd.normalize_temp_spec(tc) is not None)
    check("pcd_digest の既定は require", pop.get("pcd_digest") == "require",
          str(pop.get("pcd_digest")))


def main() -> int:
    test_r1_road_state()
    test_r2_split_accept()
    test_r3_evaluate()
    test_r4_day_groups()
    test_r5_band_check()
    test_r6_group_action()
    test_r7_merge_groups()
    test_r8_bias_note()
    test_r9_temp_correction()
    test_r0_frozen_outputs()
    test_r10_exit_codes()
    test_r11_policy_template()
    print()
    if _SKIPPED:
        print(f"skip {len(_SKIPPED)} 件: " + ", ".join(_SKIPPED))
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全項目 OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
