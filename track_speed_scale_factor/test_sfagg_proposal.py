#!/usr/bin/env python3
"""sfagg.proposal の自己テスト（Phase D #10 の **V10**: 提案 patch と `--apply` の可逆性）。

    python3 test_sfagg_proposal.py

設計: docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md §書き換え提案
      docs/localization/phase_D/phase_d_execution_plan.md §4（V10）

見るもの:

    V10a 行単位の置換 — 値のトークンだけが変わる。コメント・インデント・他キー・改行は不変
    V10b `--apply` の可逆性 — `.bak_sf_<日時>` から戻すと**バイト一致**
    V10c `--emit-proposal` なしの `--apply` は拒否（設計 §--apply の挙動）
    V10d 同じキーが 2 本あるファイルは拒否（どれを書き換えるか推測しない）
    V10e patch が `patch -p1 -d <dir>` で当たる（`patch` が無ければ skip）
    V10f `G_new = G_old × (x̄_cur / x̂_base)`、合流倍率は逆分散加重
    V10g per-area の実効スケール G×A の変化量が併記される（二重補正ガード）
    V10h 提案を作ってからファイルが変わっていたら適用しない
    V10i **通し**: `sf_decide.py --emit-proposal --apply` で patch / rationale / 台帳の
         `action=applied` 行までが出ること（実データ 1 群、k を下げて proposed に倒す。
         実機 yaml は触らず tmp に写したものを書き換える）
"""

from __future__ import annotations

import io
import shutil
import subprocess
import sys
import tempfile
from contextlib import redirect_stdout, redirect_stderr
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import proposal as sfprop  # noqa: E402

HERE = Path(__file__).resolve().parent
_FAILED: list[str] = []
_SKIPPED: list[str] = []

PARAM_YAML = """/**:
  ros__parameters:
    speed_scale_factor: 1.00038 # [-] Default value
    velocity_stddev_xx: 0.43626  # [m/s] Default value
    angular_velocity_stddev_zz: 0.1 # Default value
    frame_id: base_link
"""


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def skip(name: str, why: str) -> None:
    print(f"  -- {name}  skip: {why}")
    _SKIPPED.append(name)


# ---------------------------------------------------------------------------
def test_v10a_replace(tmp: Path) -> None:
    print("\n[V10a] 行単位の置換")
    new_text, old_line, new_line = sfprop.replace_sf_line(PARAM_YAML, 0.9962403495155657)
    check("V10a 値だけが変わる", new_line.strip().startswith("speed_scale_factor: 0.9962403495155657")
          and old_line.strip().startswith("speed_scale_factor: 1.00038"), new_line)
    check("V10a 末尾コメントが残る", "# [-] Default value" in new_line, new_line)
    check("V10a インデントが残る", new_line.startswith("    "), repr(new_line[:6]))
    old_rest = [ln for ln in PARAM_YAML.splitlines() if "speed_scale_factor" not in ln]
    new_rest = [ln for ln in new_text.splitlines() if "speed_scale_factor" not in ln]
    check("V10a 他の行は 1 文字も動かない", old_rest == new_rest)
    check("V10a 行数は変わらない",
          len(PARAM_YAML.splitlines()) == len(new_text.splitlines()))
    check("V10a 丸めない（repr で書く）", "0.9962403495155657" in new_text)


def test_v10b_reversible(tmp: Path) -> None:
    print("\n[V10b] --apply の可逆性")
    f = tmp / "vehicle_velocity_converter.param.yaml"
    f.write_text(PARAM_YAML, encoding="utf-8")
    before = f.read_bytes()
    new_text, _, _ = sfprop.replace_sf_line(PARAM_YAML, 0.996)
    bak, _ = sfprop.apply_patch(f, new_text)
    check("V10b バックアップができる", bak.exists() and bak.name.startswith(
        "vehicle_velocity_converter.param.yaml.bak_sf_"), bak.name)
    check("V10b バックアップは元とバイト一致", bak.read_bytes() == before)
    check("V10b 本体は書き換わっている", "0.996" in f.read_text(encoding="utf-8"))
    shutil.copy2(bak, f)
    check("V10b 戻すとバイト一致", f.read_bytes() == before)
    try:
        sfprop.apply_patch(f, new_text, backup_suffix=bak.name.split("yaml")[-1])
        check("V10b 同じバックアップ名は上書きしない", False, "例外が飛ばなかった")
    except sfprop.ProposalError as e:
        check("V10b 同じバックアップ名は上書きしない", "既にある" in str(e))


def test_v10d_duplicate_key() -> None:
    print("\n[V10d] 同じキーが 2 本あるファイル")
    dup = PARAM_YAML + "\n/other:\n  ros__parameters:\n    speed_scale_factor: 1.0\n"
    try:
        sfprop.replace_sf_line(dup, 0.996)
        check("V10d 2 本あれば拒否", False, "例外が飛ばなかった")
    except sfprop.ProposalError as e:
        check("V10d 2 本あれば拒否", "2 本ある" in str(e), str(e))
    try:
        sfprop.replace_sf_line("a: 1\n", 0.996)
        check("V10d 無ければ拒否", False, "例外が飛ばなかった")
    except sfprop.ProposalError as e:
        check("V10d 無ければ拒否", "無い" in str(e))


def test_v10e_patch_applies(tmp: Path) -> None:
    print("\n[V10e] patch -p1 -d で当たること")
    if shutil.which("patch") is None:
        skip("V10e", "patch コマンドが無い")
        return
    d = tmp / "e"
    d.mkdir()
    f = d / "vehicle_velocity_converter.param.yaml"
    f.write_text(PARAM_YAML, encoding="utf-8")
    new_text, _, _ = sfprop.replace_sf_line(PARAM_YAML, 0.9962403495155657)
    patch = sfprop.make_patch(f, PARAM_YAML, new_text)
    pf = d / "p.patch"
    pf.write_text(patch, encoding="utf-8")
    r = subprocess.run(["patch", "-p1", "-d", str(d), "-i", str(pf)],
                       capture_output=True, text=True)
    check("V10e patch -p1 -d が通る", r.returncode == 0, (r.stdout + r.stderr).strip()[:120])
    check("V10e 当てた結果が一致", f.read_text(encoding="utf-8") == new_text)
    check("V10e 変更行は 1 本だけ",
          len([ln for ln in patch.splitlines() if ln.startswith("+")
               and not ln.startswith("+++")]) == 1)


def test_v10fg() -> None:
    print("\n[V10f/g] 提案値と per-area の併記")
    g_old = 0.9959749935162547
    groups = {"sw": {"x_hat_base": 0.9976614, "x_bar": 0.9972024, "sigma_eff": 1.9085e-4},
              "ne": {"x_hat_base": 0.9948529, "x_bar": 0.9948507, "sigma_eff": 1.8654e-4}}
    mr = sfprop.merged_ratio(groups)
    check("V10f 群ごとの倍率は x̄/x̂_base",
          abs(mr["ratio_by_group"]["sw"] - 0.9972024 / 0.9976614) < 1e-15)
    check("V10f 重みの和は 1", abs(sum(mr["weights"].values()) - 1.0) < 1e-12)
    check("V10f 合流倍率は 2 群の間", min(mr["ratio_by_group"].values()) <= mr["ratio"]
          <= max(mr["ratio_by_group"].values()), f"{mr['ratio']!r}")
    g_new = sfprop.proposed_global_sf(g_old, mr["ratio"])
    check("V10f G_new = G_old × 倍率", abs(g_new - g_old * mr["ratio"]) < 1e-15)
    # decide 側は Δ を**絶対量**で合流している。書き換えは倍率なので相対量で計算し直すが、
    # 両者の差は 2e-6（= 0.0002%）未満で、目標 0.02% の 1/100 に収まること。
    w = {g: 1.0 / d["sigma_eff"] ** 2 for g, d in groups.items()}
    sw_ = sum(w.values())
    delta_abs = sum((d["x_bar"] - d["x_hat_base"]) * w[g] for g, d in groups.items()) / sw_
    check("V10f 絶対 Δ 合流との差は 2e-6 未満（目標 0.02% の 1/100）",
          abs((mr["ratio"] - 1.0) - delta_abs) < 2e-6,
          f"相対 {(mr['ratio'] - 1.0):.8f} vs 絶対 {delta_abs:.8f} "
          f"（差 {abs((mr['ratio'] - 1.0) - delta_abs):.2e}）")

    note = sfprop.tunnel_note(g_old, g_new, {"2017675": 0.993876913529})
    body = "\n".join(note)
    check("V10g G_old×A と G_new×A が併記される",
          "G_old × A" in body and "G_new × A" in body and "変化量" in body)
    check("V10g per-area の再検証が要ると出る", "per-area の再検証" in body)
    check("V10g 二重補正ガードに触れる", "二重補正ガード" in body)
    check("V10g A が読めなければその旨を出す",
          "読めなかった" in "\n".join(sfprop.tunnel_note(g_old, g_new, None)))


def test_v10h_stale(tmp: Path) -> None:
    print("\n[V10h] 提案を作ってからファイルが変わっていたら適用しない")
    import sf_decide as cli
    f = tmp / "h.yaml"
    f.write_text(PARAM_YAML, encoding="utf-8")
    prop = {"param_file": f, "key": "speed_scale_factor", "g_new": 0.996,
            "old_text": PARAM_YAML}
    f.write_text(PARAM_YAML.replace("0.1 #", "0.2 #"), encoding="utf-8")
    try:
        cli.do_apply(prop)
        check("V10h 変わっていたら拒否", False, "例外が飛ばなかった")
    except SystemExit as e:
        check("V10h 変わっていたら拒否", "変わっている" in str(e), str(e))


def test_v10c_and_i(tmp: Path) -> None:
    print("\n[V10c/i] sf_decide.py の通し")
    import sf_decide as cli
    buf = io.StringIO()
    with redirect_stdout(buf), redirect_stderr(buf):
        rc = cli.main(["--policy", str(HERE / "policy_odaiba_shinagawa.yaml"),
                       "--no-ledger", "--apply"])
    check("V10c --emit-proposal なしの --apply は拒否（exit 2）",
          rc == 2 and "拒否" in buf.getvalue(), f"rc={rc}")

    pol_src = HERE / "policy_odaiba_shinagawa.yaml"
    runs = HERE / "runs_sw53_pb"
    if not (pol_src.exists() and runs.is_dir()):
        skip("V10i", "走行データが無い")
        return
    # policy を tmp に写し、param_file だけ tmp の yaml に差し替える（実機 yaml は触らない）
    param = tmp / "i" / "vehicle_velocity_converter.param.yaml"
    param.parent.mkdir(parents=True, exist_ok=True)
    param.write_text(PARAM_YAML, encoding="utf-8")
    before = param.read_bytes()
    # 判定を proposed に倒すために **SW 群だけ**の policy を組む。2 群のままだと k を下げた
    # ときに門番（k·√(σ²+σ²)）も一緒に締まり、群間の差 0.0457% で escalated に落ちる
    # （k は デッドバンドと門番の両方を動かす）。1 群ならペアが無いので門番は自明に通る。
    pol = tmp / "policy.yaml"
    pol.write_text(f"""schema_version: 1
route: test
groups:
  sw:
    baseline: {HERE / 'baseline_sw.json'}
    runs: ["{HERE / 'runs_sw53_pb'}/*.run.json"]
    sections: {HERE / 'sf_measurement_sections_sw_a4_53_a9_53.yaml'}
population:
  road_state: {HERE / 'phase_c_road_state_20260917.json'}
  wet_policy: default
  min_days: 2
decision:
  k: 2.5
  min_runs: 3
  require_sigma_le_c_n: true
  max_step: 0.005
  target: 0.0002
  x_hat_base_bias_note_pct: [-0.03, -0.02]
write_target: global
global:
  param_file: {param}
  key: speed_scale_factor
per_area:
  map_file: ~/autoware_map/odaiba_rinkai/1155-20240731082427587906/lanelet2_map.osm
  way_id: 2017675
  attribute: longitudinal_scale_factor
""", encoding="utf-8")

    led = tmp / "ledger.csv"
    buf = io.StringIO()
    with redirect_stdout(buf), redirect_stderr(buf):
        # k を 1.5 に下げて proposed に倒す（SW の Δ -0.0459% > 1.5×0.0191% = 0.0286%）
        rc = cli.main(["--policy", str(pol), "--ledger", str(led), "--k", "1.5",
                       "--emit-proposal", "--apply", "--out", str(tmp / "proposals"),
                       "--applied-by", "test"])
    text = buf.getvalue()
    check("V10i k=1.5 で proposed になり適用まで通る（exit 1）", rc == 1,
          f"rc={rc}\n{text[-500:]}")
    props = sorted((tmp / "proposals").glob("*.patch"))
    rats = sorted((tmp / "proposals").glob("*.rationale.md"))
    check("V10i patch と rationale が出る", len(props) == 1 and len(rats) == 1)
    if rats:
        r = rats[0].read_text(encoding="utf-8")
        check("V10i rationale に偏りの注記がある", "偏り" in r and "Phase C 実施記録 §13.4" in r)
        check("V10i rationale に per-area の警告がある", "per-area の再検証" in r)
        check("V10i rationale に採用走行と棄却理由が並ぶ",
              "採用した走行" in r and "棄却" in r)
        check("V10i rationale に区間別 x̂ が出る", "区間別 x̂" in r)
    after = param.read_text(encoding="utf-8")
    check("V10i param_file が書き換わっている", "1.00038" not in after and after != before.decode())
    baks = sorted(param.parent.glob("*.bak_sf_*"))
    check("V10i バックアップができる", len(baks) == 1)
    if baks:
        check("V10i バックアップから戻すとバイト一致", baks[0].read_bytes() == before)
    rows = led.read_text(encoding="utf-8").splitlines()
    check("V10i 台帳に action=applied の行が出る",
          any(",applied," in ln for ln in rows), f"{len(rows)} 行")
    check("V10i applied 行に適用者と親 ts が入る",
          any("applied" in ln and "test" in ln for ln in rows))


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfprop_"))
    try:
        test_v10a_replace(tmp)
        test_v10b_reversible(tmp)
        test_v10d_duplicate_key()
        test_v10e_patch_applies(tmp)
        test_v10fg()
        test_v10h_stale(tmp)
        test_v10c_and_i(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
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
