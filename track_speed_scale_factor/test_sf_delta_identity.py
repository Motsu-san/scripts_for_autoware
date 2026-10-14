#!/usr/bin/env python3
"""sf_delta_identity.py の自己テスト。合成信号と合成 bag で回す (実 bag 不要)。

このツールには長くテストが 1 本も無かった。δ は `AggregationParams` = fatal で、
値が変われば母集団が切れる —— **キャンペーンが初日に自動で測るようになった以上
(2026-10-08、計画書 P7 の解除)、黙って別の値を返す退行は最も高くつく**。

押さえるのは 4 つ:

    - `cumtrapz` / `lag_fit` が **既知のラグを取り戻せる**こと。合成なら真値が
      分かるので、放物線内挿を含めて格子刻みより細かく当たることまで見る
    - `lag_fit` の符号規約。`tau* = L_low - L_high` で、**低レート側を遅らせたら
      tau* が増える**。ここが反転すると δ の符号が反転し、補正が倍の誤差になる
    - `block_est` が n<2 で落ちないこと (走行 1 本のキャンペーンがありうる)
    - `--json` のスキーマ。キャンペーンがこの JSON から δ を読むので、
      キー名と NaN の扱い (null) を固定する

    python3 test_sf_delta_identity.py
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import sf_delta_identity as D  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


# ---------------------------------------------------------------------------
def test_cumtrapz() -> None:
    print("\n[1] cumtrapz")
    t = np.linspace(0.0, 10.0, 1001)
    check("定数の積分は t に比例", np.allclose(D.cumtrapz(t, np.ones_like(t)), t))
    # y = t の積分 = t^2/2。台形則は 1 次なら厳密
    check("1 次関数は台形則で厳密",
          np.allclose(D.cumtrapz(t, t), 0.5 * t ** 2, atol=1e-12))
    check("先頭は 0", D.cumtrapz(t, t)[0] == 0.0)


def _signals(lag_s: float, hz_hi: float = 100.0, dur: float = 120.0, seed: int = 3):
    """高レート信号 v(t) と、それを 0.1 s 窓で積分した低レート観測 y を作る。

    低レート側の stamp は高レート側より `lag_s` だけ **遅れて** 付いている
    (= L_low - L_high = lag_s)。`lag_fit` はこれを取り戻すはず。
    """
    rs = np.random.RandomState(seed)
    t_hi = np.arange(0.0, dur, 1.0 / hz_hi)
    # 帯域の広い滑らかな信号 (単調だと tau が決まらない)
    v = np.zeros_like(t_hi)
    for f, a in ((0.11, 1.0), (0.37, 0.6), (0.93, 0.35), (2.1, 0.15)):
        v += a * np.sin(2 * np.pi * f * t_hi + rs.uniform(0, 2 * np.pi))
    Phi = D.cumtrapz(t_hi, v)

    e_lo = np.arange(1.0, dur - 2.0, 0.1)
    e_hi = e_lo + 0.1
    # 真の物理区間は [e_lo - lag, e_hi - lag]。低レート側の stamp が lag だけ遅い
    y = (np.interp(e_hi - lag_s, t_hi, Phi) - np.interp(e_lo - lag_s, t_hi, Phi))
    return e_lo, e_hi, y, t_hi, v


def test_lag_fit() -> None:
    print("\n[2] lag_fit が既知のラグを取り戻す")
    taus = np.arange(-0.2, 0.2001, 0.002)
    for true_ms in (0.0, 45.9, -30.0, 123.0):
        e_lo, e_hi, y, t_hi, v = _signals(true_ms * 1e-3)
        tau, _sse, gain, rms = D.lag_fit(e_lo, e_hi, y, t_hi, v, taus)
        check(f"真のラグ {true_ms:+7.1f} ms を復元",
              abs(tau * 1e3 - true_ms) < 1.0 and abs(gain - 1.0) < 1e-3,
              f"推定 {tau * 1e3:+7.2f} ms  gain {gain:.5f}  rms {rms:.2e}")

    # ★ 符号規約: 低レート側をさらに遅らせたら tau* は増える。
    #   ここが反転すると δ = -(3) の符号が反転し、補正が倍の誤差になる。
    e_lo, e_hi, y, t_hi, v = _signals(0.040)
    t_a, *_ = D.lag_fit(e_lo, e_hi, y, t_hi, v, taus)
    e_lo2, e_hi2, y2, t_hi2, v2 = _signals(0.060)
    t_b, *_ = D.lag_fit(e_lo2, e_hi2, y2, t_hi2, v2, taus)
    check("低レート側を 20 ms 遅らせたら tau* が +20 ms 動く",
          abs((t_b - t_a) * 1e3 - 20.0) < 1.0, f"{(t_b - t_a) * 1e3:+.2f} ms")

    # 格子は 2 ms 刻み。放物線内挿が効いていれば刻みより細かく当たる
    e_lo, e_hi, y, t_hi, v = _signals(0.0459)
    tau, *_ = D.lag_fit(e_lo, e_hi, y, t_hi, v, np.arange(-0.2, 0.2001, 0.002))
    check("放物線内挿が格子 (2 ms) より細かく当てる",
          abs(tau * 1e3 - 45.9) < 1.0, f"{tau * 1e3:.3f} ms")


def test_block_est() -> None:
    print("\n[3] block_est (残差の自己相関に耐える SE)")
    taus = np.arange(-0.2, 0.2001, 0.002)
    e_lo, e_hi, y, t_hi, v = _signals(0.0459)
    b = D.block_est(e_lo, e_hi, y, t_hi, v, taus, 8)
    check("ブロック数ぶん推定が返る", len(b) == 8, str(len(b)))
    check("どのブロックも真値の近く",
          float(np.abs(np.asarray(b) * 1e3 - 45.9).max()) < 5.0,
          f"最大ずれ {np.abs(np.asarray(b) * 1e3 - 45.9).max():.2f} ms")
    # ★ 走行 1 本のキャンペーンがありうるので、少ないブロックでも落ちないこと
    check("ブロック 1 でも例外にならない",
          len(D.block_est(e_lo, e_hi, y, t_hi, v, taus, 1)) == 1)


# ---------------------------------------------------------------------------
def _write_bag(path: Path, dur: float = 90.0) -> None:
    """合成 db3 を書く。

    CDR のエンコードは `test_sfagg_bagio.py` の検証済みヘルパをそのまま使う
    (自前で書くとヘッダのパディングを間違えて、**気づかないまま別の値を測る**)。
    """
    import test_sfagg_bagio as B  # noqa: PLC0415

    t0 = 1_700_000_000_000_000_000
    pose, vel, imu = [], [], []
    for t in np.arange(0.0, dur, 0.1):                   # pose 10 Hz
        ns = t0 + int(t * 1e9)
        yaw = 0.3 * np.sin(0.2 * t)
        pose.append((ns, B.enc_pose(ns, 10.0 * t, 0.5 * t,
                                    q=(0.0, 0.0, float(np.sin(yaw / 2)),
                                       float(np.cos(yaw / 2))))))
    for t in np.arange(0.0, dur, 0.01):                  # velocity / imu 100 Hz
        ns = t0 + int(t * 1e9)
        wz = 0.06 * float(np.cos(0.2 * t))
        vel.append((ns, B.enc_velocity(ns, 10.0, hr=wz)))
        imu.append((ns, B.enc_imu(ns, wz)))
    B.write_db3(path, {
        D.POSE: ("geometry_msgs/msg/PoseStamped", pose),
        D.VEL: ("autoware_vehicle_msgs/msg/VelocityReport", vel),
        D.IMU: ("sensor_msgs/msg/Imu", imu),
    })


def test_cli_json(tmp: Path) -> None:
    print("\n[4] --bag / --json (キャンペーンが使う経路)")
    bag = tmp / "synth_0.db3"
    _write_bag(bag)
    try:
        P, V, I, _run, src = D.load_lag_signals(str(bag))
    except Exception as e:                               # noqa: BLE001
        check("合成 bag を bagio で読める", False, repr(e))
        return
    check("pose は (t_s, x, y, yaw) で 4 列", P.shape[1] == 4, str(P.shape))
    check("時刻は **絶対秒** (Channel.t_s の先頭相対ではない)",
          P[0, 0] >= 1.7e9, f"{P[0, 0]:.3f}")
    check("velocity は (t_s, v_long, heading_rate)", V.shape[1] == 3, str(V.shape))
    check("imu は (t_s, wz, ax)", I.shape[1] == 3, str(I.shape))
    check("yaw は unwrap 済み (差分が ±π を跨がない)",
          float(np.abs(np.diff(P[:, 3])).max()) < np.pi)
    # ndt も再構成用トピックも無い bag は「決められない」= unknown。
    # **replay と断定してはいけない** (生 bag を replay と誤記録すると母集団が混ざる)
    check("pose_source はトピックの有無で決める (ndt を読まずに)",
          src == "unknown", src)

    out = tmp / "delta.json"
    r = subprocess.run(
        [sys.executable, str(HERE / "sf_delta_identity.py"), "lag",
         "--bag", f"synth={bag}", "--json", str(out), "--vmin", "1.0"],
        capture_output=True, text=True)
    check("CLI が通る", r.returncode == 0, (r.stderr or "")[-200:])
    if r.returncode != 0:
        return
    doc = json.loads(out.read_text(encoding="utf-8"))
    for key in ("schema_version", "delta_ms", "sd_ms", "se_ms", "n_runs",
                "measured_at", "pose_source", "vmin", "runs"):
        check(f"JSON に {key} がある", key in doc)
    check("走行 1 本なら sd / SE は null (NaN を出さない)",
          doc["sd_ms"] is None and doc["se_ms"] is None,
          f"{doc['sd_ms']} / {doc['se_ms']}")
    check("n_runs が 1", doc["n_runs"] == 1, str(doc["n_runs"]))
    check("走行ごとの行がある",
          len(doc["runs"]) == 1 and doc["runs"][0]["run_id"] == "synth")
    for key in ("delta_ms", "se_ms", "gain", "n_block", "n_window_pose"):
        check(f"runs[0] に {key} がある", key in doc["runs"][0])

    # 読めない bag は **飛ばして続ける** (1 本の欠落で初日の δ が消えないように)
    r2 = subprocess.run(
        [sys.executable, str(HERE / "sf_delta_identity.py"), "lag",
         "--bag", f"synth={bag}", "--bag", f"nope={tmp / 'missing.db3'}",
         "--json", str(tmp / "d2.json"), "--vmin", "1.0"],
        capture_output=True, text=True)
    if r2.returncode == 0:
        d2 = json.loads((tmp / "d2.json").read_text(encoding="utf-8"))
        check("読めない走行は飛ばして続ける",
              d2["n_runs"] == 1 and d2["n_skipped"] == 1,
              f"n_runs={d2['n_runs']} n_skipped={d2['n_skipped']}")
    else:
        check("読めない走行は飛ばして続ける", False, (r2.stderr or "")[-200:])

    # --bag と --runs は排他 (replay 経路と取り違えると別のデータを測ってしまう)
    r3 = subprocess.run(
        [sys.executable, str(HERE / "sf_delta_identity.py"), "lag",
         "--bag", f"synth={bag}", "--runs", "sw"],
        capture_output=True, text=True)
    check("--bag と --runs は同時に使えない", r3.returncode != 0)


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="delta_test_"))
    try:
        test_cumtrapz()
        test_lag_fit()
        test_block_est()
        test_cli_json(tmp)
    finally:
        import shutil

        shutil.rmtree(tmp, ignore_errors=True)
    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全項目 OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
