#!/usr/bin/env python3
"""§14.12 の再現スクリプト — B2 の速度統計量（v_min / v_mean / v_p10 / 低速時間率）を比較する。

    python3 b2_speed_statistic_comparison.py out.csv

30/100 と 53/53 の両候補集合について SW / NE 各 7 走行のパスを切り出し、
速度統計量と δ·Δv/D バイアスを 1 行 1 パスで出す。結論は doc §14.12。

**ゲート閾値は R.DEFAULTS をそのまま使うこと。** 自前で書き直して max_lat_range_m を
3.0 -> 1.5 に取り違え、一度「どのルールでも採用 0 区間」という誤った結論を出した。
解析の前に、区間ごとの NG 理由が公式の --pass-report と一致することを必ず確認する。
"""
import sys, os, glob, csv
from pathlib import Path
import numpy as np
TOOL = os.path.expanduser("~/scripts_for_autoware/track_speed_scale_factor")
sys.path.insert(0, TOOL)
import rescore_sf_sections_arc as R
from sfagg import sections as sfsec, environment as sfenv

MAP = Path(os.path.expanduser("~/autoware_map/odaiba_shinagawa_copied_from_xx1/"
                              "2231-20260708102310245150/lanelet2_map.osm"))
BASE = os.path.expanduser("~/rosbag_replay/x2_dev_e14508f0-5cc8-410c-886b-23aea4a8d5d8_20260723_090000")
cfg = dict(R.DEFAULTS)
# ゲート閾値は R.DEFAULTS のまま使う（自分で書き直すと max_lat_range_m を 3.0 -> 1.5 に
# 取り違えるような事故が起きる）。追加するのは main() の argparse 既定と同じ窓パラメータだけ。
cfg.update(lateral_gate=8.0, max_dheading_deg=60.0, boundary_eps=0.5, clamp_trim=1.0,
           cell_m=24.8, b3_mode="qc")
assert cfg["max_lat_range_m"] == 3.0 and cfg["min_speed"] == 6.0 and cfg["max_lat_offset_m"] == 1.75
em = sfenv.load_environment_map(MAP)
SW = ["113252","120221","123714","140755","143704","150721","162105"]
NE = ["114350","121127","124436","141716","144447","152009","163000"]

def load_runs(rids):
    runs = {}
    for rid in rids:
        db = Path(glob.glob(f"{BASE}/x2_dev_*_{rid}/record_replay_*/record_replay_*/*_0.db3")[0])
        pose = R.read_pose(db, R.TOPICS["pose"])
        runs[rid] = dict(path=db, pose=pose,
                         vel=R.read_velocity(db, R.TOPICS["velocity"]),
                         imu=R.read_imu_wz(db, R.TOPICS["imu"]),
                         ndt=R.read_ndt(db, R.TOPICS["ndt"]),
                         env=np.column_stack([pose[:,0], em.classify(pose[:,1], pose[:,2]).astype(float)]))
    return runs

def extra_stats(sec, run, cfg):
    """v の低速時間率と分位点を追加で出す。"""
    p = R.extract_pass(sec, run, cfg)
    if not p.get("found"):
        return p
    V = run["vel"]; t0, t1 = p["t_entry_ns"], p["t_exit_ns"]
    vm = (V[:,0] >= t0) & (V[:,0] <= t1)
    vv = V[vm, 1]
    p["v_p10"] = float(np.percentile(vv, 10))
    p["v_frac_lt6"] = float(np.mean(vv < 6.0))
    p["v_median"] = float(np.median(vv))
    return p

out = []
for cand, tag in [("candidates_odaiba_shinagawa_2231.yaml", "30/100"),
                  ("candidates_odaiba_shinagawa_2231_a4_53_a9_53.yaml", "53/53")]:
    ss = sfsec.load_sections(f"{TOOL}/results/sections/{cand}")
    secs = list(ss.sections) if hasattr(ss, "sections") else list(ss)
    for grp, rids in [("SW", SW), ("NE", NE)]:
        runs = load_runs(rids)
        for s in secs:
            ps = {r: extra_stats(s, runs[r], cfg) for r in rids}
            if not any(ps[r].get("found") for r in rids):
                continue
            for r in rids:
                p = ps[r]
                if not p.get("found"):
                    continue
                out.append(dict(cfg=tag, dir=grp, sec=s.section_id, L=s.total_m, run=r,
                                v_min=p["v_min"], v_mean=p["v_mean"], v_median=p["v_median"],
                                v_p10=p["v_p10"], v_frac_lt6=p["v_frac_lt6"],
                                dv_over_D=p["dv_over_D"], x_hat=p["x_hat_arc"],
                                a_p90=p["a_long_p90"], lat_off=p["lat_off_med_m"],
                                cov=p["coverage"], dur=p["duration_s"],
                                ng="|".join(R.gate_pass(p, cfg))))
w = csv.DictWriter(open(sys.argv[1], "w"), fieldnames=list(out[0].keys()))
w.writeheader(); w.writerows(out)
print(f"{len(out)} 行 -> {sys.argv[1]}")
