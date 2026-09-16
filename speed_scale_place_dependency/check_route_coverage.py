#!/usr/bin/env python3
"""走行が測定区間を通るかを GNSS だけで判定する（リプレイ不要）。

原本 mcap でも 1 段目リプレイの db3 でも読める。2 段目リプレイ（1 本 8〜13 分）
の前に周回外の走行を外すのに使う。

  python3 check_route_coverage.py <bag ...>
  python3 check_route_coverage.py ~/rosbag_replay/x2_dev_..._20260729_090000/*/final_merged/final_merged_0.mcap
"""
import os
import struct
import sqlite3
import sys

# 測定区間の緯度経度（GNSS と pose の対応づけから逆算、残差 RMS 0.1 m）
SECTIONS = {
    "SW sf_044": (35.62204, 35.62261, 139.77638, 139.77747),
    "SW sf_102": (35.62102, 35.62138, 139.77456, 139.77523),
    "NE sf_101": (35.62029, 35.62095, 139.77929, 139.77962),
}
MARGIN_DEG = 0.0003  # 約 33 m。GNSS の誤差と区間端の余裕


def read_db3(path):
    con = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    cur = con.cursor()
    ids = [i for i, n in cur.execute("select id,name from topics") if "nav_sat_fix" in n]
    if not ids:
        return []
    q = f"select data from messages where topic_id in ({','.join(map(str, ids))})"
    return [row[0] for row in cur.execute(q)]


def read_mcap(path):
    """mcap のインデックスを使い nav_sat_fix のチャンクだけ読む。

    トピックを絞らずに iter_messages() を回すと 31 GB を全部展開してしまう。
    絞れば同じ bag が 5 秒で読める。
    """
    from mcap.reader import make_reader

    with open(path, "rb") as f:
        reader = make_reader(f)
        summary = reader.get_summary()
        topics = sorted({c.topic for c in summary.channels.values()
                         if "nav_sat_fix" in c.topic}) if summary else []
        if not topics:
            return []
        return [m.data for _, _, m in reader.iter_messages(topics=topics)]


def parse_fix(blob):
    """NavSatFix の lat/lon を CDR から拾う。スキーマに依らず値域で当てる。"""
    for off in range(12, len(blob) - 24):
        try:
            lat, lon, alt = struct.unpack_from("<ddd", blob, off)
        except struct.error:
            return None
        if 20 < lat < 50 and 120 < lon < 150 and -100 < alt < 1000:
            return lat, lon
    return None


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    for path in sys.argv[1:]:
        blobs = read_mcap(path) if path.endswith(".mcap") else read_db3(path)
        pts = [p for p in (parse_fix(b) for b in blobs) if p]
        if not pts:
            print(f"{path}: nav_sat_fix なし / 解釈できず")
            continue
        lats = [p[0] for p in pts]
        lons = [p[1] for p in pts]
        hit = []
        for name, (la0, la1, lo0, lo1) in SECTIONS.items():
            if any(la0 - MARGIN_DEG <= la <= la1 + MARGIN_DEG
                   and lo0 - MARGIN_DEG <= lo <= lo1 + MARGIN_DEG
                   for la, lo in pts):
                hit.append(name)
        label = ", ".join(hit) if hit else "**区間を通らない（周回外）**"
        run = os.path.basename(os.path.dirname(os.path.dirname(path)))[-6:] or os.path.basename(path)
        print(f"{run}  N={len(pts):5d}  lat {min(lats):.4f}〜{max(lats):.4f}  "
              f"lon {min(lons):.4f}〜{max(lons):.4f}  →  {label}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
