#!/usr/bin/env python3
"""Phase C §2.2: 気象庁の毎時値を run 単位で突き合わせる。

日最高/最低の中点（3〜4 点、df=2〜3）ではなく、各走行の実時刻の気温・降水を
当てて run 単位（30 本超）で回帰する。降水は路面含水の仮説の検証も兼ねる。

  python3 phase_c_weather_join.py [--csv ~/Downloads/data.csv]

  # 任意の走行集合に当てる（キャンペーン。実装 #13 / P5）
  python3 phase_c_weather_join.py --csv <ws>/weather/jma_*.csv \
      --runs SW='<ws>/runs/SW/*.run.json' --runs NE='<ws>/runs/NE/*.run.json' \
      --write-road-state road_20261001.json

気象庁「過去の気象データ・ダウンロード」の CSV（CP932、羽田の毎時値）を入力に取る。
毎時降水量は「その時刻までの 1 時間」の積算なので、時刻 t の直前 1 時間は
ceil(t) の行、直前 3 時間は ceil(t), ceil(t)+1h ... ではなく遡って合計する。

**日付は passes.csv の通過時刻から取る**（実装 #13）。以前は Phase C の 4 ソースを
直書きし、日付も `"2026-07-" + rid[2:4]` で 7 月に固定していたので、数カ月の
キャンペーンでは年も月も当たらなかった。既定の 4 ソースは互換のために残してある
（直書きの日付と通過時刻から取った日付は、Phase C の 70 本すべてで一致する）。
"""
import argparse
import csv
import datetime as dt
import glob
import json
import os

import numpy as np

JST = dt.timezone(dt.timedelta(hours=9))


def load_weather(path):
    """{datetime(naive JST, 毎正時): (気温, その1時間の降水量)}"""
    out = {}
    with open(path, encoding="cp932", newline="") as f:
        for row in csv.reader(f):
            if len(row) < 5 or ":" not in row[0]:   # 降水量（4 列目）まであればよい
                continue
            try:
                stamp = dt.datetime.strptime(row[0], "%Y/%m/%d %H:%M:%S")
            except ValueError:
                continue
            temp = float(row[1]) if row[1] else None
            rain = float(row[4]) if row[4] else None
            out[stamp] = (temp, rain)
    return out


def temp_at(weather, when):
    """毎正時の値を線形補間して when の気温を返す。"""
    lo = when.replace(minute=0, second=0, microsecond=0)
    hi = lo + dt.timedelta(hours=1)
    a = weather.get(lo, (None, None))[0]
    b = weather.get(hi, (None, None))[0]
    if a is None:
        return b
    if b is None:
        return a
    w = (when - lo).total_seconds() / 3600.0
    return a + (b - a) * w


def rain_before(weather, when, hours):
    """when の直前 `hours` 時間の降水量 [mm]。毎時値は「その時刻までの 1 時間」。"""
    total = 0.0
    cursor = when
    for _ in range(hours):
        bucket = cursor.replace(minute=0, second=0, microsecond=0)
        if cursor > bucket:
            bucket += dt.timedelta(hours=1)
        total += weather.get(bucket, (None, 0.0))[1] or 0.0
        cursor -= dt.timedelta(hours=1)
    return total


def hours_since_rain(weather, when, threshold=0.5):
    """when の直前で降水量が threshold [mm/h] 以上だった最後の時刻からの経過時間 [h]。

    見つからなければ None（CSV の先頭まで遡って降雨なし = 乾いていたと確認できた）。
    """
    bucket = when.replace(minute=0, second=0, microsecond=0)
    if when > bucket:
        bucket += dt.timedelta(hours=1)
    first = min(weather)
    while bucket >= first:
        rain = weather.get(bucket, (None, None))[1]
        if rain is not None and rain >= threshold:
            # その 1 時間の終わり（= bucket）を降雨終了時刻とみなす
            return (when - bucket).total_seconds() / 3600.0
        bucket -= dt.timedelta(hours=1)
    return None


def wet_verdict(hours, rain24, rain48):
    """路面ウェットの判定。Phase C §2.4 のルール。"""
    if hours is None:
        return "乾", ""
    if hours < 0:
        return "雨中", "降雨中"
    if hours < 6.0:
        return "ウェット", f"最終降雨から {hours:.1f} h (< 6)"
    if rain24 >= 5.0 and hours < 12.0:
        return "ウェット", f"24h 積算 {rain24:.1f} mm かつ {hours:.1f} h (< 12)"
    if rain48 >= 15.0 and hours < 24.0:
        return "要注意", f"48h 積算 {rain48:.1f} mm かつ {hours:.1f} h (< 24)"
    return "乾", f"最終降雨から {hours:.1f} h"


# Phase C の 4 ソース。`--runs` を 1 つも渡さなかったときの既定（互換のため）。
DEFAULT_SOURCES = (
    ("SW", "results/runs/runs_sw53_pa/*.run.json"),
    ("NE", "results/runs/runs_ne53_pa/*.run.json"),
    ("SW", "results/runs/runs_sw53_pb/*.run.json"),
    ("NE", "results/runs/runs_ne53_pb/*.run.json"),
)


def parse_runs_args(specs):
    """`--runs GROUP=GLOB` の列 -> [(群, glob)]。省略時は `DEFAULT_SOURCES`。"""
    if not specs:
        return list(DEFAULT_SOURCES)
    out = []
    for spec in specs:
        if "=" not in spec:
            raise SystemExit(f"--runs は GROUP=GLOB 形式: {spec}")
        grp, pat = spec.split("=", 1)
        if not grp:
            raise SystemExit(f"--runs の群名が空: {spec}")
        out.append((grp, os.path.expanduser(pat)))
    return out


def load_runs(sources=None):
    """[(群, run_id, 日, 走行中央時刻, x̂_run)]

    日は **passes.csv の通過時刻から取る**（run_id の綴りには依存しない）。
    """
    rows = []
    for grp, pat in (sources or DEFAULT_SOURCES):
        for path in sorted(glob.glob(pat)):
            run = json.load(open(path))
            if not run.get("p2_verdict", True):
                continue
            rid = os.path.basename(path).split(".")[0]
            passes = path.replace(".run.json", ".passes.csv")
            if not os.path.exists(passes):
                print(f"! {rid}: passes.csv が無いので飛ばす ({passes})")
                continue
            stamps = []
            for r in csv.DictReader(open(passes)):
                if r["found"] != "True":
                    continue
                stamps += [int(r["t_entry_ns"]), int(r["t_exit_ns"])]
            if not stamps:
                continue
            mid = dt.datetime.fromtimestamp(
                (min(stamps) + max(stamps)) / 2e9, tz=JST
            ).replace(tzinfo=None)
            rows.append((grp, rid, mid.strftime("%Y-%m-%d"), mid, run["x_hat_run"]))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", nargs="+", default=[os.path.expanduser("~/Downloads/data.csv")],
                    help="気象庁の毎時値 CSV。複数渡すと時刻で合わせる（fetch_jma_weather.py の日ごとの出力など）")
    ap.add_argument("--runs", action="append", default=None, metavar="GROUP=GLOB",
                    help="走行の群と run.json の glob。複数指定可 "
                         "(例: --runs SW='ws/runs/SW/*.run.json')。"
                         "省略時は Phase C の 4 ソース")
    ap.add_argument("--wet-policy", choices=("default", "strict"), default="default",
                    help="default: 雨中とウェット（最終降雨から 6 h 未満）を除外。"
                         "strict: 要注意（48 h 積算 15 mm 以上かつ 24 h 未満）も除外")
    ap.add_argument("--write-road-state", default=None, metavar="JSON",
                    help="走行ごとの路面判定 {run_id: {verdict, group, day, ...}} を JSON に書く。"
                         "sf_sigma_run.py --road-state が読む (計画 §2.4 を Stage 3 の入力条件にする、2026-09-17)")
    args = ap.parse_args()

    weather = {}
    for path in args.csv:
        for p in sorted(glob.glob(os.path.expanduser(path))) or [os.path.expanduser(path)]:
            weather.update(load_weather(p))
    if not weather:
        raise SystemExit(f"気象 CSV から 1 行も読めなかった: {args.csv}")
    sources = parse_runs_args(args.runs)
    runs = load_runs(sources)
    if not runs:
        raise SystemExit("採用できる走行が 1 本も無い (--runs の glob と p2_verdict を確認)")
    # 群は走行から取る。固定の ("SW", "NE") だと新しい群が黙って表から消える。
    # 並びは **--runs の指定順**（既定なら DEFAULT_SOURCES の順）にして、
    # 既存の出力と見比べられるようにする。
    present = {r[0] for r in runs}
    groups = list(dict.fromkeys(g for g, _ in sources if g in present))
    groups += sorted(present - set(groups))
    dry_set = ("乾",) if args.wet_policy == "strict" else ("乾", "要注意")
    print(f"路面判定の方針: {args.wet_policy}（解析に使うのは {' / '.join(dry_set)}）\n")

    print(f"{'grp':4s} {'run_id':14s} {'走行中央':16s} {'気温':>6s} {'雨3h':>6s} {'雨24h':>6s} "
          f"{'雨48h':>6s} {'最終降雨から':>12s} {'路面':>8s} {'x̂_run':>10s}")
    table = []
    road_state = {}
    for grp, rid, day, mid, x in sorted(runs, key=lambda r: (r[3], r[0])):
        t = temp_at(weather, mid)
        r3, r24, r48 = (rain_before(weather, mid, h) for h in (3, 24, 48))
        since = hours_since_rain(weather, mid)
        verdict, _ = wet_verdict(since, r24, r48)
        since_s = "—" if since is None else f"{since:.1f} h"
        print(f"{grp:4s} {rid:14s} {mid:%Y-%m-%d %H:%M} {t:6.1f} {r3:6.1f} {r24:6.1f} "
              f"{r48:6.1f} {since_s:>12s} {verdict:>8s} {x:10.6f}")
        table.append((grp, day, t, r3, r24, r48, x, verdict))
        road_state[rid] = dict(group=grp, day=day, mid=mid.isoformat(timespec="minutes"), temp_c=round(t, 2),
                               rain_3h_mm=r3, rain_24h_mm=r24, rain_48h_mm=r48,
                               hours_since_rain=(None if since is None else round(since, 1)), verdict=verdict)
    if args.write_road_state:
        doc = dict(tool="phase_c_weather_join.py", csv=[os.path.abspath(p) for p in args.csv],
                   rule="計画 §2.4: 雨中 = 走行時刻を含む 1 時間に降水 / ウェット = 最終降雨 (≥0.5 mm/h) から 6 h 未満 / "
                        "要注意 = 48 h 積算 ≥ 15 mm かつ 24 h 未満 / 乾 = 上記以外",
                   verdicts=("雨中", "ウェット", "要注意", "乾"), runs=road_state)
        with open(args.write_road_state, "w") as f:
            json.dump(doc, f, ensure_ascii=False, indent=1)
        print(f"\n路面判定を書いた: {args.write_road_state}  ({len(road_state)} 走行)")

    print("\n=== 日中（走行時刻）の実効気温 ===")
    print(f"{'日':12s} {'群':4s} {'N':>3s} {'走行時の気温 平均':>16s} {'レンジ':>14s} {'雨3h 平均':>10s}")
    for day in sorted({r[1] for r in table}):
        for grp in groups:
            sub = [r for r in table if r[1] == day and r[0] == grp]
            if not sub:
                continue
            t = np.array([r[2] for r in sub])
            print(f"{day:12s} {grp:4s} {len(sub):3d} {t.mean():16.2f} "
                  f"{f'{t.min():.1f}〜{t.max():.1f}':>14s} "
                  f"{np.mean([r[3] for r in sub]):10.2f}")

    print("\n=== 乾いた走行で気温係数を引き直す（run 単位）===")
    coef = {}
    for grp in groups:
        sub = [r for r in table if r[0] == grp and r[7] in dry_set]
        if len(sub) < 3:
            print(f"  {grp}: 乾いた走行が {len(sub)} 本しかないので係数を引けない")
            coef[grp] = 0.0
            continue
        t = np.array([r[2] for r in sub])
        # 気温が動いていなければ傾きは定義できない (SE が inf、r が nan になる)。
        # キャンペーンの序盤 (1 日ぶんしか乾いた走行が無い) で必ず通る経路なので、
        # 0 を入れて「引けない」と明示する。下流の 30℃ 補正は恒等写像になる。
        if t.ptp() < 1e-9:
            print(f"  {grp}: N={len(t)} だが走行時の気温が動いていない "
                  f"({t[0]:.1f}℃) ので係数を引けない。30℃ 補正はかけない")
            coef[grp] = 0.0
            continue
        x = np.array([r[6] for r in sub])
        y = (x / x.mean() - 1) * 100
        slope, intercept = np.polyfit(t, y, 1)
        resid = y - (slope * t + intercept)
        se = np.sqrt((resid ** 2).sum() / (len(t) - 2) / ((t - t.mean()) ** 2).sum())
        coef[grp] = slope
        n_days = len({r[1] for r in sub})
        warn = "  ⚠ 日が 2 つしかなく気温と日効果が交絡" if n_days < 3 else ""
        print(f"  {grp}: N={len(t)} ({n_days} 日)  {slope * 10:+.3f} ± {se * 10:.3f} %/10℃ "
              f"(r={np.corrcoef(t, y)[0, 1]:+.3f})   物理係数 +0.035 との差 "
              f"{(slope * 10 - 0.035) / (se * 10):+.1f}σ{warn}")

    print("\n=== 乾いた走行のみ・日ごとの平均（気温で 30℃ に補正）===")
    for grp in groups:
        print(f"  {grp}")
        base = None
        for day in sorted({r[1] for r in table}):
            sub = [r for r in table if r[0] == grp and r[7] in dry_set and r[1] == day]
            if not sub:
                continue
            t = np.array([r[2] for r in sub])
            x = np.array([r[6] for r in sub])
            adj = x.mean() * (1 - coef[grp] * (t.mean() - 30) / 100)
            se = x.std(ddof=1) / np.sqrt(len(x)) / x.mean() * 100 if len(x) > 1 else float("nan")
            if base is None:
                base = adj
            print(f"    {day} N={len(x)} 気温 {t.mean():5.2f}  x̄ {x.mean():.6f}  "
                  f"→30℃補正 {adj:.6f}  初日比 {(adj / base - 1) * 100:+.4f}%  SE {se:.4f}%")

    print("\n=== 降雨の効果（同一日の乾き比較）===")
    for grp in groups:
        for day in sorted({r[1] for r in table}):
            dry = [r[6] for r in table if r[0] == grp and r[1] == day and r[7] in dry_set]
            wet = [r[6] for r in table if r[0] == grp and r[1] == day and r[7] not in dry_set]
            if not wet or len(dry) < 2:
                continue
            dry, wet = np.array(dry), np.array(wet)
            d = (wet.mean() / dry.mean() - 1) * 100
            se = np.hypot(wet.std(ddof=1) / np.sqrt(len(wet)),
                          dry.std(ddof=1) / np.sqrt(len(dry))) / dry.mean() * 100
            print(f"  {grp} {day}: 雨 N={len(wet)} − 乾 N={len(dry)} = {d:+.4f}%  "
                  f"SE {se:.4f}%  ({d / se:+.1f}σ)")


if __name__ == "__main__":
    main()
