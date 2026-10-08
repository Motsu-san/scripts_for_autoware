#!/usr/bin/env python3
"""気象庁「過去の気象データ・ダウンロード」から 1 取得日ぶんの毎時値（気温・降水量）を取る。

日次処理（キャンペーン）で、区間計測の前に当日ぶんを落とすためのもの。手で落としていた
`~/Downloads/data.csv` と**同じ CSV（CP932・同じ列配置）**を書くので、
`phase_c_weather_join.py --csv` がそのまま読む。

    python3 fetch_jma_weather.py --date 2026-07-30
    python3 fetch_jma_weather.py --date 2026-07-30 -o results/weather/ --station a0371

**取る範囲は「取得日の 2 日前 00 時 〜 取得日 24 時」。** 路面判定（`wet_verdict`）は直前 48 h の
積算降水を見る。しかも `hours_since_rain` は CSV の先頭より前を「降雨なし」と読むので、
当日ぶんだけだと前夜の雨を見落として「乾」と誤判定する。

経路: `https://www.data.jma.go.jp/risk/obsdl/show/table` への POST（ページの JS
`web/dist/top.bundle.js` の `Vy()` が組むフォームと同じ）。公開の API ではないので、ページの
作り替えで壊れうる。壊れたら応答が CSV でなくなるので exit 2 で止まる。

**当日ぶんは obsdl に無い**（期間の終わりに当日を入れるとエラーページが返る。2026-10-07 確認）。
当日の時刻だけは防災情報ページのアメダス JSON（`bosai/amedas/data/point/<地点>/<YYYYMMDD>_<HH>.json`、
10 分値・3 時間ごとのファイル・約 10 日で消える）の毎正時の `temp` / `precipitation1h` で埋め、
同じ列配置の行として書き足す。その行の品質情報列は `rt`（速報）にして区別する。翌日以降に
同じ取得日を `--force` で取り直せば obsdl の確定値に置き換わる。

地点は羽田（obsdl `a0371` / アメダス JSON `44166`。お台場・品川ルートの最寄りで、Phase C の解析もこの地点）。
要素は `201`（気温）と `101`（降水量・前 1 時間）だけ。列は 1 要素 3 列（値・品質情報・均質番号）
なので気温が 1 列目、降水量が 4 列目になり、旧 data.csv（日照・天気を含む）と位置が変わらない。

終了コード: 0 取得日の 24 時間がそろった / 1 欠けがある（当日処理で観測がまだ出ていないなど。
CSV は書く）/ 2 取得に失敗（CSV は書かない）。
"""
import argparse
import csv
import datetime as dt
import io
import json
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

URL = "https://www.data.jma.go.jp/risk/obsdl/show/table"
DEFAULT_STATION = "a0371"           # 羽田（obsdl の地点 ID）
AMEDAS_POINT = {"a0371": "44166"}   # obsdl の地点 ID → アメダス JSON の地点番号
AMEDAS_URL = "https://www.jma.go.jp/bosai/amedas/data/point/{point}/{ymd}_{hh:02d}.json"
ELEMENTS = [["201", ""], ["101", ""]]   # 気温 / 降水量（前 1 時間）
HOURLY = "9"                        # aggrgPeriod: 時別値
DAYS_BEFORE = 2                     # 路面判定の 48 h 遡りぶん


def form(station, start, end):
    """show/table に POST するフォーム（`Vy()` と同じキー）。"""
    return {
        "stationNumList": json.dumps([station]),
        "aggrgPeriod": HOURLY,
        "elementNumList": json.dumps(ELEMENTS),
        "interAnnualType": "1",
        "ymdList": json.dumps([str(start.year), str(end.year), str(start.month), str(end.month),
                               str(start.day), str(end.day)]),
        "option": json.dumps({"list": ["obs"], "nyear": 0}),
        "downloadFlag": "true",
        "rmkFlag": "1",
        "disconnectFlag": "1",
        "youbiFlag": "0",
        "fukenFlag": "0",
        "kijiFlag": "0",
        "csvFlag": "1",
        "jikantaiFlag": "0",
        "jikantaiList": "[]",
        "ymdLiteral": "1",
    }


def fetch(station, start, end, retries=3, timeout=60):
    """CSV の生バイト列（CP932）を返す。CSV 以外が返ったら RuntimeError。"""
    body = urllib.parse.urlencode(form(station, start, end)).encode()
    last = None
    for i in range(retries):
        req = urllib.request.Request(URL, data=body, headers={
            "Content-Type": "application/x-www-form-urlencoded",
            "Accept": "text/html,application/xhtml+xml"})
        try:
            with urllib.request.urlopen(req, timeout=timeout) as res:
                disp = res.headers.get("Content-Disposition") or ""
                data = res.read()
            if not disp.lower().startswith("attachment"):
                # ページ側のエラー（期間・地点の指定誤りなど）は HTML か JSON で返る
                raise RuntimeError("CSV ではない応答: " + data[:300].decode("utf-8", "replace"))
            return data
        except (urllib.error.URLError, TimeoutError) as exc:
            last = exc
            time.sleep(5 * (i + 1))
    raise RuntimeError(f"{retries} 回失敗: {last}")


def fetch_amedas_today(station, day, timeout=30):
    """当日の毎正時の (気温, 前 1 時間降水量) を {datetime: (temp, rain)} で返す。無い時刻は入れない。"""
    point = AMEDAS_POINT.get(station)
    if point is None:
        raise RuntimeError(f"地点 {station} のアメダス番号が分からない（AMEDAS_POINT に足す）")
    out = {}
    for hh in range(0, 24, 3):
        url = AMEDAS_URL.format(point=point, ymd=f"{day:%Y%m%d}", hh=hh)
        try:
            with urllib.request.urlopen(url, timeout=timeout) as res:
                doc = json.load(res)
        except urllib.error.HTTPError as exc:
            if exc.code == 404:      # まだ出ていない 3 時間ブロック
                continue
            raise RuntimeError(f"{url}: {exc}") from exc
        for key, v in doc.items():
            stamp = dt.datetime.strptime(key, "%Y%m%d%H%M%S")
            if stamp.minute or "temp" not in v or "precipitation1h" not in v:
                continue
            # 値は [値, 品質フラグ]。フラグ 0 が正常
            temp, rain = v["temp"], v["precipitation1h"]
            if temp[0] is None or rain[0] is None:
                continue
            out[stamp] = (temp[0], rain[0])
    return out


def append_rows(raw, extra):
    """obsdl の CSV（CP932）の末尾に、同じ列配置の行を足す。品質情報列は `rt`。"""
    lines = [f"{t.year}/{t.month}/{t.day} {t.hour}:00:00,{temp},rt,1,{rain},rt,1"
             for t, (temp, rain) in sorted(extra.items())]
    text = raw.decode("cp932").rstrip("\r\n") + "\r\n" + "\r\n".join(lines) + "\r\n"
    return text.encode("cp932")


def hourly_rows(raw):
    """{datetime(naive JST, 毎正時): (気温, 降水量, 気温の品質, 降水の品質)}。

    `phase_c_weather_join.load_weather` と同じ読み方（24 時は翌日 00:00:00 と書かれる）。
    """
    out = {}
    for row in csv.reader(io.StringIO(raw.decode("cp932"))):
        if len(row) < 7 or ":" not in row[0]:
            continue
        try:
            stamp = dt.datetime.strptime(row[0], "%Y/%m/%d %H:%M:%S")
        except ValueError:
            continue
        out[stamp] = (row[1], row[4], row[2], row[5])
    return out


def coverage(rows, day, until=None):
    """取得日 01:00〜24:00（until があればそこまで）で、気温と降水量の両方がある時刻の数と欠けた時刻。"""
    want = [dt.datetime.combine(day, dt.time()) + dt.timedelta(hours=h) for h in range(1, 25)]
    if until is not None:
        want = [w for w in want if w <= until]
    missing = [w for w in want if not (rows.get(w) and rows[w][0] != "" and rows[w][1] != "")]
    return len(want), missing


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--date", required=True, help="取得日 YYYY-MM-DD（JST）")
    ap.add_argument("--station", default=DEFAULT_STATION, help="地点 ID（既定 a0371 = 羽田）")
    ap.add_argument("--days-before", type=int, default=DAYS_BEFORE,
                    help="取得日の何日前から取るか（既定 2 = 48 h ぶん）")
    ap.add_argument("-o", "--output", type=Path, default=Path("results/weather"),
                    help="出力先。ディレクトリなら jma_<station>_<YYYYMMDD>.csv")
    ap.add_argument("--force", action="store_true", help="そろった CSV が既にあっても取り直す")
    a = ap.parse_args()

    day = dt.date.fromisoformat(a.date)
    start = day - dt.timedelta(days=a.days_before)
    out = a.output
    if out.suffix.lower() != ".csv":
        out = out / f"jma_{a.station}_{day:%Y%m%d}.csv"
    now = dt.datetime.now()
    # 当日を処理するときは、観測の出ていない時刻を欠けとは数えない（直前の正時まで）
    until = now.replace(minute=0, second=0, microsecond=0) if day >= now.date() else None

    if out.exists() and not a.force:
        n, missing = coverage(hourly_rows(out.read_bytes()), day, until)
        if not missing and until is None:
            print(f"済: {out}（{day} の 24 時間そろい）")
            return 0

    # obsdl は前日まで。当日（以降）はアメダス JSON で埋める
    obs_end = min(day, now.date() - dt.timedelta(days=1))
    try:
        raw = fetch(a.station, start, obs_end)
        if day > obs_end:
            have = hourly_rows(raw)   # obsdl の前日 24 時（= 当日 00:00）とは重ねない
            raw = append_rows(raw, {t: v for t, v in fetch_amedas_today(a.station, day).items()
                                    if t not in have})
    except RuntimeError as exc:
        print(f"気象データの取得に失敗: {exc}", file=sys.stderr)
        return 2
    rows = hourly_rows(raw)
    if not rows:
        print("CSV に毎時の行が 1 行も無い（形式が変わった可能性）", file=sys.stderr)
        return 2

    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(".csv.tmp")
    tmp.write_bytes(raw)
    tmp.replace(out)

    n, missing = coverage(rows, day, until)
    qc = sorted({q for (t, r, qt, qr) in rows.values() for q in (qt, qr)})
    print(f"書いた: {out}  {start}〜{day}（{len(rows)} 時刻、品質情報 {','.join(qc)}）")
    if missing:
        print(f"欠け: {day} の {len(missing)}/{n} 時刻 "
              f"({', '.join(m.strftime('%m-%d %H時') for m in missing[:6])}"
              f"{' …' if len(missing) > 6 else ''})", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
