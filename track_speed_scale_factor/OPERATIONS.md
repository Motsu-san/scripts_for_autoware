# 運用手順 — 固定区間での車速 SF 測定

[`track_speed_scale_factor/`](README.md) を**実際に回す人**向けの手順書。ツールの概要・前提・
スクリプト一覧は [README](README.md)、設計判断と導出は
[技術レビュー用設計書](../docs/localization/design/技術レビュー用設計書_0_目次.md) にある。

> 2026-10-08 に README から分離した（Phase D #12 の運用手順書）。
> コマンドは本ディレクトリを cwd にして走らせる。

## 目次

| 節 | 内容 |
|---|---|
| [1 回の判定を通す](#1-回の判定を通すstage-3--判定提案適用sf_decidepy--台帳と運用手順) | 取得 → Stage 1 → Stage 2 → 路面判定 → 判定 → 提案 → レビュー → 適用の通しコマンドと終了コード |
| [毎回守ること](#1-毎回守ること守らないと母集団が壊れる) | 守らないと母集団が壊れる 7 項目 |
| [`policy.yaml`](#2-policyyamlpolicy_odaiba_shinagawayaml) | 節ごとの意味（全キーは設計書 §6.3） |
| [`action` の読み方](#3-action-の読み方) | `none` / `proposed` / `blocked` / `escalated` |
| [台帳](#4-台帳-ledgersf_ledgercsv) | append-only の規則 |
| [検証](#5-検証v6--v8--v10) | V6 / V8 / 単体テスト |
| [2 群の合流](#6-2-群sw--neの合流) | 差の検定で門番して逆分散加重 |
| [取得日ごとの処理](#取得日ごとの処理リプレイ経路) | リプレイ経路の 1 日ぶん（Phase B / C で使った手順） |
| [取得日 1 日を通す](#取得日-1-日を通す--phase_c_acquire_daysh) | `phase_c_acquire_day.sh` の 6 ステップと落とし穴 |
| [キャンペーンを回す](#キャンペーンを回す) | `sf_campaign.py` の 9 ステップ・課題の記録・読むときの注意 |

---

# 1 回の判定を通す（Stage 3 — 判定・提案・適用（`sf_decide.py` + 台帳）と運用手順）

> 設計: [オフライン集計設計 §Stage 3](../docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md) /
> [Phase D 実行計画](../docs/localization/phase_D/phase_d_execution_plan.md) /
> [実施記録](../docs/localization/phase_D/phase_d_execution_record.md)

## 0. 1 回の判定でやること（通し）

```bash
cd ~/scripts_for_autoware/track_speed_scale_factor
M=~/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150/lanelet2_map.osm
S=results/sections/sf_measurement_sections_sw_a4_53_a9_53.yaml      # 群ごとに別

# (1) ルート判定（リプレイ前。周回を通る bag だけ残す）
python3 check_route_coverage.py --bag <bag> --sections $S

# (2) Stage 1（bag → passes.csv）。**--map と --vehicle-param は必須**
#     生 bag を読むときは --pose-source vehicle_raw（既定 auto は bag から推定する）
python3 sf_extract_run.py --bag <bag> --sections $S --map $M \
    --vehicle-param <車載の vehicle_velocity_converter.param.yaml> \
    -o results/runs/runs_sw53_pb --run-id <MMDD_hhmmss>

# (3) Stage 2（passes.csv → run.json）
python3 sf_aggregate_run.py --passes results/runs/runs_sw53_pb/<id>.passes.csv --sections $S -o results/runs/runs_sw53_pb

# (4) 路面判定（取得日ぶんをまとめて）
python3 phase_c_weather_join.py --write-road-state phase_c_road_state_<date>.json

# (5) 判定（dry-run。台帳に残す）
python3 sf_decide.py --policy policy_odaiba_shinagawa.yaml --ledger results/ledger/sf_ledger.csv \
    --report results/reports/ --json results/ledger/decide_<date>.json

# (6) action=proposed のときだけ: 提案を出す → **人がレビュー** → 適用
python3 sf_decide.py --policy policy_odaiba_shinagawa.yaml --ledger results/ledger/sf_ledger.csv \
    --emit-proposal -o proposals/
patch --dry-run -p1 -d <param_file の親> -i proposals/<date>.patch     # 確認
python3 sf_decide.py --policy policy_odaiba_shinagawa.yaml --ledger results/ledger/sf_ledger.csv \
    --emit-proposal --apply --applied-by <名前>
```

終了コード: **0** `none`（書き換え不要）/ **1** `proposed` / **2** 入力不正 / **3** `escalated` / **4** `blocked`。

## 1. 毎回守ること（守らないと母集団が壊れる）

| # | 守ること | 破ったときに起きること |
|---|---|---|
| 1 | **同じ向き・同じ経路**を走る | 往復混在は P2 の前提を壊す（設計 未決事項 4） |
| 2 | **降雨中・直後は解析から除外**（`--road-state`） | 雨中込みでは点推定でも完了条件を通らない（Phase C §14.1） |
| 3 | 構成（地図・区間 yaml・δ・ワークスペース）を**凍結** | `config_fingerprint` が割れ、ベースラインが使えなくなる |
| 3b | **pose の出どころを混ぜない**（生 bag と replay） | 同じ走行でも 80 m 窓で 0.11% 違う。`pose_source` が fatal なので自動で割れるが、割れたら別母集団として扱う |
| 4 | **N は複数日で積む**（現行区間で 20 本前後・3〜4 取得日） | 1 日 8 本では c(8)=0.0386% で σ̂ 0.044% が通らず `blocked` |
| 5 | Stage 1 に **`--vehicle-param` を必ず渡す** | `applied_global_sf` が空になり、`G_old` を台帳から復元できない。既存 70 本は空のままで、適用値が同じことは mtime と bag 時刻の突き合わせでしか示せていない（Phase D 実施記録 §7.4）|
| 6 | `--apply` は**提案をレビューしてから** | `--emit-proposal` なしの `--apply` はツールが拒否する |

## 2. `policy.yaml`（`policy_odaiba_shinagawa.yaml`）

| 節 | 内容 |
|---|---|
| `groups` | 群ごとの `baseline` / `runs` / `sections`。測定区間が方向ごとに別なので群も別 |
| `population` | 入力条件 — `road_state`（雨中・ウェットを外す）・`wet_policy`・`min_days`・構成の同一性・`temperature_correction`（気温補正。**2026-10-14 から既定で有効**。判定列が `x_hat_run_tcorr` になる。下記）・`pcd_digest`（車両が使った PCD 地図を鍵に入れるか。下記） |
| `epochs` | **測定エポックの宣言**（2026-10-14）。整備・キャリブ・NDT で母集団を切る。下記 |
| `merge` | 群をまたいだ合流。`difference_test`（計画 §2.6） |
| `decision` | `k`（既定 2.5）・`min_runs`・`require_sigma_le_c_n`・`max_step`・目標 0.02%・偏りの注記 |
| `write_target` | **`global` 固定**（per_area は同時に動かさない＝二重補正ガード） |
| `global` / `per_area` | 書き換え先（**車載の実効パス**。ここの現在値が $G_{old}$ になる）と、実効スケール併記用の per-area 参照 |

**全キーの一覧と、各ルールを決めた日・出典**は
[技術レビュー用設計書 §6.3](../docs/localization/design/技術レビュー用設計書_6_運用設計.md)。
ここには運用で引く節の意味だけを置く。

### 気温補正（2026-10-13 実装、**2026-10-14 から既定で有効**）

`population.temperature_correction` があると、判定列が併記列 `x_hat_run_tcorr`
（$\hat{x}_{run} - \beta_T(T - T_{ref})$）になる。**主列 `x_hat_run` は動かない。**
テンプレート `policy_odaiba_shinagawa.yaml` には書いてあるので、**新しいキャンペーンは
補正ありで始まる**。切るならブロックごとコメントアウトする。

```yaml
population:
  road_state: road_state.json
  temperature_correction: {beta_t_per_k: 9.0e-5, t_ref_c: 20.8}
```

**既定で入れる理由（実測）**: 整備イベントで母集団を切った判定群（N=67/93）で

| | $\hat\sigma$ g1 / g2 | 完了条件 | action |
|---|---|---|---|
| 補正なし | 0.0689 / 0.0742% | ❌ | `blocked` |
| **補正あり** | **0.0552 / 0.0602%** | **✅** | **`none`** |

$\hat\sigma$ が 2 割落ちて**判定できるようになる**。半年を 1 母集団にしたままだと
08-04 の段差が支配するので $\hat\sigma$ は 2〜3% しか動かず、どちらも `blocked` のまま。
経時トレンド側（`sf_wear_trend.py`）も**同じ係数**で補正する（既定 `--temp-correct policy`）
—— 集計と判断で別の数字を使わないため。

| 守ること | 守らないと |
|---|---|
| **`road_state` を必ず併せて指定する** | 気温の出どころが無い。`sf_sigma_run.py` は exit 2、気温の無い走行は判定群から外れる |
| **ベースラインを同じ係数で凍結し直す**（`sf_campaign.py --redo baseline`） | `population_issues` が exit 2。Δ の片側だけ補正される事故を防いでいる |
| **係数を変えたらベースラインも作り直す** | 同上。補正定義は `config_fingerprint` に入っていないので、ここが唯一の関所 |
| **`sf_wear_trend.py` の「気温係数 βT」節を読む** | 凍結値が実測から 2σ 以上ずれていても気づかない（警告は出るが自動では直さない） |

単発で試すなら `sf_sigma_run.py --temp-beta-per-k 9.0e-5 --temp-ref-c 20.8 --road-state …`。
根拠と効果は
[摩耗の傾きと季節気温の交絡 §7.4](../docs/localization/report/investigations/wear_slope_temperature_confound.md)。

### エポックを切るとき（2026-10-14）

地図・NDT・キャリブ・**整備（3 ヶ月点検・タイヤ交換）**で x̂ が変わったら、
`policy.yaml` に宣言する。宣言した時刻以降の走行は別の母集団になり、
ベースラインを取り直すまで `blocked (epoch_rebaselining)` が返る。

```yaml
epochs:
  - id: E2
    started: 2026-08-17          # YYYY-MM-DD か YYYY-MM-DDTHH:MM（日内の境界も切れる）
    reason: maintenance          # pcd_map|ndt_param|calibration|autoware_deploy|maintenance
    declared_by: masahiro.sakamoto
    note: 3 ヶ月点検（タイヤローテーションの可能性）。x̂ が 3 区間そろって -0.24%
```

| 守ること | 守らないと |
|---|---|
| **宣言したらベースラインを取り直す** | 判定群が 2 エポックに割れて exit 2。これは意図した関所 |
| **`id` は使い回さない** | 台帳の `epoch` 行と食い違って `append_epoch` が止める |
| **地図の差し替えは宣言しなくてよい** | 宣言しても害は無いが、`pcd_digest` が内容で自動的に分ける |

### PCD 地図のダイジェスト（2026-10-14）

`population.pcd_digest` は `require`（既定）か `ignore`。`require` のときは判定群と
ベースラインの全走行が `map_digests.yaml` に登録済みであることを要求し、
未登録があれば `pcd_digest_unknown` で止まる。登録は
`sf_map_digest.py --pull <版 ID> --sections <ws>/sections/sections_g*.yaml`。

**過去の未確認分を 1 群に残したいとき**（レジストリを始める前に走ったぶん）は
`ignore` にして、理由を policy にコメントで書く。半年キャンペーンはこれ。

## 3. `action` の読み方

| action | 意味 | 次にやること |
|---|---|---|
| `none` | 差は検出限界以下（\|Δ\| ≤ k·σ_eff） | 何もしない。台帳に残る |
| `proposed` | 有意 | 提案を出してレビュー → `--apply` |
| **`blocked`** | **この判定群では判定できない**（N 不足 / 単日 / σ̂ > c(N)） | **「差が無い」ではない。**走行を足す。必要 N がレポートに出る |
| `escalated` | \|Δ\| > `max_step`、または**群間の Δ が説明できない** | 人が見る。群間不一致は場所・当日条件側の疑い |

## 4. 台帳 `ledger/sf_ledger.csv`

**append-only。** `record_type` は `run`（走行 1 本）/ `decision`（判定 1 回）/
`epoch`（エポックの宣言。2026-10-14 に追加）の 3 つ。
同じ走行は 2 回書かない（鍵 = `run_id` + `passes_csv_sha256`）。同じ `epoch_id` も 1 回だけ。
**列を増やしたら移行が要る** —— ヘッダは新規作成時にしか書かないので、追記前に
`sf_decide.py --ledger <path> --migrate-ledger` で 1 度だけ書き直す（行は 1 行も捨てない。
元ファイルは `.bak.<ts>` に残る）。移行せずに追記しようとすると止まる。
`--apply` は**行を書き換えず** `action=applied` の行を追記し、`parent_ts` で提案行を指す。
その行の `x_bar` が次の $\hat{x}_{base}$ になる。

## 5. 検証（V6 / V8 / V10）

```bash
# V6: ティック集計とのクロスチェック（bag は要らない）
python3 sf_verify_v6_v8.py v6 --runs results/runs/runs_sw53_pa

# V8: 欠損への頑健性（bag を写して topic を落とす。1 本 2 秒 + コピー時間）
python3 sf_verify_v6_v8.py v8 --bag <bag dir> --sections $S --run-id <id> --map $M

# V10 ほか単体テスト
python3 test_sfagg_decide.py && python3 test_sfagg_ledger.py \
  && python3 test_sfagg_proposal.py && python3 test_sfagg_report.py
```

**V6 の読み方**: ティック集計と区間弧長比の差は **一致を要求しない**。ティックごとの比の
ばらつきが sd 1.8%/tick あり、20〜35 本では SE 0.43% になる —— 区間弧長比の加重 SE 0.0072% より
**60 倍粗い**。差の内訳は 射影（弧長 vs 弦長）−0.042% / 窓ズレ（半ティック）0.017% /
量子化 0.001% で、いずれも 1 桁以上小さい。合格基準は「残差がティック雑音の 3σ 以内」。

## 6. 2 群（SW / NE）の合流

`|Δ_SW − Δ_NE| ≤ k·√(σ_eff,SW² + σ_eff,NE²)` を満たすときだけ合流し、外れたら `escalated`。
車両側の SF ドリフトは両方向に同符号・同程度で出るはずなので、**片群だけの Δ は場所・当日条件側の量**
（Phase C が SW だけに見た −0.094% のステップ）。黙って半分に薄めて提案しない。
**符号一致は要件にしない**（片群が Δ≃0 だと永久に提案が出ない）。
式の導出は [技術レビュー用設計書 §4.6](../docs/localization/design/技術レビュー用設計書_4_観測量と統計モデル.md)。

2026-09-17 の初回判定（dry-run）: SW Δ −0.0459%（デッドバンド 0.0477% の 0.96 倍）/ NE −0.0002% /
**合流 Δ −0.0225%、デッドバンド 0.0334% → `action=none`**。
Δ には $\hat{x}_{base}$ が 07-23 単日であることの偏り −0.02〜−0.03% が乗っている（rationale に必ず出る）。

---

# 取得日ごとの処理（リプレイ経路）

実施記録: `docs/localization/phase_B/phase_b_execution_record.md`。

```bash
# (a) リプレイ後 (run_replay_list.sh)、replay_list.txt の有効行を一括で Stage 1 → Stage 2。
#     SW / NE 両方の sections で Stage 1 を回し、通過した側に置く。run_id は MMDD_HHMMSS (例 0727_100817)。
#     周回外 (どちらも通過 0) は「???」と出して成果物を残さない。--only-done で再生と並行実行できる
./phase_b_process_replay_list.sh [--only-done] [replay_list.txt] [summary.log]
# (d) δ QC。--base で取得日フォルダを差し替える (既定は 07-23)。final_merged/ が 1 段深い階層も探す
python3 sf_delta_identity.py lag --base ~/rosbag_replay/x2_dev_…_20260727_090000 --runs 100817,101932,…
#     生 bag / mcap / 分割はこちら。--json で機械可読の結果が出る (キャンペーンはこの経路)
python3 sf_delta_identity.py lag --bag 0714_102733=a.mcap,b.mcap --bag 0714_111909=c.mcap --json delta.json
# Step 3
python3 sf_sigma_run.py --baseline results/baseline/baseline_sw.json --runs 'results/runs/runs_sw53_pb/*.run.json' \
    --sections results/sections/sf_measurement_sections_sw_a4_53_a9_53.yaml --json results/analysis/phase_b/phase_b_sigma_run_sw_<日付>.json
```

| 置き場 | 中身 |
|---|---|
| `runs_sw53_pb/` `runs_ne53_pb/` | 判定群（`_pa` はベースラインで凍結。混ぜない）。07-27: SW 6 / NE 6 本 |
| `phase_b_sigma_run_{sw,ne}_20260914.json` | 1 日目の `sf_sigma_run.py --json` |

**2026-09-15: 2 日目（07-28）で Phase B は打ち切り。** $F$ 比が両群とも臨界超過（日間変動）。
**Phase A の σ_run（SW 0.0266% / NE 0.0241%）は単一日 7 本の下振れ**で、3 日で引き直すと日内だけで
約 0.040%、必要 N は 36〜45 本。日効果は δ 補正前でも端点推定でも同じ大きさで出るので観測量の
アーティファクトではない。SW と NE で 3 倍違う非対称は未解明 → Phase C。詳細は
[Phase B 実施記録](../docs/localization/phase_B/phase_b_execution_record.md) §6〜§8、§10。


---

# 取得日 1 日を通す — `phase_c_acquire_day.sh`

ダウンロードから測定までを 6 ステップで順に流す。1 日ぶんが無人で終わる。

```bash
./phase_c_acquire_day.sh --day 20260721 --url '<Mobility Observer の検索 URL>' --rm-mcap-after-stage1
./phase_c_acquire_day.sh --day 20260721 --from replay2          # 途中から再開
```

| ステップ | 内容 |
|---|---|
| `download` | `rosbag_download_filter_merge.sh` で取得 |
| `route` | `check_route_coverage.py` で周回外を外し、1 段目の `replay_list.txt` を生成 |
| `replay1` | `~/pilot-auto.x2` で `concatenated_only` 再生 |
| `list2` | 1 段目の db3 を探して 2 段目の `replay_list.txt` を生成 |
| `replay2` | `~/autoware` で `speed_scale_estimator_evaluation` 再生 |
| `measure` | Stage 1 / Stage 2 処理、σ_run 評価、気象突き合わせ、δ QC。`REPORT.txt` に出す |

**1 段目と 2 段目でワークスペースが違う**ので、再生はそれぞれサブシェルで `source` する。ワークスペースは再ビルドしない（凍結項目）。
ステップの完了は `~/.local/state/phase_c_<DAY>/` に記録し、落ちても同じコマンドで続きから走る。やり直すときは `--from`。

**`nohup` や `setsid` を付けない。** `launch_autoware.sh` は `ros2 bag play` の標準入力を `/dev/tty` から取るので、
制御端末を切り離すと再生が始まらないまま 60 秒のタイムアウトで終わる（1 本 79 秒・記録 32 KB が症状）。

`--rm-mcap-after-stage1` は 1 段目が成功した走行の原本 mcap を消す（**取り消せない**）。
07-21 は 22 セッションで、これを付けないと容量が足りない。


---

# キャンペーンを回す

数カ月分を 1 日ずつ無人で処理する（`sf_campaign.py`）。ツールの概要は
[README](README.md#数カ月キャンペーンの日次自動処理--sf_campaignpy)、設計と現状は
[キャンペーン計画](../docs/localization/campaign/campaign_automation_plan.md)。

```bash
cp campaign_example.yaml campaign_<name>.yaml && $EDITOR campaign_<name>.yaml
python3 sf_campaign.py --config campaign_<name>.yaml --dry-run    # 9 ステップの計画を確認する
python3 sf_campaign.py --config campaign_<name>.yaml              # 実行
python3 sf_campaign.py --config campaign_<name>.yaml --status     # 進捗と課題の集計
```

## 設定 — 人が書くのは 4 項目だけ

残り（区間・群・ベースライン・δ・`policy.yaml`）はツールが決める。
キーの意味は [`campaign_example.yaml`](campaign_example.yaml) 自身のコメントにある。

| 項目 | 中身 | URL から埋まるか |
|---|---|---|
| `name` | 作業ディレクトリ `results/campaigns/<name>/` の名前 | ✗ |
| `map_file` | LL2 のパス。**対象期間の `area_map_version_id` と対応するもの** | ✗ |
| `url` | Mobility Observer の検索ページ URL をそのまま貼る | — |
| `policy_template` | 判定方針の雛形。無ければ `decide` は skip される | ✗ |

**`url:` は Mobility Observer の URL をそのまま貼れる。** `project_id` / `vehicle_ids` /
`webauto_environment_ids` / `date_from` / `date_to` の 5 項目がここから埋まる
（下に明示した項目のほうが優先。URL は出発点）。**CLI 引数では渡せない** ——
`name` と `map_file` は URL から決まらないので、yaml は避けられない。

> 既存の `rosbag_download_filter_merge.sh` の URL パースは `%` を除外文字に含むため
> **2 つ目以降の `vehicle_id` を黙って捨てる**。`sf_campaign.py` は `urllib.parse` で
> 正しくデコードするので、車両 2 つの URL をそのまま貼ってよい。

## ★ 数カ月に広げる前に決めること

### 1. 地図版をどう扱うか（**これが最大の制約**）

初日の `area_map_version_id` が `identity_baseline.json` に凍結され、**以降それと違う版の
log-file は毎日すべて捨てられる**（`filter_by_map_version`。サーバ側に地図版の絞り込みが
無いのでクライアント側で弾くしかない）。実測では同じ environment の中で**3 か月に 10 版**、
**1 版あたり 3〜4 週間**しか続かない。

→ 190 日を 1 本のキャンペーンで回すと、**最初の 3〜4 週間を過ぎた時点から
「期待する地図版の走行が無い」で skip され続ける**。選べるのは次のどれか:

| 方針 | 中身 | 代償 |
|---|---|---|
| **内容ダイジェストで割る（2026-10-14〜。既定）** | 版 ID ではなく **PCD の中身**を見る。`watch.map_version: ignore` で 1 本のまま回し、判定の母集団は `pcd_local_sha256` で分ける | 版ごとに 1 回 `sf_map_digest.py --pull`（358 MB、実績で 3〜4 週に 1 版）。登録前の版が混ざると `blocked` |
| **版ごとに別キャンペーン** | 地図版の切れ目で `name` を分ける。各キャンペーンが自分の区間・ベースライン・δ を持つ | 版をまたいだ x̂ の比較ができない（= 摩耗ドリフトを数カ月で見る、という目的そのものが分断される） |
| **版の違いを無視して 1 本** | `watch.map_version: ignore` で `filter_by_map_version` を通さない | PCD が実際に変わっていれば、x̂ の系統差が摩耗と区別できない。**2026-10-09 の半年キャンペーンでは 3 版を実査して PCD が全タイル同一と確認でき、代償は発生しなかった**（[結果評価](../docs/localization/campaign/campaign_result_evaluation.md) §B）。版が上がっても PCD が変わったとは限らない |
| **期間を 1 版に絞る** | 手元の LL2 と同じ版の期間だけ回す | 期間が 3〜4 週間に縮む |

**1 つ目が 2026-10-14 に実装された**ので、「版が上がっても PCD が変わったとは限らない」を
機械的に扱えるようになった（[実装計画](../docs/localization/design/measurement_epoch_implementation_plan.md)、
[設計書 §6.4.7](../docs/localization/design/技術レビュー用設計書_6_運用設計.md)）。

```bash
# その日の地図版が登録済みか（日次は報告するだけで止めない）
python3 sf_map_digest.py --check results/campaigns/<name>

# 未登録の版を登録する（判定側 pcd_digest: require はこれが済むまで blocked）
python3 sf_map_digest.py --pull <area_map_version_id> --project-id x2_dev \
    --sections results/campaigns/<name>/sections/sections_g*.yaml
```

**過去の未確認分**（レジストリを始める前に走った版）は `policy.yaml` の
`population.pcd_digest: ignore` で 1 群に残す。半年キャンペーンはこれ。

### 2. `keep_bags`

半年ぶんを `keep_bags: true` で回すとディスクが保たない（3 日で 576 MB、62 走行日で約 12 GB。
bbox を効かせれば減るが、`min_free_gb` も見直すこと）。既定の `false` でよい。
`passes.csv` / `trace.csv.gz` は残るので後から再集計できる。

### 3. 車両交代と δ

実データでは **2026-08-24 → 08-25 で車両 ID が重なり 0 日で切り替わる**。δ は初日に実測して
凍結されるので、交代日以降は `delta_stale` が毎日出る。**自動では測り直さない**（δ は fatal で、
測り直せば母集団が切れるため）。測り直すなら:

```bash
# δ の実測には走行まるごとが要るので、bbox を外してその日を取り直す
python3 sf_campaign.py --config campaign_<name>.yaml --days 2026-08-25 \
    --redo 2026-08-25:download --no-bbox
python3 sf_campaign.py --config campaign_<name>.yaml --redo delta
```

測り直すと `delta_remeasured` が出て、**その日から別の母集団**になる（過去は再処理しない）。
新しい母集団でベースラインを取り直すまで判定は `baseline_pending` になる。

### 4. 区間定義日を選ぶ（渋滞に当たると群を失う）

区間定義に使う日の走行が渋滞に当たっていると、その走行が **B2（`v_min` <
`min_speed` 6.0 m/s）** で落ちる。Stage B の rollup は `and` なので、
**渋滞の走行が 1 本混ざるだけでその区間が消え、群ごと失われる**。

実測（2026-10-08、04-06 + 04-07 で区間定義）:

```
sf_044 (120 m)  found 10/10  pass_p2 7/10  rejected_by=B2
  04-06 の 3 走行 v_min 7.7-7.9 合格 / 04-07 の 3 走行 v_min 1.96, 4.76, 4.29 で B2
→ g1 の区間が 0 本 (no_sections)
```

**渋滞は回してみないと分からない**ので、`log-file search` だけで使える代理指標として
**走行の所要時間**を見る（同じ周回なら渋滞日ほど長い）。
**1 周ぶん（7〜9 分）に揃っていてテールが短い日**を選ぶこと ——
所要が極端に短い日（中央値 0.5〜3 分）は周回していない録画なので対象外。

選んだ日は `bootstrap.section_days` に**一覧で**書く:

```yaml
bootstrap:
  section_days: [2026-04-28]      # 数値なら「先頭から K 走行日」
```

### 5. ロールアップ（`and` だと群を失う）

`and` は「1 走行でも落ちる区間は採らない」。走行が 10 本前後ある群では、
**10 本全部がきれいに揃う確率が 2 割前後**しかないので区間が残らない。
実測した最良候補 sf_044 の合格:

| 区間定義日 | g1 の走行 | sf_044 | 結果 | 落ちた理由 |
|---|---|---|---|---|
| 2026-07-14 | 8 | 8/8 | 採用 | — |
| 2026-04-06+07 | 10 | 7/10 | **0 本** | B2（渋滞 `v_min` 1.96〜4.76） |
| 2026-04-28 | 10 | 7/10 | **0 本** | B8b（車線 2.37 m）+ B7（ヨー） |

**日を選び直しても避けられない**（04-28 は渋滞ゼロだった）。
`bootstrap.rollup: rate` は走行 1 本あたりの期待測定長
E(S) = P(全区間を通せる) × ΣL を最大化する。04-28 の実測で
`and` 0 区間 → `rate` g1 195 m / g2 80 m。

**`rate` を使うときは `section_yield_min` も下げること。** `rate` の採用率は
60% 前後なので、既定の 0.5 だと走行 5 本の日で 2 日連続の誤検知が 10% 起きる。
0.3 にすると 0.8%。

採用率 QC の基準は **区間を選んだときの採用率**（`sections_<g>.yaml` の
`meta.stage_b_rollup.<mode>.runs_passing_p2 / n_runs`）を使う。
走行が `section_yield_min_runs`（既定 4）未満の日は数えない ——
3 本で 1/3 のような値は二項のばらつきで、区間の劣化とは区別できない。

**`section_yield_drop` は「止める合図」ではなく「見る合図」。** 基準 60%・
走行 7 本の日なら、二項のばらつきだけで 1 日が 30% 未満になる確率が 9.6% ある。
走行日 63 日なら**誤検知が 6 件前後は出る**と見ておくこと。天候も交絡する
（雨の日は速度が落ちて `v_min` に当たりやすい）ので、発火したら
`campaign_report.md` の同じ行の**路面**と**走行数**を併せて読むこと。
本物の劣化なら**続けて**出る。

**代償**: 落ちる走行はその区間を通せなかった走行なので、残る走行は素直に走った側に
寄る。渋滞で落ちているときは交通の偏りになるので、
[sigma_run doc §13](../docs/localization/sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md)
の交通依存指標で確認すること。

### 6. 走行の無い日

実測で **191 日中 128 日は走行なし**（平日のみ・土日ゼロ）。`download` は
`この日は走行なし` で skip し、`road` も run.json が無ければ skip する
（`phase_c_weather_join.py` は突き合わせる走行が無いと exit 1 を返すので、
そのままだと `step_fail` が 100 件以上積み上がって本物の異常が埋もれる）。

## 1 日の 9 ステップ

順序そのものが仕様で、`sfagg/campaign.py` の `DAY_STEPS` が唯一の定義。

| # | 段 | 中身 |
|---|---|---|
| 1 | `weather` | **処理の前に**取る。路面判定は 48 h 遡るので 2 日前から。失敗したら `weather_missing` として記録し、その日は「不明」扱い（判定群に入れない） |
| 2 | `download` | `log-file search` → `pull-filtered-rosbag`。**単位は走行（録画セッション）**で、要求は**非圧縮サイズの合計（78 GiB）と本数（10）の両方**で切る。効くのはほぼサイズ側 |
| 3 | `extract` | Stage 1。全群の sections で回し、通過のあった群に置く（`run_id` は `MMDD_hhmmss`） |
| 4 | `aggregate` | Stage 2。**その日の `extract` 出力だけ**を見る（ディレクトリ全体を glob しない） |
| 5 | `road` | `phase_c_weather_join.py --write-road-state` |
| 6 | `sigma` | 群ごとに `sf_sigma_run.py` を **2 回**。`sigma_<g>_<day>.json`（その日までの累積）と `sigma_day_<g>_<day>.json`（その日だけ）。ベースライン凍結前は skip |
| 7 | `decide` | `sf_decide.py`。**dry-run 固定**（`--apply` は持たせない。`proposed` が出たら `--emit-proposal` の結果を保存するだけ） |
| 8 | `report` | `campaign_report.md` に 1 日 1 行 |
| 9 | `cleanup` | `keep_bags: false` なら bag を消す（passes / trace は残るので後から再集計できる） |

**冪等**。同じコマンドで再実行すると全ステップ skip する。**`state.json` を消しても出力を見て
skip する**（state は記録であって真実ではない）。SIGTERM / SIGINT は `KeyboardInterrupt` に
寄せてあるので、kill しても lock と state が残り、同じコマンドで続きから通る。

### ★ やり直すときの注意（2026-10-09、半年実走で踏んだ）

- **`skipped` は「済み」扱い。** `State.done()` が `ok` と `skipped` を同じに見るので、
  ベースライン凍結前に skip された `sigma` / `decide` は**同じコマンドでは再実行されない**。
  `--redo <day>:<step>` を日ごとに並べること（`--from-step sigma` だけでは足りない）。
- **ベースラインは全日処理の「あと」に凍結される。** `phase_baseline()` は日次ループの
  前と後の 2 回しか呼ばれない。初回の通しでは σ̂ / Δ が 1 日も出ないのが**正常**で、
  凍結後に `sigma` / `decide` を全日やり直すのが運用手順。
- **`--redo baseline` は `baseline/<g>.json` を消さなくても効く**（`_forced` を見る）。
  ただし `n_base: auto` の導出もやり直すので、候補走行が増えていれば値が動きうる。
- **判定群は `state` の `aggregate` 出力から組み立てる。** glob ではないので、
  あとから全日を `--redo` しても日次ループと同じ母集団を再現する。
- **再集計に bag は要らない。** `sigma` / `decide` は `runs/*.run.json` と `sections/` だけを
  読むので、`keep_bags: false` で bag が消えていても再ダウンロードは起きない。

## 課題は `issues.jsonl` に構造化して残る

`{day, step, kind, detail}`。**kind は `sfagg/campaign.py` の `ISSUE_KINDS` に定数で固定**されていて、
**知らない kind を書こうとすると例外になる**（`--status` の集計表から漏れるのを防ぐため）。

| 系統 | kind |
|---|---|
| 取得・読み出し | `download_fail` / `bag_unreadable` / `missing_topic` / `no_loop_run` / `disk_low` |
| 走行単位の分割 | `split_missing` / `session_clipped` / `bag_time_gap` / `oversize_split` |
| 期間を通じた同一性 | `identity_change` / `vehicle_id_changed` / `map_version_mismatch` / `fingerprint_split` |
| 処理・判定 | `step_fail` / `slow_step` / `weather_missing` / `no_sections` / `baseline_pending` / `blocked_reason` |
| ベースラインの本数 | `n_base_auto`（`bootstrap.n_base: auto` の導出の記録。σ̂・target・導出値は `baseline/n_base_auto.json`） |
| 構成変更の間接的な証人 | `regress_gap_band` |

**期間を通じた同一性**は初日の値を `identity_baseline.json` に凍結して毎日比べる。監視するのは
`area_map_version_id` / `autoware_version` / `catalog_id` / `environment_id` / `vehicle_id` の 5 つ。
**`firmware_release_id` は監視しない** —— 実測で日ごとに変わるので、入れると毎日課題が出て
本物の変化が埋もれる（記録はする）。

## 結果を読むときの注意 7 点

- **`σ̂ / c(N)` と `日次 σ̂` は別物。** 前者は**その日までの累積**母集団、後者は**その日だけ**。
  半年ぶんの実測で累積側は日内の 3 倍になる（9 月で 0.141% 対 0.051%）—— 増えるのは
  日間変動と摩耗ドリフトの蓄積で、**走行間の再現性（日次側）は半年を通じて
  0.050〜0.057% で安定している**。完了条件「点推定 ≤ c(N)」は窓を指定していないので、
  達成・未達を語るときは**どちらの窓か**を必ず添えること。
- **webauto の `environment_id` と `sfagg` の `environment_id` は全くの別物。** 前者は走行サイト
  （お台場・羽田など）、後者は LL2 の `degenerate_area`（トンネル内/外。Stage 1 の `env_all_zero`
  ゲート）。設定とコードでは前者を `webauto_environment_id` と明示的に書き分けている。
- **`observed_gates` を Phase B〜D と並べるときは同じ量ではない。** 実機のノードは NDT 安定性
  チェックを使っていないが、手元の replay は有効な状態で回していた。キャンペーンが記録するのは
  **実機のゲート**で、測りたいのは実機なのでこれ自体は正しい方向。
- **毎日の判定は多重検定になる。** 同じ母集団に毎日判定を当てると偽の `proposed` が出やすい。
  キャンペーンの結果としては「誤提案が何回出たか」を数えること。
- **段差は「隣接日の差」で見てはいけない。** 1 日ぶんのばらつき（日次 σ̂ 0.05%）が
  そのまま段差に見える。実際に「09-24 に +0.165% の段差」と誤読し、前後の窓で取り直したら
  +0.03〜0.05% ＝ ばらつきの範囲だった（[結果評価](../docs/localization/campaign/campaign_result_evaluation.md) §A）。
  **前後 3〜4 週間の窓で Welch 検定する**（`sf_wear_trend.py` がやる）。
- **段差が出たら「%」と「絶対量」のどちらが区間間で揃うかを見る。** これが原因の型を
  分ける唯一の識別子:

  | 揃うもの | 原因の型 | 理由 |
  |---|---|---|
  | **%** | **車輪側**（タイヤ実効半径・適用 SF） | 乗算なので区間長 $D$ に依らない |
  | **絶対量** | **場所固定**（工事・遮蔽・地図） | 端点オフセット $\Delta$ の効きは $\Delta/D$ |
  | $1/D$ 依存 | $\delta$（stamp オフセット） | 効きは $\Delta v/D$ |

  実測の 08-04 は % が 2% 以内で揃い、絶対量は 51% 違った → 車輪側。
  **区間長が全部同じだと原理的に判別できない**ので、長さの違う区間を混ぜておくこと。
- **`regress_gap` は共通モードの段差を検出しない。** 構成ドリフトの検出器だが、
  車輪側の乗算的な変化も地図の一様スケール変化も、弧長と回帰を同じだけ動かすので
  帯の中に留まる（08-04 の −0.24% でも動かなかった）。**日平均 $\bar{x}$ の時系列を
  必ず別途見ること**（`sf_wear_trend.py` の図 ①）。
- **`logs/<day>/day_meta.json` の `area_map_version_id` は「その日に使った版」ではない。**
  その日の log-file 検索が見た版で、落とさなかった走行のぶんも入る。
  **実際に使った版は `bags/<day>/<run>/run_meta.json`** にある。これを取り違えて
  「09-24 に地図版が変わった」と読んだが、使った 6 走行は全部同じ版だった。
