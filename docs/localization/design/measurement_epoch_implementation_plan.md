# 測定エポックの実装計画 — 車両側地図の内容ダイジェストと `epoch:` 宣言

> 2026-10-14 作成・同日実装・同日検証。**状態: S1〜S7 実装済み。クリーン再実行（bag 再ダウンロードなし）で検証済み。**
> 実施の結果と計画から変えた点は §6、クリーン再実行で見つけた既存バグ 3 件は §7。
> 対象は [技術レビュー用設計書 §6.4 測定エポック](技術レビュー用設計書_6_運用設計.md)（2026-09-18 決定）。
> 本書はその §6.4 を実装に落とすための計画で、**§6.4 の案を 3 点で修正している**
> —— グループ鍵に PCD の内容ダイジェストを足す（§S1〜S3）、`reason` に `maintenance` を足す（§S4）、
> 過去分は「未確認」のまま 1 群に残す（§S5）。

## 1. なぜやるか

Stage 3 の母集団は今 `(config_fingerprint, estimator)` だけで分かれている。この鍵は
**手元の LL2 ファイルのハッシュ**（`map_sha256`）は見ているが、**車両が NDT で実際に使った PCD 点群地図**を
見ていない。設計書 §6.4 が立てた「測定エポック」案（`policy.yaml` に `epoch:` を宣言し、
グループ鍵を 3 要素にする）は **未実装**のまま、運用はキャンペーン workspace を分けることで凌いできた
（[campaign_odaiba_post0817_j6_15.yaml](../../../track_speed_scale_factor/campaign_odaiba_post0817_j6_15.yaml)）。

その回避策では次が埋まらない。

1. **δ を触らない変更（地図差し替え・NDT・キャリブ・整備）では `config_fingerprint` が割れない。**
   post0817 で割れたのは δ を測り直した副作用であって、エポックの理由とは無関係である。
   FATAL 材料は `sections_geometry_sha256` / `map_sha256`(LL2) / `weights_sha256` / `section_ids` /
   `total_length_m` / `aggregation` / `environment` / `pose_source` の 8 つで
   （[sfagg/config.py:204](../../../track_speed_scale_factor/sfagg/config.py#L204)）、
   **§6.4 が挙げるエポックの理由はどれも材料に入っていない。**
2. **後から境界を引き直せない。** workspace 単位なので再ダウンロードが要るが、
   **車両の rosbag は後日消去される**ので、保持期間を過ぎたら物理的に不可能である。
3. **台帳が 2 ファイルに割れる。** 台帳は workspace 直下
   （[sfagg/campaign.py:397](../../../track_speed_scale_factor/sfagg/campaign.py#L397)）なので、
   append-only の履歴と `parent_ts` の連鎖がエポック境界で切れる。

一方、**ローカルに残る資産だけで再処理はできる**ことが分かった。`step_cleanup` が消すのは
`*.mcap` / `*.db3` だけで（[sf_campaign.py:1883](../../../track_speed_scale_factor/sf_campaign.py#L1883)）、
`bags/<day>/<run>/run_meta.json`・`passes.csv`・`trace.csv.gz` は残り、Stage 2 の入力は
`passes.csv` ＋ `sections.yaml` だけである（[sf_campaign.py:1336](../../../track_speed_scale_factor/sf_campaign.py#L1336)）。
→ **bag が消えても、エポックを引き直して Stage 2/3 をやり直すことはできる。**

本計画は、エポックを「キャンペーンを分ける」から「宣言 ＋ 内容ダイジェスト」へ移す。

## 2. 調査で確定した前提（2026-10-14）

| 事実 | 出どころ |
|---|---|
| 車両は `map_path:=/opt/autoware/maps`、`pointcloud_map_file:=pcd` で起動する | `~/pilot-auto.x2/ansible/playbooks/roles/x2_autoware/files/run.sh:15` |
| その地図は **FMS（Web.Auto）からダウンロードして `/opt/autoware/maps` に配置**される | `~/pilot-auto.x2/src/autoware/document/docs/reference-design/common/how-to-integration/adaptation-and-tuning/localization/ndt_scan_matcher-setup/index.ja.md:85` |
| ゆえに **車両に ssh せずとも `webauto map area-map pull <version_id>` で同じ内容が取れる**。キャンペーン側で模擬する必要は無い | 上記 2 行 ＋ `webauto map area-map --help`（`create` / `describe` / `list` / `pull` / `push`） |
| 走行ごとの `area_map_version_id` は `bags/<day>/<run>/run_meta.json` に永続する（**bag 削除後も残る**） | [sf_campaign.py:1131](../../../track_speed_scale_factor/sf_campaign.py#L1131) / [sfagg/wear.py:142](../../../track_speed_scale_factor/sfagg/wear.py#L142) |
| `describe` はチェックサムを返さない（`has_pcd_map` 等のフラグのみ）。内容を見るには `pull`（358 MB/版、実績 3〜4 週に 1 版） | 実行確認済み |
| PCD は 20 m 角・12,193 タイル。タイル割りは `pointcloud_map_metadata.yaml`、座標系は sections の `polyline`（local MGRS）と同一 | `~/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150/pointcloud_map_metadata.yaml`、[extract_sf_measurement_sections.py:899](../../../track_speed_scale_factor/extract_sf_measurement_sections.py#L899) |
| ツールに PCD を触るコードは現状ゼロ。[結果評価 §B](../campaign/campaign_result_evaluation.md) の実査は**再現手順が残っていない手作業** | `track_speed_scale_factor/` 内の `pcd` / `pointcloud_map` 参照 0 件 |
| NDT パラメータ・センサキャリブレーションを識別できる材料は**コード側に一切無い** | `--node-param` は速度スケール推定ノードのゲート閾値のみ、`--vehicle-param` は `speed_scale_factor` 1 値のみ |

## 3. 決定事項（2026-10-14、ユーザー）

- PCD ダイジェストは **`config_fingerprint` には入れず、グループ鍵に足す**。既存 1,230 走行の
  `run.json` とベースラインを無傷にし、レジストリ更新後も **Stage 3 だけ**回せばよい状態を保つ。
- ダイジェストの範囲は **測定区間の周辺タイルのみ**。`sections_geometry_sha256` が
  「自分の区間の幾何だけ」を fatal にしているのと同じ流儀で、遠方のタイル更新で母集団が割れない。
- エポックの `reason` に **`maintenance`**（整備・点検）を追加する。実際に踏んだ唯一の境界
  （[2026-08-04 の 3 ヶ月点検](../report/investigations/step_20260804_investigation.md)、−0.24%）が
  設計書 §6.4 の 4 値に無い。
- **過去半年分は「未確認」のまま**。バックフィルの `pull` はしない。

---

## S1. PCD ダイジェストの定義とレジストリ

### 新規 `track_speed_scale_factor/sfagg/mapdigest.py`

- `load_tile_index(metadata_path) -> ({tile_name: (x, y)}, (res_x, res_y))`
  `pointcloud_map_metadata.yaml` を読む（先頭 2 行が `x_resolution` / `y_resolution`、
  以降が `<tile>.pcd: [x, y]`）。
- `local_tiles(sections, index, res, margin_m=150.0) -> list[str]`
  `sfagg.sections.load_sections()` が返す各 Section の `polyline`（local x/y）の bbox を
  margin で膨らませ、`[x, x+res_x) × [y, y+res_y)` が交わるタイル名を昇順で返す。
- `digest_tiles(source, names=None) -> (sha256, n_tiles)`
  `source` は **zip でも展開済みディレクトリでも可**。各タイルを
  `"<name>|<uncompressed_size>|<crc32>"` に正規化し、名前昇順で改行連結した sha256。
  **CRC-32 を使うのは zip の central directory から解凍せずに取れるから**で、§B の実査と同じ定義。
  展開済みディレクトリからは `zlib.crc32` で同値を作る。
  `names=None` なら全タイル（＝ `pcd_all_sha256`）、与えれば局所版。
- `digest_of_map(map_dir_or_zip, sections) -> dict`
  `{pcd_local_sha256, pcd_all_sha256, metadata_sha256, n_tiles_local, n_tiles_all}`。
  **`metadata_sha256`（タイル割り）が変われば局所タイル集合の意味が変わる**ので、
  レジストリ突合時は `metadata_sha256` の一致も要求する。

### 新規 `track_speed_scale_factor/map_digests.yaml`（バージョン管理下）

```yaml
schema_version: 1
# area_map_version_id -> ダイジェスト。route に依らないグローバル表。
# 局所ダイジェストは sections_geometry_sha256 に紐づく（区間を切り直したら算出し直し）
versions:
  2231-20260708102310245150:
    pcd_all_sha256: "…"
    metadata_sha256: "…"
    local:
      <sections_geometry_sha256>: {pcd_local_sha256: "…", n_tiles: 318}
    source: webauto-pull        # webauto-pull | local-zip | local-dir
    computed_at: "2026-10-14T…"
    note: ""
```

### 新規 `track_speed_scale_factor/sf_map_digest.py`（CLI）

| サブコマンド | 役割 |
|---|---|
| `--pull <version_id> --project-id x2_dev` | `webauto map area-map pull` → ダイジェスト算出 → レジストリ追記 → 作業ディレクトリ削除 |
| `--from-dir <dir>` | 既に手元にある版から算出（`~/Downloads/maps_2231/` の 3 版。`pcd.zip` でも展開済み `pcd/` でも可） |
| `--sections <g1.yaml> <g2.yaml> [--margin 150]` | 局所タイル集合の決定（必須） |
| `--check <campaign_dir>` | そのキャンペーンに出てくる全 `area_map_version_id` の登録状況を一覧 |
| `--list` | レジストリの一覧 |

**レジストリへの追記は常に明示コマンド。日次処理は自動 `pull` しない**（未登録は検出して報告するだけ。S5）。

## S2. 走行ごとの車両メタを `run.json` に載せる

- `sf_aggregate_run.py` に `--run-meta-dir <bags>` を追加し（走行ごとに別ファイルなのでディレクトリで受ける）、`run.json` に新ブロック
  `vehicle_meta: {area_map_version_id, vehicle_id, autoware_version, firmware_release_id}` を書く。
  **`config_fingerprint` の材料には入れない**（fatal バケツを触らない＝既存 digest を動かさない）。
- [sf_campaign.py:1308](../../../track_speed_scale_factor/sf_campaign.py#L1308) `step_aggregate` が
  `bags/<day>/<run_id>/run_meta.json` を渡す。
- **既存 `run.json` には無い**ので、読み出し側はフォールバックする。
  `sfagg/decide.py` が `run.json.vehicle_meta` → 無ければ `bags/*/*/run_meta.json` から引く。
  [sfagg/wear.py:142](../../../track_speed_scale_factor/sfagg/wear.py#L142) `load_run_meta()` を
  `sfagg/runmeta.py` へ切り出して両者で共有する（`wear.py` 側は import に置き換え）。

## S3. グループ鍵を 4 要素にする

現状 [sfagg/config.py:969](../../../track_speed_scale_factor/sfagg/config.py#L969) の `group_key()` は
`"<digest>@<estimator>"` の文字列で、`split_group_key()` が `rpartition("@")` で戻している。
要素を増やすとこの形は壊れる。

- **`group_key(run) -> GroupKey`（NamedTuple: `fingerprint, estimator, pcd_digest, epoch_id`）に変える。**
  文字列化は `format_group_key()`、表示は既存 `describe_group_key()` に集約。
  `split_group_key()` は廃止し、呼び出し元（`config.py` の `explain_groups()` 内 4 箇所）を
  NamedTuple のフィールドアクセスに書き換える。**鍵の形式を触る箇所はこの 2 関数に閉じている。**
- `pcd_digest` の解決: `vehicle_meta.area_map_version_id` → `map_digests.yaml` の
  `local[<sections_geometry_sha256>].pcd_local_sha256`。未登録なら `"unknown"`。
- `epoch_id` の解決: S4 の `epoch_of()`。
- **後方互換**: 既存 `baseline/*.json` の `group_key` は 2 要素の文字列。
  文字列なら旧形式とみなし、`fingerprint` と `estimator` だけ比較する
  （`sfagg/decide.py` の `population_issues()` 内のベースライン一致検査）。
  **`baseline.json` の `group_key` は旧形式のままにし**、後ろ 2 軸は `pcd_digest` / `epoch_id` の
  別キーで凍結する（§6.2 の 4。4 要素にすると Phase C の凍結出力との R0 回帰が落ちる）。

## S4. `epoch:` の宣言

`policy.yaml`（`population:` と同じ階層、複数持てるリスト）:

```yaml
epochs:
  - id: E2
    started: 2026-08-17          # JST。走行日と突き合わせる
    reason: maintenance          # pcd_map|ndt_param|calibration|autoware_deploy|maintenance
    declared_by: masahiro.sakamoto
    note: 3 ヶ月点検（タイヤローテーションの可能性）。x̂ が 3 区間そろって −0.24%
```

- `sfagg/decide.py` に `EPOCH_REASONS` と `epoch_of(run_date, epochs) -> str`
  （`started <= run_date` を満たす最後の宣言の `id`。宣言が無ければ `"E0"`）。
- `sf_decide.py` の `load_policy()` で検証（`id` の重複、`started` の形式、`reason` の値域、時系列順）。
- 走行日は `sfagg/decide.py` の `run_date()` が既に `inputs.stage1_bags.start_ns` から引いている。
  **1 日の中で境界が割れるケース**（08-04 は日内で地図版が割れた実績がある）に備え、
  `started` に `YYYY-MM-DDTHH:MM` も許し、与えられたら走行開始時刻で突き合わせる。
- 新しい blocked 理由 `epoch_rebaselining`（新エポックで N / N_base / 別日が足りない間）。

## S5. 未登録版と「過去は未確認」の扱い

**`policy.yaml` に `population.pcd_digest: require | ignore`（既定 `require`）。**

- `require`: 判定群とベースラインの全走行が登録済みの版であることを要求。
  1 件でも `unknown` があれば `action=blocked, reason=pcd_digest_unknown`。
- `ignore`: `pcd_digest` をグループ鍵から外す（`"-"` 固定）。
  **半年キャンペーンと post0817 はこちらにする** —— 過去は未確認のままという決定どおり。
  policy に理由を書き、[結果評価 §B](../campaign/campaign_result_evaluation.md)（3 版を実査して
  PCD 全タイル同一）を引用する。
- 日次 `download` 段で未登録の `area_map_version_id` を見つけたら issue `map_version_unregistered`
  （警告どまり。止めるのは判定側）。`sf_campaign.py` の地図版チェックの隣に置く。

## S6. 台帳に `record_type=epoch` を足す

[sfagg/ledger.py](../../../track_speed_scale_factor/sfagg/ledger.py):

- `EPOCH_COLUMNS = ("epoch_id", "epoch_started", "epoch_reason", "declared_by", "epoch_note")`
  —— **`reason` は `DECISION_COLUMNS` に既存なので接頭辞が必須**。
- `COLUMNS` に和集合で連結、`EPOCH_REASONS` を定義、`append_epoch()` を追加
  （`record_type="epoch"` 固定、`reason` 値域検証、`epoch_id` の重複は冪等にスキップ
  —— `append_runs()` の `seen` パターンに倣う）。
- 読み側 `epochs()` を追加。`run_keys()` / `decisions()` は `record_type` で絞っているので無改修。
- `decision` 行にも `epoch_id` 列を載せる（`sf_decide.py` の `decision_row()`）。

**ヘッダ移行（最大の危険箇所）**: `_append()` は**ファイル新規時にしか `writeheader()` しない**。
列を増やすと既存 2,004 行の台帳でヘッダと行がズレる。

- `migrate_header(path)` を追加し、**`sf_decide.py --migrate-ledger` を明示したときだけ**
  旧ファイルを `sf_ledger.csv.bak.<ts>` に退避 → 新ヘッダで全行を書き直す。暗黙移行はしない。
- `_append()` の冒頭で既存ヘッダを読み、`COLUMNS` と違えば **exit 2 で移行を促す**（黙って壊さない）。
- `test_sfagg_ledger.py` の「追記後のバイト列が `before` で始まる」（V9c）は移行時は当然破れるので、
  移行は別テストにする（追記の append-only 性は従来どおり検証）。

## S7. ドキュメント

- [技術レビュー用設計書_6_運用設計.md](技術レビュー用設計書_6_運用設計.md) §6.4 を「未実装」から実装済みに書き換え。
  `reason` に `maintenance` を追加、グループ鍵を 4 要素に、`pcd_digest` の節を新設。
- [OPERATIONS.md](../../../track_speed_scale_factor/OPERATIONS.md) §「地図版をどう扱うか」の 3 択表に
  **4 つ目（内容ダイジェストで割る）**を足す。「版が上がっても PCD が変わったとは限らない」という
  既存の指摘が、ここで初めて機械的に扱えるようになる。
- [campaign_automation_plan.md](../campaign/campaign_automation_plan.md) の
  「PCD 地図の変更検知は未解決（今後の課題）」を更新。
- [wear_slope_temperature_confound.md](../report/investigations/wear_slope_temperature_confound.md) §7.4 の
  「母集団の切り方（設計書 §6.4 の未実装 `epoch:`）は別件」を現状に合わせる。
  併せて **§6.4 の「母集団」が分析用、§7.4 の「母集団」が判定用**と呼び分ける（読んで混同した箇所）。
- [README.md](../../../track_speed_scale_factor/README.md) /
  [campaign_example.yaml](../../../track_speed_scale_factor/campaign_example.yaml) の該当コメント。

---

## 4. 検証

1. **仕様の外部検算（これが最重要）**

   ```bash
   python3 sf_map_digest.py --from-zip ~/Downloads/maps_2231/0331 --all-only
   ```

   → §B が手作業で出した
   **`3deda972f8fe61bfe5b036d14483de9bbb717c986b36ceec3ed72a7d3ed6481b`** を再現すること。
   0803 / 0915 でも同値になること（§B の「3 版とも一致」を自動で再現）。
   **再現したら §B の手順を `sf_map_digest.py` の呼び出しに差し替えて文書化する**
   （現状は再現コマンドが存在しない）。これにより
   [§6.2 の地図 `20260416` / `20260514` の実査](../report/investigations/wear_slope_temperature_confound.md)も自動化される。

2. **FMS 配布＝車両上の地図、の裏取り（1 回だけ）**
   `webauto map area-map pull 2231-20260708102310245150` の `pointcloud_map_metadata.yaml` が、
   手元の `~/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150/` のものと
   sha256 一致すること。
   （手元の `pointcloud_map.pcd` は `sh/merge_pcd_maps.sh` でマージした派生物なのでタイル比較はできない。
   メタデータ一致で「同じタイル割り・同じ版」までを確認する。）

3. **既存母集団が割れないこと**
   `policy.yaml` に `population.pcd_digest: ignore` を書いた半年キャンペーンで `sf_decide.py` を回し、
   群が 1 つのまま・`x̄`・`σ̂`・`action` が改修前と**一致**すること（改修前の `--json` 出力と diff）。

4. **エポックが効くこと**
   post0817 の `policy.yaml` に `epochs:`（E2 / 2026-08-17 / `maintenance`）を宣言し、
   - 群が E2 だけになること
   - 台帳に `record_type=epoch` 行が 1 行だけ増え、2 回流しても増えないこと
   - `decision` 行に `epoch_id=E2` が載ること

5. **台帳移行**
   既存 2,004 行の台帳を `--migrate-ledger` で移行し、`Ledger.rows()` が 2,004 行を読めること、
   `decisions()` / `run_keys()` の結果が移行前と一致すること。移行せずに追記しようとしたら exit 2。

6. **回帰**
   `python3 -m pytest track_speed_scale_factor/test_sfagg_*.py` が通ること。
   特に `test_sfagg_decide.py`（`population_issues`）、`test_sfagg_ledger.py`、`test_sfagg_config_real.py`。

## 5. やらないこと

- **過去 10 版のバックフィル `pull`**（決定事項）。過去走行は `unknown` のまま、
  `pcd_digest: ignore` で 1 群に残す。
- **`FATAL_KEYS` の変更。** `map_sha256`（LL2）の warn 降格も**今回はやらない** ——
  降格すると既存全走行の `config_fingerprint` が動き、ベースラインを凍結し直すことになる。
  LL2 ハッシュは「手元のどの LL2 が区間を定義したか」を押さえており、区間幾何は
  `sections_geometry_sha256` が別途 fatal で持っているので、**残していても害は無い**。
  車両側の地図は S1〜S3 の `pcd_digest` が別経路で押さえる。
- **日次での自動 `pull`。** 未登録の検出までを自動化し、登録は明示コマンドにとどめる。
- **NDT パラメータ・センサキャリブレーションの観測。** コード側に材料が一切無いことを確認済みで、
  設計書どおり宣言（`reason: ndt_param` / `calibration`）で受ける。

---

## 6. 実施記録（2026-10-14）

### 6.1 入ったもの

| 場所 | 中身 |
|---|---|
| `sfagg/mapdigest.py`（新規） | ダイジェストの定義・zip/ディレクトリ読み・局所タイル・レジストリ |
| `sfagg/runmeta.py`（新規） | 走行ごとの車両メタ。`sfagg/wear.py` の `load_run_meta` をここに寄せた |
| `sf_map_digest.py`（新規） | `--pull` / `--from-dir` / `--check` / `--list` |
| `map_digests.yaml`（新規） | レジストリ。手元にあった 3 版を登録した |
| `sfagg/config.py` | `GroupKey`（4 要素）・`format_group_key` / `as_group_key` / `same_group_key` / `group_clusters` |
| `sfagg/decide.py` | `normalize_epochs` / `epoch_of` / `annotate_runs` / 未登録版の関所 / `epoch_rebaselining` |
| `sfagg/ledger.py` | `record_type=epoch`・`epoch_id`/`pcd_digest` 列・`migrate_header` と未移行の検出 |
| `sf_decide.py` | `epochs:` / `population.pcd_digest` の読み込み・`--migrate-ledger` |
| `sf_aggregate_run.py` / `sf_campaign.py` | `--run-meta-dir` で `run.json` に `vehicle_meta`、日次の `map_version_unregistered` |
| `test_sfagg_mapdigest.py`（新規） | 10 節の自己テスト |

### 6.2 計画から変えた点

1. **§B のダイジェスト定義を復元できた。** 計画では「仕様をゼロから書き起こす」としていたが、
   実データで候補を総当たりして**手作業の正規化を特定**した:

   ```
   unzip -v pcd.zip | tail -n +4 | head -n -2 | awk '{print $8,$1,$7}' | LC_ALL=C sort | sha256sum
   ```

   = タイル 1 枚を `"<名前> <非圧縮長> <CRC-32 を小文字 8 桁>"` にし、ソートして改行連結
   （**末尾にも改行**）した sha256。これで §B の `3deda972…` を 3 版とも再現する。

2. **局所ダイジェストの鍵は「群ごとの `geometry_sha256`」にした。** 当初は全群を 1 つの鍵に
   まとめる案だったが、判定は群ごとに別のベースラインで走るので、`run.json` の
   `sections_geometry_sha256` でそのまま引ける形が正しい。実測のタイル数は **g1 が 404、g2 が 223**（g1 は `sf_044` と `sf_102` の 2 区間が
   route 上の別の場所にあるぶん多い。全 12,193 タイルの 3.3% / 1.8%）。

3. **`group_clusters()` を足した。** 鍵の軸を増やすと、古い `baseline.json`（後ろ 2 軸を知らない）が
   exact 一致では別群になって**全部止まる**。「どちらかが `-` の軸は比較しない」で束ね直す層を
   入れ、`population_issues` はこちらを見る。

4. **`baseline.json` の `group_key` は旧形式（2 要素）のまま**にした。4 要素にすると
   Phase C 09-17 の凍結出力と突き合わせる R0 回帰が落ちる。後ろ 2 軸は
   `pcd_digest` / `epoch_id` として**別キー**で凍結する。

5. **`epochs.started` に時刻を許した。** 2026-08-04 は日内で地図版が割れた実績があるので、
   `YYYY-MM-DDTHH:MM` を取れないと切れない境界がある。

6. **台帳の移行は明示コマンドのみ**にし、未移行のまま追記しようとしたら `LedgerSchemaError` で
   止めるようにした（計画どおり。暗黙移行はしない）。

### 6.3 検証の結果

| # | 内容 | 結果 |
|---|---|---|
| 1 | §B のハッシュ再現 | **一致**。`pcd_all_sha256 = 3deda972…` が 0331 / 0803 / 0915 の 3 版とも。`pointcloud_map_metadata.yaml` の `447532c5…` も §B と一致 |
| 2 | FMS 配布＝車両上の地図の裏取り（`webauto map area-map pull`） | **未実施**（358 MB の取得が要る。`describe` ではチェックサムが返らないことは確認済み） |
| 3 | 既存母集団が割れないこと | **統計は 1 つも動かなかった**。保存済み `decide_2026-10-08.json` との差分は、10-13 に直した既知の棄却行バグと、同日に足された 2 キー（`x_column` / `temperature_correction`）だけ |
| 4 | エポックが効くこと | 半年キャンペーンに E2（08-17）を宣言すると **E0 × 114 / E2 × 76 に割れて exit 2**。09 月に絞ると判定が通り、台帳に `epoch` 行が 1 本、2 回流しても増えない。`decision` 行に `epoch_id=E2` |
| 5 | 台帳移行 | 2,003 行（decision 1,593 / run 410）が移行後も同数。未移行での追記は停止 |
| 6 | 回帰 | `test_sfagg_*.py` 全通過。`test_sfagg_config.py` の鍵まわりと `test_sfagg_wear.py` の読み込み経路を新 API に追随させた |

**`pcd_digest: require` の動作も実データで確認した** —— 09 月に絞った判定群で、
登録済みの `2231-20260915…` の 1 本だけが別群になり、未登録 26 本が
`pcd_digest_unknown` で止まる（版 `2231-20260818…` / `2231-20260925…`）。

### 6.4 残っていること

- **検証 2（FMS 配布＝車両の地図）の裏取り。** `pull` した `pointcloud_map_metadata.yaml` が
  手元の `~/autoware_map/…/2231-20260708102310245150/` のものと一致するかを 1 回だけ見る。
  これが通るまで、「版 ID から取り直したものが車両の地図と同じ」は**前提のまま**。
- 半年キャンペーンの残り 7 版は未登録（決定どおり）。`pcd_digest: ignore` で 1 群に残している。
- `odaiba_post0817_j6_15` の workspace は空（bags / runs が無い）ので、
  **そちらでの実地テストはできていない**。エポックの検証は半年キャンペーン上で行った。

---

## 7. クリーン再実行による検証（2026-10-14）

§6 の検証は Stage 3 を手で叩く形だったので、`sf_campaign.py` の日次パイプライン経由では
一度も通していなかった。半年キャンペーンの**複製**（135 MB）を作り、`aggregate` 以降を
全 191 日回した。**rosbag のダウンロードはゼロ**（`webauto` の呼び出し 0 回、mcap 0 本）。

bag が要るのは `download` と `extract` だけで、`aggregate` 以降は
`passes.csv` / `trace.csv.gz` / `run_meta.json` / `weather` だけで回る。
ただし `keep_bags: false` で mcap を消したキャンペーンでは、再開判定が
`*.mcap` の存在を見るので **`download` を含めると当日分を丸ごと取り直し**になる
（実測 ≒ 190 MB/日）。

### 7.1 結果

| # | 内容 | 結果 |
|---|---|---|
| A | Stage 2 の出力が動かないこと | **1,230 / 1,230 が完全一致**（`vehicle_meta` と `generated_at` / `elapsed_s` / `tool_version` を除く）。`config_fingerprint` も 1,230 / 1,230 一致。`vehicle_meta` は `area_map_version_id` が 1,230 本すべてに入った |
| B | 日次母集団 | `aggregate.outputs` の件数が原本と **191 日すべてで一致** |
| C | 判定が動かないこと | 同条件（主列）で保存済み `decide_2026-10-08.json` と突き合わせ、**統計の差分ゼロ**。差分 42 件はすべて 10-13 に直した棄却行バグと同日追加の 2 キー |
| D | ベースラインの新キー | `epoch_id` / `pcd_digest` / `map_versions` が入り、`x_hat_base` と `x_hat_runs` は原本と一致。エポック内で凍結すると **`epoch_id: E2`** になる |
| E | エポックの関所 | E2 ベースライン × E2 走行は通る。**E2 × E0 と E0 × E2 はどちらも exit 2** で拒否。台帳の `epoch` 行は 1 本で、2 回流しても増えない |

post0817 の workspace は空だが、`sf_sigma_run.py --baseline-runs` に 08-19〜08-24 の走行を
明示することで**同じ選抜を再現できた**（g1 N_base 9 / 3 日、g2 N_base 11 / 4 日、全部「乾」。
post0817 の yaml が書いている値と一致）。

### 7.2 クリーン再実行で見つけた既存バグ 3 件（いずれも今回の改修とは無関係）

**どれも「前方向に 1 回流す」だけでは出ない。** 済んだワークスペースで回し直して初めて出る。

1. **`step_aggregate` が走行ゼロの日にキャンペーン全体を飲む。**
   `extract` の記録が「無い」と「あるが 0 本（`status: skipped`、その日は走行なし）」を
   区別しておらず、後者で `outdir.glob("*.passes.csv")` に落ちていた。
   再実行では **04-01 が 1,230 件を取り、以降 63 日の `aggregate.outputs` が全部 0** になった。
   判定群を state から組む `_run_jsons()` がそれを読むので、**日次 σ̂ が全期間 σ̂ に化ける** ——
   コードのコメントが 2026-10-09 に踏んだと書いている症状そのもの。
   → フォールバックを **`run_id` の日付で絞る**形に変更（`MMDD_*.passes.csv`）。
   原本の state が実態と食い違う日（05-29 は「走行なし」なのに passes.csv が 10 本ある）も
   これで拾える。回帰テストは `test_sfagg_campaign.py` の「aggregate の日スコープ」。

2. **`sf_sigma_run.py` が凍結するベースラインの `pcd_digest` / `epoch_id` が必ず `-` になる。**
   `build_baseline()` を `annotate_runs()` を通さずに呼んでいた。`-` はワイルドカードなので、
   **どのエポック・どの地図のベースラインとも一致してしまい**、§6.4.4 が狙った事故防止が効かない。
   → `--policy` を足し、`sf_campaign.py` の `step_baseline` が渡すようにした
   （同じ段が既に `_temp_correction()` で policy から係数を読んでいる、その隣）。
   回帰テストは `test_sfagg_mapdigest.py` の「ベースライン凍結」。

3. **母集団が割れたときの終了コードが 1（＝ `proposed`）だった。**
   `raise SystemExit("エラー: …")` は Python では exit 1 になる。docstring は
   「2 = 入力が同じ母集団でない・設定が不正」と約束しているのに、**止まったのに
   「書き換えを提案した」と読まれる**。`sf_campaign.py` は「rc=1 は両義的」として
   出力ファイルの有無で回避していたが、CLI を直接叩く経路は守られていなかった。
   → `_main()` が文字列コードの `SystemExit` を 2 に直す。
   回帰テストは `test_sfagg_decide.py` の `[R10] 終了コードの規約`。

### 7.3 これでも未検証のまま

| 未検証 | 理由 |
|---|---|
| `_check_map_registry`（未登録地図版の日次検出） | `step_download` の中にあり、bag の再取得が要る |
| Stage 1（`extract`） | 同上。**ただし今回の改修で触っていない** |
| 「FMS 配布＝車両上の地図」の前提 | `webauto map area-map pull` が要る（358 MB。**bag ではなく地図**） |

### 7.4 図 — エポックを切ると何が変わるか

**いずれもクリーン再実行（複製 workspace）の出力で、運用の判断に使える値ではない。**
E2 のベースラインは検証のために凍結したもので、地図は `pcd_digest: ignore`
（10 版のうち 7 版が未登録）のまま。

#### 半年を 1 母集団にした場合（現状）

![半年母集団の走行別 x̂](../figures/measurement_epoch_runs_halfyear.png)

[`measurement_epoch_runs_halfyear.png`](../figures/measurement_epoch_runs_halfyear.png)

**2026-08-04 の段差がそのまま母集団に入っている。** 帯（$\hat{x}_{base} \pm k\sigma_{eff}$）の
上と下に走行が二分され、$\bar{x}_{cur}$（破線）は帯の下端付近に落ちる。

![半年母集団の σ̂](../figures/measurement_epoch_sigma_halfyear.png)

[`measurement_epoch_sigma_halfyear.png`](../figures/measurement_epoch_sigma_halfyear.png)

$\hat\sigma$ は g1 0.1431% / g2 0.1519% で、**許容上限 $c(N)$（0.0586 / 0.0648%）どころか
到達限界 $c(\infty)$ の外**にある。走行を足しても解決しないので、恒久的に `blocked`。

#### E2（2026-08-17〜、`reason: maintenance`）を宣言した場合

![E2 の走行別 x̂](../figures/measurement_epoch_runs_e2.png)

[`measurement_epoch_runs_e2.png`](../figures/measurement_epoch_runs_e2.png)

段差が母集団から外れ、走行が帯の周りに収まる。

![E2 の σ̂](../figures/measurement_epoch_sigma_e2.png)

[`measurement_epoch_sigma_e2.png`](../figures/measurement_epoch_sigma_e2.png)

| 群 | N（日数） | $\hat\sigma$ | $c(N)$ | 点推定 | $\Delta$ | action |
|---|---|---|---|---|---|---|
| g1 | 67（18） | **0.0552%** | 0.0563% | ✅ | −0.0133% | **`none`** |
| g2 | 93（17） | **0.0602%** | 0.0627% | ✅ | −0.0541% | `proposed` |
| 合流 | — | — | — | — | −0.0341% | **`none`** |

![E2 の Δ とデッドバンド](../figures/measurement_epoch_delta_e2.png)

[`measurement_epoch_delta_e2.png`](../figures/measurement_epoch_delta_e2.png)

**$\hat\sigma$ が 0.143% → 0.055% に落ち、完了条件（点推定 ≤ $c(N)$）を満たして判定が通る。**
半年母集団が恒久 `blocked` だったのは 08-04 の段差と摩耗ドリフトが $\hat\sigma$ に
入っていたためで、エポックで切るとそれが外れる —— §6.4 が狙っていた効果が実データで出た。

> **g2 が `proposed` で g1 が `none`** なのは、合流の門番（計画 §2.6）を通った上で
> 逆分散加重した合流が `none` になるため。片群だけの $\Delta$ は場所・当日条件側の量と
> 読むのが設計の立場で、ここでもそのとおりに振る舞っている。

#### 回帰の確認

同条件（主列）で再生成した 4 図を、本番が 2026-10-09 に出した図と**ピクセル比較**した
（`fig1_runs` / `fig2_sections` / `fig3_sigma` / `fig4_delta`）。
**4 図とも最大差 0 の完全一致。** 数値だけでなく描画結果まで動いていない。
