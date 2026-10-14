# 車速スケールファクタ（SF）検討資料 インデックス

`autoware_speed_scale_estimator`（オンライン車速SF推定）に関する検討資料。
**時系列で 2 つの取り組み**に分かれる。

> **パスの表記** — 資料中の `src/...` で始まるコード参照は Autoware ワークスペース（`~/autoware`）起点のパス。
> それ以外の相対リンク・`track_speed_scale_factor/` などは本リポジトリ起点。
> 解析ツール本体は本リポジトリの [`track_speed_scale_factor/`](../../track_speed_scale_factor/README.md)（固定区間での SF 測定・判定）と [`analyze_speed_scale_place_dependency/`](../../analyze_speed_scale_place_dependency/README.md)（場所依存性の可視化・定量化）。2026-10-07 に旧 `speed_scale_place_dependency/` から改名・分割した。

| フォルダ | 取り組み | 時期 |
|---|---|---|
| [`report/`](report/) | Initiative 報告資料の作成までの検討 | 〜 2026-09-02 |
| [`sigma_run/`](sigma_run/) | 報告で残った TODO（σ_run 実測）に向けた取り組み | 2026-09-04 〜 |
| [`phase_A/`](phase_A/) | σ_eff 目標達成の**実行フェーズ**（観測量の昇格。**Phase A 実施済**） | 2026-09-11 〜 |
| [`phase_B/`](phase_B/) | 同・**Phase B**（走行を積んで CI 上限で示す。**07-27 / 07-28 の 2 日分を処理し、目的未達で打ち切り**） | 2026-09-14 〜 2026-09-15 |
| [`phase_C/`](phase_C/) | 同・**Phase C**（日をまたいだ $\sigma_{vehicle}$。**07-30 / 07-21 を処理し、SW のステップは可逆と確定。Phase D には進まず、07-21 NE の再調査（C-ex）を実施**） | 2026-09-15 〜 |
| [`phase_D/`](phase_D/) | 同・**Phase D**（判定機構の実装と運用移行。**#9〜#12 実装済、V6 / V8 / V9〜V11 合格。実機への適用は未実施**） | 2026-09-17 〜 |
| [`campaign/`](campaign/) | 数カ月分の rosbag を日次で自動処理するキャンペーン（実車での自動起動を見据えた動作検証と課題出し）。**半年分 191 日を完走（2026-10-09）。結果評価を実施中** | 2026-10-07 〜 |
| [`tools/`](tools/) | 解析スクリプト・PlotJuggler レイアウト | — |
| [`figures/`](figures/) | 報告資料・検討資料で使う図 | — |

---

## phase_A/ — 観測量の昇格（実行フェーズ）

[σ_eff 目標達成への道筋](sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) §4 の Phase A を実行するトラック。

| 資料 | 内容 |
|---|---|
| [**Phase A 実施記録**](phase_A/phase_a_execution_record.md) | **実施済（2026-09-11）。** σ_run SW 0.0713 → 0.0266% / NE 0.0305 → 0.0241%、σ_eff 0.0148 / 0.0134% で目標 0.02% の下。検証結果・運用への申し送り・テストの現状 |
| [Phase A 実行計画](phase_A/phase_a_observable_promotion_plan.md) | 着手前の設計判断の記録。`regress_arc` + δ 補正を本番パイプラインの観測量に昇格させる計画。作業ステップ・検証計画・影響範囲 |

---

## phase_B/ — 目標達成を統計的に示す（実行フェーズ）

[σ_eff 目標達成への道筋](sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) §4 の Phase B を実行するトラック。

> **2026-09-15: Phase B は「走行を積んで CI 上限で示す」目的を達成できずに終了した。** 到達できない理由を定量化して Phase C に渡す形になっている（実施記録 §0 / §8 / §13）。

| 資料 | 内容 |
|---|---|
| [**Phase B 実行計画**](phase_B/phase_b_execution_plan.md) | **計画（2026-09-14）。** 既存 7 本をベースライン（N_base=7）に凍結し、σ̂_run をベースライン群とプールして推定、新規走行を各方向 9〜12 本・3 日以上に分散して積む。必要 N の試算、走行不要の先行ツール作業（Step 0）、取得設計、検証計画 |
| [**Phase B 実施記録**](phase_B/phase_b_execution_record.md) | **07-27 / 07-28 の 2 日分（2026-09-14 / 09-15 処理）。走行を積むフェーズはここで打ち切り。** 判定群 SW 10 / NE 14 本で $F$ 比が両群とも臨界超過（日間変動）。**日効果を分離すると日内 σ_run は両群とも約 0.040%** で、Phase A の 0.0266 / 0.0241% は単一日の下振れだった。SW は日間 σ_vehicle 0.0674% が到達限界 c(∞) を越え、走行では目標に届かない。日効果は δ・推定量・走り方では説明できず、SW と NE で 3 倍違う非対称が未解明 → Phase C |

---

## phase_C/ — 日効果の機構を切り分ける（実行フェーズ）

[σ_eff 目標達成への道筋](sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) §4 の Phase C を実行するトラック。Phase B が定量化した日効果を受け取る。**2026-09-17 に終了し、[`phase_D/`](phase_D/) に引き継いだ。** 現在地と Phase D への申し送りは [実施記録 §16](phase_C/phase_c_execution_record.md)（完了条件は点推定で両群とも満たしたが NE の F は境界、Δ に −0.02〜−0.03% の偏り、照会 1 件は回答待ち）。

| 資料 | 内容 |
|---|---|
| [**Phase C 中間整理**](phase_C/phase_c_interim_findings.md) | **2026-09-15。走行データの追加なしに判明したことの整理。フェーズの現在地はここを読む。** **Phase C の当初の問い（日をまたいだ $\sigma_{vehicle}$）は「実質ゼロ」で決着**し、ロードマップ §7 リスク #4（唯一「目標に届かない」に転びうる項）は**好転して閉じた**。**→ 09-17 撤回: 乾き 5 日で 0.02〜0.03%、分散として受け入れ（実施記録 §15）。**代わりに**場所側の日間ドリフト（SW −0.094%、機構未同定）**と**路面含水 −0.093%**の 2 項目が出た。Phase B §8.4 の気温分析の訂正、機構候補 4 つの全滅、ロードマップへの反映 |
| [**Phase C 実行計画**](phase_C/phase_c_execution_plan.md) | **計画（2026-09-15）。** 走行不要の先行分析で構造が変わった: **車速依存を棄却**（§2.1、Phase B の候補 4 つが全滅）、**毎時気象データ**で **Phase B §8.4 の気温分析が日代表値の誤りと判明**（§2.2）、**降雨の効果 −0.093%（3.6σ）を新規に分離**（§2.3）。乾いた走行だけなら **NE の日効果は消え**、**SW にだけ −0.094% のステップ**が残る。**路面ウェットの除外ルール**を制定（§2.4）。**07-29 は測定区間を通らないことが実測で確定し中止**（§0.4）。→ **07-30**（ステップの後・32.7 ℃・乾きで、**可逆／不可逆を 3.9〜5.4σ で判定**、§1）→ **07-21**（**$N_{base}$ を 7 → 14 に上げて必要 N を半減**、SW 40 → 18、§0.6）の順で取得 |
| [**Phase C 実施記録**](phase_C/phase_c_execution_record.md) | **07-30 / 07-21 取得分（2026-09-15 / 09-16 処理）。** SW の −0.094% は**離散ステップで可逆**（07-28 −5.8σ、07-30 −0.5σ）。δ は 54 ms を越えず（47.9 / 46.3 ms）。**「NE に日効果なし」を撤回**（07-21 の NE が +0.048%）。σ_eff 目標は未達のまま。§10.1 の $N_{base}$ 引き上げと `0721_151355` の除外は**実施しないと決定** → C-ex。**09-17: B8b 2.5 m（§13）、完了条件を点推定に改め両群とも満たす（§14）、計画 §0.2 と Phase B §7 の「NE 日効果なし」を訂正（§15）** |
| [**Phase C-ex 07-21 NE 再調査**](phase_C/phase_c_ex_ne0721_investigation.md) | **2026-09-16。走行を足さずに 07-21 NE の浮きを分解した。** `0721_151355` の +0.19% は **δ 補正の端点式が V 字速度プロファイルで 0.06% 過小補正**していたぶんと横位置 0.03% を引くと 2.6σ で、除外しない。**乾いた走行に限ると NE `sf_101` の x̂ は横位置と 5 日すべて正相関（+0.134 %/m、4.1σ）**で、実施記録 §4.2 の棄却は雨中 3 本が作っていた。`151355` を除き横位置を揃えると 07-21 は 07-23 比 +0.020% ± 0.018%。**§11: δ 補正を回帰勾配ベース（`delta_model: regress_slope`）に改め、70 本を再処理・ベースライン再生成。** 動いたのは `151355` −0.069% と SW `0728_110201` +0.029% の 2 本だけで P2 判定は不変。σ̂_run は SW 0.0582 → 0.0563% / NE 0.0605 → 0.0526%、完了条件は依然 ❌ |

---

## phase_D/ — 判定機構の実装と運用移行（実行フェーズ）

[σ_eff 目標達成への道筋](sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) §4 の Phase D を実行するトラック。Phase C の申し送り（実施記録 §16.2）を受け取る。**σ_eff を良くするフェーズではない** —— $\hat\sigma_{run}$ は 0.044%、デッドバンドは 0.047〜0.048% のままで、作るのは「同じ手続きで毎回判定でき、履歴が残り、書き換えが人手レビューを通る」機構（設計書 Stage 3 / 実装 #9〜#12）。

| 資料 | 内容 |
|---|---|
| [**Phase D 実施記録**](phase_D/phase_d_execution_record.md) | **Step 0〜4（2026-09-17）。#9〜#12 を実装。** 統計層を `sfagg/decide.py` に一本化（移設前の出力と**完全一致**）→ 台帳 + `sf_decide.py`（判定）→ 提案 patch と `--apply`（行単位置換・`.bak`・二重補正の併記）→ レポート（Markdown + 単体で開ける HTML + 4 図）→ 運用手順書と **V6 / V8 を実データで合格**。初回判定は **SW Δ −0.0459%（デッドバンドの 0.96 倍）/ NE −0.0002% / 合流 −0.0225%、`action=none`**（実機には触れていない）。設計から変えた点 2 件（`applied_ts` は追記、patch のヘッダは相対パス）、レポートで見えた所見 1 件（SW の Δ はほぼ `sf_102` 由来）|
| [**Phase D 実行計画**](phase_D/phase_d_execution_plan.md) | **計画（2026-09-17）。** 着手条件の確認（概要設計書 §7.2 の「$\hat{x}_{base}$ の有効期限」は Phase C で「設計しない」と決着）、実装前の手計算（SW は $\Delta$ = −0.0459% でデッドバンドの **0.96 倍**、うち −0.02〜−0.03% はベースラインが 07-23 単日であることの偏り）、設計判断 8 件、作業ステップ #9〜#12（3.3 人日）、検証計画 V6 / V8 / V9〜V11。**設計にも Phase A〜C にも無かった「SW と NE の 2 群をどう 1 つの書き換えにまとめるか」をここで決めた（§2.6: 差の検定で門番して逆分散加重）** |

---

## campaign/ — 数カ月分を日次で自動処理する

実車で自動起動させる運用を見据えた動作検証と課題出し。**作る話と読む話の 2 本**に分かれる。

| 資料 | 内容 |
|---|---|
| [**キャンペーン計画**](campaign/campaign_automation_plan.md) | `sf_campaign.py` の設計と実装・実データ調査・残っている課題。P1〜P5 の改修、生 bag からの Stage 1、bbox 絞り込み、$N_{base}$ の自動導出、**3 日 → 半年（191 日 / 616 走行 / 88 TiB）の実走記録**と、そこで見つけた欠陥 13 件 |
| [**結果評価**](campaign/campaign_result_evaluation.md) | **2026-10-09。半年分の結果を読む。「タイヤ摩耗を追跡できるか」への回答。** 本物の離散ステップは **08-04 の 1 回（−0.23%）**だけで、**地図（PCD 12,193 タイル）は半年間 1 バイトも変わっていない**ことを実査で確定。NDT の劣化は段差の 1 割しか説明しない。**3 区間で「%」が揃い「絶対量」が揃わない**ことから車輪側の乗算的変化と同定。日内ドリフトの主因は経過時間（+0.009%/h）。判定の母集団バグ 1 件。残る作業とその検証条件 |
| [**経時トレンド（生成物）**](campaign/wear_trend_20261014.md) | **2026-10-14 生成。`sf_wear_trend.py` の出力そのもの**（手で編集しない）。通過 620 件 / 測定日 52、列 `x_hat_regress_arc`・P2 合格・路面 `default`。08-04 の段差（−0.24%、識別は車輪側）、距離軸の摩耗の傾き、日内ドリフト、βT の実測と `policy.yaml` の凍結値の突合、路面で外した 11 日の内訳、図 8 枚 |

---

## report/

---

## report/ — 報告資料作成までの資料

### 報告資料本体

| 資料 | 位置づけ |
|---|---|
| [報告資料 本編・新構成](report/オンライン車速SF推定_報告資料_本編_新構成.md) | **最新版**（2026-09-02 15:31）。§0 サマリを①〜⑤結論／⑥今後／⑦代替案の3ブロックに再編。§7 まで記載 |
| [報告資料 本編・結論章立て版](report/オンライン車速SF推定_報告資料_本編_結論章立て版.md) | 章立てをサマリ項目に 1 対 1 対応させた版 |
| [報告資料 本編](report/オンライン車速SF推定_報告資料_本編.md) | 初版（STEP1／STEP2 の別で節を並べた版） |
| [報告資料 詳細補足](report/オンライン車速SF推定_報告資料_詳細補足.md) | 本編各節の根拠・導出・実測値（質疑応答用） |
| [検討結果まとめ](report/オンライン車速SF推定検討結果まとめ.md) | 報告資料の前身。Step2 一次結論と論点整理 |

### report/investigations/ — 報告の根拠となった個別調査

| 資料 | 内容 |
|---|---|
| [リアルタイム SF 利用の検討](report/investigations/speed_scale_estimator_realtime_sf_feasibility.md) | 推定 SF を位置推定にリアルタイム反映する効果の検討（結論: ほぼ無い） |
| [場所依存性の測定](report/investigations/speed_scale_estimator_place_dependency_measurement.md) | 実走 2 本による SF の場所固定性の定量化（ICC 評価） |
| [タイヤ起因ドリフト補正方針](report/investigations/speed_scale_estimator_tire_drift_correction_policy.md) | `v_wheel` 窓合わせ修正と、日次・週次補正の要否判断。**結論は走行間 σ の実測に依存する**として §2.6 を保留していた |
| [**摩耗追跡の成立条件**](report/investigations/wear_tracking_feasibility.md) | **2026-10-09。上の保留を閉じる。** 走行間 σ は実測 **0.050〜0.057%**（想定 0.1% の半分）で「月次補正は合理的」が成立。$\varepsilon_{map}$ は同一地図版の間は差分で消えることを実証し、代わりに**整備イベント（半年に 1 回・−0.24%）**という床が出た。公称摩耗の検出には **1,000〜1,500 km（2 か月）** |
| [**摩耗の傾きと季節気温の交絡**](report/investigations/wear_slope_temperature_confound.md) | **2026-10-09。図② 左部が下がらない理由。** 主因は季節気温で βT ≈ **+0.1 %/10K**。これを入れると前半・後半の摩耗率は公称 −0.05 と整合し、**「段差前は摩耗ゼロ（6σ 棄却）」と「08-04 の regime 変化」は撤回**。**補正前後を並べた図あり**（§4.1）。窓長掃引で **βT は車輪側と確定**（日射・路面温度は否定）、機構は**「冷間内圧を季節で動かない温度の場所で合わせている」**で定量的に説明がつく。**判定系に気温補正を実装**（2026-10-13、`policy.yaml` の `population.temperature_correction`）。段差後に絞ると σ̂ 0.0656%→0.0528% で完了条件が ❌→✅ に変わる。`sf_102` の逆符号は 05-28 の場所固有の段差。**既存文書・ツールには未反映** |
| [道路勾配の取り扱い](report/investigations/speed_scale_estimator_road_gradient_review.md) | 勾配が推定器に与える影響の調査と車体前後軸への射影対応 |
| [トンネル縦方向 6 m ズレ調査](report/investigations/odaiba_tunnel_6m_longitudinal_error.md) | Step1 側で判明した DR 走行時の縦位置ズレと地図歪み仮説 |
| [SF 要因別検証サマリ](report/investigations/sf_factors_summary.md) | 下記 4 要因の統合検証表とアルゴリズム設計方針 |
| ├ [空気圧変動](report/investigations/tire_pressure_sf_validation.md) | ±5% の空気圧変動 → SF ±0.05% 相当 |
| ├ [気温変動・タイヤ発熱](report/investigations/temperature_sf_validation.md) | 10℃ 変化 → ±0.03〜0.04%、走行初期の発熱 +0.10% |
| ├ [タイヤ摩耗](report/investigations/wear_sf_validation.md) | -0.05%/1,000km、全寿命で -1.5〜-2.0%（支配要因） |
| └ [積載重量](report/investigations/payload_sf_validation.md) | 定員規模別の満載時 SF 影響（小型 -0.05% 〜 大型 -0.40%） |

---

## sigma_run/ — σ_run 測定に向けた取り組み

報告資料 §6 の TODO#1（σ_run 実測）／TODO#2（オフライン集計の仕組み化）以降。

| 資料 | 内容 |
|---|---|
| [**σ_eff 目標達成への道筋**](sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) | **検討全体の統合**。目標 σ_eff ≤ 0.02% の現在地・残るレバー・フェーズ分けと、必要走行数 N の試算 |
| [σ_run 測定手順書](sigma_run/speed_scale_estimator_sigma_run_procedure.md) | TODO#1 / S2-1。走行を積んで σ_run を実測するまでの手順 |
| [測定区間の抽出](sigma_run/speed_scale_estimator_measurement_section_extraction.md) | TODO#2 前段。LL2 地図から SF 測定区間を自動抽出する判断指標とツール設計 |
| [オフライン集計・判定ツール設計](sigma_run/speed_scale_estimator_offline_aggregation.md) | TODO#2 / S2-5。固定区間での差分集計ツールの設計と実装状況 |

### sigma_run/verify_speed_scale_estimator/ — 実施記録

| 資料 | 内容 |
|---|---|
| [σ_run 測定の実施記録](sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md) | odaiba_shinagawa / 2026-07-23 の 16 走行。時系列ログ（撤回した解釈も含む） |
| [σ_run の中身と改善余地](sigma_run/verify_speed_scale_estimator/sigma_run_composition_and_improvement.md) | 「σ_run はまともに求められているのか」の分解と改善レバー |
| [並行車線の扱い（A8 / B8b）](sigma_run/verify_speed_scale_estimator/speed_scale_estimator_parallel_lane_handling.md) | 測定区間における並行車線の扱いの**現行結論** |

> 解析ツール本体は本リポジトリの `track_speed_scale_factor/`。
