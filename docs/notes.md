# TUM Freiburg1 實驗筆記

## exp1：舊 Python / wall-time feed

| 實驗 | 設定                              | 80 秒結果                                     | 主要警告                                          | 判讀                                              |
| ---- | --------------------------------- | --------------------------------------------- | ------------------------------------------------- | ------------------------------------------------- |
| `R1` | `default`                         | 可建圖，最後到 `rtabmap (21)`、`local map=20` | `Did not receive data since 5 seconds` 共 `34` 次 | ROS2 pipeline 能跑，但資料流明顯不平順            |
| `R2` | `FeatureType 1 + MaxFeatures 600` | 可建圖，最後到 `rtabmap (22)`、`local map=21` | `Did not receive data since 5 seconds` 共 `34` 次 | 沒有比 `R1` 更穩，odometry quality 也沒有明顯更好 |

## exp2：新 C++ replay feed + `/clock` + inspector

前提修正註記：

- 本節原始實驗是在舊 TF 幾何設定下完成；當時使用的 optical frame 幾何語意後來證實不正確。
- 因此本節結果應解讀為「舊 TF 設定下的相對比較」，主要用來定位 feed / sync 問題與 profile 的相對差異，而不是幾何語意已修正後的最終排名。

| 實驗 | 設定                              | 80 秒結果                                     | feed / 同步觀察                                                                                                                        | 判讀                                                           |
| ---- | --------------------------------- | --------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------- |
| `R1` | `default`                         | 可建圖，最後到 `rtabmap (21)`、`local map=20` | 沒有 `Did not receive data since 5 seconds`，沒有 `Detected jump back in time`；inspector 顯示 `stall=0`，`stamp diff max` 約 `0.041s` | 舊問題主要來自 feed 路徑；修 feed 後，ROS2 pipeline 可穩定跑通 |
| `R2` | `FeatureType 1 + MaxFeatures 600` | 可建圖，最後到 `rtabmap (20)`、`local map=20` | 同樣沒有 `Did not receive data since 5 seconds` 與 clock 回跳；但 `rgb` burst 較多，且曾出現 `update time=3.235604s`                   | 在新版 feed 下沒有優於 `R1`，目前 `default` 反而更像 ROS2 基線 |

### exp2 原始結論

- `exp1` 和 `exp2` 對照後，可確認主要改善來自 feed 路徑，而不是 RTAB-Map 主體本身。
- 在舊 TF 設定下，`xyz` 上 `default` 與 `FeatureType 1 + MaxFeatures 600` 沒有拉開穩定差距。
- 因此 `exp2` 的核心價值仍是確認 C++ replay feed、`/clock`、同步與 QoS 這條 ROS2 路徑已能穩定跑通。

### exp2 TF fix revisit

- TF fix 明確修正了點雲 / 座標方向，而且沒有讓 `xyz` 上的 ROS2 pipeline 退步。
- `R1` 仍可穩定跑通，結果約為 `rtabmap (21)`、`local map=21`。
- `R2` 反而略有改善，這次到 `rtabmap (23)`、`local map=21`，`Registration failed` 也比舊版少。
- 因此 `exp2` 在修正後仍支持「feed 問題已被定位並修正」這個結論，但 `default` 與 `R2` 的相對優劣不應再視為固定不變的 definitive ranking。

## exp3：`freiburg1_desk` + 新 C++ replay feed + `/clock` + inspector

前提修正註記：

- 本節原始實驗同樣是在舊 TF 幾何設定下完成；後續已確認當時 optical frame 的幾何語意不正確。
- 因此本節保留作為「舊 TF 設定下」的歷史觀察，重點仍是 `desk` 序列相較 `xyz` 更容易失鎖，以及 profile 之間的相對差異；不應直接當成 TF 修正後的最終排名。

| 實驗 | 設定                              | replay 結果                             | feed / 同步觀察                                                                                                                                | 判讀                                                                                                     |
| ---- | --------------------------------- | --------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------- |
| `R1` | `default`                         | 只到 `rtabmap (4)`、`local map=4`       | 有 `Did not receive data since 5 seconds` 共 `3` 次；沒有 `Detected jump back in time`；`stall=0`，`stamp diff max` 約 `0.039s`                | `desk` 上 `default` 很快退化，後段大量 `Registration failed` 與 `no odometry`，沒有延續 exp2 的穩定表現  |
| `R2` | `FeatureType 1 + MaxFeatures 600` | 可推進到 `rtabmap (12)`、`local map=12` | 沒有 `Did not receive data since 5 seconds`；沒有 `Detected jump back in time`；`stall=0`，`stamp diff max` 約 `0.039s`；`rgb` burst 增到 `27` | 在 `desk` 序列上，`R2` 明顯優於 `R1`；雖然仍有不少 `Registration failed`，但至少沒有像 `R1` 那樣快速崩掉 |

### exp3 補充觀察

- `R1` 出現 `RGB-D SLAM mode is enabled, memory is incremental but no odometry is provided` 共 `7` 次
- `R2` 也有同類訊息，但降到 `5` 次，且 map 能持續推進到 `12`
- `R2` 曾出現一次 `Lookup would require extrapolation into the past`
- `R2` 曾出現一次明顯慢更新：`update time=3.434436s`

### exp3 原始結論

- 在舊 TF 設定下，`desk` 比 `xyz` 更容易觸發 front-end 退化與 `no odometry`。
- 同一批條件下，`R2` 相對比 `R1` 更能撐住 `desk`，但仍然不是穩定無警告的配置。
- 因此 `exp3` 的主要價值是確認序列難度差異，以及 `desk` 上失鎖模式和同步問題已不再只是 feed 本身。

### exp3 TF fix revisit

- TF fix 雖然修正了點雲 / 座標方向，但沒有在 `desk` 上帶來一致性的穩定提升。
- `R1` 這次只到 `rtabmap (1)`、`local map=1`；`R2` 這次到 `rtabmap (7)`、`local map=7`，都比原始 `exp3` 更差。
- 這代表 `desk` 上的 front-end 失鎖問題仍然存在，而且結果對 profile 與 run-to-run 波動都很敏感。
- 因此原本「`R2` 明顯優於 `R1`」這句話只適合解讀為舊 TF 設定下的相對觀察，不應直接延伸成修正後的最終結論。

## exp4：`freiburg1_desk` + F2M local map tuning

前提修正註記：

- 本節原始 tuning 結果也是在舊 TF 幾何設定下取得。
- 因此這些數據仍保留其歷史價值，特別是用來排除某些 F2M tuning 路線；但它們應被理解為舊 TF 條件下的相對比較，而不是幾何語意已修正後的 definitive ranking。

設計重點：

- `desk` 比 `xyz` 更長、覆蓋範圍更大，也有多次 loop closures，所以這輪不再繼續追 `MinDepth`、`CorType`、`Odom/Strategy` 或新的 `Vis/*` 變體
- 保留目前在 `desk` 上最能工作的 `FeatureType 1 + MaxFeatures 600` 當基線，改測 `OdomF2M/MaxSize` 與 `OdomF2M/MaxNewFeatures`
- 觀察指標固定為：`rtabmap (n)` 最大值、`quality=0` 連續段、`Image 0 is ignored!` 次數，以及 `Registration failed` 後是否容易 recover

| 實驗 | 設定                                                                                  | replay 結果                       | 補充觀察                                                                                                                                                                                                  | 判讀                                                                                                  |
| ---- | ------------------------------------------------------------------------------------- | --------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------- |
| `R2` | `FeatureType 1 + MaxFeatures 600`                                                     | 到 `rtabmap (12)`、`local map=12` | `quality=0` 只出現 `1` 次；`Registration failed` 共 `6` 次，且 `6` 次都可用 `Trial with no guess succeeded!` recover；`Image 0 is ignored!` 為 `0`；仍有 `Did not receive data since 5 seconds` 共 `3` 次 | 仍是 `desk` 上最穩的設定；雖然不是完全無警告，但沒有長段掉成 `quality=0`                              |
| `R3` | `FeatureType 1 + MaxFeatures 600 + OdomF2M/MaxSize 4000`                              | 到 `rtabmap (12)`、`local map=12` | `quality=0` 共 `48` 次，最長連續 `46` 次；`Image 0 is ignored!` 共 `5` 次；`Registration failed` 共 `66` 次，但仍有 `14` 次可 recover                                                                     | 單加 `MaxSize 4000` 沒有讓 `desk` 更穩，反而明顯拉長失鎖區段；雖然最後也到 `12`，但過程比 `R2` 差很多 |
| `R4` | `FeatureType 1 + MaxFeatures 600 + OdomF2M/MaxSize 4000 + OdomF2M/MaxNewFeatures 600` | 只到 `rtabmap (6)`、`local map=6` | `quality=0` 共 `140` 次，最長連續 `140` 次；`Image 0 is ignored!` 共 `10` 次；`Registration failed` 共 `141` 次，沒有任何 `Trial with no guess succeeded!`                                                | 這組是明顯退步；`MaxNewFeatures 600` 疊上去後，前端長時間失鎖，recover 能力也幾乎消失                 |

### exp4 補充觀察

- `R3` 的關鍵問題不是完全失敗，而是中段出現很長的 `quality=0` 區段，之後才慢慢 recover；這種 profile 不適合作為穩定基線
- `R4` 的失敗型態更乾脆：前段長時間卡在 `rtabmap (1)`，直到後面才勉強回到 `rtabmap (6)`，而且 recovery 幾乎不存在
- 三組的 inspector 都維持 `stall=0`，所以這輪差異主要還是 odometry/profile 本身，不是 replay feed 或 `/clock`

### exp4 原始結論

- 在舊 TF 設定下，`R2` 是這一輪 `desk` tuning 中相對最穩的配置，但這個判讀只成立於當時的 TF 前提。
- `OdomF2M/MaxSize 4000` 沒有展現出足夠清楚的正向效果，反而更容易拉長失鎖區段。
- 再疊 `OdomF2M/MaxNewFeatures 600` 後，失鎖與 recover 進一步惡化，因此這條 tuning 路線的排除價值仍然成立。

### exp4 TF fix revisit

- TF fix 沒有讓 `desk` 上的 tuning 結論整體變得更穩定或更單調。
- `R2` 這次到 `rtabmap (10)`、`local map=10`，比原始 `exp4` 的 `12/12` 差。
- `R3` 這次仍可到 `12/12`，與原始 `exp4` 接近。
- `R4` 這次反而到 `7/7`，比原始 `6/6` 略好。
- 因此 `exp4` 仍可保留「某些 F2M 路線不值得優先追」這個排除價值，但原本像「`R2` 是 `desk` 上最穩的設定」這類句子，現在都應降級成舊 TF 條件下的相對結論。

## 目前 ROS2 結論

- exp1 和 exp2 對照後，可確認主因是舊的 ROS2 feed node 節奏設計，不是 RTAB-Map 本身不會跑
- 修成 C++ replay feed、單路徑 publish、明確 QoS、`/clock + use_sim_time` 之後，原本的 5 秒斷流警告消失
- 在舊 TF 幾何設定下，`exp2` 顯示 `FeatureType 1 + MaxFeatures 600` 沒有穩定優於 `default`
- 在舊 TF 幾何設定下，`exp3` / `exp4` 顯示 `desk` 序列比 `xyz` 更容易失鎖，且 `FeatureType 1 + MaxFeatures 600` 曾是相對較可用的設定
- TF 幾何修正後，點雲 / 座標方向已正常；`xyz` 上沒有負面影響，甚至略有改善
- 但在 `desk` 上，TF fix 沒有帶來一致性的穩定提升；結果仍明顯受 profile 與 run-to-run 波動影響
- 因此目前不應把舊 `desk` ranking 當成最終結論；較合理的說法是：`desk` 上仍存在 front-end 失鎖問題，而某些 profile 只是在特定條件下相對較可用
- 在舊 TF 與新 TF 的兩批結果中，`OdomF2M/MaxSize 4000` 沒有展現穩定、可重現的正向效果；再疊 `MaxNewFeatures 600` 也沒有形成可信的改善趨勢

## 已知有效結論

- `approx_sync_max_interval:=0.02` 要保留
- 舊 ROS2 feed 的主要問題在 feed node 的時間與發佈節奏，不在 RTAB-Map 主體
- 新 C++ replay feed 已明顯改善 ROS2 路徑穩定性
- TF 幾何修正已明確修好點雲 / 座標方向，但尚未證明會一致提升 `desk` 上的 RTAB-Map 穩定性
- `Odom/Strategy 1` 可排除
- `CorType 0` 沒幫助
- `MinDepth 0.3 / 0.5` 沒有明顯幫助
- 在舊 TF 條件下，`desk` 上 `FeatureType 1 + MaxFeatures 600` 曾是相對較可用的 profile；但這個 ranking 需要保留前提，不應視為最終定論
- `OdomF2M/MaxSize 4000` 沒有帶來穩定、可重現的正向效果
- `OdomF2M/MaxSize 4000 + OdomF2M/MaxNewFeatures 600` 目前仍看不到值得優先追的理由

## 先不要再追

- `room` 序列上的 ROS2 bag 長時間盲調
- `MinDepth 0.7 / 1.0`
- 再回頭碰 `odom_strategy_1`
- 在沒有更多重複實驗前，把 `FeatureType 1 + MaxFeatures 600` 當成 `desk` 上的預設最佳參數
- `desk` 上的 `OdomF2M/MaxNewFeatures 600`
