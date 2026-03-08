# TUM Freiburg1 實驗筆記

## exp1：舊 Python / wall-time feed

| 實驗 | 設定                              | 80 秒結果                                     | 主要警告                                          | 判讀                                              |
| ---- | --------------------------------- | --------------------------------------------- | ------------------------------------------------- | ------------------------------------------------- |
| `R1` | `default`                         | 可建圖，最後到 `rtabmap (21)`、`local map=20` | `Did not receive data since 5 seconds` 共 `34` 次 | ROS2 pipeline 能跑，但資料流明顯不平順            |
| `R2` | `FeatureType 1 + MaxFeatures 600` | 可建圖，最後到 `rtabmap (22)`、`local map=21` | `Did not receive data since 5 seconds` 共 `34` 次 | 沒有比 `R1` 更穩，odometry quality 也沒有明顯更好 |

## exp2：新 C++ replay feed + `/clock` + inspector

| 實驗 | 設定                              | 80 秒結果                                     | feed / 同步觀察                                                                                                                        | 判讀                                                           |
| ---- | --------------------------------- | --------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------- |
| `R1` | `default`                         | 可建圖，最後到 `rtabmap (21)`、`local map=20` | 沒有 `Did not receive data since 5 seconds`，沒有 `Detected jump back in time`；inspector 顯示 `stall=0`，`stamp diff max` 約 `0.041s` | 舊問題主要來自 feed 路徑；修 feed 後，ROS2 pipeline 可穩定跑通 |
| `R2` | `FeatureType 1 + MaxFeatures 600` | 可建圖，最後到 `rtabmap (20)`、`local map=20` | 同樣沒有 `Did not receive data since 5 seconds` 與 clock 回跳；但 `rgb` burst 較多，且曾出現 `update time=3.235604s`                   | 在新版 feed 下沒有優於 `R1`，目前 `default` 反而更像 ROS2 基線 |

## exp3：`freiburg1_desk` + 新 C++ replay feed + `/clock` + inspector

Log:

- `exp/exp3_logs/r1_desk_20260308_140730.log`
- `exp/exp3_logs/r2_desk_20260308_140730.log`

| 實驗 | 設定                              | replay 結果                             | feed / 同步觀察                                                                                                                                | 判讀                                                                                                     |
| ---- | --------------------------------- | --------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------- |
| `R1` | `default`                         | 只到 `rtabmap (4)`、`local map=4`       | 有 `Did not receive data since 5 seconds` 共 `3` 次；沒有 `Detected jump back in time`；`stall=0`，`stamp diff max` 約 `0.039s`                | `desk` 上 `default` 很快退化，後段大量 `Registration failed` 與 `no odometry`，沒有延續 exp2 的穩定表現  |
| `R2` | `FeatureType 1 + MaxFeatures 600` | 可推進到 `rtabmap (12)`、`local map=12` | 沒有 `Did not receive data since 5 seconds`；沒有 `Detected jump back in time`；`stall=0`，`stamp diff max` 約 `0.039s`；`rgb` burst 增到 `27` | 在 `desk` 序列上，`R2` 明顯優於 `R1`；雖然仍有不少 `Registration failed`，但至少沒有像 `R1` 那樣快速崩掉 |

### exp3 補充觀察

- `R1` 出現 `RGB-D SLAM mode is enabled, memory is incremental but no odometry is provided` 共 `7` 次
- `R2` 也有同類訊息，但降到 `5` 次，且 map 能持續推進到 `12`
- `R2` 曾出現一次 `Lookup would require extrapolation into the past`
- `R2` 曾出現一次明顯慢更新：`update time=3.434436s`

## exp4：`freiburg1_desk` + F2M local map tuning

設計重點：

- `desk` 比 `xyz` 更長、覆蓋範圍更大，也有多次 loop closures，所以這輪不再繼續追 `MinDepth`、`CorType`、`Odom/Strategy` 或新的 `Vis/*` 變體
- 保留目前在 `desk` 上最能工作的 `FeatureType 1 + MaxFeatures 600` 當基線，改測 `OdomF2M/MaxSize` 與 `OdomF2M/MaxNewFeatures`
- 觀察指標固定為：`rtabmap (n)` 最大值、`quality=0` 連續段、`Image 0 is ignored!` 次數，以及 `Registration failed` 後是否容易 recover

Log:

- `exp/exp4_logs/r2_desk_20260308_143239.log`
- `exp/exp4_logs/r3_desk_20260308_143322.log`
- `exp/exp4_logs/r4_desk_20260308_143400.log`

| 實驗 | 設定                                                                                  | replay 結果                       | 補充觀察                                                                                                                                                                                                  | 判讀                                                                                                  |
| ---- | ------------------------------------------------------------------------------------- | --------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------- |
| `R2` | `FeatureType 1 + MaxFeatures 600`                                                     | 到 `rtabmap (12)`、`local map=12` | `quality=0` 只出現 `1` 次；`Registration failed` 共 `6` 次，且 `6` 次都可用 `Trial with no guess succeeded!` recover；`Image 0 is ignored!` 為 `0`；仍有 `Did not receive data since 5 seconds` 共 `3` 次 | 仍是 `desk` 上最穩的設定；雖然不是完全無警告，但沒有長段掉成 `quality=0`                              |
| `R3` | `FeatureType 1 + MaxFeatures 600 + OdomF2M/MaxSize 4000`                              | 到 `rtabmap (12)`、`local map=12` | `quality=0` 共 `48` 次，最長連續 `46` 次；`Image 0 is ignored!` 共 `5` 次；`Registration failed` 共 `66` 次，但仍有 `14` 次可 recover                                                                     | 單加 `MaxSize 4000` 沒有讓 `desk` 更穩，反而明顯拉長失鎖區段；雖然最後也到 `12`，但過程比 `R2` 差很多 |
| `R4` | `FeatureType 1 + MaxFeatures 600 + OdomF2M/MaxSize 4000 + OdomF2M/MaxNewFeatures 600` | 只到 `rtabmap (6)`、`local map=6` | `quality=0` 共 `140` 次，最長連續 `140` 次；`Image 0 is ignored!` 共 `10` 次；`Registration failed` 共 `141` 次，沒有任何 `Trial with no guess succeeded!`                                                | 這組是明顯退步；`MaxNewFeatures 600` 疊上去後，前端長時間失鎖，recover 能力也幾乎消失                 |

### exp4 補充觀察

- `R3` 的關鍵問題不是完全失敗，而是中段出現很長的 `quality=0` 區段，之後才慢慢 recover；這種 profile 不適合作為穩定基線
- `R4` 的失敗型態更乾脆：前段長時間卡在 `rtabmap (1)`，直到後面才勉強回到 `rtabmap (6)`，而且 recovery 幾乎不存在
- 三組的 inspector 都維持 `stall=0`，所以這輪差異主要還是 odometry/profile 本身，不是 replay feed 或 `/clock`

## 目前 ROS2 結論

- exp1 和 exp2 對照後，可確認主因是舊的 ROS2 feed node 節奏設計，不是 RTAB-Map 本身不會跑
- 修成 C++ replay feed、單路徑 publish、明確 QoS、`/clock + use_sim_time` 之後，原本的 5 秒斷流警告消失
- 在這條較乾淨的 ROS2 路徑上，`FeatureType 1 + MaxFeatures 600` 沒有優於 `default`
- 目前若要保留 ROS2 對照基線，應以 exp2 的 `R1 default` 為主
- 但換到 `freiburg1_desk` 後，結論反過來：`default` 明顯撐不住，`FeatureType 1 + MaxFeatures 600` 反而比較可用
- 在 `desk` 上把 F2M local map 撐大到 `MaxSize 4000` 並沒有改善穩定性；再加上 `MaxNewFeatures 600` 更是明顯退步
- 目前 `desk` 的最佳 ROS2 基線仍是 `FeatureType 1 + MaxFeatures 600`

## 已知有效結論

- `approx_sync_max_interval:=0.02` 要保留
- 舊 ROS2 feed 的主要問題在 feed node 的時間與發佈節奏，不在 RTAB-Map 主體
- 新 C++ replay feed 已明顯改善 ROS2 路徑穩定性
- `Odom/Strategy 1` 可排除
- `CorType 0` 沒幫助
- `MinDepth 0.3 / 0.5` 沒有明顯幫助
- `desk` 上目前最能工作的 ROS2 profile 仍是 `FeatureType 1 + MaxFeatures 600`
- `OdomF2M/MaxSize 4000` 沒有帶來正向效果
- `OdomF2M/MaxSize 4000 + OdomF2M/MaxNewFeatures 600` 可直接排除

## 先不要再追

- `room` 序列上的 ROS2 bag 長時間盲調
- `MinDepth 0.7 / 1.0`
- 再回頭碰 `odom_strategy_1`
- 在新版 feed 下繼續把 `FeatureType 1 + MaxFeatures 600` 當成預設最佳參數
- `desk` 上的 `OdomF2M/MaxNewFeatures 600`

