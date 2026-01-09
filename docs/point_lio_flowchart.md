# Point-LIO 処理フローチャート

## 1. システム全体概要

```mermaid
flowchart TB
    subgraph Inputs["入力センサー"]
        LIDAR["LiDAR PointCloud2"]
        IMU["IMU (加速度/角速度)"]
    end

    subgraph PointLIO["Point-LIO システム"]
        SYNC["データ同期"]
        PREPROCESS["前処理・ダウンサンプリング"]
        ESKF["拡張カルマンフィルタ (ESKF)"]
        IKDTREE["IKD-Tree マップ管理"]
    end

    subgraph Outputs["出力"]
        ODOM["オドメトリ"]
        PATH["軌跡"]
        CLOUD["点群 (World座標系)"]
        TF["TF変換"]
    end

    LIDAR --> SYNC
    IMU --> SYNC
    SYNC --> PREPROCESS
    PREPROCESS --> ESKF
    ESKF <--> IKDTREE
    ESKF --> ODOM
    ESKF --> PATH
    ESKF --> CLOUD
    ESKF --> TF
```

---

## 2. メインループ処理フロー

```mermaid
flowchart TD
    START([メインループ開始<br/>5000Hz]) --> SPIN["executor.spin_some()<br/>コールバック処理"]
    SPIN --> SYNC{"sync_packages()<br/>データ同期"}
    SYNC -->|データなし| START
    SYNC -->|データあり| IMU_INIT{"IMU初期化<br/>完了?"}

    IMU_INIT -->|No| PROC_IMU["p_imu->Process()<br/>IMUデータ蓄積"]
    PROC_IMU --> START

    IMU_INIT -->|Yes| GRAV_ALIGN{"重力<br/>アライメント<br/>完了?"}
    GRAV_ALIGN -->|No| ALIGN["重力ベクトル推定<br/>初期姿勢計算"]
    ALIGN --> FOV
    GRAV_ALIGN -->|Yes| FOV

    FOV["lasermap_fov_segment()<br/>FOVベースのマップ管理"]
    FOV --> DOWNSAMPLE["ボクセルダウンサンプリング"]
    DOWNSAMPLE --> TIME_SORT["時刻でソート・グループ化"]

    TIME_SORT --> MAP_INIT{"マップ<br/>初期化完了?"}
    MAP_INIT -->|No| BUILD_MAP["IKD-Tree構築<br/>(初期点群から)"]
    BUILD_MAP --> START

    MAP_INIT -->|Yes| PROCESS_POINTS["ポイント毎の状態推定"]
    PROCESS_POINTS --> MAP_UPDATE["map_incremental()<br/>マップ更新"]
    MAP_UPDATE --> PUBLISH["結果のパブリッシュ"]
    PUBLISH --> START
```

---

## 3. 初期化プロセス

```mermaid
flowchart TD
    subgraph Node["ノード初期化"]
        N1["rclcpp::Node作成"]
        N2["パラメータ読み込み<br/>(YAML設定)"]
        N3["フィルタ・推定器初期化"]
        N4["サブスクリプション作成"]
    end

    subgraph IMU["IMU初期化 (MAX_INI_COUNT=100)"]
        I1["IMUデータ蓄積"]
        I2["平均加速度計算"]
        I3["ジャイロバイアス推定"]
        I4["重力ベクトル推定"]
    end

    subgraph Gravity["重力アライメント"]
        G1["重力方向計算"]
        G2["World座標系Z軸と整合"]
        G3["初期回転行列計算<br/>(rot_init)"]
    end

    subgraph Map["マップ初期化"]
        M1["点群蓄積<br/>(init_map_size点まで)"]
        M2["IKD-Tree構築"]
        M3["init_map = true"]
    end

    N1 --> N2 --> N3 --> N4
    N4 --> I1 --> I2 --> I3 --> I4
    I4 --> G1 --> G2 --> G3
    G3 --> M1 --> M2 --> M3
```

---

## 4. IMU処理フロー

```mermaid
flowchart TD
    subgraph Callback["IMUコールバック"]
        CB1["imu_cbk()"]
        CB2["imu_deque に追加"]
    end

    subgraph Init["IMU初期化"]
        INIT1{"初期化完了?"}
        INIT2["MAX_INI_COUNT (100) サンプル蓄積"]
        INIT3["平均加速度計算:<br/>mean_acc = Σacc / N"]
        INIT4["平均角速度計算:<br/>mean_gyr = Σgyr / N"]
        INIT5["重力推定:<br/>gravity = ||mean_acc||"]
    end

    subgraph Predict["IMU予測 (カルマンフィルタ)"]
        P1["現在時刻までIMUを進める"]
        P2["状態遷移計算"]
        P3["共分散予測:<br/>P' = F*P*F^T + Q"]
    end

    CB1 --> CB2
    CB2 --> INIT1
    INIT1 -->|No| INIT2 --> INIT3 --> INIT4 --> INIT5
    INIT1 -->|Yes| P1 --> P2 --> P3

    subgraph StateUpdate["状態更新方程式"]
        S1["位置: p' = p + v*dt"]
        S2["速度: v' = v + (R*a - g)*dt"]
        S3["姿勢: R' = R * exp(ω × dt)"]
        S4["バイアス: bg', ba' (ランダムウォーク)"]
    end

    P2 --> S1 & S2 & S3 & S4
```

---

## 5. 点群処理フロー

```mermaid
flowchart TD
    subgraph Input["入力"]
        RAW["生点群<br/>(LiDARから)"]
    end

    subgraph Preprocess["前処理 (preprocess.cpp)"]
        PP1["LiDARタイプ判定<br/>(Livox/Velodyne/Ouster等)"]
        PP2["特徴抽出<br/>(平面/エッジ)"]
        PP3["ブラインドゾーン除去"]
        PP4["ノイズ除去"]
    end

    subgraph Downsample["ダウンサンプリング"]
        DS1["ボクセルグリッドフィルタ<br/>(filter_size_surf)"]
        DS2["feats_down_body 生成"]
    end

    subgraph TimeGroup["時系列グループ化"]
        TG1["curvatureフィールドで<br/>時刻順ソート"]
        TG2["time_compressing()<br/>時刻グループ生成"]
        TG3["time_seq[] 配列作成"]
    end

    RAW --> PP1 --> PP2 --> PP3 --> PP4
    PP4 --> DS1 --> DS2
    DS2 --> TG1 --> TG2 --> TG3
```

---

## 6. ESKF状態推定フロー

```mermaid
flowchart TD
    subgraph PerPoint["ポイント毎の処理"]
        START["時刻グループ k 開始"]

        subgraph Prediction["予測ステップ"]
            PR1["IMUを点の時刻まで進める"]
            PR2["kf.predict(dt, Q, input)"]
            PR3["状態予測・共分散更新"]
        end

        subgraph Measurement["観測ステップ"]
            M1["点をBody→World変換"]
            M2["IKD-Treeで5近傍点検索"]
            M3["QR分解で平面フィッティング"]
            M4["平面品質チェック<br/>(plane_thr)"]
            M5["点-平面残差計算:<br/>z = -(n·p + d)"]
            M6["ヤコビアン h_x 計算"]
        end

        subgraph GaussNewton["Gauss-Newton反復"]
            GN1["線形化"]
            GN2["H = h_x^T * R^-1 * h_x"]
            GN3["(H + P^-1)dx = b - P^-1(x-x0) 解く"]
            GN4["状態更新: x = x + dx"]
            GN5{"収束?"}
        end

        subgraph KFUpdate["カルマン更新"]
            KF1["カルマンゲイン計算:<br/>K = P*H^T/(H*P*H^T + R)"]
            KF2["状態更新:<br/>x = x + K*(z - h(x))"]
            KF3["共分散更新:<br/>P = (I - K*H)*P"]
        end
    end

    START --> PR1 --> PR2 --> PR3
    PR3 --> M1 --> M2 --> M3 --> M4 --> M5 --> M6
    M6 --> GN1 --> GN2 --> GN3 --> GN4 --> GN5
    GN5 -->|No| GN1
    GN5 -->|Yes| KF1 --> KF2 --> KF3
```

---

## 7. マップ更新プロセス

```mermaid
flowchart TD
    subgraph FOV["FOV管理 (lasermap_fov_segment)"]
        FOV1["ローカルマップキューブ維持<br/>(cube_len × cube_len × cube_len)"]
        FOV2{"ロボット移動 ><br/>MOV_THRESHOLD?"}
        FOV3["古い点群削除"]
        FOV4["新領域追加"]
    end

    subgraph Incremental["増分更新 (map_incremental)"]
        INC1["変換済み点群<br/>(feats_down_world)"]

        subgraph VoxelCheck["ボクセルチェック"]
            VC1["ボクセル中心計算:<br/>mid = floor(p/size)*size + 0.5*size"]
            VC2{"近傍点が<br/>セル外?"}
            VC3{"セル内に<br/>既存点あり?"}
            VC4["PointNoNeedDownsample に追加"]
            VC5["PointToAdd に追加"]
            VC6["スキップ"]
        end

        subgraph TreeUpdate["IKD-Tree更新"]
            TU1["ikdtree.Add_Points(PointToAdd, true)<br/>ダウンサンプリング有り"]
            TU2["ikdtree.Add_Points(PointNoNeedDownsample, false)<br/>ダウンサンプリング無し"]
        end
    end

    FOV1 --> FOV2
    FOV2 -->|No| INC1
    FOV2 -->|Yes| FOV3 --> FOV4 --> INC1

    INC1 --> VC1 --> VC2
    VC2 -->|Yes| VC4
    VC2 -->|No| VC3
    VC3 -->|Yes| VC6
    VC3 -->|No| VC5

    VC4 --> TU2
    VC5 --> TU1
```

---

## 8. 座標系とTF変換

```mermaid
flowchart TD
    subgraph Frames["座標系階層"]
        WORLD["World Frame<br/>(camera_init)<br/>・Z軸: 重力方向<br/>・原点: 初期LiDAR位置"]
        BODY["Body Frame<br/>(IMU中心)<br/>・状態推定の基準"]
        LIDAR["LiDAR Frame<br/>(センサー原点)"]
    end

    subgraph Transforms["変換"]
        T1["R_world, pos_world<br/>(状態推定値)"]
        T2["R_L2I, T_L2I<br/>(外部キャリブレーション)"]
    end

    subgraph Formula["変換式"]
        F1["p_IMU = R_L2I * p_LiDAR + T_L2I"]
        F2["p_world = R_world * p_IMU + pos_world"]
    end

    WORLD -->|"TF: aft_mapped_to_init"| BODY
    BODY -->|"固定外部パラメータ"| LIDAR

    LIDAR --> F1 --> BODY
    BODY --> F2 --> WORLD
```

---

## 9. 状態ベクトル構成

### IMU-as-Input モデル (24次元)
```
┌─────────────────────────────────────┐
│ 状態ベクトル (state_input)           │
├─────────────────────────────────────┤
│ 位置     (3): x, y, z               │
│ 姿勢     (3): SO3多様体             │
│ 外部回転 (3): LiDAR-IMU回転         │
│ 外部並進 (3): LiDAR-IMU並進         │
│ 速度     (3): vx, vy, vz            │
│ ジャイロバイアス (3): bg_x, bg_y, bg_z│
│ 加速度バイアス (3): ba_x, ba_y, ba_z │
│ 重力     (3): g_x, g_y, g_z         │
└─────────────────────────────────────┘
```

### Output モデル (30次元)
```
┌─────────────────────────────────────┐
│ 上記24次元 + 追加6次元              │
├─────────────────────────────────────┤
│ 角速度   (3): omg_x, omg_y, omg_z   │
│ 加速度   (3): acc_x, acc_y, acc_z   │
└─────────────────────────────────────┘
```

---

## 10. 出力トピック

| トピック名 | メッセージ型 | 内容 |
|------------|--------------|------|
| `/odom_corrected` | nav_msgs/Odometry | オドメトリ (odom_only=true時) |
| `/aft_mapped_to_init` | nav_msgs/Odometry | オドメトリ (通常時) |
| `/cloud_registered` | sensor_msgs/PointCloud2 | World座標系の点群 |
| `/cloud_registered_body` | sensor_msgs/PointCloud2 | Body座標系の点群 |
| `/path` | nav_msgs/Path | 軌跡履歴 |
| `/Laser_map` | sensor_msgs/PointCloud2 | 初期マップ可視化 |

---

## 11. 主要ファイル構成

```
point_lio_ros2/
├── src/
│   ├── laserMapping.cpp    # メインノード・処理ループ
│   ├── Estimator.cpp/h     # 状態推定・観測モデル
│   ├── IMU_Processing.hpp  # IMU初期化・処理
│   ├── preprocess.cpp/h    # 点群前処理
│   └── parameters.cpp/h    # 設定管理
├── include/
│   ├── IKFoM/              # 拡張カルマンフィルタ実装
│   └── ikd-Tree/           # IKD-Tree データ構造
└── config/
    └── *.yaml              # センサー設定ファイル
```
