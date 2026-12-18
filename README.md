# nav2_elevation_difference_costmap_plugin

標準PointCloud2から地形の高さ分布・傾斜・段差を評価するNav2 pluginと共通C++評価器。
開発ブランチは `feature/robust-elevation-integration`。

採用元・公開interface・変更と検証の規則は[保守資料](docs/maintenance.md)。
CATの正常更新1.5秒leaseは[利用側契約](../recovery_navigation/CURRENT_NAVIGATION.md)を参照。

2026-11-11の改修では、単一フレームのz_max−z_min方式を拡張した。
センサ固有のline/tag/intensityは使わず、FLOAT32のx/y/zと取得時刻のTFを使用する。
Horizonにも接続できる。実機走行は未検証。

## 評価

観測更新の取得と面積照会の仕様は[共通評価器の契約](docs/ROBUST_ELEVATION_INTEGRATION_JA.md#観測更新の取り出しと面積照会)を参照。

- 10cmセル。単体レイヤーの既定は最新5入力・最小20点。[Horizon設定](config/horizon_terrain.yaml)は最新10入力・最小12点。
- 10–90%高さ幅で混在表面を検出。平面はこの区間の実測XYZ重心で評価する。
- 5×5近傍の2次元支持を持つ平面を残差除外・再推定し、7度超を危険とする。
  周囲の面から3cm以上突出した、十分に観測された低障害物も検出する。
- セル境界の両側の独立平面を同じ境界位置で比較し、3cm以上の段差を検出する。
  支持不足時は観測された隣接高低差を使用する。
- 点数不足・空間支持不足はunknown。既存危険を不足データだけで消さない。
- 単体local layerの安全地面は30秒保持。混在のみのコストも期限付きで扱う。
- 探索adapterは実測安全地面、セル内高さ幅30mm以上の段差、周囲との段差・傾斜をsession中保持する。
  補正追従中のFrontierは sampleArea で最新判定と全面安全の実績を分け、計画側だけで実績を優先する。
- 全ターゲットセル面積を保守的に投影し、unknownや危険を補間でfreeにしない。

旧方式の5mm/10mm固定しきい値は廃止し、全しきい値をparameter化した。
上り・下りの区別は廃止し、周囲との段差理由は40に統合する。
斜面判定は`slope_detection_enabled`（既定true）で実行中も切替可能。
適用時期・保持cacheの扱いは[統合仕様](docs/ROBUST_ELEVATION_INTEGRATION_JA.md)を参照。

共通API `TerrainModel::isMeasuredGround(point, acquisition_time)` は、同じ観測frameの
個々の点が実測近傍平面に十分近い場合だけtrueを返す。安全なXYセルだけを理由に
点を除去しない。絶対zやSLAM地図を地面基準に使わず、30mmの疎な外れ点も保持する。
独立近傍・実測点の閉凸包支持・残差予算・有効時刻の条件と証拠の限界は
[点単位の地面証拠](docs/ROBUST_ELEVATION_INTEGRATION_JA.md#点単位の地面証拠2026-11-16)を参照。
観測領域の境界点も実測支持の内側・境界上なら照会できる。未観測セルや
実測凸包外の点を、安全なXYセルだけを理由に地面にすることはない。

`readPoints(cloud, &record_offsets)` は有限XYZと同じ順序で元PointCloud2の
各record先頭byte offsetを返す。省略時は従来どおりXYZだけを返す。
利用側はoffsetから`point_step` bytesをコピーすることで、強度・時刻・tag等の
元recordを保持できる。入力headerやXYZの付け替えは行わない。

## Nav2 layerとしての使用

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      plugins: ["static_layer", "obstacle_layer", "elevation_layer", "inflation_layer"]
      elevation_layer:
        plugin: "nav2_elevation_difference_costmap_plugin::ElevationLayer"
        enabled: true
        topic: /livox/lidar
        evidence_frame: odom
        max_cloud_age: 0.8
        evidence_resolution: 0.1
        min_points: 20
        accumulation_frames: 5
        step_height: 0.03
        max_height_spread: 0.03
        slope_detection_enabled: true
        max_slope_deg: 7.0
        safe_lifetime: 30.0
        beam_filter.enabled: false
```

`evidence_frame`は連続した重力基準のframeにする。入力点群はheader.stampのTFで変換し、
観測を固定してからcostmapへ投影する。入力が古い・TFがない・形式が不正ならcurrent=false。
同じstampの再配信は蓄積を進めない。既存障害物はmax合成で維持する。
単体layerはunknownを他レイヤーのfreeへ上書きして障害物化する用途ではない。
観測地面だけを走行可能にするCAT探索の制約は、以下のadapterと最終guardが担当する。

旧センサ用のbeam filterは既定で無効。必要ならセンサ座標の除外箱を設定できる。
地形評価器にはセンサの取付姿勢を含む正しいTFが必要。

## CAT探索での使用

CAT探索は同じ`TerrainModel`を`recovery_navigation/elevation_difference_mapper`から使う。
評価はodom、SLAMとの合成・初期除外・health公開はadapterが担当する。
この構成では点群をもう一度評価するNav2 layerを重ねず、adapterの地図を使う。

Horizon用parameterは [horizon_terrain.yaml](config/horizon_terrain.yaml)。
`roi_profile` と `roi_center_cutout` は recovery_navigation の mapper が取得時の
base_link 座標で適用する。境界と既定値は[観測範囲](../recovery_navigation/ELEVATION_DIFFERENCE_BACKEND_JA.md#観測範囲)を参照。
対応する mapper と一緒にビルドする。単体 ElevationLayer の設定は変わらない。
[観測範囲と矩形設定の互換性](../recovery_navigation/ELEVATION_DIFFERENCE_BACKEND_JA.md#観測範囲)を参照。
改良版の統合仕様は[統合方針と実装](docs/ROBUST_ELEVATION_INTEGRATION_JA.md)。
6点プロファイルは明示的な比較用設定として指定できる。
リポジトリとbranchの一覧は隣のrecovery_explorationの
[EXPLORATION_REPOSITORIES_JA.md](../recovery_exploration/EXPLORATION_REPOSITORIES_JA.md)。

## Build / offline test

`CMAKE_BUILD_TYPE`未指定時は`RelWithDebInfo`。全SLAMセルから照会する共通評価器も
最適化して構築する。明示的な`Debug`等の指定は維持するが、実行時間は別途測定する。
既存の未指定cacheにも再configureで適用される。コンシューマーの実行器だけを
最適化しても、この共有ライブラリの処理時間は改善しない。
生成時間・配信・入力鮮度の診断は[利用側契約](../recovery_navigation/CURRENT_NAVIGATION.md#地図生成と配信の診断2026-11-16)を参照。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --base-paths src \
  --packages-select nav2_elevation_difference_costmap_plugin
source install/setup.bash
colcon test --base-paths src --packages-select nav2_elevation_difference_costmap_plugin \
  --ctest-args -R '^(test_terrain_model|test_elevation_layer)$' --output-on-failure
```

試験は合成点群・TFのみ。Nav2 layer試験はdomain221/localhostで実行し、実センサやモーターは起動しない。

## 参考・ライセンス

原実装の参考：井上裕文、上田隆一、林原靖男、
「高低差格子地図を用いた移動ロボットの自己位置推定」、3I1-4、SI2016。

BSD 3-Clause License。原実装 Copyright (c) 2026 Shuma Suzuki。
既存著作権表示・License.mdを維持する。
