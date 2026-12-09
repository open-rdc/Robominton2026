# 単眼カメラによる50mm球の位置推定と台車接近

## 目的とブランチ

`dev/monocular-ball-chase` は `74dfca6` を起点とした単眼専用の開発ブランチです。
処理は `packages/robom1_mono_chase` にまとめています。旧LiDAR融合ノード・simのtruth・
ステレオSDKへの依存はありません。旧T265対応の未コミット作業は元の作業フォルダに保持しています。

対象を直径 **0.05mの球**と仮定し、カメラ1台の画像から位置を推定して、
その位置を床面へ投影した点へ4輪オムニ台車を近づけます。
ラケット動作・打撃計画・落下地点予測・障害物回避は今回の機能に含みません。

## アルゴリズム

1. 画像を縮小せず、白または橙の領域をしきい値で抽出する。
2. 輪郭の円形度・縦横比・大きさで候補を絞る。画像端やROI端で切れた領域は除外する。
3. 追跡中は前回検出の周囲を検索し、見失った次の画像では全画面から再捕捉する。
4. 校正値と見かけの直径から距離を計算する。ピンホール近似は `Z = fx * D / d`。
5. 歪み補正は中心と輪郭の計5点に対して行う。通常レンズとequidistant魚眼に対応する。
6. 観測時刻のTFでworld座標へ変換し、指数移動平均で位置を平滑化する。
7. 床面での目標位置誤差から比例制御で台車速度を計算する。速度・加速度を制限する。

AIモデル、全画面の深度計算、オプティカルフロー、画像全体の魚眼補正は使いません。
OpenCVのスレッド数は1にし、画像キューは最新1枚を保持します。
mono8/BGR8/RGB8/BGRA8/RGBA8を受け付けます。白黒画像では橙色による識別は使えません。
デバッグ画像は既定OFFで、ONかつ購読者がいる場合だけコピー・描画・配信します。

### 距離推定の前提

単眼では、既知サイズなどの仮定なしに絶対距離は決まりません。
カメラの内部パラメータと歪み係数は実際の解像度・レンズで校正した値が必要です。
羽根の向きで形や見かけサイズが変わる実シャトルを、50mm球と同じ精度で推定できる保証はありません。
まず直径50mmの球または安定した形状で検証します。
ピクセル径が小さいほど1pxの誤差の影響が増えます。例: 5pxに対する1pxは約20%です。
既定では5px未満の対象を追わず、推定奥行きを0.2〜5mへ制限します。
白い背景・似た丸い物体・遮蔽・ブレへの頑健性は簡易検出器の限界です。

## simで動かす

Ubuntuホストの端末で、このブランチのリポジトリ直下から実行します。

```bash
bash scripts/foxy.sh build
bash scripts/foxy.sh chase-gui
```

- 白い球: 直径50mmのテスト対象。初期位置はodom `[3.0, 0.6, 1.0]` m。
- 紫の球: 単眼画像から推定した位置。
- 台車: 初期位置 `[1.0, 0.0]` mから接近し、対象の床面投影点から約0.45mで停止。
- カメラ: 640×480、fx=fy=500px、30Hzの理想ピンホール画像。
- ラケットは固定。LiDARの走査・距離・自動照準ノードは起動しない。

```bash
# ゆっくり左右に動く対象（最大約0.15m/s）
bash scripts/foxy.sh chase-gui motion:=oscillate
# モノクロ画像、台車移動は無効
bash scripts/foxy.sh chase-gui encoding:=mono8 enable_motion:=false
# GUIなし
bash scripts/foxy.sh chase
# 単体テスト・閉ループ試験
bash scripts/foxy.sh test
bash scripts/foxy.sh chase-smoke
```

このテスト用カメラは、単眼位置推定と台車制御を確かめる固定/低速球のfixtureです。
高速なシャトルの飛行・打撃を再現するものではありません。
旧 `gui`、`estimate-gui` などは旧デモのままです。別のsimを同時起動しないでください。

## 実カメラで確認する

### ROSカメラドライバがある場合

Foxyコンテナ内で実行します。画像とCameraInfoを同じコンテナへ配信します。

```bash
ros2 launch robom1_mono_chase camera.launch.py \
  image_topic:=/my_camera/image_raw info_topic:=/my_camera/camera_info
```

この起動は既定で **移動無効**、速度出力先は `/mono_chase/cmd_vel` です。
カメラだけ接続した段階でも、`/mono_chase/camera_position` にカメラ基準のXYZを出します。
`camera_info` に正しい校正値がない場合は推定できません。
カメラ取り付けのTFがなければworld位置と台車制御は無効ですが、カメラ座標での推定は確認できます。

### USB/V4L2カメラを直接読む場合

OpenCV入力ノードも同じパッケージにあります。ROS形式のカメラ校正YAMLをリポジトリ内へ用意してください。
必要なキーは `image_width`, `image_height`, `camera_matrix.data`, `distortion_model`,
`distortion_coefficients.data`, `rectification_matrix.data`, `projection_matrix.data` です。
未測定の焦点距離を仮定して実測距離だと扱うことはしません。

```bash
# ホスト側。例の校正ファイルパスは実際のファイルへ置換する。
bash scripts/foxy.sh camera-gui \
  calibration:=/ws/src/Robominton2026/config/cameras/my_camera.yaml
```

入力画像へ赤い円で検出結果を表示します。台車移動は無効のままです。
別のデバイスを使う場合:

```bash
MONO_CAMERA_DEVICE=/dev/video2 bash scripts/foxy.sh camera-gui \
  calibration:=/ws/src/Robominton2026/config/cameras/my_camera.yaml
```

指定したV4L2デバイスだけをコンテナの `/dev/video0` に渡し、実際のvideoグループIDを付与します。
`--privileged`、T265 SDK、LiDARは不要です。カメラの物理接続・実校正はまだ本開発PCでは検証していません。
画像サイズが校正と違う場合は配信を拒否します。撮影時刻はホストで読み込み完了した時刻なので、
露光・USB転送を含む正確な撮影遅延は測定できません。適切な時刻を出せるメーカーROSドライバがあれば優先してください。
GUIなしで操作するには `camera-shell` で入り、以下を実行できます。

```bash
ros2 launch robom1_mono_chase camera.launch.py capture:=true \
  calibration:=/ws/src/Robominton2026/config/cameras/my_camera.yaml
```

`camera-gui` は同じホストのX11/XWaylandとxauthを使います。終了はCtrl+C。
データ・校正値の共有はコンテナのマウント範囲を確認してください。

### 実台車につなぐ段階

- カメラoptical frame→base_footprintの取り付けTFと、odom→base_footprintの自己位置TFを用意する。
- カメラ/自己位置の時刻が同じROS時計に従うことを確認する。
- 既存の速度指令ノードと二重に配信しない。4輪オムニ用のbody速度指令を想定する。
- `/mono_chase/cmd_vel` を実機ドライバへ接続するか、`cmd_topic:=/cmd_vel` を明示する。
- 観測・座標系を確認してから `enable_motion:=true` を指定する。

実機用のモータ通信・原点復帰・非常停止・障害物回避は、このパッケージでは実装していません。
本パッケージの出力は台車の並進速度で、モータへの直接信号ではありません。

## パラメータと出力

設定: `packages/robom1_mono_chase/config/chase.yaml`。

| 主な項目 | 内容 |
|---|---|
| `ball_diameter` | 実物の直径m。既定0.05 |
| `ball_color`, `threshold` | 白/橙と明るさのしきい値 |
| `min_diameter_px`, `max_diameter_px` | 採用する画像上の直径範囲 |
| `min_depth`, `max_depth` | 採用するカメラ奥行き範囲m |
| `required_observations` | 動作に必要な連続観測回数、既定3 |
| `observation_timeout` | 最終観測から停止までの上限、既定0.25秒 |
| `max_image_age` | 処理する画像の最大経過時間、既定0.2秒 |
| `position_gain`, `max_speed`, `acceleration` | 比例ゲイン、最大速度m/s、加速度m/s² |
| `stop_distance` | 対象の床面投影点からの停止距離m、既定0.45 |
| `enable_motion` | 移動許可。実機用は既定false |

| トピック | 内容 |
|---|---|
| `/mono_chase/camera_position` | カメラoptical frameでの位置、PointStamped |
| `/mono_chase/position` | worldで平滑化した位置、PointStamped |
| `/mono_chase/target` | z=0に投影した目標、PointStamped |
| `/cmd_vel`（sim） | 台車body座標の速度、Twist |
| `/mono_chase/cmd_vel`（実カメラ用の既定） | 接続確認用に分離した速度指令 |
| `/mono_chase/valid` | 座標変換と観測鮮度がそろい、連続観測が確認できたか |
| `/mono_chase/status` | 状態、距離、画素径、処理時間などのJSON |
| `/mono_chase/debug_image` | 必要時だけ配信する検出表示画像 |
| `/mono_chase/enable_motion` | 移動許可を変更するSetBoolサービス |

未検出、観測タイムアウト、座標変換不成立、移動無効時は速度指令を0にします。
台車が物理的に停止するまでの時間は、下位ドライバ・機構側の減速性能にも依存します。
`processing_ms` は処理した1画像の検出・推定・配信処理時間であり、撮影から実機応答までの遅延ではありません。

## 検証

数値試験: 検出、ROI、色選択、既知直径の距離、通常/魚眼の校正、平滑化、速度・加速度制限。
ROS試験: RGB/モノクロでの接近・停止、対象が消えた際の停止、再捕捉、画像停止、移動許可の切替。
ROSグラフでも、追従ノードがLiDAR・fixtureの正解位置を購読しないことを確認します。
実機カメラ、Jetson、実モータでの精度・遅延は未検証です。

### Foxy Dockerでの実行結果例

Ubuntu 22.04 / amd64の開発PCで、理想画像・正確な校正・正確な台車TFを使った1回の例です。

| 条件 | 位置RMSE | 最終の対象までの水平距離 |
|---|---:|---:|
| BGR画像、静止球 | 約0.031m | 約0.451m |
| モノクロ画像、低速左右移動球 | 約0.029m | 約0.464m |

41件のパッケージテストは失敗0、既存テスト1件skip。閉ループ試験2条件も通過しました。
実行時間はROSや描画・CPU負荷で変わります。検出表示は特に画像コピーとROS画像配信の負荷を増やします。
`processing_ms` の1サンプルを実機の遅延やJetsonの速度の証明には使わないでください。
これは50mm球の理想画像での結果で、実際のシャトルや高速移動の精度ではありません。

## 投げた球を追う実験

```bash
bash scripts/foxy.sh build
bash scripts/foxy.sh throw-gui
```

起動後3秒のカウントダウンで、直径50mmの球を投げます。
初期の台車位置から `[2.0, 0.6, 1.0]` mの位置に供給し、台車基準で速度
`[-0.6, -0.05, 1.5]` m/sを与えます。重力だけを計算し、着地後は停止させます。
空気抵抗、バウンド、羽根の姿勢、ロボットとの衝突は計算していません。
初回の待機中はカメラ画像には球を出さず、投射後から追跡します。

白い球とラベルが正解の投射球、水色の線が実軌道、紫の球が画像からの推定位置です。
台車は現在の推定位置へ接近するだけで、飛行中の迎撃・落下地点の先読みは行いません。

別のホスト端末で次を実行すると、現在の台車位置からの相対位置へ再供給します。

```bash
bash scripts/foxy.sh throw-again
```

このコマンドは `throw-gui` が起動した `robominton-mono-throw` コンテナを対象にします。
手動起動した端末ではCtrl+Cで終了します。別端末から止める場合:

```bash
docker stop robominton-mono-throw
```

### カメラの向き・視野で変わる結果

`throw-gui` は、床に落ちた球まで見える条件を試すため、固定の下向きピッチ0.6rad（約34°）、
640×480 / fx=fy=280px（垂直視野約81°）を明示して起動します。
これは実カメラの校正値を取得した結果ではありません。実機の視野・取り付けで再検証が必要です。

既存の水平カメラ（fx=fy=500px、垂直視野約51°）で比較するには:

```bash
# 他のsimを停止してから実行
bash scripts/foxy.sh chase-gui motion:=throw camera_pitch:=0.0 camera_focal:=500.0
```

```bash
# 画面なしで比較試験
bash scripts/foxy.sh throw-smoke
```

開発PCのFoxy Dockerでの1回の結果:

| 条件 | 球の着地時の台車との水平距離 | 追従後の水平距離 | 結果 |
|---|---:|---:|---|
| 水平・従来の視野 | 約1.64m | 約1.57m | 球が視野外へ出て停止 |
| 下向き・広い視野 | 約1.69m | 約0.45m | 着地後も追跡し接近・停止 |

球の飛行時間は約0.624秒で、台車の速度上限0.6m/sでは飛行中に到達できませんでした。
この結果は「着地後の球への接近」であり、「飛んでいる球の捕球」ではありません。
43件のパッケージテスト（失敗0、既存1件skip）と、投射比較2条件が通過しています。
