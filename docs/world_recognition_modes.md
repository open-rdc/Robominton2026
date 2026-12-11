# 待機時の柱・プレー時のシャトル：認識モード切り替え

`dev/yolo-ball-detection` に追加した試験機能です。
認識用Python仮想環境と通常のROS 2 Foxy環境を別プロセスで動かし、HTTPで接続します。
APIは `127.0.0.1:8081`、以前の球認識API（8080）とは別です。
実カメラを使う際は別のカメラアプリを終了してください。

## 今回できること

- standby：柱の候補一覧を送る。
- playing：シャトルの候補一覧を送る。
- ブラウザのボタン、HTTP、ROSサービスのいずれでも切り替える。
- 切り替え前の処理中の結果・画像を破棄する。
- 候補を1個に決めず、クラス・スコア・元画像の矩形座標をROS側へ送る。

ここでは3次元位置・帰還誤差・軌道予測・台車の速度指令を生成しません。
柱やシャトルの矩形へ、50mm球の直径による距離式を適用しません。
同じ柱やシャトルを追う個体識別は、受信側で別途実装します。

## 最初はカメラなしで切り替えを確認

リポジトリ直下で実行します。OpenCV/NumPy/PyYAMLがあればYOLOやROSは不要です。

```bash
python3 scripts/world_camera_api.py --backend demo
```

ブラウザで `http://127.0.0.1:8081` を開きます。
Standbyボタンでは2本の柱、Playingボタンでは1個のシャトル候補へ切り替わります。
これは描画した図形と人工的な検出結果を使う **demo** で、実物を認識した結果ではありません。
画面・JSONにbackend=demoを表示します。終了はCtrl+C。

別端末でHTTPから切り替える場合:

```bash
curl -s -X POST http://127.0.0.1:8081/api/v1/mode \
  -H 'Content-Type: application/json' -d '{"mode":"playing"}'
curl -s http://127.0.0.1:8081/api/v1/detections | python3 -m json.tool
```

待機へ戻すには `{"mode":"standby"}` を送ります。

## Jetsonの認識用仮想環境で実カメラを使う

班の方が動作確認したYOLO-World仮想環境を有効にして、リポジトリ直下から実行します。
接続実装は **Ultralytics版 `from ultralytics import YOLOWorld`** 向けです。
YOLO-World公式リポジトリ/MMYOLO版とはチェックポイントや呼び出し方法が異なるため、
その場合は `world_api.py` の `UltralyticsWorld` クラスを既存推論コードへ合わせます。
現在のコードを動かすために、動作済み環境を無条件に再インストールしないでください。

```bash
# --model は班の方が使っているUltralytics対応YOLO-World重みの実際のパスへ変更
python scripts/world_camera_api.py --backend ultralytics \
  --model /absolute/path/to/yolov8s-worldv2.pt \
  --device /dev/video0 --inference-device 0
```

`--inference-device 0` はUltralyticsからGPUを指定します。CPUで試すなら `cpu`。
Text encoder/CLIPなど、語彙を設定するための依存関係・モデルも既存環境で利用可能である必要があります。
初回設定でダウンロードが発生する場合があります。

標準ラベルは `pillar` と `badminton shuttlecock` です。変更例:

```bash
python scripts/world_camera_api.py --backend ultralytics \
  --model /absolute/path/to/yolov8s-worldv2.pt --inference-device 0 \
  --standby-label 'white vertical pole' --play-label 'badminton shuttlecock'
```

2種類のラベルを起動時に一度モデルへ登録し、毎フレームの出力をモードで絞ります。
モード変更のたびにモデルや語彙を別スレッドから書き換えることはしません。
内部推論は両ラベルを対象とするので、モードで推論の計算量が大きく減る構成ではありません。
ラベルを登録しただけで、その場所の柱・小さいシャトルを確実に検出できる保証はありません。
実画像でプロンプト・スコアしきい値 `--confidence`・入力サイズ `--imgsz` を比較します。

カメラ取得は最新1枚だけを保持します。画像の取得完了から0.3秒以上たった結果は無効です。
表示の調査では `--max-age 1.0` で変更できますが、処理を高速化する設定ではありません。
画像は取得完了時刻であり、ハードウェアの露光時刻ではありません。

## 通常のROS環境から操作・受信

別の端末を開き、認識用仮想環境へ入らずに実行します。
JetsonでROS 2 Foxyがホスト側へ導入済みである場合の例です。

```bash
cd ~/robominton_2026_ws
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select robom1_mono_chase
source install/setup.bash
ros2 run robom1_mono_chase world_detection_bridge
```

もう1つの通常ROS端末で、Foxyとワークスペースをsourceして切り替えます。

```bash
# プレー：シャトル候補へ切り替え
ros2 service call /perception/set_playing std_srvs/srv/SetBool '{data: true}'
# 待機：柱候補へ戻す
ros2 service call /perception/set_playing std_srvs/srv/SetBool '{data: false}'
# 受け取った候補一覧を表示
ros2 topic echo /perception/detections
```

`/perception/detections` は試作のJSON文字列（std_msgs/String）です。
`mode`, `mode_revision`, `sequence`, `captured_at_unix_s`, `image_width`, `image_height`,
`frame_id`, `detections`, `valid` を含みます。候補ごとにclass_name/confidence/bbox_xyxyがあります。
`valid=true` は新しい処理結果があるという意味で、対象が写っている保証ではありません。
対象の有無は `detected` または `detections` の個数で判断します。

`SetBool` の成功は切り替え指示が受理されたことです。
新しいモードの画像処理完了は、受信結果のmode/mode_revision/validを確認します。
切り替え直後は候補空・valid=falseの期間があります。
API切断時はvalid=false、候補空を配信します。同じ画像番号を新しい観測として数えません。

認識プロセスとROSブリッジを同じJetsonのホストで動かす場合は127.0.0.1のままで接続できます。
Dockerではlocalhostが別になるため、APIへ到達できるネットワーク設定が別途必要です。
別PCに分ける場合は `--host` とROSパラメータ `api_url` を設定し、時計を同期します。
ROS側でも取得完了時刻からの経過秒を検査します。

## 自動シーケンスへ進む際

上位の状態管理ノードから `/perception/set_playing` を呼べば、ボタン操作を自動化できます。
受け取る側は期待するmode/revisionと鮮度を確認し、候補から追跡対象を選びます。
柱で帰還補正するための配置・大きさ・初期画像基準の計算、シャトルの軌道モデルは別機能です。
既存の `omni_return_sim` と自動接続したわけではありません。

## 検証

```bash
bash scripts/foxy.sh build
bash scripts/foxy.sh test
bash scripts/foxy.sh world-smoke
```

Foxy Dockerの61件のテストで失敗0・既存1件skip。
デモAPIと実ROSブリッジ間で待機→プレー→待機、候補数、切断時の無効化を確認しました。
単体試験では切り替え前に開始した推論結果・取得画像の破棄、鮮度、HTTPエラーも確認しました。
Jetsonの既存YOLO-World環境、実カメラでの柱・シャトル認識、GPU速度は未検証です。
