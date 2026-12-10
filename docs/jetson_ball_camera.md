# Jetson実カメラ：50mm球の検出・距離表示・HTTP API

対象ブランチ: `dev/monocular-ball-chase`。本変更を含む作業ツリーをJetsonへ配置してから実行します。
この文書のコマンドはJetson上のUbuntu端末用です。HTTP版はROS・colcon・Docker不要です。
Python 3.8以降、OpenCV、NumPy、PyYAMLを使い、既存ROS版と同じ `core.py` の検出・距離計算を呼びます。
開発PCのFoxyコンテナでのテスト画像検証済み。Jetson・USB実機の動作、速度・精度は未検証です。

## 準備

```bash
sudo apt update
sudo apt install python3-opencv python3-numpy python3-yaml v4l-utils
cd ~/robominton_2026_ws/src/Robominton2026
v4l2-ctl --list-devices
v4l2-ctl --device=/dev/video0 --list-formats-ext
v4l2-ctl --device=/dev/video0 --list-ctrls
```

LifeCam HD-5000をまず1台接続します。機種名と対応形式を確認してデバイスを選んでください。
1280x720/MJPG/30fpsを要求しますが、実際にそのモードが出るかはカメラ/ドライバで確認します。
YUYVなら `--fourcc YUYV`、解像度変更時は `--width` と `--height` を使います。
校正後の通常実行では、解像度は校正ファイルから読みます。
`/dev/videoN` の番号は変わるので、利用可能なら `/dev/v4l/by-id/` のパスを使います。
別のカメラアプリ・ROSカメラノードは終了し、1つのプロセスだけでカメラを開きます。

## 1. 未校正プレビュー

```bash
python3 scripts/ball_camera_api.py --device /dev/video0 --preview-only
```

Jetsonのブラウザで `http://127.0.0.1:8080` を開きます。
球に枠が付くか、検出の画素径、取得FPS、処理時間を確認します。未校正なので距離は表示しません。
白い50mm球を、白い丸い物がない背景と十分な照明で試してください。
橙色球なら `--color orange`。白の明るさしきい値は `--threshold 180`、低くすると暗い球も拾う一方で誤検出が増えます。
これは色・形状による簡易検出であり、意味的にシャトルや球だけを識別するAIではありません。

ピント・露光を調整して固定できる場合は、この段階で行います。
`v4l2-ctl --list-ctrls` に表示された制御名・範囲だけを使ってください。
フォーカス・デジタルズーム・解像度を変えたら校正をやり直します。
`capture_fps` は取得完了間隔からの瞬時値であり、公称FPSや露光時間ではありません。
表示画像は要求時だけJPEG化し、ブラウザは約5Hz更新、認識はカメラからの取得に合わせて実行します。

## 2. 簡易距離合わせ

プレビューをCtrl+Cで終了します。レンズから球中心までを実測し、例えば1.0mに置きます。
カメラと球中心を同じ高さにして、球を画像中央に静止させてください。

```bash
python3 scripts/ball_camera_api.py --device /dev/video0 \
  --calibrate-distance 1.0 --diameter 0.05 \
  --output config/cameras/lifecam_rough.yaml
```

中央付近の45回の検出から焦点距離を推定します。30秒以内に集まらない・ばらつきが大きい場合は保存しません。
既存ファイルは上書きしません。やり直す際は新しいファイル名を指定します。

これは主点を画像中央、fx=fy、歪み0と仮定した**簡易合わせ**です。
`single_distance_approx` として記録し、画面・JSONにも表示します。
特にCMS-V43BKのような広角レンズの周辺では、この合わせだけで距離精度を判断しないでください。
本格的な制御前にはチェッカーボード等で校正し、カメラごとの実測値と歪み係数を用意します。
推定値は0.5/1/2/3mなど複数距離で実測と比較してください。LifeCam2台の校正値も個別に作ります。

## 3. 距離表示とAPI

```bash
python3 scripts/ball_camera_api.py --device /dev/video0 \
  --calibration config/cameras/lifecam_rough.yaml --diameter 0.05
```

ブラウザ: `http://127.0.0.1:8080`。終わるときは端末でCtrl+C。
校正済みのROSカメラYAMLも `--calibration` に指定できます。
HTTP版が読むキーは `image_width`, `image_height`, `camera_matrix.data`,
`distortion_model`, `distortion_coefficients.data` です。
plumb_bob/rational_polynomial/equidistantの歪みモデルに対応します。
要求した解像度と取得画像が違う場合は距離を出しません。

```bash
curl -s http://127.0.0.1:8080/api/v1/ball | python3 -m json.tool
```

| API | 内容 |
|---|---|
| GET `/api/v1/ball` | 最新の検出と推定位置JSON |
| GET `/image.jpg` | 検出枠と距離を書いた最新画像。画像未取得時503 |
| GET `/health` | 最近の画像があるか。画像未取得/タイムアウト時503。球がないこととは区別 |
| GET `/` | 表示画面 |

主なJSON値:

| フィールド | 意味 |
|---|---|
| `valid` | 連続3フレームで検出し、新しい画像に基づく距離があるか |
| `reason` | detected / confirming / not_detected / calibration_required / frame_timeout等 |
| `position_m` | カメラ光学座標の `{x,y,z}`、m。右+x、下+y、前+z |
| `depth_m` | 前方への奥行きz |
| `range_m` | レンズ中心から球中心までの直線距離 |
| `sequence`, `captured_at_unix_s`, `age_s` | 画像番号・取得完了時刻・経過秒 |
| `timestamp_source` | host_read_completion。露光時刻ではない |
| `detection` | 球中心u/vと見かけの直径、px |
| `processing_ms` | 検出・距離計算の処理時間。USB転送やJPEG・全体遅延は含まない |
| `calibration_kind` | 校正ファイルの種別。簡易合わせはsingle_distance_approx |

見失ったフレーム・読み込み失敗・0.3秒を超える画像停止では、
`valid=false` とし `position_m`, `range_m`, `depth_m` をnullにします。
古い位置を追い続けないよう、利用側でも `valid`、`age_s`、画像番号を確認します。
球の色が似た物体への誤検出、ブレ、遮蔽、シャトルの見かけ寸法変化による誤差は残ります。

他のPCから表示する場合は `--host 0.0.0.0` を指定し、
そのPCのブラウザから `http://JetsonのIPアドレス:8080` を開きます。
既定はJetson内からのみアクセスする127.0.0.1です。

## 今後の台車との接続

HTTP版は認識の確認用で、モータ指令は出しません。
台車を動かす際は、同じcoreを使う既存のROS版へ切り替えます。
HTTP版を終了し、Foxy環境をsourceしてcolcon buildした後に実行します。
校正ファイルはROS標準のR/Pも含むファイルを用意します（簡易設定の出力には含まれます）。

```bash
ros2 launch robom1_mono_chase camera.launch.py capture:=true \
  device:=/dev/video0 \
  calibration:=/home/jetson2026/robominton_2026_ws/src/Robominton2026/config/cameras/lifecam_rough.yaml
```

上のユーザー名・パスはJetsonの実際の環境へ合わせます。
カメラ基準位置は `/mono_chase/camera_position` (PointStamped)。
world位置・台車制御には取り付けTFと自己位置のTFが別途必要です。
この実カメラ用起動は既定で移動無効、指令先 `/mono_chase/cmd_vel` です。
カメラ座標のzと台車の前進xを混同せず、TFで変換してから利用します。
HTTPを高速制御の経路にせず、ROS画像・CameraInfo・TFを使う構成を維持します。
