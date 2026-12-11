# YOLOボール認識：Jetson実カメラ検証

ブランチ: `dev/yolo-ball-detection`。`dev/monocular-ball-chase` の7955a5fから派生。
Web画面とJSON APIにYOLO検出器を追加します。台車は動かしません。
既存のOpenCVしきい値検出は `--detector opencv`（既定）のまま残します。

## 採用モデル

既定は公開モデル [Maxwelli/tennis-ball-detection](https://huggingface.co/Maxwelli/tennis-ball-detection)。
YOLOv8のテニスボール専用クラス `0: tennis-ball`、ONNX約12.1MBです。
元の入力サイズ情報は1280ですが、動的入力モデルなので検証初期値は640x640へletterboxします。
小さい球を拾いにくい場合は `--yolo-imgsz 960` または `1280` を比較します。処理量も増えます。

取得元のリビジョンは `6602c9e44b7962dc462ab0939c1fb16b62d49b78` に固定し、
SHA256 `0020f0356923712947d223fcbbe053748ee862f5642c963041a6dc67ca8f910d` を検証します。
モデル・仮想環境はGitへ入れず、各PCで取得します。
モデルカードはApache-2.0表記、ONNX内の生成ツールのメタデータにはAGPL-3.0表記があります。
このリポジトリでは第三者モデルのライセンスを変更せず、上記取得元を記録します。

これは50mm白球やシャトルに特化した学習ではありません。
同じカメラで撮影した画像を使った認識率の検証・追加学習が必要です。
参考として [Good-Badminton](https://github.com/yo-WASSUP/Good-Badminton) はシャトル専用重みを公開していますが、
本実装での検証・採用はしていません。

## Jetsonでの準備（まずCPU版）

Jetsonの種類・JetPackが未確定のため、CPU版ONNX Runtimeを使います。
PyTorch・Ultralyticsは実行に不要です。ROS用Pythonへ混在させず、専用仮想環境を作ります。
Python3.8以降、aarch64のUbuntuを想定します。実機での動作・速度は未検証です。

```bash
cd ~/robominton_2026_ws/src/Robominton2026
sudo apt update
sudo apt install python3-venv python3-opencv python3-yaml v4l-utils
python3 -m venv --system-site-packages .venv-yolo
source .venv-yolo/bin/activate
python -m pip install -r requirements-yolo.txt
python scripts/download_ball_model.py
```

`requirements-yolo.txt` は NumPy<2 と CPU版 onnxruntime==1.17.3 を指定します。
wheelが対応しない環境でエラーになった場合、別バージョンを無作為に入れず、
`python --version`, `uname -m`, `cat /etc/nv_tegra_release` の出力で環境を確認します。
GPU化にはJetPack/CUDA/cuDNNと一致したONNX Runtimeが必要です。
通常の `onnxruntime-gpu` を入れるだけでJetsonへ適合するとは限りません。
[NVIDIA Jetson対応ガイド](https://docs.ultralytics.com/guides/nvidia-jetson/) も参照してください。

## 最初は検出だけ

他のカメラアプリを閉じて、カメラのデバイスを確認します。

```bash
v4l2-ctl --list-devices
python scripts/ball_camera_api.py --device /dev/video0 \
  --detector yolo --preview-only
```

Jetsonのブラウザで `http://127.0.0.1:8080` を開きます。
球に枠が付き、JSONの `detector.class_name`, `confidence`, `bbox_xyxy` に値が入れば検出しています。
未校正時の `valid=false`, `reason=calibration_required` は正常です。
同じネットワークの別PCからは `--host 0.0.0.0` を指定しJetsonのIPへアクセスします。
終了は端末でCtrl+C。

```bash
# 小さい球を拾うため入力解像度を上げる比較
python scripts/ball_camera_api.py --device /dev/video0 \
  --detector yolo --preview-only --yolo-imgsz 960 --yolo-confidence 0.2
```

しきい値を下げると誤検出も増えます。YOLOだけで遮蔽・ブレ・小さすぎる対象が必ず検出できるわけではありません。
全画面で毎回検出し、複数候補がある場合は前回中心に近いもの（初回は最大スコア）を選びます。
これは物体IDを保証する追跡器や、見失った間を埋める運動予測ではありません。

## 距離表示

チェッカーボード等で取得したカメラ校正ファイルはそのまま使えます。
OpenCV版の「球1個で簡易合わせ」を使っていた場合は、YOLOの枠の取り方が異なるため、
同じ検出器で簡易合わせを作り直して比較してください。

```bash
# 球中心をレンズ前方1.0m、画像中央に静止。既存ファイルは上書きしない
python scripts/ball_camera_api.py --device /dev/video0 --detector yolo \
  --calibrate-distance 1.0 --diameter 0.05 \
  --output config/cameras/lifecam_yolo_rough.yaml

python scripts/ball_camera_api.py --device /dev/video0 --detector yolo \
  --calibration config/cameras/lifecam_yolo_rough.yaml --diameter 0.05
```

距離はYOLOの矩形の縦横平均を球の直径とみなして計算します。
物体の正確な輪郭ではないため、検出が安定しても距離が正確になるとは限りません。
既知の複数距離で誤差とばらつきを測定してください。シャトルへ50mm球の式をそのまま適用しません。

## API・鮮度・処理速度

`GET /api/v1/ball`, `/image.jpg`, `/health` の形式を維持し、検出器の情報を追加します。

| フィールド | 内容 |
|---|---|
| `detector.backend` | yolo_onnx / opencv_threshold |
| `detector.class_id`, `class_name` | 対象クラス |
| `detector.confidence` | モデルのクラススコア。距離精度・校正済み確率ではない |
| `detector.bbox_xyxy` | 元画像の矩形座標 |
| `detector.input_size`, `providers` | モデルへの入力サイズ・実行プロバイダ |
| `capture_fps` | カメラ読み取り完了の瞬時間隔に基づくFPS |
| `processed_fps` | 実際に処理した画像の取得時刻間隔に基づくFPS |
| `processing_ms` | 前処理・推論・後処理・距離計算。表示JPEG・撮影USB転送時間は含まない |
| `age_s` | 取得完了からの経過秒。推論中の時間も含む |

カメラ取得と推論を分離し、最新画像を1枚だけ保持します。処理待ち画像はためません。
3回連続の検出と鮮度が必要で、見失った位置や予測位置を有効として出しません。
0.3秒を超えるデータは `valid=false`, 座標nullです。
CPU推論が0.3秒を超え続ける場合は、入力解像度やGPU化を検討します。
表示のみを調査する場合は `--stale-after 1.0` で許容時間を変えられますが、
遅延が減るわけではなく、その値を高速台車の制御へそのまま使いません。

## 自分で学習したモデルへの変更

静的または動的NCHW float32、batch=1、raw出力 `[1, 4+クラス数, 候補数]` の
YOLOv8/11 detect ONNX（nms=False）を使用します。
YOLOv5のobjectness付き出力やYOLO26のend-to-end出力は本デコーダの対象外です。

```bash
python scripts/ball_camera_api.py --device /dev/video0 --detector yolo \
  --model models/my_ball.onnx --yolo-classes 0 --preview-only
```

球サイズ50mmという距離計算の前提は別です。複数種の物体を同じ直径として扱わないでください。
ROS版 `camera.launch.py` は引き続き従来OpenCV検出です。この変更はHTTP/Python認識APIに適用しています。
台車統合時はYoloDetectorをROS側から呼ぶアダプタと遅延検証を追加し、座標をTFで変換します。

## 保存画像での確認と検証結果

```bash
python scripts/yolo_ball_check.py /path/to/your_ball.jpg
```

開発PC・CPUExecutionProvider・2スレッド・入力640で、
[公開テニスボール写真](https://commons.wikimedia.org/wiki/File:Tennis_ball2.jpg)を検出できました。
1回の処理は約37ms、クラススコア約0.933。写真はWikimedia Commonsのpublic-domain表記で、Gitには含めません。
黒画像では検出なしも確認しました。モデル・画像・実行条件を変えた評価の代わりにはなりません。
Jetson、今回の50mm球、実カメラ、連続追跡、距離精度の実測は未実施です。

数値/API/既存機能のパッケージテストは57件でエラー・失敗0、既存1件skip。
分離したYOLO環境でも認識/API関連9件が通り、実モデルの結果から未校正プレビューとJPEG出力まで確認しました。
