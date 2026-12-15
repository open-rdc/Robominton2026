# ラケットなし・鳥瞰・認識画像付きのRVizスクリーンショット

この2枚は、実際に動かしたRVizウィンドウをX11の画面キャプチャで保存したものです。
画像生成、後からの合成・描き足しはしていません。ワイプはRViz内のImageパネルです。
カメラ映像そのものは既存の合成カメラfixtureで、認識はOpenCVです。
YOLO/YOLO-World/Florenceや実Webカメラでの移動実験の証拠ではありません。

| ファイル | 画面表示の距離 | 記録したodomの距離 | 記録した速度 | 認識状態 |
|---|---:|---:|---:|---|
| [approach_far.png](approach_far.png) | 約1.49m | 約1.448m | 約0.402m/s | valid=true / approaching |
| [approach_near.png](approach_near.png) | 約0.98m | 約0.927m | 約0.464m/s | valid=true / approaching |

ROS通信と描画の更新時刻に差があるため、画面表示と取得JSONは厳密に同時ではありません。
各JSONに画像の取得開始/完了時刻、カメラ画像の時刻、odom位置・速度、推定位置を残しています。

## 表示しているもの

- ラケット：`show_racket:=false` でURDFから省略。通常デモの既定はtrueのまま。
- ロボット：直径100mm・4輪固定オムニの既存モデル。
- 左上：`/mono_chase/debug_image`。赤い検出円と見かけ直径を含むsimカメラ画像。
- 白い球：直径50mmの真値マーカー。初期位置odom `[3.0,0.6,1.0]`m。
- 紫の円：画像から推定した位置の床面投影。
- 黄線：odomの台車中心と球の真値の床面投影点との水平距離。
- 橙の円：停止距離0.45m。
- 青線：odomから記録した走行済み軌跡。

距離・真値の表示補助は評価用です。追従ノードに真値を入力する構成ではありません。
グリッドは0.5m間隔です。撮影用RViz設定は
`packages/robom1_mono_chase/rviz/chase_capture.rviz` に保存しています。
撮影時にRViz上で調整した視点は画像左下のViewsにも表示されています。

## 撮影を再実行

UbuntuホストのX11/XWaylandデスクトップ上で行います。
ホストのPillow、xwininfo、X11ライブラリと、既存Foxy Dockerを使います。
再撮影は、撮影用simを停止して初期位置から起動し直してください。

### 端末1：停止状態でRVizを起動

```bash
bash scripts/foxy.sh build
MONO_THROW_CONTAINER=robominton-mono-capture bash scripts/foxy.sh chase-gui \
  enable_motion:=false debug:=true show_racket:=false \
  rviz_config:=/ws/src/Robominton2026/packages/robom1_mono_chase/rviz/chase_capture.rviz
```

### 端末2：距離・軌跡表示を追加

```bash
docker exec -d robominton-mono-capture /usr/local/bin/robominton-entrypoint \
  python3 /ws/src/Robominton2026/scripts/mono_rviz_capture_scene.py
```

### 端末3：移動して撮影

```bash
python3 scripts/capture_rviz_window.py --start-motion
```

このコマンドはRVizを前面へ出し、simの移動を許可して、約1.45m/0.95mのしきい値を通過したときに撮影します。
実機ドライバは起動しません。出力先は `docs/screenshots/` です。
別の保存先にする場合は `--output /path/to/output` を指定します。
配置だけを確認する場合は `--preview` で `benchmark_runs/rviz_capture/layout_foreground.png` に保存します。

停止するには:

```bash
docker stop robominton-mono-capture
```

ラケット省略のURDF試験を含む66件のテストで失敗0、既存の1件skipを確認しています。
