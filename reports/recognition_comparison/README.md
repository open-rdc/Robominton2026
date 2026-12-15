# OpenCV・YOLO・Florence-2のsim認識比較

**これは現在のsim画像に対するオフライン比較です。Jetsonや実カメラでの認識率・速度ではありません。**
`robom1_mono_chase` の画像生成を純粋関数へ共通化し、ROS fixtureと同じ描画を使って評価しました。
3方式でロボットを動かす閉ループ比較ではなく、同じ保存画像を処理する比較です。

## 実測結果

球あり48枚、球なし12枚、計60枚。640×480、球直径50mm。
CPUはIntel Core i7-14700F、YOLOとFlorenceは2スレッド、OpenCVは1スレッド。
処理時間はモデル準備・ウォームアップ・ファイル読込を除いた1画像の中央値です。

| 方式 | 中心を捉えた球あり画像 | 枠のIoU≥0.5で一致 | 球なし画像での誤検出 | 中央処理時間 | 処理スループット |
|---|---:|---:|---:|---:|---:|
| OpenCVしきい値＋輪郭 | 34/48（70.8%） | 33/48（68.8%） | 4/12（33.3%） | 0.198ms | 約5090画像/秒 |
| テニスボール専用YOLOv8 | 0/48 | 0/48 | 0/12 | 35.55ms | 約28.0画像/秒 |
| Florence-2-base-ft | 48/48（100%） | 32/48（66.7%） | 12/12（100%） | 2043ms | 約0.49画像/秒 |

- 「中心を捉える」：予測中心が正解の球の半径以内にある。
- 「枠の一致」：予測矩形と正解矩形のIoUが0.5以上。球の大きさが合うかも評価する。
- 球なしの誤検出率は、対象がないのに候補を返した画像数/12。
- スループットはオフラインの処理時間平均の逆数。カメラの取得FPSやロボット応答速度ではない。
- OpenCVだけが全画像で33.3ms以内に処理。YOLO/Florenceは今回のCPU条件で全画像が33.3ms超。

![比較グラフ](comparison.png)

## 条件ごとの枠一致数

| 条件 | 球あり画像数 | OpenCV | YOLO | Florence-2 |
|---|---:|---:|---:|---:|
| 通常の白い球・背景単色 | 18 | 18 | 0 | 12 |
| 画像全体を0.55倍へ暗くしたもの | 6 | 0 | 0 | 4 |
| 横方向9pxのブレを加えたもの | 6 | 3 | 0 | 3 |
| 白い四角い物体を追加 | 6 | 0 | 0 | 4 |
| 投射球の軌道上の12位置 | 12 | 12 | 0 | 9 |

通常画像はカメラ前方の奥行き0.7/1/2/3/4/5m、左右3位置。
投射は従来の重力モデルの軌道を12点で標本化し、下向き0.6rad・焦点距離250pxで描画。
それ以外の焦点距離は500pxです。負例は無地4枚・白四角4枚・軽いノイズ4枚。
同じ画像バイト列を全方式へ入力し、画像ハッシュと正解位置をdataset.jsonに記録しています。
全方式で前フレームの状態を使わず、1画像ごとに独立して判定しています。
制御で利用する候補を1個選ぶ比較とし、OpenCVは最大輪郭、YOLOは最大スコア、
Florenceは出力順で最初に条件へ合う枠を使います。正解位置を使って候補を選んでいません。
OpenCVの既存APIにある前回位置周辺のROI探索を使った連続追跡とは条件が異なります。

## 結果の読み方

### OpenCV

通常の白い球と投射位置では全枚数の枠が一致しました。
ただし、simは単色背景へ白い円を描くため、この検出方法に有利です。
暗くするとしきい値から外れ、白四角があると大きい輪郭を球として選んでしまいました。
実物の背景・光・ブレを含めた認識性能の証明にはなりません。

### YOLO

使用モデルは [Maxwelli/tennis-ball-detection](https://huggingface.co/Maxwelli/tennis-ball-detection)、
ONNX SHA256 `0020f0356923712947d223fcbbe053748ee862f5642c963041a6dc67ca8f910d`。
入力640×640、しきい値0.25、CPUExecutionProvider、既存の単眼APIと同じデコーダを使用。
**YOLO-Worldや、今回の白い球を追加学習したモデルではありません。**

simの単純な白い円では検出候補を返しませんでした。
対照として [公開テニスボール写真](https://commons.wikimedia.org/wiki/File:Tennis_ball2.jpg)では
スコア約0.933、約37.5msで検出できました（yolo_reference_control.json）。
写真は元ページのpublic-domain表記を参照し、このリポジトリには再収録していません。
今回の0%を「実物の球も検出できない」と一般化することはできません。
描画・対象・大きさの違いを含むため、実画像や写実的なsimで再評価します。

### Florence-2

[Microsoft公式Florence-2-base-ft](https://huggingface.co/microsoft/Florence-2-base-ft)、
revision `f6c1a25888ffc1d945ee8a1a77ac833c7303d46e`。
タスクは `<CAPTION_TO_PHRASE_GROUNDING>`、固定テキスト `a ball`。
CPU float32、greedy生成（num_beams=1、max_new_tokens=256）。今回、生成上限へ達した画像はありません。
一般的な物体検出 `<OD>` と同じ条件ではありません。設定した対象の位置を問い合わせる方式です。

48枚すべてで中心位置は捉えましたが、遠くの小さい球に対して枠を大きく返す場合がありました。
球がない無地画像に画像全体の枠を返すなど、負例12枚すべてに候補を返しました。
「球があるか」をこの出力だけで判断すると誤動作につながります。
また、このCPUでは約2秒/画像なので、高速な球の追従にそのまま使える速度ではありません。
GPU/Jetsonでの速度や、別のモデル・プロンプトでの結果は未測定です。

## 距離・位置推定

検出した矩形や輪郭の直径を、全方式共通の `locate_ball` と正確なK・歪み0へ渡しました。
位置RMSEはカメラ光学座標XYZの誤差ノルムから計算しています。

| 方式 | 枠一致した画像だけの3次元位置RMSE | 評価画像数 |
|---|---:|---:|
| OpenCV | 約0.193m | 33 |
| YOLO | 算出不可 | 0 |
| Florence-2 | 約0.488m | 32 |

各方式で一致した画像集合が異なるため、この表だけで距離精度の優劣を断定しません。
推定の平滑化は使っていません。遠い小さい球では数画素の違いが距離の大きな誤差になります。
以前の静止球接近試験の約0.03mとは、距離範囲・条件・評価方法が異なります。

## 何が分かり、何がまだ分からないか

今のsimでは、OpenCVによる基本的な推定・制御の動作確認はできています。
学習済みモデルの実物に対する認識率や、高速球の追跡性能をこの60枚から決めることはできません。
映像の連続性を使った追跡、見失い補間、落下地点予測、3方式の閉ループ移動比較は今回の評価対象外です。
同一の実カメラ映像でも比較し、必要なら実際の球・背景・ブレを含む画像で専用YOLOを追加学習する段階です。

## 再実行（開発PCのCPU環境）

Jetsonではなく、Ubuntu 22.04/amd64のオフライン検証用環境の例です。
既存のROS用PythonやJetsonの動作済み仮想環境へ依存を混在させないでください。

```bash
python3 -m venv --system-site-packages .venv-yolo
.venv-yolo/bin/python -m pip install torch==2.5.1 torchvision==0.20.1 \
  --index-url https://download.pytorch.org/whl/cpu
.venv-yolo/bin/python -m pip install -r requirements-recognition-benchmark.txt \
  opencv-python==4.10.0.84
.venv-yolo/bin/python scripts/download_ball_model.py
.venv-yolo/bin/python scripts/download_florence_model.py
.venv-yolo/bin/python scripts/recognition_benchmark.py
.venv-yolo/bin/python scripts/recognition_benchmark_report.py
```

Florenceは固定したMicrosoft公式コードをtrust_remote_codeで読み込みます。
Transformers 4.41.2のimport探索が条件付きのflash_attnも必須扱いするため、
CPUアダプタはそのファイルの依存探索だけからflash_attnを除外し、eager attentionで実行します。
モデルの重み・出力処理を変更していません。

raw画像はbenchmark_runs/、モデルはmodels/に置き、Gitでは共有しません。
共有する結果はsummary.json・rows.json・dataset.json・metrics.csvです。
rows.jsonにはFlorenceの生成文字列・元の検出枠も記録しています。

[検出例](examples.jpg)は左から正解・OpenCV・YOLO・Florence-2。
上から通常2m、通常4m、暗い球、白四角あり、投射、球なしの画像です。
緑は正解、橙は予測枠。画像例では小さい球が表示上さらに縮小されています。

画像生成・集計・既存パッケージの最終テストは65件で失敗0、既存1件skip。
共通化後のOpenCV閉ループ試験（静止カラー球・低速移動モノクロ球）も通過し、
位置RMSE約0.027/0.029m、最終距離約0.451/0.470mでした。
これは本表の独立画像比較とは別の検証です。
