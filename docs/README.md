# 設計資料

最初の環境構築・チーム共有手順は [Foxy Dockerの使い方](docker_foxy.md) を参照してください。

- [monocular_chase.md](monocular_chase.md): 単眼50mm球の位置推定と台車追従。
- [ボール追従・軌道予測の認識方式](ball_detection_selection.md)
- [shuttle_estimation.md](shuttle_estimation.md): カメラ・LiDARによる位置/軌道推定、比較試験、制約。
- [simulation.md](simulation.md): sim起動・手動操作・トピック・制約。
- [original_readme.md](original_readme.md): 友人のリポジトリの元のREADME。
- `specification.md`（今後追加）: 台車寸法、センサ仕様、座標系、速度上限、通信仕様。
- `wiring.md`（今後追加）: 電源、モータ、エンコーダ、カメラ、LiDARの配線とピン番号。
- `roles.md`（今後追加）: 担当者、担当パッケージ、ノード間インターフェース。

実装コードは `../packages/` に置き、ここにはチームで共有する設計情報を記述します。
現在のsimと実機用ノードは、`/cmd_vel`、`/odom`、`/camera/image_raw`、`/scan` などの
ROSトピックで接続・置換できます。自動追従デモは正解座標を使うため、認識ノードの
開発時は `demo:=false` で起動してください。
