# UnitV (C++)

RCJ Rescue Maze / Eltanin 2026 の UnitV AI Camera（Kendryte K210）用プログラムです。
[Software リポジトリ](https://github.com/fujiokakomei/Software) の `unitv/main.py`（MaixPy）を C++ で書き直しました。

MaixPy は使わず、Kendryte standalone SDK の上で直接動きます（PlatformIO でビルド）。

## Python 版との違い

- **物体検出はモードAの全フレームで行います**（Python 版は2フレームに1回）
- モデルはファームウェアに埋め込んであり、起動時に2つとも読み込みます。
  SDカードは使いません。モデル切り替えの待ち（約1.7秒）や、メモリ不足による読み込み失敗もなくなります。
- Teensy とのやりとり（コマンド・応答）は同じです。状態行 (`S ...`) の項目だけ少し変わりました（下記）。

## 使い方

PlatformIO（VS Code 拡張 または `pio` コマンド）を使います。初回のビルドで K210 用のツールチェーンと SDK が自動でダウンロードされます。

```sh
pio run                 # ビルド
pio run -t upload       # UnitV に書き込み
pio device monitor      # USB のデバッグ出力を見る (115200bps)
```

書き込みポートが自動で見つからないときは `platformio.ini` に `upload_port = COM5` のように書きます。

> **注意:** 書き込むと UnitV の MaixPy ファームウェアは上書きされます。MaixPy に戻すときは kflash_gui で MaixPy のファームウェアを書き込み直してください。

### カメラ・UART の疎通テスト

旧 `unitv/camera_uart_test.py` と同じ動作のテストです。Teensy 側は `teensy4_1` の `env:unitv_uart_test` を使います。

```sh
pio run -e camera_uart_test -t upload
```

## モデル

| ファイル | 用途 | ラベル | MaixHub |
| --- | --- | --- | --- |
| `models/model1.kmodel` | モードA: 物体を探す | `ct`, `letter` | model-291041 |
| `models/model2.kmodel` | モードB: 文字を読む | `3`, `1`, `2` | なし（models_remake で学習） |

モデルを入れ替えるときは `models/` のファイルを置き換えて書き込み直します。
ラベルやアンカーが変わったときは `src/models.hpp` も直してください（MaixHub がモデルと一緒に出す `main.py` の `labels` と `anchors`）。
MaixHub の nncase 形式（kmodel v3）のモデルに対応しています。

## Teensy とのやりとり

UART1（HY2.0-4P ポート, GPIO34 = RX, GPIO35 = TX, 115200bps 8N1）。

| 向き | 内容 | 意味 |
| --- | --- | --- |
| Teensy → UnitV | `mode a` | 物体を探す（モデル1） |
| Teensy → UnitV | `mode t` | 旋回中に物体を探す（モデル1。found を出す範囲を 64 < cy < 160 に広げる） |
| Teensy → UnitV | `mode b` | 見つけた物体を判定する |
| Teensy → UnitV | `mode c` | 待機 |
| UnitV → Teensy | `found` | モードAで物体の中心の高さが 100 < cy < 124（`mode t` では 64 < cy < 160）に来た（以後 `mode b` まで送らない） |
| UnitV → Teensy | `0` / `1` / `2` / `-1` | モードBの結果。投下するキット数。`-1` は被災者ではない |
| UnitV → Teensy | `S ...` | 状態行（Teensy では print されるだけ） |

モードBでの判定:

- 文字 (`letter`) で found を出したとき: モデル2で最大3フレーム読み、`2`→`0`, `3`→`1`, `1`→`2`、読めなければ `-1`
- Cognitive Target (`ct`) のとき: モデルを使わずに5つのリングの色を読む（`src/cognitive_target.cpp`）

1秒ごとの状態行（値は例）:

```
S mode=A fps=14.8 det=ct:0.85 reply=- err=0 kpu=21ms
```

`fps` は1秒あたりに処理したフレーム数、`kpu` は直前の推論にかかった時間です。
Python 版の `mem` / `heap` / `m2` は MicroPython のメモリやモデル読み込みのための項目だったのでなくしました。
起動時には `boot model1 ok ...`, `boot model2 ok ...`, `boot camera ok (id=7742)`, `boot ok` を送ります。

## ファイル構成

```
platformio.ini            ビルド設定（env:unitv = 本番, env:camera_uart_test = 疎通テスト）
models/                   埋め込むモデル
scripts/kflash_auto_board.py  書き込み時に kflash にボード種類を自動判定させる
src/main.cpp              モードA/B/C の処理と Teensy とのやりとり
src/camera.*              OV7740 カメラと K210 の DVP（画像の取り込み）
src/yolo_detector.*       KPU で YOLOv2 を動かす（MaixPy の kpu.run_yolo2 と同じ後処理）
src/cognitive_target.*    Cognitive Target のリングの色の読み取り
src/uart_link.*           Teensy との UART
src/models.S / models.hpp モデルの埋め込みとラベル・アンカー
src/board.*               クロック・IO電圧などの初期化
src/test/                 疎通テスト
```

## 画像について

カメラ (OV7740) と画像の取り込みは MaixPy の
`sensor.reset()`, `set_pixformat(RGB565)`, `set_framesize(QVGA)`, `set_windowing((224, 224))` と同じ設定にしています。
センサーは 320x240 を出力し、K210 がその左上の 224x224 を取り込みます（MaixPy のソースを読む限り、OV7740 では MaixPy も同じ処理です）。

OV7740 の初期化レジスタは MaixPy（元は OpenMV, MIT License, Copyright (c) 2013/2014 Ibrahim Abdelkader）の `ov7740.c` の値を使っています。
