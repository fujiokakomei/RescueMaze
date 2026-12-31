# Mapping

RCJ Rescue Maze / Eltanin 2026 のマッピングと探索のライブラリです（Teensy 4.1 用）。
[Software リポジトリ](https://github.com/fujiokakomei/Software) の `teensy4_1` にある `Mapping.cpp` と `SearchApp.cpp` を書き直しました。

- 地図は固定サイズの配列だけで持ち、**ヒープ（malloc / new）を使いません**
- 1タイル 4 バイト + 辺の記録 1 バイト。512 タイル分で `MazeMapper` 全体が **4,172 バイト**（経路探索の作業領域込み）
- **何階でも**（スタートの階から上へ 7 階、下へ 8 階まで）、**数タイル分ある坂・階段**も地図にできます
- Arduino に依存しないので、PC でもテストできます

## 階と坂・階段

- 階の番号は、**スタートした階が 0**、1つ上の階が `+1`、1つ下の階が `-1` です（`-8`〜`7`）。
  坂・階段を上ったら `+1`、下ったら `-1` の階へ移ります。上の階・下の階がいくつあってもかまいません。
- どの階も同じ座標（スタートのタイルが `(0, 0)`、1 タイル = 1）で表します。
- 坂と階段は、地図の上ではどちらも「別の階へつながる通路」です。
  `from` のタイルから `dir` へ進むと、坂・階段のタイルが `tiles` 枚並んでいて、`tiles + 1` マス先の別の階に着きます。

```
  1 階        (0,3) ← 着く
               |
  坂のタイル  (0,2) /   tiles = 2 なら、坂のタイルは (0,1) と (0,2)。
              (0,1) /   どちらの階でも「坂」として記録し、横からは出入りしない
               |
  0 階        (0,0) ← from（dir = NORTH）
```

```cpp
// 前進中に坂を見つけて、通り抜けた（上った）とき
const FloorPosition exit = mazeMapper.addSlope(robotPose.position(), robotPose.dir,
                                               robotPose.floor + 1,      // 下ったなら - 1
                                               tiles,                    // 坂のタイル数（1 以上）
                                               SlopeKind::Ramp);         // 階段なら SlopeKind::Stairs
```

登録済みの坂・階段を通るときは、`SearchResult` の `nextIsSlope` が `true` になり、
`slopeTiles`（タイル数）と `slopeKind`（坂か階段か）で、どんな坂・階段を通るかが分かります。
経路のコストは坂・階段のタイル数に比例する（1 タイルあたり 200）ので、長い坂ほど避けます。

## 旧版からの変更

### 直したバグ

1. **坂を通り抜けた先で、坂の方向のマスが「未探索」になっていた。**
   坂の上端（下端）のタイルから見て坂の方向にある、同じ階のマスを普通のタイルとして扱っていたため、
   ロボットがそこを探索しようとして普通の前進で坂へ戻り、同じ坂を2回目として登録していました。
   今は坂のタイルを両方の階で「坂」として記録し、坂の入口・出口からしか出入りしません。
2. **登録済みの坂を上の階側から通ると、坂のタイルを今の階の地図に書き込んでいた**（`main.cpp` の `updatePoseAfterSlope()`）。
   その先が未探索になって、坂を往復する原因になっていました。今は坂を通ったら、地図に記録してある坂の反対側へ移るだけです。
3. **行けない未探索タイルが残ると、探索が終わらなかった。**
   最短経路が見つからないとき、右手法で空いている方へ進み続けるので、同じところを往復して帰還に入りませんでした。
   今は行ける未探索タイルがなければ探索を終えて帰還します。
4. `setWall()` が壁の向こう側（迷路の外も）にセルを作っていた。
5. `isMazeClosed()` が同じ未探索タイルを何度もリストに入れ、そのたびに最短経路を計算していた。
6. 階の番号の範囲チェックがなく、範囲外の階を渡すと配列の外を読み書きしていた（`cell()`, `findCell()` など）。
7. `relativeToAbsolute()` に負の相対方向を渡すと負の値を返していた。
8. `markCheckpoint(..., false)` でも「最後のチェックポイント」を書き換えていた（しかもどこからも使われていなかったので削除）。
9. 経路のコストが、`SearchApp` の `pathCost()` とダイクストラ法で、坂のところだけ食い違っていた。

増えた動き:

- 地図がいっぱいになりそうなときは、そこで探索をやめてスタートへ帰ります（行ったタイルは全部地図にあるので帰れます）。
- 旧版は階が 0 と 1 の2つだけで、坂はいつも1タイルでした。今は何階でも、数タイル分ある坂・階段でも地図にできます。

### 軽量化

| | 旧版 | 新版 |
| --- | --- | --- |
| 1タイルの大きさ | `Cell` 28 B + `std::map` のノード = 52 B（+ malloc の管理領域）| 4 B |
| 地図に入るタイル | 行ったタイル + その4方向の隣（壁の向こうも）| 行ったタイル・黒・赤・坂のタイルだけ |
| 一番近い未探索タイルを探す | 未探索タイル1つごとにダイクストラ法（`std::map` 2つ + `priority_queue` をそのたびにヒープに確保）| ダイクストラ法1回。作業領域は固定（1タイル 3 B）|
| ヒープ | 使う | 使わない |
| メモリ | 地図の広さで増える（計算値: 200 タイルで地図だけ約 12 KB、さらに経路探索のたびに約 18 KB を確保・解放）| 固定 4,172 B |

`teensy4_1` を新版に差し替えてビルドしたときの `teensy_size` の比較（実測）:

| | 旧版 | 新版 |
| --- | --- | --- |
| RAM1 code（Teensy 4.1 はプログラムも RAM1 に置く）| 113,004 B | 73,000 B |
| RAM1 variables | 24,736 B | 23,168 B |
| RAM1 free for local variables | 368,480 B | **402,816 B（+34 KB）** |
| FLASH code | 115,924 B | 75,916 B |

`std::map` / `std::vector` / `std::priority_queue`（と `map::at()` の例外処理）を使わなくなったので、プログラム自体も小さくなっています。
旧版はこれに加えて、走行中にヒープ（RAM2）を使っていました。

経路探索は O(N²)（N = 地図のタイル数）ですが、追加のメモリがいりません。
511 タイルの地図で1回 0.34 ms（PC で計測）。Teensy 4.1 ではまだ計測していません（サンプルを書き込むと時間が表示されます）。

### API の変更（リファクタリング）

| 旧版 | 新版 |
| --- | --- |
| `searchapp::searchApp` | `rcj_maze::Explorer` |
| `searchapp::SearchResult`, `searchapp::SearchMove` | `rcj_maze::SearchResult`, `rcj_maze::SearchMove`（中身は同じ）|
| `decideNextMove(map, pose, walls, frontIsSlope)` | `decideNextMove(map, pose, walls)`（`frontIsSlope` は常に `false` だったので削除）|
| `decideReturnWay(map, pose, returnWay)`（経路全体を `std::vector` で返す）| `decideReturnMove(map, pose)`（次の1マス。1マスごとに作り直す）|
| `cell()` で `Cell&` を取って書き換える | `findCell()` は読み取り専用。書き換えは `markDropped()` などの関数で |
| `markRampUp()`, `markRampDown()`, `markSlope()` | `addSlope(from, dir, toFloor, tiles, kind)`（坂・階段を通り抜けた先のタイルを返す）|
| `Cell::hasFloorLink`, `linkedFloor`, `linkedX`, `linkedY`, `floorLinkDirection` | 坂・階段は `Slope` の表に記録（`findSlope()`, `adjacent()`）|
| 階は 0 と 1（`kFloorCount = 2`）| 階はスタートが 0 で、上が +1、下が -1（-8〜7）|
| `shortestPath()`（`std::vector` を返す）| `shortestPath(start, goal, path, maxLength)`（配列に書き込む）、`nextStepTo()`, `nextStepToUnexplored()` |
| `isMazeClosed()`, `floorMap()`, `getNextCell()` など | `isUnexplored()`, `stepFrom()`, `adjacent()` |
| `FloorPosition`（`int` × 3 = 12 B）| `FloorPosition`（`int8_t` × 3 = 3 B）|

方向の計算（`rotate()`, `opposite()`, `relativeToAbsolute()`, `absoluteToRelative()`, `deltaX()`, `deltaY()`, `directionFromDelta()`）は `MazeTypes.hpp` にまとめました。
`MazeMapper::moveForward()` などは今までどおり使えます。

## ファイル

| ファイル | 内容 |
| --- | --- |
| `src/MazeTypes.hpp` | 方向・座標・`RobotPose`・`Step` |
| `src/Mapping.hpp`, `src/Mapping.cpp` | 地図（`MazeMapper`）と経路探索 |
| `src/Explorer.hpp`, `src/Explorer.cpp` | 探索の判断（旧 `SearchApp`）。右手法 + 一番近い未探索タイル |
| `src/FornaxExplorer.hpp`, `src/FornaxExplorer.cpp` | 探索の判断（note の記事「Fornax 迷路探索アルゴリズム解説」の方式）。`Explorer` と同じ呼び方 |
| `src/MapPrinter.hpp` | 地図を文字で表示する（デバッグ用）|
| `src/MazeSimulator.hpp` | 文字で書いた仮想迷路。実機なしで探索から帰還までを試せる |
| `examples/simulation/main.cpp` | 仮想迷路を探索して、結果を USB シリアルに表示するサンプル |
| `test/test_mapping/test_main.cpp` | テスト（Unity）|

ヘッダだけの `MapPrinter.hpp` と `MazeSimulator.hpp` は、include しなければファームウェアに入りません。

## ロボットのファームウェア（../teensy）で使う

`teensy/platformio.ini` の `lib_deps` で読み込んでいます。

```ini
lib_deps =
	RcjMazeMapping=symlink://../mapping
```

LiDAR 版の機体のために追加したもの:

| 追加 | 内容 |
| --- | --- |
| `Cell::isBlocked`, `markBlocked()` | 障害物で通れないタイル。黒タイルと同じく、経路に使わず探索の目的地にもしない（地図の表示は `X`） |
| `markObstacle(from, dir)`, `isNoPass()` | `from` から `dir` へ障害物で進めなかった。行ったことのないタイルなら `markBlocked()` と同じ。行ったことのあるタイルや坂の先なら、その間だけを通れないことにする（タイルごとふさぐと帰り道がなくなるため） |
| `markPassed(from, dir)` | `from` から `dir` へ進めた。障害物の印を消し、「前に通れた所」として覚える。障害物の印がついても、ほかに道がなければもう一度試す |
| `knownWall(position, dir)` | その辺の壁について地図で分かっていること（1: ある, 0: ない, -1: 分からない）。そのタイルか、隣のタイル（同じ階）に行っていれば分かる。LiDAR で見た壁と比べて、地図のずれを見つけるのに使う |

## Fornax 方式の探索（FornaxExplorer）

[note の記事「Fornax 迷路探索アルゴリズム解説」](https://note.com/sabamiso_rrsc/n/n06c5941bd80f)（さばみそ, 2024）の方式です。
`Explorer` と同じ `decideNextMove()` / `decideReturnMove()` で使えます。

1. 隣のタイルのうち、訪問回数が一番少ないところへ進む。同じなら 前 > 左 > 右 > 後（直進優先）
2. 3 方向がふさがっているタイルを壁とみなす（行き止まり）。変化がなくなるまで繰り返す
3. 未探索タイル同士と今いるタイルを結ぶ最短経路に使われない、行ったことのあるタイルを壁とみなす（フローティングウォール対策）

未探索タイルがなくなったら `finished` です。坂・階段は通り抜けた先を隣のタイルとして扱います。
`Explorer` と違って訪問回数を覚えるので、約 10 KB の状態を持ちます。地図を `clear()` したら `reset()` を呼んでください
（`decideNextMove()` は、地図が空なら自分で `reset()` します）。

```cpp
rcj_maze::FornaxExplorer fornax;              // static に置く（約 10 KB）
rcj_maze::FornaxExplorer::Options options;
options.shortcutWhenVisited = false;          // true: 隣が全部行ったことのあるタイルなら、一番近い未探索タイルへ最短経路
fornax.setOptions(options);
const SearchResult next = fornax.decideNextMove(mazeMapper, robotPose, walls);
```

仮想迷路で `Explorer` と比べると（移動 1.8 秒・90 度回転 0.9 秒として、1000 個）、記事どおりで 2〜6% 長く、
`shortcutWhenVisited = true` で 0.4〜1% 長い結果でした。`sim::runWith(explorer, world, mazeMapper)` で、
どちらの探索でもシミュレーションできます。

| マクロ | 既定値 | 内容 |
| --- | --- | --- |
| `RCJ_MAZE_MAX_FRONTIER` | 128 | 一度に覚えておける未探索タイルの数。超えたら 2. と 3. を休む |

## 容量の設定

`platformio.ini` の `build_flags` で変えられます（例: `-D RCJ_MAZE_MAX_CELLS=300`）。

| マクロ | 既定値 | 内容 |
| --- | --- | --- |
| `RCJ_MAZE_MAX_CELLS` | 512 | 地図に記録できるタイル数（全フロア合計）。1つあたり 7 B（地図 4 B + 経路探索 3 B）|
| `RCJ_MAZE_MAX_SLOPES` | 8 | 記録できる坂・階段の数。1つあたり 9 B |
| `RCJ_MAZE_MAX_SLOPE_TILES` | 4 | 1つの坂・階段のタイル数として想定する最大値。見つけた坂を記録できるように、地図の空きをこの分（2 階分）残して探索をやめる（これより長い坂も、空きがあれば記録できる）|

地図に入るのは「行ったタイル」「黒・赤のタイル」「坂・階段のタイル（1つの坂で タイル数 × 2）」だけです。
階の数の設定はありません（旧版の `RCJ_MAZE_FLOOR_COUNT` はなくなりました）。

## サンプルとテスト

```sh
pio run -e simulation -t upload   # 仮想迷路を探索するサンプルを Teensy に書き込む
pio device monitor                # 結果を見る (115200bps)
pio test -e teensy41              # テストを Teensy で実行
pio test -e native                # テストを PC で実行（gcc / g++ が必要）
```

テストには、ランダムに作った 200 個の迷路（1〜4 階建て・1〜3 タイルの坂と階段・黒・赤・青・チェックポイントあり、
スタートの階もランダム）を探索してスタートへ帰り、
「行けるタイルを全部回ったか」「壁にぶつかる移動をしなかったか」「同じ坂を2回見つけなかったか」を確かめるものも入っています。
PC では `-D RANDOM_MAZE_COUNT=5000` のようにすると、もっと多くの迷路で試せます（5,000 個で確認済み）。

### 仮想迷路の書き方

```cpp
#include "MazeSimulator.hpp"

const char *const floor0[] = {
    "+-+-+-+",   // タイルの間の '-' '|' が壁、' ' が通路
    "|  B  |",   // ' ' 普通, 'S' スタート, '#' 黒, 'R' 赤, 'B' 青, 'C' チェックポイント, '/' 坂
    "+ +-+ +",
    "|S    |",
    "+-+-+-+",
};
const char *const *const floors[] = {floor0};
rcj_maze::sim::World world(floors, 1, 5);
rcj_maze::sim::RunResult result = rcj_maze::sim::run(world, mazeMapper);
```

2 階以上のときは、階を**下の階から順に**並べます。`'S'` のある階が 0 階です。
坂・階段は `SlopeSpec` で指定し、坂のタイルはつながっている両方の階で `'/'` と書きます。

```cpp
const char *const *const floors[] = {below, start, above};   // -1 階, 0 階（'S' がある）, 1 階
const rcj_maze::sim::SlopeSpec slopes[] = {
    // 最初の坂のタイル (x, y), 入る側の階, 向き, 出る側の階, タイル数, 種類
    {0, 1, 0, NORTH, 1, 2, SlopeKind::Ramp},     // (0, 0) から北へ 2 タイルの坂を上ると 1 階の (0, 3)
    {2, 1, 0, EAST, -1, 3, SlopeKind::Stairs},   // (1, 1) から東へ 3 タイルの階段を下りると -1 階の (5, 1)
};
rcj_maze::sim::World world(floors, 3, 11, slopes, 2);
```

サンプル（`examples/simulation/main.cpp`）は、この 3 階の迷路を探索します。

### 地図をシリアルに表示する

```cpp
#include "MapPrinter.hpp"

rcj_maze::printMap(mazeMapper, robotPose.floor,
                   [](const char *line, void *) { Serial.println(line); }, nullptr, &robotPose);
```

## 注意

- 坂・階段の長さ（タイル数）は、ロボットが測った値をそのまま使います。測りまちがえると、坂の先の階の座標がずれます。
  同じ坂を反対側から通ったときは、最初に記録した長さを使います。
- 坂・階段を見つけて、上ったか下ったか・何タイルかを測るのはロボットのファームウェア（`teensy/src/core/SlopeTracker.hpp`）です。
- `Software/teensy4_1/tools/mapping_gui.html` は旧版の API 用なので、このリポジトリには移していません。
