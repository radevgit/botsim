# botsim

移動ロボット（AMR、AGV、フォークリフト）のための倉庫フリートシミュレーター。実機のロボットをつなぐ前に、フリートのロジックを試せます。

- ジョブの割り当て、交通制御、充電
- VDA 5050 LIF レイアウト
- 複数フロア、ロボットはエレベーターに乗って移動
- ヘッドレス実行、12 時間分の倉庫作業を数分で
- スループット、待ち時間、デッドロック、衝突で評価
- ビューアーで再生、または動画として書き出し

![シミュレートされた倉庫のロボット](docs/img/warehouse.gif)

動画：[より複雑な倉庫での実行、6:40](https://www.youtube.com/watch?v=WVp4MgZwQKg)

```text
12 h run, 90 robots, mixed fleet
jobs offered   10,836  (about 900 per hour, 3x what the fleet can carry)
jobs done       3,130
collisions          0
deadlocks           3  (25 to 60 s each, all resolved)
```

## VDA 5050

- レイアウト：LIF ファイル
- メッセージ：標準の VDA 5050 3.0.1、独自フィールドなし、公式スキーマで検証済み
- MQTT：シナリオに `[mqtt]` セクションがあると、実行はお使いのブローカー経由になります（[MQTT の詳細](crates/mqtt/README.md)）
- 独自のフリートコントローラー：`[mqtt]` に `fleet = "external"` を指定すると、ここではロボットだけが動き、お使いのコントローラーが VDA 5050 3.0.1 でロボットを制御します。`version = "2.1"` を指定すると 2.1 を使います（例：`scenarios/mqtt/ring_robots_only.toml`）

## クイックスタート

Rust 1.95 以降が必要です。

```sh
# run a scenario, print a JSON summary
cargo run --release -p botsim -- scenarios/ring/ring_jobs.toml

# check a layout without simulating
cargo run --release -p botsim-check -- scenarios/warehouse4/warehouse4.toml

# record a run and watch it
cargo run --release -p botsim -- --record run.botrec scenarios/warehouse/warehouse.toml
cargo run --release -p botsim-viewer -- run.botrec
```

## 実行のしくみ

```mermaid
flowchart LR
    scenario["シナリオファイル<br/>レイアウト、ロボット、ジョブ"] --> run

    subgraph run["botsim"]
        sim["シミュレーター<br/>ロボット、ドア、エレベーター"] -->|状態| controller["フリートコントローラー<br/>ジョブ、経路、交通"]
        controller -->|オーダー| sim
    end

    broker["MQTT ブローカー<br/>VDA 5050 メッセージ"]
    sim <-.->|"[mqtt] 使用時"| broker
    broker <-.->|"[mqtt] 使用時"| controller

    run --> summary["サマリー (JSON)"]
    run --> recording["記録ファイル"]
    recording --> viewer["再生ビューアー"]
```

## ワークスペース

<pre>
botsim/
├── crates/
│   ├── <a href="crates/model">model/</a>         レイアウトグラフ、ロボットの種類、経路と安全の幾何
│   ├── <a href="crates/link">link/</a>          簡潔なメッセージ：フリートサーバー、ロボット、ドア、エレベーター
│   ├── <a href="crates/vda">vda/</a>           link と VDA 5050 メッセージの間の変換
│   ├── <a href="crates/mqtt">mqtt/</a>          それらのメッセージを MQTT ブローカー経由で送る
│   ├── <a href="crates/sim">sim/</a>           シミュレーター：ワールド、ロボット、オーダー、衝突、ジョブ
│   ├── <a href="crates/crowd">crowd/</a>         ロボットの間を決まった経路で歩く人々
│   ├── <a href="crates/scenario">scenario/</a>      シナリオファイル（TOML）：種類、チェック、含まれるファイル
│   ├── <a href="crates/router">router/</a>        レイアウトグラフ上の経路探索
│   ├── <a href="crates/dispatcher">dispatcher/</a>    ロボットへのジョブ割り当て、充電と待機の移動
│   ├── <a href="crates/server">server/</a>        フリートサーバー：制御ループ、交通ルールの差し込み口、
│   │                  交通アダプター
│   ├── <a href="crates/baseline">baseline/</a>      先着順の交通ルール、基準として保持
│   ├── <a href="crates/traffic">traffic/</a>       共有地点での通過順序（policy = "traffic"）
│   ├── <a href="crates/space">space/</a>         ロボットの掃引外形と競合マップ
│   ├── <a href="crates/layout">layout/</a>        チェッカーとサーバーのためのレイアウト解析
│   ├── <a href="crates/runner">runner/</a>        コマンドライン、JSON サマリー；サーバーと
│   │                  シミュレーターをつなぐ（パッケージ botsim）
│   ├── <a href="crates/check">check/</a>         静的レイアウトチェッカー（チェック項目はその README を参照）
│   ├── <a href="crates/record">record/</a>        実行の記録ファイル（バイナリ）
│   ├── <a href="crates/analysis">analysis/</a>      実行後に記録ファイルから作るレポート
│   ├── <a href="crates/replay">replay/</a>        フリートサーバーの入力の記録と再生
│   ├── <a href="crates/export">export/</a>        動画用の PNG フレーム、レイアウトジェネレーター
│   └── <a href="crates/viewer">viewer/</a>        再生ウィンドウ、チェックのオーバーレイ、利用ヒートマップ
└── <a href="scenarios">scenarios/</a>         サンプルのシナリオとレイアウト、レイアウトごとに 1 フォルダ
                       （ロボットの factsheet は robots/）
</pre>

各 crate のパッケージ名は `botsim-<フォルダ名>` です。runner だけは `botsim` です。

詳細：[シナリオファイル](crates/scenario/README.md)、[ルール](docs/rules.md)、
[実行](crates/runner/README.md)、[チェック](crates/check/README.md)、
[競合マップ](crates/space/README.md)、[ビューアー](crates/viewer/README.md)、
[動画](crates/export/README.md)。

## ライセンス

MIT
