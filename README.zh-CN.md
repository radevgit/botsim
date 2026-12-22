# botsim

移动机器人（AMR、AGV、叉车）的仓库车队模拟器。在接入真实机器人之前，先测试你的车队逻辑。

- 任务调度、交通管制和充电
- VDA 5050 LIF 布局
- 多个楼层，机器人可乘电梯
- 无界面运行，几分钟模拟 12 小时的仓库作业
- 以吞吐量、等待、死锁和碰撞来衡量
- 在查看器中回放，或导出为视频

![模拟仓库中的机器人](docs/img/warehouse.gif)

视频：[在更复杂的仓库中的一次运行，6:40](https://www.youtube.com/watch?v=WVp4MgZwQKg)

```text
12 h run, 90 robots, mixed fleet
jobs offered   10,836  (about 900 per hour, 3x what the fleet can carry)
jobs done       3,130
collisions          0
deadlocks           3  (25 to 60 s each, all resolved)
```

## VDA 5050

- 布局：LIF 文件
- 消息：标准 VDA 5050 3.0.1，无自定义字段，已对照官方 schema 检查
- MQTT：场景文件中有 `[mqtt]` 段时，运行会经过你的 broker（[MQTT 详情](crates/mqtt/README.md)）
- 你自己的车队控制器：在 `[mqtt]` 中设置 `fleet = "external"` 后，这里只运行机器人，由你的控制器通过 VDA 5050 3.0.1 驱动它们；设置 `version = "2.1"` 则使用 2.1（示例：`scenarios/mqtt/ring_robots_only.toml`）

## 快速开始

需要 Rust 1.95 或更高版本。

```sh
# run a scenario, print a JSON summary
cargo run --release -p botsim -- scenarios/ring/ring_jobs.toml

# check a layout without simulating
cargo run --release -p botsim-check -- scenarios/warehouse4/warehouse4.toml

# record a run and watch it
cargo run --release -p botsim -- --record run.botrec scenarios/warehouse/warehouse.toml
cargo run --release -p botsim-viewer -- run.botrec
```

## 运行的工作方式

```mermaid
flowchart LR
    scenario["场景文件<br/>布局、机器人、任务"] --> run

    subgraph run["botsim"]
        sim["模拟器<br/>机器人、门、电梯"] -->|状态| controller["车队控制器<br/>任务、路线、交通"]
        controller -->|订单| sim
    end

    broker["MQTT broker<br/>VDA 5050 消息"]
    sim <-.->|"有 [mqtt] 时"| broker
    broker <-.->|"有 [mqtt] 时"| controller

    run --> summary["摘要（JSON）"]
    run --> recording["录制文件"]
    recording --> viewer["回放查看器"]
```

## 工作区

<pre>
botsim/
├── crates/
│   ├── <a href="crates/model">model/</a>         布局图、机器人类型、路径和安全几何
│   ├── <a href="crates/link">link/</a>          精简消息：车队服务器、机器人、门、电梯
│   ├── <a href="crates/vda">vda/</a>           link 与 VDA 5050 消息之间的转换
│   ├── <a href="crates/mqtt">mqtt/</a>          这些消息经 MQTT broker 传输
│   ├── <a href="crates/sim">sim/</a>           模拟器：世界、机器人、订单、碰撞、任务
│   ├── <a href="crates/crowd">crowd/</a>         在机器人之间按设定路线行走的人
│   ├── <a href="crates/scenario">scenario/</a>      场景文件（TOML）：类型、检查、所含文件
│   ├── <a href="crates/router">router/</a>        布局图上的路线搜索
│   ├── <a href="crates/dispatcher">dispatcher/</a>    把任务分给机器人，充电和停靠行程
│   ├── <a href="crates/server">server/</a>        车队服务器：控制循环、交通规则的插槽、
│   │                  交通适配器
│   ├── <a href="crates/baseline">baseline/</a>      先到先得的交通规则，留作参照
│   ├── <a href="crates/traffic">traffic/</a>       共享位置的通行顺序（policy = "traffic"）
│   ├── <a href="crates/space">space/</a>         机器人扫掠轮廓和冲突图
│   ├── <a href="crates/layout">layout/</a>        供检查器和服务器使用的布局分析
│   ├── <a href="crates/runner">runner/</a>        命令行、JSON 摘要；连接服务器和
│   │                  模拟器（包名 botsim）
│   ├── <a href="crates/check">check/</a>         静态布局检查器（检查项见其 README）
│   ├── <a href="crates/record">record/</a>        一次运行的录制文件（二进制）
│   ├── <a href="crates/analysis">analysis/</a>      运行结束后根据录制文件生成的报告
│   ├── <a href="crates/replay">replay/</a>        车队服务器输入的录制与回放
│   ├── <a href="crates/export">export/</a>        用于视频的 PNG 帧、布局生成器
│   └── <a href="crates/viewer">viewer/</a>        回放窗口、检查叠加层、使用热力图
└── <a href="scenarios">scenarios/</a>         示例场景和布局，每个布局一个文件夹
                       （机器人的 factsheet 在 robots/）
</pre>

每个 crate 的包名是 `botsim-<文件夹名>`，runner 除外，它的包名是 `botsim`。

详情：[场景文件](crates/scenario/README.md)、[规则](docs/rules.md)、
[运行](crates/runner/README.md)、[检查](crates/check/README.md)、
[冲突图](crates/space/README.md)、[查看器](crates/viewer/README.md)、
[视频](crates/export/README.md)。

## 许可证

MIT
