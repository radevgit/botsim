# botsim

이동 로봇(AMR, AGV, 지게차)을 위한 창고 플릿 시뮬레이터. 실제 로봇을 연결하기 전에 플릿 로직을 먼저 테스트하세요.

- 작업 배정, 교통 관제, 충전
- VDA 5050 LIF 레이아웃
- 여러 층, 로봇이 엘리베이터를 타고 이동
- 헤드리스 실행, 12시간의 창고 작업을 몇 분 만에
- 처리량, 대기, 데드락, 충돌로 측정
- 뷰어에서 재생하거나 영상으로 내보내기

![시뮬레이션된 창고의 로봇](docs/img/warehouse.gif)

영상: [더 복잡한 창고에서의 실행, 6:40](https://www.youtube.com/watch?v=WVp4MgZwQKg)

```text
12 h run, 90 robots, mixed fleet
jobs offered   10,836  (about 900 per hour, 3x what the fleet can carry)
jobs done       3,130
collisions          0
deadlocks           3  (25 to 60 s each, all resolved)
```

## VDA 5050

- 레이아웃: LIF 파일
- 메시지: 표준 VDA 5050 3.0.1, 사용자 정의 필드 없음, 공식 스키마로 검증
- MQTT: 시나리오에 `[mqtt]` 섹션이 있으면 실행이 사용자의 브로커를 거칩니다 ([MQTT 상세](crates/mqtt/README.md))
- 자체 플릿 컨트롤러: `[mqtt]`에 `fleet = "external"`을 쓰면 여기서는 로봇만 실행되고, 사용자의 컨트롤러가 VDA 5050 3.0.1로 로봇을 구동합니다. `version = "2.1"`을 쓰면 2.1을 사용합니다 (예: `scenarios/mqtt/ring_robots_only.toml`)

## 빠른 시작

Rust 1.95 이상이 필요합니다.

```sh
# run a scenario, print a JSON summary
cargo run --release -p botsim -- scenarios/ring/ring_jobs.toml

# check a layout without simulating
cargo run --release -p botsim-check -- scenarios/warehouse4/warehouse4.toml

# record a run and watch it
cargo run --release -p botsim -- --record run.botrec scenarios/warehouse/warehouse.toml
cargo run --release -p botsim-viewer -- run.botrec
```

## 실행이 동작하는 방식

```mermaid
flowchart LR
    scenario["시나리오 파일<br/>레이아웃, 로봇, 작업"] --> run

    subgraph run["botsim"]
        sim["시뮬레이터<br/>로봇, 문, 엘리베이터"] -->|상태| controller["플릿 컨트롤러<br/>작업, 경로, 교통"]
        controller -->|주문| sim
    end

    broker["MQTT 브로커<br/>VDA 5050 메시지"]
    sim <-.->|"[mqtt] 사용 시"| broker
    broker <-.->|"[mqtt] 사용 시"| controller

    run --> summary["요약 (JSON)"]
    run --> recording["녹화 파일"]
    recording --> viewer["재생 뷰어"]
```

## 워크스페이스

<pre>
botsim/
├── crates/
│   ├── <a href="crates/model">model/</a>         레이아웃 그래프, 로봇 유형, 경로와 안전 기하
│   ├── <a href="crates/link">link/</a>          간결한 메시지: 플릿 서버, 로봇, 문, 엘리베이터
│   ├── <a href="crates/vda">vda/</a>           link와 VDA 5050 메시지 사이의 변환
│   ├── <a href="crates/mqtt">mqtt/</a>          그 메시지를 MQTT 브로커로 전달
│   ├── <a href="crates/sim">sim/</a>           시뮬레이터: 월드, 로봇, 주문, 충돌, 작업
│   ├── <a href="crates/crowd">crowd/</a>         로봇들 사이를 정해진 경로로 걷는 사람들
│   ├── <a href="crates/scenario">scenario/</a>      시나리오 파일(TOML): 유형, 검사, 포함된 파일
│   ├── <a href="crates/router">router/</a>        레이아웃 그래프의 경로 탐색
│   ├── <a href="crates/dispatcher">dispatcher/</a>    로봇에 작업 배정, 충전과 주차 이동
│   ├── <a href="crates/server">server/</a>        플릿 서버: 제어 루프, 교통 규칙 슬롯,
│   │                  교통 어댑터
│   ├── <a href="crates/baseline">baseline/</a>      선착순 교통 규칙, 기준용으로 유지
│   ├── <a href="crates/traffic">traffic/</a>       공유 지점의 통과 순서 (policy = "traffic")
│   ├── <a href="crates/space">space/</a>         로봇의 스윕 외곽선과 충돌 맵
│   ├── <a href="crates/layout">layout/</a>        검사기와 서버를 위한 레이아웃 분석
│   ├── <a href="crates/runner">runner/</a>        명령줄, JSON 요약; 서버와
│   │                  시뮬레이터를 연결 (패키지 botsim)
│   ├── <a href="crates/check">check/</a>         정적 레이아웃 검사기 (검사 항목은 해당 README 참조)
│   ├── <a href="crates/record">record/</a>        실행 녹화 파일 (바이너리)
│   ├── <a href="crates/analysis">analysis/</a>      실행 후 녹화 파일로 만드는 보고서
│   ├── <a href="crates/replay">replay/</a>        플릿 서버 입력의 녹화와 재생
│   ├── <a href="crates/export">export/</a>        영상용 PNG 프레임, 레이아웃 생성기
│   └── <a href="crates/viewer">viewer/</a>        재생 창, 검사 오버레이, 사용 히트맵
└── <a href="scenarios">scenarios/</a>         예제 시나리오와 레이아웃, 레이아웃마다 폴더 하나
                       (로봇의 factsheet는 robots/)
</pre>

각 crate의 패키지 이름은 `botsim-<폴더명>`이며, runner만 `botsim`입니다.

상세: [시나리오 파일](crates/scenario/README.md), [규칙](docs/rules.md),
[실행](crates/runner/README.md), [검사](crates/check/README.md),
[충돌 맵](crates/space/README.md), [뷰어](crates/viewer/README.md),
[영상](crates/export/README.md).

## 라이선스

MIT
