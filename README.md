# I2C 总线恢复模块（单主控）

采样板主控复位后，从机可能仍拉低 SDA，导致下一笔传感器读事务无法启动。本工程提供一个
**可综合的单时钟、同步复位 I2C 恢复模块**，以及配套的自检 testbench、逐拍参考仿真器和
HTTP 仿真服务。

## 目录结构

```
rtl/i2c_recovery.v          可综合 RTL（单 always 块、全寄存器输出、无锁存器）
sim/tb_i2c_recovery.v       Icarus Verilog 自检 testbench（开漏线与 + 从机模型）
sim/ref_sim.py              与 RTL 逐拍同构的 Python 参考仿真器（无需 EDA 工具）
server/app.py               HTTP 服务（优先 iverilog，缺失时回退参考仿真器）
scripts/synth.sh            Yosys 综合 + 锁存器断言检查
scripts/latch_guard.py      无工具链时的结构化锁存器静态守卫
scripts/run_tests.sh        回归测试入口（iverilog 或 reference）
scripts/http_test.py        HTTP 端到端契约测试
tests/scenarios_*.txt       场景文件（每行一个四元组）
Dockerfile / docker-compose.yml
```

## 接口

| 信号 | 方向 | 含义 |
| --- | --- | --- |
| `clk` / `rst_n` | in | 单时钟、同步低有效复位 |
| `req` | in | 恢复请求（单拍脉冲） |
| `result_valid` / `result_ok` | out | 每次请求返回一拍结果；`ok` 表示成功/失败 |
| `allow_read` | out | 读事务放行（粘滞电平：成功置 1，失败清 0） |
| `scl_i` / `sda_i` | in | 开漏总线实际电平 |
| `scl_lo_n` / `sda_lo_n` | out | 本模块的开漏拉低使能（1=拉低，0=释放） |

物理线为线与：`scl_wire = ~(scl_lo_n | slave_scl_lo)`，SDA 同理（见 testbench）。

## 恢复时序（满足题面约束）

- 请求时若两线均为高：**快速放行**（`S_FAST_OK`，2 拍内返回一拍成功），不发任何脉冲、不产生 STOP。
- 否则进入脉冲序列。每个补发脉冲都按**实际线与电平**计时，线上低、高电平各**至少 4 拍**，
  从机时钟拉伸期间计数冻结，因此正确处理 SCL 被从机拉低的情况：
  - `S_LOW`：本模块同时拉低 SCL/SDA，SCL 线低满 4 拍；
  - `S_HIGH_HOLD`：释放 SCL、仍驱动 SDA 为低，SCL 线高满 4 拍（拉伸等待不计入）；
  - `S_HIGH_SAMPLE`：SCL 保持高电平时释放 SDA 采样。若 SDA 变高，则
    **SDA 从低变高且 SCL 始终为高的边沿就是 STOP**——由本模块在该窗口直接生成，
    每次成功恢复在逐拍波形上恰好有 1 个真 STOP；若从机仍拉着 SDA，则继续下一个脉冲。
- 恢复期间**绝不产生 START**：SDA 仅在 SCL 为低的 `S_LOW` 阶段被拉低，或在 SCL 已稳定
  高电平 ≥4 拍后的采样窗口释放；SDA 从不在 SCL 高时出现高→低。
- 最多 **9 个恢复脉冲**；第 9 个脉冲采样后 SDA 仍被拉低则**失败**：进入 `S_DONE_FAIL`
  返回一拍失败，释放两线，`allow_read` 保持 0，直到后续某次恢复成功（含两线均高的快速路径）。
- 硬超时保证**请求后 128 拍内必有且仅有一拍结果**：`timer` 在请求沿装载 1，当前计数值到达
  127 的那个时钟沿按失败处理并直接回到 `S_IDLE`，`result_valid` 仅高 1 拍，两线开漏驱动全部
  释放。SCL 一直被拉低（`scl_stretch_cycles=-1`）时即走此路径。
- 关键边界场景 `sda_initial_released=1, scl_initial_released=0`（SDA 已释放、SCL 起初被
  从机拉低）下，`scl_stretch_cycles=104` 约在第 112 拍、`=116` 约在第 124 拍返回成功，
  均在 128 拍内完成真 STOP 并置位 `allow_read`（参考/RTL 两个后端的延迟与计数一致）。

FSM：`IDLE → FAST_OK`（快速路径）或 `IDLE → LOW → HIGH_HOLD → HIGH_SAMPLE →
DONE_OK`；采样失败时 `HIGH_SAMPLE → LOW`（`pulse_cnt` 加 1），脉冲用尽则
`HIGH_SAMPLE → DONE_FAIL`；超时任意活动状态 → `IDLE`（一拍失败）。

`results[].stop_edges` 在两个后端中都按同一协议定义从**各自的逐拍 TRACE 波形**实时统计：
相邻两拍 `SDA 0→1` 且两拍 `SCL` 均为高，才计为一个 STOP（旧实现把“SCL 上升时 SDA 已高”
误计为 STOP，已修复）。`scripts/audit` 式的独立波形复核可直接用 TRACE 行重算该计数。

## 场景四元组

场景文件每行：

```
sda_initial_released scl_initial_released sda_release_pulse scl_stretch_cycles
```

- `sda_initial_released` / `scl_initial_released`：请求时刻 SDA / SCL 是否已释放（1/0）。
- `sda_release_pulse`：从机在第几个脉冲后释放 SDA（1..9）；`0` 表示初始即释放；
  `-1` 表示持续拉低。
- `scl_stretch_cycles`：从机把 SCL 额外拉低的拍数（可延长低电平）；`-1` 表示一直拉低。

## 本地运行（无需 EDA 工具）

```bash
# 参考仿真器回归
bash scripts/run_tests.sh reference

# 随机压力测试（80 个自洽随机场景，校验物理期望、延迟、无 START）
python3 -I scripts/stress_test.py 20261209 80

# 结构化锁存器守卫
python3 -I scripts/latch_guard.py
```

## 使用 Icarus Verilog / Yosys（Docker 内）

```bash
# 编译 + 自检仿真
iverilog -g2012 -o /tmp/a.out rtl/i2c_recovery.v sim/tb_i2c_recovery.v
vvp /tmp/a.out +scen=tests/scenarios_basic.txt

# 综合并断言无锁存器
bash scripts/synth.sh
```

## HTTP 服务

```bash
docker compose up --build
# 健康检查
curl http://localhost:8080/health
```

`POST /simulate`，同一轮仿真里可依次请求多次恢复：

```bash
curl -s -X POST http://localhost:8080/simulate \
  -H 'Content-Type: application/json' \
  -d '{"scenarios":[
    {"sda_initial_released":1,"scl_initial_released":1,
     "sda_release_pulse":0,"scl_stretch_cycles":0},
    {"sda_initial_released":0,"scl_initial_released":1,
     "sda_release_pulse":3,"scl_stretch_cycles":0},
    {"sda_initial_released":0,"scl_initial_released":1,
     "sda_release_pulse":-1,"scl_stretch_cycles":-1}
  ]}'
```

回包 `trace` 逐拍给出总线电平（`scl`/`sda`）、模块拉低信号（`scl_lo`/`sda_lo`）、
从机拉低、握手与 `allow_read`；`results` 给出每次恢复的成功/失败、延迟、STOP/START
边沿计数；`summary.errors` 为自检断言失败数。字段支持简写别名（`sda_init`、
`scl_init`、`release`、`stretch`）。

台架复现题面的采样板复位演练（SDA 已释放、SCL 起初被从机拉低）：

```bash
curl -s -X POST http://localhost:8080/simulate \
  -H 'Content-Type: application/json' \
  -d '{"scenarios":[
    {"sda_initial_released":1,"scl_initial_released":0,
     "sda_release_pulse":0,"scl_stretch_cycles":104},
    {"sda_initial_released":1,"scl_initial_released":0,
     "sda_release_pulse":0,"scl_stretch_cycles":116}
  ]}'
```

两种后端下均返回 `ok=true`、`latency<=128`、`stop_edges=1`（与 `trace` 中唯一的
SDA 高跳变沿一致）、`allow_read=true`、`summary.errors=0`；把 `scl_stretch_cycles`
改为 `-1` 则在 128 拍返回唯一一拍 `ok=false`、`stop_edges=0`、`allow_read=false`。
回归文件 `tests/scenarios_recovery_128.txt` 固化了这组边界与粘滞序列。

后端选择：镜像内默认 `I2C_SIM_BACKEND=iverilog`（真实 RTL）；设为 `reference` 可切换
到 Python 逐拍模型。可用 `scripts/http_test.py` 做端到端契约校验。

## 设计保证

- 单一时钟、单一同步 `always @(posedge clk)`，所有输出均来自寄存器，无组合环路、
  无锁存器（Yosys `check -assert` + `latch_guard.py` 双重保证）。
- 所有相位时长以**实际线与电平**计数，拉伸期间冻结计数，绝不缩短线上高/低电平。
