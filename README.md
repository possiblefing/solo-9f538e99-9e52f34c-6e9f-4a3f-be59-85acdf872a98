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

- 请求时若两线均为高：**快速放行**，当拍即允许读数。
- 否则最多发 **9 个恢复脉冲**。每个脉冲在线上的低、高电平都**至少 4 拍**，按实际
  线与电平计时，因此正确处理从机时钟拉伸（clock stretching）。
- 每个高相位先释放 SDA 两拍做采样窗，判断从机是否仍占用 SDA。一旦检测到 SDA 释放：
  先把 SCL 拉低、SDA 释放为高，再让 SCL 在 SDA 为高时上升，构成 **STOP**。
  该 STOP 上升沿在 9 组脉冲之外**另计**。
- 恢复期间**绝不产生 START**：SDA 仅在 SCL 为低时改变，释放后保持为高。
- 第 9 个脉冲后 SDA 仍被拉低则**失败**：释放两线，`allow_read` 保持 0，直到后续某次
  恢复成功。
- 硬超时保证**请求后 128 拍内必返回一次结果**；超时按失败处理并释放两线。

FSM：`IDLE → FAST_OK`（快速路径）或 `IDLE → LOW → HIGH_SAMPLE → HIGH_HOLD → …
→ STOP_SETUP → STOP_HIGH → DONE_OK / DONE_FAIL`。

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

后端选择：镜像内默认 `I2C_SIM_BACKEND=iverilog`（真实 RTL）；设为 `reference` 可切换
到 Python 逐拍模型。可用 `scripts/http_test.py` 做端到端契约校验。

## 设计保证

- 单一时钟、单一同步 `always @(posedge clk)`，所有输出均来自寄存器，无组合环路、
  无锁存器（Yosys `check -assert` + `latch_guard.py` 双重保证）。
- 所有相位时长以**实际线与电平**计数，拉伸期间冻结计数，绝不缩短线上高/低电平。
