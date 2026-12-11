# 双器件 SPI 主控（8 项事务队列，可综合 RTL）

本目录是自包含的交付内容：可综合 RTL、自检 testbench、Yosys 综合脚本，
以及 Linux/macOS/Git-Bash 与 Windows 两套运行命令。

## 1. 问题与修复

两个 SPI 从设备字长不同。旧实现中，下一笔请求在上一笔"最后一两位"到达
队列头时，会改变正在发送的帧的字长（数据移位寄存器已按旧长度装载），
表现为线上少一位或多一位，并且片选可能跟错设备。

修复方式：**帧参数在启动那一拍一次性锁存**。

- 队长、数据、超时、设备号在 `frame_start` 那一拍从队头读出并锁进
  `spi_engine`，同一拍队头出队；
- 帧在线上期间，引擎不再读队列任何字段；
- 队列头是组合输出、写入后下一拍才可见（无直通），出队与启动同拍完成。

因此"旧事务的最后一拍入队新请求"不会再影响旧事务，片选用的是启动时
锁存的设备号。

## 2. 时钟模式与边沿定义（固定约定）

**SPI mode 0：CPOL = 0，CPHA = 0。**

| 事件 | 定义 |
|---|---|
| SCLK 空闲 | 低（CS 为高时） |
| CS 拉低 | 发生在 SCLK 为低时，且距第一个上升沿至少 1 个 clk |
| 数据发送（MOSI） | 在 SCLK **下降沿**更新；第一个 bit 在 CS 拉低时即建立 |
| 从设备采样 MOSI | SCLK **上升沿** |
| 主设备采样 MISO | SCLK **上升沿**（从设备在低电平期间驱动 MISO） |
| 片选撤销 | 最后一个下降沿所在的 clk 沿之后 CS 拉高，此时 SCLK 为低 |
| 错误信号 | `spi_err` 在整帧期间每个 clk 采样，任何时刻为高则结果码 1 |

SCLK = clk / 4（`SCLK_HALF = 2`），一帧 N bit 占用
`1 + 2*N*SCLK_HALF` 个 clk。所有采样边沿都由 testbench 逐位核对。

## 3. 接口与字格式

`rtl/spi_master_top.v`：

| 端口 | 方向 | 说明 |
|---|---|---|
| `wr_en` / `wr_data[41:0]` | in | 事务写入；`wr_ready` 为该拍是否被接收 |
| `wr_ready` / `full` / `q_level[3:0]` | out | 队满与水位 |
| `dev_rst_n[1:0]` | in | 每设备独立复位，低有效，同步于 clk |
| `spi_sclk` / `spi_mosi` / `spi_cs_n[1:0]` | out | SPI 引脚 |
| `spi_miso` / `spi_err` | in | 当前被选中设备的输入（片外选择/多路复用） |
| `res_valid` / `res_ready` / `res_data[31:0]` | out/in | 结果流，带反压 |
| `busy` | out | 有帧在线上或队列非空 |

**命令字（42 bit，写入 `wr_data`）**

```
[0]      设备号（0 -> spi_cs_n[0]，1 -> spi_cs_n[1]）
[8:1]    tag，原样回显
[13:9]   帧长 1..16（MSB 先发）
[25:14]  帧超时（clk 数，0 = 关闭看门狗）
[41:26]  MOSI 数据，右对齐于低 len 位
```

**结果字（32 bit，读出 `res_data`）**

```
[0]      设备号
[8:1]    tag
[10:9]   结果码：0 正常，1 设备报错，2 超时，3 设备复位中止
[15:11]  帧长
[31:16]  MISO 数据，右对齐于低 len 位
```

### 队列行为

- 容量 8 项，两个设备共用；每项自带设备号。
- 同一 clk 同时写入和出队都接受；**队满时同拍写入 + 出队仍接收新项**
  （`fifo_sync.v` 的 `do_wr = wr_en && (!full || rd_en)`）。
- 写端口有 `wr_ready` 握手，不能静默丢弃请求。
- 结果有独立 8 项 FIFO；`result_valid` 保持到 `result_ack`，已完成结果
  不会因反压而丢失。

### 每设备复位

- 该设备**已排队**的旧请求在成为队头时被丢弃（每 clk 至多丢一项），
  不会执行，也不会阻塞或消耗另一设备排在后面的请求；
- 若复位发生时该设备正被选中，当前帧立即中止（结果码 3）；
- 复位期间该设备的写入被拒绝（`wr_ready = 0`）；
- 另一设备、其队列项和**结果 FIFO 完全不受影响**：已完成结果保留；
- 队列项带 1 bit 代号，复位沿翻转；因此同一设备两次复位之间应把旧项
  丢弃完再接新请求（本设计与 testbench 的用法即如此）。

### 片选间隔

相邻两笔若在下一帧开始前已在队列中（且结果通道未阻塞），
`spi_engine` 在上一结果的 `result_ack` 同拍即可接受下一帧，片选高电平
间隔为 **1 个 clk**，满足"最多两拍"；testbench 对每一对相邻帧都检查
`seen_gap <= 2`。

## 4. 文件

```
rtl/fifo_sync.v        同步 FIFO，组合队头，支持同拍入/出
rtl/spi_engine.v       SPI mode 0 位引擎，帧参数启动锁存，超时/中止
rtl/spi_master_top.v   命令队列 + 结果队列 + 双片选 + 每设备复位
tb/spi_dev_model.v     行为级 SPI 从设备（仅仿真，不可综合）
tb/tb_spi_master.v     自检 testbench，本地生成请求与从设备
synth/synth.ys         Yosys 综合 + 无锁存器断言
scripts/run_sim.sh     Linux/macOS/Git-Bash 仿真
scripts/run_sim.bat    Windows 仿真
scripts/synth.sh       Linux/macOS/Git-Bash 综合
scripts/synth.bat      Windows 综合
```

## 5. 运行命令（Windows）

在项目根目录打开 **cmd**（或 PowerShell 中调用 `.bat`）：

```bat
REM 仿真（需要 iverilog / vvp 在 PATH）
scripts\run_sim.bat

REM 带总线/队列跟踪
scripts\run_sim.bat -v

REM 生成波形并尝试打开 GTKWave
scripts\run_sim.bat -w

REM 综合 + 无锁存器检查（需要 yosys 在 PATH）
scripts\synth.bat
```

手工等价命令：

```bat
iverilog -g2012 -Wall -o build\tb_spi_master.vvp ^
  rtl\fifo_sync.v rtl\spi_engine.v rtl\spi_master_top.v ^
  tb\spi_dev_model.v tb\tb_spi_master.v
vvp build\tb_spi_master.vvp

yosys -s synth\synth.ys
```

Linux / macOS / Git-Bash 对应 `scripts/run_sim.sh`、`scripts/synth.sh`。
仿真成功输出 `PASS: all checks passed (N checks)` 并以 0 退出；失败输出
 `FAIL: ...` 并以非 0 退出。波形使用 `+dump` 时写到
`build/tb_spi_master.vcd`。

## 6. 验收映射

testbench 本地生成请求，并以两个 `spi_dev_model` 作为仿真从设备
（无需真实外设）。每个采样边沿都核对：

| 场景 | 内容 | 检查点 |
|---|---|---|
| T1 | 16 位与 8 位相邻交替，两个设备 | 每条上升沿的 MOSI/MISO、位数、片选、相邻帧间隔 ≤2 |
| T2 | **最长旧事务（16 位）接最短新事务（8 位、1 位）**，新请求在旧帧最后几位期间入队 | 旧帧仍发满 16 位；片选不错；新帧完整 |
| T3 | 队列满：队头出队同一 clk 写入第 9 条 | 9 条全部按序执行，同拍入/出都生效 |
| T4 | 设备 0 在整帧拉高 `spi_err` | 仅该帧结果码 1，后续帧正常 |
| T5 | 两种最短字长：1 位、2 位，两个设备 | 每个采样沿及结果 |
| T6 | 旧帧超时（结果码 2），新设备请求已在队列 | 超时帧不消耗下一设备请求，后续帧正确 |
| T7 | 设备 0 复位：已完成结果保留；排队的旧请求被丢弃；另一设备持续工作；复位期间该设备写入被拒、另一设备写入被接受；释放后恢复 | 结果顺序、片选、无多余帧 |
| T8 | 复位**正在被选中**的设备 | 该帧以结果码 3 中止，CS 在 SCLK 低时撤销，随后另一设备请求正常 |

T1、T2、T3、T6 还逐帧检查片选高电平间隔 ≤ 2 clk。

额外验证（开发时执行，未包含在交付脚本中）：把"引擎改为可在线中途
重启"和"片选/长度直接取自活动队头"两种回归缺陷注入 RTL 的临时副本，
testbench 分别在 T1 起报错，说明这些断言确实覆盖该缺陷路径。

## 7. 综合

`synth/synth.ys` 执行：

```
read_verilog rtl/*.v
hierarchy -check -top spi_master_top
synth -top spi_master_top
check -assert
select -assert-none t:$_DLATCH*
select -assert-none t:$_DLATCHSR*
write_json synth/spi_master_top.json
```

任何锁存器都会让 `select -assert-none` 失败，脚本返回非 0。RTL 中全部
时序逻辑均为 `always @(posedge clk or negedge rst_n)`，组合输出全部用
`assign` 或完整 `case`/`if` 赋值，无锁存器。综合结果（Yosys 0.23，通用
映射）：2340 个单元，其中 723 个触发器，`$_DLATCH*` 数量为 0。

## 8. 工具与验证状态

本机实际执行（Linux WSL2）的版本：

- Icarus Verilog 11.0：仿真通过，82 项检查全过；
- Yosys 0.23：综合通过，无锁存器；
- Verilator、GTKWave：**未安装，未验证**（脚本中 GTKWave 为可选，
  缺失时只提示手工打开 VCD）。

未验证项（如实注明）：

- `scripts/run_sim.bat` / `scripts/synth.bat` 未在 Windows 上实际执行
  （本环境为 WSL2，且按约束不调用 Windows/Docker）；命令与 Unix 脚本
  一一对应，参数相同；
- 未连接真实 SPI 外设，从设备为行为级模型；
- 资源/时序数字为通用综合结果，非特定 FPGA 工艺。

## 9. 已知边界

- 同一设备连续两次复位之间，若队列中已有跨越多代的旧项，1 bit 代号
  可能无法区分；用法约定为复位后先让旧项丢弃完再接新请求。
- `spi_err` 是电平采样：帧期间任一 clk 为高即判错误。
- 帧长合法范围 1..16；0 或 >16 会被钳位到 1 或 16。
