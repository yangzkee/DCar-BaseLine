# STM32F103C8T6 完整工程

官网：[differ-tech.pages.dev](https://differ-tech.pages.dev)

淘宝搜索 **DCar**，认准 **“点浮科技”** 购买。

外部控制板程序，使用 DFLink 队列 v6 及以上。打开 [USER/Template.uvprojx](USER/Template.uvprojx)，实际运动直接看 [USER/main.c](USER/main.c)。

统一订阅 Odom，车端按 DCar 型号自动提供相应数据，用户无需选择 Odom 模式。专业版（Pro）提供全量 Odom；非专业版提供普通 Odom，包含航向、车体系/固定里程计系速度、位置和时间戳。普通 Odom 的 roll/pitch、三轴加速度、三轴角速度为零占位，不代表真实 IMU 测量。专业版还提供 roll/pitch、三轴加速度和三轴角速度；两类数据逐项对照见[Odom数据说明](../README.md#odom-data)。

**队列收发速查**　[查号、添加任务、追踪结果与版本差异](../docs/DFLink-v6.md)。每批先调用一次 `DFQueue_Begin()`，连续提交各段，再按 ID 调用 `DFQueue_Wait()`。注意 v8 的 `FF 27` 表示末端位置误差 ≥ 5 mm，v6/v7 仍表示合格。

[BDB 任务与 MapOdom](../docs/Tasks-BDB.md) · [共享 C 接口](HARDWARE/DFTasks.h)

## 目录

- [编译、下载与接线](#编译下载与接线)
- [自动操场循环](#自动操场循环)
- [收帧、日志与独立功能](#收帧日志与独立功能)
- [诊断与验收](#诊断与验收)

## 编译、下载与接线

使用 Keil MDK5 / ARM Compiler 5，启用 Use MicroLIB。工程目标 STM32F103C8，Flash `0x08000000/0x10000`，RAM `0x20000000/0x5000`。
在 Debug / Utilities 选择自己的下载器和 SWD，使用与实物芯片相符的配置；BOOT0=0、建议 BOOT1=0。工程不绑定个人 ST-Link 序列号。

| 引脚 | 连接 | 参数 |
|---|---|---|
| PA9 / PA10 | USART1 TX→车 RX、RX←车 TX，GND 共地 | 460800，8N1，3.3V TTL |
| PA2 | USART2 TX→USB-TTL RX，GND 共地 | 115200，8N1，printf 日志 |

车端应先激活 / 校准，并支持队列 v6 及以上。本例程自动运动，需要支持圆弧的差速或全向底盘和可运行操场的场地。

## 自动操场循环

修改运动时，直接编辑 `USER/main.c` 中每条调用的数值；每段速度和加速度档位独立设置，行尾注释列出每个参数的含义、单位、取值及修改效果。速度不再取公共宏，档位直接填16～20。

烧录后无须改模式或运动开关。上电两次零速之间等待1000ms，订阅 Odom，间隔20ms后查询状态，固定观察500ms，等待50ms启用业务会话，再倒计时3000ms。
状态 / 遥测缺失只报告，不延长观察窗口、不阻止运动；队列能力、空闲状态、ACK、各段终态和时限仍须检查。

每圈连续入队四条：半径0.30m倒行半圆 → 后退0.60m → 同样倒行半圆 → 后退0.60m并保持航向。速度请求0.15m/s，加速度档位18。
四段均收到 DONE 或 WARNING 后立即开始下一圈，无圈间延时，无人工触发。每次Wait上限60000ms，从本次调用计时。
失败打印 `FAILED stage=begin/submit/wait`，尝试取消 / 零速后停止新任务，继续收帧。排除故障后复位。
具体动作和物理测量标准见[根README验收表](../README.md#验收标准)。

## 收帧、日志与独立功能

USART1用1024字节循环DMA持续接收；DMA TC中断记录环回，USART错误中断记录错误，主循环 `DFCom_Poll()` 调用 `USART1_ReceivePoll()` 分块解析。解析期间DMA保持接收。
TIM2只维护1ms tick，不打印、不解析。主循环和等待循环调用 Poll；默认延时每5ms服务，队列等待每1ms服务。
USART2使用2048字节非阻塞发送环和TXE中断；满时丢日志并累计 `g_usart2_log_dropped`，不会等待日志端。

main固定订阅 Odom，并查询状态和输出日志。遥测/状态仅报告；日志关闭也必须继续Poll收帧。
日志总开关为 `g_print_odom_enable`，不影响 Odom 接收、计时或运动。运行现成测试无需修改。

`g_odom` 保存统一 Odom 数据。最近1秒有更新时打印姿态、位置、速度和IMU；缺首帧或超时显示 `[ODOM] NO FRESH DATA`，不输出旧数值。
解析与打印均在主循环，串口IRQ只处理硬件状态。不要在ISR再次喂同一串字节。

## 诊断与验收

- `[INIT]`：状态、校准和Odom帧数，仅报告。
- `[QUEUE] ... segment=n/4 ... DONE notice=...`：逐段结果。WARNING 会保留警告并继续，入队 ACK 只确认接收。
- `[LAP] START/DONE n`：完成圈数持续增长，四段结束后计数，允许包含 WARNING。
- `[UART1] bytes/dropped/overflows/errors`：字节与接收异常，后三项应保持0。
- `[RX] ... wire/ok/reject/len/ver`：外层有效帧、成功解析、负载拒绝和最近格式。Odom要求len>=51、ver=4。
- Odom wire与ok持续增长至少60秒，reject不增长，并多次复位检查。

`wire`增长但`ok`不增长时查看负载长度 / 版本；`wire=0`表示未收到该类型有效帧。
接收服务超过缓冲可覆盖的时间未运行时，驱动记录溢出、丢弃残帧并从完整有效帧重新同步。1024字节约容纳22ms满速流量，业务必须按默认频率服务Poll。
任务DONE不代替实车轨迹精度验收；遥测新鲜度提示不是硬件停车保障，断线时不能确认取消 / 零速送达。

<sub>老版本的 VelPos 已与 Odom 合并，会根据你手上的 DCar 版本自动调整到最合适的 Odom 版本。</sub>
