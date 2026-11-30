# V1 二进制协议与 RAM 配置

实现源：`Firmware/Rehab/protocol/{frame,service,config_fields}.{hpp,cpp}`。
USB Vendor Fibre 保留；启用协议的 V1.2 profile 将 USB CDC 设为专用 Rehab 流。
USART2 的逻辑 UART_A 可在原生待机配置中选择 `STREAM_PROTOCOL_TYPE_REHAB`；
串口波特率仍使用原生 `uart_a_baudrate`。同一流只选一种协议，不能叠加 ASCII/stdout。
协议选择在连接/启动时应用；修改后应重新连接USB或重启串口服务。运行中的Rehab流会阻止stdout发送，即使原生客户端改动了协议配置字段。
CH394Q TCP 使用同一帧格式，单 Socket0 服务端；IP 未设置时不启动监听。
USB/UART/TCP 分别为端口0/1/2，各有独立会话、组帧器和去重缓存。

## 帧格式

除 IP 的逐字节地址外，所有多字节整数、float32 位模式均为小端；禁止直接发送 C++ 结构体内存。

| 偏移 | 字节数 | 含义 |
|---:|---:|---|
| 0 | 2 | ASCII `RH`，即 `52 48` |
| 2 | 1 | 版本1 |
| 3 | 1 | 请求0；响应1；其余拒绝 |
| 4 | 2 | payload长度，0..256 |
| 6 | 2 | command |
| 8 | 4 | session |
| 12 | 4 | sequence |
| 16 | length | payload |
| 16+length | 4 | CRC32，覆盖帧头及payload |

总长20..276字节。CRC为反射IEEE CRC32：多项式 `0xEDB88320`、初值 `0xFFFFFFFF`、最终按位取反；
与 `zlib.crc32` 一致。解析支持任意分包/粘包、逐字节坏帧重同步。半帧超过250 ms没有新字节则丢弃，
空轮询不会续期。坏帧不执行命令、不喂心跳；本地故障期限继续生效。

每个响应 payload 先放一个 **uint32 结果码**，成功时才按下表解释后续字段。
响应重复 command/sequence；HELLO成功时响应头携带新 session。

| 码 | 名称 | 意义 |
|---:|---|---|
| 0 | Ok | 已接受/完成本命令；网络初始化和卸力操作仍须查询状态 |
| 1 | InvalidState | 状态不允许 |
| 2 | InvalidConfig | 长度、字段、数值或参数组合无效 |
| 3 | Busy | 轴未静止失能、交接中或被其他控制者占用 |
| 4 | NotOwner | 不是当前控制会话/端口 |
| 5 | Faulted | 有故障锁存 |
| 6 | Unsupported | 模块/模式未编译或Release算法不支持 |
| 7 | Stale | 标定等操作缺少新的有效样本 |
| 8 | BadSequence | 会话不匹配、过期重放、同序号不同内容 |
| 9 | QueueFull | 8 条结构化命令队列已满，本次未接纳；不推进较早排队命令的重放序号 |
| 10 | Inhibited | 硬件未验收、输入无效或安全条件未满足 |

## 命令

下表“返回”均不包含前置结果码。未列 payload 的请求长度必须为0。

| ID | 命令 | 请求payload | 成功返回/行为 |
|---:|---|---|---|
| 1 | Hello | 无，session必须0 | uint32: 版本1、最大payload256、板接口标识0x1201；头部新session |
| 2 | Status | 无 | 见状态格式 |
| 3 | SetConfig | 1..32个8字节字段项 | 原子修改本连接的暂存配置；不立即应用 |
| 4 | GetConfig | first:uint16, count:uint16, selector:uint32 | count个8字节字段项；count=1..31；selector0运行/1本连接暂存 |
| 5 | CommitConfig | 无 | 验证整个暂存对象并一次提交；待机且实际失能；失败保留旧配置 |
| 6 | Acquire | 无 | 申请训练控制权；轴稳定IDLE、失能、无原生命令/校准/step-dir等 |
| 7 | Release | 无 | 仅待机/故障、实际失能时释放；不代表Release训练模式 |
| 8 | Enable | 无 | 进入Ready；自身不出力；当前实机镜像返回Inhibited |
| 9 | Start | mode:uint32 | Ready后开始；Release模式返回Unsupported |
| 10 | Pause | 无 | 受限卸力，实际失能后Paused，仍保留控制权 |
| 11 | Resume | 无 | Paused显式恢复，重新检查输入、心跳、故障和硬件准入 |
| 12 | Stop | 无 | 紧急锁存FaultStop，立即调用原生disarm；已协商的观察端口也可停 |
| 13 | ClearFaults | 无 | 清故障；不使能、不恢复；要求实际IDLE/失能和停止输入已释放 |
| 14 | Heartbeat | 无 | 只有当前控制会话的新的有效序号续期 |
| 15 | Tare | 无 | 8个稳定原始新样本的去皮；无需先有完整机械配置 |
| 16 | Calibrate | known_force_n:float32 | 去皮后取得8个新的稳定加载样本，双点标定 |
| 17 | Statistics | 无 | 见统计格式；未编译统计返回Unsupported |
| 18 | Diagnostics | 无 | 63个uint32，见诊断格式 |
| 19 | SetNetwork | IP[4],gateway[4],netmask[4],port:uint16，共14字节 | 待机无控制者时，异步接收临时静态 IPv4 配置；需查询网络状态 |
| 20 | GetLog | 无 | uint32: found、HAL时间ms、code、value；取出最早一条；64条满时丢最早 |
| 21 | Finish | 无 | 当前控制者正常结束，按变化率卸力，实际失能后Standby，随后Release |
| 27 | GetIdentity | 无 | V1.3 只读，通道 `uint32`（0 表示未配置）和 MCU 序列号 `uint64` |

准备体能测试使用 Enable/Ready → Start(Fitness)/采集 → 自动Finish/结束 → Statistics/结果流程。
没有取得原机完整程序，不把该流程标为原机算法复现。

HELLO从MCU硬件RNG取非零会话；未就绪/报错/碰撞返回Inhibited，可重新请求。
控制会话存在时，同端口不能直接重新HELLO覆盖它。每连接缓存最近4条完整请求/响应；
同session/sequence且内容完全相同直接返回旧响应，**不重复执行副作用，也不续期心跳**。
旧于缓存或同序号不同内容拒绝，即使CRC碰撞也不能冒充同一请求。
sequence须单调增加，不允许在同会话内回绕。重连必须重新HELLO；session不是网络鉴权密钥。

每端口 RX 512 B、TX 1024 B；每轮最多解析每端口 64 B，完整命令进入共用的 8 槽 FIFO，
应用任务每轮最多执行 4 条。STOP 在解析完成后直接走会话/重放校验及锁存，绕过普通队列容量和分派预算。
命令跨控制权、故障或传输代次，或解析后等待超过 20 ms 时不执行；有效会话收到 Stale，断连旧命令直接丢弃。
副作用命令应逐条等待结果，Acquire/Clear/Release 成功后再发送下一步，不能提前流水发送 Enable/Start。
QueueFull/Stale 是未接纳结果，不执行副作用、不推进重放水位；仍有效的请求可在条件恢复后显式重试。
已完成的重复命令即使队列满或代次变化仍仅重放缓存；重复心跳不会续期。
心跳以实际分派时间更新租期，完整帧解析后最长允许等候 20 ms；它不会清除已经锁存的通信故障。
故障或交接会丢弃此前未解析的字节和部分帧，包含复制途中遇到事件的旧接收块；这些不完整请求可能无回复。

控制端口断连会锁存通信故障并保留故障控制权。原控制端口重连HELLO后，显式CLEAR在IDLE/失能时
清除并释放旧租约；随后重新ACQUIRE、ENABLE、START。其他端口不能抢占这个故障租约；
不会因重连或heartbeat自动运动。原生 clear_errors 在训练控制权下也被拒绝。

## 配置字段

SET/GET字段项：`id:uint16, type:uint16, bits:uint32`；type0=float32，type1=uint32。
所有浮点必须有限，NaN/Inf拒绝。未知字段、类型不符、范围或组合不合法时拒绝整个提交。
配置仅在RAM；暂存按连接隔离。去皮/标定只同步该连接的力比例/零点，不覆盖已暂存的机械字段。

| ID | 名称 | 类型/单位 | 约束/定义 |
|---:|---|---|---|
| 0 | radius_m | float m | 有效卷筒半径>0 |
| 1 | motor_turns_per_drum_turn | float 比值 | 电机转数/卷筒转数>0 |
| 2 | encoder_turns_per_motor_turn | float 比值 | 编码器所在轴转数/电机转数>0；安装位置由该比值表达 |
| 3 | direction | float | 仅+1/-1；将编码器正方向映射到放绳方向 |
| 4 | zero_turns | float 编码器turns | 绳长零点 |
| 5 | efficiency | float | 0<效率≤1 |
| 6 | force_scale_n_per_count | float N/count | 非零，允许负标定方向 |
| 7 | force_offset_counts | float count | 去皮原始计数 |
| 8 | force_filter_hz | float Hz | 0<截止≤40，随真实样本dt更新 |
| 9 | min_length_m | float m | 下行程边界 |
| 10 | max_length_m | float m | 必须>下边界 |
| 11 | max_speed_m_s | float m/s | 绝对速度硬限值>0 |
| 12 | max_force_n | float N | 原始/滤波力硬限值>0 |
| 13 | max_torque_nm | float N·m | 电机轴转矩限幅>0 |
| 14 | torque_slew_nm_s | float N·m/s | 正常加载/卸力变化率>0，严重故障绕过斜率直接失能 |
| 15 | force_kp | float N·m/N | ≥0，低带宽力比例反馈 |
| 16 | force_ki | float N·m/(N·s) | ≥0，仅新力样本积分 |
| 17 | integrator_limit_nm | float N·m | 0..max_torque，抗饱和积分限幅 |
| 18 | concentric_force_n | float N | 0..max_force，放绳阶段/等张目标 |
| 19 | eccentric_force_n | float N | 0..max_force，独立收绳阶段目标 |
| 20 | speed_limit_m_s | float m/s | 0<速度上限≤max_speed |
| 21 | elastic_n_m | float N/m | ≥0，相对本次起点的弹性系数 |
| 22 | water_n_s2_m2 | float N·s²/m² | ≥0，水阻力=系数×速度² |
| 23 | phase_speed_hysteresis_m_s | float m/s | >0且<max_speed |
| 24 | phase_min_distance_m | float m | >0且<总行程；相位/次数最小位移 |
| 25 | phase_dwell_ms | uint32 ms | 1..2000000，相位确认持续时间 |
| 26 | heartbeat_timeout_ms | uint32 ms | 1..2000000，默认250 |
| 27 | sensor_timeout_ms | uint32 ms | 1..2000000，默认250；10SPS需考虑100ms周期 |
| 28 | target_timeout_ms | uint32 ms | 1..2000000且≤心跳/传感期限，默认20 |
| 29 | stop_timeout_ms | uint32 ms | 1..2000000，受限卸力超时转立即失能，默认2000 |
| 30 | return_speed_m_s | float m/s | 0..max_speed；主动回程开启时必须>0 |
| 31 | return_timeout_ms | uint32 ms | 1..2000000，默认5000 |
| 32 | fitness_duration_ms | uint32 ms | 1..2000000，默认10000 |
| 33 | rfd_window_ms | uint32 ms | 25..1000，默认200；须有足够真实样本覆盖 |
| 34 | friction_nm | float N·m | ≥0，已辨识库仑摩擦 |
| 35 | viscous_nm_s | float N·m·s/rad | ≥0，已辨识粘性系数 |
| 36 | inertia_kg_m2 | float kg·m² | ≥0，折算到电机轴的已辨识惯量 |
| 37 | compensation_limit_nm | float N·m | 0..max_torque；启用补偿时>0 |
| 38 | flags | uint32 bitmask | bit0主动回程；bit1摩擦；bit2惯性；bit3辨识有效；未知位拒绝 |

启用摩擦/惯性必须同时声明辨识有效并提供有效限幅；未编译补偿的profile拒绝这些flags。
所有真实机械、电机、标定值都必须来自实机确认；默认缺失参数不会形成有效运动配置。
过大的参数导致单位换算溢出也会拒绝。

单位换算：

```text
length_m = (encoder_turns - zero_turns) * direction * 2π * radius_m / gear / encoder_ratio
speed_m_s = encoder_turns_per_s * direction * 2π * radius_m / gear / encoder_ratio
tension_feedforward_nm = force_n * radius_m / gear / efficiency
command_torque_nm = -direction * bounded_tension_nm
```

ODrive原生编码器`cpr`仍须正确设置；应用接收原生turns，不把PPR直接当turns/counts。
力PI含抗饱和、转矩限幅和变化率限制。零速附近保持机械张力方向，不按瞬时速度翻转转矩。
向心/离心由方向映射、速度迟滞、最小位移和持续时间识别；生理学相位需要按机构映射确认。
等速是“速度上限型阻力”，不是强制速度轨迹。

模式枚举：0等张、1向心、2离心、3等速限速阻力、4弹性、5水阻、6体能测试、7Release不支持。
主动回程默认关闭：负放绳速度时命令转矩立即归零，避免残留卸力斜率主动拉回。
打开后使用独立离心目标，接近速度/下行程限制时降力；不能通过增大内拉转矩来制动内收运动。
严重故障、硬行程/力/速度超限始终立即失能。

## 状态、统计与故障

STATUS成功payload总64字节（含结果码），之后顺序为：

```text
uint32 state, mode, faults, owner_session, epoch, config_valid, force_valid, sample_age_us
float32 length_m, speed_m_s, force_n, target_torque_nm
uint32 target_enable, rfd_valid, hardware_motion_allowed
```

状态：0 Standby、1 Ready、2 Running、3 Stopping、4 Paused、5 Fault。
`hardware_motion_allowed`同时考虑硬件声明、STOP及锁存，不是“已经arm”；实际arm由Diagnostics给出。
STATISTICS成功payload总56字节：

```text
uint32 repetitions, force_samples
float32 elapsed_s, peak_force_n, mean_force_n, peak_speed_m_s, mean_speed_m_s,
        power_w, positive_energy_j, negative_energy_j, rfd_n_s, peak_rfd_n_s
uint32 fitness_result_valid
```

平均力按有效新样本计，平均速率按时间积分；功率=力×有向速度，分方向能量均以非负幅值报告。
RFD对真实滤波力样本的时间窗口插值差分；数据不足或暂停/故障时无效，不用1kHz任务频率冒充传感频率。
一次完整次数需要确认放绳、收绳及下一次反向，最后的未完成往复不计。暂停不清已有统计，新的START清统计。

故障位：bit0 STOP、1原生驱动、2传感器、3心跳/断连、4绳长、5速度、6力量、7数值、
8卸力超时、9回程超时、10目标/反馈过期、11平台故障。
故障可组合；清故障后必须重新ENABLE和START，不允许直接RESUME。

DIAGNOSTICS成功payload为结果码+63个uint32（256字节），原有0..47索引保持。客户端应按帧length读取，
不要固定假设旧196字节长度。同名只读属性位于Fibre的 `odrv.rehab`：

| word索引 | 内容（按顺序） |
|---|---|
| 0..7 | state, mode, faults, owner（0原生/1训练）, epoch, config_valid, force_valid, sample_age_us |
| 8..13 | native_rejected, native_writes（当前进行数）, hardware_locked, stage, hx711_enabled, network_enabled |
| 14..20 | command_rejected（业务失败计数）, rx_overflow, tx_overflow, max_hook_cycles, max_service_cycles, safety_stack_free（字节）, network_stack_free |
| 21..27 | spi_timeouts, spi_errors, spi_rejected, spi_highwater, network_errors, hx711_timing_faults, log_dropped |
| 28..34 | repetitions, motor_armed, pending_rx_bytes, force_raw_bits（重解释int32）, force_sequence, force_raw_age_us, force_raw_valid |
| 35..41 | spi_quarantined, network_state, network_last_error, network_link, network_connected, network_chip_version, network_reconnects |
| 42..47 | rx_highwater_bytes（单端口峰值）, last_native_rejection（Result）, bad_crc, bad_header, partial_frame_expired, uptime_ms |
| 48..52 | command_pending, command_highwater, command_queue_full, command_stale, command_capacity（协议启用时8，关闭时0） |
| 53..57 | isr_control_max_cycles, isr_tim8_max_cycles, isr_spi_tx_max_cycles, isr_spi_rx_max_cycles, isr_stop_max_cycles |
| 58..62 | isr_control_count, isr_tim8_count, isr_spi_tx_count, isr_spi_rx_count, isr_stop_count |

Fibre另提供float：length_m、speed_m_s、force_n、target_torque_nm、power_w、positive_energy_j、
negative_energy_j、rfd_n_s、vbus_v、fet_temperature_c。
`max_hook_cycles`只测应用控制hook，不能冒充整个原生控制ISR的WCET；栈水位每秒采样一次。
新增五组ISR字段覆盖相应handler完整函数体及提前返回，包含期间被其他IRQ抢占的时间；
STOP字段覆盖共享EXTI9_5整体。计数按uint32回绕，峰值用DWT周期差，不含异常进退栈及末尾统计写入开销。
此诊断已实现，不意味着已经完成实板中断期限或WCET验收。
CH394 network_state对应驱动枚举0 Disabled、1 ResetLow、2 ResetWait、3 Identify、4 Configure、
5 OpenSocket、6 WaitCommand、7 WaitOpen、8 Monitor、9 Backoff；last_error：0无、1配置、2SPI、
3寄存器回读、4命令超时、5Socket超时、6IP冲突、7计数异常。
PHY就绪、TCP连接、HELLO会话和训练控制权是不同状态，不能互相代替。

### V1.3 CH394 命令超时快照（仅追加 Fibre 属性）

`network_snapshot_sequence` 为0表示本次网络配置后尚无命令超时快照，为1表示首次采集已完成（可能仅部分有效）。快照保留至下次网络init；不随正常重试或deinit清除。它不是跨配置单调递增的计数器。

`network_failed_state` 与原state枚举一致；`network_last_command` 是最后成功写入芯片的命令。`network_snapshot_valid` 按位表示读取有效：0x01=sn_mode/sn_ctrl/sn_int/sn_sta/sn_port，0x02=mode_reg，0x04=phy_cfg，0x08=chip_config，0x10=reg_page；全部有效为0x1f。字段统一带 `network_` 前缀。无效字段的0不表示实际寄存器为0。

读取的是超时后、复位前的真实寄存器，不是预期配置。5次传输依次执行，不是同一时刻的硬件快照；getter仅返回网络任务发布副本。首次超时复位前增加有限SPI采集延迟。原命令号、帧格式、63字Diagnostics及原Fibre属性均保留。新镜像的对象布局与SRAM地址可能变化，不能复用旧固定地址OpenOCD采样脚本。

2026-11-03 临时软件对照：仅 V1.3 且 `REHAB_REAL_MOTOR=0` 时，OPEN 命令清零等待上限从100ms延长到2000ms；仍为逐次poll，不是阻塞延时。WaitOpen状态等待、LISTEN及其他命令仍为100ms，复位低电平回退仍为250ms。因此OPEN一直不完成时重试周期会增长，首次快照也会推迟。诊断完成后应恢复100ms，不能将此改动作为根因修复或电机准入依据。

后续PHY先行对照：仅V1.3且`REHAB_REAL_MOTOR=0`在芯片识别后、配置前进入新增状态10 `WaitLink`。每次poll读取PHY_CFG并发布link，检测到LINKS=1后才进入原配置流程；最多等待10000ms，仍无链路时以新增错误8 `LinkTimeout`进入原复位回退，不生成OPEN超时快照。SPI失败仍报错误2。原状态0..9、错误0..7、帧格式与接口属性保持不变；真实电机标志路径及V1.2不等待此状态。保留上一版2秒OPEN等待，以单独比较PHY先行的影响。参考例程的等待顺序是实验依据，不是已经确认的芯片必需条件；没有链路时不能用此镜像验收离线Socket初始化。


### V1.3 DC ADC read-only observer

Four Fibre uint32 properties are appended after all 105 prior properties: `phase_adc_sequence`, `phase_adc_packed`, `phase_adc_age_ms`, `phase_adc_errors` (internal diagnostic indices 94..97). Framed Diagnostics still returns the result word plus 63 diagnostic words. V1.2 is unchanged.

The observer publishes only the second/DC-calibration ADC acquisition, before the native DC filter. It does not report the first-phase idle zero substitute or calibrated motor current. `packed` bits 0..11 are ADC2/JDR1 (phase B, PC0), 12..23 ADC3/JDR1 (phase C, PC1); bit 24 means all ADC completion checks passed, bit 25 the driver was ready, bit 26 both native conversions returned values with the driver ready, bit 27 PWM MOE was set, bit 31 an acquisition attempt was recorded. Flags describe capture time, not the later getter time. Reserved bits are zero.

An incomplete DC fetch, DC wait timeout or out-of-12-bit sample increments errors and publishes only bit 31, clearing old raw/valid flags. Sequence counts attempts, including failures, modulo 2^32. Age is milliseconds since the last attempt, with unsigned tick subtraction; before any attempt it is UINT32_MAX. If sampling stops, age increases. Readers must check freshness and completion/driver/conversion flags; a recent failed attempt is not valid data. Neither zero errors nor valid conversions qualifies current polarity, absolute accuracy or safe motor operation.

The packed B/C pair and capture flags are one atomic word. Separate Fibre reads of sequence, packed data, age and errors are not a multi-property atomic snapshot and may describe adjacent samples. The board getter masks interrupts only for bounded RAM/tick reads; it does not access ADC registers, SPI, or alter control. Existing control IRQ timing diagnostics remain available; physical timing validation is still pending.

### Retired test-control commands and native V1.3 control

Wire command IDs22..26 are reserved and return Unsupported after the normal session, sequence/replay and CRC checks, regardless of their former payload shape. They are not reused. No test-control hook, lease, stage state machine or 192-byte test status remains. The six test-only Fibre properties have been removed; all earlier V1.3 properties, Status and the 63-word Diagnostics layout are preserved.

The V1.3 peripherals build retains network, HX711, temperature and board diagnostics while application/training motion commands are unavailable. Native motor configuration, calibration and state requests use odrivetool/Fibre directly. Disconnecting a diagnostic TCP connection does not act as a native motor watchdog; configure the native watchdog explicitly when required. STOP handling and native fault protections remain independent of network queries.

V1.3 uses configuration version0x1301. Former test-only0x13B1 configuration is rejected, as are original-board and V1.2 configuration images. Boot remains idle; motor parameters and protection thresholds are configured explicitly through native commands rather than hidden test defaults.

### V1.3 网口台架控制

V1.3 `full` 的 CH394 TCP 会话使用以下命令。按原有流程完成 Hello 和 GetIdentity，核对通道号与序列号，再请求 BenchStatus。多字节字段均为小端。成功响应先返回 32 位结果码，再携带表中的数据。其他传输返回 Unsupported。旧版 `full` 的未接管会话也可能返回 NotOwner。客户端遇到这两种旧版响应后可继续查询诊断。

| ID | 命令 | 请求数据 | 成功响应数据 |
|---:|---|---|---|
| 28 | BenchStatus | 空 | 下表的 92 字节状态 |
| 29 | BenchStart | 5 个 float32，依次为带符号的电角速度、带符号的电角位移、电流、电角加速度和电流斜坡时间，最后为 uint32 时限 | uint32 运行编号 |
| 30 | BenchHeartbeat | uint32 运行编号 | 空 |
| 31 | BenchStop | 空 | 空 |
| 32 | BenchClearFaults | 空 | 空 |

BenchStart 的单位依次为 rad/s、rad、A、rad/s²、s 和 ms。速度与位移方向一致。驱动将本段参数放入 RAM，通过原生状态 9 运行。网口客户端每 100 ms 发送本段心跳。运行期间链路断开或心跳达到 1 s 未更新时，驱动停止并报告原因。BenchStop 可停止当前网口会话的运行，也可确认空闲轴已待机。USB 或训练正在控制时，此命令返回 Busy。原有命令 12 保持锁存停机语义。

BenchStatus 的成功数据格式为 `<5Ii6I4f2IQ3I`（Python struct）。

| 顺序 | 类型 | 字段 |
|---|---|---|
| 1–5 | uint32 | 板版本、stage、当前轴状态、待处理轴请求、状态标志 |
| 6 | int32 | 编码器方向 |
| 7–12 | uint32 | 电机类型、训练已接管（0/1）、台架状态、运行编号、结束原因、平台锁存故障 |
| 13–16 | float32 | 母线电压、欠压阈值、过压阈值、电机 `current_lim` |
| 17–22 | uint32、uint32、uint64、uint32、uint32、uint32 | 系统、轴、电机、编码器、控制器、DRV 故障码 |

状态标志位 0–5 依次表示电机已武装、已校准、驱动就绪、物理 STOP 已触发、硬件锁定、步进方向输入已启用或激活。台架状态 0–2 依次为待机、已接受启动或运行中、正在停止。结束原因 0–6 依次为无、正常完成、用户停止、断线、心跳超时、达到运行时限、板端故障。

### FOC-stewart 六路位置控制

V1.3 `full` 的第 3 个 RH 传输通道为 TCP，继续使用 Hello、GetIdentity、会话序号和 CRC。表中的格式用 Python struct 表示，小端。成功响应先返回 uint32 结果码。

| ID | 请求 | 请求数据 | 成功响应数据 |
|---:|---|---|---|
| 33 | PlatformStatus | 空 | `<7I2f>`，接口版本 1、板端毫秒时钟、状态、组号、已执行帧、状态位、平台故障、杆长 mm、速度 mm/s |
| 34 | PlatformPrepare | `<I7f>`，组号、参考长度 mm、参考编码器圈数、带符号 mm/turn、最小和最大杆长 mm、最大速度 mm/s、最大加速度 mm/s² | 空 |
| 35 | PlatformEnable | `<I>` 组号 | 空 |
| 36 | PlatformSetpoint | `<IIIff>`，组号、帧号、计划执行的板端毫秒时间、杆长 mm、带符号速度 mm/s | 空 |
| 37 | PlatformStop | `<I>` 组号 | 空 |
| 38 | PlatformRelease | `<I>` 组号 | 空 |

状态 0–4 为待机、已准备、启用、停止中、故障。状态位 0–4 为本周期杆长与速度有效、电机已使能、驱动就绪、已回零、原生轴完全待机。杆长换算由当前准备会话在 RAM 中装载。准备通过后仍需显式启用。同步帧由板端在计划时间执行，响应确认入队，状态中的已执行帧用于确认执行。已执行帧连续 200 ms 未更新或 TCP 断开时，板端独立撤销使能。原生、网口台架、训练和六路位置控制互斥，已有命令 12 保持紧急锁存语义。
