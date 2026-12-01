# 六自由度平台版 · FOC-stewart-USB-open-loop

双击 `启动六自由度平台版.cmd`，程序默认进入「实机 USB」六路开环测试并自动连接。板卡接电脑 USB 数据线即可，无需交换机或网口通道配置。右上角可切换到「仿真」或「实机网口」。

Windows 上位机使用 Tkinter、NumPy、SciPy 和 pySerial。「实机网口」滚球使用 OpenCV。安装环境可用 `python -m pip install -r requirements.txt`。

## 六板 USB 开环试验

1. 六块 V1.3 板使用同一份 `firmware/FOC-stewart-USB-open-loop.hex`。更新应用区并保留原板 NVM。接入六路 USB，窗口按序列号核对板卡身份。
2. 在「板卡登记与参数」按物理杆号录入序列号、单杆实测的伸出符号（正电角伸出填 `+1`，负电角伸出填 `-1`）、已验证的电流 A 和建流时间 s。设置保存在本机 `boards.json`。未登记的 USB 序列号显示在状态区。旧固件可读取身份和诊断，开环联动需更新固件。
3. 先选「Z 升降」和 25 rad，核对六路预览后启用。速度以 20 rad/s、加速度以 10 rad/s² 为参考，按各腿电角目标比例分配。首档动作方向正常时，可按辨识需要用 50 rad、80 rad。在装配参考中位，从图纸或装配记录填入参考高度后，可选横滚、俯仰、X/Y 平移与偏航。参考高度供几何比例计算，试验输入与记录使用电角量。
4. 每项从装配参考位姿开始，先正向、回参考、再反向和返回，共三组。记录实际主运动方向、可见串动、卡滞和停机表现。累计 rad 来自开环控制器的电角指令积分。填写「现场观察」后导出本次 CSV。若停机后出现可见下沉或持续移动，中止后续动作。

六路确认准备及定时启动后，上位机每 50 ms 发送组心跳。任一路拒绝、失联、报错或超时会触发全组停止请求。板端 200 ms 未收到有效心跳时独立撤驱动。只有六路回读 `IDLE` 且 PWM 关闭后才确认停止。重连只查询状态。仿真入口可试用水平升降和滚球。

## 网口联动

已有网口台架可继续使用「实机网口」。通道 1–6 的 TCP 地址为 `192.168.11.21–26:39400`，电脑网口用 `192.168.11.10/24`。同一块板只允许一个平台控制会话。

## 网口闭环实机标定

实机联动先确认六路的位置反馈与参考点、上下限位、行程与载荷下的停止保持，再标定几何和姿态。填写并验证 `platform_calibration.json` 的逐杆数据后才可开放运动。随包示例数据只用于仿真和连接检查。

每根杆的标定字段为 `reference_mm`、`reference_turns`、`mm_per_turn`、`min_mm`、`max_mm`、`max_speed_mm_s` 和 `max_accel_mm_s2`。长度统一为两端铰点转动中心之间的毫米距离。使用实际测得的带符号换算，使 `杆长 = reference_mm + mm_per_turn × (编码器圈数 - reference_turns)`。平台几何与滚球轮廓的配置和传感器标定独立于网口登记。

全组跟踪保护使用实测确定的 `following_error_mm` 和 `following_error_s`。几何文件可通过启动参数 `--platform` 指定。实机 `envelope` 填写由关节朝杆内的 `base_joint_axes` 和 `top_joint_axes`，均为按杆顺序的 6×3 单位向量。再填写 `base_max_angle_deg`、`top_max_angle_deg`、含突出零件的 `rod_radius_mm` 和 `rod_pair_margin_mm`。软件逐采样检查关节角和杆间距离。盘面、底座与线束的干涉由机械验收确认。

IMU 桥接程序把 `timestamp_ns`（Unix 纳秒）、`roll_deg` 和 `pitch_deg` 原子写入 `imu.json`。上位机要求 150 ms 内的数据。滚球相机还需完成 `camera_calibration.json` 中的镜头和盘面标记标定。首次启动仿真不打开相机。

## 验证

用装有 NumPy 和 SciPy 的解释器执行 `python -B -m unittest discover -v`。开环模拟验收覆盖预设方向及比例、六路定时启动、准备失败、掉线及停机。烧录后先核对六路身份与 PWM 状态，再进行空载短动。
