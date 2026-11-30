# 六自由度平台版 · FOC-stewart

双击 `启动六自由度平台版.cmd` 进入仿真。水平升降和滚球各自启动。水平升降显示目标与反馈杆长、平台高度和倾角。滚球可依次练习中心稳球、小圆和沿边绕行，界面显示球轨迹及到盘面边缘的实际模拟余量。

Windows 上位机使用 Tkinter、NumPy 和 SciPy。安装环境可用 `python -m pip install -r requirements.txt`。接入实机相机时还需要 OpenCV。

## 六板接入

1. 按 1–6 给 V1.3 板设置已保存的网口通道。使用同一份 `FOC-stewart` 镜像。通道 1–6 的 TCP 地址为 `192.168.11.21–26:39400`，电脑网口用 `192.168.11.10/24`。
2. 将板卡真实的 12 位序列号写入 `boards.json`。切换实机只读可以核对每块板身份、反馈、状态及故障。登记序列号只是连接设置。
3. 实机联动先确认六路的位置反馈与参考点、上下限位、行程与载荷下的停止保持，再标定几何和姿态。填写并验证 `platform_calibration.json` 的逐杆数据后才可开放运动。交付配置默认只查询。

每根杆的标定字段为 `reference_mm`、`reference_turns`、`mm_per_turn`、`min_mm`、`max_mm`、`max_speed_mm_s` 和 `max_accel_mm_s2`。长度统一为两端铰点转动中心之间的毫米距离。使用实际测得的带符号换算，使 `杆长 = reference_mm + mm_per_turn × (编码器圈数 - reference_turns)`。平台几何与滚球轮廓的配置和传感器标定独立于网口登记。

全组跟踪保护使用实测确定的 `following_error_mm` 和 `following_error_s`。几何文件可通过启动参数 `--platform` 指定。实机 `envelope` 填写由关节朝杆内的 `base_joint_axes` 和 `top_joint_axes`，均为按杆顺序的 6×3 单位向量。再填写 `base_max_angle_deg`、`top_max_angle_deg`、含突出零件的 `rod_radius_mm` 和 `rod_pair_margin_mm`。软件逐采样检查关节角和杆间距离。盘面、底座与线束的干涉由机械验收确认。

IMU 桥接程序把 `timestamp_ns`（Unix 纳秒）、`roll_deg` 和 `pitch_deg` 原子写入 `imu.json`。上位机要求 150 ms 内的数据。滚球相机还需完成 `camera_calibration.json` 中的镜头和盘面标记标定。首次启动仿真不打开相机。

## 验证

用装有 NumPy 和 SciPy 的解释器执行 `python -B -m unittest discover -v`。回环测试使用模拟板。此版的水平升降和滚球为软件验收结果，实机升降、滚球和带载停止需要现场验证。
