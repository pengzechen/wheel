~/.platformio/penv/bin/platformio device monitor \
  -p /dev/ttyUSB0 -b 115200

当前正常控制程序使用 `Serial0`，波特率 `115200`，命令如下：

| 命令 | 功能 |
|---|---|
| `run` | 启动平衡控制并输出电机扭矩 |
| `stop` | 停止控制，左右轮扭矩清零 |
| `reset` | 重置控制器和状态估计 |
| `control on` | 仅运行计算，不向电机输出扭矩 |
| `control off` | 关闭仅计算模式 |
| `h 0.15` | 设置腿高，范围 `0.07～0.20 m` |
| `v 0.2` | 设置前进速度，范围 `-1～+1 m/s` |
| `v 0` | 停止前后运动指令 |
| `yaw 0.3` | 设置转向角速度，范围 `-1～+1 rad/s` |
| `yaw 0` | 取消转向 |
| `left` | 左转，设为 `+0.5 rad/s` |
| `right` | 右转，设为 `-0.5 rad/s` |
| `straight` | 取消转向，恢复直行 |
| `trim 2.5` | 设置平衡角补偿，单位为度，范围 `-10～+10°` |
| `trim+` | 平衡角补偿增加 `0.1°` |
| `trim-` | 平衡角补偿减少 `0.1°` |
| `status` | 查看运行模式、腿高、速度、转向和 trim |
| `diag` | 输出一次诊断数据 |
| `diag on` | 每秒输出一次诊断数据 |
| `diag off` | 关闭连续诊断输出 |
| `help` | 显示命令帮助 |
| `?` | 等同于 `help` |

注意：

- `run` 后电机会立即参与平衡，调试时应先架住车体。
- `stop` 会同时把速度和转向目标清零。
- 超出范围的数值会自动限制到允许范围。
- 命令输入完成后需要发送回车或换行。


io       MPU、左右轮通信是否成功
acc      三轴加速度和模长
gyro     三轴角速度
wheel    左右轮速度和电流
ekf      theta、theta_dot、速度、偏航角速度
target   目标状态
torque   左右轮计算扭矩及SAT饱和标志
mode     STOP、COMPUTE_ONLY或RUN

mainbody 301.66g
calf link 53.55g
active 12.24g
passive 13.5g
wheel 37.77g
tire 87.2g
wheel all 124.97g



