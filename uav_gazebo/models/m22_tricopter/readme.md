# m22_tricopter

mk22 倾转三旋翼。网格由 Fusion 模型 `mk22 v13` 导出，外购件已简化为凸包，桨去掉了外缘圈。

坐标：X 机头，Y 左，Z 上，原点在下底板底面中心。

## 舵机编号（`/gazebo/command/tilt1_pos`）

| 编号 | 关节 | 转轴 |
|---|---|---|
| 0 | 右臂 pitch | -Y（Gazebo 系），即机体 +Y 为正，左右同号 |
| 1 | 右臂 roll（挂在右 pitch 件上） | +X（机体 +X 为正，左右同号） |
| 2 | 左臂 pitch | -Y（Gazebo 系），即机体 +Y 为正，左右同号 |
| 3 | 左臂 roll（挂在左 pitch 件上） | +X（机体 +X 为正，左右同号） |

约定：前右下机体系，pitch 绕机体 +Y 为正，roll 绕机体 +X 为正，左右同号。roll 限位暂定 ±90°。

## 电机编号（`/gazebo/command/prop_speed`）

| 编号 | 位置 | turningDirection |
|---|---|---|
| 0 | 右臂上桨 | ccw |
| 1 | 右臂下桨 | cw |
| 2 | 左臂上桨 | cw |
| 3 | 左臂下桨 | ccw |
| 4 | 后桨（可正反转） | ccw |

后桨可正反转：飞控插件里 `<reversible_motors>4</reversible_motors>`，把 4 号电机的飞控输出
0..1 映射成 -1..1 倍最大转速，0.5（PWM 1500）停转，小于 0.5 反转、推力朝下。
ArduPilot 端对应输出通道要按可逆电机（3D 电调）配置。直接发 ROS 话题时给负转速即可反转。

CAD 里同侧上下两副桨的桨叶旋向相同（右侧都是 ccw，左侧都是 cw），和共轴反转不符，
这里按共轴反转设置；实机装桨确定后改 `model.rsdf` 里的 `:dir`。

## 待实测的参数

- 各部件质量、质心、惯量：写在各子模型 `model.rsdf` 顶部，目前是估算值（机体 2.5 kg、pitch 件 0.3 kg、roll 件 0.45 kg、前桨 0.035 kg、后桨 0.01 kg）。
- 电机参数 `prop_motorConstant` 等沿用 tilt_tricopter，前后桨尺寸不同，需要按实测推力改。

## 生成 sdf

```bash
task erb-m22_tricopter:m22_tricopter
```

子模型和网格由 mk22 仓库的 `tools/gen_gazebo_submodels.py` 生成；重新运行会覆盖子模型的 `model.rsdf`，
手改过的质量参数要同步改到脚本里。总模型 `m22_tricopter/model.rsdf` 是手写的，脚本不会动它。

## 飞控插件

使用独立插件 `libArduRotorM22Tricopter.so`（`uav_gazebo_plugin/src/ArduRotorM22Tricopter.cc`），
由 `ArduRotorTiltTricopter` 复制而来，不和 tilt_tricopter 共用。相对原插件增加了：
`<reversible_motors>` 可正反转电机、按 `motor_num`/`servo_num` 实际数量发布话题、
没有前向测距时只告警、固件尚未输出（PWM 0）时电机停转舵机回中位。

## 瓴控 CAN 关节电机模拟（`<lk_can>`，默认关）

真机两臂的 pitch、roll 舵机换成瓴控 CAN 关节电机（协议《CAN通信协议 V2.4》）后，
用这个模拟测 ArduPilot 的 `AP_LKJoint` 驱动。代码在 `uav_gazebo_plugin/src/M22LkJointSim.cc`。

- 打开：`model.sdf` 里 `<lk_can><enable>1`，或启动 Gazebo 前设环境变量 `M22_LK_CAN=1`。
  打开后 4 路倾转关节改由 CAN 指令控制，飞控发来的舵机 PWM 不再使用。
- 通信：ArduPilot SITL 的虚拟 CAN 是组播 UDP（`239.65.82.<bus>:57732`，`SIM_CAN_TYPE1 1`）。
  插件加入同一个组，按协议回复 `0x9A/0x9B/0x9C/0x92/0x94/0x93/0x95/0x80/0x81/0x88/0x40/0xA3/0xA4`。
- 节点：1 右 pitch、2 左 pitch、3 右 roll、4 左 roll，减速比 `ratio` 默认 10（和台架电机一样）。
- 电机模型：0xA4 的目标经过速度上限（帧里的速度字段和 `max_speed` 取小）和加速度上限 `accel`，
  得到参考角，再交给原来的关节位置 PID 跟踪。回复里的角度、速度取 Gazebo 关节的真实值。
  `accel`、`max_speed` 是估的，要用台架电机的阶跃响应标定。
- 故障注入（环境变量优先于 SDF）：

| 环境变量 | SDF | 含义 |
|---|---|---|
| `M22_LK_INIT_TURNS` | `init_turns` | 上电时电机多圈计数偏几整圈（输出端），测飞控的整圈修正 |
| `M22_LK_DROP` | `drop` | 回复丢包率 0~1，1 相当于电机不在线 |
| `M22_LK_LOST_MS` | `lost_input_ms` | 丢输入保护：超过这么久没有运动指令就报 0x080 故障 |
| `M22_LK_ACCEL` | `accel` | 加速度上限，度/秒² |

ArduPilot 端：`CAN_P1_DRIVER 1`、`CAN_D1_PROTOCOL 100`、`LKJ_ID1~4`，见 m22-apm
`Tools/autotest/default_params/gazebo-m22-lkcan.parm`。
