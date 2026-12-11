# 麦轮底盘

![C](https://img.shields.io/badge/C-111111?style=flat-square) ![CAN 3](https://img.shields.io/badge/CAN_3-555555?style=flat-square)

四个M3508加C620电调，走CAN3，ID是1到4。

| 项 | 内容 |
|---|---|
| 电机 | 4× M3508 + C620 电调 |
| 总线 | CAN3 |
| 电机 ID | 1 到 4 |
| 控制 | 速度控制：麦轮运动学解算四个轮子的目标转速，每个轮子一个速度环 PID 算电流发给电调；没有做角度环 |

用到队里BSP的PID.h、Motor.h、DJI_Motor.h、Task_Can.h、sysconfig.h，BSP不在这个仓库里。

## 文件

- `app_config.h`：配置，ID、CAN口、方向、增益、轴距轮距都在这
- `chassis.c` / `chassis.h`：解算加速度环，把vx、vy、wz换成四个轮子的转速再算电流发出去
- `chassis_app.c` / `chassis_app.h`：底盘任务，负责把四个3508注册好、定时跑解算，对外留了设速度和喂反馈的口
- `pid_app.c` / `pid_app.h`：管大疆电机的反馈路由
