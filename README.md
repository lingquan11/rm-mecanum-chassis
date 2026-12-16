[English](#english) | [中文](#中文)

![C](https://img.shields.io/badge/C-111111?style=flat-square) ![CAN 3](https://img.shields.io/badge/CAN_3-555555?style=flat-square)

---

## English

# Mecanum-Wheel Chassis Control

Closed-loop wheel speed control in C (FreeRTOS) for a four-wheel DJI M3508 + C620 mecanum chassis on CAN3 (motor IDs 1–4).

| Item | Details |
|---|---|
| Motors | 4× DJI M3508 + C620 ESCs |
| Bus | CAN3 |
| Motor IDs | 1–4 |
| Control | Speed control: X-configuration mecanum inverse kinematics maps body velocity (`vx`, `vy`, `wz`) to target wheel RPM, and four independent speed-loop PIDs compute the current commands packed into CAN frame `0x200` (no angle loop) |

Built against FreeRTOS and the team's internal BSP (`PID.h`, `Motor.h`, `DJI_Motor.h`, `Task_Can.h`, `sysconfig.h`), which is not included in this repository.

## Files

- [`app_config.h`](app_config.h): Centralized parameters for motor IDs, CAN bus, wheel directions, PID gains, half-wheelbase, half-track width, wheel radius, and FreeRTOS task priorities.
- [`chassis.c`](chassis.c) / [`chassis.h`](chassis.h): Mecanum kinematics solver (`Chassis_Solve`), output-shaft-to-rotor gear-ratio conversion, per-wheel speed-loop PID step, and `0x200` CAN current frame packing.
- [`chassis_app.c`](chassis_app.c) / [`chassis_app.h`](chassis_app.h): FreeRTOS integration layer that creates the CAN TX queue/task, registers the four M3508 motors, runs the 1 ms chassis loop, and exposes `ChassisApp_SetCmd` (target body velocity) and `ChassisApp_FeedDJI` (CAN RX frame hook).
- [`pid_app.c`](pid_app.c) / [`pid_app.h`](pid_app.h): DJI motor CAN feedback router (`DJIFeedback_Route`), plus shared GM6020 PID tasks from earlier bring-up stages.

---

## 中文

# 麦轮底盘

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
