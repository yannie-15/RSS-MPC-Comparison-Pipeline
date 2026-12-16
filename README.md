# RSS 转向轮底盘运动规划器

这个 C++17 库为转向轮底盘计算下一采样时刻的车体速度。每个控制周期输入当前位姿、实测体速度和一段参考序列，规划器在轮速与转向速率约束下优化体速度增量。

## 选择规划器

| 任务 | C++ 入口 | 参考序列每一行 |
| --- | --- | --- |
| P6 跟踪位置和航向 | [`rss::PositionPlanner<K, N>`](cpp_ocp_qcqp/include/rss/position_planner.hpp) | 世界系位姿 `[x, y, yaw]`，单位 m、m、rad |
| V3 跟踪车体速度 | [`rss::VelocityPlanner<K, N>`](cpp_ocp_qcqp/include/rss/velocity_planner.hpp) | 车体系速度 `[vx, vy, ω]`，单位 m/s、m/s、rad/s |

`K` 是预测步数，`N` 是车轮数。两个规划器都使用 `rss::RobotConfig<N>` 配置底盘几何、采样周期、约束和权重。四轮示例使用 `<20, 4>`，每步默认执行两轮 RSS，采用单精度 HPIPM 的 `SPEED_ABS` 原生参数。

## 单步调用

用 `calculate()` 更新规划结果，再用 `velocity()` 读取下一步的纵向速度、横向速度和角速度。完整 C++17 程序见[配置与单步调用](cpp_ocp_qcqp/docs/user-guide.md#配置与单步调用)。

```cpp
planner.calculate(pose, reference, body_velocity);
const float* next = planner.velocity();
```

参考窗口有 `K + 1` 行。第 0 行对应当前时刻，第 1 行对应下一采样时刻。输出指针指向规划器内部的三个 `float`，下一次计算会更新它们。实机接入前须独立验证数值有效性、物理约束、预测动力学、执行器指令及实时性。

## 构建与接入

- [编译、测试与运行示例](cpp_ocp_qcqp/README.md) · [示例源码](cpp_ocp_qcqp/example/paper_demo.cpp)
- [配置参数与参考窗口](cpp_ocp_qcqp/docs/user-guide.md) · [RSS 计算流程与公式](cpp_ocp_qcqp/docs/architecture.md)
- [嵌入式接入与内存估算](docs/RSS-HPIPM_嵌入式_C++_架构_精简版.md) · [Cortex-M4F 编译与链接检查](cpp_ocp_qcqp/docs/user-guide.md#cortex-m4f-编译与链接检查)
