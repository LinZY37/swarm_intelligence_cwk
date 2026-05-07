# 基于 Boids 模型的校园人群疏散仿真系统

该项目基于 `python3.11` 实现，不依赖第三方库，直接读取 [map.py](/Users/Jerrylin/Downloads/cwk/map.py) 中的教学楼地图，完成以下功能：

- 随机初始化学生个体
- 按帧执行分离、对齐、聚合、出口吸引、障碍避让
- 支持一楼、二楼联合疏散，二楼经楼梯转移到一楼
- 输出疏散总时间、出口拥堵、密度变化、速度变化
- 自动生成单层或双层伪 3D 动画 `HTML`、统计 `CSV/JSON`、指标图 `SVG`
- 支持多组参数批量仿真与对比

## 运行单次仿真

默认运行双层建筑，总人数 `200`：

```bash
python3.11 boids_evacuation.py --floor both --students 200 --min-speed 0.9 --max-speed 1.5 --output-dir outputs
```

如果只运行单层：

```bash
python3.11 boids_evacuation.py --floor floor_1 --students 120 --output-dir outputs_floor1
```

可选参数：

- `--students`：学生数量
- `--floor`：`floor_1`、`floor_2` 或 `both`
- `--min-speed --max-speed`：速度范围
- `--seed`：随机种子
- `--max-steps`：最大仿真步数
- `--dt`：时间步长
- `--frame-interval`：导出动画帧间隔
- `--exit x,y`：自定义出口坐标，可重复传入

## 输出内容

默认输出到 `outputs/`：

- `summary.json`：总疏散时间、平均速度、峰值密度、出口利用率
- `metrics.csv`：逐时刻指标
- `exit_summary.csv`：各出口拥堵与吞吐
- `animation.html`：可播放动画，双层模式下为一二楼同屏伪 3D 视图
- `evacuation_curve.svg`：疏散进度图
- `density_curve.svg`：密度变化图
- `speed_curve.svg`：平均速度图
- `exit_congestion.svg`：出口拥堵图
- `heatmap.svg`：单层热力图
- `heatmap_floor_1.svg`、`heatmap_floor_2.svg`：双层热力图

## 参数对比分析

```bash
python3.11 scenario_analysis.py --floor both --students-list 120,160,200 --speed-ranges 0.9:1.3,0.9:1.5,1.1:1.8 --output-dir scenario_outputs
```

该命令会自动运行多组场景，并在 `scenario_outputs/` 中生成：

- 各场景独立结果目录
- `scenario_summary.csv`
- `scenario_summary.json`
- `compare_time.svg`
- `compare_density.svg`
- `compare_queue.svg`
- `compare_speed.svg`

## 领导者-跟随者对比实验

```bash
python3.11 leader_follower_experiment.py --floor both --students 200 --leader-ratio 0.02 --leader-weight 0.2 --leader-radius 6.0 --output-dir leader_compare_200
```

该命令会输出两组完整结果：

- `baseline/`：原始 Boids 疏散结果
- `leader_follower/`：加入领导者-跟随者机制后的结果
- `comparison_summary.csv`
- `comparison_summary.json`
- `compare_time.svg`
- `compare_density.svg`
- `compare_queue.svg`
- `compare_speed.svg`

动画、`CSV` 和 `SVG` 输出格式与普通单次仿真保持一致；其中领导者会在动画中以星形标记显示。

## 地图符号说明

- `.`：可通行区域
- `E`：出口
- `T`：楼梯
- `B`：餐桌
- `K`：厨房区域
- `#`：墙壁
