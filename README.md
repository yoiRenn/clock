# BiStanceNet 双臂四足抓取 Demo

作者：Tian Zijiao

这个目录是一个给别人快速复现的封装层。它把原来很长的 `object_grasp_experiment/run_object_grasp.py` 命令收进 YAML 配置里，并调用已经验证过的 BiStanceNet-v5 + GridDIRMv3 validator + object-grasp FSM。

一句话：外部模块给左右两个夹爪 TCP 抓取位姿，BiStanceNet 预测狗应该站到哪里，然后 exact validator 逐个验证候选，最后在 IsaacSim 里执行走到位、伸手、夹取、全身抬升和搬运。

## 1. 接口

BiStanceNet 的输入是左右夹爪 TCP 的目标位姿：

```text
T_W_G_L  # left gripper TCP grasp pose in world frame
T_W_G_R  # right gripper TCP grasp pose in world frame
```

每个 grasp pose 至少要包含：

```text
position    : [x, y, z]，单位 m，world frame
orientation : 3x3 rotation matrix，或者 quaternion，但要说明 wxyz / xyzw
side        : left / right，左右顺序必须明确
score       : 可选，BiStanceNet 本身不依赖这个分数
```

代码接口在这里：

```python
from experiments.external_grasp_adapter import GripperGrasp, predict_from_external

left = GripperGrasp(
    position=[1.05, 0.16, 0.05],
    orientation=R_left,
    side="left",
    orientation_kind="matrix",
)
right = GripperGrasp(
    position=[1.05, -0.16, 0.05],
    orientation=R_right,
    side="right",
    orientation_kind="matrix",
)

result = predict_from_external([left, right])
print(result["stance_world"])
```

返回的核心字段：

```text
success        是否找到可执行站姿
source         net_v5_grasp_pair / fallback_...
stance_world   (x_W, y_W, yaw_W, h, pitch)，最终 base 目标
selected_score validator 的最终分数
best_q         左右臂抓取关节角，执行时用于 warm start
```

注意两个 frame：

```text
G = gripper TCP frame，外部 grasp generator 应该输出这个 frame
F = link06 / flange frame，Z1 IK/FK 和 validator 内部使用这个 frame
```

`gripper_frames.py` 里会自动做 `G <-> F` 转换，外部接口不要直接传 link06，除非你明确改了 adapter。

## 2. 直接跑 demo

推荐先 dry-run，不启动 IsaacSim，只检查配置、checkpoint、frame 转换和一次 BiStanceNet 推理：

```bash
cd bistancenet_grasp
conda activate isaacsim
python experiments/run_object_grasp.py --config configs/grasp_default.yaml --dry-run
```

看到最后有：

```text
SMOKE TEST PASSED
```

说明 package、checkpoint 和 dirm 路径基本没问题。

跑完整 IsaacSim GUI demo：

```bash
cd bistancenet_grasp
bash scripts/run_grasp_demo.sh
```

等价于：

```bash
python experiments/run_object_grasp.py --config configs/grasp_default.yaml
```

无 GUI 跑：

```bash
bash scripts/run_grasp_demo.sh --headless
```

打印实际会转成什么底层命令，但不运行：

```bash
python experiments/run_object_grasp.py --config configs/grasp_default.yaml --print-cmd
```

debug 版本会打开更详细的日志，并默认 headless：

```bash
bash scripts/run_grasp_debug.sh
```

## 3. 运行时不会再弹那个 panel

这个 package 的 object-grasp demo 不需要 IsaacSim 里的手动面板。现在默认关闭了：

```text
wbc.py 的 Command Panel / Dual Arm Joint Panel: 关闭
base_viz.py 的 Dual-GORM base panel: 关闭
```

抓取目标由 object-grasp FSM 根据物体 AABB 和配置自动生成，然后直接喂给 BiStanceNet。学长跑：

```bash
bash scripts/run_grasp_demo.sh
```

不需要在 IsaacSim 里点 `Recommend base` 或调 slider。

## 4. 配置文件

默认配置：

```text
configs/grasp_default.yaml
```

最常改的几项：

```yaml
model:
  selector: bistancenet
  num_proposals: 6
  output_frame: grasp_pair

object:
  name: crate_d
  grasp_lateral_clearance: 0.03

execution:
  milestone: "3"      # 1=到预抓取停止，2=抓取+抬升，3/all=搬运
  attach: B           # B=物理夹取，A=kinematic attach 对照
  slow_approach: true

arm:
  mode: pd
  droop_precomp: true

sim:
  headless: false
  video: false
```

完整参数表在：

```text
docs/parameter_reference.md
```

## 5. 算法流程

```text
左右 gripper TCP 目标位姿
-> G/F frame 转换
-> 构造 grasp-pair frame
-> 18D 输入: [pL(3), rot6(RL)(6), pR(3), rot6(RR)(6)]
-> BiStanceNet-v5 输出 K 个连续 base stance proposals
-> GridDIRMv3 exact validator 验证每个 proposal
-> 选择 validator score 最高的 valid proposal
-> 如果全失败，fallback 到 v4-trust net，再 fallback 到 v3 teacher
-> object-grasp FSM 执行 base move / actual-base IK / approach / close / whole-body lift / carry
```

BiStanceNet 输出的站姿格式：

```text
(x, y, yaw, h, pitch)
```

默认 `output_frame=grasp_pair`，含义是相对 grasp-pair frame 的连续站姿 residual。执行前会转成 world stance。

## 6. 关键代码位置

| 事情 | 文件 |
|---|---|
| package 入口 | `experiments/run_object_grasp.py` |
| YAML 转底层 CLI | `bistancenet/config.py` |
| 路径解析 | `bistancenet/paths.py` |
| 外部 grasp 适配 | `experiments/external_grasp_adapter.py` |
| smoke test | `experiments/smoke_test.py` |
| v5 网络 | `.../dirm/bistancenet_v5_cont/model_v5.py` |
| v5 在线推理 | `.../dirm/bistancenet_v5_cont/infer_v5.py` |
| exact validator | `.../dirm/grid_dirm_v3.py` |
| object-grasp FSM | `.../dirm/object_grasp_experiment/grasp_experiment.py` |
| IsaacSim 真实 runner | `.../dirm/object_grasp_experiment/run_object_grasp.py` |
| wbc / LL policy runner | `Whole-body-Learning-for-X30-Z1-Legged-Manipulator-main/source/wbc.py` |

`.../dirm` 的实际路径可以用下面命令看：

```bash
python -m bistancenet.paths
```

## 7. 打包给别人

如果显式 `INCLUDE_DIRM=0` 只打这个 package 本体，完整 IsaacSim demo 就仍然依赖对方机器上的 IsaacLab checkout 里有你的 runtime 代码。

推荐打包方式（现在默认就会带 runtime）：

```bash
cd bistancenet_grasp
bash scripts/package_release.sh
```

等价于：

```bash
INCLUDE_DIRM=1 bash scripts/package_release.sh
```

`INCLUDE_DIRM=1` 会额外打进去：

```text
vendor_dirm/   # dirm 运行时代码，排除训练大数据
wbc.py         # source/wbc.py，确保用的是你这份 runtime
release_env.sh # 设置 BISTANCE_DIRM 指向 vendor_dirm
```

对方解压后：

```bash
cd bistancenet_grasp
source release_env.sh
conda activate isaacsim
bash scripts/run_grasp_demo.sh --dry-run
bash scripts/run_grasp_demo.sh
```

如果对方不是把包放在 IsaacLab 仓库里面，还需要指定 IsaacLab 根目录，让 launcher 找到 `isaaclab.sh`：

```bash
export ISAACLAB_ROOT=/path/to/IsaacLab
source release_env.sh
bash scripts/run_grasp_demo.sh
```

说明：`wbc.py` 和 `dirm/` 可以随包带走；但 IsaacSim/IsaacLab 本身、extensions、机器人 asset 和 conda 环境还是需要目标机已有。

## 8. 常见问题

### 找不到 `isaaclab.sh`

设置：

```bash
export ISAACLAB_ROOT=/path/to/IsaacLab
python -m bistancenet.paths
```

确认输出里：

```text
isaaclab.sh exists=True
```

### 找不到 `dirm` 或真实 runner

如果用 release 包：

```bash
source release_env.sh
python -m bistancenet.paths
```

确认：

```text
dirm exists=True
real_run exists=True
```

### IsaacSim 里弹出 panel

正常 package demo 不应该再弹。确认你跑的是：

```bash
bash scripts/run_grasp_demo.sh
```

而不是直接跑 `wbc.py --gorm_base`。后者是交互式 GORM 可视化工具，会创建 panel。

### 想录视频

改 `configs/grasp_default.yaml`：

```yaml
sim:
  video: true
  video_length: 600
  video_dir: logs/object_grasp_videos
```

或者用底层 runner 的视频参数。

## 9. 当前 scope

当前系统不是完整 perception-to-grasp。它的输入是左右两个已经给定的 gripper TCP grasp poses。点云 grasp generator / perception module 可以接在前面，但不在这个包里。

这个包负责：

```text
双臂 grasp poses -> 可执行 base stance -> IsaacSim 中完成抓取 demo
```
