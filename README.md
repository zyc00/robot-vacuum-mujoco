# 扫地机器人拆装资产 / MuJoCo

已提供可运行的 MuJoCo 场景、分件 STEP、OBJ/STL、GLB 和建模源码。主要场景依据你提供的两个视频及补充照片设计，适合接入机械臂进行维护操作任务。

这是原创的近似仿真资产，不是科沃斯厂家 CAD，也不是实物尺寸复刻。视频用于确定可见布局、动作方向和拆装关系；尺寸、质量、惯量和隐藏连接结构均为设计估计。

## 任务专用接触与动力学 v2

新增独立的 `ContactDualYamTask`：持续按压式滚筒释放、端盖轴向卡紧与轴孔阻力、刮条按扣与导向、箱盖翻扣与密封阻力，以及带水载荷的水箱取放。策略只能通过电机控制和接触操作，不能调用 `release/latch` 切换装配状态。[三段 RTX 机制对照视频](https://zyc00.github.io/robot-vacuum-mujoco/docs/contact_v2/#videos)（外部载荷测试，非 agent 操作） · [机制对照图与旧动作审计](https://zyc00.github.io/robot-vacuum-mujoco/docs/contact_v2/) · [参数、测试与启动说明](docs/contact_dynamics_v2.md)。

这是一版**基于机制假设的降阶模型，尚未用实物测力标定**。原有 8/10 和十条视频属于下述 v1 简化模型，不能作为新版或真实拆装的成功率。

**新 agent 在 v2 的独立最终测试：6/10 通过。** 独立会话从头编写控制器，进行了 51 次开发尝试，随后冻结代码，各任务只复测一次。滚筒拆装、端盖拆卸、刮条拆装和水箱盖拆卸通过；端盖安装、水箱整体取放和水箱盖安装失败。物理模型未调整，最终动作已全部独立回放核验。

[观看新版 agent 的全部十条视频，包含四条失败](https://zyc00.github.io/robot-vacuum-mujoco/docs/contact_v2/agent/index.html) · [新会话控制器、完整记录与测试限制](experiments/contact_v2_20261222_01/README.md)。视频为 1080p / 30 FPS RTX 离线导出，按仿真时钟原速播放；页内可跳到掉落发生的时刻。当前测试提供位姿、接触和 IK，初始状态固定，不代表纯视觉或随机场景成功率。

## 用本地 Codex 比较模型

新增 [Codex 多模型评测入口](docs/codex_model_harness.md)，直接支持本机已有的 `codex --model inkling-2-mini` 配置。每个模型启动独立会话，从头开发控制器；固定开发预算后冻结代码，使用 contact-v2 物理逐项复测并独立回放。支持 EGL / 实时 RTX、重复实验、超时处理和逐任务对比报告。

Clone 后安装 `requirements-harness.txt`，先运行 `python -m robot_bench.agent_harness doctor --renderer egl`；随后用 `run --model inkling-2-mini --smoke --renderer egl` 检查模型连接和完整流程。完整安装命令、RTX 配置及评分边界见上述文档。本仓库没有预先宣称 inkling 的测试成绩。

## 双臂 YAM + 实时 RTX benchmark（v1 归档）

新增两台 YAM / linear_4310 夹爪、10 个维护拆装子任务，以及独立 coding-agent 评测接口。MuJoCo 以 500 Hz 做物理模拟，NVIDIA Omniverse `ovrtx` 同步实际刚体位姿并实时路径追踪；浏览器和 agent 都能获取同一场景的 RTX 画面。RTX 4090 上初测 720p HTTPS 浏览器约 29 FPS，未启用插帧。

[部署、任务定义、隔离与评测说明](docs/dual_yam_benchmark.md)。动作执行期间实时推进，等待 agent 下一条动作时暂停物理。当前基线允许读取位姿和接触信息，属于带状态辅助的 coding-agent 测试。

首个独立 agent session 的最终测试 **8/10 成功**：滚筒、端盖、刮条和水箱盖的拆装均通过，水箱整体取放未通过。十项均为固定初始状态下的一次测试；全部动作已独立回放核验。[观看双臂操作视频与结果](https://zyc00.github.io/robot-vacuum-mujoco/docs/dual_yam/) · [实验报告、控制器与动作记录](experiments/dual_yam_20261222/README.md)。

视频页已收录全部 **10 条 1080p / 30 FPS RTX 回放**，包括两次未完成的任务。每项使用适合操作位置的固定斜侧机位，减少夹爪与零件的遮挡；动作原速连续播放，支持全屏和 MP4 下载。[相机配置](configs/yam_replay_cameras.json)已保存，可按[渲染说明](docs/dual_yam_benchmark.md)复现。这些是离线导出的视频，实时性能仍以上述 720p 测量为准。

![双臂 YAM 与透明水箱的实时 RTX 截帧](docs/dual_yam/live_rtx.webp)

![机器人与基站的光追总览](assets/maintenance_vacuum/appearance/renders/hero.png)

## 几何细化、透明水箱与光追预览

**[打开 HTTPS 图库与新旧对比](https://zyc00.github.io/robot-vacuum-mujoco/?v=4) · [GitHub 备用图库](docs/gallery.md)**。图库无需连接仿真服务器或开放 8765 端口。

已按参考视频和官方产品图补充 12 组 PBR 材质、48 张贴图，以及可导入 NVIDIA 工具的 USD 场景。外观加入轮胎齿纹、主刷螺旋叶片、螺钉沉孔、壳体分缝、48,000 条弯曲纱线，以及 HDRI 摄影棚照明。本次补充透明水箱、可见液面、独立箱盖与可转动翻扣；视觉细化网格不增加碰撞或质量，箱盖和卡扣的拆装模型另有碰撞代理与关节。

![滚筒与塑料材质的 Cycles 光追参考](assets/maintenance_vacuum/appearance/renders/roller.png)

[完整材质与渲染说明](docs/materials_and_rendering.md) · [NVIDIA USD 入口](assets/maintenance_vacuum/appearance/studio_rtx.usda) · [带材质 GLB](assets/maintenance_vacuum/appearance/vacuum_materials.glb) · [Blender 场景](assets/maintenance_vacuum/appearance/studio.blend)

以上静帧由 Blender Cycles / RTX 4090 OptiX 生成。原 MuJoCo 查看器使用基础色贴图；新的双臂 RTX 服务已实际运行 NVIDIA runtime，并将透明水箱和水材质转换为 MDL 折射材质。两种查看器的运行方式不同，见上面的 benchmark 说明。

## 先看主要场景

入口：[`assets/maintenance_vacuum/mjcf/scene.xml`](assets/maintenance_vacuum/mjcf/scene.xml)。

| 任务 | 物体与操作 | 当前仿真实现 |
|---|---|---|
| 滚筒拆装 | 按蓝色按钮 → 提出滚筒与端盖 | 弹簧滑块有 4 mm 行程；超过 2 mm 才允许释放滚筒安装约束 |
| 端盖拆装 | 滚筒取出后，沿轴向拔出端盖 | 端盖是独立 free body；轴插入滚筒中空孔，目标位姿跟随滚筒 |
| 刮条拆装 | 取出滚筒后，提取长条刮片 | 独立刚体、抓取位点和顺序检查；夹扣弹性用事件抽象 |
| 基站水箱取放 | 抓住水箱前部凹槽，向上提取或插回 | 透明水箱、可见静态液面、空心槽壁和导向条；与滚筒任务相互独立 |
| 水箱盖拆装 | 打开翻扣 → 取盖；盖合 → 关扣 | 独立箱盖、带弹簧的翻扣铰链、开闭角度检查 |

机器人已在夹具中倒置；翻转整机不是当前任务。主刷、轮组、边刷和另一只水箱提供固定的外观上下文。水箱盖为独立刚体，照片中的翻扣连接箱盖与箱体：开扣后才能取盖，盖合并关扣后才能锁定。翻扣使用有弹簧和限位的转动关节近似，未模拟塑料弹性咬合。按钮与翻扣也导出了单独 STEP。

- [装配总 STEP](assets/maintenance_vacuum/cad/assembly.step)
- [GLB 模型](assets/maintenance_vacuum/assembly.glb)
- [拆装示意动画](assets/maintenance_vacuum/preview/maintenance.gif)
- [尺寸、抓取点、连接关系和视频时间戳](assets/maintenance_vacuum/manifest.json)
- [参考视频观察记录](docs/reference_notes.md)

## 运行

在仓库根目录运行。环境已安装在 `.venv`，依赖由 `uv.lock` 固定；新环境使用 Python 3.10–3.12，`.python-version` 选择 3.10。

```bash
uv sync --cache-dir .cache/uv

# 桌面交互查看，关闭窗口退出。
.venv/bin/python -m robot_bench.task --asset maintenance_vacuum --viewer

# 浏览器远程查看（启动时输出带访问令牌的链接）。
.venv/bin/python -m robot_bench.web_viewer --host 0.0.0.0 --port 8765

# 零件散放在桌上的初始状态。
.venv/bin/python -m robot_bench.task --asset maintenance_vacuum --mode disassembled --viewer

# 无窗口：推进 1000 步并输出对象状态。
.venv/bin/python -m robot_bench.task --asset maintenance_vacuum --steps 1000

# 功能与物理检查。
.venv/bin/python -m unittest discover -s tests -v
```

浏览器查看器实时显示 MuJoCo / EGL 渲染，支持旋转、缩放、平移、相机预设、物理暂停、抓取点和散件状态。拆分展示是暂停物理的静态示意。每个浏览器标签页有独立的场景状态，最多同时打开 4 个。默认只监听 `127.0.0.1`；以上命令监听服务器网卡。访问令牌保存在 `.cache/viewer-token`，无令牌的路径不能访问场景。

如果服务器的 8765 端口无法直接访问，可以在本机执行 `ssh -N -L 8765:127.0.0.1:8765 用户名@服务器地址`，然后把启动链接的主机名换成 `127.0.0.1`，保留端口和令牌路径。

## 接入机械臂 / agent

```python
from robot_bench.task import ASSET_DIR, VacuumTask

task = VacuumTask(ASSET_DIR.parent / "maintenance_vacuum")
model, data = task.model, task.data

grasp = data.site("grasp_water_tank").xpos.copy()
goal = task.target_pose("water_tank")  # xyz + quaternion(wxyz)

# 这些是安装/释放事件，不是机械臂运动命令。
task.release("water_tank")
# 用你自己的机器人控制器抓取、移动并放回水箱。
# 只有位姿、速度、顺序和接触检查通过，下面才会成功：
task.latch("water_tank")

obs = task.observation()
```

场景中可拆零件均为顶层 free body，通过可切换的 MuJoCo equality weld 保持装配。`release()` 只关闭约束，`latch()` 只开启约束，均不修改零件位置。端盖焊接到滚筒，水箱焊接到基站，箱盖焊接到水箱；翻扣是箱盖的子刚体，具有独立铰链关节。其余装配约束连接底盘。

箱盖任务使用 `water_tank_lid`，翻扣关节为 `tank_lid_latch`，抓取点为 `pull_tank_lid_latch`。控制器把翻扣转到至少 0.70 rad 后，`release("water_tank_lid")` 才允许取盖；盖子对齐且翻扣回到 0.10 rad 内后，`latch("water_tank_lid")` 才允许锁定。这些角度是任务预设，不是实物测量。`observation()["latches"]` 提供角度和开闭状态。

每个可拆件有 `grasp_<name>` 和跟随实际装配父体的 `target_<name>` site。按钮有 `press_roller_release_button` site。夹爪闭合轴、抽取方向和相对姿态写在 manifest 中；site 朝向是对象局部框架，接入机械臂时需转换为工具坐标约定。

`latch()` 默认要求位置误差 ≤3 mm、转角误差 ≤6°、线速度 ≤0.02 m/s、角速度 ≤0.2 rad/s，且零件碰撞穿透不超过 0.2 mm。软件容差可以大于机械间隙，碰撞检查仍会拒绝插槽干涉。成功标志区分“约束已释放”与“零件已离开装配区域”。

`set_pose_for_preview()` 是重置/调试工具，会直接设置位置并携带已安装的子件。测试中的状态循环和 GIF 使用了此工具，不是机械臂策略成功的证据。

`VacuumTask` 本身仍是物体级环境；新增的 `DualYamTask` 提供双臂、夹爪、受限电机控制和只用于规划的 IK。独立评测服务限制 agent 只能通过动作 API 操作，成功结果由外部评测器记录并回放验证。尚未提供 Gym 训练接口或经过训练的策略；IK 也不等于无碰撞运动规划。

## 文件、单位与重建

| 文件 | 内容 / 单位 |
|---|---|
| `cad/*.step` | 每个刚体的实体几何及彩色总装，毫米 |
| `meshes/*.obj` | 每个视觉组件，米，零件局部原点 |
| `meshes/*.stl` | 每个完整刚体，坐标按米；STL 本身不记录单位 |
| `assembly.glb` | 已装配姿态的彩色网格，米；无物理连接信息 |
| `mjcf/scene.xml` | 物理场景，SI 单位；Z 轴向上，桌面高 0.4 m |
| `manifest.json` | 目标姿态、局部抓取点、父子连接、质量、代理碰撞体和任务顺序 |

空心滚筒、基站槽和尘盒使用多个碰撞形状保留孔洞。MuJoCo 的视觉网格不参与碰撞，避免单个凸包封住可插入空间。质量是手工估计；惯量采用均匀包围盒近似。

```bash
# 修改建模源码后重新生成所有资产。
.venv/bin/python -m robot_bench.build_maintenance
.venv/bin/python -m robot_bench.build

# 在可用 EGL 的环境中渲染预览；也可自行设置 MUJOCO_GL=osmesa。
.venv/bin/python -m robot_bench.preview_maintenance
.venv/bin/python -m robot_bench.preview --animate
```

[`robot_bench/build_maintenance.py`](robot_bench/build_maintenance.py) 定义视频参考场景；[`robot_bench/build.py`](robot_bench/build.py) 提供 CAD/MJCF 导出和通用模块化机体。STEP 保留实体几何；参数化修改应使用 Python 源码重新生成。

## 额外的通用整机拆装模型

保留了最初的 [`modular_vacuum`](assets/modular_vacuum/mjcf/scene.xml)：1 个固定底盘和 12 个可拆件，包括 4 颗紧固件、上盖、左右轮组、电池、风机、尘盒、主刷盒和拖布盒。它采用从上方维护的教学布局，与视频中的实际维护顺序不同。

```bash
.venv/bin/python -m robot_bench.task --asset modular_vacuum --viewer
```

该场景适合较长序列的抽象装配任务。紧固件没有真实螺纹，`release()` 表示外部工具操作已完成；没有拧螺丝的扭矩/旋转进度模拟。

## 验证范围

测试覆盖装配静置、散件落地、卡扣按压与回弹、前置操作检查、父子装配位姿跟随、端盖轴向抽取、滚筒/内部模块及水箱的抽取与反向插入路径，箱盖卡扣的解锁/复位与力矩响应，以及复位和装回条件。另检查导向槽确实会阻挡错误位置的插入。

这些检查验证资产和任务接口的功能。真实卡扣刚度、织物形变、软管/线束、液体、传感器及 sim-to-real 精度不在当前模型范围内。
