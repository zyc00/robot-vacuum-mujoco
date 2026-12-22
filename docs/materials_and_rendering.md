# 材质与高质量渲染

第二版在近似任务模型上细化视觉几何，本次另将箱盖拆为独立刚体并加入可转动翻扣，形成箱盖拆装任务。新增轮胎齿块、主刷螺旋叶片、万向轮叉架、螺钉沉孔、底部盖板、光学窗口、刮条筋条和水箱成型细节；没有声称从视频恢复实物 BRDF、真实微观结构或精确尺寸。

[`scripts/visual_details.py`](../scripts/visual_details.py) 生成 253 个视觉细节对象，并将它们合并为 28 个按刚体和材质分组的 MuJoCo 视觉网格。细化网格不新增碰撞或质量。箱盖和卡扣的任务模型另有碰撞代理、铰链及装配约束；原水箱的 0.75 kg 近似质量分配为箱体 0.62 kg、箱盖 0.125 kg、翻扣 0.005 kg。STEP 与碰撞代理仍为任务近似；高精度外观在 USD、GLB、Blender 与 `appearance/details/` 中。螺钉、标贴和传感器的具体规格属于参考视频指导下的建模估计，不是厂家数据。

## 依据与材质

| 部位 | 观察依据 | 实现 |
|---|---|---|
| 倒置底盘 | 视频 1 的 10–36 秒可见黑灰色细颗粒表面 | 石墨色塑料，细颗粒法线、粗糙度变化 |
| 滚筒 | 视频 1 的 23–33 秒可见灰白绒面和蓝色斜纹 | 圆柱 UV、连续螺旋纹、细密绒面法线，以及仅用于外部渲染的 48,000 条弯曲纱线；减少第一版的大尺度斑驳 |
| 轮胎与刮片 | 视频 1 可见深色轮胎纹路和深色刮片 | 非金属橡胶；修正旧模型中轮胎纹路的金属外观 |
| 蓝色服务件 | 视频 1 中的卡扣、端盖和边刷轴座 | 较光滑的蓝色聚合物 |
| 水箱和盖板 | 视频 2 可见深色盖板和站体；用户补充箱体透明、可以看到液面 | 有壁厚的透明塑料，独立闭合水体及边缘弯月面；约六成水位仅为展示设定 |
| 箱盖卡扣 | 用户近照及确认：卡扣连接箱盖与箱体 | 黑色带孔翻扣、透明凸舌；翻扣独立转动，打开后才能取盖，盖合并关扣后才能锁定 |
| 外壳表面家族 | 科沃斯官方产品图 | 白色外缘与细颗粒涂层；不把不同地区、不同型号当成同一台实物 |

原始产品照片和视频不随仓库发布。机器人 PBR 贴图由 [`robot_bench/materials.py`](../robot_bench/materials.py) 程序化原创生成；产品照片只用来判断外观，未直接复制到材质中。摄影棚 HDRI 和木质台面使用 Poly Haven 的 CC0 资产，见 [`THIRD_PARTY.md`](../assets/maintenance_vacuum/appearance/THIRD_PARTY.md)。

参考：[科沃斯 T90S PRO 官方页面](https://mall.ecovacs.cn/trade-in-detail-21-6413.html?referer=trade_in_index)、[T90 PRO OMNI 官方页面](https://www.ecovacs.com/us/shop/deebot-robotic-vacuum-cleaner/deebot-t90-pro-omni)。视频 1 标题是 T90S PRO；视频 2 的机型仍不能确认，因此整个场景是两个任务的参考组合，不是某一销售套装的精确复刻。

12 组材质共 48 张贴图：Base Color、Roughness、Normal、Height。滚筒和主刷贴图为 2048 × 1024，其余为 512 × 512。颜色图为 sRGB，其余为线性数据；法线采用 OpenGL +Y。Height 是预留的可编辑源，不在当前渲染中额外叠加位移。各材质的参数和来源记录在 [`materials.json`](../assets/maintenance_vacuum/appearance/materials.json)。

## 查看与重建

[在线 HTTPS 图库与新旧对比](https://zyc00.github.io/robot-vacuum-mujoco/?v=4) · [GitHub 备用图库](gallery.md)。静态图库由 GitHub Pages 托管，不依赖本地 MuJoCo 服务的运行状态或端口。浏览器加载 WebP，点原图可下载完整 PNG。

- [`renders/hero.png`](../assets/maintenance_vacuum/appearance/renders/hero.png)：总览。
- [`renders/roller.png`](../assets/maintenance_vacuum/appearance/renders/roller.png)：滚筒、轮胎和塑料近景。
- [`renders/exploded.png`](../assets/maintenance_vacuum/appearance/renders/exploded.png)：静态拆分示意。
- [`renders/tank.png`](../assets/maintenance_vacuum/appearance/renders/tank.png)：透明水箱提取、液面与折射示意。
- [`renders/tank_open.png`](../assets/maintenance_vacuum/appearance/renders/tank_open.png)：打开翻扣并取下箱盖的静态示意。
- [`studio.blend`](../assets/maintenance_vacuum/appearance/studio.blend)：带灯光、相机的 Blender 场景。
- [`vacuum_materials.glb`](../assets/maintenance_vacuum/appearance/vacuum_materials.glb)：带贴图的分件模型，glTF 的 Y-up 坐标约定。
- [`vacuum_materials.usdc`](../assets/maintenance_vacuum/appearance/vacuum_materials.usdc)：分件 USD 模型，米、Z-up。
- [`studio_rtx.usda`](../assets/maintenance_vacuum/appearance/studio_rtx.usda)：NVIDIA 导入入口，引用 `studio.usdc`，包含相机、灯光和标准 USD Render Settings。

复制 USD 或 Blender 文件时，一并复制同目录的 `textures/` 与 `lighting/`；文件使用相对贴图路径。GLB 的贴图已内嵌。

```bash
# 生成 PBR 贴图和 UV，并更新现有 MuJoCo 场景的基础色材质。
.venv/bin/python -m robot_bench.materials

# Blender 3.6.15 已验证。使用你自己的 Blender 可执行文件路径。
blender --background --factory-startup --python scripts/render_materials.py -- \
  --samples 768 --width 2800

# 将细化后的外观附加到 MuJoCo，生成网站用图。
.venv/bin/python -m robot_bench.detail_assets
.venv/bin/python scripts/build_gallery.py

# USD 入口与结构验证的可选依赖。
uv sync --extra render --cache-dir .cache/uv
.venv/bin/python -m robot_bench.export_rtx
.venv/bin/python -m robot_bench.validate_appearance
```

外部渲染使用 RTX 4090 / OptiX 的 Blender Cycles；默认 2800 × 1960、最多 768 samples、自适应采样阈值 0.003、降噪、20 次最大反弹、16 次透射反弹、f/11 景深，以及 Filmic 色彩管理。Poly Haven 的摄影棚 HDRI 提供环境反射，辅以三盏面积光。配置与实测耗时写在 `render_report.json`。当前未在 NVIDIA RTX runtime 中执行这些场景；USD 的材质绑定、UV、相对贴图路径及零件世界位姿已验证。

透明箱体采用透射率 1、IOR 1.47 的塑料预设；水体采用 IOR 1.333。粗糙度和折射参数是建模预设，不是对实物的测量。`--water-fill 0.60` 可设置液面高度比例，范围 0–1；水体是闭合静态网格，随水箱刚体移动，没有新增质量、流体动力学或溢出逻辑。

Blender/Cycles 使用真实透射材质；GLB 导出传输与折射率扩展。Blender 3.6 的 USD 导出会丢失透射设置，因此 `robot_bench.export_rtx` 为 USD Preview Surface 写入透明度近似，保证箱体与水体可见；NVIDIA 中的物理折射仍需设置对应透明材质。

实时浏览器查看器仍使用 MuJoCo 3.6 OpenGL，只显示基础色贴图与近似高光，不显示完整 PBR 法线、粗糙度贴图或细纤维。水箱与水体采用透明度近似，不计算光学折射。页面的“光追参考图”入口展示 Cycles 结果，明确与实时画面分开。

## 选 Omniverse、Isaac Sim，还是 Isaac Lab

这些不是三个同等级的渲染器。对本项目的建议是：需要机器人交互和高质量相机图像时采用 NVIDIA RTX；需要训练接口时再接入 Isaac Lab。高质量最终静帧使用路径追踪及充分采样，不以产品名称判断画质上限。

| 目标 | 选择 | 原因 |
|---|---|---|
| 高质量静帧、视频、材质调试 | Blender Cycles 或 RTX Interactive Path Tracing | 都可进行路径追踪；最终效果取决于模型、材质、灯光、采样和色彩管理 |
| NVIDIA 图形界面、传感器和数据生成 | Isaac Sim 的 Omniverse RTX Renderer | 可在实时与高质量路径追踪之间选择 |
| 大量机器人任务训练 | Isaac Lab + 合适的渲染后端 | Isaac Lab 管理环境和训练；渲染质量由后端与配置决定 |
| 当前 Isaac Lab 的无 Kit RTX 相机流程 | OVRTX | 当前官方文档推荐的新 RTX 后端，不要求启动完整 Isaac Sim |

官方资料：[Isaac Sim 渲染模式](https://docs.isaacsim.omniverse.nvidia.com/latest/reference_material/rendering_modes.html)、[Isaac Lab 渲染后端](https://docs.nvidia.com/isaaclab/concepts/renderers)。按 2026-12-21 查阅；实际安装时需选择相互兼容的版本、GPU 驱动和 Python 环境。

在 Isaac Sim 中打开 `studio_rtx.usda`，选择 `/Studio/Studio_camera`，并切换 **RTX – Interactive (Path Tracing)**。该模式由 NVIDIA runtime 选择，USD 文件本身不会安装或启动 RTX。灯光曝光和色彩管理需要在目标渲染器内校准；USD Preview Surface 不保证与 Cycles 的透光、绒面模型逐像素一致。

## 与拆装仿真衔接

USD/GLB 是视觉资产，没有附加 Isaac Lab 环境、刚体/关节物理 schema 或训练策略。碰撞、卡扣条件和装配约束仍由 MJCF 与 `VacuumTask` 定义；不能把打开 USD 当作已迁移拆装任务。

可从实际 MuJoCo 状态导出每个刚体的世界位姿，让外部渲染器重现同一个状态：

```bash
.venv/bin/python -m robot_bench.render_state --mode disassembled --output .cache/render-state.json
blender --background --factory-startup --python scripts/render_materials.py -- \
  --state .cache/render-state.json --shots hero --skip-export --output .cache/state-preview
```

运行中的控制器可以调用 `snapshot(task)` 导出真实状态。现有静态拆分图仍是几何示意，不是机械臂控制结果。细纤维与视觉倒角不参与碰撞，真实织物接触与形变仍未模拟。
