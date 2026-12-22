# 扫地机器人材质与光追图库

[独立 HTTPS 图库与新旧对比](https://zyc00.github.io/robot-vacuum-mujoco/?v=4) · [材质与渲染说明](materials_and_rendering.md)

第二版补充了螺钉沉孔、轮胎齿纹、主刷叶片、壳体接缝和弯曲绒毛。以下为 Blender Cycles / RTX 4090 OptiX 渲染的静态参考图，分辨率 2800 × 1960。几何与材质依据视频估计；拆分位置用于展示，不是 agent 操作录像。

## 整体场景

![倒置扫地机器人与基站](../assets/maintenance_vacuum/appearance/renders/hero.png)

## 滚筒与表面细节

![蓝纹绒面滚筒、橡胶轮胎和颗粒塑料](../assets/maintenance_vacuum/appearance/renders/roller.png)

<details><summary>展开查看第一版同机位，比较结构与材质变化</summary>

![第一版滚筒近景](../assets/maintenance_vacuum/appearance/renders/roller_before.png)

</details>

## 滚筒拆分

![滚筒、端盖和刮条拆分示意](../assets/maintenance_vacuum/appearance/renders/exploded.png)

## 透明水箱与液面

水箱按用户补充改为透明塑料，加入约六成高度的静态水体、液面与弯月面；不是液体动力学仿真。

![透明水箱、可见液面和深色盖板](../assets/maintenance_vacuum/appearance/renders/tank.png)

## 箱盖卡扣与拆盖

照片中的黑色翻扣连接箱盖与箱体；箱盖现为独立零件。MuJoCo 会检查先开扣后取盖、盖合并关扣后装回。以下是静态示意，弹性咬合使用简化模型。

![开扣后取下箱盖](../assets/maintenance_vacuum/appearance/renders/tank_open.png)
