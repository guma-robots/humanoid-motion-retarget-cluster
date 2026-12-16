> **旗舰系统仓 [`guma-robots/guma-motion-studio`](https://github.com/guma-robots/guma-motion-studio) 的纯 Python 开源配套工具** —— 完整多场景全身编排、神经接缝拼接（`~19 ms/seam`）与 50 Hz 闭环物理防抖修复架构请参阅 `guma-motion-studio`。

<div align="center">
  <h1>人形机器人动作重定向与聚类工具</h1>
  <p><strong>零第三方依赖的 BVH / NPZ → 宇树 G1（29-DoF）/ H2-X（31-DoF）运动学重定向器、NumPy / MuJoCo 通用 <code>.npz</code> 导出器、浏览器交互式骨架回放与 <code>0.90x</code> 关节限位热力图预览台，以及确定性动作聚类引擎。</strong></p>
  <p>
    <a href="README.md">🌎 English</a> |
    <span>🇨🇳 <strong>简体中文</strong></span>
  </p>
  <p>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2563EB?style=flat-square" alt="Apache 2.0 协议"></a>
    <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+"></a>
    <img src="https://img.shields.io/badge/Version-v2.0.0-16A34A?style=flat-square" alt="v2.0.0">
    <img src="https://img.shields.io/badge/Robots-Unitree_G1_29DoF%20%7C%20H2--X_31DoF-0F172A?style=flat-square" alt="宇树 G1 与 H2-X">
    <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/%E5%B1%9E%E4%BA%8E-GUMA_Unitree_Toolkit-F59E0B?style=flat-square" alt="GUMA Unitree Toolkit"></a>
  </p>
</div>

> **⚡ 1 行命令 30 秒跑通（零第三方依赖）**：`pip install git+https://github.com/guma-robots/humanoid-motion-retarget-cluster.git && motion-retarget retarget --robot g1_29dof --fps 50 --out g1_walk_wave.npz --html-out preview.html --strict`  
> **⭐ 点击右上角 Star 收藏**追踪 2026 宇树 G1/H2-X 重定向与 `.npz` 更新 · **💬 [动作重定向问答](https://github.com/guma-robots/humanoid-motion-retarget-cluster/discussions)** · **📦 [宇树 G1 / H2-X 整机采购与报价](https://www.lllrobots.com/contact.html?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster)** · **🔍 [48 项二手验机指南](https://robotandpet.com/guides/48-point-video-inspection.html?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster)**

## 🎬 宇树 G1 运动学重定向与 Sim-to-Real 物理验证演示

> 点击下方任意预览动图，即可观看 **1080P 高清 MP4** 完整片段。

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_motion_studio_retarget_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_motion_studio_retarget.gif" width="100%" alt="宇树 G1 50 Hz 动作重定向与防抖"></a><br>
      <strong>50 Hz 动作重定向与物理防抖（Unitree G1）</strong><br><sub>人体动作迁移、<code>0.90x</code> 关节限位钳位与闭环物理校验（点击看 1080P）</sub>
    </td>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_g1_sim2real_robustness_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_sim2real_robustness.gif" width="100%" alt="宇树 G1 Sim-to-Real 物理稳定性迁移"></a><br>
      <strong>Sim-to-Real 物理抗扰稳定性迁移</strong><br><sub>MuJoCo 50 Hz 闭环抗扰动平衡策略实机迁移验证（点击看 1080P）</sub>
    </td>
  </tr>
</table>

## ⚡ 30 秒本地跑通（`v2.0.0`）

核心重定向、`.npz` 读写、浏览器骨架回放与聚类均基于**纯 Python `3.10+` 标准库（零第三方依赖）**，导出的 `.npz` 关节/根节点轨迹可被 `numpy.load()` 与 MuJoCo 回放直接读取（接入 `unitree_rl_mjlab` 训练管线时，按仿真器刚体顺序执行正向运动学生成 `body_pos_w` / `body_quat_w` 即可）：

```bash
# 1. 安装
pip install git+https://github.com/guma-robots/humanoid-motion-retarget-cluster.git

# 2. 将内置样例 .bvh 重定向为宇树 G1 (29-DoF) 50 Hz .npz + 生成离线 HTML 骨架回放与热力图
#    （任意目录可直接运行；传入 --input your_clip.bvh 可处理自定义动捕文件）
motion-retarget retarget --robot g1_29dof --fps 50 --out g1_walk_wave.npz --html-out preview.html --strict

# 3. 检查任意 .npz 轨迹并运行有符号 0.90x 关节软限位、逐帧角速度与质心倾角 QA
motion-retarget inspect --input g1_walk_wave.npz --strict

# 4. 启动本地交互式浏览器骨架回放 & 29/31 自由度软限位热力图预览台
motion-retarget serve --input g1_walk_wave.npz --port 8770
# -> 浏览器打开 http://127.0.0.1:8770（空格播放/暂停、帧拖动、逐关节 0.90x 热力图与 .npz 下载）

# 5. 重定向至宇树 H2-X (31-DoF，双足科研与静态展示范围)
motion-retarget retarget --robot h2x_31dof --out h2x_walk_wave.npz --strict

# 6. 在仓库检出目录下运行 v1.0.0 确定性动作描述符聚类
motion-cluster-cli --input examples/synthetic_motion_descriptors.json --k 4 --html-out motion_clusters.html --strict
```

## ✨ `v2.0.0` 核心能力

- **标准 BVH 动捕解析器（`bvh_parser.py`）**：解析任意欧拉角顺序（`ZXY`/`XYZ`/`ZYX` 等）骨骼层级，自动识别 `cm`/`m` 尺度并将动捕 Y-up 坐标系精确共轭转换至机器人右手 Z-up 坐标系。
- **G1 / H2-X 运动学重定向引擎（`retargeter.py`）**：兼容 Mixamo / CMU / 通用骨骼命名，输出宇树官方 G1（29-DoF）与 H2-X（31-DoF）关节序；内置线性 + 四元数 SLERP 重采样、零相位平滑滤波、`0.90x` 关节软限位与角速度斜率钳位及完整 3D 正向运动学。
- **零依赖原生 `.npz` 导出器（`npy_io.py`）**：纯标准库实现 NumPy `.npy` v1.0 / `.npz` 编解码，输出 `unitree_rl_mjlab` / MuJoCo 兼容数组（`fps`、`dof_pos`/`joint_pos`、`dof_vel`/`joint_vel`、`root_pos`、`root_rot`/`root_quat_wxyz`、`root_lin_vel`、`root_ang_vel`、`joint_limits`）。
- **交互式浏览器骨架回放与热力图（`playback_server.py`）**：正/侧双视角 HTML5 Canvas 3D 骨架回放 + 29/31 关节实时 `0.90x` 软限位百分比热力图 + 一键下载 `.npz`，同时支持 `serve` 本地服务与离线单文件 `--html-out` 导出。
- **100% 保留 `v1.0.0` 聚类接口**：`motion-cluster-cli --input ... --k 4 --strict` 完全向后兼容。

本仓库是开源工具箱 **[GUMA Unitree Toolkit（`guma-unitree-devkit`）](https://github.com/guma-robots/guma-unitree-devkit)** 的核心模块之一。

## ⚠️ 适用边界与安全说明

- 多机舞台编舞仅面向 **宇树 G1**（须经物理场地彩排验证）；**宇树 H2 / H2-X** 仅用于双足科研与静态展示。
- 导出的 `.npz` 轨迹上真机前，请务必先在 `unitree_mujoco` / `unitree_rl_mjlab` 完成物理仿真验证，并在真机侧接入龙门保护吊架与有线急停开关。

## 📄 开源协议与维护方

基于 **Apache-2.0 协议**（[`LICENSE`](LICENSE)）开源。  
Maintained by [GUMA Robots](https://www.lllrobots.com/).

---

## 配套开源生态与免登录在线工作台

- **免登录在线交互工作台**：[Robots Studio](https://www.lllrobots.com/studio-demo/) · [Motion Studio](https://www.lllrobots.com/motion-demo/) · [DAQ Center](https://www.lllrobots.com/daq-demo/)
- **2026 选型问答中心与开源工具**：[`lllrobots.com/guides/`](https://www.lllrobots.com/guides/?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster)（8 大赛道全指南） · [`humanoid-daq-audit`](https://github.com/guma-robots/humanoid-daq-audit)（`v1.0.0` 具身数采质检） · [`unitree-used-inspection-cli`](https://github.com/guma-robots/unitree-used-inspection-cli)（`v1.0.0` 48 项二手验机） · [`awesome-unitree-robotics`](https://github.com/guma-robots/awesome-unitree-robotics)（`v1.1.0` 全栈索引）
- **Hugging Face 开源基准数据集**：[`zbr/unitree-sim2real-preflight-bench`](https://huggingface.co/datasets/zbr/unitree-sim2real-preflight-bench) · [`zbr/unitree-2026-tco-roi-benchmark`](https://huggingface.co/datasets/zbr/unitree-2026-tco-roi-benchmark) · [`zbr/humanoid-stage-choreography-bench`](https://huggingface.co/datasets/zbr/humanoid-stage-choreography-bench) · [`zbr/used-embodied-robot-valuation-48pt-bench`](https://huggingface.co/datasets/zbr/used-embodied-robot-valuation-48pt-bench)
- **整机采购与维保生态**：[鼓马机器人商务报价 (`EXW/FOB/DDP`)](https://www.lllrobots.com/contact.html?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster) · [GoomRobot](https://goomrobot.com/?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster) · [机复宝 JiFuBao (`48 项验机`)](https://robotandpet.com/guides/48-point-video-inspection.html?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster)
