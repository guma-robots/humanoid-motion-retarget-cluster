<!-- JIFUBAO_TOP_DESK:START -->
> **Engineer & Buyer Direct Desk**: WhatsApp [**`+86 199 0379 9558`**](https://wa.me/8619903799558) | [**3-Field Quote & Email Desk**](https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_top&utm_campaign=humanoid-motion-retarget-cluster) | CN `400-160-6010` / Pre-Owned `400-110-1606`
> **New Unitree Export & Custom Dev**: [**goomrobot.com Wholesale Quote (EXW-DDP)**](https://goomrobot.com/en/wholesale-quote.html?utm_source=github&utm_medium=readme_top&utm_campaign=humanoid-motion-retarget-cluster) | [**Motion Studio Retargeting Desk**](https://goomrobot.com/en/motion-studio.html?utm_source=github&utm_medium=readme_top&utm_campaign=humanoid-motion-retarget-cluster) | [**Shanghai Showroom**](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme_top&utm_campaign=humanoid-motion-retarget-cluster)
> **48-Pt Checked Pre-Owned Unitree**: [**JiFuBao (`robotandpet.com`) 48-Pt Video Inspection**](https://robotandpet.com/en/guides/48-point-video-inspection.html?utm_source=github&utm_medium=readme_top&utm_campaign=humanoid-motion-retarget-cluster) | [**Used Valuation Guide**](https://robotandpet.com/en/guides/used-unitree-g1-go2-b2-valuation.html?utm_source=github&utm_medium=readme_top&utm_campaign=humanoid-motion-retarget-cluster)
> **Hardware Boundaries**: Stage choreography runs on **G1 / R1** only (`H1-2 / H2 / H2-X` are research & static display only); standard `B2 / B2-W / Go2-W` are `IP67` weatherproof only (`!= B2-Ex`, Zone 1/2 needs certified `B2-Ex`); `Go2 AIR / PRO` lack low-level `unitree_sdk2` (use `Go2 EDU`).

| Quick Spec | Verified Scope |
|---|---|
| **Stack** | G1 / R1 Whole-Body Motion Retargeting, 50 Hz Physics Linter |
| **Local Check** | `python3 -m unittest discover -s tests` |
<!-- JIFUBAO_TOP_DESK:END -->

> **Companion Open-Source Utility to [`guma-robots/guma-motion-studio`](https://github.com/guma-robots/guma-motion-studio)** — see `guma-motion-studio` for the full multi-scenario whole-body orchestration, neural seam stitching (`~19 ms/seam`), and 50 Hz closed-loop physics anti-jitter system architecture.

<div align="center">
  <h1>Humanoid Motion Retarget &amp; Cluster</h1>
  <p><strong>Zero-dependency BVH / NPZ kinematic retargeter for Unitree G1 (29-DoF) &amp; H2-X (31-DoF), NumPy / MuJoCo interchange <code>.npz</code> exporter, interactive browser skeleton playback &amp; <code>0.90x</code> joint-limit heatmap viewer, and deterministic motion clustering.</strong></p>
  <p>
    <span>🌎 <strong>English</strong></span> |
    <a href="README_zh.md">🇨🇳 简体中文</a>
  </p>
  <p>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2563EB?style=flat-square" alt="Apache 2.0 License"></a>
    <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+"></a>
    <img src="https://img.shields.io/badge/Version-v2.0.0-16A34A?style=flat-square" alt="v2.0.0">
    <img src="https://img.shields.io/badge/Robots-Unitree_G1_29DoF%20%7C%20H2--X_31DoF-0F172A?style=flat-square" alt="Unitree G1 and H2-X">
    <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/Part_of-GUMA_Unitree_Toolkit-F59E0B?style=flat-square" alt="Part of GUMA Unitree Toolkit"></a>
  </p>
  <p>
    <sub><strong>Systems &amp; Benchmarks:</strong> <a href="https://github.com/guma-robots/guma-motion-studio"><code>guma-motion-studio</code></a> (50 Hz Anti-Jitter + <a href="https://github.com/guma-robots/guma-motion-studio/blob/main/tools/audit_seam_continuity.py"><code>audit_seam_continuity.py</code></a>) &middot; <a href="https://github.com/guma-robots/guma-robots-studio"><code>guma-robots-studio</code></a> (L0–L6 Spatial Brain + <a href="https://github.com/guma-robots/guma-robots-studio/blob/main/tools/validate_semantic_map.py"><code>validate_semantic_map.py</code></a>) &middot; <a href="https://www.lllrobots.com/studio-demo/">Interactive 3D Studio Sandbox</a> &middot; <a href="https://www.lllrobots.com/en/opensource-hub.html">Open-Source Stack Benchmarks</a></sub>
  </p>
</div>

> **⚡ 1-Line 30-Second Quickstart (`0` Deps)**: `pip install git+https://github.com/guma-robots/humanoid-motion-retarget-cluster.git && motion-retarget retarget --robot g1_29dof --fps 50 --out g1_walk_wave.npz --html-out preview.html --strict`  
> **⭐ Star this repo** to track 2026 G1/H2-X retargeting & MuJoCo `.npz` releases · **💬 [Motion & SDK2 Q&A](https://github.com/guma-robots/humanoid-motion-retarget-cluster/discussions)** · **📦 [Unitree G1 / H2-X Quote (`EXW/FOB/DDP`)](https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster)** · **🔍 [48-Pt Used Inspection](https://robotandpet.com/en/guides/48-point-video-inspection.html?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster)**


<!-- R47_2026_VISUAL_HERO:START -->
<div align="center">
  <table>
    <tr>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_coca_cola_baku_show.webp" alt="Unitree G1 stage motion retargeting showcase 2026"><br><sub><strong>2026 Real Hardware Field Clip</strong> · <a href="https://www.lllrobots.com/studio-demo/?utm_source=github&utm_medium=readme_r47&utm_campaign=humanoid-motion-retarget-cluster">Robots Studio Sandbox</a></sub></td>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_yuyuan_taichi_g1.webp" alt="Unitree G1 balance retargeting verification 2026"><br><sub><strong>Export, Duty &amp; 48-Pt Used Guides</strong> · <a href="https://robotandpet.com/en/guides/eu-ce-vat-ddp-robot-import.html?utm_source=github&utm_medium=readme_r47&utm_campaign=humanoid-motion-retarget-cluster">EU CE/DDP Guide</a> · <a href="https://robotandpet.com/guides/faq.html?utm_source=github&utm_medium=readme_r47&utm_campaign=humanoid-motion-retarget-cluster">中文 FAQ</a></sub></td>
    </tr>
  </table>
  <p><strong>30-Second Quickstart:</strong> <code>git clone https://github.com/guma-robots/humanoid-motion-retarget-cluster.git && cd humanoid-motion-retarget-cluster && python3 -m unittest discover -s tests</code></p>
  <p><a href="https://www.lllrobots.com/daq-demo/?utm_source=github&utm_medium=readme_r47&utm_campaign=humanoid-motion-retarget-cluster"><strong>DAQ Center (No Login)</strong></a> · <a href="https://www.lllrobots.com/motion-demo/?utm_source=github&utm_medium=readme_r47&utm_campaign=humanoid-motion-retarget-cluster"><strong>Motion Studio Demo</strong></a> · <a href="https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_r47&utm_campaign=humanoid-motion-retarget-cluster"><strong>GUMA Fleet Quote</strong></a> · <a href="https://robotandpet.com/en/guides/brand-unitree.html?utm_source=github&utm_medium=readme_r47&utm_campaign=humanoid-motion-retarget-cluster"><strong>JiFuBao Unitree 48-Pt Guide</strong></a></p>
</div>
<!-- R47_2026_VISUAL_HERO:END -->
## 🎬 Kinematic Retargeting &amp; Physics Transfer Demos

> Click either preview below to view the full **1080p MP4** real-hardware / physics-verification recording.

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_motion_studio_retarget_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_motion_studio_retarget.gif" width="100%" alt="50 Hz Video-to-Motion Retargeting for Unitree G1"></a><br>
      <strong>50 Hz Motion Retargeting to Unitree G1</strong><br><sub>Kinematic retargeting, <code>0.90x</code> joint-limit clamping &amp; physics anti-jitter verification (click for 1080p)</sub>
    </td>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_g1_sim2real_robustness_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_sim2real_robustness.gif" width="100%" alt="Sim-to-Real Physics Stability Transfer on Unitree G1"></a><br>
      <strong>Sim-to-Real Physics Stability Transfer</strong><br><sub>Closed-loop MuJoCo 50 Hz closed-loop disturbance recovery transferred to physical Unitree G1 (click for 1080p)</sub>
    </td>
  </tr>
</table>

## ⚡ 30-Second Quickstart (`v2.0.0`)

Runs cleanly on **pure Python `3.10+` with zero external dependencies** (exports native NumPy `.npz` joint/root interchange archives readable directly by `numpy.load()` and MuJoCo replay pipelines; note that `unitree_rl_mjlab` training pipelines additionally require a forward-kinematics pass to populate simulator-specific `body_pos_w` / `body_quat_w` tensors):

```bash
# 1. Install
pip install git+https://github.com/guma-robots/humanoid-motion-retarget-cluster.git

# 2. Retarget the bundled sample BVH clip to Unitree G1 (29-DoF) @ 50 Hz with 0.90x limits + standalone HTML playback
#    (works from any directory; pass --input your_clip.bvh to retarget your own mocap file)
motion-retarget retarget --robot g1_29dof --fps 50 --out g1_walk_wave.npz --html-out preview.html --strict

# 3. Inspect any .npz motion clip and run signed 0.90x joint-limit, step-velocity & root-stability QA
motion-retarget inspect --input g1_walk_wave.npz --strict

# 4. Launch the interactive browser skeleton playback & 29/31-DoF joint-limit heatmap viewer
motion-retarget serve --input g1_walk_wave.npz --port 8770
# -> Open http://127.0.0.1:8770 (Play/Pause Space, scrub frames, inspect per-joint % limit heatmap, download .npz)

# 5. Retarget to Unitree H2-X (31-DoF, research & static display scope)
motion-retarget retarget --robot h2x_31dof --out h2x_walk_wave.npz --strict

# 6. Legacy v1.0.0 deterministic clustering (from a repository checkout)
motion-cluster-cli --input examples/synthetic_motion_descriptors.json --k 4 --html-out motion_clusters.html --strict
```

## ✨ What's New in `v2.0.0`

| Component | Module | What It Does |
| --- | --- | --- |
| **Standards-Compliant BVH Parser** | `bvh_parser.py` | Parses `HIERARCHY` / `MOTION` BVH clips in arbitrary Euler orders (`ZXY`, `XYZ`, `ZYX`, ...), auto-detects `cm` vs `m` skeleton scale, and conjugates Y-up mocap frames into right-handed Z-up robotics frames |
| **Kinematic G1 / H2-X Retargeter** | `retargeter.py` | Maps Mixamo / CMU / standard humanoid bone hierarchies to official Unitree G1 (`29-DoF`) &amp; H2-X (`31-DoF`) joint orderings with temporal resampling (linear + quaternion SLERP), zero-phase smoothing, exact `0.90x` soft-limit &amp; velocity slew clamping, and full 3D skeleton FK |
| **Zero-Dep NumPy `.npz` I/O** | `npy_io.py` | Pure-Python `.npy` v1.0 / `.npz` encoder &amp; decoder exporting standard joint/root interchange arrays (`fps`, `dof_pos`, `dof_vel`, `joint_pos`, `joint_vel`, `root_pos`, `root_rot`, `root_quat_wxyz`, `root_lin_vel`, `root_ang_vel`, `joint_limits`) natively loadable by `numpy.load()` |
| **Interactive Browser Playback &amp; Heatmap** | `playback_server.py` | Dual-pane HTML5 Canvas Front/Side articulated FK playback + live 29/31-joint `0.90x` soft-limit heatmap + `.npz` download, available as both `motion-retarget serve` (`127.0.0.1:8770`) and offline `--html-out` |
| **0.90x Kinematic QA &amp; Clustering** | `kinematic_qa.py`, `clustering.py`, `visualizer.py` | Full `v1.0.0` backward compatibility (`motion-cluster-cli --input ... --k 4 --strict`) |

## 📦 Exported `.npz` Interchange Schema (`numpy.load()` / MuJoCo Replay)

| Key | Dtype | Shape | Description |
| --- | --- | --- | --- |
| `fps` | `float32` | `(1,)` | Trajectory sample rate (`30–100 Hz`, default `50 Hz`) |
| `dof_pos` / `joint_pos` | `float32` | `(T, 29)` or `(T, 31)` | Joint positions in official Unitree G1 / H2-X index order (rad) |
| `dof_vel` / `joint_vel` | `float32` | `(T, 29)` or `(T, 31)` | Central-difference joint velocities (rad/s) |
| `root_pos` | `float32` | `(T, 3)` | Grounded pelvis position `[x, y, z]` in meters (Z-up) |
| `root_rot` / `root_quat_wxyz` | `float32` | `(T, 4)` | Pelvis orientation in both `xyzw` and MuJoCo `wxyz` quaternion formats |
| `root_lin_vel` / `root_ang_vel` | `float32` | `(T, 3)` | Pelvis linear (m/s) and angular (rad/s) velocities |
| `joint_limits` | `float32` | `(D, 2)` | Per-joint `[lower, upper]` hardware limits (rad) |

Part of the open-source **[GUMA Unitree Toolkit (`guma-unitree-devkit`)](https://github.com/guma-robots/guma-unitree-devkit)**.

## ⚠️ Scope &amp; Safety Notes

- Multi-robot stage choreography is scoped to **Unitree G1** with physical floor rehearsal; **Unitree H2 / H2-X** is scoped to bipedal research and static display.
- Always validate retargeted `.npz` clips in `unitree_mujoco` / `unitree_rl_mjlab` physics simulation before deploying onto physical hardware with an overhead gantry and wired E-stop.

<details>
<summary><strong>🛠️ Development &amp; Testing</strong></summary>

```bash
# Offline install in a clean venv
pip install --no-build-isolation --no-deps .

# Run full unit, BVH/NPZ round-trip, numpy/MuJoCo compatibility & HTTP playback test suite
python3 -IB -m unittest discover -s tests -v
```

</details>

## 📄 License &amp; Maintainer

Released under the **Apache-2.0 License** ([`LICENSE`](LICENSE)).  
Maintained by [GUMA Robots](https://www.lllrobots.com/).

---

## Companion Open-Source Tools & Online Workbenches

- **Zero-Login Online Workbenches**: [Robots Studio](https://www.lllrobots.com/studio-demo/) · [Motion Studio](https://www.lllrobots.com/motion-demo/) · [DAQ Center](https://www.lllrobots.com/daq-demo/)
- **2026 Answer Hub & Open Tools**: [`lllrobots.com/en/guides/`](https://www.lllrobots.com/en/guides/?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster) (8-Track Q&As) · [`humanoid-daq-audit`](https://github.com/guma-robots/humanoid-daq-audit) (`v1.0.0` Episode QA) · [`unitree-used-inspection-cli`](https://github.com/guma-robots/unitree-used-inspection-cli) (`v1.0.0` 48-Pt Used Inspection) · [`awesome-unitree-robotics`](https://github.com/guma-robots/awesome-unitree-robotics) (`v1.1.0` Index)
- **Hugging Face Benchmark Datasets**: [`zbr/unitree-sim2real-preflight-bench`](https://huggingface.co/datasets/zbr/unitree-sim2real-preflight-bench) · [`zbr/unitree-2026-tco-roi-benchmark`](https://huggingface.co/datasets/zbr/unitree-2026-tco-roi-benchmark) · [`zbr/humanoid-stage-choreography-bench`](https://huggingface.co/datasets/zbr/humanoid-stage-choreography-bench) · [`zbr/used-embodied-robot-valuation-48pt-bench`](https://huggingface.co/datasets/zbr/used-embodied-robot-valuation-48pt-bench)
- **Hardware & Fleet Sourcing**: [GUMA Robots Quote (`EXW/FOB/DDP`)](https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster) · [GoomRobot](https://goomrobot.com/?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster) · [JiFuBao (`48-Pt Inspection`)](https://robotandpet.com/en/guides/48-point-video-inspection.html?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster)

<!-- GUMA-DOCS-CROSSLINK:BEGIN -->
## Field Troubleshooting & Open-Source Companion Docs

- **G1 EDU SDK2 DDS Timeout & Silent `rt/lowstate` Fixes**: https://guma-robots.github.io/docs/g1-edu-sdk2-dds-timeout/
- **Go2 Wi-Fi/AP vs Wired Ethernet SDK2 Routing Conflicts**: https://guma-robots.github.io/docs/go2-wifi-ap-vs-ethernet-sdk2/
- **ROS 2 & CycloneDDS 6-Trap Error Reference**: https://guma-robots.github.io/docs/cyclonedds-errors/
- **48-Point Pre-Owned Unitree Inspection (`NJ-01..NJ-48`)**: https://guma-robots.github.io/docs/48-point-used-inspection/
- **Interactive Developer Hub**: https://guma-robots.github.io/
- **Hugging Face Sim2Real Preflight Bench**: https://huggingface.co/datasets/zbr/unitree-sim2real-preflight-bench
- **Hardware Quote / Lab Support**: https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_crosslink&utm_campaign=humanoid-motion-retarget-cluster
<!-- GUMA-DOCS-CROSSLINK:END -->
