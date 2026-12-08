> **⭐ Part of the All-in-One [GUMA Unitree Toolkit (`guma-unitree-devkit`)](https://github.com/guma-robots/guma-unitree-devkit)** — install the complete Unitree engineering stack with one command, or try the **[Zero-Login 3D Sandbox](https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=module_banner)**.

<div align="center">
  <h1>Humanoid Motion Retarget &amp; Cluster</h1>
  <p><strong>Motion retargeting quality checks, joint-limit screening, pure-Python clustering, and interactive HTML5 scatter-plot viewer for Unitree G1 and H2-X.</strong></p>
  <p>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2563EB?style=flat-square" alt="License"></a>
    <img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+">
    <img src="https://img.shields.io/badge/Robots-Unitree_G1_%7C_H2--X-0F172A?style=flat-square" alt="Unitree G1 and H2-X">
    <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/Toolkit-guma--unitree--devkit-16A34A?style=flat-square" alt="GUMA Unitree Toolkit"></a>
  </p>
</div>

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_motion_studio_retarget_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_motion_studio_retarget.gif" width="100%" alt="Physics-Based Motion Retargeting for Unitree G1"></a><br>
      <strong>Physics Motion Retargeting</strong><br><sub>Click for 1080p clip — video-to-G1 motion transfer</sub>
    </td>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_g1_stage_choreo_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_stage_choreo.gif" width="100%" alt="Unitree G1 Multi-Robot Choreography"></a><br>
      <strong>Unitree G1 Stage Choreography</strong><br><sub>Click for 1080p clip — multi-G1 synchronized routines</sub>
    </td>
  </tr>
</table>

## What It Does

- **Kinematic Safety Screening (`0.90x`)**: Flags motion descriptors that approach joint position, velocity, or balance margins before deployment.
- **Pure-Python Clustering &amp; PCA**: Groups large motion libraries by kinematic similarity with no external ML runtime required.
- **Standalone HTML5 Viewer**: Exports a self-contained interactive scatter plot (`motion_clusters.html`) to inspect clusters in any browser.

## ⚡ Quickstart

```bash
pip install --no-deps git+https://github.com/guma-robots/humanoid-motion-retarget-cluster.git
motion-cluster-cli --input examples/synthetic_motion_descriptors.json --k 4 --html-out motion_clusters.html --strict
```

## 🚀 Production Choreography with GUMA Motion Studio

<p align="center">
  <img src="https://www.lllrobots.com/assets/github-media/studio_ui_showcase.png" width="96%" alt="GUMA Motion Studio and GUMA Robots Studio Showcase">
</p>

This module powers `guma retarget` inside **[GUMA Unitree Toolkit](https://github.com/guma-robots/guma-unitree-devkit)**. Need a turnkey performance console with **140,966 indexed motion entries** for Unitree G1? Explore **[GUMA Motion Studio](https://www.lllrobots.com/en/motion-studio.html?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster)**.

<details>
<summary><strong>Development &amp; Local Tests</strong></summary>

```bash
python3 -IB -m unittest discover -s tests -v
```

- Operates on synthetic JSON motion descriptors and ships zero third-party mocap archives.
- Multi-robot stage choreography is scoped to Unitree G1 with physical floor rehearsal; Unitree H2 / H2-X is scoped to bipedal research and static display.

</details>

## License

Code and documentation are released under [Apache-2.0](LICENSE). Commercial software &amp; hardware licensing details are in [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md).
