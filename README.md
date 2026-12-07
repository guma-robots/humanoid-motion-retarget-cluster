# Humanoid Motion Descriptor `0.90x` QA & Static Cluster Plot Toolkit (`v1.0.0`)

This repository directly provides a **zero-dependency descriptor-level `0.90x` soft-limit kinematic QA auditor**, deterministic pure-Python k-means & 2D PCA motion feature clustering, and a **static HTML Canvas scatter-plot exporter** for **Unitree G1 EDU (29-DOF) and H2-X (31-DOF)** pipelines in 2026. Maintained by **GUMA Robots** (Shanghai)—builders of **GUMA Robots Studio** and **GUMA Motion Studio**—this Apache-2.0 toolkit ships **16 passing offline unit tests**, a CI `--strict` exit-code gate, and **24 synthetic descriptor samples** (zero raw third-party datasets and zero proprietary motion assets).

## 1. Architecture, Safety Gate & Scope Diagrams

![Humanoid Motion Descriptor 0.90x QA and Clustering Pipeline](docs/arch_pipeline.svg)

![Fail-Closed Safety and Pre-Flight Boundary](docs/safety_gate_flow.svg)

![Open-Source Scope vs Commercial Studio Products](docs/opencore_scope.svg)

## 2. Open-Source Descriptor Toolkit (`Apache-2.0`) vs. Optional Commercial `GUMA Motion Studio`

| Capability | Open-Source Repository (`Apache-2.0` — Commercial Use Permitted Under Apache-2.0) | Optional Commercial `GUMA Motion Studio` (`Pro` / `Enterprise`) |
| --- | --- | --- |
| **`0.90x` Soft-Limit Descriptor QA** | Included: fail-closed validation on `29/31-DOF` joint margins, angular velocity cap (`<=12 rad/s`), and normalized gravity range (`[-1.0, -0.45]`) | Full MuJoCo simulation screening at `0.8x / 1.0x / 1.25x` playback speeds prior to physical rehearsal |
| **Clustering & Static HTML Plot** | Included: pure-stdlib deterministic clustering & static HTML5 Canvas scatter plot (`24` synthetic descriptors) | Browsing and choreography workflows across **140,966 indexed library entries (with 140,946 simulation-screened in our multi-speed workflow)** |
| **Multi-Robot Stage Choreography** | Offline descriptor QA and static plot export only | 7-mode performance console and multi-robot G1 EDU stage show orchestration (physical floor rehearsal required) |

## 3. Quick Usage (Zero External Dependencies)

```bash
# 1. Run all 16 deterministic offline unit tests
python3 -m unittest discover -s tests -v

# 2. Run 0.90x descriptor QA + 4-cluster PCA + static HTML plot (default exits 0; add --strict to exit 1 on any QA failure)
PYTHONPATH=src python3 -m motion_retarget_cluster.cli --input examples/synthetic_motion_descriptors.json --k 4 --html-out motion_clusters.html --strict
```

## 4. Honest Engineering Boundaries

- **Synthetic Descriptor Fixtures Only**: This repository operates on JSON motion descriptors and ships zero raw third-party motion-capture archives and zero proprietary commercial choreography clips.

- **Simulation Screening vs. Physical Stage Rehearsal**: Even in commercial **GUMA Motion Studio**, the simulation-screened motion pool requires physical floor rehearsal prior to live public events. Unitree H2 / H2-X (25p9) remains scoped to bipedal research and static display rather than commercial stage dancing.

## 5. Optional Commercial `GUMA Motion Studio`, Hardware Quotes & Live Demos

- **Explore GUMA Motion Studio (1080P Walkthroughs)**: <https://www.lllrobots.com/en/motion-studio.html?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster>

- **Unitree Complete-Robot Orders & Written Terms**: Qualified complete Unitree robot orders (`Unitree G1 EDU`, `H2`, `R1`, `Go2 EDU`, `As2 EDU`, `B2`) may include complimentary Pro single-robot entitlements under approved written order terms—see [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md).

- **Written Quote Within 1 Business Day (EXW / FOB / DDP)**: <https://www.lllrobots.com/en/contact.html?source=g1-edu&utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster#rfq-form>

- **Zero-Login 25,645-Point 3D Sandbox & Shanghai Experience Center**: [3D Sandbox](https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster) · [Shanghai Experience Center](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme&utm_campaign=humanoid-motion-retarget-cluster)

- **Overseas WhatsApp Business**: [+86 199 0379 9558](https://wa.me/8619903799558?text=Hi%20GUMA%20Robots%2C%20I%20found%20humanoid-motion-retarget-cluster%20on%20GitHub%20and%20would%20like%20a%20GUMA%20Motion%20Studio%20demo%20and%20Unitree%20quote.) · **Hotline**: `+86 400-160-6010`

## 6. License

All source code, tests, synthetic fixtures, documentation, and original SVG diagrams (`docs/*.svg`) in this repository are licensed under the **Apache License 2.0** ([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)). Separate commercial software and hardware bundle terms are described in [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md).
