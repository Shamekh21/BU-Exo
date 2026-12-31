<div align="center">

# BU-Exo

### A lower-limb exoskeleton, from human gait data to a machine that walks

**Biomechanics · Musculoskeletal simulation · FEA · Embedded control · Digital twin**

[**Open the live website**](https://shamekh21.github.io/BU-Exo/) · [**Watch the film**](https://shamekh21.github.io/BU-Exo/film.html) · [Presentation](1_Presentation/BU-Exo_Presentation.pdf) · [Full report](2_Report/BU-Exo_Report.pdf) · [Results](#results) · [Run it](#run-it-yourself)

<img src="docs/media/hero_real_vs_twin.gif" width="720" alt="The real machine walking next to its digital twin">

*Left: the real machine. Right: its digital twin in the browser, recorded during the same walk.*

</div>

---

## The story of one step

<div align="center">

[<img src="docs/media/film_play.jpg" width="720" alt="Play the BU-Exo film">](https://shamekh21.github.io/BU-Exo/film.html)

*The film: from one human stride to a machine that walks. 2 min 51 s, with sound. [Watch it](https://shamekh21.github.io/BU-Exo/film.html) or [download it](docs/film/BU-Exo_Film.mp4).*

</div>

## Why

More than 15 million people live with a spinal cord injury (WHO, 2021). A wheelchair gives back the distance, but long hours of sitting still harm the skin, the bones and the heart. BU-Exo asks one question: **can a step be built?**

This repository holds the whole answer, from the biomechanics of a single human stride to four motors following it on a full-size machine.

## How it works

```mermaid
flowchart LR
  A[Recorded human gait] --> B[OpenSim<br/>scaling, IK, inverse dynamics]
  B --> C[Design loads<br/>100 kg user, safety factor 1.5]
  C --> D[CAD and Ansys FEA]
  B --> E[Joint angle targets]
  E --> F[Control code<br/>Arduino Mega, 100 Hz]
  F --> G[Real machine<br/>4 motors, 4 encoders]
  F --> H[Digital twin<br/>in the browser]
  F --> I[CoppeliaSim<br/>physics]
```

The same control logic drives all three: the real machine, the browser twin and the physics simulation.

## Results

| What | Result | How it was obtained |
|---|---|---|
| Set angles reached on the real machine | **12 of 12**, average error **0.5°** | encoders on the machine, 24 Dec 2026 |
| Both legs walking, Gentle gait, 20 s | **0.6° RMS**, largest 2.6° | encoders on the machine |
| Both legs walking, Full step | **0.9°** average, largest 5.4° | encoders on the machine, 26 Dec 2026 |
| Own two-link knee model against OpenSim | **r = 0.993** | swing-phase knee moment |
| Peak stress in the shank link | **91.7 MPa**, safety factor **5.5** on yield | Ansys static structural |
| Muscle effort with motor assistance | **−40.6 %** | OpenSim Moco, ideal motors, device weight not included |
| Software tests on the simulated machine | **130 of 130** | automated tests before the hardware runs |

## Inside the project

### 1. One stride, 92 muscles

<img src="docs/media/gait_muscles.gif" width="640" align="center" alt="Skeleton walking with 92 muscles coloured by activation">

A recorded stride runs through OpenSim (Gait2392): scaling, inverse kinematics and inverse dynamics. This gives the angle, moment and power of every joint. Our own MATLAB two-link model of the swinging leg checks the knee result independently.

### 2. A second skeleton

<img src="docs/media/exo_assembly.gif" width="640" alt="The exoskeleton assembling around the leg">

Motors at the hips and knees, encoders on every joint, and mechanical stops that limit the travel even if the software fails.

| Structure under load | Knee control in Simulink and Simscape |
|:---:|:---:|
| <img src="docs/media/ansys_stress.png" width="420"> | <img src="docs/media/simulink_knee.png" width="420"> |
| Shank link, von Mises stress, Ansys 2024 R1 | The same controller in two independent models |

### 3. The real machine

<img src="docs/media/real_machine.gif" width="340" align="right" alt="The real machine moving both knees">

- **Controller:** Arduino Mega 2560, control loop at 100 Hz
- **Actuators:** four DC gearmotors through four Cytron MD10-POT drivers
- **Feedback:** four incremental encoders, quadrature read by interrupts
- **Power:** 12 V, 30 A regulated supply, one fuse per driver
- **Interface:** the web page talks to the board directly over USB (Web Serial)
- **Safety:** STOP on screen, emergency button, and an automatic stop when a sensor goes silent

Wiring pictures are in [`5_Real_Machine/Wiring`](5_Real_Machine/Wiring), the firmware is in [`5_Real_Machine/Arduino_Code`](5_Real_Machine/Arduino_Code) and the raw measurements are in [`5_Real_Machine/Real_Results`](5_Real_Machine/Real_Results).

<br clear="right">

### 4. A world where it can fail safely

<img src="docs/media/coppeliasim_safe_stop.gif" width="720" alt="A sensor is unplugged in CoppeliaSim and the machine stops itself">

The machine also lives in CoppeliaSim with mass and gravity, driven by the same web page. Unplug a knee sensor and all four motors switch off by themselves.

### 5. Khatwa, the assistant

<img src="docs/media/khatwa.gif" width="640" alt="Khatwa, the assistant on the website">

*Khatwa* (خطوة) means *step*. She explains the machine and guides you through each start, in Arabic and English. Her prepared answers work without internet.

## Run it yourself

**Website, no installation:** open the [live version](https://shamekh21.github.io/BU-Exo/), or download the repository and double-click `4_Website/OPEN_WEBSITE.bat`. Use Chrome or Edge.

| Goal | What you need | Start with |
|---|---|---|
| Machine walking in CoppeliaSim | CoppeliaSim Edu 4.10 | `6_CoppeliaSim/OPEN_WALK_SCENE.bat` |
| CoppeliaSim driven by the website | the above and Python 3.12 | `6_CoppeliaSim/OPEN_WITH_WEBSITE.bat` |
| Gait analysis figures | MATLAB | `7_Simulations/MATLAB/RUN_ALL.m` |
| Knee control model | Simulink, Simscape | `7_Simulations/Simulink_Knee/run_knee_models.m` |
| OpenSim pipeline | OpenSim 4.x | `7_Simulations/OpenSim_Gait2392/RUN_OPENSIM_PIPELINE.bat` |
| Muscle effort study | OpenSim Moco | `7_Simulations/OpenSim_Moco/RUN_MOCO.bat` |

## Repository map

```text
1_Presentation   final presentation (PDF)
2_Report         full project report (PDF)
4_Website        the website, control page and digital twin (offline)
5_Real_Machine   firmware, wiring and measured results
6_CoppeliaSim    physics scene and the bridge to the website
7_Simulations    OpenSim, Moco, MATLAB, Simulink, Ansys, CAD
docs/media       pictures and animations used on this page
```

## Limits, stated plainly

- The machine was tested on its stand. **Nobody has worn it.**
- The stop after an unplugged sensor was tested in simulation, not on the real machine.
- The muscle-effort result is a simulation with ideal motors.
- For education and research only. This is not a medical device.

## Team

<div align="center">

<img src="docs/media/team.jpg" width="720" alt="Some of the BU-Exo team with Dr. Muhammed Gaafar and the machine">

<sub>Some of the team, with <a href="https://www.linkedin.com/in/muhammed-gaafar/">Dr. Muhammed Gaafar</a></sub>

| | |
|:---:|:---:|
| [**Mahmoud Mohamed Shamekh**](https://www.linkedin.com/in/mahmoud-mohamed-7784ab2a5/) | [**Mohamed Abdeltawab Youssef**](https://www.linkedin.com/in/mohamed-abdeltawab-7442201bb/) |
| [**Omar Mostafa Mohamed Shokran**](https://www.linkedin.com/in/omar-shokran-7b6043314/) | [**Omar Mahmoud Metwally**](https://www.linkedin.com/in/omar-metwally-6024a7365/) |
| **Marwan Ibrahiem Zaki Abdelhamid** | **Youssef Mostafa Ayad Salama** |
| **Barthenia Hany** | **Omar Atef Abdelsattar** |

**Supervisor:** [**Dr. Muhammed Gaafar**](https://www.linkedin.com/in/muhammed-gaafar/)

MAM 433 Biomechatronics · Faculty of Engineering · Benha University · Fall 2026

</div>

## Credits

- OpenSim model and walking data: Gait2392 / subject01, OpenSim project (Delp et al., 1990; Seth et al., 2018), Apache 2.0
- Segment parameters: Winter, *Biomechanics and Motor Control of Human Movement*, 4th ed.
- Full-size frame and first electronics: NeuroGait team, Benha University, 2024
- Typeface: Alexandria, SIL Open Font License 1.1

See [`LICENSE`](LICENSE) for the terms of the team's own code.
