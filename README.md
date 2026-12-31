<a href="https://shamekh21.github.io/BU-Exo/?v=3"><img src="docs/media/hero.webp" width="100%" alt="BU-Exo: a skeleton walking, without and with the exoskeleton. Faculty of Engineering, Benha University"></a>

BU-Exo is a powered exoskeleton for the hips and knees. We started from the recording of one human step, worked out what every joint needs, checked that the metal survives it, rehearsed on a digital twin, then made a full-size machine follow that step.

<p align="center">
<a href="https://shamekh21.github.io/BU-Exo/?v=3"><img src="docs/media/card_website.webp" width="49%" alt="Open the live website"></a>
<a href="https://shamekh21.github.io/BU-Exo/film.html"><img src="docs/media/card_film.webp" width="49%" alt="Watch the film"></a>
<a href="https://shamekh21.github.io/BU-Exo/2_Report/BU-Exo_Report.pdf"><img src="docs/media/card_report.webp" width="49%" alt="Read the full report"></a>
<a href="https://shamekh21.github.io/BU-Exo/1_Presentation/BU-Exo_Presentation.pdf"><img src="docs/media/card_presentation.webp" width="49%" alt="See the presentation"></a>
</p>

<img src="docs/media/stats.webp" width="100%" alt="12 of 12 set angles reached, 0.6 degrees walking error, 5.5 times before the metal yields, 40.6 percent less muscle effort in simulation">

## It walks

<img src="docs/media/real_vs_twin.webp" width="100%" alt="The real machine and its digital twin moving together">

The real machine is on the left and its digital twin is beside it. The same control code runs in both.

<img src="docs/media/walk_result.webp" width="100%" alt="Asked and measured angles of both hips and both knees during 20 seconds of walking">

You can redraw this chart from the [raw measurements](5_Real_Machine/Real_Results).

## How one step becomes a machine

<img src="docs/media/pipeline.webp" width="100%" alt="Six stages: record one human step, check it by hand, build the leg and load it, teach it when to stop, rehearse on the digital twin, walk">

## One step, 92 muscles

<img src="docs/media/gait.webp" width="100%" alt="A skeleton walking with its muscles glowing, beside the hip and knee angles">

A recorded walk goes through OpenSim, which gives the angle, moment and power of every joint. We then wrote our own equations for the swinging leg. For the knee moment they agree with OpenSim at **r = 0.993**.

## A second skeleton

<img src="docs/media/assembly.webp" width="100%" alt="The exoskeleton coming together around the leg">

One motor and one encoder sit at each hip and each knee. The design load is a 100 kg user with a safety factor of 1.5.

<a href="5_Real_Machine/BU-Exo_Machine_3D.stl"><img src="docs/media/turn_3d.webp" width="100%" alt="The 3D model of the machine turning. Open it and drag it with your mouse"></a>

The model was rebuilt from pictures of the machine, so its sizes are estimates.

## Will the metal hold?

<img src="docs/media/ansys.webp" width="100%" alt="Three Ansys results: 91.7 MPa highest stress, 1.16 mm furthest movement, 60.4 MPa through one stride">

This is the shank link, the part that carries the knee load, in Ansys 2024 R1. A second solver written in Python came within 3 % of the peak stress. The [Ansys files](7_Simulations/Ansys_FEA) are here.

## What if a sensor dies?

<img src="docs/media/simulink.webp" width="100%" alt="The Simulink knee model: the encoder freezes at 2.2 seconds and the safety monitor locks the knee">

In the Simulink model the knee sensor freezes in the middle of a step. The safety monitor notices within **30 ms** and locks the knee.

<img src="docs/media/safe_stop.webp" width="100%" alt="A sensor is unplugged on the web page and the machine in CoppeliaSim stops">

The whole machine passes the same test in CoppeliaSim, with weight and gravity. Unplug one sensor on the web page and all four motors switch off.

## Less work for the muscles

<img src="docs/media/effort.webp" width="100%" alt="Muscle effort during one stride, without and with motors">

OpenSim Moco solved the same step twice, without and with motors at the hips and knees. Total muscle effort fell by **40.6 %**. The motors in this study are ideal and the weight of the device is not included.

## The machine

<img src="docs/media/machine_walk.webp" width="100%" alt="Close view of the real machine moving its knees">

| | |
|---|---|
| **Brain** | Arduino Mega 2560, correcting the motors 100 times a second |
| **Muscles** | Four DC gearmotors, each with its own Cytron MD10-POT driver |
| **Senses** | Four encoders, one on each hip and knee |
| **Power** | 12 V, 30 A supply, with a fuse for every driver |
| **Control** | A web page in Chrome or Edge, connected by USB |
| **Stopping** | A STOP button on screen, an emergency button, and an automatic stop when a sensor goes silent |

<img src="docs/media/wiring_build.webp" width="100%" alt="The wiring built up one step at a time, from the board to the emergency button">

The [firmware, wiring drawings and measurements](5_Real_Machine) are in one folder.

## The first walk was not good enough

<img src="docs/media/correction.webp" width="100%" alt="The left knee, 5.1 degrees off target on the first walk and 0.4 degrees after the correction">

On its first walk the left knee was **5.1°** off target. We read the recording, found that the motor gave its full starting push at every change of direction, and rewrote that part of the control code. Eighteen minutes later the same knee was **0.4°** off.

<img src="docs/media/angle_result.webp" width="100%" alt="Twelve set angles on the real machine, asked and measured">

Before it walks, every joint proves that it can go to an angle and stay there.

## Meet Khatwa

<a href="https://shamekh21.github.io/BU-Exo/?v=3"><img src="docs/media/khatwa.webp" width="100%" alt="Khatwa, the assistant robot on the website"></a>

*Khatwa* (خطوة) means *step*. She lives on the website, explains the machine and answers in Arabic and English.

## All the numbers

| What | Result | Where it comes from |
|---|---|---|
| Set angles reached | **12 of 12**, 0.5° off on average, 1.3° at most | Real machine, 24 Dec 2026 |
| Both legs walking, slowest gait, 20 s | **0.6° RMS**, 2.6° at most | Real machine, 24 Dec 2026 |
| Both legs walking, full step | **0.9°** on average, 5.4° at most | Real machine, 26 Dec 2026, read from the page |
| Knee moment, our equations against OpenSim | **r = 0.993** | Swing phase of one step |
| Stress in the shank link | **91.7 MPa**, 5.5 times below yield | Ansys, static load |
| Fatigue of the shank link | **3.0** safety factor for 3.65 million strides | Ansys, load of a recorded walk |
| Muscle effort | **−40.6 %** | OpenSim Moco, ideal motors, no device weight |
| Software tests | **130 of 130** | Simulated machine |

The angles come from the encoders on the machine.

**What we have not done:** nobody has worn BU-Exo. It was tested on its stand. The automatic stop after an unplugged sensor was tested in simulation only. This is a student project for education and research, not a medical device.

## Try it

The [live website](https://shamekh21.github.io/BU-Exo/?v=3) needs no installation. To work offline, download the repository and open `4_Website/OPEN_WEBSITE.bat` in Windows.

| Folder | What is inside |
|---|---|
| [1_Presentation](1_Presentation) | The final presentation |
| [2_Report](2_Report) | The full report |
| [4_Website](4_Website) | The website, control page and digital twin, ready to run offline |
| [5_Real_Machine](5_Real_Machine) | Firmware, wiring and every recorded walk |
| [6_CoppeliaSim](6_CoppeliaSim) | The machine with weight and gravity |
| [7_Simulations](7_Simulations) | OpenSim, Moco, MATLAB, Simulink, Ansys and CAD |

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
