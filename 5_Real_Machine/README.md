# The real machine

<img src="../docs/media/machine_walk.webp" width="100%" alt="Close view of the real machine moving its knees">

> **Safety:** run it empty, on its stand. Nobody wears it. Keep one hand on the emergency button.

<a href="BU-Exo_Machine_3D.stl"><img src="../docs/media/turn_3d.webp" width="100%" alt="Open the 3D model of the machine"></a>

The model was rebuilt from pictures of the machine, so its sizes are estimates.

## Wiring

<img src="../docs/media/wiring_build.webp" width="100%" alt="The wiring built up one step at a time">

| Drawing | Shows |
|---|---|
| [Full_Wiring.png](Wiring/Full_Wiring.png) | Everything, from the supply to the motors |
| [Board_Map.png](Wiring/Board_Map.png) | Where each plug goes on the board |
| [Cables_To_Drivers.png](Wiring/Cables_To_Drivers.png) | Which cable goes to which driver |
| [White_Cable_Direction.png](Wiring/White_Cable_Direction.png) | Which way round the white cable goes |

## Firmware

[BUExo_Control.ino](Arduino_Code/BUExo_Control/BUExo_Control.ino) runs on an Arduino Mega 2560. The top of the file lists every command. Open `OPEN_REAL_MACHINE_PAGE.bat` to control the machine from the browser.

## Measurements

<img src="../docs/media/walk_result.webp" width="100%" alt="Asked and measured angles during 20 seconds of walking">

Each file holds the asked angle, the measured angle and the motor power of every joint. The first line describes the run.

| Recording, 24 Dec 2026 | Run |
|---|---|
| [17:34](Real_Results/BUExo_angles_REAL_2026-12-24_1734_both_legs.csv) | Twelve set angles, both legs |
| [17:38](Real_Results/BUExo_walk_REAL_2026-12-24_1738_gentle.csv) | First walk |
| [17:56](Real_Results/BUExo_walk_REAL_2026-12-24_1756_gentle.csv) | Control 1.9, after the correction |
| [19:14](Real_Results/BUExo_walk_REAL_2026-12-24_1914_gentle_2_0.csv) | Control 2.0 |
| [19:31](Real_Results/BUExo_walk_REAL_2026-12-24_1931_gentle_2_1.csv) | Control 2.1, which was worse, so we went back to 2.0 |
| [19:40](Real_Results/BUExo_walk_REAL_2026-12-24_1940_gentle_2_0_ACCEPTED.csv) | Control 2.0, the accepted walk in the chart above |

[Back to the project page](../README.md)
