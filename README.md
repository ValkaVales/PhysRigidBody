# RoboDog_Sim

A PC simulator of my quadruped robot dog. The robot's controller — leg kinematics, the gait generator, calibrations, squats, jumps, the terrain estimate — is the same code that runs on the real robot in [RoboDog_Stm32](https://github.com/ValkaVales/RoboDog_Stm32). Here it drives simulated motors in the physics engine of [ZygoCore](https://github.com/ValkaVales/ZygoCore), and [ZygoGL](https://github.com/ValkaVales/ZygoGL) draws the scene.

## Video

[![The robot dog walking in the simulator](https://img.youtube.com/vi/04PafrVuNVA/hqdefault.jpg)](https://www.youtube.com/watch?v=04PafrVuNVA)

The real robot walking is in the [RoboDog_Stm32 README](https://github.com/ValkaVales/RoboDog_Stm32#videos), reinforcement learning in this simulator — in [TestRobotPPO](https://github.com/ValkaVales/TestRobotPPO#video).

## Layout

| Path | Contents |
|---|---|
| `src/robots/` | the robot controller, shared with the firmware: `robot_dog`, `gait_generator`, `leg_kinematics`, `leg_calibration`, `simple_jump`, `slow_squat`, `straight_legs`, `terrain_estimator`, … `dog_platform.h` switches between `DOG_PLATFORM_PC` (here) and `DOG_PLATFORM_STM32` (the robot) |
| `src/robots/platform/` | the PC side: simulated leg actuators, a motor-joint controller, the simulated robot |
| `src/robots/rl/` | the robot as a reinforcement-learning environment, used by [TestRobotPPO](https://github.com/ValkaVales/TestRobotPPO) |
| `src/main/` | the application: the world, the keyboard commands, an inertia comparison test |
| `src/simple_robots_for_test/` | a simpler robot for testing the physics |

## Building

Visual Studio 2022 (toolset v143), C++20, x64. Clone the three repositories side by side:

```
git clone https://github.com/ValkaVales/ZygoCore.git
git clone https://github.com/ValkaVales/ZygoGL.git
git clone https://github.com/ValkaVales/RoboDog_Sim.git
```

Open `RoboDog_Sim\RoboDog_Sim.sln`, choose `Debug|x64` or `Release|x64` and run. ZygoCore and ZygoGL are part of the solution and are built from source; `freeglut.dll` is copied next to the executable after the build.

## Keys

The standard simulation keys of ZygoGL: Space — pause, S — single step, Esc — exit, Shift+1/2/3 — camera modes. The robot's own commands are in `World::onKey()` in `src/main/world.cpp`.

## License

Apache License, Version 2.0 — see `LICENSE`. Copyright 2026 Oleksii Kharkov.
