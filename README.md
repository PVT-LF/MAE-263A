# MAE-263A

MAE 263A Project Code, Fall 2026.

Run the wall-writing simulation from [Simulation](Simulation/README.md). Robot dimensions and motion settings are in [simulationConfig.m](Simulation/simulationConfig.m).

```matlab
cd Simulation
config = simulationConfig();
simulateWriting("data/ucla_positions.csv", config);
```
