# Same sample sequence as HardwareState. Simulation time is in seconds and resets with the model.
uint64 sequence
float64 time

# Generalized coordinates in MuJoCo order, including any floating base.
float64[] qpos  # mjModel.nq entries
float64[] qvel  # mjModel.nv entries
