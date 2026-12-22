# Lessons

- PWM actions must retain their actual timestamps. A shorter fixed tick only reduces quantisation; advance the old state to each transition before applying the new state.
- Distinguish exact command-duration accounting from numerical thermal integration accuracy when describing guarantees.
- Before saying that data was not recorded, search Home Assistant for a sensor that has it.
- Do not take a device's room from its name. Compare its sensor with the other thermometers.
- Do not run two copies of the test suite at once. `test_runs.py` and `test_simrunner.py` share `/dev/shm`.
- When a fit is biased, check how the sensor reports before changing the model.
- Never search the whole disk from WSL. It includes the Windows drives and takes minutes.
