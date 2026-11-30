# IRB1300 migration checks

All robot entry points now use the shared IRB1300 description. Previous robot
screenshots and model-specific validation results have been removed.

From a built and sourced workspace, run:

```bash
colcon test --packages-select roscon_kinematics --event-handlers console_direct+
colcon test-result --verbose
```

The kinematics and planner checks use the installed `irb1300.urdf`, which is
expanded from the shared Xacro at build time. The welding validator checks the taught torch path and fixture collision rejection with FCL.
