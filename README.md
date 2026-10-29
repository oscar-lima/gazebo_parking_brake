# gazebo_parking_brake

A Gazebo (classic, 11) model plugin that gives a simulated wheeled base the parking brake a real one has: while the
base gets no drive command and stands still, one of its links is held by a fixed joint to the world; the first drive
command that is not zero releases it.

Why: in ODE the wheel contacts are soft springs. A parked base carries the reaction forces of an arm on it and slowly
creeps, a few millimetres per arm motion, however high the wheel friction is, while a real base brakes when idle and
stays put.

```
drive command != 0 ──► released ──(no command for brake_after_s, and the link moved on average
                          ▲          no faster than rest_speed over that time)──► held (fixed joint to the world)
                          └──────────────────── drive command != 0 ◄─────────────────┘
```

## Use

In the robot's URDF (or SDF), spawned with gazebo_ros's `spawn_model` from the robot's namespace (it sets
`<robotNamespace>` of the plugin) and with `libgazebo_ros_api_plugin.so` loaded in gzserver:

```xml
<gazebo>
  <plugin name="parking_brake" filename="libgazebo_parking_brake.so">
    <command_topic>mobile_base_controller/cmd_vel</command_topic>
  </plugin>
</gazebo>
```

| Parameter | Default | Meaning |
|---|---|---|
| `command_topic` | `cmd_vel` | geometry_msgs/Twist drive commands, relative to `robotNamespace`; use the topic the drive controller reads |
| `link` | the model's canonical link | the link that is held |
| `brake_after_s` | 0.5 | sim seconds without a drive command (and at rest) before the brake holds |
| `rest_speed` | 0.001 | m/s, the highest average speed of the link over `brake_after_s` that still counts as standing still |
| `zero_command` | 0.001 | a command whose linear x, y and angular z are all below this counts as zero |
| `jump_distance` | 0.02 | m; a held link further than this from where it was held was teleported and is held again where it landed |
| `state_topic` | `parking_brake/state` | std_msgs/Bool, latched, true while held; published on every change |

A world reset (`/gazebo/reset_world`) releases the brake, puts the model back where it started and starts the wait
afresh. Deleting a held model is safe.

## Test

`test/brake_test.py` against `test/test_world.sdf` (two toy bases with wheel contacts like the MiR sim: one with free
wheels and the brake, one with welded wheels and no brake): the brake holds once the base has settled, holds under a
sideways push, releases at a drive command so the base rolls freely, holds again where it came to rest, holds a
teleported base where it landed (one and twenty teleports), puts the base back on a world reset, and gzserver survives
deleting a held model. Run it in a throwaway container with its own roscore and gzserver: build the package in a
catkin workspace, `rosparam set use_sim_time true`, start `gzserver test/test_world.sdf -s libgazebo_ros_api_plugin.so`
and run `python3 test/brake_test.py`; it prints PASS/FAIL per check and exits non-zero on a failure.
