# FreeDriveController

A controller which enhances the "free drive feeling" already achieved by the [GravityCompensationController](./GravityCompensationController.md)

## Usage

1. Create an entry in your controllers.yaml and add it to your launch file infrastructure.
You shall not activate this controller on startup
2. Unfreeze the arm and activate the controller in addition to the `GravityCompensationController`.
3. Free drive motion should be more pleasant now

### Configuration example

```
freedrive_controller:
  ros__parameters:
    joints:
      - shoulder_rotation
      - shoulder_flexion
      - elbow_flexion
      - forearm_rotation
      - wrist_flexion
      - wrist_rotation
    d_gain: 0.01
```

## Interaction

None, only activate, deactivate

## Parameters

| Name | Description | Default | Bounds |
| ---- | ----------- | ------  | ------ |
| `joints` | List of joint names as described in the URDF the controller shall handle, all movable joints if empty | [] | movable 1-DoF rotational joints of the URDF |
| `gravity_compensation_controller_name` | Name of the GravityCompensationController whose effort references are claimed | "gravity_compensation_controller" | may not be empty |
| `d_gain` | Minimum drive damping in the drives' d gain unit (Nm·s/rad), also when a drive's own d gain is lower | 0.01 | [0.01, 10.0] |
| `position_limit.margin_ang` | Distance to a position limit in [rad] below which a torque pushes the joint back. It rises quadratically up to the maximum effort. | 0.1047 (6°) | [0.001, 2π] |
| `position_limit.max_effort_rel` | Push-back effort at a position limit as a fraction of the joint's URDF effort limit | 0.75 | [0.0, 1.0] |
| `velocity_limit.margin_ang` | Width of the band below the joint's URDF velocity limit in [rad/s] in which the damping rises | 3.1416 (half a revolution per second) | [0.001, 10.0], below every velocity limit |
| `velocity_limit.release_time` | Time constant in [s] at which the velocity limit damping fades once a joint is slower again, it rises at once | 0.2 | [0.001, 1.0] |
| `enable_introspection` | Publish `sigma_` (position weight) per restricted joint and `t_` (velocity weight) per joint through ros2_control introspection, plus `tau_` (push-back effort) in debug builds | true | - |

## Notes

* Every controlled joint needs a finite, positive velocity and effort limit in the URDF, so continuous joints need a `<limit>` tag.
* Only rotational joints are supported, linear joints fail configuration.
* Parameter changes take effect at the next configure. `joints`, `gravity_compensation_controller_name` and `velocity_limit.release_time` are read-only.
* Close to a position limit and to the velocity limit, the drives' damping rises from `d_gain` up to the drives' own d gains, preserved on activation. Activation fails if a drive has no positive d gain. A drive that turns several joints, read from the hardware's `torque_coupling` parameters, damps with the largest weight of them, so a moving drive always damps. Configure reads it from the hardware nodes, which must be reachable, and fails if a drive also turns a joint that isn't controlled.
* The controller is chained to the `GravityCompensationController` and cannot be activated without it. All `joints` must also be configured there.
* On deactivation each drive gets its gains back and holds its measured position. A joint whose position can't be read or set keeps p and i at 0.
