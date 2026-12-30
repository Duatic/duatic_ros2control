# ForceTorqueBroadcaster

Virtual force/torque sensors which estimate the wrenches applied from outside the robot from the measured joint torques.
One instance estimates any number of sensors at once, all reacting against a common reference frame.

## Usage

1. Create an entry in your controllers.yaml and add it to your launch file infrastructure.
You may activate this controller on startup.
2. Configure the controller -> You shall now see a `/<controller_name>/<sensor_name>/wrench` topic per sensor

The controller reads the `position`, `velocity` and `effort` state interfaces of the unlocked robot joints and commands nothing.
It can run in parallel to all other controllers.

### Configuration examples

Single arm, one sensor at the flange:

```
virtual_fts:
  ros__parameters:
    reference_frame: "base_link"
    sensor_names:
      - flange
    sensors:
      flange:
        sensor_frame: "flange"
```

Dual arm, one sensor per gripper, 5 cm in front of the flanges:

```
virtual_fts:
  ros__parameters:
    reference_frame: "base_link"
    sensor_names:
      - left
      - right
    sensors:
      left:
        sensor_frame: "arm_left/flange"
        sensor_position: [0.0, 0.0, 0.05]
      right:
        sensor_frame: "arm_right/flange"
        sensor_position: [0.0, 0.0, 0.05]
```

Loop sensor, the wrench one gripper exerts on the other, e.g. while holding an object with both:

```
virtual_fts:
  ros__parameters:
    reference_frame: "arm_left/flange"
    sensor_names:
      - right
    sensors:
      right:
        sensor_frame: "arm_right/flange"
```

### Interaction

Activate the controller and subscribe to the following topics:

| Topic | Type | Content |
| ----- | ---- | ------- |
| `/<prefix>/<sensor_name>/wrench` | `geometry_msgs/WrenchStamped` | Wrench applied from outside, torque about the sensor point, in `reference_frame` axes |
| `/<prefix>/<sensor_name>/position` | `geometry_msgs/PointStamped` | Sensor point in `reference_frame` |
| `/<prefix>/external_torques` | `duatic_controller_msgs/MeasuredTorques` | Joint torques applied from outside, of the unlocked joints |

`<prefix>` is `topic_prefix`, or the controller name if empty.

> [!IMPORTANT]
> **What the wrench means:** force, then torque **about the sensor point**, both in **`reference_frame` axes**.
> The header `frame_id` is `reference_frame`, although the torque is not taken about its origin.
>
> * **RViz shows it wrongly:** it draws the wrench at the origin of `reference_frame`, not at the sensor.
> * **No TF frame is published** for the sensor, and transforming the wrench with TF gives a wrong torque.
> * **The sensor point is published separately** on `/<prefix>/<sensor_name>/position`, in `reference_frame`.
>   Use it to draw the wrench or to shift the torque to another point: `torque' = torque + (p - p') x force`.

## Parameters

| Name | Description | Default | Bounds |
| ---- | ----------- | ------  | ------ |
| `reference_frame` | Frame all sensor wrenches react against and are expressed in | `base_link` | May not be empty |
| `sensor_names` | Names of the virtual sensors, used in the topic names | - | Unique, may not be empty |
| `sensors.<name>.sensor_frame` | Frame the sensor is attached to | - | May not be empty |
| `sensors.<name>.sensor_position` | Sensor point in `sensor_frame` [m] | `[0, 0, 0]` | 3 values |
| `min_lever_arm` | Lever arm below which wrench directions fade out, about the joint torque noise per expected force [m] | 0.001 | > 0 |
| `external_torque_bandwidth` | Bandwidth of the external joint torque estimation, a first-order low-pass [Hz] | 20.0 | > 0 |
| `topic_prefix` | Prefix of all topics | controller name | - |
| `sensor_wrench_suffix` | Suffix of the wrench topics | `wrench` | May not be empty |
| `sensor_position_suffix` | Suffix of the sensor position topics | `position` | May not be empty |
| `external_torques_suffix` | Suffix of the external torques topic | `external_torques` | May not be empty |
| `topic_pub_frequency` | Frequency of all topic publications [Hz], 0 creates no topics | 100.0 | [0, 1000] |
| `enable_introspection` | ros2_control introspection of the joint positions, external torques and wrench residual | false | - |

## Notes

* Only the joints between `reference_frame` and a sensor contribute; joints shared by both cancel out.
  The configure log lists the joints of each sensor and whether the joints over- or underdetermine the wrenches.
* The estimate fits the joint torques, weighting each wrench direction by how accurately the joints sense it.
  Wrench directions the joints cannot sense read zero.
* Forces sensed through lever arms below `min_lever_arm` fade out smoothly; a prismatic joint counts as 1 m.
  Set it to the joint torque noise per expected force, e.g. 0.1 Nm / 100 N = 1 mm.
* Torques sensed by a full revolute axis fade at most by (1 / 100)^2, as their lever arm is floored at
  100 * `min_lever_arm`.
* Gravity, Coriolis and inertial torques are compensated without joint accelerations, from the velocity changes.
  The external torques follow at `external_torque_bandwidth`; friction is not compensated.
* With `enable_introspection`, `wrench_residual_norm` indicates the quality of the estimate.
  It is the norm of the joint torques the estimated wrenches do not explain.
* The quality of the estimate depends on the accuracy of the torque readings and especially of the URDF (masses, centres of mass, inertias).
* Joints which neither move a sensor chain nor are carried by a joint which does are locked, e.g. mobile base wheels.
  All other joints must be 1-DoF joints with a single position, e.g. continuous joints converted to revolute ones.

## References

* [Pinocchio library](https://github.com/stack-of-tasks/pinocchio)
