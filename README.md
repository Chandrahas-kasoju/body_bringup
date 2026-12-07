# body_bringup

ROS 2 (Humble) package that starts the body unit of **Tele**, the night-time patrolling robot of the HospiBot project. Used inside the `Body_docker` repository.

## Nodes

| Executable | Purpose |
|---|---|
| `actuators_pan` | Controls the Waveshare ST3215 pan servo that turns the head. The head turns continuously through 360° (gearbox with slip ring). Subscribes to the target angle on `/servo_command_pan` and publishes `/servo_current_angle_pan` and `/servo_target_angle_pan`. |
| `tele_mode` | Mode manager: switches between `PATROL` (normal working mode), `VR` (starts the VR teleoperation nodes) and a `CHRISTMAS` demo mode. Publishes the current mode on `/tele_mode`; the touch-screen app switches modes via a local HTTP interface (`http://127.0.0.1:8011/mode`) or via the topic `/tele_mode_request`. |
| `reset_servo_home` | Utility to move the servo back to its home position. |

## Launch

```bash
ros2 launch body_bringup body_bringup.launch.py
```

This starts `hospibot_led_node`, `actuators_pan` and `tele_mode`.

## Dependencies

- ROS 2 Humble
- `st3215` Python library for the serial bus servo
- Servo driver board on `/dev/ttyACM0` (parameter `servo_port`)

## Funding

This software was developed at the University of Lübeck within the project **HospiBot**, which is funded by the **Interreg Deutschland-Danmark** programme and co-funded by the **European Union**.
