# andino_control

## Description

ROS 2 Control is being used for controlling the robot and to interface with ROS framework.

The following diagram describes several parts of the system that controls the robot via ROS 2 control tools.

```mermaid
flowchart TD
    %% COLORS %%
    classDef blue fill:#2374f7,stroke:#000,stroke-width:2px,color:#fff
    classDef red fill:#ed2633,stroke:#000,stroke-width:2px,color:#fff
    classDef green fill:#16b522,stroke:#000,stroke-width:2px,color:#fff
    classDef orange fill:#fc822b,stroke:#000,stroke-width:2px,color:#fff

    %% DIAGRAM %%

    A(Diff Drive Controller):::blue ---|encoder read/velocity interface| B(Hardware Interface):::green
    C(Joint State Broadcaster):::blue ---|encoder read| B(Hardware Interface)
    I("IMU Sensor Broadcaster (optional)"):::blue ---|IMU read| B(Hardware Interface)

    M(Controller Manager):::orange -..->|manages lifecycle| A
    M(Controller Manager) -..-> |manages lifecycle| C
    M(Controller Manager) -..-> |manages lifecycle| I
    M(Controller Manager) -..-> |activates hw component| B

    D["/cmd_vel"] -->|subs| A
    A -->|pubs| O["/odom"]
    A -->|pubs| T["/tf"]
    C -->|pubs| J["/joint_states"]
    I -->|pubs| K["/imu/data"]

    linkStyle default stroke:red
    linkStyle 0 stroke-width:4px,stroke:green
    linkStyle 1 stroke-width:4px,stroke:green
    linkStyle 2 stroke-width:4px,stroke:green
    linkStyle 7 stroke:blue
```
### Hardware Interface

The hardware interface component for this robot is implemented by [`andino_base`](../andino_base/) package. It is in charge of providing the necessary state and command interfaces to be claimed by the controllers.

### Controller Manager

The [Controller Manager](https://control.ros.org/humble/doc/ros2_control/controller_manager/doc/userdoc.html#controller-manager) is in charge of managing the lifecycle of the controllers, access to the hardware interfaces and offers services to the ROS-world.

The hardware interface to be activated when `controller_manager` node is activated is indicated via robot description passed via ROS 2 Parameter. A tag `<ros2_control>` is expected to be present in the robot description with the information of the hardware components to be activated as well as the state and command interfaces. See [`andino_control.urdf.xacro`](../andino_description/urdf/include/andino_control.urdf.xacro).

### ROS 2 Controllers
The following controllers are being used from the available [ros2_controllers](https://control.ros.org/humble/doc/ros2_controllers/doc/controllers_index.html):
  - [diff_drive_controller](https://control.ros.org/humble/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html): *Controller for mobile robots with differential drive. Input for control are robot body velocity commands which are translated to wheel commands for the differential drive base. Odometry is computed from hardware feedback and published.*
    - Used state interfaces:
      - left wheel velocity
      - right wheel velocity
      - left wheel position
      - right wheel position
    - Used command interfaces
      - left wheel velocity
      - right wheel velocity
  - [joint_state_broadcaster](https://control.ros.org/humble/doc/ros2_controllers/joint_state_broadcaster/doc/userdoc.html): The broadcaster reads all state interfaces and reports them on `/joint_states` and `/dynamic_joint_states`.
    - Used state interfaces:
      - left wheel position
      - right wheel position
  - [imu_sensor_broadcaster](https://control.ros.org/humble/doc/ros2_controllers/imu_sensor_broadcaster/doc/userdoc.html): The broadcaster reads the state interfaces of the IMU and publishes them on `/imu/data`. It is only used if the robot has an IMU.
    - Used state interfaces:
      - IMU orientation, angular velocity and linear acceleration

Each controller accepts ROS 2 parameters which they are provided via [`andino_controllers.yaml`](config/andino_controllers.yaml).

### IMU

The IMU is optional and disabled by default. To use it, launch the robot with the `include_imu` argument:
```
ros2 launch andino_bringup andino_robot.launch.py include_imu:=True
```

Some considerations:
  - The linear acceleration doesn't include the gravity.
  - The covariances in [`andino_controllers.yaml`](config/andino_controllers.yaml) are rough estimates.
  - The data is only published. It isn't fused with the odometry of the wheels.
  - On the boards with a UART (Arduino Uno and Nano), keep the serial connection at 115200 baud, the default. At 57600 baud, reading the IMU takes longer than a period of the control loop (20 ms), so the loop, and with it the odometry, runs slower than its 50 Hz.
