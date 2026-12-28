# steelhead_gazebo
## Description

This package contains the Gazebo models, worlds, and plugins needed to create a dynamic simulation of an accurate model of our AUV in a realistic environment. These simulations integrate into ROS2 so that full system simulations can be run.

## Usage

### Gazebo
To run a Gazebo simulation with a world file given in the `worlds` directory, use the `gazebo_launch.py` file as follows

    ros2 launch steelhead_gazebo gazebo_launch.py world:=<WORLD_FILE_NAME> robot:=<ROBOT_NAME> headless:=<IS_HEADLESS>

Where `<WORLD_FILE_NAME>` is the name of the world file you want to run in Gazebo (e.g `cube.world`), `<ROBOT_NAME>` is the robot directory name under `steelhead_controls/robots` containing `model.urdf` to spawn at the origin (e.g. `steelhead`, `piranha`, `cube`), and `<IS_HEADLESS>` is true if you don't want to run the GUI (defaults to false). Remember to build this package (i.e `colcon build --packages-select steelhead_gazebo`) everytime you change a model or world and want that change to propogate when you relaunch Gazebo.

#### Optimization Guide
Gazebo can be quite computationally expensive, since it is calculating lots of things simualtaneously. Here are some things you can do to optimize its performance, otherwise just buy a better computer lol.

1. In `src/steelhead_gazebo/models/robots/steelhead_frame/model.sdf`:
    * Change the types of the cameras to `camera` rather than `depth`.
    * Reduce the update rates of the sensors (IMU, camera) or down right comment out some of them.
2. In the world file, most likely `src/steelhead_gazebo/worlds/competition.world`:
    * Increase step size.
    * Real time update rate may help as well.
3. If you are using UTM Virtual Machine, switch to a GPU Supported emulated display card (e.g. virtio-ramfb-gl).
4. If you are using an AMD graphics card in WSL2, Gazebo may not be using your graphics card. Try entering these commands before launching Gazebo:

        export GALLIUM_DRIVER=d3d12
        export MESA_GL_VERSION_OVERRIDE=4.5
        export MESA_D3D12_DEFAULT_ADAPTER_NAME=AMD

5. If you are using an NVIDIA graphics card, Gazebo may not be using your graphics card. Try running this:

        __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia ros2 launch steelhead_gazebo gazebo_launch.py

    If that works, you can add it to your `.bashrc` so you don't have to keep writing that command:

        echo 'export __NV_PRIME_RENDER_OFFLOAD=1' >> ~/.bashrc
        echo 'export __GLX_VENDOR_LIBRARY_NAME=nvidia' >> ~/.bashrc
        source ~/.bashrc
6. If you are on a Mac with an ARM chip (M-series), your Gazebo simulation instances may crash. Please refer to the next section in this README to view the fix for this problem.
 
Remember to rebuild after making any changes, including model and world files. If you do make any performance changes, make sure to revert them before making a pull request.

#### Gazebo crash on Mac + UTM

**Symptom:** `gz sim` segfaults in `Ogre::Hlms::createDatablock` (sometimes preceded by `GLXBadFBConfig`) when loading worlds with real models. `cube.world` may work; `prequalification.world` crashes once the AUV loads.

**Cause:** Gazebo's default renderer (`ogre2`) needs OpenGL features that aren't fully supported through UTM's virtualized GPU on Apple Silicon (Gazebo → GLX/EGL → virgl → ANGLE → Metal). Not a bug in our models — native Linux and properly GPU-accelerated VMs aren't affected.

**Fix:** Use Gazebo's older `ogre` renderer instead. Default stays `ogre2` for everyone else.

**Option A — set once (recommended for Mac + UTM):**

    echo 'export STEELHEAD_GZ_RENDER_ENGINE=ogre' >> ~/.bashrc
    source ~/.bashrc

Then launch as normal — no flag needed:

    ros2 launch steelhead_bringup barebones_gazebo_launch.py world:=prequalification.world headless:=true

**Option B — per-launch flag (overrides the env var):**

    ros2 launch steelhead_bringup barebones_gazebo_launch.py world:=prequalification.world headless:=true render_engine:=ogre

If you're on Mac + UTM, use one of the two — always defaulting to `ogre`.

### Underwater Camera
The simulated cameras can be made to look like they are in a pool. This is on by default. To turn it off, use

    ros2 launch steelhead_gazebo gazebo_launch.py world:=uae_competition.world robot:=piranha underwater_camera:=false

The filtered images are published on the usual driver topics, so other nodes do not need any changes. The Gazebo window itself does not change, so use `rqt_image_view` to compare:

- Filtered: `/steelhead/drivers/<front|bottom>_camera/image_raw`
- Original: `/steelhead/simulation/<front|bottom>_camera/image_raw` (only published while the filter is on)

Both cameras get a colour tint, plus blur and haze that increase with distance. The real bottom camera has no depth, so its simulated depth is only used by the filter. It is on a hidden topic, `/steelhead/simulation/bottom_camera/_depth/image_raw`, and should not be used by other nodes.

These arguments can be added to the launch command:

| Argument | Default | Effect |
|---|---|---|
| `exposure` | `1.8` | Brightness, 1.0 is unchanged |
| `front_red_gain`, `bottom_red_gain` | `0.30` | How much red is kept (0 to 1) |
| `front_green_gain`, `bottom_green_gain` | `0.68` | How much green is kept (0 to 1) |
| `front_blue_gain`, `bottom_blue_gain` | `1.0` | How much blue is kept (0 to 1) |
| `blur_near_m`, `blur_far_m` | `2.0`, `9.0` | Distances where blur starts and is strongest, in metres |
| `max_blur_radius` | `2` | Strongest blur in pixels, 0 turns blur off |
| `haze_beta` | `0.07` | Haze density per metre, 0 turns haze off |
| `water_red`, `water_green`, `water_blue` | `5`, `80`, `180` | Colour of the water (0 to 255) |

The exposure, haze and water colour can also be changed while the simulation is running, for example

    ros2 param set /front_camera_filter haze_beta 0.15

The defaults were tuned by eye against a pool photo and are not a measured calibration.

The older `underwater_camera` node and `underwater_camera_launch.py` are deprecated, and the executable is no longer built.

### Teleop Launch
To run just the necessities for teleop Gazebop simulation, run

        ros2 launch steelhead_gazebo barebones_teleop_launch.py

This will launch the Gazebo simulation using competition.world, the thruster allocator, and keyboard teleop.

### Waypoint Marker and PID Controller
To run the waypoint marker test

        ros2 launch steelhead_gazebo waypoint_pid_test_launch.py

It launches ukf_teleop_sim_launch.py (except the teleop part), a PID controller, a waypoint marker, and a waypoint marker tester. The tester supports publishing one target pose. The target pose can be edited and more target poses can be added by editing the file src/steelhead_controls/steelhead_controls/waypoint_marker_tester.py. To notify the tester to publish a target waypoint: 

        ros2 topic pub -1 /steelhead/controls/waypoint_marker_tester/start std_msgs/msg/String "{data: 1}"

With 'data' being the index of the target pose, as defined in waypoint_marker_tester.py

### Gate Navigation Test
To run the Gate Navigation test

        ros2 launch steelhead_gazebo gate_navigation_test_launch.py

It launches ukf_teleop_sim_launch.py (except the teleop part), a PID controller, a waypoint marker, and a trajectory generator. The trajectory starts by turning the AUV around slowly. We can start the Gate Detection and navigation process by publishing the following command:

        ros2 topic pub -1 /steelhead/controls/trajectory_generator/set_type steelhead_interfaces/msg/TrajectoryType "{type: 1}"

### Generating Data with Bounding Box
To run the data generation node, use the following

        ros2 launch steelhead_gazebo gendata_launch.py

This runs the Gazebo world `uc_gendata.world`, runs the underwater camera node with a random water type, and saves the output images along with label files containing the bounding box of the tracked model defined in `uc_gendata.world` under `bounding_box_controller/model_name`. The images and label files are saved in a folder called `data` in the steelhead_gazebo shared folder.

Currently, the generated images are not always well-suited for training, and may not be rendered properly due to timing mismatches between the Gazebo render, the underwater camera node, and the bounding box node. Some manual cleaning (removing incorrect images) will need to be done to obtain a good dataset.

Data is saved to a folder in the share directory, ie. `<PATH_TO_STEELHEAD>/install/steelhead_gazebo/share/steelhead_gazebo/data`.
If you get an error that the executable cannot be found, make sure `steelhead_gazebo/bounding_box_image_saver.py` has executable permissions (ie. `chmod +x bounding_box_image_saver.py`).

### Training Yolo v3 Model
The steelhead_gazebo shared folder should contain a folder called `data` with images with `.png` extensions (this can be changed in `train_yolo.py`). Each image should have a corresponding `.txt` file with the same name (other than extension) containing labels in standard Yolo format describing the bounding boxes (each line should be `<object class (integer)> <x centre> <y centre> <box width> <box height`, with x/y/width/height normalized between 0 and 1 using the image's dimensions).

The `yolov3_custom.cfg` file should be modified based on the requirements of the model. See `AlexeyAB/darknet` on GitHub for a guide. 

Run `ros2 launch steelhead_gazebo train_yolo_launch.py` to start training the model. By default, as training progresses backups will be saved in a folder called `backup` in the shared folder. If you get an error that the executable cannot be found, make sure `steelhead_gazebo/train_yolo.py` has executable permissions (ie. `chmod +x train_yolo.py`).


## Nodes/Plugins

- `camera_passthrough`: A node which makes a simulated camera image look like it was taken underwater. `gazebo_launch.py` starts one per camera unless `underwater_camera:=false`.

    ### Subscribed Topics
    - `input_topic` parameter (`sensor_msgs/msg/Image.msg`) : Original RGB image
    - `depth_topic` parameter (`sensor_msgs/msg/Image.msg`) : Depth image in metres (`32FC1`), aligned with the RGB image. If empty, only the tint is applied.

    ### Published Topics
    - `output_topic` parameter (`sensor_msgs/msg/Image.msg`) : Filtered RGB image

- `underwater_camera` (deprecated): A node which produces synthesized underwater images from a RGB/depth image pair

    ### Subscribed Topics
    - `front_camera/image_raw` (`sensor_msgs/msg/Image.msg`) : Input RGB image
    - `front_camera/depth/image_raw` (`sensor_msgs/msg/Image.msg`) : Input depth image
    - `front_camera/bounding_box` (`steelhead_interfaces/msg/DetectionBoxArray`) : Bounding box (only republishes to avoid data generation timing issues)

    ### Published Topics
    - `front_camera/underwater/image_raw` (`sensor_msgs/msg/Image.msg`) : Synthesized underwater image
    - `repub/image_raw` (`sensor_msgs/msg/Image.msg`) : Republished RGB image
    - `repub/depth/image_raw` (`sensor_msgs/msg/Image.msg`) : Republished depth image
    - `repub/bounding_box` (`steelhead_interfaces/msg/DetectionBoxArray`) : Republished bounding box

- `bounding_box_plugin`: A Gazebo plugin which produces the bounding box of a specified object in camera image coordinates

    ### Published Topics
    - `front_camera/bounding_box` (`steelhead_interfaces/msg/DetectionBoxArray`) : Bounding box

- `bounding_box_image_saver`: A node which saves images and bounding boxes for training.

    ### Subscribed Topics
    - `front_camera/underwater/image_raw` (`sensor_msgs/msg/Image.msg`) : Synthesized underwater image
    - `repub/bounding_box` (`steelhead_interfaces/msg/DetectionBoxArray`) : Bounding box

- `camera_orbit_plugin`: A Gazebo plugin which rotates the camera around a specified object for data collection (not recommended as training data). Attach this to a camera in a .world file to use.

- `random_camera_plugin`: A Gazebo plugin which randomly moves the camera around for data collection (currently no guarantee the object is in view). Attach this to a camera in a .world file to use.

- `ground_truth_sensor`: Plugin that publishes the location of the attached model.

    ### Published Topics
    - `/odom` (`steelhead_interfaces/msg/DetectionBoxArray`) : Position of the robot in world frame (using the Gazebo transform frame)

- `pressure_sensor`: Plugin meant to mock the data coming from a pressure sensor, currently a BlueRobotics MS5837 onboard Steelhead.

    ### Published Topics
    - `drivers/depth_sensor` (`steelhead_interfaces/msg/DepthSensor`) : Contains depth, pressure and temperature. Depth will be the only thing mocked from this plugin, the others are rubbish. Importantly, this plugin assumes that z=0 is the surface of the water.


- `hydrophone_sensor`: ros2 node that mocks relative angles between the robot and available pingers using gazebo robot position.

    ### Published Topics
    - `/drivers/hydrophone_sensor` (`steelhead_interfaces/msg/HydrophoneFeedback`) : Contains a list of `stealhead_interfaces/msg/PingerAngle` which contain a name (the pinger) and an angle (in radians, 0 from robot heading) between the robot heading and the pinger.

    ### Subscribed Topics
    - `/state` (`nav_msgs/msg/Odometry.msg`) : Steelhead Gazebo position

## Services 
- `actuators_command_simulation` : A service for simulation actuators commands in Gazebo. Should run parallel to actuators_command in steelhead_simulation and accept the same inputs.
    ### Serviced Topics
    - `actuators_command` (`string`) : Actuator command.

    ### Notes
    - To utilize this service, remember to start it up using `actuators_simulation_launch.py` whenever you want to simulate the actuators in Gazebo.
    - The service will respond with the status of whether or not writing the serial communication was successful or not.
     
## Worlds
Note: For realistic simulations, its expected that the robot is placed at origin, and that the surface of the pool is at z=0. This is to make sure things like the pressure sensor simulates depth properly. In the future, when water physics are implemented, this standard can be relaxed.

`competition.world`
- A full simulation of the RoboSub competition layout.

`uae_competition.world`
- A full simulation of the UAE / EDGE UWR 2027 competition course. 

`prequalification.world`
- World that simulates the conditions needed for the prequalification task.

`cube.world` 
- A simple world with the `cube` model.

`uc_gendata.world` 
- A world used for generating synthetic data for training. A depth camera is defined with additional plugins for moving the camera (`random_camera_plugin`) and generating bounding boxes (`bounding_box_controller`). 

## Models
Models are organized into subfolders under `src/steelhead_gazebo/models/`.

`models/robosub/woollett_pool`
- Includes a transparent blue water surface fitted to the pool's interior. The visual follows the pool model and has no collision geometry. The graphic does not add water physics.

`models/robosub/` (`model://robosub/<name>`)
- RoboSub competition and prequalification course models (`competition_cleanup`, `competition_dropper`, `competition_gate`, `competition_octagon`, `competition_path`, `competition_pinger`, `competition_slalom`, `competition_tagging`, `prequalification_gate`, `prequalification_marker`, and `woollett_pool`).

`models/uae/` (`model://uae/<name>`)
- 22 primitive SDF models for the EDGE UWR 2027 competition course. 

`models/robots/` (`model://robots/<name>`)
- Robot and actuator models.

`cube`
- A simple cube which uses a ROS2 force plugin to accept `geometry_msgs/msg/Wrench` messages on the topic `/steelhead/gazebo_drivers/force`. Here is an example command to apply forces to the cube

        ros2 topic pub /steelhead/gazebo_drivers/force geometry_msgs/msg/Wrench "{force: {x: 1}}"

`lenabox`
- A cube with the Lena test image as its texture.

`steelhead_auv`
- Steelhead AUV with frame and thrusters

##  Importing Models From SolidWorks 

This guide explains how we import mesh files and kinematic information from Solidworks into a Gazebo model.

### Required Software

1. Solidworks (Windows)
2. Blender 2.80 or higher (Ubuntu)

### Process

1. In Windows, install the SolidWorks [URDF exporter](http://wiki.ros.org/sw_urdf_exporter) and follow the default installation instructions.
2. In SolidWorks, open the part you wish to export.
    - In the "Evaluate" tab, open "Mass Properites" and verify that the inertia tensor, mass and center of mass are correct and in SI units. 
    - Click File->Export as URDF (This option should be available after installing the plugin)
    - Verify that the model properties are correct and click Finish, navigate to the created folder and verify that it contains "meshes" and "urdf".
    - Save these files somewhere outside Windows' filesystem like a Git branch, likely you will only need to save the "meshes" and "urdf" folders.
3. Boot your machine into Linux
4. Access the files saved remotely mentioned in the previous step, save these to `steelhead/src/steelhead_gazebo/models/`
6. To run the script for importing packages containing a .STL file and .urdf description, navigate to the steelhead repository and execute the command:
    `python3 <path-to-scripts>/scripts/import_mesh/import_mesh.py --model <model-name> --clean-up <True/False>`
   This command:
    - Converts the stl file into a dae using blender
    - converts the urdf to sdf
    - Adds additional information to make sure the model interacts with its environment properly
    - removed folders no longer needed

At this point your model should be ready to be added to a Gazebo world, you can view your model by running:
        `ros2 launch steelhead_gazebo gazebo_launch.py`
    and placing your model into the scene.

### Referenced Material

[How to import Solidworks model into Gazebo](https://docs.google.com/document/d/1LrzAUCPOdZPh-uzIDg-aMNJGaX13d3AJjA7XWy2pFQQ/edit)

## Contributors

- Logan Fillo (logan.fillo@gmail.com)
- Jake Cronin (jcronin97@live.ca)
- Kevin Huang (kevinh42@student.ubc.ca)
- Jared Chan (jaredchan42@gmail.com)
- Henry Zhang
