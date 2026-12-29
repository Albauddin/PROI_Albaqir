# PROI — Probabilistic Mobile Robot Localization and Sensor Fusion

This project is an extended implementation of my original
Probabilistic Robotics university laboratory project.

It investigates and compares three probabilistic state
estimation algorithms for mobile robot localization:

- Kalman Filter (KF)
- Extended Kalman Filter (EKF)
- Particle Filter (PF)

The original implementation uses simulated measurements
and artificially introduced noise to evaluate filter behavior.

The extended implementation introduces a reproducible Docker
development environment, improved ROS 2 system orchestration,
an interactive experiment controller, and a framework for
repeatable localization experiments.

The next development phase focuses on replacing artificial
pose measurements with sensor-based estimation using wheel
encoder odometry and LiDAR observations.

The objective is to evaluate localization accuracy, robustness,
computational efficiency, and uncertainty estimation under
controlled experimental conditions.


## Experiment controller on WSLg

See the [GUI handover](docs/gui-handover.md) for session ownership, reset behavior, troubleshooting and verification.

From the repository root in WSL, with Docker Desktop running, use

```bash
export HOST_UID=$(id -u) HOST_GID=$(id -g)
docker compose -f compose.yaml -f compose.wsl.yaml build proi
docker compose -f compose.yaml -f compose.wsl.yaml up -d proi
docker exec proi_dev bash -c 'source /opt/ros/humble/setup.bash && cd /workspace/data && colcon build --symlink-install'
docker exec -it proi_dev bash -c 'cd /workspace/data && ./start.launch.sh --gui'
```

Omit `--gui` for the automated four-goal run with all three filters.
Both modes start Gazebo, initialize Nav2 localization and open RViz.
Logs are under the printed `log/m0-startup.*` directory.

- Select KF, EKF, PF or all three and press **Start Demo**. Compare estimates in RViz. Nav2 still uses AMCL. The filter launch accepts `filter:=kf`, `ekf`, `pf` or `all` (default) and includes the ground truth checker.
- **Pause** requests cancellation and waits for Nav2 to finish the goal. **Resume** retries an interrupted waypoint. Gazebo, filters and elapsed wall time continue during pauses.
- **Stop** ends the run. After stopping, failure or completion, use **New Experiment** to clear progress and change selections. In `--gui` mode RViz2 reopens with the saved configuration to clear old poses, particles and paths. Unsaved view changes are lost. This resets all Gazebo models with `/reset_world` without rewinding time, then reinitializes AMCL. Start Demo stays disabled until odometry and localization confirm the Burger is back at its original pose. If reset fails, check Gazebo and Nav2 and retry New Experiment.
- **Quit** or closing the controller window ends the entire `--gui` session, including its filters, RViz2, Nav2 and Gazebo. Use **Stop** to keep the simulator open for another experiment. A standalone `ros2 run my_cool_project demo_gui` only closes the controller and its filters.

Run only one controller and avoid separate filter launches or RViz navigation goals during an experiment. If Nav2 disappears during a goal, cancellation and Quit may wait indefinitely for its result. Use Ctrl+C in the startup terminal for full shutdown. Add missions as named pose lists in `run_demo.py` under `MISSIONS`.

## **Step-by-Step Instructions**

1. **Create environtment and workspace for this project**

   Follow this documentation to prepare your Project with Nav2 and ROS2 slam_toolbox
     [https://roboticsbackend.com/ros2-nav2-generate-a-map-with-slam_toolbox/#Next_steps_with_the_generated_map](https://roboticsbackend.com/ros2-nav2-generate-a-map-with-slam_toolbox/#Next_steps_with_the_generated_map)

2. **Run the docker container** (optional)

   Make it executable and run the file
   ```bash
   chmod +x docker/run.sh
   ./docker/run.sh
   ```
3. **Clone this Repository**
   
   clone this repo by doing (SSH key)
   ```bash
   git clone git@github.com:Albauddin/PROI_Albaqir.git
   ```
   

4. **Launch start.launch.sh**

   To start the simulation in Gazebo and visualization on th RViz

   build the repo in your workspace
   ```bash
   colcon build
   ```

   make it executable
   ```bash
   chmod +x start.launch.sh
   ```

   run the bash file
   ```bash
   ./start.launch.sh
   ```
   
5. **Launch your Gazebo world**

   Source every terminal you newly open
   ```bash
   source /opt/ros/humble/setup.bash
   source /<your workspace>/install/setup.bash
   ```
   
   Launch the gazebo world 
   ```bash
   ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
   ```

6. **Starts the ROS 2 Navigation2 stack in localization mode, using your provided map file**

   Adjust yourmap file path
   ```bash
   ros2 launch nav2_bringup localization_launch.py map:=/<your workspace>/src/my_cool_project/maps/my_map.yaml
   ```
   

   
7. **launches the navigation system**

   Launches a complete navigation system for TurtleBot3 in simulation, using your specific map and RViz setup

   ```bash
   ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=<your workspace>/src/my_cool_project/maps/my_map.yaml rviz_config:='/h<your workspace>/PROI/config/tb3_navigation2.rviz'
   ```

   depends on your needs you can turn on vosualization of the filter and the ground truth "/odom"
   
   ![Screenshot from 2025-07-09 03-44-33](https://github.com/user-attachments/assets/a1c00ff5-3ed3-46ed-8d14-569a4b57b661)


8. **Start all the filter nodes**

   ```bash
   ros2 launch filters filters.launch.py
   ```
   
   Start all the filter nodes you defined in your launch file, such as:
      - Kalman filter node 
      - Extended Kalman filter node
      - Particle filter node

   Starting position on the map for localization algorithms to tell where the robot really is
    ```bash
   ros2 run my_cool_project initial_pose_publisher
   ```  

9. **Plot the filters**

      To Plot the Kalman Filter compared to ground truth
      ```bash
      python3 /<your workspace>/analysis/plot_kf_vs_odom.py
      ```
   
      To Plot the Extended Kalman Filter compared to ground truth
      ```bash
      python3 /<your workspace>/analysis/plot_ekf_vs_odom.py
      ```
   
      To Plot the Particle Filter compared to ground truth
      ```bash
      python3 /<your workspace>/analysis/plot_pf_vs_odom.py
      ```

   press `Ctrl + c` to and the plotting and see the result, the result will be saved in `analysis` directory
   
10. **Demo: send robot to four poses**

      To create identical comparison between all the Filters, run this script to navigate the robot to 4 poses
      ```bash
      ros2 run my_cool_project run_demo
      ```


11. **Expected results**

      The comparison between Kalman FIlter with the ground truth should look like this
      <!--![kf_vs_odom (2)](https://github.com/user-attachments/assets/886ae70e-26eb-4599-a711-0187946cffa8)-->
      <img src="https://github.com/user-attachments/assets/886ae70e-26eb-4599-a711-0187946cffa8" width="50%">
   
      The comparison between Extended Kalman FIlter(with simulated drift noises) with the ground truth should look like this
      <!--![ekf_vs_odom_cov (7)](https://github.com/user-attachments/assets/a03ae07a-bb68-4452-b2e6-fd31724be1e8)-->
      <img src="https://github.com/user-attachments/assets/a03ae07a-bb68-4452-b2e6-fd31724be1e8" width="50%">
   
      The comparison between Particle FIlter with the ground truth should look like this
      <!--![pf_vs_odom_particles (7)](https://github.com/user-attachments/assets/3df0ec62-53cc-493a-9315-fafa0b09bf1f)-->
      <img src="https://github.com/user-attachments/assets/3df0ec62-53cc-493a-9315-fafa0b09bf1f" width="50%">
   



# Video submission

## Kalman Filter VS Ground Truth
https://github.com/user-attachments/assets/c9689890-ff80-49c3-b96b-898f70e6106c


## Extended Kalman Filter VS Ground Truth
https://github.com/user-attachments/assets/6653d4b8-f16c-4270-be9a-694c1ad3ed9c

Without correction

https://github.com/user-attachments/assets/c6108717-c4b0-4923-8fbe-d996d6e7a1c4



## Particle Filter VS Ground Truth

https://github.com/user-attachments/assets/c2fd4ee0-acec-466b-a807-229e18731376




## **Troubleshoot**

   When the steps are not working as wexpected:
   - wait a little bit when you are sending command from one terminal to the other.
   - reset the gazebo, RViz and ROS2
   ```bash
   pkill -9 -f ros2
   pkill -f rviz
   pkill -f ros2
   pkill -9 -f gzserver
   pkill -9 -f gzclient
   ```
   - if you are using Docker container you could also restart your container
   ```bash
   docker stop <your container name>
   docker start <your container name>
   docker exec -it <your container name> bash
   ```



#republish odometry so making jam effect
python3 republish_odometry.py


