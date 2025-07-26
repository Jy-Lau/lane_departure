# Lane Departure
ROS2 lane departure package for Team Blaze.

## Main Contributor
[Jia Yong Lau](https://git.hs-coburg.de/jia0198s)

## Supporting Contributor
[Swaroop Somaling Tubaki](https://git.hs-coburg.de/swaroop_somaling_tubaki) 

## Overview  
The lane departure component consists of two core nodes: lane_detection_node and lane_computation_node. The lane_detection_node processes incoming camera images to detect 3D lane line points in camera_depth_optical_frame. It then publishes these detected lane lines as visualization_msgs/Marker messages on the /lane_lines topic. The lane_computation_node subscribes to both the /odom topic, to obtain the vehicle's current position and orientation, and the /lane_lines topic, to receive the detected lane line points data. It computes the average of the lane line points to determine a reference point and publishes this as a SPHERE marker on the /lane_points topic. Additionally, it convert the points to map frame classify if the lane line is at the vehicle left or right. Lastly, it calculates the lateral distance between the vehicle and the reference point of the lane lines to determine if the vehicle is within the lane or deviated from lane center, and logs warnings if lane departure is detected.

## Table of Contents
- [Architecture Diagram](#architecture-diagram)
- [User story](#user-story)
- [Nodes](#nodes)
- [Installation](#installation)
- [Testing](#testing)
- [License](#license)

## Architecture Diagram  
```mermaid
graph LR
    camera_info["/camera/camera/color/camera_info"]
    color_img["/camera/camera/color/image_raw"]
    lane_detection["lane_detection_node"]:::ellipseClass
    depth_img["/camera/camera/aligned_depth_to_color/image_raw"]
    lane_computation["lane_computation_node"]:::ellipseClass
    segmentation_image["/segmentation_image"]
    odom["/odom"]
    lane_points["/lane_points"]

    camera_info --> lane_detection
    depth_img --> lane_detection
    color_img --> lane_detection
    odom --> lane_computation
    subgraph lane departure
      lane_detection -->|/lane_lines| lane_computation
    end
    lane_detection-->segmentation_image
    lane_computation-->lane_points
    classDef ellipseClass fill:#00008B,stroke:#333,stroke-width:2px,rx:50,ry:25;
```

## User story
**2.1** As a lane detection component, I want to detect and segment lane lines, so that I can determine the position of lane lines from the vehicle.
### Acceptance criterias
- [x] **2.1.1** The component should subscribe to /camera/camera/color/image_raw (RGB image) and /camera/camera/aligned_depth_to_color/image_raw (depth image) with ApproximateTimeSynchronizer of slop 0.1s.
- [x] **2.1.2** The component should subscribe to /camera/camera/color/camera_info to get the RGB frame's intrinsics parameter.
- [x] **2.1.3** The component should segment the lane lines from the RGB image with an Intersection over Union (IoU) of at least 0.50, when compared against the ground truth mask.
- [x] **2.1.4** The component should convert valid lane line pixel points into 3D points in camera_depth_optical_frame.
- [x] **2.1.5** The component should publish the processed 3D lane lines points as LINE_STRIP markers to the topic /lane_lines.
- [x] **2.1.6** The component should optionally publish a segmentation visualization image to /segmentation_image if the enable_display parameter is set to True.

**2.2** As a lane computation component, I want to calculate the vehicle’s lateral offset relative to the lane center, so that I can determine if the vehicle is drifting to left or right from lane center.
### Acceptance criterias
- [x] **2.2.1** The component should subscribe to the /odom topic to obtain the vehicle’s current position and orientation.
- [x] **2.2.2** The component should subscribe to the /lane_lines topic to obtain the 3D lane line points position.
- [x] **2.2.3** The component should compute the average of the lane line points to get a reference point.
- [x] **2.2.4** The component should publish the reference point computed from the lane line points as SPHERE markers on the /lane_points topic.
- [x] **2.2.5** The component should compute the signed lateral distance between the vehicle and the reference point of the lane line.
- [x] **2.2.6** The component should classify a lane line as left or right based on the sign of the lateral distance.
- [x] **2.2.7** The component should compare front axis of the vehicle position with the last known left and right lane positions and log a warning if vehicle lateral drift or staying within the lane.

## Nodes
### Node: `lane_detection_node`
#### Topics

| **Topic Name**                   | **Input/Output** | **Type**                  | **Description**                              |
| -------------------------------- | ------------- | ------------------------- | -------------------------------------------- |
| `/camera/camera/color/image_raw` | Input         | `sensor_msgs/msg/Image`   | RGB camera input.         |
| `/camera/camera/color/camera_info` | Input         | `sensor_msgs/msg/Image`   | RGB camera intrinsics parameter.         |
| `/camera/camera/aligned_depth_to_color/image_raw` | Input         | `sensor_msgs/msg/Image`   | Depth camera input.         |
| `/segmentation_image`                    | Output        | `sensor_msgs/msg/Image`   | Image with lane segmentation overlay.        |
| `/lane_lines`                     | Output        | `visualization_msgs/msg/Marker` | Lane lines points in camera_depth_optical_frame. |

#### Parameters
| Parameter Name         | Type       | Description                                                                 |
|------------------------|------------|-----------------------------------------------------------------------------|
| `enable_display`      | `bool`      | Publish image with lane line segmentation overlay. Default to True. |
| `ll_min_area`         | `int`    | Threshold pixel area to filter lane line mask. Default to 800.                     |
| `ll_epsilon`   | `float`    | Distance threshold to simplify points to polygon shape in Douglas-Peucker algorithm. Default to 0.005 x arc length of the total points. |

### Node: `lane_computation_node`
#### Topics
| **Topic Name**         | **Input/Output**                      |**Type**                  | **Description**        |
|------------------------|---------------------------------------|--------------------------|------------------------|
| `/lane_lines`       | `Input` |`visualization_msgs/msg/Marker`| Lane lines points in camera_depth_optical_frame.   |
| `/odom`             | `Input`| `nav_msgs/msg/Odometry`        | Provides current odometry data of the ego vehicle. |
| `/lane_points`      | `Output`|`visualization_msgs/msg/Marker`    | Referene point for lane line in map frame.     |

#### Parameters
| Parameter Name         | Type       | Description                            |
|------------------------|------------|----------------------------------------|
| `car_id`      | `int`      | Car id of the vehicle. Default to 11. |
| `offset`      | `float`    | Offset threshold in meter from lane center that will trigger warning. Default to 0.1. |
| `land_width`  | `float`    | Land width in meter. Default to 0.85.                                      |

## Installation
1. Clone the repository:
```bash
git clone https://git.hs-coburg.de/TEAM_BLAZE/lane_departure.git
```
2. Install Python dependencies:
```bash
pip install -r requirements.txt
```
3. Build the package:
```bash
colcon build --packages-select-up-to lane_departure
```
4. Source your workspace:
```bash
source install/setup.bash
```

## Testing
Before carrying out unit testing, please make sure to perform installation by colcon build and sourcing the workspace. To test only this package, perform ```colcon build --packages-select lane_departure``` is sufficient, without building other packages.
### Unit Tests
1. Setup pytest tool and pytest coverage tool:
```bash
pip3 install pytest pytest-cov
```
2. Run the unit tests for this package, use the following command:
```bash
python3 -m pytest test/test_lane_detection.py test/test_lane_computation.py
```
3. Generate coverage report: 
```bash
python3 -m pytest --cov=lane_departure.lane_detection_node --cov=lane_departure.lane_computation_node --cov-report=term --cov-report=html:test/htmlcov --cov-report=term-missing test/
```
4. Refer to the already generated [HTML Coverage Report](test/htmlcov/):
⚠️ **Important:** Gitea cannot render standalone HTML reports directly in-browser. To view the full report:
   - Navigate to the [HTML Coverage Report](test/htmlcov/) folder.
   - Download the **entire folder**.
   - You can do this by cloning the repository:
     ```bash
     git clone https://git.hs-coburg.de/TEAM_BLAZE/lane_departure.git
     ```
   - On your local machine, open [index.html](test/htmlcov/index.html) in a browser.

### Compliance to programming guidelines
1. Setup pylint tool:
```bash
pip3 install pylint
```
2. Generate default .pylintrc:
```bash
pylint --generate-rcfile > test/.pylintrc
```
3. Run pylint:
```bash
pylint --rcfile=test/.pylintrc lane_departure/lane_departure/ > test/pylint_report.txt
```

### Code metrics
1. Setup lizard tool:
```bash
pip3 install lizard
```
2. Run lizard:
```bash
lizard lane_departure/lane_departure/lane_detection_node.py lane_departure/lane_departure/lane_computation_node.py >test/lizard.txt
```

## License
This project is licensed under the **Apache 2.0 License** – see the [LICENSE](LICENSE) file for details.
