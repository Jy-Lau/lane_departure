# Lane Detection  
ROS2 lane detection package for Team Blaze.

## Main Contributor  
[Swaroop Somaling Tubaki](https://git.hs-coburg.de/swaroop_somaling_tubaki)  

## Overview  
The Lane Detection module leverages vision-based techniques, such as Canny edge detection and Hough transform, to identify and track lane boundaries in camera images. Outputs include lane marker coordinates, curvature and orientation, which are published as messages for integration into the environmental model. The package is optimized for real-time use in Team Blaze’s autonomous driving solution.

## Table of Contents  
- [Architecture Diagram](#architecture-diagram)  
- [Nodes](#nodes)  
- [Custom Messages](#custom-messages)  
- [Installation](#installation)  
- [Usage](#usage)  
- [Testing](#testing)  
- [License](#license)  

## Architecture Diagram  

```mermaid  
graph LR  
    camera_input["/camera/camera/color/image_raw"]  
    lane_detection["lane_detection"]:::ellipseClass 
    lane_output["/lane_info"]  
    
    camera_input --> lane_detection  
    lane_detection --> lane_output  

    classDef ellipseClass fill:#00008B,stroke:#333,stroke-width:2px,rx:50,ry:25;
  ````
## Nodes

### Node: `lane_detection`

#### Topics
| **Topic Name**         | **Input/Output**                  |**Type**                  | **Description**                |
|------------------------|-----------------------------------|--------------------------|--------------------------------|
| `/camera/camera/color/image_raw`| `Input` |`sensor_msgs/msg/Image`    | Raw camera input for lane detection.    |
| `/lane_info`       | `Output` |`custom_msgs/msg/LaneInfo`    | Detected lane markings and ego vehicle’s relative position.     |

#### Parameters (Runtime-Adjustable)
| **Parameter Name**     | **Type**        | **Default Value**  | **Description**                                      |
|------------------------|-----------------|--------------------|------------------------------------------------------|
| `use_canny` | `boolean`           | `true`               | Enables or disables Canny edge detection for lane markings.|
| `use_hough` | `boolean`           | `true`               | Enables or disables Hough Transform for detecting lane lines.|
| `lane_color` | `string`           | `white`               | Specifies the color of lanes to detect (e.g., "white", "yellow").|

## Custom Messages

#### Message:LaneInfo
| **Field Name**     | **Type**        | **Description**  | 
|------------------------|-----------------|--------------------|
| `lane_markings` | `Array of float32`           | `Coordinates of detected lane markings. Each element in the array represents a point [x, y], where x is the horizontal position and y is the vertical position (or depth) of the lane marking in the image or coordinate system. `               | 
| `lane_type` | `string`           | `The type of lane marking (e.g., "solid", "dashed").`               |
| `lane_confidence` | `float32`           | `Confidence level of the lane detection, ranging from 0.0 (no confidence) to 1.0 (high confidence).`               |
| `lane_angle` | `float32`           | `The average angle of the detected lane lines, measured in degrees. Positive values indicate rightward angles, while negative values indicate leftward angles.`               |
| `curvature_radius` | `float32`           | `The estimated radius of curvature of the detected lane, measured in meters. Smaller values represent sharper curves, while larger values represent straighter lanes.`               |

## Example Message Format
lane_markings:  
  - [1.0, 2.0]  
  - [3.0, 4.0]  
lane_type: "dashed"  
lane_confidence: 0.85  
lane_angle: 15.0  
curvature_radius: 120.0  


## Installation
1. Clone the repository:
```bash
 git clone https://git.hs-coburg.de/TEAM_BLAZE/lane_detection.git
```
2. Install python dependencies:
```bash
 pip install -r requirements.txt
```
3. Build the package:
```bash
 colcon build --packages-select-up-to lane_detection
```
4. Source the workspace:
```bash
 source install/setup.bash
```

## Usage
### Launching the Nodes
To launch all nodes in the lane detection package, run the following command:

```bash
ros2 launch lane_detection lane_detection.launch.py  
```

## Testing

### Unit Tests
To run the unit tests for this package, use the following command:

```bash
colcon test --packages-select lane_detection 
```

## License

This project is licensed under the **Apache 2.0 License** - see the [LICENSE](LICENSE) file for details.

