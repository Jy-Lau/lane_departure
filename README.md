# Lane Detection  
ROS2 lane detection package for Team Blaze.

## Main Contributor  
[Swaroop Somaling Tubaki](https://git.hs-coburg.de/swaroop_somaling_tubaki)  

## Overview  
This package processes camera input to identify lane markings on the road and provides the ego vehicle's lane position and orientation. The package is optimized for real-time use in Team Blaze’s autonomous driving solution and integrates seamlessly with other modules.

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
    camera_input["/camera"]  
    lane_detection["lane_detection"]:::lightBlueEllipse  
    lane_output["/lane_info"]  
    environment["environment"]:::lightBlueEllipse  
    
    camera_input --> lane_detection  
    lane_detection --> lane_output  
    lane_output --> environment  

    classDef lightBlueEllipse fill:#ADD8E6,stroke:#333,stroke-width:2px,rx:50,ry:25;  
  ```
## Nodes

### Node: `lane_detection`

#### Topics
| **Topic Name**         | **Input/Output**                  |**Type**                  | **Description**                |
|------------------------|-----------------------------------|--------------------------|--------------------------------|
| `/camera`| `Input` |`sensor_msgs/msg/Image`    | Raw camera input for lane detection.    |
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

## Example Message Format
lane_markings:  
  - [1.0, 2.0]   
lane_type: "dashed"  



## Installation
1. Clone the repository:
```bash
 git clone https://git.hs-coburg.de/TEAM_BLAZE/lane_detection.git
```
2. Build the package:
```bash
 colcon build --packages-select-up-to lane_detection
```
3. Source the workspace:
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

