# lane_detection

Lane detection using computer vision and deep learning provides customizable pipelines for preprocessing, feature extraction, and visualization, optimized for Team Blaze's autonomous driving solution.

## Overview

This package processes camera input to identify lane markings on the road, providing the ego vehicle's lane position and orientation.

## Table of Contents
- [Installation](#installation)
- [Usage](#usage)
- [Nodes](#nodes)
- [Testing](#testing)
- [License](#license)

## Installation
1. Clone the repository:
```bash
 git clone https://git.hs-coburg.de/TEAM_BLAZE/lane_detection.git
```
2. Build the package:
```bash
 colcon build --packages-select lane_detection
```
3. Source the workspace:
```bash
 source install/setup.bash
```

## Usage
### Launching the Nodes
To launch all of the nodes in the lane detection package, run the following command:

```bash
ros2 launch lane_detection lane_detection.launch.py
```

## Architecture Diagram

```mermaid
graph LR
    camera_input["/camera"]
    lane_detection["lane_detection"]
    lane_output["/lane_info"]
    
    camera_input --> lane_detection
    lane_detection --> lane_output
```

## Nodes

### Node: `lane_detection`
Description of what the node does.

#### Topics
| **Topic Name**         | **Type**                  | **Description**                                       |
|------------------------|---------------------------|-------------------------------------------------------|
| `/camera`          | `sensor_msgs/msg/Image`         | Raw camera input for lane detection.       |
| `/lane_info`          | `custom_msgs/msg/LaneInfo`         | Detected lane markings and relative position of the ego vehicle.       |

#### Parameters (Runtime-Adjustable)
| **Parameter Name**     | **Input**  | **Output**  | **Description**                                      |
|------------------------|------------|-------------|------------------------------------------------------|
| `use_canny`       |            |             | Use Canny edge detection for lane marking identification.  |
| `use_hough`       |            |             | Use Hough Transform to detect lane lines.  |
| `lane_color`       |            |             | Lane color to detect (e.g., `"white"`, `"yellow"`).   |

## Testing

### Unit Tests
To run the unit tests for this package, use the following command:

```bash
colcon test --packages-select lane_detection
```

## License

This project is licensed under the **Apache 2.0 License** - see the [LICENSE](LICENSE) file for details.
