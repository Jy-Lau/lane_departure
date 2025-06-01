# Lane Detection  
ROS2 lane detection package for Team Blaze.

## Main Contributor  
[Swaroop Somaling Tubaki](https://git.hs-coburg.de/swaroop_somaling_tubaki)  

## Overview  
The Lane Detection module uses a YOLOv5 segmentation model to detect and track lane boundaries in real-time from camera input. The output includes a masked overlay image and lane information such as confidence and curvature, which is published for integration with the environmental model. This package is optimized for Team Blaze’s autonomous driving platform.

## Table of Contents  
- [Architecture Diagram](#architecture-diagram)  
- [Nodes](#nodes)  
- [Custom Messages](#custom-messages)  
- [Installation](#installation)  
- [Usage](#usage)  
- [Model Setup](#model-setup)  
- [Testing](#testing)  
- [License](#license)  

## Architecture Diagram  

```mermaid  
graph LR  
    camera_input["/camera/camera/color/image_raw"]  
    lane_detection["lane_detection"]:::ellipseClass 
    lane_image["/lane_image"]  
    lane_info["/lane_info"]  
    
    camera_input --> lane_detection  
    lane_detection --> lane_image  
    lane_detection --> lane_info  

    classDef ellipseClass fill:#00008B,stroke:#333,stroke-width:2px,rx:50,ry:25;
````

## Nodes

### Node: `lane_detection`

#### Topics

| **Topic Name**                   | **Direction** | **Type**                  | **Description**                              |
| -------------------------------- | ------------- | ------------------------- | -------------------------------------------- |
| `/camera/camera/color/image_raw` | Input         | `sensor_msgs/msg/Image`   | Raw camera input for lane detection.         |
| `/lane_image`                    | Output        | `sensor_msgs/msg/Image`   | Image with lane segmentation overlay.        |
| `/lane_info`                     | Output        | `custom_msg/msg/LaneInfo` | Lane metadata: confidence, angle, curvature. |

## Custom Messages

### Message: `LaneInfo`

| **Field Name**     | **Type**    | **Description**                                                          |
| ------------------ | ----------- | ------------------------------------------------------------------------ |
| `lane_markings`    | `float32[]` | Coordinates of detected lane markings. Each element is a point `[x, y]`. |
| `lane_type`        | `string`    | Type of lane marking (e.g., "segmented").                                |
| `lane_confidence`  | `float32`   | Confidence score between 0.0 (none) and 1.0 (high).                      |
| `lane_angle`       | `float32`   | Average angle of lane lines in degrees.                                  |
| `curvature_radius` | `float32`   | Radius of curvature of the lane in meters.                               |

### Example

```yaml
lane_type: "segmented"
lane_confidence: 0.85
lane_angle: 15.0
curvature_radius: 120.0
```

## Installation

1. Clone the repository:

```bash
git clone https://git.hs-coburg.de/TEAM_BLAZE/lane_detection.git
```

2. Install Python dependencies:

```bash
pip install -r requirements.txt
```

3. Build the package:

```bash
colcon build --packages-select-up-to lane_detection
```

4. Source your workspace:

```bash
source install/setup.bash
```

## Usage

### Launching the Node

```bash
ros2 run lane_detection lane_detection_node
```

## Model Setup

### 1. Clone YOLOv5 (Required)

Make sure to clone the YOLOv5 repository into your workspace or a known location:

```bash
git clone https://github.com/ultralytics/yolov5.git
```

### 2. Download Trained Weights

Download the YOLOv5 segmentation weights trained for lane detection:

[🔗 Download Trained Model (best.pt)](https://hscoburgde-my.sharepoint.com/:f:/g/personal/swa8082s_hs-coburg_de/Ei-m0k-MR8NOlkZO7JU4Q34BbDb5XANO32Sz0Ko5-FE_iA?e=rCJuGd)

> 📁 Place the `best.pt` file in:
> `src/lane_detection/resource/best.pt`
> (or update the path in your node accordingly)

## Testing

### Unit Tests

```bash
colcon test --packages-select lane_detection 
```

## License

This project is licensed under the **Apache 2.0 License** – see the [LICENSE](LICENSE) file for details.

