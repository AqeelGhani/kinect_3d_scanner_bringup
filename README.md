# Microsoft Kinect V1 3D Scanner Bringup

ROS 2 bringup package for real-time 3D RGB-D object reconstruction using an **Xbox 360 Kinect v1** (`kinectv1_ros2`) and **Open3D TSDF fusion** (`object_reconstructor_ros2`).

Both nodes run inside a single multi-threaded composable container (`component_container_mt`) with intra-process communication enabled (`use_intra_process_comms: True`) to pass RGB-D image pointers in shared memory without DDS serialization overhead.

---

## Package Structure

```text
kinect_3d_scanner_bringup/
├── config/
│   ├── calibration/
│   │   └── kinect_rgb.yaml      # Intrinsic camera calibration for Kinect v1 RGB sensor
│   └── scanner.yaml             # Unified parameters for kinect_v1_node and reconstructor_node
├── launch/
│   └── scanner.launch.py        # Composable container + static TF publisher launch file
├── CMakeLists.txt
├── package.xml
└── README.md
```

---

## System Architecture

`scanner.launch.py` starts two processes:

1. **`kinect_scanner_container` (`rclcpp_components/component_container_mt`)**
   * **`kinect_v1_node` (`kinectv1_ros2::KinectV1ROS2Pub`):** Captures hardware-registered RGB (`rgb8`) and depth (`16UC1`) frames at 30 Hz and publishes camera intrinsics from `config/calibration/kinect_rgb.yaml`.
   * **`reconstructor_node` (`object_reconstructor_ros2::ReconstructorNode`):** Synchronizes RGB-D frames, estimates 6-DoF camera pose via multi-scale RGB-D odometry and Point-to-Plane ICP, fuses depth into a TSDF volume (CPU or CUDA), and broadcasts the `world -> kinect_link` transform.
2. **`kinect_base_to_rgb_tf` (`tf2_ros/static_transform_publisher`)**
   * Publishes the static optical rotation (`roll = -π/2`, `pitch = 0`, `yaw = -π/2`) from `kinect_link` to `kinect_rgb_optical_frame` so raw live point clouds align with the `world` reconstruction frame.

---

## Prerequisites & Workspace Setup

### 1. System Requirements
* **OS & ROS 2:** Ubuntu 24.04 with **ROS 2 Jazzy**
* **Hardware:** Microsoft Xbox 360 Kinect v1 (Model 1414 / 1473) with USB power adapter
* **Dependencies:**
  * [`kinectv1_ros2`](https://github.com/AqeelGhani/kinectv1_ros2) (libfreenect ROS 2 driver)
  * [`object_reconstructor_ros2`](https://github.com/AqeelGhani/object_reconstruction_ros2) (Open3D C++ TSDF reconstruction component)

### 2. Clone and Build the Workspace

```bash
mkdir -p ~/kinect_3d_scanner_ws/src
cd ~/kinect_3d_scanner_ws/src

git clone https://github.com/AqeelGhani/kinectv1_ros2.git
git clone https://github.com/AqeelGhani/object_reconstruction_ros2.git
git clone https://github.com/AqeelGhani/kinect_3d_scanner_bringup.git

cd ~/kinect_3d_scanner_ws
source /opt/ros/jazzy/setup.bash
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### 3. Kinect v1 USB Permissions (`udev`)

Ensure your user can access the Xbox NUI motor, audio, and camera USB interfaces without `sudo`:

```bash
sudo usermod -aG plugdev,video $USER
```

If `libfreenect` udev rules are not yet installed, copy `51-kinect.rules` into `/etc/udev/rules.d/` and reload rules (`sudo udevadm control --reload-rules && sudo udevadm trigger`), then replug the Kinect.

---

## Usage

### 1. Launch the Scanner Pipeline

```bash
source ~/kinect_3d_scanner_ws/install/setup.bash
mkdir -p saved_mesh   # Ensure the output mesh folder exists before saving
ros2 launch kinect_3d_scanner_bringup scanner.launch.py
```

### 2. Visualize in RViz2

Open RViz2 in a second terminal (`rviz2`) and configure:
* **Global Options → Fixed Frame:** `world`
* **TF Display:** Verify the `world -> kinect_link -> kinect_rgb_optical_frame` tree moves smoothly as you orbit the camera.
* **PointCloud2 (`/reconstructor/points`):** Live per-frame depth preview (`Reliability Policy: Best Effort`).
* **PointCloud2 (`/reconstructor/accumulated_points`):** Fused 3D TSDF model updated every `publish_interval` frames (`Reliability Policy: Reliable`).

### 3. Control the Scan & Export `.ply` Mesh

| Action | ROS 2 Service Call |
| :--- | :--- |
| **Pause scanning** *(freezes pose & fusion; keeps live preview active)* | `ros2 service call /reconstructor/pause std_srvs/srv/SetBool "{data: true}"` |
| **Resume scanning** *(verifies 2 consecutive frames before fusing)* | `ros2 service call /reconstructor/pause std_srvs/srv/SetBool "{data: false}"` |
| **Export triangle mesh (`.ply`)** | `ros2 service call /reconstructor/save_mesh std_srvs/srv/Trigger` |
| **Reset TSDF volume & pose** | `ros2 service call /reconstructor/reset std_srvs/srv/Trigger` |

> **Tip:** Pause the scanner (`/reconstructor/pause {data: true}`) before calling `/reconstructor/save_mesh` so Marching Cubes extracts a clean mesh without concurrent TSDF updates.

---

## Configuration (`config/scanner.yaml`)

All node settings are configured in `config/scanner.yaml`.

### Driver Settings (`kinect_v1_node`)

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `device_index` | `0` | USB index of the connected Kinect v1 sensor. |
| `depth_registered` | `true` | Aligns depth pixels directly to the RGB optical frame. |
| `use_ir` | `false` | Disables raw IR stream publishing to save USB bandwidth. |
| `reliable_qos` | `false` | Uses `SensorDataQoS` (`Best Effort`) for low-latency frame delivery. |
| `rgb_camera_info_url` | `package://kinect_3d_scanner_bringup/config/calibration/kinect_rgb.yaml` | Path to the RGB camera intrinsic calibration file. |

### Reconstructor Settings (`reconstructor_node`)

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `rgb_topic` / `depth_topic` / `camera_info_topic` | `/kinect/video/image_raw`, `/kinect/depth/image_raw`, `/kinect/video/camera_info` | Input sensor topics subscribed by `ReconstructorNode`. |
| `use_cuda` | `false` | Set to `true` to enable GPU-accelerated TSDF fusion (requires Open3D built with `BUILD_CUDA_MODULE=ON`). |
| `cuda_block_count` | `15000` | Pre-allocated GPU voxel hash blocks ($16^3$ voxels/block) when `use_cuda: true`. |
| `min_free_vram_mb` / `max_block_usage_ratio` | `600.0` / `0.85` | VRAM OOM guard thresholds; auto-pauses scanning before GPU memory exhaustion. |
| `min_depth_m` / `max_depth_m` | `0.40` / `2.20` | Valid depth range (meters) used for visual odometry tracking. |
| `tsdf_max_depth_m` | `1.35` | Maximum depth (meters) integrated into the TSDF volume to isolate foreground objects. |
| `voxel_length` / `sdf_trunc` | `0.006` / `0.03` | TSDF voxel resolution (6 mm) and truncation distance (30 mm). |
| `odo_downsample_factor` | `4` | Image downsampling factor (`1`, `2`, or `4`) for fast RGB-D odometry. |
| `publish_interval` / `model_update_interval` | `10` / `15` | Frame intervals for publishing `/reconstructor/accumulated_points` and refreshing the ICP target cloud. |
| `output_mesh_path` | `saved_mesh/reconstructed_testing.ply` | Destination `.ply` file path written by `/reconstructor/save_mesh` *(note: avoid a leading `/` unless writing to an absolute path)*. |

---

## Camera Calibration

Replace `config/calibration/kinect_rgb.yaml` with your own intrinsics calibrated via `camera_calibration` (`ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 --ros-args -r image:=/kinect/video/image_raw`) or any other calibration software (i.e. `Kalibr`) for accurate metric scale and loop-free object closure.

---

## Troubleshooting

| Issue | Likely Cause | Fix |
| :--- | :--- | :--- |
| **Kinect v1 fails to open USB device** | Missing udev rules or USB bandwidth saturation on a shared hub. | Plug the Kinect directly into a motherboard USB port and check `lsusb` for `045e:02ae`. |
| **Auto-paused before VRAM OOM** | Long scan filled 85% of `cuda_block_count` or free VRAM dipped below `600 MB`. | Call `/reconstructor/save_mesh` to save your model, then `/reconstructor/reset` to clear VRAM. |
| **Failed to write `.ply` mesh** | Parent folder in `output_mesh_path` does not exist or starts with `/` without write permissions. | Use a relative path like `saved_mesh/reconstructed_testing.ply` and run `mkdir -p saved_mesh` first. |
| **No point cloud in RViz2** | `Fixed Frame` is not set to `world` or QoS reliability policy mismatches. | Set `Fixed Frame = world`, use `Best Effort` for `/reconstructor/points`, and `Reliable` for `/reconstructor/accumulated_points`. |

---

## License

This project is licensed under the MIT License — see the `LICENSE` file for details.