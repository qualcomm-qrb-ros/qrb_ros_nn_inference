<div align="center">
  <h1>QRB ROS NN Inference</h1>
  <p align="center">
   <img src="./docs/assets/qrb_ros_nn_inference.jpg">
  </p>
  <p>ROS2 package for performing neural network model</p>
  <a href="https://ubuntu.com/download/qualcomm-iot" target="_blank"><img src="https://img.shields.io/badge/Qualcomm%20Ubuntu-E95420?style=for-the-badge&logo=ubuntu&logoColor=white" alt="Qualcomm Ubuntu"></a>
  <a href="https://docs.ros.org/en/lyrical/" target="_blank"><img src="https://img.shields.io/badge/ROS%20Lyrical-1c428a?style=for-the-badge&logo=ros&logoColor=white" alt="Lyrical"></a>
</div>

> [!NOTE]
> `main` targets ROS 2 Lyrical on QCOM Ubuntu 26.04. For ROS Jazzy, use the
> [jazzy branch](https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference/tree/jazzy).
> Target-device inference validation is pending QNN readiness; see
> [issue #103](https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference/issues/103).

---

## 👋 Overview

**qrb_ros_nn_inference** is a ROS2 package for performing neural network model, providing 🤖AI-based perception for robotics applications. It provides:
- ✨model inference API which supports three kinds of model format: **.tflite**, **.so**, **.bin**
- 🚀model inference acceleration based on Qualcomm platforms

<div align="center">
  <img src="./docs/assets/architecture.jpg" alt="architecture">
</div>

<br>

**qrb_ros_nn_inference** is a ROS2 package based on [qrb_inference_manager](./qrb_inference_manager/README.md) which is a C++ library encapsulates the APIs of [Qualcomm AI Engine Direct](https://docs.qualcomm.com/bundle/publicresource/topics/80-63442-50/overview.html) and [QNN Delegate for TensorFlow Lite](https://docs.qualcomm.com/bundle/publicresource/topics/80-63442-2/overview.html).

**qrb_ros_nn_inference** receives data from a specific topic, then without any processing, directly uses the received data for model inference. Afterwards, the results of the model inference are sent out directly through another specific topic.

---

## 🔎 Table of Contents
  * [APIs](#-apis)
    * [`qrb_ros_nn_inference` APIs](#-qrb_ros_nn_inference-apis)
    * [`qrb_inference_manager` APIs](#-qrb_inference_manager-apis)
  * [Supported Targets](#-supported-targets)
  * [Lyrical validation status](#lyrical-validation-status)
  * [Installation](#-installation)
  * [Usage](#-usage)
  * [Build from Source](#-build-from-source)
  * [Contributing](#-contributing)
  * [License](#-license)

---

## ⚓ APIs

### 🔹 `qrb_ros_nn_inference` APIs

#### ROS node parameters

<table>
  <tr>
    <th>Parameter</th>
    <th>Type</th>
    <th>Default Value</th>
    <th>Description</th>
  </tr>
  <tr>
    <td>backend_option</td>
    <td>string</td>
    <td>""</td>
    <td>Hardware acceleration option for model inference, vaild values are listed <a href="https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference/blob/main/qrb_inference_manager/Documentation.md#2.1" target="_blank">here</a></td>
  </tr>
  <tr>
    <td>model_path</td>
    <td>string</td>
    <td>""</td>
    <td>Path of model file</td>
  </tr>
</table>

#### ROS topics

<table>
  <tr>
    <th>Topic Name</th>
    <th>Message Type</th>
    <th>Description</th>
  </tr>
  <tr>
    <td>qrb_inference_input_tensor</td>
    <td><a href="https://github.com/qualcomm-qrb-ros/qrb_ros_interfaces/blob/main/qrb_ros_tensor_list_msgs/msg/TensorList.msg" target="_blank">TensorList</a></td>
    <td>Subscribed topic</td>
  </tr>
  <tr>
    <td>qrb_inference_output_tensor</td>
    <td><a href="https://github.com/qualcomm-qrb-ros/qrb_ros_interfaces/blob/main/qrb_ros_tensor_list_msgs/msg/TensorList.msg" target="_blank">TensorList</a></td>
    <td>Published topic</td>
  </tr>
</table>

### 🔹 `qrb_inference_manager` APIs

Please see [qrb_inference_manager APIs](./qrb_inference_manager/Documentation.md).

---

## 🎯 Supported Targets

<table >
  <tr>
    <th>Development Hardware</th>
    <th>Hardware Overview</th>
  </tr>
    <tr>
    <td>Qualcomm Dragonwing™ IQ-9075 EVK</td>
    <th><a href="https://www.qualcomm.com/products/internet-of-things/industrial-processors/iq9-series/iq-9075"><img src="https://s7d1.scene7.com/is/image/dmqualcommprod/dragonwing-IQ-9075-EVK?$QC_Responsive$&fmt=png-alpha" width="160"></a></th>
  </tr>
</table>

---

## Lyrical validation status

As of **December 18, 2026**:

- The Lyrical build, dependency, tensor-safety, and lint fixes are merged into `main`.
- ARM64 CI with ROS Lyrical on Ubuntu 26.04 verified compilation and generation/installation of 12 Debian packages in the validation workspace. All 10 QNN tensor-metadata regression cases and all executed lint/CTest checks passed. See the [validation run](https://github.com/dustyheart/qrb_ros_nn_inference/actions/runs/50298656296).
- **QNN is not yet ready for target-device validation on QCOM Ubuntu 26.04.** A target board is available; QNN readiness is the only currently reported blocker for basic model loading and inference validation. The runtime validation ETA depends on QNN readiness.

Build verification covers compilation, packaging, and metadata tests. On-device inference results will be recorded in [issue #103](https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference/issues/103) when the QNN blocker is resolved.

## ✨ Installation

For `main`, prepare **QCOM Ubuntu 26.04 (ARM64)** and **ROS 2 Lyrical**, then follow [Build from Source](#-build-from-source). Add the QCOM PPA described below for build dependencies. The Lyrical instructions use only `ppa:ubuntu-qcom-iot/qcom-ppa`; the QIRP PPA does not currently provide a Resolute release index.

For Jazzy installation and existing examples, use the [Jazzy README](https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference/blob/jazzy/README.md) and matching `jazzy` branches of the inference and interface repositories.

## 🚀 Usage

Lyrical on-device execution is pending the QNN readiness blocker above. Once the target environment is ready, validate a compatible model through `model_path` and `backend_option`, publish input on `qrb_inference_input_tensor`, and verify the output on `qrb_inference_output_tensor`. Record the target, QNN version, model, commands, and results in issue #103.

<details>
<summary>Legacy Jazzy example (not yet validated on Lyrical)</summary>

> The inference of TFLite models is not supported on version `1.1.0-jazzy`. Use a model/backend supported by your selected Jazzy release.

1. Install qrb_ros_nn_inference using the [Jazzy installation instructions](https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference/blob/jazzy/README.md).

2. prepare the pre-process node and post-process node for model inference

  ```bash
    # qrb_ros_nn_inference/test includes the pre-process node and post-process node
    mkdir -p ~/ros-ws/src && cd ~/ros-ws/src && \
    git clone --branch jazzy https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference
  ```

3. test qrb_ros_nn_inference with YOLOv8 detection model

    3.1 Please follow the [guides](https://github.com/quic/ai-hub-models/tree/main/qai_hub_models/models/yolov8_det#export-for-on-device-deployment) to get yolov8_det.tflite model.

    3.2 prepare a image for object detecion

    ```bash
    mkdir -p ~/ros-ws/src/qrb_ros_nn_inference/test/qrb_ros_pre_process/image/
    cp /path/to/image.jpg ~/ros-ws/src/qrb_ros_nn_inference/test/qrb_ros_pre_process/image/
    python3 ~/ros-ws/src/qrb_ros_nn_inference/test/qrb_ros_post_process/scripts/yolov8_input_pre_process.py
    ```

    3.3 point out the raw image path and model path in `~/ros-ws/src/qrb_ros_nn_inference/test/qrb_ros_post_process/launch/nn_node_test.launch.py`

    ```python
    pre_process_node = ComposableNode(
       package = "qrb_ros_pre_process",
       plugin = "qrb_ros::pre_process::QrbRosPreProcessNode",
       name = "pre_process_node",
       parameters=[
         {
           "image_path": os.environ['HOME'] + "/ros-ws/src/qrb_ros_nn_inference/test/qrb_ros_pre_process/image/image.raw"
         }
       ]
    )

    nn_inference_node = ComposableNode(
       package = "qrb_ros_nn_inference",
       plugin = "qrb_ros::nn_inference::QrbRosInferenceNode",
       name = "nn_inference_node",
       parameters=[
         {
           "backend_option": "",
           "model_path": "/path/to/model"
         }
       ]
    )
    ```

    3.4 build the pre-process node and post-process node

    ```bash
      source /opt/ros/jazzy/setup.bash && \
      cd ~/ros-ws && \
      rm ./src/qrb_ros_nn_inference/test/qrb_ros_post_process/COLCON_IGNORE && \
      rm ./src/qrb_ros_nn_inference/test/qrb_ros_pre_process/COLCON_IGNORE && \
      colcon build --packages-select qrb_ros_pre_process qrb_ros_post_process
    ```

    3.5 execute the inference

    ```bash
      cd ~/ros-ws && \
      source install/local_setup.bash && \
      ros2 launch qrb_ros_post_process nn_node_test.launch.py
    ```
    You can see the result tensor in `~/ros-ws/src/qrb_ros_nn_inference/test/qrb_ros_post_process/inference_result`

</details>

---

## 👨‍💻 Build from Source

These commands target `main` on Ubuntu 26.04 ARM64 with ROS Lyrical already installed.

Install tools and enable the Qualcomm build-dependency source:

```bash
sudo apt-get update
sudo apt-get install -y git curl software-properties-common python3-colcon-common-extensions python3-rosdep
sudo add-apt-repository -y ppa:ubuntu-qcom-iot/qcom-ppa
sudo apt-get update
```

Check out matching source branches:

```bash
source /opt/ros/lyrical/setup.bash
mkdir -p ~/ros-ws/src
cd ~/ros-ws/src
git clone --branch main https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference.git
git clone --branch main https://github.com/qualcomm-qrb-ros/qrb_ros_interfaces.git
cd ~/ros-ws
```

Configure rosdep and install dependencies. The Qualcomm mapping selects `libtensorflow-lite-c-qcom2` for Resolute, together with the QNN and development packages. Run `rosdep update` as the same user that builds/packages the workspace, so its cache is available to that user.

```bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
curl -fsSL https://raw.githubusercontent.com/qualcomm-qrb-ros/qrb_ros_distro/main/qrb-ros-dep/qcom-distribution.yaml -o qcom-distribution.yaml
printf 'yaml file://%s/qcom-distribution.yaml\n' "$PWD" | sudo tee /etc/ros/rosdep/sources.list.d/30-qcom.list
rosdep update
rosdep install -y --rosdistro lyrical --from-paths src --ignore-src
colcon build --packages-up-to qrb_ros_nn_inference
source install/setup.bash
```

Run the inference packages' metadata regression and lint checks:

```bash
colcon test --packages-select qrb_inference_manager qrb_ros_nn_inference --return-code-on-test-failure
colcon test-result --verbose
```

The example packages under `test/` are excluded from the default build by `COLCON_IGNORE`. Building or testing the core packages does not execute those examples on a device. Target-device inference validation remains tracked in issue #103.

---

## 🤝 Contributing

We love community contributions! Get started by reading our [CONTRIBUTING.md](CONTRIBUTING.md).
Feel free to create an issue for bug report, feature requests or any discussion.

---

## 📜 License

Project is licensed under the [BSD-3-Clause](https://spdx.org/licenses/BSD-3-Clause.html) License. See [LICENSE](./LICENSE) for the full license text.
