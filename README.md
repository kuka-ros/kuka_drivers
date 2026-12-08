# ROS2 KUKA Drivers

This repository contains ROS2 drivers for KUKA robots running iiQKA.OS2.

ROS2 Distro | Branch | Github CI | SonarCloud
------------ | -------------- | -------------- | --------------
**Jazzy** | [`master`](https://github.com/kuka-ros/kuka_drivers/tree/master) | [![Build Status](https://github.com/kuka-ros/kuka_drivers/actions/workflows/industrial_ci_jazzy.yml/badge.svg?branch=master)](https://github.com/kuka-ros/kuka_drivers/actions/workflows/industrial_ci_jazzy.yml?branch=master) | [![Quality gate status](https://sonarcloud.io/api/project_badges/measure?project=kuka-ros_kuka_drivers&metric=alert_status&token=7043f08818e18d9f33876189039e663e8ba13f09&branch=master)](https://sonarcloud.io/summary/new_code?id=kuka-ros_kuka_drivers)
**Humble** | [`humble`](https://github.com/kuka-ros/kuka_drivers/tree/humble) | [![Build Status](https://github.com/kuka-ros/kuka_drivers/actions/workflows/industrial_ci_humble.yml/badge.svg?branch=humble)](https://github.com/kuka-ros/kuka_drivers/actions/workflows/industrial_ci_humble.yml) | [![Quality Gate Status](https://sonarcloud.io/api/project_badges/measure?project=kuka-ros_kuka_drivers&metric=alert_status&token=7043f08818e18d9f33876189039e663e8ba13f09&branch=humble)](https://sonarcloud.io/dashboard?id=kuka-ros_kuka_drivers)

## Requirements

The drivers require a system with ROS installed. It is recommended to use Ubuntu 24.04 with ROS Jazzy.

Additionally, there exists a ROS Humble version of the drivers, and its corresponding configuration can be found under the `humble` branch.

It is also recommended to use a client machine with a real-time kernel, as the driver requires cyclic, real-time communication. Due to the real-time requirement, Windows systems are not recommended and covered in the documentation.

## Installation

### Installation as binary package

The driver is also available as a binary package. Installing the `kuka_drivers` metapackage will only install the packages strictly necessary for using the drivers. To install all available robot models, the `kuka_robot_descriptions` package should be also installed.

```bash
sudo apt install ros-jazzy-kuka-drivers
sudo apt install ros-jazzy-kuka-robot-descriptions
```

If due to lack of resources this is not intended, it is also possible to install support packages only for a single robot family.
```bash
sudo apt install ros-jazzy-kuka-drivers
sudo apt install ros-jazzy-kuka-agilus-support
```

> [!NOTE]
> As the ROS2 packages are not immediately available via apt after the release, it is possible that the installed version lacks some features already available on the development branch.

### Installation from source

The driver can be also built from source. The main advantage of this is to get features before they are released and available for installation. All configuration options should also be available if using the released binary packages.

Create ROS2 workspace (if not already created).

```bash
mkdir -p ~/ros2_ws/src
```

Clone KUKA ROS2 repositories.

```bash
cd ~/ros2_ws/src
git clone https://github.com/kuka-ros/kuka_drivers.git
vcs import < kuka_drivers/upstream.repos
```

Install and initialize rosdep (if not already done)

```bash
sudo apt install python3-rosdep
sudo rosdep init
```

Install dependencies using `rosdep`.

```bash
cd ~/ros2_ws
rosdep update
sudo apt upgrade
rosdep install --from-paths . --ignore-src --rosdistro $ROS_DISTRO -y
```

Build all packages in workspace.

```bash
cd ~/ros2_ws
colcon build
```

Source workspace.

```bash
# Replace ".bash" with your shell if you're not using bash
# Possible values are: setup.bash, setup.sh, setup.zsh
source ~/ros2_ws/install/setup.bash
```

> [!NOTE]
> As the `kuka_external_control_sdk` package is designed to work also outside of the ROS2 ecosystem, and is simply wrapped with a `package.xml` to simplify the setup, the following warnings are expected and can be ignored after sourcing:
> ```
> not found: "<WS>/install/kuka_external_control_sdk_common/share/kuka_external_control_sdk_common/local_setup.bash"
> not found: "<WS>/install/kuka_external_control_sdk_iiqka2/share/> kuka_external_control_sdk_iiqka2/local_setup.bash"
> ```

## Getting Started

Documentation of this project is available in the package's [`doc`](kuka_drivers/doc) directory:

- [Project overview](kuka_drivers/doc/0_Overview.md)
- [iiQKA.OS2 driver (RSI)](kuka_drivers/doc/1_RSI.md)
- [KRMsgNet event bridge](kuka_krmsgnet_bridge/README.md)
- [KUKA-specific controllers](kuka_drivers/doc/2_Controllers.md)
- [Real-time patch setup](kuka_drivers/doc/3_Realtime.md)

If you find something confusing, not working, or would like to contribute, please read our [contributing guide](CONTRIBUTING.md) before opening an issue or creating a pull request.
