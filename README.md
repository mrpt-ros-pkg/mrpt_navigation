| Distro | Build dev | Build release | Stable sync |
| --- | --- | --- | --- |
| ROS1 Noetic (u20.04) | [![Build Status](https://build.ros.org/job/Ndev__mrpt_navigation__ubuntu_focal_amd64/badge/icon)](https://build.ros.org/job/Ndev__mrpt_navigation__ubuntu_focal_amd64/) |  [![Build Status](https://build.ros.org/job/Nbin_uF64__mrpt_navigation__ubuntu_focal_amd64__binary/badge/icon)](https://build.ros.org/job/Nbin_uF64__mrpt_navigation__ubuntu_focal_amd64__binary/) | [![Version](https://img.shields.io/ros/v/noetic/mrpt_navigation)](https://index.ros.org/search/?term=mrpt_navigation) |

<img align="center" src="https://mrpt.github.io/imgs/mrpt_reactivenav_ros_demo_s40.gif">

mrpt_navigation
===============

This repository provides packages and tools related to the Mobile Robot Programming Toolkit ([MRPT](http://www.mrpt.org/)). 

* Package documentation: see the README of each package:
  [mrpt_localization](mrpt_localization), [mrpt_map](mrpt_map),
  [mrpt_local_obstacles](mrpt_local_obstacles),
  [mrpt_reactivenav2d](mrpt_reactivenav2d), [mrpt_rawlog](mrpt_rawlog).
* Installation: `sudo apt install ros-noetic-mrpt-navigation`, or build from
  sources by cloning this repository into a catkin workspace.
* Usage examples and tutorials: see [mrpt_tutorials](mrpt_tutorials) and the
  demos in each package README.
* Branches:
  * `ros2`: The active branch, for ROS 2.
  * `ros1`: For ROS 1 and MRPT >=2.0.x. Frozen, no further development.
  * `compat-mrpt-1.3`: DEPRECATED. Stall branch, archived for backwards compatibility with MRPT versions 1.3.x or older.

Demo videos
------------

* Localization with particle filters:

[![ScreenShot](http://img.youtube.com/vi/b5glQhT2Zac/0.jpg)](http://youtu.be/b5glQhT2Zac)
