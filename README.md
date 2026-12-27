# Embodied AI-Based Autonomous Inventory Inspection

A research-inspired autonomous mobile robot for identifying and locating misplaced industrial warehouse components.

## Problem Statement

Incorrectly stored industrial components can cause production delays, inaccurate inventory records and unnecessary manual searching.

## Proposed Solution

An RGB-D and LiDAR-equipped autonomous mobile robot combining computer vision, sensor fusion, localization and ROS 2 navigation.

## Technologies

- ROS 2 Jazzy
- Gazebo Harmonic
- RViz2
- Nav2
- Python
- OpenCV
- ArUco markers
- RGB-D camera
- LiDAR
- TF coordinate transformations

## Current Progress

- [x] Warehouse simulation
- [x] Autonomous navigation
- [x] RGB-D camera integration
- [x] Warehouse inventory identification markers
- [x] Real-time component recognition
- [x] RGB-D object localization
- [ ] Autonomous inventory search
- [ ] Misplaced component detection
- [ ] Learning-based object detection
- [ ] Inventory dashboard
- [ ] Experimental validation

## Research Inspiration

Object Goal Navigation using Goal-Oriented Semantic Exploration
(Chaplot et al., NeurIPS 2020).

https://arxiv.org/abs/2007.00643

## Preliminary Results

Successfully detected MOTOR-001 using ArUco markers and estimated its position in the warehouse map using RGB-D measurements and robot localization.

## Project Status

Work in progress — perception and localization implemented.

This project extends my previous autonomous mobile robot navigation project.

## Author

Bhagyesh Sanjay Kore
M.Eng. Mechatronics & Robotics
