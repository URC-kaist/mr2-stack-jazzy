# Shared simulation motor models

These header-only components hold the same drive dynamics and device
protocols for the Gazebo and MuJoCo adapters. They require C++17 and
Linux CAN frame definitions. There is no simulator or ROS runtime
dependency. The namespace and the forwarding headers in the Gazebo
package preserve existing test and adapter includes.
