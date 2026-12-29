# The real Nav2 for ROS 2 Humble, with no robot and no Gazebo.
FROM ros:humble-ros-core

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      python3-numpy \
      ros-humble-dwb-core \
      ros-humble-dwb-critics \
      ros-humble-dwb-plugins \
      ros-humble-nav2-amcl \
      ros-humble-nav2-behaviors \
      ros-humble-nav2-bt-navigator \
      ros-humble-nav2-controller \
      ros-humble-nav2-lifecycle-manager \
      ros-humble-nav2-map-server \
      ros-humble-nav2-navfn-planner \
      ros-humble-nav2-planner \
      ros-humble-nav2-simple-commander \
      ros-humble-nav2-smoother \
      ros-humble-nav2-velocity-smoother \
 && rm -rf /var/lib/apt/lists/*

# The repo is mounted at /repo, so editing a file needs no rebuild.
ENTRYPOINT ["bash", "/repo/parking_test/run.sh"]
