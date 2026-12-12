# ROS 2 Jazzy + Gazebo Classic 11 for promise_description/launch/gazebo_classic.launch.py.
# Gazebo Classic is not packaged for Ubuntu 24.04, so it is built from source (gazebo11 branch, 11.15.1), with
# gazebo_ros_pkgs (ros2 branch) and gazebo_ros2_control (master, the branch for Jazzy), plus the system packages
# that the Apollo 16 lunar worlds' workspace needs. See the main README.
#   docker build -t promise-gzclassic:jazzy ros2/gazebo_classic
FROM osrf/ros:jazzy-desktop-full
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git python3-vcstool python3-colcon-common-extensions \
      libavcodec-dev libavdevice-dev libavformat-dev libavutil-dev libswscale-dev libboost-filesystem-dev \
      libboost-iostreams-dev libboost-program-options-dev libboost-system-dev libboost-thread-dev libbullet-dev \
      libcurl4-openssl-dev libfreeimage-dev libfreetype-dev libgdal-dev libgl-dev libglu1-mesa-dev libgraphviz-dev \
      libgts-dev libjsoncpp-dev libltdl-dev libogre-1.9-dev libpoco-dev libprotobuf-dev libprotoc-dev libqt5opengl5-dev \
      libqwt-qt5-dev libsqlite3-dev libtar-dev libtbb-dev libtinyxml-dev libtinyxml2-dev libusb-1.0-0-dev libxaw7-dev \
      libxml2-utils libxrandr-dev libxt-dev libyaml-dev libzip-dev libzmq3-dev libzzip-dev protobuf-compiler qtbase5-dev \
      ruby ruby-dev swig uuid-dev \
      ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
      ros-jazzy-control-toolbox ros-jazzy-camera-info-manager ros-jazzy-image-transport ros-jazzy-cv-bridge \
      ros-jazzy-rviz2 ros-jazzy-ros2controlcli \
 && rm -rf /var/lib/apt/lists/*
# Gazebo Classic 11 and its ignition dependencies.
RUN mkdir -p /opt/gazebo_classic/src && cd /opt/gazebo_classic && printf '%s\n' \
      'repositories:' \
      '  gazebo: {type: git, url: https://github.com/gazebosim/gazebo-classic.git, version: gazebo11}' \
      '  ign-cmake: {type: git, url: https://github.com/gazebosim/gz-cmake.git, version: ign-cmake2}' \
      '  ign-common: {type: git, url: https://github.com/gazebosim/gz-common.git, version: ign-common3}' \
      '  ign-fuel-tools: {type: git, url: https://github.com/gazebosim/gz-fuel-tools.git, version: ign-fuel-tools4}' \
      '  ign-math: {type: git, url: https://github.com/gazebosim/gz-math.git, version: ign-math6}' \
      '  ign-msgs: {type: git, url: https://github.com/gazebosim/gz-msgs.git, version: ign-msgs5}' \
      '  ign-tools: {type: git, url: https://github.com/gazebosim/gz-tools.git, version: ign-tools1}' \
      '  ign-transport: {type: git, url: https://github.com/gazebosim/gz-transport.git, version: ign-transport8}' \
      '  sdformat: {type: git, url: https://github.com/gazebosim/sdformat.git, version: sdf9}' > gazebo.repos \
 && vcs import --input gazebo.repos src \
 && source /opt/ros/jazzy/setup.bash \
 && colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
 && rm -rf build log src
# ROS 2 plugins for Gazebo Classic.
RUN mkdir -p /opt/gzros/src && cd /opt/gzros/src \
 && git clone --depth 1 -b ros2 https://github.com/ros-simulation/gazebo_ros_pkgs.git \
 && git clone --depth 1 -b 0.10.0 https://github.com/ros2/tinyxml_vendor.git \
 && git clone --depth 1 -b master https://github.com/ros-controls/gazebo_ros2_control.git \
 && touch gazebo_ros2_control/gazebo_ros2_control_demos/COLCON_IGNORE \
 && cd /opt/gzros && source /opt/ros/jazzy/setup.bash && source /opt/gazebo_classic/install/setup.bash \
 && source /opt/gazebo_classic/install/share/gazebo/setup.bash \
 && colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
 && rm -rf build log
# Build dependencies of the Apollo 16 worlds' workspace (rmagine, irg_open, irg_open_gazebo and its rover
# packages), and the tools scripts/apollo16_drive_test.sh uses for screenshots.
RUN apt-get update && apt-get install -y --no-install-recommends \
      libembree-dev libassimp-dev libglew-dev libeigen3-dev libjsoncpp-dev libyaml-cpp-dev doxygen gdal-bin \
      ros-jazzy-robot-localization ros-jazzy-nav2-msgs ros-jazzy-rqt-gui-cpp ros-jazzy-control-msgs ros-jazzy-rqt \
      ros-jazzy-rqt-common-plugins ros-jazzy-diagnostic-msgs x11-utils imagemagick \
 && rm -rf /var/lib/apt/lists/*
RUN printf '%s\n' 'source /opt/ros/jazzy/setup.bash' 'source /opt/gazebo_classic/install/setup.bash' \
      'source /opt/gazebo_classic/install/share/gazebo/setup.bash' 'source /opt/gzros/install/setup.bash' > /opt/setup_gazebo_classic.bash \
 && echo 'source /opt/setup_gazebo_classic.bash' >> /root/.bashrc
