# Build environment for the 4D radar SLAM workspace.
#
# Ubuntu 20.04 / ROS Noetic. desktop-full is used as the base because the
# pipeline launch files start RViz by default; pass enable_rviz:=false to run
# headless (see the README).
#
#   docker build -t radar-slam docker/
#
FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

# The Debian ros-noetic-gtsam package installs its shared objects into the
# multiarch subdirectory /opt/ros/noetic/lib/x86_64-linux-gnu, which is not on
# the static linker's default search path. radar_graph_slam links gtsam_unstable
# by bare name (find_package(GTSAM) exports an imported `gtsam` target, but not
# `gtsam_unstable`), so without this the link fails with
# `/usr/bin/ld: cannot find -lgtsam_unstable`. Runtime resolution already works:
# ROS setup.bash puts the same directory on LD_LIBRARY_PATH.
ENV LIBRARY_PATH=/opt/ros/noetic/lib/x86_64-linux-gnu

# Build tooling and the dependencies that are not already in desktop-full.
#   ros-noetic-libg2o   pose-graph optimizer
#   ros-noetic-gtsam    alternative fixed-lag smoother back end (use_gtsam:=true)
#   ros-noetic-geodesy / nmea-msgs   pulled in by radar_graph_slam
#   libgoogle-perftools4             provides libtcmalloc_minimal.so.4, which the
#                                    launch files LD_PRELOAD into the nodelet managers
#   gfortran            radar_ego_velocity_estimator calls enable_language(Fortran)
#                       to build the bundled ODRPACK sources (src/odrpack/*.f).
#                       Its package.xml does not declare this, so `rosdep install`
#                       cannot supply it and it must be installed explicitly.
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      git \
      gfortran \
      python3-catkin-tools \
      python3-osrf-pycommon \
      python3-rosdep \
      python3-scipy \
      python3-progressbar \
      libeigen3-dev \
      libyaml-cpp-dev \
      libgoogle-perftools4 \
      libgoogle-perftools-dev \
      ros-noetic-libg2o \
      ros-noetic-gtsam \
      ros-noetic-geodesy \
      ros-noetic-nmea-msgs \
      ros-noetic-pcl-ros \
      ros-noetic-cv-bridge \
      ros-noetic-image-transport \
      ros-noetic-nodelet \
    && rm -rf /var/lib/apt/lists/*

# rosdep is already initialized in the osrf base image; refresh the index so
# `rosdep install` inside the container works without network surprises later.
RUN rosdep update --rosdistro noetic || true

# The workspace itself is bind-mounted at run time (see README) rather than
# copied in, so edits on the host take effect without rebuilding the image.
WORKDIR /catkin_ws

RUN echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc \
 && echo '[ -f /catkin_ws/devel/setup.bash ] && source /catkin_ws/devel/setup.bash' >> /root/.bashrc

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
