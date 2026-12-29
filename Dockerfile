# Use the official ROS Noetic image based on Ubuntu 20.04
FROM ros:noetic-ros-base-focal

# Set environment variables for non-interactive installation
ENV DEBIAN_FRONTEND=noninteractive

# Skip the ROS Noetic end-of-life dialog that RViz shows at startup
ENV DISABLE_ROS1_EOL_WARNINGS=1

# Update and install necessary tools
RUN apt-get update && apt-get install -y \
    git \
    build-essential \
    cmake \
    pkg-config \
    libeigen3-dev \
    libyaml-cpp-dev \
    qtbase5-dev \
    libgl1-mesa-dev \
    python3-yaml \
    python3-pip \
    python3-catkin-tools \
    ros-noetic-rviz \
    ros-noetic-interactive-markers \
    ros-noetic-python-qt-binding \
    ros-noetic-tf2-ros \
    ros-noetic-rosbridge-suite \
    ros-noetic-dynamic-reconfigure \
    nano

# GPU mesh path. Ubuntu 20.04's nvidia-cuda-toolkit is CUDA 10.1: it rejects gcc 9 and cannot
# compile sm_86, and the image's CMake 3.16 has no FindCUDAToolkit. CUDA 11.8 can compile the
# default architectures (sm_61 and sm_86). An RTX 4070 (sm_89) runs the sm_86 PTX via the host
# driver, which the NVIDIA container runtime mounts. This does not install a driver.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates \
        wget \
    && wget -q https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2004/x86_64/cuda-keyring_1.1-1_all.deb \
    && dpkg -i cuda-keyring_1.1-1_all.deb \
    && rm cuda-keyring_1.1-1_all.deb \
    && apt-get update \
    && apt-get install -y --no-install-recommends cuda-minimal-build-11-8 \
    && rm -rf /var/lib/apt/lists/*

ENV CUDA_HOME=/usr/local/cuda-11.8
ENV PATH=${CUDA_HOME}/bin:${PATH}
ENV LD_LIBRARY_PATH=${CUDA_HOME}/lib64
ENV CUDACXX=${CUDA_HOME}/bin/nvcc

# CMAKE_CUDA_ARCHITECTURES and FindCUDAToolkit need CMake >= 3.18.
ARG CMAKE_VERSION=3.27.9
RUN wget -q https://github.com/Kitware/CMake/releases/download/v${CMAKE_VERSION}/cmake-${CMAKE_VERSION}-linux-x86_64.tar.gz \
    && tar -xzf cmake-${CMAKE_VERSION}-linux-x86_64.tar.gz -C /opt \
    && ln -sfn /opt/cmake-${CMAKE_VERSION}-linux-x86_64/bin/cmake /usr/local/bin/cmake \
    && ln -sfn /opt/cmake-${CMAKE_VERSION}-linux-x86_64/bin/ctest /usr/local/bin/ctest \
    && ln -sfn /opt/cmake-${CMAKE_VERSION}-linux-x86_64/bin/cpack /usr/local/bin/cpack \
    && rm cmake-${CMAKE_VERSION}-linux-x86_64.tar.gz

# Copy your package to the workspace
WORKDIR /root/catkin_ws/src
COPY . /root/catkin_ws/src/lidar_sim

# Build the workspace
WORKDIR /root/catkin_ws/
RUN /bin/bash -c "source /opt/ros/noetic/setup.bash && catkin build --cmake-args -DCMAKE_BUILD_TYPE=Release"

# Source the environment when starting a container
RUN echo "source /root/catkin_ws/devel/setup.bash" >> ~/.bashrc

# Set the entry point to start a bash session with ROS environment sourced
CMD ["/bin/bash", "-c", "source /opt/ros/noetic/setup.bash && source ~/.bashrc && bash"]

# Needed for running source
SHELL ["/bin/bash", "-c"]

# Reset DEBIAN_FRONTEND (optional but good practice)
ENV DEBIAN_FRONTEND=dialog