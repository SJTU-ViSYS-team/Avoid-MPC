# avoid-mpc (IROS 2025): mapless flight with an MPC and two KD-trees, in the authors' AirSim scene.
#
# Build (from the repository root):
#   docker build -t avoid-mpc-demo .
#
# Get the authors' simulator (Zenodo 15004895, 0.19 GB, CC BY 4.0) once:
#   bash docker/get_simulator.sh <sim>
#
# Run 3 flights at 4 and at 8 m/s (needs an NVIDIA GPU: the depth camera is an input of the planner):
#   docker run --rm --init --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
#     -v <sim>:/sim:ro -v <out>:/out avoid-mpc-demo
# <out> must be writable by user 1000. Options (speeds, number of flights, planner parameters): add
#   bash /opt/demo/run_demo.sh --help
FROM ros:noetic-perception-focal

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# snapshots.ros.org answers 403: use packages.ros.org with the current ROS key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL --retry 5 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends -o Acquire::Retries=5 \
        ros-noetic-mavros ros-noetic-mavros-extras ros-noetic-pcl-conversions \
        ros-noetic-tf2-sensor-msgs ros-noetic-tf2-geometry-msgs ros-noetic-geographic-msgs \
        ros-noetic-cmake-modules libeigen3-dev libpcl-dev libyaml-cpp-dev python3-pip \
        python3-catkin-tools python3-numpy python3-yaml \
    && rm -rf /var/lib/apt/lists/*

# Libraries of the Unreal Engine 4 program (rendered off screen).
RUN apt-get update && apt-get install -y --no-install-recommends -o Acquire::Retries=5 \
        libvulkan1 vulkan-tools mesa-vulkan-drivers libgl1 libglvnd0 libegl1 libglx0 libsdl2-2.0-0 \
        libasound2 libpulse0 libx11-6 libxext6 libxcursor1 libxrandr2 libxi6 libxss1 xvfb \
    && rm -rf /var/lib/apt/lists/*

# CasADi for the generator of the MPC library (section 2.4 of the README).
RUN pip3 install --no-cache-dir --retries 10 --timeout 60 \
        casadi==3.6.4 scikit-learn==1.3.2 matplotlib==3.7.5 numpy==1.24.4

# CasADi for the C++ node, built as in section 2.2 of the README. The library inside the wheel cannot
# be linked with ROS: it is compiled with _GLIBCXX_USE_CXX11_ABI=0.
WORKDIR /opt/avoid-mpc
RUN apt-get update && apt-get install -y --no-install-recommends -o Acquire::Retries=5 \
        libmetis-dev gfortran liblapack-dev pkg-config patch git cmake make \
    && rm -rf /var/lib/apt/lists/*
RUN mkdir -p thirdparty && cd thirdparty \
    && git clone --depth 1 -b 3.6.4 https://github.com/casadi/casadi.git \
    && mkdir build && cd build \
    && cmake ../casadi -DCMAKE_BUILD_TYPE=Release -DWITH_BUILD_IPOPT=ON -DWITH_BUILD_MUMPS=ON \
        -DWITH_IPOPT=ON -DWITH_MUMPS=ON -DWITH_OPENMP=ON -DWITH_EXAMPLES=OFF \
        -DCMAKE_INSTALL_PREFIX=../ \
    && make -j2 && make install && cd .. && rm -rf build casadi

# The IPOPT plugin is loaded at run time and needs libcoinmumps.so.3 from the same folder. Without this
# the planner dies at the start with exit code -6 ("Plugin 'ipopt' is not found").
RUN echo /opt/avoid-mpc/thirdparty/lib > /etc/ld.so.conf.d/avoid-mpc.conf && ldconfig

# Client of the simulator's API, used only by the check of the flights.
RUN pip3 install --no-cache-dir --retries 10 msgpack-rpc-python==0.4.1

RUN useradd -m -u 1000 pilot && chown pilot:pilot /opt/avoid-mpc
COPY --chown=pilot:pilot roswrapper /opt/avoid-mpc/roswrapper
USER pilot
WORKDIR /opt/avoid-mpc/roswrapper/ros
# avoid_mpc and betaflight_ctrl need quadrotor_msgs, but avoid_mpc does not declare it: build it first.
RUN source /opt/ros/noetic/setup.bash && catkin config --extend /opt/ros/noetic \
    && catkin build --no-status -p1 -j2 quadrotor_msgs uav_utils \
    && catkin build --no-status -p1 -j2
# MPC library (section 2.4).
RUN MPLBACKEND=Agg python3 src/avoid_mpc/tools/mpc_obstacle_casadi.py \
    && test -s src/avoid_mpc/so/mpc_obstacle_v2.so

COPY --chown=pilot:pilot docker/demo /opt/demo
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
CMD ["bash", "/opt/demo/run_demo.sh"]
