# LVIO deneyleri: ROS 1 Noetic, LVI-SAM (shanpenghui/LVI_SAM_fixed) ve FAST-LIVO2 (hku-mars) için.
# Kaynaklar imaja girmez: lvio_ws container'a bağlanır ve içeride catkin ile derlenir.
FROM ros:noetic-perception
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git wget unzip python3-pip python3-catkin-tools \
      libceres-dev libboost-all-dev libtbb-dev libgoogle-glog-dev libeigen3-dev \
      ros-noetic-pcl-ros ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-tf \
      ros-noetic-robot-state-publisher ros-noetic-xacro ros-noetic-rosbag \
    && rm -rf /var/lib/apt/lists/*
# GTSAM 4.0.x: borglab'ın resmi PPA'sı (4.0.3). Kaynaktan 4.0.2 Ubuntu 20.04'ün Boost CMake yapılandırmasıyla kurulmuyor
# ("debug" argument must be followed by a library).
RUN apt-get update && apt-get install -y --no-install-recommends software-properties-common gnupg \
    && add-apt-repository -y ppa:borglab/gtsam-release-4.0 && apt-get update \
    && apt-get install -y --no-install-recommends libgtsam-dev libgtsam-unstable-dev \
    && rm -rf /var/lib/apt/lists/*
# Sophus, FAST-LIVO2 README'sindeki commit (a621ff, şablonsuz)
RUN cd /tmp && git clone -q https://github.com/strasdat/Sophus.git && cd Sophus && git checkout -q a621ff \
    && sed -i 's/unit_complex_.real() = 1.;/unit_complex_.real(1.);/; s/unit_complex_.imag() = 0.;/unit_complex_.imag(0.);/' sophus/so2.cpp \
    && mkdir build && cd build && cmake -DCMAKE_BUILD_TYPE=Release .. && make -j16 install && cd /tmp && rm -rf Sophus && ldconfig
# Sophus a621ff kurulumda CMake yapılandırması bırakmıyor (yalnız derleme klasörüne export eder): küçük bir tane
RUN mkdir -p /usr/local/lib/cmake/Sophus && printf 'set(Sophus_INCLUDE_DIRS /usr/local/include)\nset(Sophus_INCLUDE_DIR /usr/local/include)\nset(Sophus_LIBRARIES /usr/local/lib/libSophus.so)\nset(Sophus_FOUND TRUE)\n' > /usr/local/lib/cmake/Sophus/SophusConfig.cmake
RUN pip3 install --no-cache-dir rosbags==0.9.23 numpy scipy
ENV ROS_MASTER_URI=http://localhost:11411
WORKDIR /lvio
