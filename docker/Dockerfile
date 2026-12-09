# Papoulis–Gerchberg stereo–LiDAR füzyon hattı: kayıtlı veriden LU → PG → RTAB-Map
#
# Temel imaj bu makinede hazır: ZED SDK 5.5 + CUDA 13.0 + ROS 2 Humble + zed-ros2-wrapper v5.5.0
# (derlenmiş hali /ws altında). ZED SDK yalnızca .svo2 kaydını okuyup stereo derinliği
# hesaplamak için gerekiyor; kamera bağlı olması gerekmiyor.
ARG BASE_IMAGE=zed-ros2:5.5-humble
FROM ${BASE_IMAGE}

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-rtabmap-ros \
        ros-humble-robot-localization \
        ros-humble-velodyne-pointcloud \
        ros-humble-velodyne-msgs \
        ros-humble-tf-transformations \
        ros-humble-rosbag2-storage-mcap \
        ros-humble-message-filters \
        ros-humble-cv-bridge \
        ros-humble-sensor-msgs-py \
        ros-humble-nmea-msgs \
        python3-pip python3-opencv libeigen3-dev \
        tmux tmuxp \
    && rm -rf /var/lib/apt/lists/*

# ROS Humble'ın cv_bridge'i NumPy 1.x ile derlenmiş; NumPy 2 ile çöküyor. Temel imajdaki pip
# opencv-python 5.0 NumPy 2 istediği için kaldırılıyor (sistem python3-opencv 4.5 kullanılıyor).
# CuPy 13.6 (CUDA 13) RTX 5090 (sm_120) üzerinde NumPy 1.26 ile test edildi.
RUN pip3 uninstall -y opencv-python || true \
    && pip3 install --no-cache-dir "numpy==1.26.4" "cupy-cuda13x==13.6.0"

# tf_transformations (sfitc/lu.py kullanıyor) apt'teki transforms3d 0.3.1 ile NumPy 1.24+'da açılmıyor
# (np.float kaldırıldı). 0.4 sürümü NumPy 1.26 ile çalışıyor.
RUN pip3 install --no-cache-dir "transforms3d==0.4.2"

# Yardımcı araçlar ayrı bir sanal ortamda (/opt/arac), ROS'un NumPy 1.26'sına dokunmasınlar diye:
#   rosbags: ROS 1 bag'lerini ROS 2'ye çevirir (CitrusFarm ROS 1 formatında yayınlanıyor)
#   evo:     kestirilen yörüngeyi referansla karşılaştırır (APE)
RUN apt-get update && apt-get install -y --no-install-recommends python3-venv \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m venv /opt/arac \
    && /opt/arac/bin/pip install --no-cache-dir "rosbags==0.11.2" "evo==1.36.4"

# Container host kullanıcısıyla (root olmadan) çalışıyor. ZED SDK'nın ayar/kaynak klasörüne
# yazabilmesi ve temel imajda root'a özel kurulmuş pip paketlerinin okunabilmesi için izin veriliyor.
RUN chmod -R a+rwX /usr/local/zed \
    && chmod -R a+rX /usr/local/lib/python3.10/dist-packages /ws

RUN echo 'source /opt/ros/humble/setup.bash' > /etc/profile.d/sfitc.sh \
    && echo 'source /ws/install/local_setup.bash' >> /etc/profile.d/sfitc.sh \
    && echo '[ -f /app/ros_ws/install/local_setup.bash ] && source /app/ros_ws/install/local_setup.bash' >> /etc/profile.d/sfitc.sh \
    && echo 'source /etc/profile.d/sfitc.sh' >> /etc/bash.bashrc

ENV HOME=/tmp/home
WORKDIR /app
