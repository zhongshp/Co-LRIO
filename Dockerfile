# CoLRIO (ICRA 2024): LiDAR-ranging-inertial centralized state estimation for robot swarms.
# ROS 2 Foxy + GTSAM 4.2a8, as in the README. Headless demo on the authors' S3E dataset.
#
# Build:   docker build -t osrr/zhongshp__co-lrio:demo .
#
# Demo (downloads S3E_Playground_3, S3Ev2, 1.8 GB, into the mounted dir on first run; plays it
# through 3x co_lrio_lidar_odometry + co_lrio_concentrated_mapping, no RViz; saves the TUM
# trajectories with the /save_files service; ATE per robot with evo against the GNSS ground truth):
#          docker run --rm --cpus=3 -e ROS_DOMAIN_ID=37 -v <data>:/data osrr/zhongshp__co-lrio:demo
#
# Paper sequence (S3Ev1 Playground_2, 6.7 GB, Table II: CoLRIO 0.63 m, front end 0.48 m; at rate 0.5 on
# 3 CPUs one robot can fall behind and diverge, so play it at 0.25):
#          docker run --rm --cpus=3 -e ROS_DOMAIN_ID=37 -v <data>:/data osrr/zhongshp__co-lrio:demo \
#              /colcon_ws/src/Co-LRIO/docker/run_demo.sh S3E_Playground_2 0.25
#
# Arguments of run_demo.sh: [SEQ] [RATE] [MAX_ATE]; results go to <data>/results/<SEQ>/.
# With a display, the original launch file (with RViz) is `ros2 launch co_lrio run.launch.py`;
# the S3E topics must then be fed with docker/s3e_player.py (Foxy's ros2 bag has no --clock).

FROM osrf/ros:foxy-desktop

ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3

# xacro: runtime dependency of run.launch.py not listed in package.xml/README
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-foxy-xacro wget python3-pip \
    && rm -rf /var/lib/apt/lists/*

# evo for ATE (Python 3.8); evo 1.26 imports rosbags.serde.serdes, gone in rosbags>=0.9.17
RUN pip3 install --no-cache-dir "evo==1.26.0" "rosbags==0.9.16"

# GTSAM 4.2a8 (README); only the libraries
RUN git clone --depth 1 --branch 4.2a8 https://github.com/borglab/gtsam.git /tmp/gtsam \
    && cmake -S /tmp/gtsam -B /tmp/gtsam/build -DCMAKE_BUILD_TYPE=Release \
         -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_UNSTABLE=ON \
    && make -C /tmp/gtsam/build -j3 install \
    && rm -rf /tmp/gtsam && ldconfig

COPY . /colcon_ws/src/Co-LRIO
SHELL ["/bin/bash", "-c"]
RUN cd /colcon_ws && source /opt/ros/foxy/setup.bash \
    && colcon build --parallel-workers 3 --cmake-args -DCMAKE_BUILD_TYPE=Release

RUN echo "source /colcon_ws/install/setup.bash" >> /root/.bashrc
WORKDIR /colcon_ws
CMD ["/colcon_ws/src/Co-LRIO/docker/run_demo.sh"]
