# DBE-Radar (ICRA 2025): Capon/DBE radar point clouds and radar-inertial odometry.
#
# Holds the authors' Python pipeline (Python 3.9) and the two odometry packages
# that the README points to: christopherdoer/rio (EKF) and ethz-asl/rio (graph).
#
#   docker build -t dbe-radar:demo .
#
# Default demo: Table III from the bundled bags (4 sequences x 2 odometries x
# 2 point clouds). No download, no GPU.
#   docker run --rm dbe-radar:demo
#
# Point clouds from the raw ADC data (downloads 3 GB of ColoRadar to <data>):
#   python3 docker/fetch_data.py <data>
#   docker run --rm -v <data>:/data:ro -v <out>:/out \
#       dbe-radar:demo /demo/run_pointclouds.sh
FROM ros:noetic-ros-base-focal

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git gfortran curl ca-certificates \
        libboost-all-dev libeigen3-dev libyaml-cpp-dev \
        python3.9 python3.9-venv python3-pandas python3-scipy python3-yaml \
        python3-matplotlib \
        ros-noetic-angles ros-noetic-catkin-virtualenv ros-noetic-dynamic-reconfigure \
        ros-noetic-nodelet ros-noetic-pcl-conversions ros-noetic-pcl-ros \
        ros-noetic-ros-numpy ros-noetic-rosbag ros-noetic-tf ros-noetic-tf2-eigen \
        ros-noetic-tf2-ros ros-noetic-eigen-conversions ros-noetic-roslint \
        ros-noetic-catkin ros-noetic-std-srvs ros-noetic-nav-msgs \
    && rm -rf /var/lib/apt/lists/*

ENV WS=/opt/ws
ARG JOBS=2

# --- GTSAM, the fork and commit that gtsam_catkin (dependency of ethz-asl/rio)
# asks for. Library only: no tests, examples or wrappers.
RUN git init -q /tmp/gtsam && cd /tmp/gtsam \
    && git fetch -q --depth 1 https://github.com/rikba/gtsam.git \
        aceac22526c04ba021f010d04c912a93963ed6d5 \
    && git checkout -q FETCH_HEAD \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_WITH_TBB=OFF \
        -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
        -DGTSAM_BUILD_TIMING_ALWAYS=OFF -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
    && cmake --build build --target install -- -j"$JOBS" \
    && ldconfig && rm -rf /tmp/gtsam

# --- Odometry packages named by the README, at the commits current in May 2025
# (time of the last DBE-Radar commit); lpp at its 2024 state.
RUN mkdir -p $WS/src && cd $WS/src \
    && git clone -q https://github.com/christopherdoer/rio.git rio_ekf \
    && git -C rio_ekf checkout -q dcf0bc9 \
    && git -C rio_ekf submodule update -q --init \
    && rm -rf rio_ekf/demo_datasets rio_ekf/reve/demo_datasets \
        rio_ekf/ekf_yrio rio_ekf/x_rio rio_ekf/gnss_x_rio \
    && git clone -q https://github.com/ethz-asl/rio.git rio_graph \
    && git -C rio_graph checkout -q b2bff563ffa1223919335b33c4b5864e6b337e22 \
    && git clone -q https://github.com/ethz-asl/lpp.git \
    && git -C lpp checkout -q 390a9102595ceedcf5f48983b6a761430e33b566 \
    && git clone -q https://github.com/catkin/catkin_simple.git \
    && mv rio_ekf/rpg_trajectory_evaluation /opt/rpg_trajectory_evaluation \
    && sed -i 's/ -march=native//' rio_ekf/ekf_rio/CMakeLists.txt \
        rio_ekf/reve/radar_ego_velocity_estimator/CMakeLists.txt
COPY docker/gtsam_catkin $WS/src/gtsam_catkin
# Built in the devel space: ethz-asl/rio has no install rule for its nodelet.
RUN . /opt/ros/noetic/setup.sh && cd $WS \
    && touch src/rio_graph/CATKIN_IGNORE \
    && catkin_make_isolated -DCMAKE_BUILD_TYPE=Release \
        -DCATKIN_ENABLE_TESTING=OFF -j"$JOBS" \
    && rm src/rio_graph/CATKIN_IGNORE
# ethz-asl/rio does not declare that its library needs its generated messages,
# so a clean build can fail with "rio/Timing.h: No such file or directory".
RUN printf '\nadd_dependencies(rio rio_generate_messages_cpp)\n' \
        >> $WS/src/rio_graph/CMakeLists.txt \
    && . /opt/ros/noetic/setup.sh && cd $WS \
    && catkin_make_isolated -DCMAKE_BUILD_TYPE=Release \
        -DCATKIN_ENABLE_TESTING=OFF --pkg rio -j"$JOBS" \
    && rm -rf build_isolated

# --- Python 3.9 for the authors' pipeline (its annotations, dict[str, ...],
# do not work on the Python 3.8 of ROS Noetic). Versions from requirements.txt;
# scipy is imported by core/ but missing there.
RUN python3.9 -m venv /opt/dbe \
    && /opt/dbe/bin/pip install --no-cache-dir \
        cycler==0.11.0 fonttools==4.34.4 kiwisolver==1.4.4 matplotlib==3.5.2 \
        numpy==1.23.1 opencv-python-headless==4.6.0.66 packaging==21.3 \
        Pillow==9.2.0 pyparsing==3.0.9 python-dateutil==2.8.2 six==1.16.0 \
        tqdm==4.66.4 scipy==1.9.3

COPY . /opt/DBE-Radar
# The README says to copy the launch and config files into the RIO packages.
RUN cp /opt/DBE-Radar/config/EKF_coloradar.launch $WS/src/rio_ekf/ekf_rio/launch/ \
    && cp /opt/DBE-Radar/config/ekf_rio_coloradar.yaml $WS/src/rio_ekf/ekf_rio/config/ \
    && cp /opt/DBE-Radar/config/GRAPH_coloradar.launch $WS/src/rio_graph/launch/ \
    && cp /opt/DBE-Radar/config/graph_rio_coloradar.yaml $WS/src/rio_graph/cfg/ \
    && ln -s /opt/DBE-Radar/docker/demo /demo \
    && useradd -m -u 1001 demo && mkdir -p /out && chown demo /out

ENV OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 \
    ROSCONSOLE_STDOUT_LINE_BUFFERED=1 OUT_DIR=/out
USER demo
WORKDIR /home/demo
ENTRYPOINT ["/demo/entrypoint.sh"]
CMD ["/demo/run_demo.sh"]
