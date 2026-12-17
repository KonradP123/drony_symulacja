# Crazyflie SITL and arena client for students: one image for both. No GPU needed.
FROM ros:jazzy-ros-base-noble

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends curl gnupg lsb-release \
  && curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
      -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
  && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
      > /etc/apt/sources.list.d/gazebo-stable.list \
  && apt-get update && apt-get install -y --no-install-recommends \
      gz-harmonic python3-gz-transport13 python3-gz-msgs10 \
      ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-tf-transformations ros-jazzy-tf2-ros-py \
      ros-jazzy-rosbag2-storage-mcap libeigen3-dev \
      python3-pip python3-jinja2 python3-numpy python3-scipy python3-sympy python3-matplotlib python3-pytest \
      python-is-python3 cppzmq-dev patch git libusb-1.0-0 libgl1-mesa-dri \
  && rm -rf /var/lib/apt/lists/*

# cflib at the commit of the lab's image; --no-deps keeps the system's numpy and scipy
RUN pip install --break-system-packages --no-cache-dir libusb-package pyusb packaging transforms3d \
  && pip install --break-system-packages --no-cache-dir --no-deps \
      git+https://github.com/bitcraze/crazyflie-lib-python.git@3c1cb0d

# CrazySim (firmware for the PC + Gazebo plugin) at the lab SITL's commit, with the lab SITL's fixes:
# - stabilizerTask passes a uint32_t to vTaskDelayUntil(TickType_t *), 64 bits here: it never sleeps
# - manual setpoints (type 11) of the lab's firmware
ARG CRAZYSIM_COMMIT=3ec8b55da4bff887da542a9f314da825460e65be
COPY docker/patches /tmp/patches
RUN git clone https://github.com/gtfactslab/CrazySim.git /opt/CrazySim && cd /opt/CrazySim \
  && git checkout ${CRAZYSIM_COMMIT} && git submodule update --init --recursive crazyflie-firmware \
  && cd crazyflie-firmware \
  && sed -i 's/^  uint32_t lastWakeTime;$/  TickType_t lastWakeTime;/' src/modules/src/stabilizer.c \
  && grep -q '^  TickType_t lastWakeTime;$' src/modules/src/stabilizer.c \
  && patch -p1 < /tmp/patches/crazysim_manual_setpoint.patch \
  && python3 /tmp/patches/crazysim_plugin_cpu.py \
      tools/crazyflie-simulation/simulator_files/gazebo/plugins/CrazySim/crazysim_plugin.cpp \
  && mkdir -p sitl_make/build && cd sitl_make/build && cmake .. && make all -j"$(nproc)" \
  && cd /opt/CrazySim/crazyflie-firmware \
  && mkdir -p /opt/crazysim && cp sitl_make/build/cf2 sitl_make/build/build_crazysim_gz/libgz_crazysim_plugin.so /opt/crazysim/ \
  && cp -r tools/crazyflie-simulation/meshes /opt/crazysim/ \
  && rm -rf /opt/CrazySim

# The lab's nodes (vendored) and ours
COPY vendor /opt/cf_lab_ws/src/vendor
RUN bash -c 'source /opt/ros/jazzy/setup.bash && cd /opt/cf_lab_ws \
  && mkdir -p src/vendor/cf_autonomy/worlds \
  && colcon build --merge-install --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release'
COPY sim /opt/cf_lab/sim
COPY cf_lab /opt/cf_lab_ws/src/cf_lab
RUN bash -c 'source /opt/ros/jazzy/setup.bash && source /opt/cf_lab_ws/install/setup.bash \
  && cd /opt/cf_lab_ws && colcon build --merge-install --packages-select cf_lab'

COPY docker/entrypoint.sh /entrypoint.sh
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp HOME=/tmp/home PYTHONUNBUFFERED=1
WORKDIR /lab
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
