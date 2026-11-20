#!/usr/bin/env bash
set -euo pipefail

for runtime_file in crt1.o crti.o crtn.o libc.so libm.so libdl.so libpthread.so librt.so libresolv.so ld-linux-aarch64.so.1; do
  source_file="/tmp/rdk_sysroot/lib/aarch64-linux-gnu/${runtime_file}"
  target_file="/tmp/rdk_sysroot/lib/${runtime_file}"
  if [ -e "${source_file}" ] && [ ! -e "${target_file}" ] && [ ! -L "${target_file}" ]; then
    ln -s "aarch64-linux-gnu/${runtime_file}" "${target_file}"
  fi
done
for cxx_file in libstdc++.so libgcc_s.so; do
  source_file="/tmp/rdk_sysroot/usr/lib/aarch64-linux-gnu/${cxx_file}.6"
  target_file="/tmp/rdk_sysroot/usr/lib/aarch64-linux-gnu/${cxx_file}"
  if [ -e "${source_file}" ] && [ ! -e "${target_file}" ] && [ ! -L "${target_file}" ]; then
    ln -s "${cxx_file}.6" "${target_file}"
  fi
done

docker run --rm --network host \
  -v /usr/local/bin/cmake:/usr/local/bin/cmake:ro \
  -v /usr/local/share/cmake-3.26:/usr/local/share/cmake-3.26:ro \
  -v /usr/bin/colcon:/usr/bin/colcon:ro \
  -v /usr/lib/python3/dist-packages:/host_python_dist:ro \
  -v /usr/lib/python3/dist-packages/catkin_pkg:/usr/lib/python3/dist-packages/catkin_pkg:ro \
  -v /tmp/rdk_sysroot/usr/include:/usr/include:ro \
  -v /tmp/rdk_sysroot/usr/lib/aarch64-linux-gnu:/usr/lib/aarch64-linux-gnu:ro \
  -v /tmp/rdk_sysroot:/opt/rdk_sysroot:ro \
  -v /tmp/rdk_sysroot/opt/ros/humble:/opt/ros/humble:ro \
  -v /tmp/rdk_sysroot/home/sunrise/max_robot/ros_ws/install_mid70:/home/sunrise/max_robot/ros_ws/install_mid70:ro \
  -v "${PWD}:/workspace/robot:ro" \
  -v /tmp/rdk_cross_build8:/workspace/build \
  -v /tmp/rdk_cross_install8:/workspace/install_cross \
  -w /workspace/robot/ros_ws \
  openexplorer/ai_toolchain_ubuntu_20_x5_cpu:v1.2.8-py310 \
  bash -lc 'set -e
source /opt/ros/humble/setup.bash
source /home/sunrise/max_robot/ros_ws/install_mid70/setup.bash
export PYTHONPATH=/host_python_dist:${PYTHONPATH:-}
export LIBRARY_PATH=/opt/rdk_sysroot/lib/aarch64-linux-gnu:/opt/rdk_sysroot/usr/lib/aarch64-linux-gnu:${LIBRARY_PATH:-}
colcon --log-base /workspace/build/log build --merge-install \
  --build-base /workspace/build \
  --install-base /workspace/install_cross \
  --packages-select robot_nav \
  --cmake-args \
    -DCMAKE_TOOLCHAIN_FILE=/workspace/robot/tools/rdk_x5_toolchain.cmake \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=OFF \
    -DBUILD_PCD_TOOLS=OFF \
    -DCMAKE_PREFIX_PATH="/opt/ros/humble;/home/sunrise/max_robot/ros_ws/install_mid70" \
    -DOPENSSL_ROOT_DIR=/opt/rdk_sysroot \
    -DOPENSSL_INCLUDE_DIR=/opt/rdk_sysroot/usr/include \
    -DOPENSSL_SSL_LIBRARY=/opt/rdk_sysroot/usr/lib/aarch64-linux-gnu/libssl.so \
    -DOPENSSL_CRYPTO_LIBRARY=/opt/rdk_sysroot/usr/lib/aarch64-linux-gnu/libcrypto.so \
    -Dspdlog_DIR=/opt/rdk_sysroot/usr/lib/aarch64-linux-gnu/cmake/spdlog \
    -Dfmt_DIR=/opt/rdk_sysroot/usr/lib/aarch64-linux-gnu/cmake/fmt \
    -Dconsole_bridge_DIR=/opt/rdk_sysroot/usr/lib/aarch64-linux-gnu/console_bridge/cmake \
    -DEigen3_DIR=/opt/rdk_sysroot/usr/share/eigen3/cmake \
    -DPCL_DIR=/opt/rdk_sysroot/usr/lib/aarch64-linux-gnu/cmake/pcl \
    -DBoost_DIR=/opt/rdk_sysroot/usr/lib/aarch64-linux-gnu/cmake/Boost-1.74.0 \
    -DFLANN_INCLUDE_DIR=/opt/rdk_sysroot/usr/include \
    -DFLANN_LIBRARY_SHARED=/opt/rdk_sysroot/usr/lib/aarch64-linux-gnu/libflann.so \
    -DTBB_DIR=/opt/rdk_sysroot/usr/lib/aarch64-linux-gnu/cmake/TBB \
  --event-handlers console_direct+'
