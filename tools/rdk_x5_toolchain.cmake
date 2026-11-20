set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

set(RDK_X5_TOOLCHAIN_ROOT "/opt/arm-gnu-toolchain-11.3.rel1-x86_64-aarch64-none-linux-gnu")
set(CMAKE_SYSROOT "/opt/rdk_sysroot")

set(CMAKE_C_COMPILER "${RDK_X5_TOOLCHAIN_ROOT}/bin/aarch64-none-linux-gnu-gcc")
set(CMAKE_CXX_COMPILER "${RDK_X5_TOOLCHAIN_ROOT}/bin/aarch64-none-linux-gnu-g++")
set(CMAKE_ASM_COMPILER "${RDK_X5_TOOLCHAIN_ROOT}/bin/aarch64-none-linux-gnu-gcc")
set(CMAKE_AR "${RDK_X5_TOOLCHAIN_ROOT}/bin/aarch64-none-linux-gnu-ar")
set(CMAKE_RANLIB "${RDK_X5_TOOLCHAIN_ROOT}/bin/aarch64-none-linux-gnu-ranlib")
set(CMAKE_STRIP "${RDK_X5_TOOLCHAIN_ROOT}/bin/aarch64-none-linux-gnu-strip")
set(CMAKE_C_FLAGS_INIT "-I${CMAKE_SYSROOT}/usr/include/aarch64-linux-gnu")
set(CMAKE_CXX_FLAGS_INIT "-I${CMAKE_SYSROOT}/usr/include/aarch64-linux-gnu")
set(CMAKE_EXE_LINKER_FLAGS_INIT
    "-L${CMAKE_SYSROOT}/lib/aarch64-linux-gnu -L${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu -Wl,-rpath-link,${CMAKE_SYSROOT}/opt/ros/humble/lib")
set(CMAKE_SHARED_LINKER_FLAGS_INIT
    "-L${CMAKE_SYSROOT}/lib/aarch64-linux-gnu -L${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu -Wl,-rpath-link,${CMAKE_SYSROOT}/opt/ros/humble/lib")

set(CMAKE_FIND_ROOT_PATH
    "/opt/rdk_sysroot"
    "/opt/ros/humble"
    "/home/sunrise/max_robot/ros_ws/install_mid70")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
