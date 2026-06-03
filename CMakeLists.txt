cmake_minimum_required(VERSION 3.10)
project(facri_sdk)

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 设置默认构建类型为 Debug
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(CMAKE_CXX_FLAGS_DEBUG "-g -O0 -Wall")
else()
    set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")
endif()


# # 设置编译选项
# set(CMAKE_CXX_FLAGS_DEBUG "-g -O0 -Wall")
# set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-g -O2 -Wall")
# set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")
# set(CMAKE_CXX_FLAGS_MINSIZEREL "-Os -Wall")

# 设置输出目录
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

# 查找线程库

# 包含头文件目录
include_directories(
    ${CMAKE_SOURCE_DIR}/yaml-cpp/include
)

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)


add_subdirectory(${CMAKE_SOURCE_DIR}/yaml-cpp)


set(SDK_SRC_FILES 
src/RobotCANDevice.cpp
src/DAMIAO/DAMIAO_socketcan.cpp
src/DAMIAO/DAMIAO_protocol.cpp
src/EHA/EHA_protocol.cpp
src/EMA/EMA_protocol.cpp
src/SEENPIN/SEENPIN_protocol.cpp
src/SEMotor/SEMotor.cpp
src/socketCAN/socketcanunblk.cpp
src/socketCAN/socketcanblk.cpp
src/TAIHU/TAIHU_control.cpp
src/BMS/BMS_protocol.cpp
src/LOG/log.cpp
src/KinematicDecouple/hip.cpp
src/KinematicDecouple/knee.cpp
src/KinematicDecouple/waist.cpp
src/KinematicDecouple/ankle.cpp
)



add_library(facri_sdk STATIC ${SDK_SRC_FILES})
set_target_properties(facri_sdk PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(facri_sdk PUBLIC yaml-cpp)


# 添加可执行文件Robot_Joint
add_executable(RoboJoint_can_test
    src/main.cpp
)


find_package(Eigen3 REQUIRED)
# 链接所有库到可执行文件，包括线程库
target_link_libraries(RoboJoint_can_test
    facri_sdk
    yaml-cpp
    Eigen3::Eigen
)

# 添加可执行文件Robot_Joint
add_executable(get_eha_canid
    scripts/get_eha_canid.cpp
)


target_link_libraries(get_eha_canid
    facri_sdk
    yaml-cpp
)

# 添加可执行文件Robot_Joint
add_executable(get_dof_offset
    scripts/get_dof_offset.cpp
)
target_link_libraries(get_dof_offset
    facri_sdk
    yaml-cpp
)

# 添加可执行文件Robot_Joint
add_executable(test_semotor
    scripts/test_semotor.cpp
)

target_link_libraries(test_semotor
    facri_sdk
    yaml-cpp
)

add_executable(test_decouple
    scripts/test_decouple.cpp
)

target_link_libraries(test_decouple
    facri_sdk
    yaml-cpp
)

add_executable(test_taihu
    scripts/test_taihu.cpp
)

target_link_libraries(test_taihu
    facri_sdk
    yaml-cpp
)


add_executable(seenpin_change_id
    scripts/change_seenpin_id.cpp
)

target_link_libraries(seenpin_change_id
    facri_sdk
    yaml-cpp
)

add_executable(test_bms
    scripts/test_bms.cpp
)

target_link_libraries(test_bms
    facri_sdk
    yaml-cpp
)
# 安装目标
install(TARGETS RoboJoint_can_test get_eha_canid facri_sdk test_decouple test_taihu test_bms
RUNTIME DESTINATION ${CMAKE_INSTALL_PREFIX}/bin
LIBRARY DESTINATION ${CMAKE_INSTALL_PREFIX}/lib
)
