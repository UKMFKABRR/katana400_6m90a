cmake_minimum_required(VERSION 3.10)
project(kni)

# KNI (Katana Native Interface) 4.3.0 by Neuronics AG, wrapped as a ROS 2 (ament_cmake) package.
# Plain C++ library: no ROS code inside, so it builds the same way it did under catkin.

find_package(ament_cmake REQUIRED)
if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
endif()
find_package(Boost REQUIRED)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
# KNI is old code; keep the build log readable.
add_compile_options(-w)

set(KNI_DIR ${CMAKE_CURRENT_SOURCE_DIR}/KNI_4.3.0)
include_directories(${KNI_DIR}/include ${Boost_INCLUDE_DIRS}
  ${KNI_DIR}/lib/kinematics/roboop/newmat
  ${KNI_DIR}/lib/kinematics/AnalyticalGuess/include)

aux_source_directory(${KNI_DIR}/src/common knicommon_SOURCES)
add_library(knicommon STATIC ${knicommon_SOURCES})

aux_source_directory(${KNI_DIR}/src/Base KNIBase_SOURCES)
add_library(KNIBase SHARED ${KNIBase_SOURCES})
target_link_libraries(KNIBase PRIVATE knicommon)

aux_source_directory(${KNI_DIR}/lib/kinematics/roboop/source roboop_SOURCES)
aux_source_directory(${KNI_DIR}/lib/kinematics/roboop/newmat roboop_SOURCES)
add_library(roboop STATIC ${roboop_SOURCES})

aux_source_directory(${KNI_DIR}/lib/kinematics Kinematics_SOURCES)
aux_source_directory(${KNI_DIR}/lib/kinematics/AnalyticalGuess/src Kinematics_SOURCES)
add_library(Kinematics SHARED ${Kinematics_SOURCES})
target_link_libraries(Kinematics PRIVATE roboop)

aux_source_directory(${KNI_DIR}/src/InvKin KNI_InvKin_SOURCES)
add_library(KNI_InvKin SHARED ${KNI_InvKin_SOURCES})
target_link_libraries(KNI_InvKin PUBLIC Kinematics)

aux_source_directory(${KNI_DIR}/src/LM KNI_LM_SOURCES)
add_library(KNI_LM SHARED ${KNI_LM_SOURCES})
target_link_libraries(KNI_LM PRIVATE knicommon PUBLIC KNIBase)

foreach(lib KNIBase Kinematics KNI_InvKin KNI_LM)
  target_include_directories(${lib} PUBLIC
    $<BUILD_INTERFACE:${KNI_DIR}/include>
    $<INSTALL_INTERFACE:include/kni>)
endforeach()

install(TARGETS KNIBase Kinematics KNI_InvKin KNI_LM
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY ${KNI_DIR}/include/ DESTINATION include/kni)

install(DIRECTORY ${KNI_DIR}/configfiles300 ${KNI_DIR}/configfiles400 ${KNI_DIR}/configfiles450
  DESTINATION share/${PROJECT_NAME}/KNI_4.3.0)

ament_export_include_directories(include/kni)
ament_export_libraries(KNIBase Kinematics KNI_InvKin KNI_LM)
ament_export_dependencies(Boost)
ament_package()
