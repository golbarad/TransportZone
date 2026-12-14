cmake_minimum_required(VERSION 3.0.2)
project(polygon)
#find_package(catkin REQUIRED COMPONENTS gazebo_msgs roscpp)
find_package(gazebo REQUIRED)
catkin_package()
# Бекенд С++
#add_library(polygon_platform_guard SHARED src/platform_guard.cpp)
#target_compile_features(polygon_platform_guard PRIVATE cxx_std_14)
#target_include_directories(polygon_platform_guard PRIVATE ${catkin_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS})
#target_link_libraries(polygon_platform_guard ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})
#add_dependencies(polygon_platform_guard ${catkin_EXPORTED_TARGETS})
#install(TARGETS polygon_platform_guard LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
catkin_install_python(PROGRAMS
    scripts/start_simulation.py
    scripts/generate_world.py
    scripts/platform_controller.py
    scripts/autonomic_mission.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
# Импортируемые Python-модули
foreach(module clover_controller.py object_detector.py)
    configure_file(
        scripts/${module}
        ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_BIN_DESTINATION}/${module}
        COPYONLY
    )
    install(FILES scripts/${module}
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
    )
endforeach()
if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)  
endif()