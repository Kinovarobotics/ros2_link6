cmake_minimum_required(VERSION 3.8)
project(link6_isaac_sim)

# Isaac Sim is only needed at run time: do not look for it here, so that the package builds without it
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(
        DIRECTORY launch
        DESTINATION share/${PROJECT_NAME}
)

install(
        PROGRAMS
                scripts/run_isaac_sim.py
                scripts/wait_for_clock.py
        DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_link6_isaac_sim test)
endif()

ament_package()
