set(SRC
  controller_bug1.hpp
  controller_bug1.cpp
  controller_bug2.hpp
  controller_bug2.cpp
  # Add other controller source files here
)

add_library(ex3_controllers MODULE ${SRC})

target_link_libraries(ex3_controllers
  PUBLIC
    argos3core_${ARGOS_BUILD_FOR}
    argos3plugin_${ARGOS_BUILD_FOR}_pipuck
    argos3plugin_${ARGOS_BUILD_FOR}_genericrobot
)

target_include_directories(ex3_controllers
  PUBLIC
    ${ARGOS_INCLUDE_DIRS}
    # beacons.hpp
    ${CMAKE_SOURCE_DIR}/sensors
)

set_target_properties(ex3_controllers PROPERTIES
  OUTPUT_NAME ex3_controllers
)
