# Resolve closed dependencies in a source-stripped 5W release even when Catkin
# explicitly extends only ROS. Full-source and composed 4Pro builds keep their
# own dependency selection. Do not mutate the user's Catkin profile.
get_filename_component(KUAVO_RELEASE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
if(NOT EXISTS "${KUAVO_RELEASE_ROOT}/src/humanoid-control/humanoid_interface/package.xml"
   AND EXISTS "${KUAVO_RELEASE_ROOT}/installed/setup.bash")
    if(NOT DEFINED CMAKE_PREFIX_PATH)
        string(REPLACE ":" ";" CMAKE_PREFIX_PATH "$ENV{CMAKE_PREFIX_PATH}")
    endif()
    list(APPEND CMAKE_PREFIX_PATH "${KUAVO_RELEASE_ROOT}/installed")
endif()
