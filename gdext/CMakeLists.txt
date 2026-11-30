file(STRINGS ${PROJECT_SOURCE_DIR}/tools/godot.lock _sail_api_line REGEX "^GODOT_CPP_API_VERSION=")
string(REGEX REPLACE "^GODOT_CPP_API_VERSION=" "" _sail_api_version "${_sail_api_line}")
set(GODOTCPP_API_VERSION "${_sail_api_version}" CACHE STRING "Godot API version targeted by godot-cpp")
set(GODOTCPP_SYSTEM_HEADERS ON CACHE BOOL "Expose godot-cpp headers as SYSTEM")

add_subdirectory(${PROJECT_SOURCE_DIR}/extern/godot-cpp ${CMAKE_BINARY_DIR}/extern/godot-cpp)

add_library(sailgd SHARED
    src/register_types.cpp
    src/ocean_gpu.cpp
    src/sail_boat.cpp
    src/sail_cloth.cpp
    src/sail_sim.cpp
)
target_link_libraries(sailgd PRIVATE sail::core sail::vis godot::cpp)
target_compile_features(sailgd PRIVATE cxx_std_20)
sail_enable_warnings(sailgd)
sail_optimise_debug(sailgd)

get_target_property(_sail_godotcpp_suffix godot-cpp GODOTCPP_SUFFIX)
set_target_properties(sailgd PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    PREFIX "lib"
    OUTPUT_NAME "sailgd${_sail_godotcpp_suffix}"
    SUFFIX ".so"
    LIBRARY_OUTPUT_DIRECTORY "$<1:${PROJECT_SOURCE_DIR}/game/bin>"
)

# SailBoat reads the dossiers, and the terrain builder the scenes, from res://data/..., which these
# links make the repo's data/. They are links rather than copies so edited data is seen without a
# rebuild; game/data/.gdignore keeps the editor from importing the CSV, OBJ and PNG files as
# resources.
foreach(_sail_data_dir boats sails foils hull scenes wind)
    file(CREATE_LINK ../../data/${_sail_data_dir}
         ${PROJECT_SOURCE_DIR}/game/data/${_sail_data_dir} SYMBOLIC)
endforeach()

# A fresh clone has no game/.godot cache, so the extension class and the class_name globals are
# unregistered until Godot has imported the project once.
if(EXISTS ${PROJECT_SOURCE_DIR}/tools/godot/godot)
    add_custom_command(TARGET sailgd POST_BUILD
        COMMAND ${PROJECT_SOURCE_DIR}/tools/import_game.sh
        COMMENT "Importing the Godot project"
        VERBATIM)
else()
    message(STATUS "tools/godot/godot not found: run tools/import_game.sh after tools/bootstrap.sh")
endif()
