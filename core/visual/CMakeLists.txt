add_library(sailvis STATIC
    src/cloth.cpp
    src/sail_mesh.cpp
    src/telltale.cpp
)
add_library(sail::vis ALIAS sailvis)
target_include_directories(sailvis PUBLIC include)
target_link_libraries(sailvis PUBLIC sailcore)
target_compile_features(sailvis PUBLIC cxx_std_20)
set_target_properties(sailvis PROPERTIES POSITION_INDEPENDENT_CODE ON)
sail_enable_warnings(sailvis)
sail_optimise_debug(sailvis)

if(SAIL_BUILD_TESTS)
    add_executable(sailvis_tests
        ${CMAKE_CURRENT_SOURCE_DIR}/../tests/test_main.cpp
        tests/test_cloth.cpp
        tests/test_sail_mesh.cpp
        tests/test_telltale.cpp
    )
    target_link_libraries(sailvis_tests PRIVATE sailvis doctest::doctest)
    target_compile_definitions(sailvis_tests PRIVATE SAIL_TEST_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
    sail_enable_warnings(sailvis_tests)
    sail_optimise_debug(sailvis_tests)
    doctest_discover_tests(sailvis_tests TEST_PREFIX "sailvis.")
endif()
