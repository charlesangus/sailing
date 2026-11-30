add_library(sailvis STATIC
    src/cloth.cpp
)
add_library(sail::vis ALIAS sailvis)
target_include_directories(sailvis PUBLIC include)
target_compile_features(sailvis PUBLIC cxx_std_20)
set_target_properties(sailvis PROPERTIES POSITION_INDEPENDENT_CODE ON)
sail_enable_warnings(sailvis)
sail_optimise_debug(sailvis)

if(SAIL_BUILD_TESTS)
    add_executable(sailvis_tests
        ${CMAKE_CURRENT_SOURCE_DIR}/../tests/test_main.cpp
        tests/test_cloth.cpp
    )
    target_link_libraries(sailvis_tests PRIVATE sailvis doctest::doctest)
    sail_enable_warnings(sailvis_tests)
    sail_optimise_debug(sailvis_tests)
    doctest_discover_tests(sailvis_tests TEST_PREFIX "sailvis.")
endif()
