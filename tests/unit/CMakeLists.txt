add_executable(test_unit test_unit.cpp)
target_link_libraries(test_unit PUBLIC codec-ac3)
target_compile_options(test_unit PUBLIC -g -Wall -Wextra)

add_test(NAME unit COMMAND test_unit)
