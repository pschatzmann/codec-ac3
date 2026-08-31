add_executable(test_decode_sample test_decode_sample.cpp)
target_link_libraries(test_decode_sample PUBLIC codec-ac3)
target_include_directories(test_decode_sample PUBLIC ${CMAKE_SOURCE_DIR}/tests/common)
target_compile_options(test_decode_sample PUBLIC -g -O2 -Wall -Wextra)
target_compile_definitions(test_decode_sample PUBLIC
  AC3_SAMPLE_PATH="${CMAKE_SOURCE_DIR}/samples/sample-1.ac3"
  AC3_TMP_DIR="${CMAKE_CURRENT_BINARY_DIR}"
)

add_test(NAME decode-sample COMMAND test_decode_sample)
