add_executable(test_attRefCorrection
  ../attRefCorrectionAlgorithm.cpp
  attRefCorrectionTestHelpers.hpp
  test_attRefCorrection.cpp
)

target_include_directories(test_attRefCorrection PRIVATE "..")
target_include_directories(test_attRefCorrection PRIVATE "${CMAKE_SOURCE_DIR}")

target_link_libraries(test_attRefCorrection PRIVATE
    Eigen3::Eigen
    GTest::gtest_main
  )

gtest_discover_tests(test_attRefCorrection)

if(XMERA_ENABLE_FUZZTESTS)
  fuzztest_setup_fuzzing_flags()

  add_executable(test_attRefCorrection_fuzz
    ../attRefCorrectionAlgorithm.cpp
    attRefCorrectionTestHelpers.hpp
    test_attRefCorrection_fuzz.cpp
  )

  target_include_directories(test_attRefCorrection_fuzz PRIVATE "..")
  target_include_directories(test_attRefCorrection_fuzz PRIVATE "${CMAKE_SOURCE_DIR}")

  target_link_libraries(test_attRefCorrection_fuzz PRIVATE
    Eigen3::Eigen
    fuzztest::fuzztest
    fuzztest::fuzztest_gtest_main
  )

  gtest_discover_tests(test_attRefCorrection_fuzz
    PROPERTIES
      LABELS "fuzz\;fuzz-smoke"
  )
endif()
