add_executable(test_regionsOfInterestSelect
  ../regionsOfInterestSelectAlgorithm.cpp
  test_regionsOfInterestSelect.cpp
)

target_include_directories(test_regionsOfInterestSelect PRIVATE "../..")
target_include_directories(test_regionsOfInterestSelect PRIVATE "..")
target_include_directories(test_regionsOfInterestSelect PRIVATE "${CMAKE_SOURCE_DIR}")

target_link_libraries(test_regionsOfInterestSelect PRIVATE
    Eigen3::Eigen
    GTest::gtest_main
    Xmera::MissionParameters
  )

gtest_discover_tests(test_regionsOfInterestSelect)

if(XMERA_ENABLE_FUZZTESTS)
  fuzztest_setup_fuzzing_flags()

  add_executable(test_regionsOfInterestSelect_fuzz
    ../regionsOfInterestSelectAlgorithm.cpp
    test_regionsOfInterestSelect_fuzz.cpp
  )

  target_include_directories(test_regionsOfInterestSelect_fuzz PRIVATE "../..")
  target_include_directories(test_regionsOfInterestSelect_fuzz PRIVATE "..")
  target_include_directories(test_regionsOfInterestSelect_fuzz PRIVATE "${CMAKE_SOURCE_DIR}")

  target_link_libraries(test_regionsOfInterestSelect_fuzz PRIVATE
    Eigen3::Eigen
    fuzztest::fuzztest
    fuzztest::fuzztest_gtest_main
    Xmera::MissionParameters
  )

  # Refer to the note in centerOfBrightness/tests/CMakeLists.txt.
  if(FUZZTEST_FUZZING_MODE)
    target_compile_options(test_regionsOfInterestSelect_fuzz PRIVATE
      -fsanitize=undefined -fno-sanitize=vptr -fno-sanitize-recover=undefined
    )
    set_source_files_properties(test_regionsOfInterestSelect_fuzz.cpp PROPERTIES COMPILE_OPTIONS
      "-fno-sanitize=undefined"
    )
    target_link_options(test_regionsOfInterestSelect_fuzz PRIVATE -fsanitize=undefined)
  endif()

  gtest_discover_tests(test_regionsOfInterestSelect_fuzz
    TEST_LIST roiFuzzTests
  )
  xmera_label_discovered_tests(test_regionsOfInterestSelect_fuzz roiFuzzTests fuzz fuzz-smoke)
endif()
