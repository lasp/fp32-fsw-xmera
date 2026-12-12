#include "mrpSteeringTestHelpers.hpp"
#include "utilities/testUtilities/rejectedInputs.hpp"
#include <gtest/gtest.h>

class MrpSteeringTest : public xmera::test::RejectsNoInputs {};

TEST_F(MrpSteeringTest, ReferenceTest) {
    testMrpSteering(Eigen::Vector3f{0.4, 0.1, -0.3},
                    1.0,
                    2.0,
                    3.0,
                    false,
                    0.4,
                    0.1,
                    1.1,
                    Eigen::Vector3f{0.1, -0.2, 0.3},
                    Eigen::Vector3f{-0.4, 0.5, -0.6},
                    Eigen::Vector3f{0.7, -0.8, 0.9},
                    Eigen::Vector3f{-1.0, 1.1, -1.2},
                    std::vector<float>{1.9, -2.0, 2.1, -2.2},
                    std::vector<bool>{false, true, false, false},
                    std::vector<float>{2.7, -2.8, 2.9, -3.0},
                    std::vector<float>{0.4, 0.1, -0.3, 1.2, 0.4, 0.1, -0.3, 1.2, 0.4, 0.1, -0.3, 1.2},
                    std::vector<float>{10.0, 0.5, -0.3, 0.5, 8.0, 0.2, -0.3, 0.2, 9.0},
                    false,
                    0.1);
}

TEST_F(MrpSteeringTest, ReferenceTestWithWheels) {
    testMrpSteering(Eigen::Vector3f{0.4, 0.1, -0.3},
                    1.0,
                    2.0,
                    3.0,
                    false,
                    0.4,
                    0.1,
                    1.1,
                    Eigen::Vector3f{0.1, -0.2, 0.3},
                    Eigen::Vector3f{-0.4, 0.5, -0.6},
                    Eigen::Vector3f{0.7, -0.8, 0.9},
                    Eigen::Vector3f{-1.0, 1.1, -1.2},
                    std::vector<float>{1.9, -2.0, 2.1, -2.2},
                    std::vector<bool>{false, true, false, false},
                    std::vector<float>{2.7, -2.8, 2.9, -3.0},
                    std::vector<float>{0.4, 0.1, -0.3, 1.2, 0.4, 0.1, -0.3, 1.2, 0.4, 0.1, -0.3, 1.2},
                    std::vector<float>{10.0, 0.5, -0.3, 0.5, 8.0, 0.2, -0.3, 0.2, 9.0},
                    true,
                    0.1);
}

TEST_F(MrpSteeringTest, SetupTest) { testMrpSteeringSetup(); }
