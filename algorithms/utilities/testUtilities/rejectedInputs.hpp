#ifndef XMERA_REJECTED_INPUTS_HPP
#define XMERA_REJECTED_INPUTS_HPP

#include <gtest/gtest.h>

namespace xmera::test {

/// Number of test cases whose inputs a helper rejected since the last reset.
inline int& rejectedInputCount() {
    static int count = 0;
    return count;
}

/// Record that a helper rejected its inputs and did no checks.
inline void noteRejectedInput() { ++rejectedInputCount(); }

/// Test fixture for tests with fixed inputs.
///
/// A helper that a fuzz test shares must skip the inputs that it cannot use. A fixed input that a helper
/// skips is an error in the test. This fixture makes the test fail when a helper skips its inputs.
class RejectsNoInputs : public ::testing::Test {
   protected:
    void SetUp() override { rejectedInputCount() = 0; }

    void TearDown() override {
        EXPECT_EQ(rejectedInputCount(), 0) << "A helper rejected the test inputs and did no checks";
    }
};

}  // namespace xmera::test

#endif  // XMERA_REJECTED_INPUTS_HPP
