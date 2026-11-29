#include <gtest/gtest.h>

#include "unitree_joint_control_tool.h"

template<typename T>
void checkLimits()
{
    // Lower/upper saturation, exact boundaries, in-range values, and a
    // one-sided joint range. Check both the reference and the return value.
    const T cases[][4] = {
        {T(-2), T(-1), T(1), T(-1)},
        {T(2), T(-1), T(1), T(1)},
        {T(-1), T(-1), T(1), T(-1)},
        {T(1), T(-1), T(1), T(1)},
        {T(0.25), T(-1), T(1), T(0.25)},
        {T(0), T(-2), T(-0.5), T(-0.5)},
        {T(1), T(0), T(0), T(0)},
    };
    for (const auto & sample : cases) {
        T value = sample[0];
        EXPECT_EQ(clamp(value, sample[1], sample[2]), sample[3]);
        EXPECT_EQ(value, sample[3]);
        // The controller calls clamp only for its in-place effect.
        value = sample[0];
        clamp(value, sample[1], sample[2]);
        EXPECT_EQ(value, sample[3]);
    }
}

TEST(JointLimits, Float)
{
    checkLimits<float>();
}

TEST(JointLimits, Double)
{
    checkLimits<double>();
}
