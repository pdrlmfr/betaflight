/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that they will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>
#include <algorithm>

#include "unittest_macros.h"
#include "gtest/gtest.h"

// Self-contained reimplementation of the current limiter logic under test.
// Mirrors applyCurrentLimiter() in mixer.c exactly — if the algorithm changes
// there, update here too.

#define CURRENT_LIMITER_MIN_THROTTLE_SCALE 0.1f
#define CURRENT_LIMITER_RECOVERY_RATE      0.5f

static inline float constrainf(float val, float lo, float hi)
{
    return std::max(lo, std::min(hi, val));
}

static void runCurrentLimiter(float &throttle, float &scale,
                               float limitAmps, float currentAmps,
                               float pGain, float dt)
{
    if (limitAmps <= 0.0f) {
        scale = 1.0f;
        return;
    }

    const float error = currentAmps - limitAmps;

    if (error > 0.0f) {
        scale -= error * pGain * dt;
    } else {
        scale += CURRENT_LIMITER_RECOVERY_RATE * dt;
    }

    scale = constrainf(scale, CURRENT_LIMITER_MIN_THROTTLE_SCALE, 1.0f);
    throttle *= scale;
}

class CurrentLimiterTest : public ::testing::Test {
protected:
    float throttle;
    float scale;

    const float dt     = 0.000125f;         // 8 kHz loop period
    const float pGain  = 50 * 0.001f;       // current_limit_p=50 default

    void SetUp() override {
        throttle = 1.0f;
        scale    = 1.0f;
    }
};

// current_limit = 0 means disabled: scale stays 1.0, throttle unchanged
TEST_F(CurrentLimiterTest, Disabled_NoEffect)
{
    runCurrentLimiter(throttle, scale, 0.0f, 100.0f, pGain, dt);
    EXPECT_FLOAT_EQ(scale, 1.0f);
    EXPECT_FLOAT_EQ(throttle, 1.0f);
}

// Current below limit: scale recovers toward 1.0 (clamped), throttle unchanged
TEST_F(CurrentLimiterTest, BelowLimit_NoReduction)
{
    runCurrentLimiter(throttle, scale, 40.0f, 30.0f, pGain, dt);
    EXPECT_FLOAT_EQ(scale, 1.0f);    // clamped at ceiling
    EXPECT_FLOAT_EQ(throttle, 1.0f);
}

// Current exactly at limit: error=0, scale unchanged at 1.0
TEST_F(CurrentLimiterTest, AtLimit_NoChange)
{
    runCurrentLimiter(throttle, scale, 40.0f, 40.0f, pGain, dt);
    // error=0 so recovery applies: scale += 0.5*dt = tiny, clamped to 1.0
    EXPECT_FLOAT_EQ(scale, 1.0f);
    EXPECT_FLOAT_EQ(throttle, 1.0f);
}

// Current above limit: scale and throttle reduce
TEST_F(CurrentLimiterTest, AboveLimit_ThrottleReduces)
{
    // 45A, limit 40A -> error=5, reduction = 5 * 0.05 * 0.000125
    runCurrentLimiter(throttle, scale, 40.0f, 45.0f, pGain, dt);

    float expectedScale = 1.0f - (5.0f * pGain * dt);
    EXPECT_FLOAT_EQ(scale, expectedScale);
    EXPECT_FLOAT_EQ(throttle, expectedScale);  // throttle was 1.0 * scale
    EXPECT_LT(throttle, 1.0f);
}

// Scale is proportional to current excess
TEST_F(CurrentLimiterTest, ReductionProportionalToExcess)
{
    float scale1 = 1.0f, throttle1 = 1.0f;
    float scale2 = 1.0f, throttle2 = 1.0f;

    runCurrentLimiter(throttle1, scale1, 40.0f, 45.0f, pGain, dt);  // 5A over
    runCurrentLimiter(throttle2, scale2, 40.0f, 50.0f, pGain, dt);  // 10A over

    // 10A excess should reduce scale twice as much as 5A excess
    float reduction1 = 1.0f - scale1;
    float reduction2 = 1.0f - scale2;
    EXPECT_NEAR(reduction2, reduction1 * 2.0f, 1e-6f);
}

// Scale never goes below the safety floor
TEST_F(CurrentLimiterTest, MassiveOvercurrent_ScaleFloor)
{
    scale = CURRENT_LIMITER_MIN_THROTTLE_SCALE + 0.001f;
    for (int i = 0; i < 100000; i++) {
        throttle = 1.0f;
        runCurrentLimiter(throttle, scale, 40.0f, 500.0f, pGain, dt);
    }
    EXPECT_GE(scale, CURRENT_LIMITER_MIN_THROTTLE_SCALE);
    EXPECT_GE(throttle, CURRENT_LIMITER_MIN_THROTTLE_SCALE);
}

// Recovery: when current drops below limit, scale increases
TEST_F(CurrentLimiterTest, Recovery_ScaleIncreasesWhenBelowLimit)
{
    scale = 0.5f;
    runCurrentLimiter(throttle, scale, 40.0f, 35.0f, pGain, dt);

    float expectedScale = constrainf(0.5f + CURRENT_LIMITER_RECOVERY_RATE * dt,
                                     CURRENT_LIMITER_MIN_THROTTLE_SCALE, 1.0f);
    EXPECT_FLOAT_EQ(scale, expectedScale);
    EXPECT_GT(scale, 0.5f);
}

// Scale is applied multiplicatively to an existing throttle value
TEST_F(CurrentLimiterTest, ScaleAppliedMultiplicatively)
{
    throttle = 0.75f;
    scale    = 0.8f;
    // current at limit -> error=0, tiny recovery, scale becomes ~0.8 + epsilon, clamped
    // but throttle must be 0.75 * resulting_scale
    float scaleBefore = scale;
    runCurrentLimiter(throttle, scale, 40.0f, 40.0f, pGain, dt);
    EXPECT_FLOAT_EQ(throttle, 0.75f * scale);
    EXPECT_GE(scale, scaleBefore);  // recovered slightly
}
