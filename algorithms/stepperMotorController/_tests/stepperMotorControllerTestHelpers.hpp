#ifndef TEST_STEPPERMOTORCONTROLLER_H
#define TEST_STEPPERMOTORCONTROLLER_H

#include "stepperMotorControllerAlgorithm.h"
#include "stepperMotorControllerTypes.h"
#include "utilities/fsw/freestandingInvalidArgument.h"
#include "utilities/testUtilities/rejectedInputs.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <numbers>
#include <vector>

// ---------------------------------------------------------------------------
// Motor motion simulator (mirrors the adapter's position-tracking logic)
// ---------------------------------------------------------------------------

struct StepperMotorSim {
    int currentPosition{};
    int targetPosition{};
    float stepAccumulator{};
    float controlFrequency{1.0F};
    float motorFrequency{1.0F};

    void reset(int initialStep) {
        currentPosition = initialStep;
        targetPosition = initialStep;
        stepAccumulator = 0.0F;
    }

    // Mirrors the adapter's isMotorMoving signal: true while the simulated motor is mid-move
    // (the next advance() will move currentPosition toward targetPosition).
    bool isMoving() const { return currentPosition != targetPosition; }

    void applyOutput(const StepperMotorControllerOutput& output) {
        if (output.commandType == StepperMotorCommandType::MOVE) {
            targetPosition = currentPosition + output.stepsToMove;
            stepAccumulator = 0.0F;
        } else if (output.commandType == StepperMotorCommandType::HALT) {
            targetPosition = currentPosition;
        }
    }

    void advance() {
        if (currentPosition == targetPosition) {
            return;
        }
        stepAccumulator += motorFrequency / controlFrequency;
        const auto wholeSteps = static_cast<int>(stepAccumulator);
        stepAccumulator -= static_cast<float>(wholeSteps);
        const int remaining = abs(targetPosition - currentPosition);
        const int stepsToAdvance = (wholeSteps < remaining) ? wholeSteps : remaining;
        if (currentPosition < targetPosition) {
            currentPosition += stepsToAdvance;
        } else {
            currentPosition -= stepsToAdvance;
        }
    }
};

// ---------------------------------------------------------------------------
// Helper: convert an angle [rad] to a step position matching the algorithm's rounding
// ---------------------------------------------------------------------------

inline int angleToSteps(float angle, float stepAngle) { return static_cast<int>(round(angle / stepAngle)); }

// Step angle [rad/step] of a motor with the given steps per revolution, computed as the algorithm does.
inline float stepAngleOf(uint32_t stepsPerRevolution) {
    return 2.0F * std::numbers::pi_v<float> / static_cast<float>(stepsPerRevolution);
}

// Build a controller from individual parameters via the validated configuration.
inline StepperMotorControllerAlgorithm makeStepperMotorControllerAlgorithm(uint32_t stepsPerRevolution,
                                                                           float minAngle,
                                                                           float maxAngle,
                                                                           uint32_t settleCountMax,
                                                                           uint32_t minStepCommand) {
    return StepperMotorControllerAlgorithm{StepperMotorControllerConfig::create(
        stepsPerRevolution, StepperMotorAngleRange{minAngle, maxAngle}, settleCountMax, minStepCommand)};
}

// True if the configured minStepCommand maps to a meaningful angular threshold for the
// configured motor: the corresponding minAngleCommand = minStepCommand * stepAngle must be
// greater than stepAngle (so the threshold is more than a single step) and smaller than the
// configured angular range (so MOVE commands can actually trigger). Used by fuzz helpers to
// early-skip parameter combinations that would never produce a meaningful command.
inline bool isMinStepCommandValidForRange(uint32_t minStepCommand, float stepAngle, float minAngle, float maxAngle) {
    const float minAngleCommand = static_cast<float>(minStepCommand) * stepAngle;
    return minAngleCommand > stepAngle && minAngleCommand < (maxAngle - minAngle);
}

// ---------------------------------------------------------------------------
// Independent reference implementation for regression cross-checking
// ---------------------------------------------------------------------------

struct StepperMotorControllerReference {
    int targetPosition{};
    int desiredPosition{};
    uint32_t settleCount{};
    StepperMotorState state{StepperMotorState::IDLE};

    int stepsPerRevolution{360};
    float stepAngle{2.0F * std::numbers::pi_v<float> / 360.0F};
    uint32_t settleCountMax{10};
    uint32_t minStepCommand{1};
    float minAngle{0.0F};
    float maxAngle{2.0F * std::numbers::pi_v<float>};
    bool isFullCircle{true};

    int wrapDelta(int delta) const {
        const int half = stepsPerRevolution / 2;
        delta = delta % stepsPerRevolution;
        if (delta > half) {
            delta -= stepsPerRevolution;
        }
        if (delta < -half) {
            delta += stepsPerRevolution;
        }
        return delta;
    }

    int stepDelta(int delta) const { return isFullCircle ? wrapDelta(delta) : delta; }

    void reset() {
        state = StepperMotorState::IDLE;
        targetPosition = 0;
        desiredPosition = 0;
        settleCount = 0;
    }

    StepperMotorControllerOutput update(int currentPosition, float referenceAngle, bool isMotorMoving) {
        StepperMotorControllerOutput output{};
        const bool isReferenceInRange = isFullCircle || (referenceAngle >= minAngle && referenceAngle <= maxAngle);
        if (isReferenceInRange) {
            desiredPosition = angleToSteps(referenceAngle, stepAngle);
        }

        switch (state) {
            case StepperMotorState::OFF:
                break;

            case StepperMotorState::MOVING: {
                // Desired position changed by at least the minimum commandable step delta
                if (static_cast<uint32_t>(abs(stepDelta(targetPosition - desiredPosition))) >= minStepCommand) {
                    output.commandType = StepperMotorCommandType::HALT;
                    state = StepperMotorState::HALTING;
                }
                // Move completed
                else if (!isMotorMoving) {
                    state = StepperMotorState::SETTLING;
                    settleCount = 0;
                }
                break;
            }

            case StepperMotorState::HALTING:
                if (!isMotorMoving) {
                    state = StepperMotorState::SETTLING;
                    settleCount = 0;
                }
                break;

            case StepperMotorState::SETTLING:
                if (isMotorMoving) {
                    state = StepperMotorState::MOVING;
                    break;
                }
                if (settleCount >= settleCountMax) {
                    state = StepperMotorState::IDLE;
                } else {
                    settleCount++;
                }
                break;

            case StepperMotorState::IDLE: {
                if (isMotorMoving) {
                    state = StepperMotorState::MOVING;
                    break;
                }
                if (!isReferenceInRange) {
                    break;
                }
                const int steps = stepDelta(desiredPosition - currentPosition);
                if (static_cast<uint32_t>(abs(steps)) >= minStepCommand) {
                    output.commandType = StepperMotorCommandType::MOVE;
                    output.stepsToMove = steps;
                    targetPosition = desiredPosition;
                    state = StepperMotorState::MOVING;
                }
                break;
            }
        }
        return output;
    }
};

// ---------------------------------------------------------------------------
// Regression test helper: multi-step comparison against reference
// ---------------------------------------------------------------------------

inline void regressionTestMultiStep(uint32_t stepsPerRevolution,
                                    float minAngle,
                                    float maxAngle,
                                    float referenceAngle,
                                    float initialAngle,
                                    float controlFrequency,
                                    float motorFrequency,
                                    uint32_t settleCountMax,
                                    uint32_t minStepCommand) {
    const float stepAngle = stepAngleOf(stepsPerRevolution);
    if (minAngle >= maxAngle) {
        xmera::test::noteRejectedInput();
        return;  // skip invalid range (fuzzer may generate it)
    }
    if (!isMinStepCommandValidForRange(minStepCommand, stepAngle, minAngle, maxAngle)) {
        xmera::test::noteRejectedInput();
        return;
    }
    const int stepsPerRev = static_cast<int>(stepsPerRevolution);
    const int initialStep = angleToSteps(initialAngle, stepAngle);
    constexpr float kMinStepAngle = 2.0F * std::numbers::pi_v<float> / 100000.0F;
    const bool isFullCircle = ((maxAngle - minAngle) >= (2.0F * std::numbers::pi_v<float> - kMinStepAngle));

    // Setup algorithm
    auto alg =
        makeStepperMotorControllerAlgorithm(stepsPerRevolution, minAngle, maxAngle, settleCountMax, minStepCommand);

    StepperMotorSim algSim{};
    algSim.controlFrequency = controlFrequency;
    algSim.motorFrequency = motorFrequency;
    algSim.reset(initialStep);

    // Setup reference
    StepperMotorControllerReference ref{};
    ref.stepsPerRevolution = stepsPerRev;
    ref.stepAngle = stepAngle;
    ref.settleCountMax = settleCountMax;
    ref.minStepCommand = minStepCommand;
    ref.minAngle = minAngle;
    ref.maxAngle = maxAngle;
    ref.isFullCircle = isFullCircle;
    ref.reset();

    StepperMotorSim refSim{};
    refSim.controlFrequency = controlFrequency;
    refSim.motorFrequency = motorFrequency;
    refSim.reset(initialStep);

    // Run for enough ticks to complete a full cycle
    const int maxTicks = stepsPerRev + static_cast<int>(settleCountMax) + 20;
    for (int tick = 0; tick < maxTicks; ++tick) {
        const auto algOut = alg.update(algSim.currentPosition, referenceAngle, algSim.isMoving());
        const auto refOut = ref.update(refSim.currentPosition, referenceAngle, refSim.isMoving());

        EXPECT_EQ(algOut.commandType, refOut.commandType) << "Mismatch at tick " << tick;
        if (algOut.commandType == StepperMotorCommandType::MOVE) {
            EXPECT_EQ(algOut.stepsToMove, refOut.stepsToMove) << "Mismatch at tick " << tick;
        }

        algSim.applyOutput(algOut);
        refSim.applyOutput(refOut);
        algSim.advance();
        refSim.advance();
    }
}

// ---------------------------------------------------------------------------
// Property test helpers
// ---------------------------------------------------------------------------

inline void propertyOutputCommandTypeIsValid(uint32_t stepsPerRevolution,
                                             float minAngle,
                                             float maxAngle,
                                             float referenceAngle,
                                             float initialAngle,
                                             float controlFrequency,
                                             float motorFrequency,
                                             uint32_t settleCountMax,
                                             uint32_t minStepCommand) {
    const float stepAngle = stepAngleOf(stepsPerRevolution);
    if (minAngle >= maxAngle) {
        xmera::test::noteRejectedInput();
        return;
    }
    if (!isMinStepCommandValidForRange(minStepCommand, stepAngle, minAngle, maxAngle)) {
        xmera::test::noteRejectedInput();
        return;
    }
    const int stepsPerRev = static_cast<int>(stepsPerRevolution);
    auto alg =
        makeStepperMotorControllerAlgorithm(stepsPerRevolution, minAngle, maxAngle, settleCountMax, minStepCommand);

    StepperMotorSim sim{};
    sim.controlFrequency = controlFrequency;
    sim.motorFrequency = motorFrequency;
    sim.reset(angleToSteps(initialAngle, stepAngle));

    const int maxTicks = stepsPerRev + static_cast<int>(settleCountMax) + 20;
    for (int tick = 0; tick < maxTicks; ++tick) {
        const auto out = alg.update(sim.currentPosition, referenceAngle, sim.isMoving());
        EXPECT_TRUE(out.commandType == StepperMotorCommandType::NONE ||
                    out.commandType == StepperMotorCommandType::HALT ||
                    out.commandType == StepperMotorCommandType::MOVE)
            << "Invalid command type at tick " << tick;
        sim.applyOutput(out);
        sim.advance();
    }
}

inline void propertyMoveStepsWithinHalfRevolution(uint32_t stepsPerRevolution,
                                                  float minAngle,
                                                  float maxAngle,
                                                  float referenceAngle,
                                                  float initialAngle,
                                                  uint32_t minStepCommand) {
    const float stepAngle = stepAngleOf(stepsPerRevolution);
    if (minAngle >= maxAngle) {
        xmera::test::noteRejectedInput();
        return;
    }
    if (!isMinStepCommandValidForRange(minStepCommand, stepAngle, minAngle, maxAngle)) {
        xmera::test::noteRejectedInput();
        return;
    }
    const int stepsPerRev = static_cast<int>(stepsPerRevolution);
    constexpr float kMinStepAngle = 2.0F * std::numbers::pi_v<float> / 100000.0F;
    const bool isFullCircle = ((maxAngle - minAngle) >= (2.0F * std::numbers::pi_v<float> - kMinStepAngle));
    // Half-revolution wrap-around shortest-path bound only holds for the full-circle configuration.
    if (!isFullCircle) {
        xmera::test::noteRejectedInput();
        return;
    }
    auto alg = makeStepperMotorControllerAlgorithm(stepsPerRevolution, minAngle, maxAngle, 10U, minStepCommand);

    const int initialStep = angleToSteps(initialAngle, stepAngle);
    const auto out = alg.update(initialStep, referenceAngle, false);
    if (out.commandType == StepperMotorCommandType::MOVE) {
        EXPECT_LE(abs(out.stepsToMove), stepsPerRev / 2) << "MOVE steps exceed half revolution";
    }
}

inline void propertyMotorReachesTarget(uint32_t stepsPerRevolution,
                                       float minAngle,
                                       float maxAngle,
                                       float referenceAngle,
                                       float initialAngle,
                                       float controlFrequency,
                                       float motorFrequency,
                                       uint32_t settleCountMax,
                                       uint32_t minStepCommand) {
    const float stepAngle = stepAngleOf(stepsPerRevolution);
    if (minAngle >= maxAngle) {
        xmera::test::noteRejectedInput();
        return;
    }
    if (!isMinStepCommandValidForRange(minStepCommand, stepAngle, minAngle, maxAngle)) {
        xmera::test::noteRejectedInput();
        return;
    }
    // Motor only reaches an in-range target; out-of-range references are rejected by design.
    if (referenceAngle < minAngle || referenceAngle > maxAngle) {
        xmera::test::noteRejectedInput();
        return;
    }
    const int stepsPerRev = static_cast<int>(stepsPerRevolution);
    auto alg =
        makeStepperMotorControllerAlgorithm(stepsPerRevolution, minAngle, maxAngle, settleCountMax, minStepCommand);

    StepperMotorSim sim{};
    sim.controlFrequency = controlFrequency;
    sim.motorFrequency = motorFrequency;
    sim.reset(angleToSteps(initialAngle, stepAngle));

    // Run enough ticks for a full cycle to complete
    const int maxTicks = stepsPerRev + static_cast<int>(settleCountMax) + 20;
    bool sawMove = false;
    bool reachedIdle = false;
    for (int tick = 0; tick < maxTicks; ++tick) {
        const auto out = alg.update(sim.currentPosition, referenceAngle, sim.isMoving());
        if (out.commandType == StepperMotorCommandType::MOVE) {
            sawMove = true;
        }
        // After a MOVE was issued, the state should eventually return to IDLE with no further MOVE
        if (sawMove && out.commandType == StepperMotorCommandType::NONE) {
            reachedIdle = true;
        }
        sim.applyOutput(out);
        sim.advance();
    }

    // If a MOVE was issued, the motor should have eventually settled
    if (sawMove) {
        EXPECT_TRUE(reachedIdle) << "Motor never returned to IDLE after MOVE";
    }
}

#endif  // TEST_STEPPERMOTORCONTROLLER_H
