// =============================================================================
// File: core/control/pure_pursuit_test.cpp
// =============================================================================
//
// PURPOSE:
//   GoogleTest unit tests verifying Pure Pursuit geometry, steering direction,
//   reverse-facing recovery, goal stopping, and closed-loop 2D path tracking!
//
// TEST CASES TO COVER:
//   1. TEST(PurePursuitTest, EmptyPathAndGoalReachedStopCleanly)
//   2. TEST(PurePursuitTest, StraightAheadPathCommandsZeroAngularVelocity)
//   3. TEST(PurePursuitTest, TargetToLeftSteersPositiveAndRightSteersNegative)
//   4. TEST(PurePursuitTest, TargetBehindRobotRotatesInPlace)
//   5. TEST(PurePursuitTest, ClosedLoopTracksCurvedFactoryPath)
//      - Simulate a 2D differential-drive unicycle robot following an S-curve
//        from (0, 0) to (5, 2) using PurePursuitController -> verify it stays
//        close to the path and reaches the goal cleanly!
// =============================================================================
