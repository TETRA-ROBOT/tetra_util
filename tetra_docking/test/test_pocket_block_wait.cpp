#include <gtest/gtest.h>

#include "tetra_docking/pocket_block_wait.hpp"

using tetra_docking::PocketBlockDecision;
using tetra_docking::PocketBlockWait;
using tetra_docking::decidePocketBlock;

TEST(PocketBlockWait, ClearScansGoWithoutWaiting)
{
  PocketBlockWait state;
  EXPECT_EQ(decidePocketBlock(state, false, 0.0, 10.0, 2), PocketBlockDecision::kGo);
  EXPECT_FALSE(state.waiting);
}

TEST(PocketBlockWait, BriefPointWaitsThenResumesAfterTwoCleanScans)
{
  PocketBlockWait state;
  EXPECT_EQ(decidePocketBlock(state, true, 1.0, 10.0, 2), PocketBlockDecision::kWait);
  EXPECT_EQ(decidePocketBlock(state, false, 1.1, 10.0, 2), PocketBlockDecision::kWait);
  EXPECT_EQ(decidePocketBlock(state, false, 1.2, 10.0, 2), PocketBlockDecision::kGo);
  EXPECT_FALSE(state.waiting);
}

TEST(PocketBlockWait, FlickeringPointRestartsTheCleanCount)
{
  PocketBlockWait state;
  decidePocketBlock(state, true, 0.0, 10.0, 2);
  EXPECT_EQ(decidePocketBlock(state, false, 0.1, 10.0, 2), PocketBlockDecision::kWait);
  EXPECT_EQ(decidePocketBlock(state, true, 0.2, 10.0, 2), PocketBlockDecision::kWait);
  EXPECT_EQ(decidePocketBlock(state, false, 0.3, 10.0, 2), PocketBlockDecision::kWait);
  EXPECT_EQ(decidePocketBlock(state, false, 0.4, 10.0, 2), PocketBlockDecision::kGo);
}

TEST(PocketBlockWait, TimeoutCountsFromTheFirstBlockedScan)
{
  PocketBlockWait state;
  decidePocketBlock(state, true, 5.0, 10.0, 2);
  decidePocketBlock(state, false, 6.0, 10.0, 2);
  EXPECT_EQ(decidePocketBlock(state, true, 14.9, 10.0, 2), PocketBlockDecision::kWait);
  EXPECT_EQ(decidePocketBlock(state, true, 15.1, 10.0, 2), PocketBlockDecision::kFail);
}

TEST(PocketBlockWait, ZeroTimeoutFailsAtOnceLikeBefore)
{
  PocketBlockWait state;
  EXPECT_EQ(decidePocketBlock(state, true, 0.0, 0.0, 2), PocketBlockDecision::kFail);
}

TEST(PocketBlockWait, NextBlockAfterResumeWaitsAgainWithAFreshTimeout)
{
  PocketBlockWait state;
  decidePocketBlock(state, true, 0.0, 10.0, 1);
  EXPECT_EQ(decidePocketBlock(state, false, 1.0, 10.0, 1), PocketBlockDecision::kGo);
  EXPECT_EQ(decidePocketBlock(state, true, 20.0, 10.0, 1), PocketBlockDecision::kWait);
  EXPECT_DOUBLE_EQ(state.since, 20.0);
}
