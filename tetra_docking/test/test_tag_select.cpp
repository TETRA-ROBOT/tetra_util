#include <gtest/gtest.h>

#include <vector>

#include "tetra_docking/tag_select.hpp"

using tetra_docking::closestDockTag;
using tetra_docking::RecentTagIds;
using tetra_docking::TagDockCandidate;

TEST(TagSelect, PicksTheChargerNearestTheRegisteredDock)
{
  // 충전기 두 대가 1 m 간격으로 나란히 있다. 등록 위치가 AMCL 오차로 0.3 m 틀려도 맞는 쪽을 고른다
  const std::vector<TagDockCandidate> chargers{{3, 2.0, 1.0}, {4, 2.0, 2.0}};
  EXPECT_EQ(closestDockTag(chargers, 2.2, 1.3), 3);
  EXPECT_EQ(closestDockTag(chargers, 1.9, 1.8), 4);
  // 검출 메시지 순서와 상관없다 (예전에는 첫 태그를 썼다)
  const std::vector<TagDockCandidate> reversed{{4, 2.0, 2.0}, {3, 2.0, 1.0}};
  EXPECT_EQ(closestDockTag(reversed, 2.2, 1.3), 3);
}

TEST(TagSelect, NoCandidateMeansNoTag)
{
  EXPECT_EQ(closestDockTag({}, 0.0, 0.0), -1);
}

TEST(TagSelect, RecentIdsDropTagsNotSeenLately)
{
  RecentTagIds recent;
  recent.record({7, 3}, 1'000);
  recent.record({3}, 5'000);
  EXPECT_EQ(recent.seenSince(0), (std::vector<int>{3, 7}));
  // 7 은 오래전에 사라졌다
  EXPECT_EQ(recent.seenSince(2'000), (std::vector<int>{3}));
  EXPECT_TRUE(recent.seenSince(6'000).empty());
}
