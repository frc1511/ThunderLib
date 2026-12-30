#include <ThunderLibCoreTests/ThunderLibCoreTests.hpp>

#include <ThunderLibCore/RecentItemList.hpp>

using namespace thunder::core;
using Catch::Matchers::RangeEquals;

TEST_CASE("RecentItemListTests.DefaultConstructor", "[RecentItemListTests]") {
  RecentItemList<std::string, 5> recentItems;
  CHECK(recentItems.size() == 0UL);
  CHECK(recentItems.empty());
}

TEST_CASE("RecentItemListTests.AddUniqueItems", "[RecentItemListTests]") {
  RecentItemList<std::string, 5> recentItems;
  recentItems.add("1");
  recentItems.add("2");
  recentItems.add("3");
  recentItems.add("4");
  recentItems.add("5");
  recentItems.add("6");

  CHECK_THAT(recentItems, RangeEquals(std::vector<std::string>{"6", "5", "4", "3", "2"}));
}

TEST_CASE("RecentItemListTests.UpdateExistingItems", "[RecentItemListTests]") {
  RecentItemList<std::string, 5> recentItems;
  recentItems.add("1");
  recentItems.add("2");
  recentItems.add("3");
  recentItems.add("4");
  recentItems.add("5");
  recentItems.add("3");  // Duplicate
  recentItems.add("6");

  CHECK_THAT(recentItems, RangeEquals(std::vector<std::string>{"6", "3", "5", "4", "2"}));

  recentItems.add("2");  // Duplicate

  CHECK_THAT(recentItems, RangeEquals(std::vector<std::string>{"2", "6", "3", "5", "4"}));
}

TEST_CASE("RecentItemListTests.RemoveItems", "[RecentItemListTests]") {
  RecentItemList<std::string, 5> recentItems;
  recentItems.add("1");
  recentItems.add("2");
  recentItems.add("3");
  recentItems.add("4");
  recentItems.add("5");

  CHECK(recentItems.remove("3"));
  CHECK_THAT(recentItems, RangeEquals(std::vector<std::string>{"5", "4", "2", "1"}));

  CHECK_FALSE(recentItems.remove("6"));  // Non-existent item
  CHECK_THAT(recentItems, RangeEquals(std::vector<std::string>{"5", "4", "2", "1"}));

  CHECK(recentItems.remove("1"));
  CHECK_THAT(recentItems, RangeEquals(std::vector<std::string>{"5", "4", "2"}));

  recentItems.add("1");
  CHECK_THAT(recentItems, RangeEquals(std::vector<std::string>{"1", "5", "4", "2"}));
}
