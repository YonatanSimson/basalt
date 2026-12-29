#include <basalt/calibration/calibration_helper.h>
#include <basalt/serialization/headers_serialization.h>
#include <basalt/utils/filesystem.h>

#include <unistd.h>

#include <fstream>
#include <string>

#include "gtest/gtest.h"

namespace {

class SaveDetectedCornersTest : public ::testing::Test {
 protected:
  void SetUp() override {
    dir = basalt::fs::temp_directory_path() /
          ("basalt_save_corners_" + std::to_string(getpid()));
    basalt::fs::create_directories(dir);

    basalt::CalibCornerData good;
    good.corners.emplace_back(1.5, 2.5);
    good.corner_ids.push_back(7);
    good.radii.push_back(3.0);
    corners.emplace(basalt::TimeCamId(100, 1), good);
    rejected.emplace(basalt::TimeCamId(100, 0), basalt::CalibCornerData());
  }

  void TearDown() override { basalt::fs::remove_all(dir); }

  basalt::fs::path dir;
  basalt::CalibCornerMap corners;
  basalt::CalibCornerMap rejected;
};

}  // namespace

TEST_F(SaveDetectedCornersTest, RoundTrip) {
  const std::string path = (dir / "corners.cereal").string();
  ASSERT_TRUE(
      basalt::CalibHelper::saveDetectedCorners(path, corners, rejected));

  basalt::CalibCornerMap loaded;
  basalt::CalibCornerMap loaded_rejected;
  std::ifstream is(path, std::ios::binary);
  cereal::BinaryInputArchive archive(is);
  archive(loaded);
  archive(loaded_rejected);

  ASSERT_EQ(loaded.size(), 1u);
  ASSERT_EQ(loaded_rejected.size(), 1u);
  const auto it = loaded.find(basalt::TimeCamId(100, 1));
  ASSERT_NE(it, loaded.end());
  EXPECT_EQ(it->second.corner_ids, std::vector<int>{7});
  ASSERT_EQ(it->second.corners.size(), 1u);
  EXPECT_EQ(it->second.corners[0], Eigen::Vector2d(1.5, 2.5));
}

TEST_F(SaveDetectedCornersTest, FailsWhenFileCannotBeOpened) {
  const std::string path = (dir / "missing" / "corners.cereal").string();
  EXPECT_FALSE(
      basalt::CalibHelper::saveDetectedCorners(path, corners, rejected));
}

// The data fits in the stream buffer, so only the final flush fails.
TEST_F(SaveDetectedCornersTest, FailsWhenDiskIsFull) {
  if (!basalt::fs::exists("/dev/full")) GTEST_SKIP() << "needs /dev/full";
  EXPECT_FALSE(
      basalt::CalibHelper::saveDetectedCorners("/dev/full", corners, rejected));
}
