// SPDX-License-Identifier: BSD-3-Clause

#include "colmap/colmapkit/rejoin_split_solve.h"

#include "colmap/math/random.h"
#include "colmap/scene/database.h"
#include "colmap/scene/synthetic.h"
#include "colmap/util/file.h"
#include "colmap/util/testing.h"

#include <gtest/gtest.h>

namespace colmap {
namespace internal {
namespace {

// A scene of 24 images whose incremental models hold images 1-14 and 11-24.
class RejoinSplitSolveTest : public ::testing::Test {
 protected:
  void SetUp() override {
    SetPRNGSeed(0);
    database_path_ = CreateTestDir() / "database.db";
    SyntheticDatasetOptions options;
    options.num_rigs = 1;
    options.num_cameras_per_rig = 1;
    options.num_frames_per_rig = 24;
    options.num_points3D = 300;
    SynthesizeDataset(options, &truth_, Database::Open(database_path_).get());
    AddModel(0, 14);
    AddModel(10, 24);
  }

  void AddModel(const size_t begin, const size_t end) {
    auto model = std::make_shared<Reconstruction>(truth_);
    const std::vector<frame_t> frame_ids(truth_.RegFrameIds().begin(),
                                         truth_.RegFrameIds().end());
    for (size_t i = 0; i < frame_ids.size(); ++i) {
      if (i < begin || i >= end) {
        model->DeRegisterFrame(frame_ids[i]);
      }
    }
    manager_.Get(manager_.Add()) = model;
  }

  // Turns a model's cameras around their own centers, by a different angle for
  // every image, so that no similarity transform explains the change.
  static void Corrupt(Reconstruction& model) {
    double angle = 0;
    for (const frame_t frame_id : model.RegFrameIds()) {
      angle += 0.4;
      Frame& frame = model.Frame(frame_id);
      const Rigid3d turn(Eigen::Quaterniond(Eigen::AngleAxisd(
                             angle, Eigen::Vector3d::UnitY())),
                         Eigen::Vector3d::Zero());
      frame.SetRigFromWorld(turn * frame.RigFromWorld());
    }
  }

  size_t Rejoin() {
    IncrementalPipelineOptions options;
    options.random_seed = 0;
    return RejoinSplitSolve(
        database_path_, options, 24, &manager_, [] {}, [] { return false; });
  }

  std::filesystem::path database_path_;
  Reconstruction truth_;
  ReconstructionManager manager_;
};

TEST_F(RejoinSplitSolveTest, ReplacesClustersOfOneScene) {
  EXPECT_EQ(Rejoin(), 2);
  ASSERT_EQ(manager_.Size(), 1);
  EXPECT_EQ(manager_.Get(0)->NumRegImages(), 24);
  EXPECT_TRUE(HaveSameCameraLayout(*manager_.Get(0), truth_));
  EXPECT_FALSE(ExistsFile(database_path_.string() + ".rejoin"));
}

TEST_F(RejoinSplitSolveTest, KeepsClustersThatDisagree) {
  Corrupt(*manager_.Get(1));
  EXPECT_EQ(Rejoin(), 0);
  ASSERT_EQ(manager_.Size(), 2);
  EXPECT_EQ(manager_.Get(0)->NumRegImages(), 14);
}

TEST_F(RejoinSplitSolveTest, ReplacesClusterWithAnotherLensEstimate) {
  for (const auto& [camera_id, _] : truth_.Cameras()) {
    Camera& camera = manager_.Get(1)->Camera(camera_id);
    camera.SetFocalLength(0.93 * camera.MeanFocalLength());
  }
  EXPECT_EQ(Rejoin(), 2);
  EXPECT_EQ(manager_.Get(0)->NumRegImages(), 24);
}

TEST_F(RejoinSplitSolveTest, LeavesACompleteSolveAlone) {
  manager_.Clear();
  AddModel(0, 24);
  const auto model = manager_.Get(0);
  EXPECT_EQ(Rejoin(), 0);
  EXPECT_EQ(manager_.Get(0), model);
}

TEST_F(RejoinSplitSolveTest, RemovesImagesWithAlmostNoPoints) {
  const image_t weak_image_id = *truth_.RegImageIds().begin();
  Image& weak_image = truth_.Image(weak_image_id);
  for (point2D_t idx = 0;
       idx < weak_image.NumPoints2D() && weak_image.NumPoints3D() > 3;
       ++idx) {
    if (weak_image.Point2D(idx).HasPoint3D()) {
      truth_.DeleteObservation(weak_image_id, idx);
    }
  }
  RemoveWeakImages(truth_);
  EXPECT_EQ(truth_.NumRegImages(), 23);
  EXPECT_FALSE(weak_image.HasPose());
}

}  // namespace
}  // namespace internal
}  // namespace colmap
