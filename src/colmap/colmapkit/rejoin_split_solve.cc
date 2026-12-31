// SPDX-License-Identifier: BSD-3-Clause

#include "colmap/colmapkit/rejoin_split_solve.h"

#include "colmap/controllers/global_pipeline.h"
#include "colmap/estimators/alignment.h"
#include "colmap/estimators/view_graph_calibration.h"
#include "colmap/scene/database.h"
#include "colmap/sfm/observation_manager.h"
#include "colmap/util/logging.h"

#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <system_error>
#include <vector>

namespace colmap {
namespace internal {
namespace {

constexpr double kMinCompleteRatio = 0.95;
constexpr size_t kMinClusterImages = 10;
// What the incremental mapper needs to place an image.
constexpr int kMinImagePoints = 30;
constexpr double kMaxRotationErrorDeg = 5.0;
// Relative to the size of the camera layout.
constexpr double kMaxCenterError = 0.02;
constexpr double kMaxDisagreeingRatio = 0.02;

std::shared_ptr<Reconstruction> LargestModel(ReconstructionManager& manager) {
  std::shared_ptr<Reconstruction> largest;
  for (size_t i = 0; i < manager.Size(); ++i) {
    const std::shared_ptr<Reconstruction>& model = manager.Get(i);
    if (!largest || model->NumRegImages() > largest->NumRegImages()) {
      largest = model;
    }
  }
  return largest;
}

struct TemporaryDatabase {
  explicit TemporaryDatabase(const std::filesystem::path& source)
      : path(source.string() + ".rejoin") {
    Remove();
    std::filesystem::copy_file(source, path);
    // Holds the last writes while another connection is still open.
    const std::string wal = source.string() + "-wal";
    if (std::filesystem::exists(wal)) {
      std::filesystem::copy_file(wal, path.string() + "-wal");
    }
  }
  ~TemporaryDatabase() { Remove(); }
  void Remove() const {
    std::error_code error;
    for (const char* suffix : {"", "-wal", "-shm", "-journal"}) {
      std::filesystem::remove(path.string() + suffix, error);
    }
  }
  const std::filesystem::path path;
};

}  // namespace

void RemoveWeakImages(Reconstruction& model) {
  ObservationManager observations(model);
  constexpr double kAnyCamera = std::numeric_limits<double>::infinity();
  for (const frame_t frame_id : observations.FindFramesToFilter(
           /*min_focal_length_ratio=*/0,
           /*max_focal_length_ratio=*/kAnyCamera,
           /*max_extra_param=*/kAnyCamera,
           /*min_num_observations=*/kMinImagePoints)) {
    observations.DeRegisterFrame(frame_id);
  }
}

bool HaveSameCameraLayout(const Reconstruction& model,
                          const Reconstruction& reference) {
  const double max_center_error =
      kMaxCenterError * reference
                            .ComputeBoundingBox(/*min_percentile=*/0,
                                                /*max_percentile=*/1,
                                                /*use_images=*/true)
                            .diagonal()
                            .norm();
  // Points reproject elsewhere if the models disagree about the lens, even if
  // the cameras are in the same places.
  Sim3d reference_from_model;
  if (!AlignReconstructionsViaReprojections(model,
                                            reference,
                                            /*min_inlier_observations=*/0.3,
                                            /*max_reproj_error=*/8.0,
                                            &reference_from_model) &&
      !AlignReconstructionsViaProjCenters(
          model, reference, max_center_error, &reference_from_model)) {
    return false;
  }
  const std::vector<ImageAlignmentError> errors =
      ComputeImageAlignmentError(model, reference, reference_from_model);
  const size_t num_disagreeing = std::count_if(
      errors.begin(), errors.end(), [&](const ImageAlignmentError& error) {
        return error.rotation_error_deg > kMaxRotationErrorDeg ||
               error.proj_center_error > max_center_error;
      });
  return num_disagreeing <=
         static_cast<size_t>(kMaxDisagreeingRatio * errors.size());
}

size_t RejoinSplitSolve(const std::filesystem::path& database_path,
                        const IncrementalPipelineOptions& options,
                        const size_t num_images,
                        ReconstructionManager* manager,
                        const std::function<void()>& on_start,
                        const std::function<bool()>& check_if_stopped) {
  const std::shared_ptr<Reconstruction> largest = LargestModel(*manager);
  if (!largest || largest->NumRegImages() >= kMinCompleteRatio * num_images) {
    return 0;
  }
  on_start();

  auto joined = std::make_shared<ReconstructionManager>();
  {
    const TemporaryDatabase copy(database_path);
    ViewGraphCalibrationOptions calibration_options;
    calibration_options.solver_options.num_threads = options.num_threads;
    GlobalPipelineOptions global_options;
    global_options.min_num_matches = options.min_num_matches;
    global_options.min_model_size = options.min_model_size;
    global_options.image_names = options.image_names;
    global_options.image_path = options.image_path;
    global_options.num_threads = options.num_threads;
    global_options.random_seed = options.random_seed;
    const std::shared_ptr<Database> database = Database::Open(copy.path);
    if (!CalibrateViewGraph(calibration_options, database.get()) ||
        check_if_stopped()) {
      return 0;
    }
    GlobalPipeline pipeline(global_options, database, joined);
    pipeline.SetCheckIfStoppedFunc(check_if_stopped);
    pipeline.Run();
  }
  for (size_t i = 0; i < joined->Size(); ++i) {
    RemoveWeakImages(*joined->Get(i));
  }
  if (check_if_stopped()) {
    return 0;
  }

  const std::shared_ptr<Reconstruction> joined_largest = LargestModel(*joined);
  if (!joined_largest ||
      joined_largest->NumRegImages() <= largest->NumRegImages()) {
    LOG(INFO) << "Global mapping did not place more images together";
    return 0;
  }
  size_t num_clusters = 0;
  for (size_t i = 0; i < manager->Size(); ++i) {
    const Reconstruction& model = *manager->Get(i);
    if (model.NumRegImages() < kMinClusterImages) {
      continue;
    }
    ++num_clusters;
    bool agrees = false;
    for (size_t j = 0; j < joined->Size() && !agrees; ++j) {
      agrees = HaveSameCameraLayout(model, *joined->Get(j));
    }
    if (!agrees) {
      LOG(WARNING) << "Global mapping disagrees with incremental model " << i
                   << ", keeping the incremental models";
      return 0;
    }
  }

  manager->Clear();
  for (size_t i = 0; i < joined->Size(); ++i) {
    if (joined->Get(i)->NumRegImages() > 0) {
      manager->Get(manager->Add()) = joined->Get(i);
    }
  }
  return num_clusters;
}

}  // namespace internal
}  // namespace colmap
