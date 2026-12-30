// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "colmap/controllers/incremental_pipeline.h"
#include "colmap/scene/reconstruction_manager.h"

#include <filesystem>
#include <functional>

namespace colmap {
namespace internal {

// Incremental mapping cannot cross a stretch where the camera only turns, so it
// can leave one scene in several models. The global mapper solves all cameras
// together from the same verified matches and usually can.
//
// If the largest model holds less than 95% of `num_images`, maps the scene
// again with the global mapper and replaces the models. The new models are used
// only if the largest one holds more images than before and every incremental
// model of at least 10 images agrees with one of them. Works on a temporary
// copy of the database next to the original, because calibration changes
// cameras and two-view geometries.
//
// Returns how many incremental models of at least 10 images were replaced, or
// zero if the models were left unchanged.
size_t RejoinSplitSolve(const std::filesystem::path& database_path,
                        const IncrementalPipelineOptions& options,
                        size_t num_images,
                        ReconstructionManager* manager,
                        const std::function<void()>& on_start,
                        const std::function<bool()>& check_if_stopped);

// Removes images with too few points to have a known position. The global
// mapper keeps them, sometimes far outside the scene, which would also make the
// scene look too large for HaveSameCameraLayout to notice any error.
void RemoveWeakImages(Reconstruction& model);

// Whether both models describe the same camera layout for the images that they
// share, up to a similarity transform.
bool HaveSameCameraLayout(const Reconstruction& model,
                          const Reconstruction& reference);

}  // namespace internal
}  // namespace colmap
