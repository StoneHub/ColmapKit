// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "colmap/colmapkit/colmapkit.h"
#include "colmap/scene/reconstruction_manager.h"

namespace colmap::colmapkit {

void WriteSparseText(const colmap::ReconstructionManager& manager,
                     const std::vector<size_t>& order,
                     const std::filesystem::path& sparse_text_path);
void FillResultMetrics(const colmap::ReconstructionManager& manager,
                       const std::vector<size_t>& order,
                       ColmapKitSparseReconstructionResult* result);

}  // namespace colmap::colmapkit
