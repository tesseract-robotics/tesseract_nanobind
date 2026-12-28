#pragma once
#include <Eigen/Core>
#include <vector>

namespace tesseract::common {
using VectorVector3d = std::vector<Eigen::Vector3d>;
}

namespace tesseract::vertices {
void scaleVertices(common::VectorVector3d& vertices, const Eigen::Vector3d& scale);
void scaleVertices(common::VectorVector3d& vertices, const Eigen::Vector3d& center, const Eigen::Vector3d& scale);
}
