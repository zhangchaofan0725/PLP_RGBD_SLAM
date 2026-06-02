#ifndef PLANE_TYPES_H
#define PLANE_TYPES_H

#include <Eigen/Core>
#include <Eigen/StdVector>

#include <vector>

namespace ORB_SLAM3
{

typedef std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>> PlaneSupportPointVector;

} // namespace ORB_SLAM3

#endif // PLANE_TYPES_H
