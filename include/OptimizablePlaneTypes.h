#ifndef ORB_SLAM3_OPTIMIZABLE_PLANE_TYPES_H
#define ORB_SLAM3_OPTIMIZABLE_PLANE_TYPES_H

#include "Thirdparty/g2o/g2o/core/base_binary_edge.h"
#include "Thirdparty/g2o/g2o/core/base_unary_edge.h"
#include "Thirdparty/g2o/g2o/core/base_vertex.h"
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <algorithm>

namespace ORB_SLAM3
{

namespace PlaneOptimization
{

inline Eigen::Vector4d NormalizePlane(const Eigen::Vector4d& plane)
{
    Eigen::Vector4d normalized = Eigen::Vector4d::Zero();
    if(!plane.allFinite())
        return normalized;

    const double normalNorm = plane.head<3>().norm();
    if(normalNorm <= 1e-9 || !std::isfinite(normalNorm))
        return normalized;

    normalized = plane / normalNorm;
    return normalized;
}

inline Eigen::Vector4d TransformPlaneWorldToCamera(const Eigen::Vector4d& planeW,
                                                   const g2o::SE3Quat& Tcw)
{
    const Eigen::Vector4d planeWN = NormalizePlane(planeW);
    if(planeWN.head<3>().squaredNorm() <= 1e-18)
        return Eigen::Vector4d::Zero();

    Eigen::Vector4d planeC = Eigen::Vector4d::Zero();
    const Eigen::Vector3d normalC = Tcw.rotation().toRotationMatrix() * planeWN.head<3>();
    const double distanceC = planeWN[3] - normalC.dot(Tcw.translation());
    planeC.head<3>() = normalC;
    planeC[3] = distanceC;
    return NormalizePlane(planeC);
}

inline Eigen::Vector4d AlignPlaneSignToReference(Eigen::Vector4d plane,
                                                 const Eigen::Vector4d& reference)
{
    if(plane.head<3>().dot(reference.head<3>()) < 0.0)
        plane = -plane;
    return plane;
}

inline double PlaneAzimuth(const Eigen::Vector3d& v)
{
    return std::atan2(v.y(), v.x());
}

inline double PlaneElevation(const Eigen::Vector3d& v)
{
    return std::atan2(v.z(), v.head<2>().norm());
}

inline Eigen::Matrix3d PlaneNormalRotation(const Eigen::Vector3d& normal)
{
    const double azimuth = PlaneAzimuth(normal);
    const double elevation = PlaneElevation(normal);
    const Eigen::AngleAxisd azimuthRotation(azimuth, Eigen::Vector3d::UnitZ());
    const Eigen::AngleAxisd elevationRotation(-elevation, Eigen::Vector3d::UnitY());
    return (azimuthRotation * elevationRotation).toRotationMatrix();
}

inline Eigen::Vector3d AngularDistanceResidual(const Eigen::Vector4d& prediction,
                                               const Eigen::Vector4d& measurement)
{
    Eigen::Vector3d residual = Eigen::Vector3d::Zero();
    const Eigen::Vector4d predictionN = NormalizePlane(prediction);
    const Eigen::Vector4d measurementN = NormalizePlane(measurement);
    if(predictionN.head<3>().squaredNorm() <= 1e-18 ||
       measurementN.head<3>().squaredNorm() <= 1e-18)
        return residual;

    const Eigen::Matrix3d R = PlaneNormalRotation(predictionN.head<3>()).transpose();
    const Eigen::Vector3d localMeasuredNormal = R * measurementN.head<3>();
    residual[0] = PlaneAzimuth(localMeasuredNormal);
    residual[1] = PlaneElevation(localMeasuredNormal);
    residual[2] = measurementN[3] - predictionN[3];
    return residual;
}

inline bool IsValidPlane(const Eigen::Vector4d& plane)
{
    return plane.allFinite() && plane.head<3>().squaredNorm() > 1e-18;
}

inline void BuildTangentBasis(const Eigen::Vector3d& normal,
                              Eigen::Vector3d& basis1,
                              Eigen::Vector3d& basis2)
{
    const Eigen::Vector3d n = normal.normalized();
    const Eigen::Vector3d reference = std::abs(n.z()) < 0.9 ?
                                      Eigen::Vector3d::UnitZ() :
                                      Eigen::Vector3d::UnitY();
    basis1 = n.cross(reference);
    if(basis1.squaredNorm() <= 1e-18)
        basis1 = n.cross(Eigen::Vector3d::UnitX());
    basis1.normalize();
    basis2 = n.cross(basis1).normalized();
}

} // namespace PlaneOptimization

class VertexLocalMapPlane : public g2o::BaseVertex<3, Eigen::Vector4d>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    VertexLocalMapPlane() = default;

    bool read(std::istream& is) override
    {
        Eigen::Vector4d plane;
        for(int i = 0; i < 4; ++i)
            is >> plane[i];
        setEstimate(PlaneOptimization::NormalizePlane(plane));
        return true;
    }

    bool write(std::ostream& os) const override
    {
        const Eigen::Vector4d plane = estimate();
        for(int i = 0; i < 4; ++i)
            os << plane[i] << " ";
        return os.good();
    }

    void setToOriginImpl() override
    {
        _estimate << 1.0, 0.0, 0.0, 0.0;
    }

    void oplusImpl(const double* update) override
    {
        Eigen::Map<const Eigen::Vector3d> delta(update);
        const Eigen::Vector4d current = PlaneOptimization::NormalizePlane(_estimate);
        if(!PlaneOptimization::IsValidPlane(current))
            return;

        Eigen::Vector3d basis1;
        Eigen::Vector3d basis2;
        PlaneOptimization::BuildTangentBasis(current.head<3>(), basis1, basis2);

        Eigen::Vector4d updated = current;
        Eigen::Vector3d normal = current.head<3>() + delta[0] * basis1 + delta[1] * basis2;
        const double normalNorm = normal.norm();
        if(normalNorm <= 1e-9 || !std::isfinite(normalNorm))
            return;

        normal /= normalNorm;
        updated.head<3>() = normal;
        updated[3] = current[3] + delta[2];
        updated = PlaneOptimization::NormalizePlane(updated);
        _estimate = PlaneOptimization::AlignPlaneSignToReference(updated, current);
    }

    bool HasValidEstimate() const
    {
        return PlaneOptimization::IsValidPlane(PlaneOptimization::NormalizePlane(_estimate));
    }
};

class EdgePlaneVariable : public g2o::BaseBinaryEdge<4, Eigen::Vector4d, VertexLocalMapPlane, g2o::VertexSE3Expmap>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    EdgePlaneVariable() = default;

    bool read(std::istream&) override
    {
        return false;
    }

    bool write(std::ostream&) const override
    {
        return false;
    }

    void computeError() override
    {
        const VertexLocalMapPlane* pPlaneVertex = static_cast<const VertexLocalMapPlane*>(_vertices[0]);
        const g2o::VertexSE3Expmap* pPoseVertex = static_cast<const g2o::VertexSE3Expmap*>(_vertices[1]);
        if(!pPlaneVertex || !pPoseVertex)
        {
            _error.setZero();
            return;
        }

        Eigen::Vector4d prediction = PlaneOptimization::TransformPlaneWorldToCamera(pPlaneVertex->estimate(), pPoseVertex->estimate());
        const Eigen::Vector4d measurement = PlaneOptimization::NormalizePlane(_measurement);
        if(!PlaneOptimization::IsValidPlane(prediction) ||
           !PlaneOptimization::IsValidPlane(measurement))
        {
            _error.setZero();
            return;
        }

        prediction = PlaneOptimization::AlignPlaneSignToReference(prediction, measurement);
        _error = prediction - measurement;
    }
};

class EdgePlaneVariableAngularDistance : public g2o::BaseBinaryEdge<3, Eigen::Vector4d, VertexLocalMapPlane, g2o::VertexSE3Expmap>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    EdgePlaneVariableAngularDistance() = default;

    bool read(std::istream&) override
    {
        return false;
    }

    bool write(std::ostream&) const override
    {
        return false;
    }

    void computeError() override
    {
        const VertexLocalMapPlane* pPlaneVertex = static_cast<const VertexLocalMapPlane*>(_vertices[0]);
        const g2o::VertexSE3Expmap* pPoseVertex = static_cast<const g2o::VertexSE3Expmap*>(_vertices[1]);
        if(!pPlaneVertex || !pPoseVertex)
        {
            _error.setZero();
            return;
        }

        Eigen::Vector4d prediction = PlaneOptimization::TransformPlaneWorldToCamera(pPlaneVertex->estimate(), pPoseVertex->estimate());
        const Eigen::Vector4d measurement = PlaneOptimization::NormalizePlane(_measurement);
        if(!PlaneOptimization::IsValidPlane(prediction) ||
           !PlaneOptimization::IsValidPlane(measurement))
        {
            _error.setZero();
            return;
        }

        prediction = PlaneOptimization::AlignPlaneSignToReference(prediction, measurement);
        _error = PlaneOptimization::AngularDistanceResidual(prediction, measurement);
    }
};

class EdgePlaneOnlyPose : public g2o::BaseUnaryEdge<4, Eigen::Vector4d, g2o::VertexSE3Expmap>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    EdgePlaneOnlyPose() = default;

    bool read(std::istream&) override
    {
        return false;
    }

    bool write(std::ostream&) const override
    {
        return false;
    }

    void computeError() override
    {
        const g2o::VertexSE3Expmap* pVertex = static_cast<const g2o::VertexSE3Expmap*>(_vertices[0]);
        if(!pVertex)
        {
            _error.setZero();
            return;
        }

        Eigen::Vector4d prediction = PlaneOptimization::TransformPlaneWorldToCamera(planeW, pVertex->estimate());
        const Eigen::Vector4d measurement = PlaneOptimization::NormalizePlane(_measurement);
        if(prediction.head<3>().squaredNorm() <= 1e-18 ||
           measurement.head<3>().squaredNorm() <= 1e-18)
        {
            _error.setZero();
            return;
        }

        if(prediction.head<3>().dot(measurement.head<3>()) < 0.0)
            prediction = -prediction;

        _error = prediction - measurement;
    }

    Eigen::Vector4d planeW = Eigen::Vector4d::Zero();
};

class EdgePlaneOnlyPoseAngularDistance : public g2o::BaseUnaryEdge<3, Eigen::Vector4d, g2o::VertexSE3Expmap>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    EdgePlaneOnlyPoseAngularDistance() = default;

    bool read(std::istream&) override
    {
        return false;
    }

    bool write(std::ostream&) const override
    {
        return false;
    }

    void computeError() override
    {
        const g2o::VertexSE3Expmap* pVertex = static_cast<const g2o::VertexSE3Expmap*>(_vertices[0]);
        if(!pVertex)
        {
            _error.setZero();
            return;
        }

        Eigen::Vector4d prediction = PlaneOptimization::TransformPlaneWorldToCamera(planeW, pVertex->estimate());
        const Eigen::Vector4d measurement = PlaneOptimization::NormalizePlane(_measurement);
        if(!PlaneOptimization::IsValidPlane(prediction) ||
           !PlaneOptimization::IsValidPlane(measurement))
        {
            _error.setZero();
            return;
        }

        prediction = PlaneOptimization::AlignPlaneSignToReference(prediction, measurement);
        _error = PlaneOptimization::AngularDistanceResidual(prediction, measurement);
    }

    Eigen::Vector4d planeW = Eigen::Vector4d::Zero();
};

class EdgeParallelPlaneOnlyPose : public g2o::BaseUnaryEdge<3, Eigen::Vector3d, g2o::VertexSE3Expmap>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    EdgeParallelPlaneOnlyPose() = default;

    bool read(std::istream&) override
    {
        return false;
    }

    bool write(std::ostream&) const override
    {
        return false;
    }

    void computeError() override
    {
        const g2o::VertexSE3Expmap* pVertex = static_cast<const g2o::VertexSE3Expmap*>(_vertices[0]);
        if(!pVertex)
        {
            _error.setZero();
            return;
        }

        const Eigen::Vector4d predictionPlane = PlaneOptimization::TransformPlaneWorldToCamera(planeW, pVertex->estimate());
        Eigen::Vector3d prediction = predictionPlane.head<3>();
        Eigen::Vector3d measurement = _measurement;
        const double predictionNorm = prediction.norm();
        const double measurementNorm = measurement.norm();
        if(predictionNorm <= 1e-9 || measurementNorm <= 1e-9 ||
           !std::isfinite(predictionNorm) || !std::isfinite(measurementNorm))
        {
            _error.setZero();
            return;
        }

        prediction /= predictionNorm;
        measurement /= measurementNorm;
        if(prediction.dot(measurement) < 0.0)
            prediction = -prediction;

        _error = prediction.cross(measurement);
    }

    Eigen::Vector4d planeW = Eigen::Vector4d::Zero();
};

class EdgeVerticalPlaneOnlyPose : public g2o::BaseUnaryEdge<1, Eigen::Vector3d, g2o::VertexSE3Expmap>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    EdgeVerticalPlaneOnlyPose() = default;

    bool read(std::istream&) override
    {
        return false;
    }

    bool write(std::ostream&) const override
    {
        return false;
    }

    void computeError() override
    {
        const g2o::VertexSE3Expmap* pVertex = static_cast<const g2o::VertexSE3Expmap*>(_vertices[0]);
        if(!pVertex)
        {
            _error.setZero();
            return;
        }

        const Eigen::Vector4d predictionPlane = PlaneOptimization::TransformPlaneWorldToCamera(planeW, pVertex->estimate());
        Eigen::Vector3d prediction = predictionPlane.head<3>();
        Eigen::Vector3d measurement = _measurement;
        const double predictionNorm = prediction.norm();
        const double measurementNorm = measurement.norm();
        if(predictionNorm <= 1e-9 || measurementNorm <= 1e-9 ||
           !std::isfinite(predictionNorm) || !std::isfinite(measurementNorm))
        {
            _error.setZero();
            return;
        }

        prediction /= predictionNorm;
        measurement /= measurementNorm;
        _error[0] = prediction.dot(measurement);
    }

    Eigen::Vector4d planeW = Eigen::Vector4d::Zero();
};

} // namespace ORB_SLAM3

#endif // ORB_SLAM3_OPTIMIZABLE_PLANE_TYPES_H
