/**
* This file is part of ORB-SLAM3
*
* Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gomez Rodriguez, Jose M.M. Montiel and Juan D. Tardos, University of Zaragoza.
* Copyright (C) 2014-2016 Raul Mur-Artal, Jose M.M. Montiel and Juan D. Tardos, University of Zaragoza.
*
* ORB-SLAM3 is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
* License as published by the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*/

#ifndef MAPPLANE_H
#define MAPPLANE_H

#include <Eigen/Core>

#include <map>
#include <mutex>
#include <vector>

#include "PlaneTypes.h"

namespace ORB_SLAM3
{

class Frame;
class KeyFrame;
class Map;

class MapPlane
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    MapPlane();
    MapPlane(const Eigen::Vector4f &worldPos, KeyFrame* pRefKF, Map* pMap);
    MapPlane(const Eigen::Vector4f &worldPos, Map* pMap, Frame* pFrame, const int &idxF);

    void SetWorldPos(const Eigen::Vector4f &worldPos);
    Eigen::Vector4f GetWorldPos() const;
    void SetSupportPointsWorld(const PlaneSupportPointVector &supportPointsWorld);
    void AddSupportPointsWorld(const PlaneSupportPointVector &supportPointsWorld, size_t maxPoints);
    PlaneSupportPointVector GetSupportPointsWorld() const;
    size_t GetSupportPointCount() const;

    KeyFrame* GetReferenceKeyFrame() const;
    std::map<KeyFrame*, size_t> GetObservations() const;
    int Observations() const;

    void AddObservation(KeyFrame* pKF, int idx);
    void AddParallelObservation(KeyFrame* pKF, int idx);
    void AddVerticalObservation(KeyFrame* pKF, int idx);
    void EraseObservation(KeyFrame* pKF);
    void EraseParallelObservation(KeyFrame* pKF);
    void EraseVerticalObservation(KeyFrame* pKF);
    int GetIndexInKeyFrame(KeyFrame* pKF) const;
    int GetIndexInParallelKeyFrame(KeyFrame* pKF) const;
    int GetIndexInVerticalKeyFrame(KeyFrame* pKF) const;
    bool IsInKeyFrame(KeyFrame* pKF) const;
    bool IsParallelInKeyFrame(KeyFrame* pKF) const;
    bool IsVerticalInKeyFrame(KeyFrame* pKF) const;
    std::map<KeyFrame*, size_t> GetParallelObservations() const;
    std::map<KeyFrame*, size_t> GetVerticalObservations() const;
    int ParallelObservations() const;
    int VerticalObservations() const;

    void SetBadFlag();
    bool isBad() const;
    void Replace(MapPlane* pMP);
    MapPlane* GetReplaced() const;

    void IncreaseVisible(int n = 1);
    void IncreaseFound(int n = 1);
    float GetFoundRatio() const;
    inline int GetFound() const
    {
        return mnFound;
    }

    Map* GetMap() const;
    void UpdateMap(Map* pMap);

    static long unsigned int nNextId;
    static std::mutex mGlobalMutex;
    long unsigned int mnId;
    long int mnFirstKFid;
    long int mnFirstFrame;
    int nObs;

    long unsigned int mnTrackReferenceForFrame;
    long unsigned int mnLastFrameSeen;
    long unsigned int mnBALocalForKF;
    long unsigned int mnFuseCandidateForKF;
    unsigned int mnOriginMapId;

private:
    mutable std::mutex mMutexPos;
    mutable std::mutex mMutexFeatures;
    mutable std::mutex mMutexMap;

    Eigen::Vector4f mWorldPos;
    PlaneSupportPointVector mvSupportPointsWorld;
    std::map<KeyFrame*, size_t> mObservations;
    std::map<KeyFrame*, size_t> mParallelObservations;
    std::map<KeyFrame*, size_t> mVerticalObservations;
    KeyFrame* mpRefKF;
    int mnVisible;
    int mnFound;
    Map* mpMap;
    bool mbBad;
    MapPlane* mpReplaced;
};

} // namespace ORB_SLAM3

#endif // MAPPLANE_H
