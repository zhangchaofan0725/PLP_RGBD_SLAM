#include "MapPlane.h"

#include "Frame.h"
#include "KeyFrame.h"
#include "Map.h"

namespace ORB_SLAM3
{

long unsigned int MapPlane::nNextId = 0;
std::mutex MapPlane::mGlobalMutex;

MapPlane::MapPlane()
    : mnId(0), mnFirstKFid(-1), mnFirstFrame(-1), nObs(0), mnTrackReferenceForFrame(0),
      mnLastFrameSeen(0), mnBALocalForKF(0), mnFuseCandidateForKF(0), mnOriginMapId(0),
      mpRefKF(nullptr), mnVisible(1), mnFound(1), mpMap(nullptr), mbBad(false),
      mpReplaced(nullptr)
{
    mWorldPos.setZero();
    mnId = nNextId++;
}

MapPlane::MapPlane(const Eigen::Vector4f &worldPos, KeyFrame* pRefKF, Map* pMap)
    : mnFirstKFid(pRefKF ? static_cast<long int>(pRefKF->mnId) : -1),
      mnFirstFrame(pRefKF ? static_cast<long int>(pRefKF->mnFrameId) : -1),
      nObs(0), mnTrackReferenceForFrame(0), mnLastFrameSeen(0), mnBALocalForKF(0),
      mnFuseCandidateForKF(0), mnOriginMapId(pMap ? pMap->GetId() : 0), mpRefKF(pRefKF),
      mnVisible(1), mnFound(1), mpMap(pMap), mbBad(false), mpReplaced(nullptr)
{
    SetWorldPos(worldPos);

    if(mpMap)
    {
        std::unique_lock<std::mutex> lock(mpMap->mMutexPlaneCreation);
        mnId = nNextId++;
    }
    else
    {
        mnId = nNextId++;
    }
}

MapPlane::MapPlane(const Eigen::Vector4f &worldPos, Map* pMap, Frame* pFrame, const int &idxF)
    : mnFirstKFid(-1), mnFirstFrame(pFrame ? static_cast<long int>(pFrame->mnId) : -1),
      nObs(0), mnTrackReferenceForFrame(0), mnLastFrameSeen(0), mnBALocalForKF(0),
      mnFuseCandidateForKF(0), mnOriginMapId(pMap ? pMap->GetId() : 0), mpRefKF(nullptr),
      mnVisible(1), mnFound(1), mpMap(pMap), mbBad(false), mpReplaced(nullptr)
{
    (void)idxF;
    SetWorldPos(worldPos);

    if(mpMap)
    {
        std::unique_lock<std::mutex> lock(mpMap->mMutexPlaneCreation);
        mnId = nNextId++;
    }
    else
    {
        mnId = nNextId++;
    }
}

void MapPlane::SetWorldPos(const Eigen::Vector4f &worldPos)
{
    std::unique_lock<std::mutex> lock2(mGlobalMutex);
    std::unique_lock<std::mutex> lock(mMutexPos);
    mWorldPos = worldPos;
}

Eigen::Vector4f MapPlane::GetWorldPos() const
{
    std::unique_lock<std::mutex> lock(mMutexPos);
    return mWorldPos;
}

void MapPlane::SetSupportPointsWorld(const PlaneSupportPointVector &supportPointsWorld)
{
    std::unique_lock<std::mutex> lock(mMutexPos);
    mvSupportPointsWorld = supportPointsWorld;
}

void MapPlane::AddSupportPointsWorld(const PlaneSupportPointVector &supportPointsWorld, size_t maxPoints)
{
    if(supportPointsWorld.empty() || maxPoints == 0)
        return;

    std::unique_lock<std::mutex> lock(mMutexPos);
    PlaneSupportPointVector combined;
    combined.reserve(mvSupportPointsWorld.size() + supportPointsWorld.size());
    combined.insert(combined.end(), mvSupportPointsWorld.begin(), mvSupportPointsWorld.end());
    combined.insert(combined.end(), supportPointsWorld.begin(), supportPointsWorld.end());

    if(combined.size() <= maxPoints)
    {
        mvSupportPointsWorld.swap(combined);
        return;
    }

    PlaneSupportPointVector bounded;
    bounded.reserve(maxPoints);
    if(maxPoints == 1)
    {
        bounded.push_back(combined.front());
    }
    else
    {
        const size_t lastIdx = combined.size() - 1;
        for(size_t i = 0; i < maxPoints; ++i)
        {
            const size_t srcIdx = (i * lastIdx) / (maxPoints - 1);
            bounded.push_back(combined[srcIdx]);
        }
    }
    mvSupportPointsWorld.swap(bounded);
}

PlaneSupportPointVector MapPlane::GetSupportPointsWorld() const
{
    std::unique_lock<std::mutex> lock(mMutexPos);
    return mvSupportPointsWorld;
}

size_t MapPlane::GetSupportPointCount() const
{
    std::unique_lock<std::mutex> lock(mMutexPos);
    return mvSupportPointsWorld.size();
}

KeyFrame* MapPlane::GetReferenceKeyFrame() const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    return mpRefKF;
}

std::map<KeyFrame*, size_t> MapPlane::GetObservations() const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    return mObservations;
}

int MapPlane::Observations() const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    return nObs;
}

void MapPlane::AddObservation(KeyFrame* pKF, int idx)
{
    if(!pKF || idx < 0)
        return;

    std::unique_lock<std::mutex> lock(mMutexFeatures);
    if(mObservations.count(pKF))
        return;

    mObservations[pKF] = static_cast<size_t>(idx);
    ++nObs;
}

void MapPlane::AddParallelObservation(KeyFrame* pKF, int idx)
{
    if(!pKF || idx < 0)
        return;

    std::unique_lock<std::mutex> lock(mMutexFeatures);
    if(mParallelObservations.count(pKF))
        return;

    mParallelObservations[pKF] = static_cast<size_t>(idx);
}

void MapPlane::AddVerticalObservation(KeyFrame* pKF, int idx)
{
    if(!pKF || idx < 0)
        return;

    std::unique_lock<std::mutex> lock(mMutexFeatures);
    if(mVerticalObservations.count(pKF))
        return;

    mVerticalObservations[pKF] = static_cast<size_t>(idx);
}

void MapPlane::EraseObservation(KeyFrame* pKF)
{
    if(!pKF)
        return;

    bool bBad = false;
    {
        std::unique_lock<std::mutex> lock(mMutexFeatures);
        auto it = mObservations.find(pKF);
        if(it == mObservations.end())
            return;

        mObservations.erase(it);
        --nObs;

        if(mpRefKF == pKF)
            mpRefKF = mObservations.empty() ? nullptr : mObservations.begin()->first;

        if(nObs <= 2)
            bBad = true;
    }

    if(bBad)
        SetBadFlag();
}

void MapPlane::EraseParallelObservation(KeyFrame* pKF)
{
    if(!pKF)
        return;

    std::unique_lock<std::mutex> lock(mMutexFeatures);
    mParallelObservations.erase(pKF);
}

void MapPlane::EraseVerticalObservation(KeyFrame* pKF)
{
    if(!pKF)
        return;

    std::unique_lock<std::mutex> lock(mMutexFeatures);
    mVerticalObservations.erase(pKF);
}

int MapPlane::GetIndexInKeyFrame(KeyFrame* pKF) const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    auto it = mObservations.find(pKF);
    if(it != mObservations.end())
        return static_cast<int>(it->second);
    return -1;
}

int MapPlane::GetIndexInParallelKeyFrame(KeyFrame* pKF) const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    auto it = mParallelObservations.find(pKF);
    if(it != mParallelObservations.end())
        return static_cast<int>(it->second);
    return -1;
}

int MapPlane::GetIndexInVerticalKeyFrame(KeyFrame* pKF) const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    auto it = mVerticalObservations.find(pKF);
    if(it != mVerticalObservations.end())
        return static_cast<int>(it->second);
    return -1;
}

bool MapPlane::IsInKeyFrame(KeyFrame* pKF) const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    return mObservations.count(pKF) > 0;
}

bool MapPlane::IsParallelInKeyFrame(KeyFrame* pKF) const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    return mParallelObservations.count(pKF) > 0;
}

bool MapPlane::IsVerticalInKeyFrame(KeyFrame* pKF) const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    return mVerticalObservations.count(pKF) > 0;
}

std::map<KeyFrame*, size_t> MapPlane::GetParallelObservations() const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    return mParallelObservations;
}

std::map<KeyFrame*, size_t> MapPlane::GetVerticalObservations() const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    return mVerticalObservations;
}

int MapPlane::ParallelObservations() const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    return static_cast<int>(mParallelObservations.size());
}

int MapPlane::VerticalObservations() const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    return static_cast<int>(mVerticalObservations.size());
}

void MapPlane::SetBadFlag()
{
    std::map<KeyFrame*, size_t> observations;
    std::map<KeyFrame*, size_t> parallelObservations;
    std::map<KeyFrame*, size_t> verticalObservations;
    {
        std::unique_lock<std::mutex> lock1(mMutexFeatures);
        std::unique_lock<std::mutex> lock2(mMutexPos);
        mbBad = true;
        observations = mObservations;
        parallelObservations = mParallelObservations;
        verticalObservations = mVerticalObservations;
        mObservations.clear();
        mParallelObservations.clear();
        mVerticalObservations.clear();
        mvSupportPointsWorld.clear();
    }

    for(const auto &entry : observations)
    {
        KeyFrame* pKF = entry.first;
        pKF->EraseMapPlaneMatch(static_cast<int>(entry.second));
    }

    for(const auto &entry : parallelObservations)
    {
        KeyFrame* pKF = entry.first;
        pKF->EraseMapParallelPlaneMatch(static_cast<int>(entry.second));
    }

    for(const auto &entry : verticalObservations)
    {
        KeyFrame* pKF = entry.first;
        pKF->EraseMapVerticalPlaneMatch(static_cast<int>(entry.second));
    }

    Map* pMap = GetMap();
    if(pMap)
        pMap->EraseMapPlane(this);
}

bool MapPlane::isBad() const
{
    std::unique_lock<std::mutex> lock1(mMutexFeatures, std::defer_lock);
    std::unique_lock<std::mutex> lock2(mMutexPos, std::defer_lock);
    std::lock(lock1, lock2);
    return mbBad;
}

void MapPlane::Replace(MapPlane* pMP)
{
    if(!pMP || pMP->mnId == mnId)
        return;

    int nVisible = 0;
    int nFound = 0;
    std::map<KeyFrame*, size_t> observations;
    std::map<KeyFrame*, size_t> parallelObservations;
    std::map<KeyFrame*, size_t> verticalObservations;
    PlaneSupportPointVector supportPointsWorld;
    {
        std::unique_lock<std::mutex> lock1(mMutexFeatures);
        std::unique_lock<std::mutex> lock2(mMutexPos);
        observations = mObservations;
        parallelObservations = mParallelObservations;
        verticalObservations = mVerticalObservations;
        supportPointsWorld = mvSupportPointsWorld;
        mObservations.clear();
        mParallelObservations.clear();
        mVerticalObservations.clear();
        mvSupportPointsWorld.clear();
        mbBad = true;
        nVisible = mnVisible;
        nFound = mnFound;
        mpReplaced = pMP;
    }

    for(const auto &entry : observations)
    {
        KeyFrame* pKF = entry.first;
        const int index = static_cast<int>(entry.second);

        if(!pMP->IsInKeyFrame(pKF))
        {
            pKF->ReplaceMapPlaneMatch(index, pMP);
            pMP->AddObservation(pKF, index);
        }
        else
        {
            pKF->EraseMapPlaneMatch(index);
        }
    }

    for(const auto &entry : parallelObservations)
    {
        KeyFrame* pKF = entry.first;
        const int index = static_cast<int>(entry.second);

        if(!pMP->IsParallelInKeyFrame(pKF))
        {
            pKF->ReplaceMapParallelPlaneMatch(index, pMP);
            pMP->AddParallelObservation(pKF, index);
        }
        else
        {
            pKF->EraseMapParallelPlaneMatch(index);
        }
    }

    for(const auto &entry : verticalObservations)
    {
        KeyFrame* pKF = entry.first;
        const int index = static_cast<int>(entry.second);

        if(!pMP->IsVerticalInKeyFrame(pKF))
        {
            pKF->ReplaceMapVerticalPlaneMatch(index, pMP);
            pMP->AddVerticalObservation(pKF, index);
        }
        else
        {
            pKF->EraseMapVerticalPlaneMatch(index);
        }
    }

    pMP->IncreaseFound(nFound);
    pMP->IncreaseVisible(nVisible);
    pMP->AddSupportPointsWorld(supportPointsWorld, pMP->GetSupportPointCount() + supportPointsWorld.size());

    Map* pMap = GetMap();
    if(pMap)
        pMap->EraseMapPlane(this);
}

MapPlane* MapPlane::GetReplaced() const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    return mpReplaced;
}

void MapPlane::IncreaseVisible(int n)
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    mnVisible += n;
}

void MapPlane::IncreaseFound(int n)
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    mnFound += n;
}

float MapPlane::GetFoundRatio() const
{
    std::unique_lock<std::mutex> lock(mMutexFeatures);
    if(mnVisible <= 0)
        return 0.0f;
    return static_cast<float>(mnFound) / static_cast<float>(mnVisible);
}

Map* MapPlane::GetMap() const
{
    std::unique_lock<std::mutex> lock(mMutexMap);
    return mpMap;
}

void MapPlane::UpdateMap(Map* pMap)
{
    std::unique_lock<std::mutex> lock(mMutexMap);
    mpMap = pMap;
}

} // namespace ORB_SLAM3
