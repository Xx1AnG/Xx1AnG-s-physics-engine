#pragma once

#include <cstddef>

namespace mpe {

struct WorldStats {
    std::size_t broadphasePairs = 0;
    std::size_t broadphaseProxies = 0;
    std::size_t broadphaseProxyInsertions = 0;
    std::size_t broadphaseProxyRemovals = 0;
    std::size_t broadphaseFinitePairChecks = 0;
    std::size_t broadphaseFilteredPairs = 0;
    std::size_t broadphaseNewPairs = 0;
    std::size_t broadphasePersistentPairs = 0;
    std::size_t broadphaseRemovedPairs = 0;
    std::size_t broadphaseSortSwaps = 0;
    std::size_t broadphaseMaxPairLifetime = 0;
    float broadphaseAveragePairLifetime = 0.0f;
    std::size_t contacts = 0;
    std::size_t penaltyContacts = 0;
    std::size_t velocityIterations = 0;
    std::size_t velocityContacts = 0;
    std::size_t velocityIslandSolves = 0;
    std::size_t velocityNormalBlockSolves = 0;
    std::size_t velocityFrictionBlockSolves = 0;
    std::size_t positionIterations = 0;
    std::size_t positionContacts = 0;
    std::size_t positionIslandSolves = 0;
    std::size_t postPositionContacts = 0;
    std::size_t postPositionIslandSolves = 0;
    std::size_t postPositionNormalBlockSolves = 0;
    std::size_t postPositionFrictionBlockSolves = 0;
    std::size_t warmStartedContacts = 0;
    std::size_t cachedImpulses = 0;
    std::size_t islands = 0;
    std::size_t activeIslands = 0;
    std::size_t sleepingIslands = 0;
    std::size_t awakeBodies = 0;
    std::size_t sleepingBodies = 0;
    std::size_t wokenBodies = 0;
    std::size_t bodiesPutToSleep = 0;
};

} // namespace mpe
