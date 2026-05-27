#pragma once

#include <cstddef>
#include <memory>
#include <unordered_map>
#include <vector>

#include "mpe/Collision/AABB.h"
#include "mpe/Core/RigidBody.h"

namespace mpe {

struct BodyPair {
    RigidBody* bodyA = nullptr;
    RigidBody* bodyB = nullptr;
};

struct BroadphasePairInfo {
    BodyPair pair;
    std::size_t lifetime = 0;
    bool isNew = false;
};

struct BroadphaseProxyDebug {
    RigidBody* body = nullptr;
    AABB aabb;
};

struct BroadphaseStats {
    std::size_t proxyCount = 0;
    std::size_t proxyInsertions = 0;
    std::size_t proxyRemovals = 0;
    std::size_t finitePairChecks = 0;
    std::size_t planePairs = 0;
    std::size_t filteredPairs = 0;
    std::size_t candidatePairs = 0;
    std::size_t newPairs = 0;
    std::size_t persistentPairs = 0;
    std::size_t removedPairs = 0;
    std::size_t sortSwaps = 0;
    std::size_t maxPairLifetime = 0;
    float averagePairLifetime = 0.0f;
};

class Broadphase {
public:
    std::vector<BodyPair> computePairs(
        const std::vector<std::shared_ptr<RigidBody>>& bodies) const;
};

class BroadphaseCache {
public:
    std::vector<BodyPair> computePairs(
        const std::vector<std::shared_ptr<RigidBody>>& bodies);

    void clear();

    const BroadphaseStats& getStats() const;
    const std::vector<BroadphasePairInfo>& getPairInfos() const;
    const std::vector<BroadphaseProxyDebug>& getProxiesForDebug() const;

private:
    struct Proxy {
        RigidBody* body = nullptr;
        AABB aabb;
        bool touched = false;
    };

    struct PairKey {
        const RigidBody* bodyA = nullptr;
        const RigidBody* bodyB = nullptr;

        bool operator==(const PairKey& rhs) const;
    };

    struct PairKeyHash {
        std::size_t operator()(const PairKey& key) const;
    };

    static PairKey makePairKey(const RigidBody* bodyA, const RigidBody* bodyB);

    Proxy* findProxy(RigidBody* body);
    void rebuildProxyDebug();
    std::size_t insertionSortProxies();
    void updatePairLifetimes(const std::vector<BodyPair>& pairs);

    std::vector<Proxy> m_proxies;
    std::vector<BroadphaseProxyDebug> m_proxyDebug;
    std::vector<BroadphasePairInfo> m_pairInfos;
    std::unordered_map<PairKey, std::size_t, PairKeyHash> m_pairLifetimes;
    BroadphaseStats m_stats;
};

} // namespace mpe
