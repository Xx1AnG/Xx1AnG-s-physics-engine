#include "mpe/Collision/Broadphase.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <unordered_map>
#include <vector>

#include "mpe/Collision/AABB.h"
#include "mpe/Core/Shape.h"

namespace mpe {

namespace {

bool isPlane(const RigidBody& body) {
    return body.getShape() && body.getShape()->getType() == ShapeType::Plane;
}

bool passesCollisionFilter(const RigidBody& bodyA, const RigidBody& bodyB) {
    return bodyA.canCollideWith(bodyB);
}

BodyId bodyId(const RigidBody* body) {
    return body ? body->getId() : 0;
}

Vec3 absVec3(const Vec3& value) {
    return Vec3(std::fabs(value.x), std::fabs(value.y), std::fabs(value.z));
}

} // namespace

bool AABB::overlaps(const AABB& other) const {
    return min.x <= other.max.x && max.x >= other.min.x &&
           min.y <= other.max.y && max.y >= other.min.y &&
           min.z <= other.max.z && max.z >= other.min.z;
}

bool computeAABB(const RigidBody& body, AABB& outAABB) {
    if (!body.getShape()) {
        return false;
    }

    const Shape& shape = *body.getShape();
    const Vec3 position = body.getPosition();

    if (shape.getType() == ShapeType::Sphere) {
        const auto& sphere = static_cast<const SphereShape&>(shape);
        const Vec3 radius(sphere.radius, sphere.radius, sphere.radius);
        outAABB.min = position - radius;
        outAABB.max = position + radius;
        return true;
    }

    if (shape.getType() == ShapeType::Box) {
        const auto& box = static_cast<const BoxShape&>(shape);
        const Vec3 axisX = absVec3(body.getOrientation().rotate(Vec3(1.0f, 0.0f, 0.0f)));
        const Vec3 axisY = absVec3(body.getOrientation().rotate(Vec3(0.0f, 1.0f, 0.0f)));
        const Vec3 axisZ = absVec3(body.getOrientation().rotate(Vec3(0.0f, 0.0f, 1.0f)));
        const Vec3 extents(
            axisX.x * box.halfExtents.x + axisY.x * box.halfExtents.y + axisZ.x * box.halfExtents.z,
            axisX.y * box.halfExtents.x + axisY.y * box.halfExtents.y + axisZ.y * box.halfExtents.z,
            axisX.z * box.halfExtents.x + axisY.z * box.halfExtents.y + axisZ.z * box.halfExtents.z);

        outAABB.min = position - extents;
        outAABB.max = position + extents;
        return true;
    }

    if (shape.getType() == ShapeType::Capsule) {
        const auto& capsule = static_cast<const CapsuleShape&>(shape);
        const Vec3 axis = body.getOrientation().rotate(Vec3(0.0f, 1.0f, 0.0f));
        const Vec3 endpointA = position - axis * capsule.halfHeight;
        const Vec3 endpointB = position + axis * capsule.halfHeight;
        const Vec3 radius(capsule.radius, capsule.radius, capsule.radius);

        outAABB.min = Vec3(
            std::min(endpointA.x, endpointB.x),
            std::min(endpointA.y, endpointB.y),
            std::min(endpointA.z, endpointB.z)) - radius;
        outAABB.max = Vec3(
            std::max(endpointA.x, endpointB.x),
            std::max(endpointA.y, endpointB.y),
            std::max(endpointA.z, endpointB.z)) + radius;
        return true;
    }

    return false;
}

std::vector<BodyPair> Broadphase::computePairs(
    const std::vector<std::shared_ptr<RigidBody>>& bodies) const {
    BroadphaseCache cache;
    return cache.computePairs(bodies);
}

bool BroadphaseCache::PairKey::operator==(const PairKey& rhs) const {
    return bodyA == rhs.bodyA && bodyB == rhs.bodyB;
}

std::size_t BroadphaseCache::PairKeyHash::operator()(const PairKey& key) const {
    std::size_t seed = std::hash<BodyId>{}(key.bodyA);
    seed ^= std::hash<BodyId>{}(key.bodyB) + 0x9e3779b9u + (seed << 6) + (seed >> 2);
    return seed;
}

BroadphaseCache::PairKey BroadphaseCache::makePairKey(const RigidBody* bodyA,
                                                      const RigidBody* bodyB) {
    const BodyId idA = bodyId(bodyA);
    const BodyId idB = bodyId(bodyB);
    if (idB < idA) {
        return PairKey{idB, idA};
    }

    return PairKey{idA, idB};
}

BroadphaseCache::Proxy* BroadphaseCache::findProxy(RigidBody* body) {
    for (Proxy& proxy : m_proxies) {
        if (proxy.body == body) {
            return &proxy;
        }
    }

    return nullptr;
}

void BroadphaseCache::rebuildProxyDebug() {
    m_proxyDebug.clear();
    m_proxyDebug.reserve(m_proxies.size());

    for (const Proxy& proxy : m_proxies) {
        m_proxyDebug.push_back(BroadphaseProxyDebug{proxy.body, proxy.aabb});
    }
}

std::size_t BroadphaseCache::insertionSortProxies() {
    std::size_t swaps = 0;

    for (std::size_t i = 1; i < m_proxies.size(); ++i) {
        Proxy current = m_proxies[i];
        std::size_t j = i;

        while (j > 0 && current.aabb.min.x < m_proxies[j - 1].aabb.min.x) {
            m_proxies[j] = m_proxies[j - 1];
            --j;
            ++swaps;
        }

        m_proxies[j] = current;
    }

    return swaps;
}

void BroadphaseCache::updatePairLifetimes(const std::vector<BodyPair>& pairs) {
    std::unordered_map<PairKey, std::size_t, PairKeyHash> nextLifetimes;
    nextLifetimes.reserve(pairs.size());

    m_pairInfos.clear();
    m_pairInfos.reserve(pairs.size());

    std::size_t totalLifetime = 0;

    for (const BodyPair& pair : pairs) {
        const PairKey key = makePairKey(pair.bodyA, pair.bodyB);
        const auto oldLifetimeIt = m_pairLifetimes.find(key);
        const bool isNewPair = oldLifetimeIt == m_pairLifetimes.end();
        const std::size_t lifetime = isNewPair ? 1 : oldLifetimeIt->second + 1;

        nextLifetimes[key] = lifetime;
        m_pairInfos.push_back(BroadphasePairInfo{pair, lifetime, isNewPair});

        if (isNewPair) {
            ++m_stats.newPairs;
        } else {
            ++m_stats.persistentPairs;
        }

        m_stats.maxPairLifetime = std::max(m_stats.maxPairLifetime, lifetime);
        totalLifetime += lifetime;
    }

    m_stats.removedPairs =
        m_pairLifetimes.size() >= m_stats.persistentPairs
            ? m_pairLifetimes.size() - m_stats.persistentPairs
            : 0;
    m_stats.averagePairLifetime =
        pairs.empty() ? 0.0f : static_cast<float>(totalLifetime) / static_cast<float>(pairs.size());

    m_pairLifetimes = std::move(nextLifetimes);
}

std::vector<BodyPair> BroadphaseCache::computePairs(
    const std::vector<std::shared_ptr<RigidBody>>& bodies) {
    std::vector<BodyPair> pairs;
    m_stats = BroadphaseStats();

    const std::size_t oldProxyCount = m_proxies.size();
    for (Proxy& proxy : m_proxies) {
        proxy.touched = false;
    }

    for (std::size_t i = 0; i < bodies.size(); ++i) {
        if (!bodies[i] || !bodies[i]->getShape()) {
            continue;
        }

        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
            if (!bodies[j] || !bodies[j]->getShape()) {
                continue;
            }

            RigidBody& bodyA = *bodies[i];
            RigidBody& bodyB = *bodies[j];

            if (bodyA.isStatic() && bodyB.isStatic()) {
                continue;
            }

            if (isPlane(bodyA) || isPlane(bodyB)) {
                if (!passesCollisionFilter(bodyA, bodyB)) {
                    ++m_stats.filteredPairs;
                    continue;
                }

                pairs.push_back(BodyPair{&bodyA, &bodyB});
                ++m_stats.planePairs;
            }
        }
    }

    for (const auto& body : bodies) {
        if (!body || !body->getShape() || isPlane(*body)) {
            continue;
        }

        AABB aabb;
        if (computeAABB(*body, aabb)) {
            Proxy* proxy = findProxy(body.get());
            if (proxy) {
                proxy->aabb = aabb;
                proxy->touched = true;
            } else {
                m_proxies.push_back(Proxy{body.get(), aabb, true});
                ++m_stats.proxyInsertions;
            }
        }
    }

    m_proxies.erase(
        std::remove_if(m_proxies.begin(),
                       m_proxies.end(),
                       [](const Proxy& proxy) {
                           return !proxy.touched;
                       }),
        m_proxies.end());
    m_stats.proxyRemovals =
        oldProxyCount + m_stats.proxyInsertions >= m_proxies.size()
            ? oldProxyCount + m_stats.proxyInsertions - m_proxies.size()
            : 0;

    m_stats.sortSwaps = insertionSortProxies();

    for (std::size_t i = 0; i < m_proxies.size(); ++i) {
        const Proxy& proxyA = m_proxies[i];

        for (std::size_t j = i + 1; j < m_proxies.size(); ++j) {
            const Proxy& proxyB = m_proxies[j];

            if (proxyB.aabb.min.x > proxyA.aabb.max.x) {
                break;
            }

            ++m_stats.finitePairChecks;

            RigidBody& bodyA = *proxyA.body;
            RigidBody& bodyB = *proxyB.body;
            if (bodyA.isStatic() && bodyB.isStatic()) {
                continue;
            }

            if (proxyA.aabb.overlaps(proxyB.aabb)) {
                if (!passesCollisionFilter(bodyA, bodyB)) {
                    ++m_stats.filteredPairs;
                    continue;
                }

                pairs.push_back(BodyPair{&bodyA, &bodyB});
            }
        }
    }

    m_stats.proxyCount = m_proxies.size();
    m_stats.candidatePairs = pairs.size();
    updatePairLifetimes(pairs);
    rebuildProxyDebug();

    return pairs;
}

void BroadphaseCache::clear() {
    m_proxies.clear();
    m_proxyDebug.clear();
    m_pairInfos.clear();
    m_pairLifetimes.clear();
    m_stats = BroadphaseStats();
}

const BroadphaseStats& BroadphaseCache::getStats() const {
    return m_stats;
}

const std::vector<BroadphasePairInfo>& BroadphaseCache::getPairInfos() const {
    return m_pairInfos;
}

const std::vector<BroadphaseProxyDebug>& BroadphaseCache::getProxiesForDebug() const {
    return m_proxyDebug;
}

} // namespace mpe
