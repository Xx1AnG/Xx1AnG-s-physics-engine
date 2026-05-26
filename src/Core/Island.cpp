#include "mpe/Core/Island.h"

#include <cstddef>
#include <unordered_map>

namespace mpe {

namespace {

bool isDynamicBody(const RigidBody* body) {
    return body && !body->isStatic();
}

class DisjointSet {
public:
    explicit DisjointSet(std::size_t count)
        : m_parent(count),
          m_rank(count, 0) {
        for (std::size_t i = 0; i < count; ++i) {
            m_parent[i] = i;
        }
    }

    std::size_t find(std::size_t value) {
        if (m_parent[value] != value) {
            m_parent[value] = find(m_parent[value]);
        }

        return m_parent[value];
    }

    void unite(std::size_t a, std::size_t b) {
        std::size_t rootA = find(a);
        std::size_t rootB = find(b);
        if (rootA == rootB) {
            return;
        }

        if (m_rank[rootA] < m_rank[rootB]) {
            m_parent[rootA] = rootB;
        } else if (m_rank[rootA] > m_rank[rootB]) {
            m_parent[rootB] = rootA;
        } else {
            m_parent[rootB] = rootA;
            ++m_rank[rootA];
        }
    }

private:
    std::vector<std::size_t> m_parent;
    std::vector<std::size_t> m_rank;
};

} // namespace

std::vector<Island> IslandBuilder::build(
    const std::vector<std::shared_ptr<RigidBody>>& bodies,
    const std::vector<Contact>& contacts) const {
    std::vector<RigidBody*> dynamicBodies;
    dynamicBodies.reserve(bodies.size());

    std::unordered_map<RigidBody*, std::size_t> bodyToIndex;
    for (const auto& body : bodies) {
        if (!body || body->isStatic()) {
            continue;
        }

        bodyToIndex[body.get()] = dynamicBodies.size();
        dynamicBodies.push_back(body.get());
    }

    DisjointSet disjointSet(dynamicBodies.size());

    for (const Contact& contact : contacts) {
        RigidBody* bodyA = isDynamicBody(contact.bodyA) ? contact.bodyA : nullptr;
        RigidBody* bodyB = isDynamicBody(contact.bodyB) ? contact.bodyB : nullptr;

        if (!bodyA || !bodyB) {
            continue;
        }

        const auto indexA = bodyToIndex.find(bodyA);
        const auto indexB = bodyToIndex.find(bodyB);
        if (indexA != bodyToIndex.end() && indexB != bodyToIndex.end()) {
            disjointSet.unite(indexA->second, indexB->second);
        }
    }

    std::unordered_map<std::size_t, std::size_t> rootToIsland;
    std::vector<Island> islands;

    for (RigidBody* body : dynamicBodies) {
        const std::size_t root = disjointSet.find(bodyToIndex[body]);
        auto islandIt = rootToIsland.find(root);
        if (islandIt == rootToIsland.end()) {
            const std::size_t islandIndex = islands.size();
            rootToIsland[root] = islandIndex;
            islands.push_back(Island());
            islandIt = rootToIsland.find(root);
        }

        islands[islandIt->second].bodies.push_back(body);
    }

    for (const Contact& contact : contacts) {
        RigidBody* islandBody = nullptr;
        if (isDynamicBody(contact.bodyA)) {
            islandBody = contact.bodyA;
        } else if (isDynamicBody(contact.bodyB)) {
            islandBody = contact.bodyB;
        }

        if (!islandBody) {
            continue;
        }

        const auto bodyIndex = bodyToIndex.find(islandBody);
        if (bodyIndex == bodyToIndex.end()) {
            continue;
        }

        const std::size_t root = disjointSet.find(bodyIndex->second);
        const auto islandIt = rootToIsland.find(root);
        if (islandIt != rootToIsland.end()) {
            islands[islandIt->second].contacts.push_back(contact);
        }
    }

    return islands;
}

} // namespace mpe
