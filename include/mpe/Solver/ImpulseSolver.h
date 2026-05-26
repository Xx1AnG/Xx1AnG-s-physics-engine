#pragma once

#include <cstddef>
#include <unordered_map>
#include <vector>

#include "mpe/Core/Contact.h"
#include "mpe/Math/Vec3.h"

namespace mpe {

struct ContactImpulse {
    float normalImpulse = 0.0f;
    float tangentImpulse = 0.0f;
    Vec3 tangent = Vec3();
};

struct ImpulseSolverStats {
    std::size_t iterations = 0;
    std::size_t contacts = 0;
    std::size_t warmStartedContacts = 0;
};

class ContactImpulseCache {
public:
    void beginFrame();
    void clear();
    void pruneUnused();
    std::size_t size() const;
    const ContactImpulse* findForDebug(const Contact& contact) const;

private:
    friend class ImpulseSolver;

    struct Key {
        const RigidBody* bodyA = nullptr;
        const RigidBody* bodyB = nullptr;
        bool hasFeature = false;
        int featureType = 0;
        int featureA = -1;
        int featureB = -1;
        int featureC = -1;
        int featureD = -1;
        int pointX = 0;
        int pointY = 0;
        int pointZ = 0;
        int normalX = 0;
        int normalY = 0;
        int normalZ = 0;

        bool operator==(const Key& rhs) const;
    };

    struct KeyHash {
        std::size_t operator()(const Key& key) const;
    };

    struct Entry {
        ContactImpulse impulse;
        std::size_t lastUsedFrame = 0;
    };

    static Key makeKey(const Contact& contact);

    ContactImpulse* find(const Contact& contact);
    ContactImpulse& getOrCreate(const Contact& contact);

    std::unordered_map<Key, Entry, KeyHash> m_entries;
    std::size_t m_frame = 0;
};

class ImpulseSolver {
public:
    ImpulseSolverStats solve(const std::vector<Contact>& contacts) const;
    ImpulseSolverStats solve(const std::vector<Contact>& contacts, int iterations) const;
    ImpulseSolverStats solve(const std::vector<Contact>& contacts,
                             ContactImpulseCache& cache,
                             bool warmStart,
                             float warmStartScale = 1.0f,
                             int iterations = 1) const;
};

} // namespace mpe
