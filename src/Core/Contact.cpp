#include "mpe/Core/Contact.h"

#include <cmath>
#include <cstddef>
#include <functional>

#include "mpe/Core/RigidBody.h"

namespace mpe {

namespace {

constexpr float kContactIdPointQuantization = 0.05f;
constexpr float kContactIdNormalQuantization = 0.05f;

int quantize(float value, float step) {
    return static_cast<int>(std::lround(value / step));
}

void hashCombine(std::size_t& seed, std::size_t value) {
    seed ^= value + 0x9e3779b97f4a7c15ull + (seed << 6) + (seed >> 2);
}

std::size_t bodyIdHash(const RigidBody* body) {
    return std::hash<BodyId>{}(body ? body->getId() : 0);
}

} // namespace

ContactId makeContactId(const Contact& contact) {
    std::size_t seed = bodyIdHash(contact.bodyA);
    hashCombine(seed, bodyIdHash(contact.bodyB));
    hashCombine(seed, std::hash<int>{}(static_cast<int>(contact.feature.type)));

    if (contact.feature.isValid()) {
        hashCombine(seed, std::hash<int>{}(contact.feature.featureA));
        hashCombine(seed, std::hash<int>{}(contact.feature.featureB));
        hashCombine(seed, std::hash<int>{}(contact.feature.featureC));
        hashCombine(seed, std::hash<int>{}(contact.feature.featureD));
    } else {
        hashCombine(
            seed,
            std::hash<int>{}(quantize(contact.point.x, kContactIdPointQuantization)));
        hashCombine(
            seed,
            std::hash<int>{}(quantize(contact.point.y, kContactIdPointQuantization)));
        hashCombine(
            seed,
            std::hash<int>{}(quantize(contact.point.z, kContactIdPointQuantization)));
        hashCombine(
            seed,
            std::hash<int>{}(quantize(contact.normal.x, kContactIdNormalQuantization)));
        hashCombine(
            seed,
            std::hash<int>{}(quantize(contact.normal.y, kContactIdNormalQuantization)));
        hashCombine(
            seed,
            std::hash<int>{}(quantize(contact.normal.z, kContactIdNormalQuantization)));
    }

    const ContactId id = static_cast<ContactId>(seed);
    return id == 0 ? 1 : id;
}

} // namespace mpe
