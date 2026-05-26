#pragma once

#include <memory>
#include <vector>

#include "mpe/Core/Contact.h"
#include "mpe/Core/RigidBody.h"

namespace mpe {

struct Island {
    std::vector<RigidBody*> bodies;
    std::vector<Contact> contacts;
};

class IslandBuilder {
public:
    std::vector<Island> build(const std::vector<std::shared_ptr<RigidBody>>& bodies,
                              const std::vector<Contact>& contacts) const;
};

} // namespace mpe
