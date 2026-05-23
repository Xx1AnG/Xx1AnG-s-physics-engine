#pragma once

#include <vector>

#include "mpe/Core/Contact.h"

namespace mpe {

class PenaltySolver {
public:
    PenaltySolver(float stiffness = 10000.0f, float damping = 80.0f);

    void solve(const std::vector<Contact>& contacts) const;

    float getStiffness() const;
    float getDamping() const;

private:
    float m_stiffness;
    float m_damping;
};

} // namespace mpe
