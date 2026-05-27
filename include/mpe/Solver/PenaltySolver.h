#pragma once

#include <vector>

#include "mpe/Core/Contact.h"

namespace mpe {

class PenaltySolver {
public:
    explicit PenaltySolver(float forceScale = 1.0f);

    void solve(const std::vector<Contact>& contacts) const;

private:
    float m_forceScale;
};

} // namespace mpe
