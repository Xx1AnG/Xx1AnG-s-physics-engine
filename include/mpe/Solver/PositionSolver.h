#pragma once

#include <vector>

#include "mpe/Core/Contact.h"

namespace mpe {

class PositionSolver {
public:
    PositionSolver(float correctionPercent = 0.8f, float penetrationSlop = 0.001f);

    void solve(const std::vector<Contact>& contacts) const;

private:
    float m_correctionPercent;
    float m_penetrationSlop;
};

} // namespace mpe
