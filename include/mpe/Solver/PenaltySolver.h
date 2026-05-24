#pragma once

#include <vector>

#include "mpe/Core/Contact.h"

namespace mpe {

class PenaltySolver {
public:
    void solve(const std::vector<Contact>& contacts) const;
};

} // namespace mpe
