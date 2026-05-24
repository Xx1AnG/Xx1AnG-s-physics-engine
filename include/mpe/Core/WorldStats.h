#pragma once

#include <cstddef>

namespace mpe {

struct WorldStats {
    std::size_t broadphasePairs = 0;
    std::size_t contacts = 0;
    std::size_t positionIterations = 0;
    std::size_t positionContacts = 0;
    std::size_t postPositionContacts = 0;
    std::size_t warmStartedContacts = 0;
    std::size_t cachedImpulses = 0;
};

} // namespace mpe
