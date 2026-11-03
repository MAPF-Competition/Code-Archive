#pragma once
#include <array>
#include <cstdint>

namespace rovnou {

struct SupplyLedger {
    uint32_t required = 0;
    uint32_t processed = 0;
    uint32_t admitted = 0;
    uint32_t evicted = 0;

    float supply_ratio_ewma = 0.0F;
    float completions_ewma = 0.0F;

    struct Snapshot {
        int32_t k_active = 0;
        float supply_ratio = 0.0F;
        float completions = 0.0F;
        uint32_t epoch = 0;
    };

    std::array<Snapshot, 64> ring{};
    uint32_t ring_head = 0;

    float supply_ratio() const {
        return required == 0 ? 1.0F
                             : static_cast<float>(processed) /
                                   static_cast<float>(required);
    }

    SupplyLedger with_required(uint32_t value) const {
        SupplyLedger next = *this;
        next.required = value;
        next.supply_ratio_ewma = next.supply_ratio();
        return next;
    }

    SupplyLedger with_processed(uint32_t value) const {
        SupplyLedger next = *this;
        next.processed = value;
        next.supply_ratio_ewma = next.supply_ratio();
        return next;
    }

    SupplyLedger with_admitted(uint32_t delta) const {
        SupplyLedger next = *this;
        next.admitted += delta;
        return next;
    }

    SupplyLedger with_evicted(uint32_t delta) const {
        SupplyLedger next = *this;
        next.evicted += delta;
        return next;
    }
};

}  // namespace rovnou
