#pragma once
#include "coupon.hpp"

namespace kinexis {
struct AdaptiveChain {
    std::vector<CouponTrack> legs;
    // Pairwise permission candidates, not collision exemptions: 1 local, 2 lateral.
    std::vector<std::vector<unsigned char>> contacts;
};
AdaptiveChain check_adaptive_chain(const CouponConfig& config,const std::vector<CouponTrack>& legs);
}
