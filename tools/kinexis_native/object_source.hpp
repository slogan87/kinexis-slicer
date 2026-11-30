#pragma once
#include "coupon.hpp"

// Restricted object fixture: all layers must have identical straight sparse fill.
std::vector<kinexis::CouponTrack> object_tracks(const kinexis::CouponConfig& config,
                                               bool perimeters,bool alternate);
