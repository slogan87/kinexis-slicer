#pragma once
#include "coupon.hpp"

namespace kinexis {
struct MaterialResult {
    size_t intervals_checked=0, deposited_cells=0, tracks=0;
    size_t candidate_pairs=0, permitted_contact_pairs=0, work=0;
    size_t permitted_corner_pairs=0,permitted_seam_pairs=0;
    size_t permitted_wall_pairs=0;
    size_t permitted_adjacent_pairs=0;
    size_t permitted_wall_side_pairs=0;
    size_t solid_strip_support_checks=0;
};
// Generated quadratic-coupon trajectories only. Bounded local-tangent beads,
// chronological insertion, straight legs and bounded orthogonal joints/seams.
MaterialResult check_material(const CouponConfig& coupon,const CouponResult& motion,
                              double tip_radius,double separation_margin,
                              size_t work_budget=2000000);
}
