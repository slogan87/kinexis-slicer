#pragma once
#include "coupon.hpp"
#include "libslic3r/TriangleMesh.hpp"

Slic3r::TriangleMesh read_bounded_stl(const std::string& path,const kinexis::CouponConfig& config);
