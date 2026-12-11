#pragma once
#include "coupon.hpp"
#include <filesystem>

// Diagnostic data only. Exclusively creates a new file; caller must preflight first.
void write_motion_csv_new(const std::filesystem::path& path,const kinexis::Machine& machine,
                          const kinexis::CouponConfig& config,const kinexis::CouponResult& motion,
                          bool adaptive_identity=false);
