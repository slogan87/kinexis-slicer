#include "motion_csv.hpp"
#include <cstdio>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace {
std::string field(const std::string& value) {
    std::string escaped="\"";
    for(char c:value) {if(c=='\"') escaped+='\"'; escaped+=c;}
    return escaped+'\"';
}
}
void write_motion_csv_new(const std::filesystem::path& path,const kinexis::Machine& machine,
                          const kinexis::CouponConfig& config,const kinexis::CouponResult& motion,bool adaptive_identity) {
    // C11 exclusive creation protects an existing file, including concurrent runs.
#ifdef _WIN32
    FILE* file=nullptr;
    _wfopen_s(&file,path.c_str(),L"wx");
#else
    FILE* file=std::fopen(path.c_str(),"wx");
#endif
    if(!file) throw std::runtime_error("cannot exclusively create new motion CSV");
    try {
        auto write=[&](const std::string& text) {
            if(std::fwrite(text.data(),1,text.size(),file)!=text.size())
                throw std::runtime_error("motion CSV write failed");
        };
        std::ostringstream line;
        line.exceptions(std::ios::badbit|std::ios::failbit);
        line.imbue(std::locale::classic()); line<<std::setprecision(17);
        line<<"time,kind,x,y,z,e,lift,pitch,roll,world_x,world_y,world_z";
        for(const auto& axis:machine.actuators) line<<','<<field("axis_"+axis.name);
        line<<",position_bound,layer,surface_fraction,volume_scale,path_id,leg_id,closing_leg,wall_path_id,fill_id,adjacent,solid_role,source_width";
        if(adaptive_identity) line<<",adaptive_part,adaptive_segment";
        line<<'\n'; write(line.str());
        for(size_t i=0;i<motion.frames.size();++i) {
            line.str(""); line.clear();
            const auto& frame=motion.frames[i]; const auto& sample=frame.source;
            line<<sample.time<<','<<field(sample.kind);
            for(double n:sample.tip) line<<','<<n;
            line<<','<<sample.extrusion<<','<<sample.pose.lift<<','<<sample.pose.pitch<<','<<sample.pose.roll;
            for(double n:frame.tip) line<<','<<n;
            for(double n:frame.actuators) line<<','<<n;
            line<<','<<motion.position_bounds.at(i)<<','<<sample.layer<<','
                <<kinexis::coupon_fraction(config,sample.layer)<<','<<sample.volume_scale<<','
                <<sample.path_id<<','<<sample.leg_id<<','<<sample.closing_leg<<','<<sample.wall_path_id<<','<<sample.fill_id<<','<<sample.adjacent<<','
                <<sample.solid_role<<','<<sample.source_width;
            if(adaptive_identity) line<<','<<sample.adaptive_part<<','<<sample.adaptive_segment;
            line<<'\n';
            write(line.str());
        }
        int status=std::fclose(file); file=nullptr;
        if(status!=0) throw std::runtime_error("motion CSV close failed");
    } catch(...) {
        if(file) std::fclose(file);
        std::error_code error; std::filesystem::remove(path,error);
        throw;
    }
}
