#include "stl_source.hpp"
#include "libslic3r/MeshBoolean.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <stdexcept>

namespace {
void require(bool value,const char* why) {if(!value) throw std::invalid_argument(why);}
uint32_t word(const std::vector<unsigned char>& bytes,size_t offset) {
    return uint32_t(bytes[offset]) | (uint32_t(bytes[offset+1])<<8) |
           (uint32_t(bytes[offset+2])<<16) | (uint32_t(bytes[offset+3])<<24);
}
float number(const std::vector<unsigned char>& bytes,size_t offset) {
    static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559,"STL requires IEEE binary32");
    uint32_t bits=word(bytes,offset); float value; std::memcpy(&value,&bits,4);
    require(std::isfinite(value),"non-finite STL coordinate or normal"); return value;
}
}
Slic3r::TriangleMesh read_bounded_stl(const std::string& path,const kinexis::CouponConfig& c) {
    constexpr size_t max_facets=10000,max_bytes=84+50*max_facets;
    std::ifstream in(path,std::ios::binary|std::ios::ate);
    require(bool(in),"cannot open input STL");
    auto length=in.tellg();
    require(length>=84 && length<=std::streamoff(max_bytes),"binary STL byte limit or header is invalid");
    std::vector<unsigned char> bytes(size_t(length),0);
    in.seekg(0); in.read(reinterpret_cast<char*>(bytes.data()),std::streamsize(bytes.size()));
    require(bool(in),"cannot read complete STL");
    size_t count=word(bytes,80);
    require(count>=4 && count<=max_facets,"binary STL facet limit is invalid");
    require(bytes.size()==84+50*count,"binary STL length does not match facet count");
    indexed_triangle_set its;
    std::map<std::array<float,3>,int> vertices;
    struct Edge {int count=0,direction=0; std::vector<int> faces;};
    std::map<std::pair<int,int>,Edge> edges;
    double zmin=std::numeric_limits<double>::infinity(),zmax=-zmin,volume=0;
    for(size_t f=0;f<count;++f) {
        size_t offset=84+50*f;
        for(size_t i=0;i<3;++i) number(bytes,offset+4*i);
        require(bytes[offset+48]==0 && bytes[offset+49]==0,"STL facet attributes are unsupported");
        Slic3r::Vec3i face;
        for(size_t v=0;v<3;++v) {
            std::array<float,3> p;
            for(size_t a=0;a<3;++a) p[a]=number(bytes,offset+12+12*v+4*a);
            require(p[0]>=c.x_min-2e-6 && p[0]<=c.x_max+2e-6 &&
                    p[1]>=c.y_min-2e-6 && p[1]<=c.y_max+2e-6,"STL lies outside configured XY domain");
            zmin=std::min(zmin,double(p[2])); zmax=std::max(zmax,double(p[2]));
            auto entry=vertices.emplace(p,int(vertices.size()));
            if(entry.second) its.vertices.emplace_back(p[0],p[1],p[2]);
            face[int(v)]=entry.first->second;
        }
        const auto a=its.vertices[face[0]].cast<double>().eval();
        const auto b=its.vertices[face[1]].cast<double>().eval();
        const auto d=its.vertices[face[2]].cast<double>().eval();
        require((b-a).cross(d-a).norm()>1e-12,"degenerate STL triangle");
        volume+=a.dot(b.cross(d))/6;
        for(int i=0;i<3;++i) {
            int u=face[i],v=face[(i+1)%3];
            auto& edge=edges[{std::min(u,v),std::max(u,v)}];
            ++edge.count; edge.direction+=u<v?1:-1; edge.faces.push_back(int(f));
        }
        its.indices.push_back(face);
    }
    require(std::abs(zmin)<=2e-6 && std::abs(zmax-c.layers*c.layer_height)<=2e-6,
            "STL Z registration or height differs from schedule");
    std::vector<std::vector<int>> adjacent(count);
    for(const auto& item:edges) {
        const auto& edge=item.second;
        require(edge.count==2 && edge.direction==0,"STL is open, nonmanifold or inconsistently wound");
        adjacent[size_t(edge.faces[0])].push_back(edge.faces[1]);
        adjacent[size_t(edge.faces[1])].push_back(edge.faces[0]);
    }
    std::vector<bool> seen(count,false); std::vector<int> pending{0}; seen[0]=true; size_t reached=0;
    while(!pending.empty()) {
        int face=pending.back(); pending.pop_back(); ++reached;
        for(int next:adjacent[size_t(face)]) if(!seen[size_t(next)]) {seen[size_t(next)]=true; pending.push_back(next);}
    }
    require(reached==count,"disconnected STL shells are unsupported");
    // Edge incidence alone does not exclude pinched vertices with two fans.
    std::vector<std::vector<int>> incident(its.vertices.size());
    for(size_t f=0;f<count;++f) for(int i=0;i<3;++i) incident[size_t(its.indices[f][i])].push_back(int(f));
    std::vector<size_t> marks(count,0);
    for(size_t v=0;v<incident.size();++v) {
        size_t stamp=v+1,fan=0; pending={incident[v].front()}; marks[size_t(pending.front())]=stamp;
        while(!pending.empty()) {
            int f=pending.back(); pending.pop_back(); ++fan;
            for(int next:adjacent[size_t(f)]) {
                const auto& triangle=its.indices[size_t(next)];
                if((triangle[0]==int(v) || triangle[1]==int(v) || triangle[2]==int(v)) && marks[size_t(next)]!=stamp) {
                    marks[size_t(next)]=stamp; pending.push_back(next);
                }
            }
        }
        require(fan==incident[v].size(),"nonmanifold STL vertex fan is unsupported");
    }
    require(std::isfinite(volume) && volume>1e-9,"STL must have positive outward signed volume");
    Slic3r::TriangleMesh mesh(std::move(its));
    auto cgal=Slic3r::MeshBoolean::cgal::triangle_mesh_to_cgal(mesh);
    require(Slic3r::MeshBoolean::cgal::cgal_to_indexed_triangle_set(*cgal).indices.size()==count,
            "STL topology could not be preserved by native mesh validation");
    require(!Slic3r::MeshBoolean::cgal::does_self_intersect(*cgal),"self-intersecting STL is unsupported");
    require(Slic3r::MeshBoolean::cgal::does_bound_a_volume(*cgal),"STL does not bound a valid volume");
    return mesh;
}
