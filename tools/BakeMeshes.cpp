#include "MeshArchive.hpp"
#include <fstream>

using namespace pelagic;

int main(int argc,char** argv) {
    if(argc!=2) return 1;
    std::ofstream out(argv[1],std::ios::binary|std::ios::trunc);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    MeshDirectory directory{};
    auto write=[&](const void* bytes,size_t size) {
        out.write(static_cast<const char*>(bytes),size);
    };
    auto align=[&](size_t alignment) {
        size_t position=size_t(out.tellp());
        size_t gap=(alignment-position%alignment)%alignment;
        if(gap) { out.seekp(gap-1,std::ios::cur); out.put(0); }
    };
    write(&directory,sizeof(directory));
    for(int form=0;form<shapeCount*2;++form) for(int lod=0;lod<3;++lod) {
        const auto& mesh=medusaMesh(form%shapeCount,Detail(lod),form>=shapeCount);
        auto& entry=directory[form][lod];
        align(256);
        entry.vertexOffset=uint32_t(out.tellp());
        entry.vertexCount=uint32_t(mesh.vertices.size());
        write(mesh.vertices.data(),mesh.vertices.size()*sizeof(SurfaceVertex));
        entry.indexOffset=uint32_t(out.tellp());
        entry.indexCount=uint32_t(mesh.indices.size());
        // Record the contiguous shell range so Metal can specialise the
        // expensive nearby draws without changing triangle order.
        bool water=false;
        for(auto index:mesh.indices) {
            if(mesh.vertices[index].position.w==float(Tissue::bell)) {
                if(water) return 2;
                ++entry.shellCount;
            } else water=true;
        }
        if(entry.indexStride()==sizeof(uint16_t)) {
            std::vector<uint16_t> indices(mesh.indices.begin(),mesh.indices.end());
            write(indices.data(),indices.size()*sizeof(uint16_t));
        } else write(mesh.indices.data(),mesh.indices.size()*sizeof(uint32_t));
    }
    // A page-multiple mapping can be shared directly with Metal.
    align(65536);
    out.seekp(0);
    write(&directory,sizeof(directory));
    out.close();
}
