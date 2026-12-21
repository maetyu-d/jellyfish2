#pragma once

#include "Medusa.hpp"

namespace pelagic {
// Byte offsets in the app's immutable mesh resource. The generator and renderer
// use the same vertex layout and preserve the procedural mesh's triangle order.
struct MeshEntry {
    uint32_t vertexOffset, vertexCount;
    uint32_t indexOffset, indexCount, shellCount;
    size_t indexStride() const { return vertexCount<=UINT16_MAX ? sizeof(uint16_t) : sizeof(uint32_t); }
};
using MeshDirectory=std::array<std::array<MeshEntry,3>,shapeCount*2>;
} // namespace pelagic
