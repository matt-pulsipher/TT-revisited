#include "tt/rider_skin.h"

#include "gt4r/formats/model/mdls.h"

#include <algorithm>
#include <cmath>
#include <map>

namespace tt {
using namespace gt4r;
namespace gtm = gt3r::gtm1;
namespace {

// The GTM1 converter keeps the MDLS shape and packet numbers. The weight
// block starts just after the packet's VIF data, in units of 16 bytes.
mdls::SkinBlock source_packet(ByteSpan data, const mdls::Header& h, const gtm::PacketRecipe& recipe) {
    if (recipe.draw.chunk >= h.shapes) throw FormatError("Invalid rider shape");
    const size_t shape = rd32(data, h.shape_table + 4 * size_t(recipe.draw.chunk));
    const auto flags = rd16(data, shape + 8);
    if (!(flags & mdls::kShapeSkinned) || recipe.packet >= rd16(data, shape + 10))
        throw FormatError("Expected a skinned rider packet");
    const size_t entry = shape + 0x10 + 8 * size_t(recipe.packet);
    const size_t at = shape + rd32(data, entry) + 16 * size_t(rd16(data, entry + 4));
    return mdls::read_skin_block(data, at, (flags & mdls::kShapeSkinPacked) != 0);
}

// For the audit, ignore unused slots and the order in which bones appear.
std::map<u8, float> weights(const mdls::SkinVertex& vertex) {
    std::map<u8, float> result;
    for (size_t i = 0; i < vertex.weights.size(); ++i)
        if (vertex.weights[i]) result[vertex.bones[i]] += vertex.weights[i];
    return result;
}
} // namespace

RiderSkin::RiderSkin(ByteSpan set, int model, int lod) {
    std::vector<gtm::PacketRecipe> recipes;
    gtm::Options opt;
    opt.node = model;
    opt.run.lod = lod;
    opt.textures = false;
    opt.recipes = &recipes;
    auto meshes = mdls::build_model(set, opt, {}, "").meshes;
    if (meshes.size() != 1 || meshes.front().vertices.empty()) throw FormatError("Expected one rider mesh");
    mesh_ = std::move(meshes.front());
    bind(set,mesh_,recipes);
}

RiderSkin::RiderSkin(ByteSpan set, const gt3r::scene::Mesh& mesh, const std::vector<gtm::PacketRecipe>& recipes) {
    bind(set,mesh,recipes);
}
void RiderSkin::bind(ByteSpan set, const gt3r::scene::Mesh& mesh, const std::vector<gtm::PacketRecipe>& recipes) {
    const auto header = mdls::read_header(set);
    slots_ = header.bones;
    const auto table = mdls::SkinTable::of(set);
    binding_.reserve(mesh.vertices.size());
    for (const auto& recipe : recipes) {
        // Only a translation or identity occurs on the US riders. Preserve the
        // translation after the blend. Refuse unknown rotations or scales.
        const auto& m = recipe.draw.matrix;
        const auto identity = gt3r::render::Mat4::identity().m;
        if (!std::equal(m.begin(), m.begin() + 12, identity.begin()) || m[15] != 1)
            throw FormatError("Unsupported rider draw matrix");
        const auto source = source_packet(set, header, recipe);
        for (const auto& original : source.vertices) {
            const auto& v = mesh.vertices.at(binding_.size());
            for (size_t j = 0; j < 3; ++j)
                if (original.pos[j] + m[12 + j] != v.pos[j]) throw FormatError("Unexpected rider packet order");
            for (size_t i = 0; i < original.weights.size(); ++i)
                if (original.weights[i] && original.bones[i] >= header.bones) throw FormatError("Invalid rider bone");
            // Compare with GT4's lookup only for diagnostics. Never use it to choose the weights.
            const auto* match = table.find(v.pos, v.normal);
            if (!match) ++missed_;
            else if ((match->bones != original.bones || match->weights != original.weights) &&
                     weights(*match) != weights(original)) ++different_;
            binding_.push_back({original, {m[12], m[13], m[14]}});
        }
    }
    if (binding_.size() != mesh.vertices.size()) throw FormatError("Incomplete rider packet list");
}

gt3r::scene::Mesh RiderSkin::pose(const mdls::Palette& palette) const {
    auto out = mesh_;
    apply(palette,out);
    return out;
}

void RiderSkin::apply(const mdls::Palette& palette, gt3r::scene::Mesh& out) const {
    if (palette.size() != slots_) throw FormatError("Incorrect rider palette size");
    if (out.vertices.size()!=binding_.size()) throw FormatError("Incorrect rider mesh size");
    for (size_t i = 0; i < binding_.size(); ++i) {
        auto& v = out.vertices[i];
        const auto& b = binding_[i];
        mdls::blend(b.vertex, palette, v.pos, v.normal);
        for (size_t j = 0; j < 3; ++j) {
            v.pos[j] += b.translation[j];
            if (!std::isfinite(v.pos[j])) throw FormatError("Non-finite posed vertex");
        }
    }
}

} // namespace tt
