#include "SubObjectBridge.h"

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

#include <iparamb2.h>
#include <maxapi.h>
#include <mesh.h>
#include <mnmesh.h>
#include <polyobj.h>
#include <triobj.h>
#include <iepoly.h>
#include <inode.h>

namespace muvmax {

namespace {

void setReason(std::wstring* reason, const wchar_t* text)
{
    if (reason) {
        *reason = text;
    }
}

inline std::pair<std::uint32_t, std::uint32_t> sortedPair(std::uint32_t a, std::uint32_t b)
{
    return a <= b ? std::make_pair(a, b) : std::make_pair(b, a);
}

void sortUniquePairs(std::vector<std::pair<std::uint32_t, std::uint32_t>>& pairs)
{
    std::sort(pairs.begin(), pairs.end());
    pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
}

void bitsToBytes(const BitArray& ba, std::size_t count, std::vector<std::uint8_t>& out)
{
    out.assign(count, 0);
    const int n = ba.GetSize();
    for (std::size_t i = 0; i < count; ++i) {
        if (static_cast<int>(i) < n && ba[static_cast<int>(i)]) {
            out[i] = 1;
        }
    }
}

/// 无修改器的基对象（Editable Poly / Editable Mesh）；否则返回 nullptr。
Object* directBaseObject(INode* node)
{
    Object* ref = node ? node->GetObjectRef() : nullptr;
    if (!ref) {
        return nullptr;
    }
    if (ref->IsSubClassOf(polyObjectClassID) || ref->IsSubClassOf(triObjectClassID)) {
        return ref;
    }
    return nullptr;
}

/// 读取 Editable Poly 的 3D 子对象选择：顶点 / 边（端点对）/ 面。
bool readPolySelection(PolyObject* po, const muv::Mesh& mesh, muv::SubObjectSelection& out,
                       std::wstring* reason)
{
    MNMesh& mm = po->mm;
    EPoly* ep = static_cast<EPoly*>(po->GetInterface(EPOLY_INTERFACE));

    int level = 0;
    if (ep) {
        level = ep->GetMNSelLevel();
    } else {
        level = static_cast<int>(po->GetSubselState());
    }
    if (level < 0 || level > 3) {
        level = 0;
    }
    out = muv::SubObjectSelection{};
    out.level = level;
    if (level == 0) {
        return true;
    }

    if (level == 1) {
        BitArray ba;
        if (ep) {
            ep->EpGetVerticesByFlag(ba, MN_SEL);
        } else {
            mm.getVertexSel(ba);
        }
        bitsToBytes(ba, mesh.positions.size(), out.verts);
        return true;
    }

    if (level == 2) {
        BitArray ba;
        if (ep) {
            ep->EpGetEdgesByFlag(ba, MN_SEL);
        } else {
            mm.getEdgeSel(ba);
        }
        const int n = std::min<int>(ba.GetSize(), mm.nume);
        const std::size_t nv = mesh.positions.size();
        for (int e = 0; e < n; ++e) {
            if (!ba[e]) {
                continue;
            }
            const MNEdge* edge = mm.E(e);
            if (!edge || edge->GetFlag(MN_DEAD)) {
                continue;
            }
            const int a = edge->v1;
            const int b = edge->v2;
            if (a < 0 || b < 0 || a == b || static_cast<std::size_t>(a) >= nv
                || static_cast<std::size_t>(b) >= nv) {
                continue;
            }
            out.edgePairs.push_back(sortedPair(static_cast<std::uint32_t>(a), static_cast<std::uint32_t>(b)));
        }
        sortUniquePairs(out.edgePairs);
        return true;
    }

    // level == 3（面 / 多边形 / 元素）
    BitArray ba;
    if (ep) {
        ep->EpGetFacesByFlag(ba, MN_SEL);
    } else {
        mm.getFaceSel(ba);
    }
    if (mm.numf == static_cast<int>(mesh.faces.size())) {
        bitsToBytes(ba, mesh.faces.size(), out.faces);
        return true;
    }
    // 含已删除面（MN_DEAD）时按 MeshBridge::buildFromPoly 相同规则顺序映射活面
    std::vector<std::uint8_t> liveFaces;
    liveFaces.reserve(mesh.faces.size());
    const int baSize = ba.GetSize();
    for (int i = 0; i < mm.numf; ++i) {
        const MNFace* f = mm.F(i);
        if (!f || f->deg < 3 || f->vtx == nullptr || f->GetFlag(MN_DEAD)) {
            continue;
        }
        bool faceOk = true;
        for (int k = 0; k < f->deg; ++k) {
            const int idx = f->vtx[k];
            if (idx < 0 || idx >= mm.numv) {
                faceOk = false;
                break;
            }
        }
        if (!faceOk) {
            continue;
        }
        liveFaces.push_back((i < baSize && ba[i]) ? 1 : 0);
    }
    if (liveFaces.size() != mesh.faces.size()) {
        setReason(reason, L"对象面数与 UV 网格不一致（拓扑可能已变化），暂不支持面选择同步");
        return false;
    }
    out.faces = std::move(liveFaces);
    return true;
}

/// Editable Mesh 子对象层级：1 顶点 / 2 边 / 3 面 / 0 对象。
int triLevel(TriObject* tri)
{
    const DWORD sl = tri->mesh.selLevel;
    if (sl & MESH_VERTEX) {
        return 1;
    }
    if (sl & MESH_EDGE) {
        return 2;
    }
    if (sl & MESH_FACE) {
        return 3;
    }
    const DWORD st = tri->GetSubselState();
    if (st & MESH_VERTEX) {
        return 1;
    }
    if (st & MESH_EDGE) {
        return 2;
    }
    if (st & MESH_FACE) {
        return 3;
    }
    return 0;
}

bool readTriSelection(TriObject* tri, const muv::Mesh& mesh, muv::SubObjectSelection& out,
                      std::wstring* reason)
{
    Mesh& me = tri->mesh;
    const int level = triLevel(tri);
    out = muv::SubObjectSelection{};
    out.level = level;
    if (level == 0) {
        return true;
    }

    if (level == 1) {
        bitsToBytes(me.vertSel, mesh.positions.size(), out.verts);
        return true;
    }

    if (level == 2) {
        const std::size_t nv = mesh.positions.size();
        const int nf = std::min<int>(static_cast<int>(mesh.faces.size()), me.numFaces);
        const int selSize = me.edgeSel.GetSize();
        for (int f = 0; f < nf; ++f) {
            const Face& face = me.faces[f];
            for (int k = 0; k < 3; ++k) {
                const int slot = 3 * f + k;
                if (slot >= selSize || !me.edgeSel[slot]) {
                    continue;
                }
                const DWORD a = face.v[k];
                const DWORD b = face.v[(k + 1) % 3];
                if (a == b || a >= nv || b >= nv) {
                    continue;
                }
                out.edgePairs.push_back(sortedPair(static_cast<std::uint32_t>(a), static_cast<std::uint32_t>(b)));
            }
        }
        sortUniquePairs(out.edgePairs);
        return true;
    }

    if (me.numFaces != static_cast<int>(mesh.faces.size())) {
        setReason(reason, L"三角网格面数与 UV 网格不一致，暂不支持面选择同步");
        return false;
    }
    bitsToBytes(me.faceSel, mesh.faces.size(), out.faces);
    return true;
}

/// 子对象层级切换会刷新 Max 命令面板并可能激活主窗口，仅在层级确实变化时调用。
void ensurePolySelLevel(EPoly* ep, int level)
{
    if (ep && ep->GetMNSelLevel() != level) {
        ep->SetEPolySelLevel(level);
    }
}

void ensureTriSelLevel(int level)
{
    Interface* ip = GetCOREInterface();
    if (ip && ip->GetSubObjectLevel() != level) {
        ip->SetSubObjectLevel(level);
    }
}

void notifySelectionChanged(INode* node, Object* ref)
{
    if (ref) {
        ref->NotifyDependents(FOREVER, PART_SELECT, REFMSG_CHANGE);
    }
    Interface* ip = GetCOREInterface();
    if (ip) {
        ip->RedrawViews(ip->GetTime());
    }
    (void)node;
}

bool isCurrentSelectedNode(INode* node)
{
    Interface* ip = GetCOREInterface();
    return ip && ip->GetSelNodeCount() > 0 && ip->GetSelNode(0) == node;
}

bool writePolySelection(INode* node, PolyObject* po, const muv::Mesh& mesh, const muv::UvTopology& topo,
                        muv::SelMode mode, const muv::Selection& uvSel, std::wstring* reason)
{
    EPoly* ep = static_cast<EPoly*>(po->GetInterface(EPOLY_INTERFACE));
    if (!ep) {
        setReason(reason, L"无法获取 Editable Poly 的 EPoly 接口");
        return false;
    }
    MNMesh& mm = po->mm;
    const muv::SubObjectSelection sub = muv::uvSelectionToSubObject(mesh, topo, mode, uvSel);

    if (mode == muv::SelMode::Vertex) {
        if (static_cast<int>(sub.verts.size()) != mm.numv) {
            setReason(reason, L"顶点数量与对象不一致（拓扑可能已变化）");
            return false;
        }
        BitArray all;
        all.SetSize(mm.numv);
        all.SetAll();
        BitArray sel;
        sel.SetSize(mm.numv);
        for (int i = 0; i < mm.numv; ++i) {
            if (sub.verts[static_cast<std::size_t>(i)]) {
                sel.Set(i);
            }
        }
        ensurePolySelLevel(ep, EP_SL_VERTEX);
        ep->EpSetVertexFlags(all, 0, MN_SEL, false);
        if (!sel.IsEmpty()) {
            ep->EpSetVertexFlags(sel, MN_SEL, 0, false);
        }
    } else if (mode == muv::SelMode::Edge) {
        BitArray all;
        all.SetSize(mm.nume);
        all.SetAll();
        BitArray sel;
        sel.SetSize(mm.nume);
        for (int e = 0; e < mm.nume; ++e) {
            const MNEdge* edge = mm.E(e);
            if (!edge) {
                continue;
            }
            const auto key = sortedPair(static_cast<std::uint32_t>(edge->v1), static_cast<std::uint32_t>(edge->v2));
            if (std::binary_search(sub.edgePairs.begin(), sub.edgePairs.end(), key)) {
                sel.Set(e);
            }
        }
        ensurePolySelLevel(ep, EP_SL_EDGE);
        ep->EpSetEdgeFlags(all, 0, MN_SEL, false);
        if (!sel.IsEmpty()) {
            ep->EpSetEdgeFlags(sel, MN_SEL, 0, false);
        }
    } else {
        if (static_cast<int>(sub.faces.size()) != mm.numf) {
            setReason(reason, L"面数量与对象不一致（拓扑可能已变化）");
            return false;
        }
        BitArray all;
        all.SetSize(mm.numf);
        all.SetAll();
        BitArray sel;
        sel.SetSize(mm.numf);
        for (int f = 0; f < mm.numf; ++f) {
            if (sub.faces[static_cast<std::size_t>(f)]) {
                sel.Set(f);
            }
        }
        ensurePolySelLevel(ep, EP_SL_FACE);
        ep->EpSetFaceFlags(all, 0, MN_SEL, false);
        if (!sel.IsEmpty()) {
            ep->EpSetFaceFlags(sel, MN_SEL, 0, false);
        }
    }

    notifySelectionChanged(node, po);
    return true;
}

bool writeTriSelection(INode* node, TriObject* tri, const muv::Mesh& mesh, const muv::UvTopology& topo,
                       muv::SelMode mode, const muv::Selection& uvSel, std::wstring* reason)
{
    Mesh& me = tri->mesh;
    const muv::SubObjectSelection sub = muv::uvSelectionToSubObject(mesh, topo, mode, uvSel);

    if (mode == muv::SelMode::Vertex) {
        if (static_cast<int>(sub.verts.size()) != me.numVerts) {
            setReason(reason, L"顶点数量与对象不一致（拓扑可能已变化）");
            return false;
        }
        if (isCurrentSelectedNode(node)) {
            ensureTriSelLevel(1);
        }
        me.vertSel.SetSize(me.numVerts);
        me.vertSel.ClearAll();
        for (int i = 0; i < me.numVerts; ++i) {
            if (sub.verts[static_cast<std::size_t>(i)]) {
                me.vertSel.Set(i);
            }
        }
    } else if (mode == muv::SelMode::Edge) {
        if (isCurrentSelectedNode(node)) {
            ensureTriSelLevel(2);
        }
        const int nf = std::min<int>(me.numFaces, static_cast<int>(mesh.faces.size()));
        me.edgeSel.SetSize(3 * nf);
        me.edgeSel.ClearAll();
        for (int f = 0; f < nf; ++f) {
            const Face& face = me.faces[f];
            for (int k = 0; k < 3; ++k) {
                const DWORD a = face.v[k];
                const DWORD b = face.v[(k + 1) % 3];
                if (a == b) {
                    continue;
                }
                const auto key = sortedPair(static_cast<std::uint32_t>(a), static_cast<std::uint32_t>(b));
                if (std::binary_search(sub.edgePairs.begin(), sub.edgePairs.end(), key)) {
                    me.edgeSel.Set(3 * f + k);
                }
            }
        }
    } else {
        if (static_cast<int>(sub.faces.size()) != me.numFaces) {
            setReason(reason, L"面数量与对象不一致（拓扑可能已变化）");
            return false;
        }
        if (isCurrentSelectedNode(node)) {
            ensureTriSelLevel(3);
        }
        me.faceSel.SetSize(me.numFaces);
        me.faceSel.ClearAll();
        for (int f = 0; f < me.numFaces; ++f) {
            if (sub.faces[static_cast<std::size_t>(f)]) {
                me.faceSel.Set(f);
            }
        }
    }

    notifySelectionChanged(node, tri);
    return true;
}

} // namespace

bool readSubObjectSelection(INode* node, const muv::Mesh& mesh, muv::SubObjectSelection& out,
                            std::wstring* reason, bool requireActiveViewportLevel)
{
    out = muv::SubObjectSelection{};
    if (!node || node->TestAFlag(A_IS_DELETED)) {
        setReason(reason, L"当前对象节点已失效");
        return false;
    }
    Object* base = directBaseObject(node);
    if (!base) {
        Object* ref = node->GetObjectRef();
        if (ref && ref->SuperClassID() == GEN_DERIVOB_CLASS_ID) {
            setReason(reason, L"带修改器堆栈的对象暂不支持直接读取主视口子对象选择（仅支持无修改器的 Editable Poly / Editable Mesh）");
        } else {
            setReason(reason, L"仅无修改器的 Editable Poly / Editable Mesh 支持 3D 子对象选择同步");
        }
        return false;
    }
    if (requireActiveViewportLevel) {
        Interface* ip = GetCOREInterface();
        if (!ip || ip->GetSubObjectLevel() <= 0) {
            out.level = 0;
            return true;
        }
    }

    if (base->IsSubClassOf(polyObjectClassID)) {
        return readPolySelection(static_cast<PolyObject*>(base), mesh, out, reason);
    }
    if (base->IsSubClassOf(triObjectClassID)) {
        return readTriSelection(static_cast<TriObject*>(base), mesh, out, reason);
    }
    setReason(reason, L"对象类型不支持子对象选择同步");
    return false;
}

bool readSubObjectAsUv(INode* node, const muv::Mesh& mesh, const muv::UvTopology& topo,
                       muv::SubSelection& out, std::wstring* reason)
{
    out = muv::SubSelection{};
    muv::SubObjectSelection sub;
    if (!readSubObjectSelection(node, mesh, sub, reason, false)) {
        return false;
    }
    if (sub.level == 0) {
        return true; // 对象层级：out.valid 保持 false
    }
    out = muv::subObjectToUvSelection(mesh, topo, sub);
    return true;
}

bool writeUvSelectionToSubObject(INode* node, const muv::Mesh& mesh, const muv::UvTopology& topo,
                                 muv::SelMode mode, const muv::Selection& uvSel,
                                 std::wstring* reason)
{
    Object* base = directBaseObject(node);
    if (!base) {
        setReason(reason, L"仅无修改器的 Editable Poly / Editable Mesh 支持 3D 子对象选择写回");
        return false;
    }
    if (base->IsSubClassOf(polyObjectClassID)) {
        return writePolySelection(node, static_cast<PolyObject*>(base), mesh, topo, mode, uvSel, reason);
    }
    if (base->IsSubClassOf(triObjectClassID)) {
        return writeTriSelection(node, static_cast<TriObject*>(base), mesh, topo, mode, uvSel, reason);
    }
    setReason(reason, L"对象类型不支持子对象选择同步");
    return false;
}

} // namespace muvmax
