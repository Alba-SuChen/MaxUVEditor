#include "MeshBridge.h"

#include <iepoly.h>
#include <inode.h>
#include <maxapi.h>
#include <mesh.h>
#include <mnmesh.h>
#include <object.h>
#include <polyobj.h>
#include <triobj.h>

#include <algorithm>
#include <cmath>

namespace muvmax {

namespace {

void setReason(std::wstring* reason, const wchar_t* text)
{
    if (reason) {
        *reason = text;
    }
}

bool nodeHasModifierStack(INode* node)
{
    Object* ref = node ? node->GetObjectRef() : nullptr;
    if (!ref) {
        return false;
    }
    if (ref->IsSubClassOf(polyObjectClassID) || ref->IsSubClassOf(triObjectClassID)) {
        return false;
    }
    return ref->SuperClassID() == GEN_DERIVOB_CLASS_ID;
}

/// 仅返回“无修改器”的基对象（Editable Poly / Editable Mesh）；否则返回 nullptr。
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

bool buildFromPoly(const MNMesh& mm, int mapChannel, muv::Mesh& out, bool& hasUv)
{
    out.clear();
    hasUv = false;
    if (mm.numv <= 0 || mm.numf <= 0 || mm.V(0) == nullptr || mm.F(0) == nullptr) {
        return false;
    }

    const MNMap* map = nullptr;
    bool mapOk = false;
    if (mapChannel >= 1 && mapChannel < mm.MNum()) {
        map = mm.M(mapChannel);
        mapOk = map != nullptr && !map->GetFlag(MN_DEAD) && map->numv > 0 && map->numf == mm.numf
                && map->v != nullptr && map->f != nullptr;
    }

    out.positions.reserve(static_cast<std::size_t>(mm.numv));
    for (int i = 0; i < mm.numv; ++i) {
        const Point3& p = mm.V(i)->p;
        out.positions.push_back(muv::Vec3{p.x, p.y, p.z});
    }

    if (mapOk) {
        out.uvs.reserve(static_cast<std::size_t>(map->numv));
        for (int i = 0; i < map->numv; ++i) {
            const UVVert& uv = map->v[i];
            const float u = std::isfinite(uv.x) ? uv.x : 0.0f;
            const float v = std::isfinite(uv.y) ? uv.y : 0.0f;
            out.uvs.push_back(muv::Vec2{u, v});
        }
    } else {
        // 没有 UV 通道时保留拓扑，UV 用一个 (0,0) 占位，避免 corners.uv 越界。
        out.uvs.push_back(muv::Vec2{0.0f, 0.0f});
    }

    bool uvComplete = mapOk;
    const std::size_t uvCount = out.uvs.size();
    std::vector<std::uint32_t> vi;
    std::vector<std::uint32_t> ti;

    for (int i = 0; i < mm.numf; ++i) {
        const MNFace* f = mm.F(i);
        if (!f || f->deg < 3 || f->vtx == nullptr || f->GetFlag(MN_DEAD)) {
            continue;
        }
        const int deg = f->deg;
        vi.resize(static_cast<std::size_t>(deg));
        ti.resize(static_cast<std::size_t>(deg));

        bool faceOk = true;
        for (int k = 0; k < deg; ++k) {
            const int idx = f->vtx[k];
            if (idx < 0 || idx >= mm.numv) {
                faceOk = false;
                break;
            }
            vi[static_cast<std::size_t>(k)] = static_cast<std::uint32_t>(idx);
        }
        if (!faceOk) {
            continue;
        }

        bool faceUvOk = mapOk;
        const MNMapFace* mf = faceUvOk ? map->F(i) : nullptr;
        if (faceUvOk && (!mf || mf->deg != deg || mf->tv == nullptr)) {
            faceUvOk = false;
        }
        for (int k = 0; k < deg; ++k) {
            std::uint32_t uvIndex = 0;
            if (faceUvOk) {
                const int t = mf->tv[k];
                if (t >= 0 && static_cast<std::size_t>(t) < uvCount) {
                    uvIndex = static_cast<std::uint32_t>(t);
                } else {
                    faceUvOk = false;
                }
            }
            ti[static_cast<std::size_t>(k)] = uvIndex;
        }
        if (!faceUvOk) {
            uvComplete = false;
        }
        out.addFace(vi.data(), ti.data(), static_cast<std::uint32_t>(deg),
                    static_cast<std::uint32_t>(f->material),
                    static_cast<std::uint32_t>(f->smGroup));
    }

    if (out.faces.empty()) {
        return false;
    }
    hasUv = uvComplete && mapOk;
    return true;
}

bool buildFromTri(Mesh& me, int mapChannel, muv::Mesh& out, bool& hasUv)
{
    out.clear();
    hasUv = false;
    if (me.numVerts <= 0 || me.numFaces <= 0 || me.verts == nullptr || me.faces == nullptr) {
        return false;
    }

    bool mapOk = false;
    const UVVert* tv = nullptr;
    const TVFace* tf = nullptr;
    if (mapChannel >= 0 && me.mapSupport(mapChannel)) {
        const int nv = me.getNumMapVerts(mapChannel);
        tv = me.mapVerts(mapChannel);
        tf = me.mapFaces(mapChannel);
        mapOk = tv != nullptr && tf != nullptr && nv > 0;
    }

    out.positions.reserve(static_cast<std::size_t>(me.numVerts));
    for (int i = 0; i < me.numVerts; ++i) {
        const Point3& p = me.verts[i];
        out.positions.push_back(muv::Vec3{p.x, p.y, p.z});
    }

    if (mapOk) {
        const int nv = me.getNumMapVerts(mapChannel);
        out.uvs.reserve(static_cast<std::size_t>(nv));
        for (int i = 0; i < nv; ++i) {
            const UVVert& uv = tv[i];
            const float u = std::isfinite(uv.x) ? uv.x : 0.0f;
            const float v = std::isfinite(uv.y) ? uv.y : 0.0f;
            out.uvs.push_back(muv::Vec2{u, v});
        }
    } else {
        out.uvs.push_back(muv::Vec2{0.0f, 0.0f});
    }

    bool uvComplete = mapOk;
    const std::uint32_t uvCount = static_cast<std::uint32_t>(out.uvs.size());
    std::uint32_t vi[3] = {0, 0, 0};
    std::uint32_t ti[3] = {0, 0, 0};

    for (int i = 0; i < me.numFaces; ++i) {
        Face f = me.faces[i];
        bool faceOk = true;
        for (int k = 0; k < 3; ++k) {
            const DWORD v = f.v[k];
            if (v >= static_cast<DWORD>(me.numVerts)) {
                faceOk = false;
                break;
            }
            vi[k] = static_cast<std::uint32_t>(v);
        }
        if (!faceOk) {
            continue;
        }
        bool faceUvOk = mapOk;
        for (int k = 0; k < 3; ++k) {
            std::uint32_t t = 0;
            if (faceUvOk) {
                const DWORD raw = tf[i].t[k];
                if (raw < uvCount) {
                    t = static_cast<std::uint32_t>(raw);
                } else {
                    faceUvOk = false;
                }
            }
            ti[k] = t;
        }
        if (!faceUvOk) {
            uvComplete = false;
        }
        out.addFace(vi, ti, 3, static_cast<std::uint32_t>(f.getMatID()),
                    static_cast<std::uint32_t>(f.getSmGroup()));
    }

    if (out.faces.empty()) {
        return false;
    }
    hasUv = uvComplete && mapOk;
    return true;
}

} // namespace

bool readNodeMesh(INode* node, TimeValue t, int mapChannel, ReadMeshResult& out, std::wstring* reason)
{
    out = ReadMeshResult{};
    if (!node) {
        setReason(reason, L"未选择对象");
        return false;
    }
    if (mapChannel < 1) {
        setReason(reason, L"映射通道号必须大于等于 1");
        return false;
    }

    Object* ref = node->GetObjectRef();
    if (!ref) {
        setReason(reason, L"对象没有有效的引用");
        return false;
    }
    out.hasModifiers = nodeHasModifierStack(node);

    // 1) 无修改器的基对象：直接读取，可写回
    if (ref->IsSubClassOf(polyObjectClassID)) {
        const PolyObject* po = static_cast<const PolyObject*>(ref);
        bool hasUv = false;
        if (!buildFromPoly(po->mm, mapChannel, out.mesh, hasUv)) {
            setReason(reason, L"对象没有可显示的几何体");
            return false;
        }
        out.fromPoly = true;
        out.hasUvChannel = hasUv;
        out.writable = true;
        return true;
    }
    if (ref->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(ref);
        bool hasUv = false;
        if (!buildFromTri(tri->mesh, mapChannel, out.mesh, hasUv)) {
            setReason(reason, L"对象没有可显示的几何体");
            return false;
        }
        out.fromTri = true;
        out.hasUvChannel = hasUv;
        out.writable = true;
        return true;
    }

    // 2) 带修改器 / 参数化对象：从求值结果只读预览
    ObjectState os = node->EvalWorldState(t);
    if (!os.obj) {
        setReason(reason, L"对象求值结果为空");
        return false;
    }
    if (os.obj->IsSubClassOf(polyObjectClassID)) {
        const PolyObject* po = static_cast<const PolyObject*>(os.obj);
        bool hasUv = false;
        if (!buildFromPoly(po->mm, mapChannel, out.mesh, hasUv)) {
            setReason(reason, L"对象没有可显示的几何体");
            return false;
        }
        out.fromPoly = true;
        out.hasUvChannel = hasUv;
        out.writable = false;
        return true;
    }
    if (os.obj->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(os.obj);
        bool hasUv = false;
        if (!buildFromTri(tri->mesh, mapChannel, out.mesh, hasUv)) {
            setReason(reason, L"对象没有可显示的几何体");
            return false;
        }
        out.fromTri = true;
        out.hasUvChannel = hasUv;
        out.writable = false;
        return true;
    }
    if (os.obj->CanConvertToType(triObjectClassID)) {
        TriObject* temp = static_cast<TriObject*>(os.obj->ConvertToType(t, triObjectClassID));
        if (temp) {
            bool hasUv = false;
            const bool ok = buildFromTri(temp->mesh, mapChannel, out.mesh, hasUv);
            if (temp != os.obj) {
                temp->DeleteThis();
            }
            if (!ok) {
                setReason(reason, L"对象没有可显示的几何体");
                return false;
            }
            out.fromTri = true;
            out.converted = true;
            out.hasUvChannel = hasUv;
            out.writable = false;
            return true;
        }
    }

    setReason(reason, L"对象类型不支持 UV 预览（需要 Editable Poly / Editable Mesh 或可转换为网格的几何体）");
    return false;
}

bool isNodeDirectlyEditable(INode* node)
{
    return directBaseObject(node) != nullptr;
}

bool canConvertNodeToEditablePoly(INode* node, std::wstring* reason)
{
    if (!node) {
        setReason(reason, L"未选择对象");
        return false;
    }
    if (isNodeDirectlyEditable(node)) {
        return true;
    }
    if (nodeHasModifierStack(node)) {
        setReason(reason, L"对象带有修改器，无法直接编辑 UV：请先塌陷为 Editable Poly（或在修改器堆栈中塌陷全部）后重试");
        return false;
    }
    if (!node->GetObjectRef()) {
        setReason(reason, L"对象没有有效的引用");
        return false;
    }
    return true;
}

bool convertNodeToEditablePoly(INode* node, std::wstring* reason)
{
    if (!canConvertNodeToEditablePoly(node, reason)) {
        return false;
    }
    if (isNodeDirectlyEditable(node)) {
        return true;
    }
    Interface* ip = GetCOREInterface();
    if (!ip) {
        setReason(reason, L"3ds Max 接口未就绪");
        return false;
    }
    // 参数化几何体（Box / Cylinder / Teapot 等）：转为 Editable Poly（原生撤销可回退转换）。
    Class_ID target = polyObjectClassID;
    if (!ip->ConvertNode(node, target)) {
        setReason(reason, L"转换为 Editable Poly 失败（对象类型不支持）");
        return false;
    }
    if (!isNodeDirectlyEditable(node)) {
        setReason(reason, L"转换后对象仍不可直接编辑 UV");
        return false;
    }
    return true;
}

bool readNodeUvArray(INode* node, int mapChannel, std::vector<muv::Vec2>& out, std::wstring* reason)
{
    out.clear();
    Object* base = directBaseObject(node);
    if (!base) {
        setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh 直接读写 UV");
        return false;
    }
    if (mapChannel < 1) {
        setReason(reason, L"映射通道号必须大于等于 1");
        return false;
    }

    if (base->IsSubClassOf(polyObjectClassID)) {
        const PolyObject* po = static_cast<const PolyObject*>(base);
        const MNMesh& mm = po->mm;
        if (mapChannel >= mm.MNum()) {
            setReason(reason, L"对象没有该 UV 映射通道");
            return false;
        }
        const MNMap* map = mm.M(mapChannel);
        if (!map || map->GetFlag(MN_DEAD) || map->numv <= 0 || map->v == nullptr) {
            setReason(reason, L"该 UV 映射通道为空");
            return false;
        }
        out.resize(static_cast<std::size_t>(map->numv));
        for (int i = 0; i < map->numv; ++i) {
            const UVVert& uv = map->v[i];
            out[static_cast<std::size_t>(i)] = muv::Vec2{uv.x, uv.y};
        }
        return true;
    }
    if (base->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(base);
        Mesh& me = tri->mesh;
        if (!me.mapSupport(mapChannel)) {
            setReason(reason, L"对象没有该 UV 映射通道");
            return false;
        }
        const int n = me.getNumMapVerts(mapChannel);
        const UVVert* tv = me.mapVerts(mapChannel);
        if (n <= 0 || tv == nullptr) {
            setReason(reason, L"该 UV 映射通道为空");
            return false;
        }
        out.resize(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            const UVVert& uv = tv[i];
            out[static_cast<std::size_t>(i)] = muv::Vec2{uv.x, uv.y};
        }
        return true;
    }

    setReason(reason, L"对象类型不支持 UV 读写");
    return false;
}

bool writeNodeUvArray(INode* node, int mapChannel, const std::vector<muv::Vec2>& uvs, std::wstring* reason)
{
    Object* base = directBaseObject(node);
    if (!base) {
        setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh 直接读写 UV");
        return false;
    }
    if (mapChannel < 1) {
        setReason(reason, L"映射通道号必须大于等于 1");
        return false;
    }

    if (base->IsSubClassOf(polyObjectClassID)) {
        PolyObject* po = static_cast<PolyObject*>(base);
        MNMesh& mm = po->mm;
        if (mapChannel >= mm.MNum()) {
            setReason(reason, L"对象没有该 UV 映射通道");
            return false;
        }
        MNMap* map = mm.M(mapChannel);
        if (!map || map->GetFlag(MN_DEAD) || map->v == nullptr) {
            setReason(reason, L"该 UV 映射通道为空");
            return false;
        }
        if (static_cast<std::size_t>(map->numv) != uvs.size()) {
            setReason(reason, L"UV 顶点数量与对象当前通道不一致（拓扑可能已变化）");
            return false;
        }
        for (int i = 0; i < map->numv; ++i) {
            map->v[i].x = uvs[static_cast<std::size_t>(i)].u;
            map->v[i].y = uvs[static_cast<std::size_t>(i)].v;
        }
        return true;
    }
    if (base->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(base);
        Mesh& me = tri->mesh;
        if (!me.mapSupport(mapChannel)) {
            setReason(reason, L"对象没有该 UV 映射通道");
            return false;
        }
        const int n = me.getNumMapVerts(mapChannel);
        UVVert* tv = me.mapVerts(mapChannel);
        if (!tv || static_cast<std::size_t>(n) != uvs.size()) {
            setReason(reason, L"UV 顶点数量与对象当前通道不一致（拓扑可能已变化）");
            return false;
        }
        for (int i = 0; i < n; ++i) {
            tv[i].x = uvs[static_cast<std::size_t>(i)].u;
            tv[i].y = uvs[static_cast<std::size_t>(i)].v;
        }
        return true;
    }

    setReason(reason, L"对象类型不支持 UV 读写");
    return false;
}

bool listNodeUvChannels(INode* node, std::vector<int>& channels, std::wstring* reason)
{
    channels.clear();
    Object* base = directBaseObject(node);
    if (!base) {
        setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh 枚举 UV 通道");
        return false;
    }
    if (base->IsSubClassOf(polyObjectClassID)) {
        PolyObject* po = static_cast<PolyObject*>(base);
        MNMesh& mm = po->mm;
        const int limit = mm.MNum() < MAX_MESHMAPS ? mm.MNum() : MAX_MESHMAPS;
        for (int ch = 1; ch < limit; ++ch) {
            const MNMap* map = mm.M(ch);
            if (map && !map->GetFlag(MN_DEAD) && map->numv > 0 && map->numf == mm.numf
                && map->v != nullptr && map->f != nullptr) {
                channels.push_back(ch);
            }
        }
        return true;
    }
    if (base->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(base);
        Mesh& me = tri->mesh;
        const int numMaps = me.getNumMaps();
        const int limit = numMaps < MAX_MESHMAPS ? numMaps : MAX_MESHMAPS;
        for (int ch = 1; ch < limit; ++ch) {
            if (me.mapSupport(ch) && me.getNumMapVerts(ch) > 0 && me.mapVerts(ch) != nullptr
                && me.mapFaces(ch) != nullptr) {
                channels.push_back(ch);
            }
        }
        return true;
    }
    setReason(reason, L"对象类型不支持 UV 通道枚举");
    return false;
}

bool readNodeUvState(INode* node, int mapChannel, muv::UvState& out, std::wstring* reason)
{
    out = muv::UvState{};
    Object* base = directBaseObject(node);
    if (!base) {
        setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh 读取 UV 通道");
        return false;
    }
    if (mapChannel < 1 || mapChannel >= MAX_MESHMAPS) {
        setReason(reason, L"映射通道号超出范围（1-99）");
        return false;
    }

    if (base->IsSubClassOf(polyObjectClassID)) {
        PolyObject* po = static_cast<PolyObject*>(base);
        MNMesh& mm = po->mm;
        if (mapChannel >= mm.MNum()) {
            setReason(reason, L"对象没有该 UV 映射通道");
            return false;
        }
        const MNMap* map = mm.M(mapChannel);
        if (!map || map->GetFlag(MN_DEAD) || map->numv <= 0 || map->numf != mm.numf
            || map->v == nullptr || map->f == nullptr) {
            setReason(reason, L"该 UV 映射通道为空");
            return false;
        }
        out.uvs.reserve(static_cast<std::size_t>(map->numv));
        for (int i = 0; i < map->numv; ++i) {
            out.uvs.push_back(muv::Vec2{map->v[i].x, map->v[i].y});
        }
        std::size_t cornerTotal = 0;
        for (int i = 0; i < mm.numf; ++i) {
            const MNFace* f = mm.F(i);
            if (!f || f->deg < 3 || f->vtx == nullptr || f->GetFlag(MN_DEAD)) {
                continue;
            }
            bool ok = true;
            for (int k = 0; k < f->deg; ++k) {
                if (f->vtx[k] < 0 || f->vtx[k] >= mm.numv) {
                    ok = false;
                    break;
                }
            }
            if (ok) {
                cornerTotal += static_cast<std::size_t>(f->deg);
            }
        }
        out.cornerUvs.reserve(cornerTotal);
        for (int i = 0; i < mm.numf; ++i) {
            const MNFace* f = mm.F(i);
            if (!f || f->deg < 3 || f->vtx == nullptr || f->GetFlag(MN_DEAD)) {
                continue;
            }
            bool ok = true;
            for (int k = 0; k < f->deg; ++k) {
                if (f->vtx[k] < 0 || f->vtx[k] >= mm.numv) {
                    ok = false;
                    break;
                }
            }
            if (!ok) {
                continue;
            }
            const MNMapFace* mf = map->F(i);
            if (!mf || mf->deg != f->deg || mf->tv == nullptr) {
                setReason(reason, L"该 UV 映射通道面结构与几何不一致");
                return false;
            }
            for (int k = 0; k < f->deg; ++k) {
                const int t = mf->tv[k];
                if (t < 0 || static_cast<std::size_t>(t) >= out.uvs.size()) {
                    setReason(reason, L"该 UV 映射通道角索引越界");
                    return false;
                }
                out.cornerUvs.push_back(static_cast<std::uint32_t>(t));
            }
        }
        return true;
    }

    if (base->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(base);
        Mesh& me = tri->mesh;
        if (!me.mapSupport(mapChannel) || me.getNumMapVerts(mapChannel) <= 0
            || me.mapVerts(mapChannel) == nullptr || me.mapFaces(mapChannel) == nullptr) {
            setReason(reason, L"该 UV 映射通道为空");
            return false;
        }
        const int n = me.getNumMapVerts(mapChannel);
        const UVVert* tv = me.mapVerts(mapChannel);
        out.uvs.reserve(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            out.uvs.push_back(muv::Vec2{tv[i].x, tv[i].y});
        }
        const TVFace* tf = me.mapFaces(mapChannel);
        for (int i = 0; i < me.numFaces; ++i) {
            const Face& f = me.faces[i];
            bool ok = true;
            for (int k = 0; k < 3; ++k) {
                if (f.v[k] >= static_cast<DWORD>(me.numVerts)) {
                    ok = false;
                    break;
                }
            }
            if (!ok) {
                continue;
            }
            for (int k = 0; k < 3; ++k) {
                const DWORD t = tf[i].t[k];
                if (static_cast<std::size_t>(t) >= out.uvs.size()) {
                    setReason(reason, L"该 UV 映射通道角索引越界");
                    return false;
                }
                out.cornerUvs.push_back(static_cast<std::uint32_t>(t));
            }
        }
        return true;
    }

    setReason(reason, L"对象类型不支持 UV 通道读取");
    return false;
}

bool ensureNodeUvChannel(INode* node, int mapChannel, bool* created, std::wstring* reason)
{
    if (created) {
        *created = false;
    }
    Object* base = directBaseObject(node);
    if (!base) {
        setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh 创建 UV 通道");
        return false;
    }
    if (mapChannel < 1 || mapChannel >= MAX_MESHMAPS) {
        setReason(reason, L"映射通道号超出范围（1-99）");
        return false;
    }

    if (base->IsSubClassOf(polyObjectClassID)) {
        PolyObject* po = static_cast<PolyObject*>(base);
        MNMesh& mm = po->mm;
        bool did = false;
        if (mm.MNum() <= mapChannel) {
            mm.SetMapNum(mapChannel + 1);
            did = true;
        }
        MNMap* map = mm.M(mapChannel);
        if (!map || map->GetFlag(MN_DEAD) || map->numv <= 0 || map->numf != mm.numf
            || map->v == nullptr || map->f == nullptr) {
            mm.InitMap(mapChannel);
            did = true;
        }
        map = mm.M(mapChannel);
        if (!map || map->GetFlag(MN_DEAD) || map->numf != mm.numf || map->v == nullptr || map->f == nullptr) {
            setReason(reason, L"初始化 UV 映射通道失败");
            return false;
        }
        if (created) {
            *created = did;
        }
        return true;
    }

    if (base->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(base);
        Mesh& me = tri->mesh;
        if (me.numFaces <= 0 || me.faces == nullptr) {
            setReason(reason, L"几何面为空");
            return false;
        }
        bool did = false;
        if (me.getNumMaps() <= mapChannel) {
            me.setNumMaps(mapChannel + 1, TRUE);
            did = true;
        }
        if (!me.mapSupport(mapChannel)) {
            me.setMapSupport(mapChannel, TRUE);
            did = true;
        }
        if (me.mapFaces(mapChannel) == nullptr || me.mapVerts(mapChannel) == nullptr
            || me.getNumMapVerts(mapChannel) <= 0) {
            me.setNumMapFaces(mapChannel, me.numFaces, FALSE);
            me.setNumMapVerts(mapChannel, me.numVerts, FALSE);
            did = true;
        }
        if (!me.mapSupport(mapChannel) || me.mapFaces(mapChannel) == nullptr || me.mapVerts(mapChannel) == nullptr) {
            setReason(reason, L"初始化 UV 映射通道失败");
            return false;
        }
        if (created) {
            *created = did;
        }
        return true;
    }

    setReason(reason, L"对象类型不支持 UV 通道创建");
    return false;
}

bool disableNodeUvChannel(INode* node, int mapChannel, std::wstring* reason)
{
    if (mapChannel < 2 || mapChannel >= MAX_MESHMAPS) {
        setReason(reason, L"仅可移除通道 2 及以上的映射通道");
        return false;
    }
    Object* base = directBaseObject(node);
    if (!base) {
        setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh");
        return false;
    }
    if (base->IsSubClassOf(polyObjectClassID)) {
        PolyObject* po = static_cast<PolyObject*>(base);
        MNMesh& mm = po->mm;
        if (mapChannel < mm.MNum()) {
            MNMap* map = mm.M(mapChannel);
            if (map && !map->GetFlag(MN_DEAD)) {
                mm.ClearMap(mapChannel);
            }
        }
        return true;
    }
    if (base->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(base);
        Mesh& me = tri->mesh;
        if (mapChannel < me.getNumMaps() && me.mapSupport(mapChannel)) {
            me.setMapSupport(mapChannel, FALSE);
        }
        return true;
    }
    setReason(reason, L"对象类型不支持 UV 通道移除");
    return false;
}

bool makePlanarUvState(INode* node, muv::UvState& out, std::wstring* reason)
{
    out = muv::UvState{};
    Object* base = directBaseObject(node);
    if (!base) {
        setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh");
        return false;
    }
    auto normalize = [](float v, float lo, float span) -> float {
        return span > 1e-6f ? (v - lo) / span : 0.5f;
    };

    if (base->IsSubClassOf(polyObjectClassID)) {
        PolyObject* po = static_cast<PolyObject*>(base);
        MNMesh& mm = po->mm;
        if (mm.numv <= 0 || mm.numf <= 0 || mm.v == nullptr || mm.F(0) == nullptr) {
            setReason(reason, L"对象几何为空");
            return false;
        }
        float minx = mm.v[0].p.x, maxx = minx;
        float miny = mm.v[0].p.y, maxy = miny;
        for (int i = 1; i < mm.numv; ++i) {
            minx = std::min(minx, mm.v[i].p.x);
            maxx = std::max(maxx, mm.v[i].p.x);
            miny = std::min(miny, mm.v[i].p.y);
            maxy = std::max(maxy, mm.v[i].p.y);
        }
        const float sx = maxx - minx;
        const float sy = maxy - miny;
        out.uvs.reserve(static_cast<std::size_t>(mm.numv));
        for (int i = 0; i < mm.numv; ++i) {
            out.uvs.push_back(muv::Vec2{normalize(mm.v[i].p.x, minx, sx), normalize(mm.v[i].p.y, miny, sy)});
        }
        for (int i = 0; i < mm.numf; ++i) {
            const MNFace* f = mm.F(i);
            if (!f || f->deg < 3 || f->vtx == nullptr || f->GetFlag(MN_DEAD)) {
                continue;
            }
            bool ok = true;
            for (int k = 0; k < f->deg; ++k) {
                if (f->vtx[k] < 0 || f->vtx[k] >= mm.numv) {
                    ok = false;
                    break;
                }
            }
            if (!ok) {
                continue;
            }
            for (int k = 0; k < f->deg; ++k) {
                out.cornerUvs.push_back(static_cast<std::uint32_t>(f->vtx[k]));
            }
        }
        return !out.cornerUvs.empty();
    }

    if (base->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(base);
        Mesh& me = tri->mesh;
        if (me.numVerts <= 0 || me.numFaces <= 0 || me.verts == nullptr || me.faces == nullptr) {
            setReason(reason, L"对象几何为空");
            return false;
        }
        float minx = me.verts[0].x, maxx = minx;
        float miny = me.verts[0].y, maxy = miny;
        for (int i = 1; i < me.numVerts; ++i) {
            minx = std::min(minx, me.verts[i].x);
            maxx = std::max(maxx, me.verts[i].x);
            miny = std::min(miny, me.verts[i].y);
            maxy = std::max(maxy, me.verts[i].y);
        }
        const float sx = maxx - minx;
        const float sy = maxy - miny;
        out.uvs.reserve(static_cast<std::size_t>(me.numVerts));
        for (int i = 0; i < me.numVerts; ++i) {
            out.uvs.push_back(muv::Vec2{normalize(me.verts[i].x, minx, sx), normalize(me.verts[i].y, miny, sy)});
        }
        for (int i = 0; i < me.numFaces; ++i) {
            const Face& f = me.faces[i];
            bool ok = true;
            for (int k = 0; k < 3; ++k) {
                if (f.v[k] >= static_cast<DWORD>(me.numVerts)) {
                    ok = false;
                    break;
                }
            }
            if (!ok) {
                continue;
            }
            for (int k = 0; k < 3; ++k) {
                out.cornerUvs.push_back(static_cast<std::uint32_t>(f.v[k]));
            }
        }
        return !out.cornerUvs.empty();
    }

    setReason(reason, L"对象类型不支持平面投影初始化");
    return false;
}

bool writeNodeUvState(INode* node, int mapChannel, const muv::UvState& state, std::wstring* reason)
{
    Object* base = directBaseObject(node);
    if (!base) {
        setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh 直接读写 UV");
        return false;
    }
    if (mapChannel < 1) {
        setReason(reason, L"映射通道号必须大于等于 1");
        return false;
    }
    if (state.uvs.empty()) {
        setReason(reason, L"UV 拓扑状态为空");
        return false;
    }
    const std::size_t newUvCount = state.uvs.size();

    if (base->IsSubClassOf(polyObjectClassID)) {
        PolyObject* po = static_cast<PolyObject*>(base);
        MNMesh& mm = po->mm;
        if (mapChannel >= mm.MNum()) {
            setReason(reason, L"对象没有该 UV 映射通道");
            return false;
        }
        MNMap* map = mm.M(mapChannel);
        if (!map || map->GetFlag(MN_DEAD) || map->numf <= 0 || map->f == nullptr || map->v == nullptr) {
            setReason(reason, L"该 UV 映射通道为空");
            return false;
        }
        if (map->numf != mm.numf) {
            setReason(reason, L"UV 映射面数与几何面数不一致");
            return false;
        }
        // 先校验角数与面结构匹配，避免写一半破坏对象。
        std::size_t expected = 0;
        for (int i = 0; i < mm.numf; ++i) {
            const MNFace* f = mm.F(i);
            if (!f || f->deg < 3 || f->vtx == nullptr || f->GetFlag(MN_DEAD)) {
                continue;
            }
            bool ok = true;
            for (int k = 0; k < f->deg; ++k) {
                if (f->vtx[k] < 0 || f->vtx[k] >= mm.numv) {
                    ok = false;
                    break;
                }
            }
            if (!ok) {
                continue;
            }
            const MNMapFace* mf = map->F(i);
            if (!mf || mf->tv == nullptr || mf->deg != f->deg) {
                setReason(reason, L"UV 映射面角数与几何面不一致");
                return false;
            }
            expected += static_cast<std::size_t>(f->deg);
        }
        if (expected != state.cornerUvs.size()) {
            setReason(reason, L"UV 角引用数量与对象当前几何不一致");
            return false;
        }
        for (const std::uint32_t t : state.cornerUvs) {
            if (t >= newUvCount) {
                setReason(reason, L"UV 角索引越界");
                return false;
            }
        }

        map->setNumVerts(static_cast<int>(newUvCount));
        if (map->numv != static_cast<int>(newUvCount) || map->v == nullptr) {
            setReason(reason, L"调整 UV 映射顶点数失败");
            return false;
        }
        for (std::size_t i = 0; i < newUvCount; ++i) {
            map->v[i].x = state.uvs[i].u;
            map->v[i].y = state.uvs[i].v;
            map->v[i].z = 0.0f;
        }
        std::size_t corner = 0;
        for (int i = 0; i < mm.numf; ++i) {
            const MNFace* f = mm.F(i);
            if (!f || f->deg < 3 || f->vtx == nullptr || f->GetFlag(MN_DEAD)) {
                continue;
            }
            bool ok = true;
            for (int k = 0; k < f->deg; ++k) {
                if (f->vtx[k] < 0 || f->vtx[k] >= mm.numv) {
                    ok = false;
                    break;
                }
            }
            if (!ok) {
                continue;
            }
            MNMapFace* mf = map->F(i);
            for (int k = 0; k < f->deg; ++k) {
                mf->tv[k] = static_cast<int>(state.cornerUvs[corner++]);
            }
        }
        return true;
    }
    if (base->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(base);
        Mesh& me = tri->mesh;
        if (!me.mapSupport(mapChannel) || me.getNumMapVerts(mapChannel) <= 0 || me.mapVerts(mapChannel) == nullptr ||
            me.mapFaces(mapChannel) == nullptr) {
            setReason(reason, L"该 UV 映射通道为空");
            return false;
        }
        if (me.numFaces <= 0 || me.faces == nullptr) {
            setReason(reason, L"几何面为空");
            return false;
        }
        std::size_t expected = 0;
        for (int i = 0; i < me.numFaces; ++i) {
            const Face& f = me.faces[i];
            bool ok = true;
            for (int k = 0; k < 3; ++k) {
                if (f.v[k] >= static_cast<DWORD>(me.numVerts)) {
                    ok = false;
                    break;
                }
            }
            if (ok) {
                expected += 3;
            }
        }
        if (expected != state.cornerUvs.size()) {
            setReason(reason, L"UV 角引用数量与对象当前几何不一致");
            return false;
        }
        for (const std::uint32_t t : state.cornerUvs) {
            if (t >= newUvCount) {
                setReason(reason, L"UV 角索引越界");
                return false;
            }
        }

        me.setNumMapVerts(mapChannel, static_cast<int>(newUvCount), TRUE);
        UVVert* tv = me.mapVerts(mapChannel);
        TVFace* tf = me.mapFaces(mapChannel);
        if (!tv || !tf || static_cast<std::size_t>(me.getNumMapVerts(mapChannel)) != newUvCount) {
            setReason(reason, L"调整 UV 映射顶点数失败");
            return false;
        }
        for (std::size_t i = 0; i < newUvCount; ++i) {
            tv[i].x = state.uvs[i].u;
            tv[i].y = state.uvs[i].v;
            tv[i].z = 0.0f;
        }
        std::size_t corner = 0;
        for (int i = 0; i < me.numFaces; ++i) {
            const Face& f = me.faces[i];
            bool ok = true;
            for (int k = 0; k < 3; ++k) {
                if (f.v[k] >= static_cast<DWORD>(me.numVerts)) {
                    ok = false;
                    break;
                }
            }
            if (!ok) {
                continue;
            }
            for (int k = 0; k < 3; ++k) {
                tf[i].t[k] = static_cast<DWORD>(state.cornerUvs[corner++]);
            }
        }
        return true;
    }

    setReason(reason, L"对象类型不支持 UV 拓扑写回");
    return false;
}

void notifyUvChanged(INode* node, bool redraw)
{
    if (!node) {
        return;
    }
    Object* ref = node->GetObjectRef();
    if (!ref) {
        return;
    }
    if (ref->IsSubClassOf(polyObjectClassID)) {
        PolyObject* po = static_cast<PolyObject*>(ref);
        // 对齐 polyop 的官方路径：只调用 EPoly::LocalDataChanged(TEXMAP_CHANNEL)
        //（其内部会 InvalidateHardwareMesh 并 NotifyDependents）。
        // 不再额外调用 PolyObject::InvalidateChannels / 重复 NotifyDependents：
        // 实测该组合会让后续给 Editable Poly 添加修改器（如 UnwrapUVW）时 epoly.dlo 自旋卡死。
        EPoly* ep = (EPoly*)(po->GetInterface(EPOLY_INTERFACE));
        if (ep) {
            ep->LocalDataChanged(TEXMAP_CHANNEL);
            if (redraw) {
                Interface* ipRedraw = GetCOREInterface();
                if (ipRedraw) {
                    ipRedraw->RedrawViews(ipRedraw->GetTime());
                }
            }
            return;
        }
    } else if (ref->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(ref);
        tri->InvalidateChannels(TEXMAP_CHANNEL);
    }
    ref->NotifyDependents(FOREVER, PART_TEXMAP, REFMSG_CHANGE);

    if (redraw) {
        Interface* ip = GetCOREInterface();
        if (ip) {
            ip->RedrawViews(ip->GetTime());
        }
    }
}

namespace {

/// 仅支持无修改器的 Editable Poly（UDIM 复制需要克隆几何面）。
PolyObject* directPolyObject(INode* node, std::wstring* reason)
{
    Object* base = directBaseObject(node);
    if (!base || !base->IsSubClassOf(polyObjectClassID)) {
        setReason(reason, L"UDIM 复制仅支持无修改器的 Editable Poly");
        return nullptr;
    }
    return static_cast<PolyObject*>(base);
}

} // namespace

bool nodeFaceCount(INode* node, int* faceCount, std::wstring* reason)
{
    if (faceCount) {
        *faceCount = 0;
    }
    Object* base = directBaseObject(node);
    if (!base) {
        setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh");
        return false;
    }
    if (base->IsSubClassOf(polyObjectClassID)) {
        PolyObject* po = static_cast<PolyObject*>(base);
        if (faceCount) {
            *faceCount = po->mm.numf;
        }
        return true;
    }
    if (base->IsSubClassOf(triObjectClassID)) {
        TriObject* tri = static_cast<TriObject*>(base);
        if (faceCount) {
            *faceCount = tri->GetMesh().getNumFaces();
        }
        return true;
    }
    setReason(reason, L"对象类型不支持读取面数");
    return false;
}

bool duplicateNodeFaces(INode* node, const std::vector<int>& sourceFaces, std::vector<int>* newFaces,
                        std::wstring* reason)
{
    if (newFaces) {
        newFaces->clear();
    }
    PolyObject* po = directPolyObject(node, reason);
    if (!po) {
        return false;
    }
    if (sourceFaces.empty()) {
        setReason(reason, L"没有需要复制的面");
        return false;
    }
    MNMesh& mm = po->mm;
    const int before = mm.numf;
    for (const int f : sourceFaces) {
        if (f < 0 || f >= before) {
            setReason(reason, L"源面索引越界");
            return false;
        }
        const MNFace* face = mm.F(f);
        if (!face || face->GetFlag(MN_DEAD) || face->deg < 3) {
            setReason(reason, L"源面无效（已删除或退化）");
            return false;
        }
    }

    // 克隆前保存用户原有面选择（MN_SEL），完成后在所有退出路径恢复，不吞掉原选区。
    BitArray savedFaceSel(before);
    savedFaceSel.ClearAll();
    for (int f = 0; f < before; ++f) {
        if (const MNFace* face = mm.F(f)) {
            if (face->GetFlag(MN_SEL)) {
                savedFaceSel.Set(f);
            }
        }
    }
    auto restoreFaceSel = [&]() {
        mm.ClearFFlags(MN_SEL);
        const int limit = before < mm.numf ? before : mm.numf;
        for (int f = 0; f < limit; ++f) {
            if (savedFaceSel[f]) {
                if (MNFace* face = mm.F(f)) {
                    if (!face->GetFlag(MN_DEAD)) {
                        face->SetFlag(MN_SEL);
                    }
                }
            }
        }
    };

    // 选中源面 → CloneFaces 会连同其顶点 / 边一起克隆，新面追加在尾部。
    mm.ClearFFlags(MN_SEL);
    for (const int f : sourceFaces) {
        mm.F(f)->SetFlag(MN_SEL);
    }
    mm.CloneFaces(MN_SEL, true);

    const int expected = before + static_cast<int>(sourceFaces.size());
    if (mm.numf != expected) {
        // 克隆结果与预期不符：回滚，保证对象不被破坏。
        for (int f = before; f < mm.numf; ++f) {
            if (MNFace* face = mm.F(f)) {
                face->SetFlag(MN_DEAD);
            }
        }
        mm.DeleteFlaggedFaces(MN_DEAD);
        restoreFaceSel();
        setReason(reason, L"克隆面数量与预期不一致，已回滚");
        return false;
    }
    // 映射面必须与几何面同步，否则无法写入 UV。
    for (int ch = 0; ch < mm.MNum(); ++ch) {
        const MNMap* map = mm.M(ch);
        if (map && !map->GetFlag(MN_DEAD) && map->numf != mm.numf) {
            for (int f = before; f < mm.numf; ++f) {
                if (MNFace* face = mm.F(f)) {
                    face->SetFlag(MN_DEAD);
                }
            }
            mm.DeleteFlaggedFaces(MN_DEAD);
            restoreFaceSel();
            setReason(reason, L"克隆后 UV 映射面与几何面不同步，已回滚");
            return false;
        }
    }

    restoreFaceSel();
    if (newFaces) {
        newFaces->reserve(static_cast<std::size_t>(mm.numf - before));
        for (int f = before; f < mm.numf; ++f) {
            newFaces->push_back(f);
        }
    }
    return true;
}

bool deleteNodeFacesFrom(INode* node, int keepFaceCount, std::wstring* reason)
{
    PolyObject* po = directPolyObject(node, reason);
    if (!po) {
        return false;
    }
    MNMesh& mm = po->mm;
    if (keepFaceCount < 0 || keepFaceCount > mm.numf) {
        setReason(reason, L"面数基准无效");
        return false;
    }
    if (keepFaceCount == mm.numf) {
        return true; // 没有需要删除的面
    }
    for (int f = keepFaceCount; f < mm.numf; ++f) {
        if (MNFace* face = mm.F(f)) {
            face->SetFlag(MN_DEAD);
        }
    }
    mm.DeleteFlaggedFaces(MN_DEAD);
    return true;
}

void notifyTopologyChanged(INode* node)
{
    if (!node) {
        return;
    }
    Object* ref = node->GetObjectRef();
    if (!ref) {
        return;
    }
    if (ref->IsSubClassOf(polyObjectClassID)) {
        PolyObject* po = static_cast<PolyObject*>(ref);
        // 面增删属于拓扑变化：走 EPoly::LocalDataChanged(TOPO_CHANNEL)（内部会刷新硬件网格并通知依赖）。
        EPoly* ep = (EPoly*)(po->GetInterface(EPOLY_INTERFACE));
        if (ep) {
            ep->LocalDataChanged(TOPO_CHANNEL);
            Interface* ipRedraw = GetCOREInterface();
            if (ipRedraw) {
                ipRedraw->RedrawViews(ipRedraw->GetTime());
            }
            return;
        }
    }
    ref->NotifyDependents(FOREVER, PART_TOPO, REFMSG_CHANGE);
    Interface* ip = GetCOREInterface();
    if (ip) {
        ip->RedrawViews(ip->GetTime());
    }
}

} // namespace muvmax
