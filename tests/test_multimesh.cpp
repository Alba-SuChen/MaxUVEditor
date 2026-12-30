// Phase 6 批次 31：多物体同时编辑核心（合并网格 / UV 切片 / 拓扑编辑拆分 / 异常输入）。
#include "test_common.h"

#include <cstdint>
#include <string>
#include <vector>

#include "muv/MultiMesh.h"
#include "muv/Selection.h"
#include "muv/Topology.h"
#include "muv/UvPersist.h"
#include "muv/UvTools.h"

using namespace muv;

namespace {

Mesh makeQuad(float u0, float v0, float u1, float v1, std::uint32_t material = 0)
{
    Mesh m;
    m.positions = {Vec3{0.0f, 0.0f, 0.0f}, Vec3{1.0f, 0.0f, 0.0f}, Vec3{1.0f, 1.0f, 0.0f}, Vec3{0.0f, 1.0f, 0.0f}};
    m.uvs = {Vec2{u0, v0}, Vec2{u1, v0}, Vec2{u1, v1}, Vec2{u0, v1}};
    const std::uint32_t vi[4] = {0, 1, 2, 3};
    const std::uint32_t ui[4] = {0, 1, 2, 3};
    m.addFace(vi, ui, 4, material);
    return m;
}

void testMergeOffsets()
{
    const Mesh a = makeQuad(0.0f, 0.0f, 1.0f, 1.0f, 1);
    Mesh b;
    b.positions = {Vec3{0.0f, 0.0f, 0.0f}, Vec3{2.0f, 0.0f, 0.0f}, Vec3{2.0f, 2.0f, 0.0f}};
    b.uvs = {Vec2{2.0f, 0.0f}, Vec2{3.0f, 0.0f}, Vec2{3.0f, 1.0f}};
    const std::uint32_t vi[3] = {0, 1, 2};
    const std::uint32_t ui[3] = {0, 1, 2};
    b.addFace(vi, ui, 3, 2);

    std::vector<const Mesh*> inputs = {&a, &b};
    MergedMesh merged;
    TEST_CHECK(mergeMeshes(inputs, merged));
    TEST_CHECK(merged.parts.size() == 2);
    TEST_CHECK(merged.mesh.positions.size() == 7);
    TEST_CHECK(merged.mesh.uvs.size() == 7);
    TEST_CHECK(merged.mesh.corners.size() == 7);
    TEST_CHECK(merged.mesh.faces.size() == 2);

    const MeshPart& pa = merged.parts[0];
    const MeshPart& pb = merged.parts[1];
    TEST_CHECK(pa.faceStart == 0 && pa.faceCount == 1);
    TEST_CHECK(pa.vertexStart == 0 && pa.vertexCount == 4);
    TEST_CHECK(pa.uvStart == 0 && pa.uvCount == 4);
    TEST_CHECK(pa.cornerStart == 0 && pa.cornerCount == 4);
    TEST_CHECK(pb.faceStart == 1 && pb.faceCount == 1);
    TEST_CHECK(pb.vertexStart == 4 && pb.vertexCount == 3);
    TEST_CHECK(pb.uvStart == 4 && pb.uvCount == 3);
    TEST_CHECK(pb.cornerStart == 4 && pb.cornerCount == 3);

    // 偏移后的索引指向各自对象的数据
    TEST_CHECK(merged.mesh.faces[1].firstCorner == 4);
    TEST_CHECK(merged.mesh.faces[1].material == 2);
    for (std::uint32_t k = 0; k < 3; ++k) {
        const Corner& c = merged.mesh.corners[4 + k];
        TEST_CHECK(c.vertex == 4 + k);
        TEST_CHECK(c.uv == 4 + k);
    }
    TEST_CHECK(merged.mesh.uvs[4] == b.uvs[0]);
    TEST_CHECK(merged.mesh.positions[4].x == 0.0f);
    TEST_CHECK(merged.mesh.positions[5].x == 2.0f);

    const MergeCheck check = checkMergedMesh(merged);
    TEST_CHECK(check.ok);

    // 合并后拓扑按连通性分离：两个对象各自成岛，不共享 UV 边（四边形 4 边 + 三角形 3 边）
    UvTopology topo;
    topo.build(merged.mesh);
    TEST_CHECK(topo.built());
    TEST_CHECK(topo.vertexCount() == 7);
    TEST_CHECK(topo.faceCount() == 2);
    TEST_CHECK(topo.islandCount() == 2);
    TEST_CHECK(topo.edgeCount() == 7);
}

void testNullAndEmptyInputs()
{
    MergedMesh merged;
    TEST_CHECK(!mergeMeshes({}, merged));
    TEST_CHECK(merged.parts.empty());
    TEST_CHECK(merged.empty());

    const Mesh a = makeQuad(0.0f, 0.0f, 1.0f, 1.0f);
    const Mesh empty;
    std::vector<const Mesh*> inputs = {nullptr, &empty, &a};
    TEST_CHECK(mergeMeshes(inputs, merged));
    TEST_CHECK(merged.parts.size() == 3);
    TEST_CHECK(merged.parts[0].faceCount == 0 && merged.parts[0].vertexCount == 0);
    TEST_CHECK(merged.parts[1].faceCount == 0 && merged.parts[1].cornerCount == 0);
    TEST_CHECK(merged.parts[2].faceStart == 0 && merged.parts[2].vertexStart == 0);
    TEST_CHECK(checkMergedMesh(merged).ok);
}

void testSplitUvSlices()
{
    const Mesh a = makeQuad(0.0f, 0.25f, 0.5f, 0.75f);
    const Mesh b = makeQuad(2.0f, 0.0f, 3.0f, 1.0f);
    std::vector<const Mesh*> inputs = {&a, &b};
    MergedMesh merged;
    TEST_CHECK(mergeMeshes(inputs, merged));

    // 模拟合并网格上的坐标编辑：全部 U +0.25
    std::vector<Vec2> edited = merged.mesh.uvs;
    for (Vec2& t : edited) {
        t.u += 0.25f;
    }
    std::vector<std::vector<Vec2>> slices;
    std::string error;
    TEST_CHECK(splitUvSlices(merged.parts, edited.size(), edited, slices, &error));
    TEST_CHECK(error.empty());
    TEST_CHECK(slices.size() == 2);
    TEST_CHECK(slices[0].size() == 4);
    TEST_CHECK(slices[1].size() == 4);
    for (std::size_t i = 0; i < 4; ++i) {
        TEST_CHECK(slices[0][i] == Vec2(a.uvs[i].u + 0.25f, a.uvs[i].v));
        TEST_CHECK(slices[1][i] == Vec2(b.uvs[i].u + 0.25f, b.uvs[i].v));
    }

    // 错误路径：总长度不符 / 分片区间不连续 / 区间越界
    TEST_CHECK(!splitUvSlices(merged.parts, edited.size() - 1, edited, slices, &error));
    TEST_CHECK(!error.empty());
    TEST_CHECK(slices.empty());
    std::vector<MeshPart> badParts = merged.parts;
    badParts[1].uvStart += 1;
    error.clear();
    TEST_CHECK(!splitUvSlices(badParts, edited.size(), edited, slices, &error));
    TEST_CHECK(!error.empty());
    badParts = merged.parts;
    badParts[0].uvCount += 1;
    TEST_CHECK(!splitUvSlices(badParts, edited.size(), edited, slices, &error));
}

void testSplitTopologyEdit()
{
    const Mesh a = makeQuad(0.0f, 0.0f, 1.0f, 1.0f);
    const Mesh b = makeQuad(1.0f, 0.0f, 2.0f, 1.0f);
    std::vector<const Mesh*> inputs = {&a, &b};
    MergedMesh merged;
    TEST_CHECK(mergeMeshes(inputs, merged));

    const UvState before = UvState::capture(merged.mesh);
    // 模拟拓扑编辑：对象 A 第 2 个角使用新 UV 顶点；对象 B 前两个角共享另一个新 UV 顶点。
    const std::uint32_t newUvForA = static_cast<std::uint32_t>(merged.mesh.uvs.size());
    merged.mesh.uvs.push_back(Vec2{0.5f, 0.5f});
    merged.mesh.corners[1].uv = newUvForA;
    const std::uint32_t newUvForB = static_cast<std::uint32_t>(merged.mesh.uvs.size());
    merged.mesh.uvs.push_back(Vec2{8.5f, 0.25f});
    merged.mesh.corners[4].uv = newUvForB;
    merged.mesh.corners[5].uv = newUvForB;

    const UvTopologyEdit edit = UvTopologyEdit::capture(before, merged.mesh, 1);
    TEST_CHECK(!edit.empty());

    std::vector<PartTopologyEdit> parts;
    std::string error;
    TEST_CHECK(splitTopologyEdit(merged.parts, merged.mesh.corners.size(), edit, parts, &error));
    TEST_CHECK(error.empty());
    TEST_CHECK(parts.size() == 2);

    // 对象 A：before 为原 4 UV；after 压缩角引用到的 UV（未被引用的原 UV 1 被丢弃），
    // 第 2 个角改指新 UV（首次引用顺序：uv0, 新 UV, uv2, uv3）。
    TEST_CHECK(parts[0].before.uvs == a.uvs);
    TEST_CHECK(parts[0].before.cornerUvs == std::vector<std::uint32_t>({0, 1, 2, 3}));
    TEST_CHECK(parts[0].after.uvs.size() == 4);
    TEST_CHECK(parts[0].after.uvs[0] == a.uvs[0]);
    TEST_CHECK(parts[0].after.uvs[1] == Vec2(0.5f, 0.5f));
    TEST_CHECK(parts[0].after.uvs[2] == a.uvs[2]);
    TEST_CHECK(parts[0].after.uvs[3] == a.uvs[3]);
    TEST_CHECK(parts[0].after.cornerUvs == std::vector<std::uint32_t>({0, 1, 2, 3}));

    // 对象 B：before 为原 4 UV；after 前两个角共享新 UV，原 UV 0 / 1 未被引用被丢弃，压缩为 3 个 UV。
    TEST_CHECK(parts[1].before.uvs == b.uvs);
    TEST_CHECK(parts[1].before.cornerUvs == std::vector<std::uint32_t>({0, 1, 2, 3}));
    TEST_CHECK(parts[1].after.uvs.size() == 3);
    TEST_CHECK(parts[1].after.uvs[0] == Vec2(8.5f, 0.25f));
    TEST_CHECK(parts[1].after.uvs[1] == b.uvs[2]);
    TEST_CHECK(parts[1].after.uvs[2] == b.uvs[3]);
    TEST_CHECK(parts[1].after.cornerUvs == std::vector<std::uint32_t>({0, 0, 1, 2}));

    // 逐对象应用后的 UV 坐标应与合并网格完全一致
    Mesh mergedAfter = merged.mesh;
    const std::vector<std::uint32_t> cornerStarts = {0, 4};
    const Mesh* originals[2] = {&a, &b};
    for (std::size_t p = 0; p < 2; ++p) {
        Mesh local = *originals[p];
        TEST_CHECK(parts[p].before.applyTo(local));
        TEST_CHECK(local.uvs == originals[p]->uvs);
        TEST_CHECK(local.corners.size() == originals[p]->corners.size());
        for (std::size_t k = 0; k < local.corners.size(); ++k) {
            TEST_CHECK(local.corners[k].uv == originals[p]->corners[k].uv);
        }
        TEST_CHECK(parts[p].after.applyTo(local));
        for (std::size_t k = 0; k < local.corners.size(); ++k) {
            const Corner& mc = mergedAfter.corners[cornerStarts[p] + k];
            TEST_CHECK(local.corners[k].uv < local.uvs.size());
            if (local.corners[k].uv < local.uvs.size() && mc.uv < mergedAfter.uvs.size()) {
                TEST_CHECK(local.uvs[local.corners[k].uv] == mergedAfter.uvs[mc.uv]);
            }
        }
    }

    // 错误路径：角数量不一致 / 角引用越界
    TEST_CHECK(!splitTopologyEdit(merged.parts, merged.mesh.corners.size() + 1, edit, parts, &error));
    TEST_CHECK(!error.empty());
    TEST_CHECK(parts.empty());
    UvTopologyEdit badEdit = edit;
    badEdit.after.cornerUvs[0] = 99999;
    TEST_CHECK(!splitTopologyEdit(merged.parts, merged.mesh.corners.size(), badEdit, parts, &error));
    TEST_CHECK(!error.empty());

    // 空分片（中间对象没有几何）：拆分结果与原对象对齐，空分片为空编辑
    const Mesh empty;
    std::vector<const Mesh*> withEmpty = {&a, &empty, &b};
    MergedMesh mergedEmpty;
    TEST_CHECK(mergeMeshes(withEmpty, mergedEmpty));
    TEST_CHECK(splitTopologyEdit(mergedEmpty.parts, merged.mesh.corners.size(), edit, parts, &error));
    TEST_CHECK(parts.size() == 3);
    TEST_CHECK(parts[1].before.empty() && parts[1].after.empty());
    TEST_CHECK(parts[0].after.cornerUvs == std::vector<std::uint32_t>({0, 1, 2, 3}));
    TEST_CHECK(parts[2].after.uvs.size() == 3);
    TEST_CHECK(parts[2].after.cornerUvs == std::vector<std::uint32_t>({0, 0, 1, 2}));
}

void testMalformedMerge()
{
    Mesh bad;
    bad.positions = {Vec3{0.0f, 0.0f, 0.0f}, Vec3{1.0f, 0.0f, 0.0f}, Vec3{2.0f, 0.0f, 0.0f}};
    bad.uvs = {Vec2{0.0f, 0.0f}, Vec2{1.0f, 1.0f}};
    bad.corners = {Corner{0, 0}, Corner{1, 5}, Corner{2, 1}}; // 角 1 的 UV 索引越界
    bad.faces = {Face{0, 5}, Face{2, 1}};                     // 面 0 角区间越界
    const Mesh good = makeQuad(0.0f, 0.0f, 1.0f, 1.0f);

    std::vector<const Mesh*> inputs = {&bad, &good};
    MergedMesh merged;
    TEST_CHECK(mergeMeshes(inputs, merged));
    TEST_CHECK(merged.parts.size() == 2);
    TEST_CHECK(merged.mesh.faces.size() == 3);
    // 损坏面改为空面；越界角引用改为 kInvalidIndex，不影响后续对象的偏移数据。
    TEST_CHECK(merged.mesh.faces[0].cornerCount == 0);
    TEST_CHECK(merged.mesh.faces[1].firstCorner == 2 && merged.mesh.faces[1].cornerCount == 1);
    TEST_CHECK(merged.mesh.corners[1].uv == kInvalidIndex);
    TEST_CHECK(merged.mesh.faces[2].firstCorner == 3 && merged.mesh.faces[2].cornerCount == 4);
    TEST_CHECK(merged.mesh.faces[2].material == 0);
    TEST_CHECK(merged.parts[1].vertexStart == 3 && merged.parts[1].cornerStart == 3);
    TEST_CHECK(merged.mesh.corners[3].vertex == 3 && merged.mesh.corners[3].uv == 2);
    // 异常输入合并后一致性检查失败（存在空面 / 1 角面），但不崩溃。
    TEST_CHECK(!checkMergedMesh(merged).ok);
    TEST_CHECK(!checkMergedMesh(merged).error.empty());
    // UV 切片仍可用（分片 UV 区间由合并过程维护）
    std::vector<std::vector<Vec2>> slices;
    std::string error;
    TEST_CHECK(splitUvSlices(merged.parts, merged.mesh.uvs.size(), merged.mesh.uvs, slices, &error));
    TEST_CHECK(slices.size() == 2 && slices[0].size() == 2 && slices[1].size() == 4);
}

void testSplitFaceCopyEdit()
{
    const Mesh a = makeQuad(0.0f, 0.0f, 1.0f, 1.0f);
    const Mesh b = makeQuad(1.0f, 0.0f, 2.0f, 1.0f);
    std::vector<const Mesh*> inputs = {&a, &b};
    MergedMesh merged;
    TEST_CHECK(mergeMeshes(inputs, merged));
    const Mesh base = merged.mesh;

    // 场景 1：只选对象 A 的面做 UDIM 复制
    {
        Mesh work = base;
        UvTopology topo;
        topo.build(work);
        Selection sel;
        resetSelection(work, topo, sel);
        sel.mode = SelMode::Face;
        sel.faces[0] = 1;
        syncSelectionMasks(work, topo, sel);
        const UvState before = UvState::capture(work);
        const ToolResult r = copyUdim(work, topo, sel, 1, 0);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.appendedFaceSources == std::vector<std::uint32_t>({0}));
        TEST_CHECK(r.changed == 1);

        UvTopologyEdit edit = UvTopologyEdit::capture(before, work, 1);
        edit.appendedFaceSources = r.appendedFaceSources;

        std::vector<PartTopologyEdit> parts;
        std::string error;
        TEST_CHECK(splitFaceCopyEdit(merged.parts, base, edit, parts, &error));
        TEST_CHECK(error.empty());
        TEST_CHECK(parts.size() == 2);

        // A：原 4 角 + 1 个克隆面 4 角；追加面源面局部索引 0
        TEST_CHECK(parts[0].appendedFaceSources == std::vector<std::uint32_t>({0}));
        TEST_CHECK(parts[0].before.uvs == a.uvs);
        TEST_CHECK(parts[0].before.cornerUvs == std::vector<std::uint32_t>({0, 1, 2, 3}));
        TEST_CHECK(parts[0].after.uvs.size() == 8);
        TEST_CHECK(parts[0].after.cornerUvs == std::vector<std::uint32_t>({0, 1, 2, 3, 4, 5, 6, 7}));
        for (std::size_t k = 0; k < 4; ++k) {
            TEST_CHECK(parts[0].after.uvs[k] == a.uvs[k]);
            TEST_CHECK(parts[0].after.uvs[4 + k] == Vec2(a.uvs[k].u + 1.0f, a.uvs[k].v));
        }
        // B：无新增面，after == before
        TEST_CHECK(parts[1].appendedFaceSources.empty());
        TEST_CHECK(parts[1].before == parts[1].after);
        TEST_CHECK(parts[1].after.uvs == b.uvs);
    }
    // 场景 2：两个对象都选，按全局追加顺序（面 0 副本在前、面 1 副本在后）归类
    {
        Mesh work = base;
        UvTopology topo;
        topo.build(work);
        Selection sel;
        resetSelection(work, topo, sel);
        sel.mode = SelMode::Face;
        sel.faces.assign(work.faces.size(), 1);
        syncSelectionMasks(work, topo, sel);
        const UvState before = UvState::capture(work);
        const ToolResult r = copyUdim(work, topo, sel, 1, 0);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.appendedFaceSources == std::vector<std::uint32_t>({0, 1}));
        UvTopologyEdit edit = UvTopologyEdit::capture(before, work, 1);
        edit.appendedFaceSources = r.appendedFaceSources;

        std::vector<PartTopologyEdit> parts;
        std::string error;
        TEST_CHECK(splitFaceCopyEdit(merged.parts, base, edit, parts, &error));
        TEST_CHECK(error.empty());
        TEST_CHECK(parts[0].appendedFaceSources == std::vector<std::uint32_t>({0}));
        TEST_CHECK(parts[1].appendedFaceSources == std::vector<std::uint32_t>({0}));
        for (std::size_t i = 0; i < 2; ++i) {
            TEST_CHECK(parts[i].after.uvs.size() == 8);
            TEST_CHECK(parts[i].after.cornerUvs == std::vector<std::uint32_t>({0, 1, 2, 3, 4, 5, 6, 7}));
            const std::vector<Vec2>& srcUv = (i == 0) ? a.uvs : b.uvs;
            for (std::size_t k = 0; k < 4; ++k) {
                TEST_CHECK(parts[i].after.uvs[4 + k] == Vec2(srcUv[k].u + 1.0f, srcUv[k].v));
            }
        }
    }
    // 错误路径：无新增面 / 源面越界 / 追加角数不足
    {
        const UvTopologyEdit emptyEdit = UvTopologyEdit::capture(UvState::capture(base), base, 1);
        std::vector<PartTopologyEdit> parts;
        std::string error;
        TEST_CHECK(!splitFaceCopyEdit(merged.parts, base, emptyEdit, parts, &error));
        TEST_CHECK(!error.empty());

        UvTopologyEdit bad = emptyEdit;
        bad.appendedFaceSources = {999};
        TEST_CHECK(!splitFaceCopyEdit(merged.parts, base, bad, parts, &error));
        TEST_CHECK(!error.empty());

        UvTopologyEdit shortCorners = emptyEdit;
        shortCorners.appendedFaceSources = {0};
        TEST_CHECK(!splitFaceCopyEdit(merged.parts, base, shortCorners, parts, &error));
        TEST_CHECK(!error.empty());
    }
}

void testMarkerPartSlices()
{
    const Mesh a = makeQuad(0.0f, 0.0f, 1.0f, 1.0f);
    const Mesh b = makeQuad(1.0f, 0.0f, 2.0f, 1.0f);
    std::vector<const Mesh*> inputs = {&a, &b};
    MergedMesh merged;
    TEST_CHECK(mergeMeshes(inputs, merged));

    PersistedUvMarkers mergedMk;
    mergedMk.seamEdges = {{0, 1}, {4, 5}, {0, 5}}; // 最后一项跨对象
    mergedMk.pinnedUvs = {1, 6};

    const PersistedUvMarkers pa = sliceMarkersForPart(mergedMk, merged.parts[0]);
    const PersistedUvMarkers pb = sliceMarkersForPart(mergedMk, merged.parts[1]);
    TEST_CHECK(pa.seamEdges.size() == 1 && pa.seamEdges[0].first == 0 && pa.seamEdges[0].second == 1);
    TEST_CHECK(pb.seamEdges.size() == 1 && pb.seamEdges[0].first == 0 && pb.seamEdges[0].second == 1);
    TEST_CHECK(pa.pinnedUvs == std::vector<std::uint32_t>({1}));
    TEST_CHECK(pb.pinnedUvs == std::vector<std::uint32_t>({2}));

    const PersistedUvMarkers back = mergeMarkersFromParts({pa, pb}, merged.parts);
    PersistedUvMarkers expected;
    expected.seamEdges = {{0, 1}, {4, 5}};
    expected.pinnedUvs = {1, 6};
    TEST_CHECK(back == expected);
    PersistedUvMarkers decoded;
    TEST_CHECK(decodeUvMarkers(encodeUvMarkers(back), decoded));
    TEST_CHECK(decoded == expected);
}

} // namespace

void runMultiMeshTests()
{
    muftest::beginSection("multi: merge offsets / topology isolation");
    testMergeOffsets();
    muftest::beginSection("multi: null / empty inputs");
    testNullAndEmptyInputs();
    muftest::beginSection("multi: split uv slices");
    testSplitUvSlices();
    muftest::beginSection("multi: split topology edit");
    testSplitTopologyEdit();
    muftest::beginSection("multi: malformed merge");
    testMalformedMerge();
    muftest::beginSection("multi: split face copy edit (UDIM)");
    testSplitFaceCopyEdit();
    muftest::beginSection("multi: marker part slices");
    testMarkerPartSlices();
}
