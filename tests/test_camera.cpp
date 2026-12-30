// ViewCamera2D 单元测试：坐标变换、锚点缩放、平移与适配视图。
#include "test_common.h"

#include "ViewCamera2D.h"

using namespace muv;

static void testRoundTrip()
{
    muftest::beginSection("world <-> screen round trip");
    ViewCamera2D cam;
    const float vpW = 1000.0f;
    const float vpH = 700.0f;

    const Vec2 samples[] = {{0.0f, 0.0f}, {0.5f, 0.5f}, {1.0f, 1.0f}, {-0.3f, 2.7f}};
    for (const Vec2& w : samples) {
        const Vec2 s = cam.worldToScreen(w, vpW, vpH);
        const Vec2 back = cam.screenToWorld(s, vpW, vpH);
        TEST_CHECK_NEAR(back.u, w.u, 1e-4);
        TEST_CHECK_NEAR(back.v, w.v, 1e-4);
    }

    // 默认中心 (0.5, 0.5) 映射到视口中心，且 V 轴向上
    const Vec2 centerScreen = cam.worldToScreen({0.5f, 0.5f}, vpW, vpH);
    TEST_CHECK_NEAR(centerScreen.u, vpW * 0.5f, 1e-4);
    TEST_CHECK_NEAR(centerScreen.v, vpH * 0.5f, 1e-4);

    const Vec2 above = cam.worldToScreen({0.5f, 0.6f}, vpW, vpH);
    TEST_CHECK(above.v < centerScreen.v); // UV 的 V 增大 → 屏幕 Y 减小
    const Vec2 right = cam.worldToScreen({0.6f, 0.5f}, vpW, vpH);
    TEST_CHECK(right.u > centerScreen.u);
}

static void testZoomAnchor()
{
    muftest::beginSection("zoom keeps anchor under cursor");
    ViewCamera2D cam;
    const float vpW = 900.0f;
    const float vpH = 600.0f;
    const Vec2 cursor{712.0f, 183.0f};

    const Vec2 worldBefore = cam.screenToWorld(cursor, vpW, vpH);
    const float scaleBefore = cam.pixelsPerUnit();

    cam.zoomAtScreen(cursor, 1.5f, vpW, vpH);
    TEST_CHECK_NEAR(cam.pixelsPerUnit(), scaleBefore * 1.5f, 1e-3);

    const Vec2 worldAfter = cam.screenToWorld(cursor, vpW, vpH);
    TEST_CHECK_NEAR(worldAfter.u, worldBefore.u, 1e-4);
    TEST_CHECK_NEAR(worldAfter.v, worldBefore.v, 1e-4);

    // 缩小后再检查一次
    cam.zoomAtScreen(cursor, 1.0f / 3.0f, vpW, vpH);
    const Vec2 worldAfter2 = cam.screenToWorld(cursor, vpW, vpH);
    TEST_CHECK_NEAR(worldAfter2.u, worldBefore.u, 1e-4);
    TEST_CHECK_NEAR(worldAfter2.v, worldBefore.v, 1e-4);

    // 非法因子被忽略
    const float scaleNow = cam.pixelsPerUnit();
    cam.zoomAtScreen(cursor, 0.0f, vpW, vpH);
    cam.zoomAtScreen(cursor, -2.0f, vpW, vpH);
    TEST_CHECK_NEAR(cam.pixelsPerUnit(), scaleNow, 1e-6);

    // 缩放上下限钳制
    cam.zoomAtScreen(cursor, 1e30f, vpW, vpH);
    TEST_CHECK_NEAR(cam.pixelsPerUnit(), ViewCamera2D::kMaxScale, 1e-1);
    cam.zoomAtScreen(cursor, 1e-40f, vpW, vpH);
    TEST_CHECK_NEAR(cam.pixelsPerUnit(), ViewCamera2D::kMinScale, 1e-7);
}

static void testPan()
{
    muftest::beginSection("pan by pixels");
    ViewCamera2D cam;
    const float vpW = 800.0f;
    const float vpH = 600.0f;
    const float scale = cam.pixelsPerUnit();
    const Vec2 before = cam.center();
    const Vec2 world = {0.75f, 0.25f};
    const Vec2 screenBefore = cam.worldToScreen(world, vpW, vpH);

    cam.panByPixels({100.0f, -50.0f}); // 鼠标向右上拖动

    // 面板拖动 (100, -50)：中心 u 减少 100/scale，v 随屏幕向下拖动而减小
    TEST_CHECK_NEAR(cam.center().u, before.u - 100.0 / scale, 1e-4);
    TEST_CHECK_NEAR(cam.center().v, before.v - 50.0 / scale, 1e-4);

    // 内容跟随鼠标：同一 UV 点的屏幕位置应平移 (100, -50)
    const Vec2 screenAfter = cam.worldToScreen(world, vpW, vpH);
    TEST_CHECK_NEAR(screenAfter.u, screenBefore.u + 100.0f, 1e-3);
    TEST_CHECK_NEAR(screenAfter.v, screenBefore.v - 50.0f, 1e-3);
}

static void testFrameRect()
{
    muftest::beginSection("frame rect");
    ViewCamera2D cam;
    const float vpW = 1000.0f;
    const float vpH = 700.0f;
    const float margin = 40.0f;

    Rect2 r;
    r.min = {0.0f, 0.0f};
    r.max = {1.0f, 1.0f};
    cam.frameRect(r, vpW, vpH, margin);

    TEST_CHECK_NEAR(cam.center().u, 0.5, 1e-6);
    TEST_CHECK_NEAR(cam.center().v, 0.5, 1e-6);

    // 竖直方向是限制边：高度 (700 - 80) = 620 px 对应 1 单位
    TEST_CHECK_NEAR(cam.pixelsPerUnit(), 620.0, 1e-3);

    const Vec2 topLeft = cam.worldToScreen({0.0f, 1.0f}, vpW, vpH);
    const Vec2 bottomRight = cam.worldToScreen({1.0f, 0.0f}, vpW, vpH);
    TEST_CHECK(topLeft.v >= margin - 1e-3f);
    TEST_CHECK(bottomRight.v <= vpH - margin + 1e-3f);
    TEST_CHECK(topLeft.u >= margin - 1e-3f);
    TEST_CHECK(bottomRight.u <= vpW - margin + 1e-3f);

    // 非正方形包围盒：水平方向成为限制边
    Rect2 wide;
    wide.min = {0.0f, 0.0f};
    wide.max = {2.0f, 0.5f};
    cam.frameRect(wide, vpW, vpH, margin);
    TEST_CHECK_NEAR(cam.center().u, 1.0, 1e-6);
    TEST_CHECK_NEAR(cam.center().v, 0.25, 1e-6);
    TEST_CHECK_NEAR(cam.pixelsPerUnit(), 920.0 / 2.0, 1e-3);

    // 空包围盒 / 非法视口 → 重置
    Rect2 empty;
    cam.frameRect(empty, vpW, vpH, margin);
    TEST_CHECK_NEAR(cam.center().u, 0.5, 1e-6);
    TEST_CHECK_NEAR(cam.pixelsPerUnit(), 480.0, 1e-3);

    cam.frameRect(r, 0.0f, 0.0f, margin);
    TEST_CHECK_NEAR(cam.center().u, 0.5, 1e-6);
}

int runCameraTests()
{
    testRoundTrip();
    testZoomAnchor();
    testPan();
    testFrameRect();
    return muftest::failureCount();
}
