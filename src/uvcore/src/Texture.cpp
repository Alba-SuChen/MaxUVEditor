#include "muv/Texture.h"

#include <algorithm>

namespace muv {

TextureImage makeCheckerTexture(int size, int cells)
{
    TextureImage img;
    if (size <= 0) {
        return img;
    }
    cells = std::max(1, cells);
    img.width = size;
    img.height = size;
    img.rgba.resize(static_cast<std::size_t>(size) * static_cast<std::size_t>(size) * 4);

    // 中性明暗双色，接近 3ds Max 默认棋盘格材质的观感。
    const std::uint8_t light[3] = {208, 213, 222};
    const std::uint8_t dark[3] = {70, 78, 92};

    for (int y = 0; y < size; ++y) {
        const int cy = (y * cells) / size;
        for (int x = 0; x < size; ++x) {
            const int cx = (x * cells) / size;
            const bool even = ((cx + cy) & 1) == 0;
            const std::uint8_t* c = even ? light : dark;
            std::uint8_t* p = &img.rgba[(static_cast<std::size_t>(y) * static_cast<std::size_t>(size)
                                         + static_cast<std::size_t>(x)) * 4];
            p[0] = c[0];
            p[1] = c[1];
            p[2] = c[2];
            p[3] = 255;
        }
    }
    return img;
}

} // namespace muv
