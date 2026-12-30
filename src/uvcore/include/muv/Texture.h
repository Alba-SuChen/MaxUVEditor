#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace muv {

/// CPU 端 RGBA8 贴图（由 GPU 上传为 GL_TEXTURE_2D）。
struct TextureImage {
    int width = 0;
    int height = 0;
    std::vector<std::uint8_t> rgba; ///< width * height * 4，行序自上而下

    bool empty() const
    {
        return width <= 0 || height <= 0
            || rgba.size() != static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4;
    }

    const std::uint8_t* pixel(int x, int y) const
    {
        return &rgba[(static_cast<std::size_t>(y) * static_cast<std::size_t>(width)
                      + static_cast<std::size_t>(x)) * 4];
    }
};

/// 程序化棋盘格漫反射贴图：size×size（建议 2 的幂），划分 cells×cells 格双色交替。
TextureImage makeCheckerTexture(int size = 256, int cells = 8);

} // namespace muv
