#pragma once

namespace imu_demo {

// Memory byte order. The fourth byte is ignored; displayed images are opaque.
// RGB32 from Windows Media Foundation is B,G,R,X in little-endian memory.
enum class PixelFormat { Rgba8, Bgra8 };

} // namespace imu_demo
