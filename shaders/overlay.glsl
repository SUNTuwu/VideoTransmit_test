// Text overlay for the existing fisheye fragment shader. Requires its p and uv.
// No textures, extra draw calls, CPU rasterization, or 64-bit shader features.
// p.rotation_row0.w: camera delay in ms; a negative value hides the overlay.
// p.rotation_row1.w: prediction in ms. p.rotation_row2.w: gain (-1 unavailable).
// p.texture_params.w: display RGB multiplier (not a physical exposure value).
// p.texture_params.z: integer flags; bits 1..2 select the compensation label.
#ifndef IMU_FISHEYE_OVERLAY_GLSL
#define IMU_FISHEYE_OVERLAY_GLSL

const uint hudBright[7] = uint[](66u, 82u, 73u, 71u, 72u, 84u, 32u);
const uint hudGain[7] = uint[](32u, 32u, 71u, 65u, 73u, 78u, 32u);
const uint hudDelay[8] = uint[](67u, 65u, 77u, 32u, 65u, 71u, 69u, 32u); // CAM AGE
const uint hudPrediction[9] = uint[](77u, 83u, 32u, 32u, 80u, 82u, 69u, 68u, 32u);
const uint hudCameraKeys[34] = uint[](85u, 80u, 47u, 68u, 78u, 58u, 66u, 82u, 73u, 71u, 72u, 84u, 32u, 32u, 76u, 69u, 70u, 84u, 47u, 82u, 73u, 71u, 72u, 84u, 58u, 68u, 69u, 76u, 65u, 89u, 32u, 53u, 77u, 83u);
const uint hudPredictKeys[35] = uint[](83u, 72u, 73u, 70u, 84u, 43u, 76u, 69u, 70u, 84u, 47u, 82u, 73u, 71u, 72u, 84u, 58u, 80u, 82u, 69u, 68u, 32u, 53u, 77u, 83u, 32u, 32u, 43u, 47u, 45u, 58u, 71u, 65u, 73u, 78u);
const uint hudVelocityMode[15] = uint[](77u, 79u, 68u, 69u, 32u, 49u, 32u, 86u, 69u, 76u, 79u, 67u, 73u, 84u, 89u); // MODE 1 VELOCITY
const uint hudAttitudeMode[15] = uint[](77u, 79u, 68u, 69u, 32u, 50u, 32u, 65u, 84u, 84u, 73u, 84u, 85u, 68u, 69u); // MODE 2 ATTITUDE
const uint hudModeKeys[21] = uint[](49u, 58u, 86u, 69u, 76u, 79u, 67u, 73u, 84u, 89u, 32u, 50u, 58u, 65u, 84u, 84u, 73u, 84u, 85u, 68u, 69u); // 1:VELOCITY 2:ATTITUDE

// Two 32-bit words hold seven rows of five bits, avoiding shaderInt64.
uint hudGlyphRow(uint character, int row) {
    uvec2 bits = uvec2(0u);
    switch (character) {
    case 48u: bits = uvec2(0xace2eu, 0x3a39u); break; // 0
    case 49u: bits = uvec2(0x21184u, 0x3884u); break; // 1
    case 50u: bits = uvec2(0x1062eu, 0x7d04u); break; // 2
    case 51u: bits = uvec2(0x7043eu, 0x7821u); break; // 3
    case 52u: bits = uvec2(0x928c2u, 0x85fu); break; // 4
    case 53u: bits = uvec2(0xf421fu, 0x7821u); break; // 5
    case 54u: bits = uvec2(0xf420eu, 0x3a31u); break; // 6
    case 55u: bits = uvec2(0x2083fu, 0x2108u); break; // 7
    case 56u: bits = uvec2(0x7462eu, 0x3a31u); break; // 8
    case 57u: bits = uvec2(0x7c62eu, 0x3821u); break; // 9
    case 65u: bits = uvec2(0xfc62eu, 0x4631u); break; // A
    case 66u: bits = uvec2(0xf463eu, 0x7a31u); break; // B
    case 67u: bits = uvec2(0x8420fu, 0x3e10u); break; // C
    case 68u: bits = uvec2(0x8c63eu, 0x7a31u); break; // D
    case 69u: bits = uvec2(0xf421fu, 0x7e10u); break; // E
    case 70u: bits = uvec2(0xf421fu, 0x4210u); break; // F
    case 71u: bits = uvec2(0xbc22eu, 0x3e31u); break; // G
    case 72u: bits = uvec2(0xfc631u, 0x4631u); break; // H
    case 73u: bits = uvec2(0x2108eu, 0x3884u); break; // I
    case 74u: bits = uvec2(0x10847u, 0x3252u); break; // J
    case 75u: bits = uvec2(0xc5251u, 0x4654u); break; // K
    case 76u: bits = uvec2(0x84210u, 0x7e10u); break; // L
    case 77u: bits = uvec2(0xad771u, 0x4631u); break; // M
    case 78u: bits = uvec2(0x9d731u, 0x4631u); break; // N
    case 79u: bits = uvec2(0x8c62eu, 0x3a31u); break; // O
    case 80u: bits = uvec2(0xf463eu, 0x4210u); break; // P
    case 81u: bits = uvec2(0x8c62eu, 0x3655u); break; // Q
    case 82u: bits = uvec2(0xf463eu, 0x4654u); break; // R
    case 83u: bits = uvec2(0x7420fu, 0x7821u); break; // S
    case 84u: bits = uvec2(0x2109fu, 0x1084u); break; // T
    case 85u: bits = uvec2(0x8c631u, 0x3a31u); break; // U
    case 86u: bits = uvec2(0x8c631u, 0x1151u); break; // V
    case 87u: bits = uvec2(0xac631u, 0x2ab5u); break; // W
    case 88u: bits = uvec2(0x22a31u, 0x462au); break; // X
    case 89u: bits = uvec2(0x22a31u, 0x1084u); break; // Y
    case 90u: bits = uvec2(0x2083fu, 0x7e08u); break; // Z
    case 46u: bits = uvec2(0x0u, 0x18c0u); break; // .
    case 58u: bits = uvec2(0x18c0u, 0xc6u); break; // :
    case 47u: bits = uvec2(0x20841u, 0x4108u); break; // /
    case 43u: bits = uvec2(0xf9080u, 0x84u); break; // +
    case 45u: bits = uvec2(0xf8000u, 0x0u); break; // -
    default: break;
    }
    return row < 4 ? (bits.x >> uint(row * 5)) & 31u
                   : (bits.y >> uint((row - 4) * 5)) & 31u;
}

// Four right-aligned decimal digits, clamped to the display field.
uint hudInteger(int number, int position) {
    number = clamp(number, 0, 9999);
    int divisor = position == 0 ? 1000 : position == 1 ? 100
                  : position == 2 ? 10 : 1;
    if (position < 3 && number < divisor) return 32u;
    return 48u + uint((number / divisor) % 10);
}

uint hudCharacter(int line, int column) {
    if (line == 0) {
        if (column < 7) return hudBright[column];
        // The fixed five-character field is " 1.00" through "16.00".
        int hundredths = int(floor(clamp(p.texture_params.w, 0.25, 16.0) * 100.0 + 0.5));
        if (column == 7) return hundredths >= 1000 ? 48u + uint(hundredths / 1000) : 32u;
        if (column == 8) return 48u + uint((hundredths / 100) % 10);
        if (column == 9) return 46u;
        if (column == 10) return 48u + uint((hundredths / 10) % 10);
        if (column == 11) return 48u + uint(hundredths % 10);
        if (column == 12) return 88u; // X
        if (column >= 13 && column < 20) return hudGain[column - 13];
        if (column >= 20 && column < 24) {
            if (p.rotation_row2.w < 0.0) {
                if (column == 21) return 78u; // N/A
                if (column == 22) return 47u;
                if (column == 23) return 65u;
                return 32u;
            }
            return hudInteger(int(floor(p.rotation_row2.w + 0.5)), column - 20);
        }
    } else if (line == 1) {
        if (column < 8) return hudDelay[column];
        if (column < 12) return hudInteger(int(floor(p.rotation_row0.w + 0.5)), column - 8);
        if (column < 21) return hudPrediction[column - 12];
        if (column < 25) return hudInteger(int(floor(p.rotation_row1.w + 0.5)), column - 21);
        if (column == 25) return 77u; // MS
        if (column == 26) return 83u;
    } else if (line == 2 && column < 34) {
        return hudCameraKeys[column];
    } else if (line == 3 && column < 35) {
        return hudPredictKeys[column];
    } else if (line == 4 && column < 15) {
        uint mode = (uint(p.texture_params.z) >> 1u) & 3u;
        return mode == 1u ? hudVelocityMode[column] : hudAttitudeMode[column];
    } else if (line == 5 && column < 21) {
        return hudModeKeys[column];
    }
    return 32u;
}

// Returns sRGB-like RGB, before the parent shader's swapchain encoding correction.
bool drawOverlay(out vec4 result) {
    if (p.rotation_row0.w < 0.0) return false;
    // Fullscreen triangle UV is linear in pixel coordinates, including at edges.
    float viewportWidth = gl_FragCoord.x / max(uv.x, 0.000001);
    int scale = viewportWidth >= 1000.0 ? 3 : 2;
    ivec2 local = ivec2(gl_FragCoord.xy) - ivec2(12);
    ivec2 size = ivec2(35 * 6 + 8, 6 * 8 + 8) * scale;
    if (any(lessThan(local, ivec2(0))) || any(greaterThanEqual(local, size))) return false;

    result = vec4(0.018, 0.025, 0.036, 1.0);
    ivec2 grid = local / scale - ivec2(4);
    if (any(lessThan(grid, ivec2(0))) || grid.x >= 35 * 6 || grid.y >= 6 * 8)
        return true;
    int column = grid.x / 6;
    int line = grid.y / 8;
    int x = grid.x % 6;
    int y = grid.y % 8;
    if (x < 5 && y < 7) {
        uint row = hudGlyphRow(hudCharacter(line, column), y);
        if ((row & (1u << uint(4 - x))) != 0u)
            result = vec4(line < 2 || line == 4 ? vec3(0.90, 0.96, 1.0) : vec3(0.73, 0.81, 0.87), 1.0);
    }
    return true;
}

#endif

