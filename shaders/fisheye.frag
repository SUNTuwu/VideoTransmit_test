#version 450
#extension GL_GOOGLE_include_directive : require

layout(location = 0) in vec2 uv;
layout(location = 0) out vec4 color;
layout(set = 0, binding = 0) uniform sampler2D source_image;

// Exactly 128 bytes: Vulkan 1.0's guaranteed minimum push-constant size.
layout(push_constant) uniform Params {
    vec4 rotation_row0;
    vec4 rotation_row1;
    vec4 rotation_row2;
    vec4 intrinsics; // fx, fy, cx, cy (full-image pixel coordinates)
    vec4 distortion; // OpenCV fisheye k1, k2, k3, k4
    vec4 roi; // x, y, actual width, actual height
    vec4 output_params; // tan(horizontal_fov/2), or -1 raw; output_height/width, theta_max, valid_radius
    // z is a numerically encoded integer: bit 0 sRGB, bits 1..2 HUD mode.
    vec4 texture_params; // allocation width, allocation height, flags, display gain
} p;

#include "overlay.glsl"

vec3 outputEncoding(vec3 value) {
    if ((uint(p.texture_params.z) & 1u) != 0u) {
        bvec3 low = lessThanEqual(value, vec3(0.04045));
        return mix(pow((value + 0.055) / 1.055, vec3(2.4)), value / 12.92, low);
    }
    return value;
}

void main() {
    if (p.output_params.x < 0.0) {
        // Fit the complete source image in the window, preserving its aspect.
        // This branch deliberately precedes the overlay and all lens/pose math.
        float sourceAspect = p.roi.w / p.roi.z;
        float outputAspect = p.output_params.y;
        vec2 fit = vec2(min(1.0, outputAspect / sourceAspect),
                        min(1.0, sourceAspect / outputAspect));
        vec2 sourceUv = (uv - vec2(0.5)) / fit + vec2(0.5);
        if (any(lessThan(sourceUv, vec2(0.0))) ||
            any(greaterThan(sourceUv, vec2(1.0)))) {
            color = vec4(0.0, 0.0, 0.0, 1.0);
            return;
        }
        // Clamp to actual texel centers, even if a prior ROI upload allocated
        // a larger texture whose unused padding has never been initialized.
        vec2 pixel = clamp(sourceUv * p.roi.zw - vec2(0.5),
                           vec2(0.0), p.roi.zw - vec2(1.0));
        color = texture(source_image, (pixel + vec2(0.5)) / p.texture_params.xy);
        color.rgb = outputEncoding(clamp(color.rgb * p.texture_params.w, 0.0, 1.0));
        color.a = 1.0;
        return;
    }
    if (drawOverlay(color)) {
        color.rgb = outputEncoding(color.rgb);
        return;
    }
    vec2 xy = (uv * 2.0 - 1.0) * p.output_params.x;
    xy.y *= p.output_params.y;
    vec3 ray = vec3(xy, 1.0);
    vec3 source_ray = vec3(dot(p.rotation_row0.xyz, ray),
                           dot(p.rotation_row1.xyz, ray),
                           dot(p.rotation_row2.xyz, ray));
    float radial = length(source_ray.xy);
    // atan(y,x) preserves rays behind z=0 for a lens wider than 180 degrees.
    float theta = atan(radial, source_ray.z);
    if (theta > p.output_params.z) {
        color = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }
    float t2 = theta * theta;
    float distorted_theta = theta * (1.0 + t2 * (p.distortion.x + t2 *
        (p.distortion.y + t2 * (p.distortion.z + t2 * p.distortion.w))));
    vec2 projected = source_ray.xy * (distorted_theta / max(radial, 1e-8));
    if (p.output_params.w > 0.0 &&
        length(projected * p.intrinsics.xy) > p.output_params.w) {
        color = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }
    vec2 pixel = projected * p.intrinsics.xy + p.intrinsics.zw - p.roi.xy;
    // Never sample uninitialized texture padding or a discarded source region.
    if (any(lessThan(pixel, vec2(0.0))) ||
        any(greaterThan(pixel, p.roi.zw - vec2(1.0)))) {
        color = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }
    color = texture(source_image, (pixel + vec2(0.5)) / p.texture_params.xy);
    color.rgb = clamp(color.rgb * p.texture_params.w, 0.0, 1.0);
    // Input bytes are sRGB-like camera RGB. UNORM swapchain is preferred; if the
    // platform only offers sRGB, undo its automatic output encoding correctly.
    color.rgb = outputEncoding(color.rgb);
    color.a = 1.0;
}
