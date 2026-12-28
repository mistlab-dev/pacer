//! 数学工具 — no_std 下的 libm 轻封装
//!
//! embedded 目标用 libm；宿主机测试用 std 方法。

#![allow(dead_code)]

#[inline]
pub fn clampf(v: f32, lo: f32, hi: f32) -> f32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

#[inline]
pub fn deg2rad(x: f32) -> f32 {
    x * core::f32::consts::PI / 180.0
}

#[inline]
pub fn rad2deg(x: f32) -> f32 {
    x * 180.0 / core::f32::consts::PI
}

// ---- 三角/开方包装 ----
// embedded: libm；宿主机测试 (cfg(test)): std 方法

#[cfg(test)]
#[inline]
pub fn atan2f(y: f32, x: f32) -> f32 {
    y.atan2(x)
}

#[cfg(test)]
#[inline]
pub fn asinf(x: f32) -> f32 {
    x.asin()
}

#[cfg(test)]
#[inline]
pub fn sqrtf(x: f32) -> f32 {
    x.sqrt()
}

#[cfg(test)]
#[inline]
pub fn fabsf(x: f32) -> f32 {
    x.abs()
}

#[cfg(test)]
#[inline]
pub fn powf(x: f32, y: f32) -> f32 {
    x.powf(y)
}

#[cfg(test)]
#[inline]
pub fn cosf(x: f32) -> f32 {
    x.cos()
}

#[cfg(test)]
#[inline]
pub fn sinf(x: f32) -> f32 {
    x.sin()
}

#[cfg(not(test))]
#[inline]
pub fn atan2f(y: f32, x: f32) -> f32 {
    libm::atan2f(y, x)
}

#[cfg(not(test))]
#[inline]
pub fn asinf(x: f32) -> f32 {
    libm::asinf(x)
}

#[cfg(not(test))]
#[inline]
pub fn sqrtf(x: f32) -> f32 {
    libm::sqrtf(x)
}

#[cfg(not(test))]
#[inline]
pub fn fabsf(x: f32) -> f32 {
    libm::fabsf(x)
}

/// #78：压高公式用（no_std 下 libm::powf；宿主测试用 std 方法）
#[cfg(not(test))]
#[inline]
pub fn powf(x: f32, y: f32) -> f32 {
    libm::powf(x, y)
}

#[cfg(not(test))]
#[inline]
pub fn cosf(x: f32) -> f32 {
    libm::cosf(x)
}

#[cfg(not(test))]
#[inline]
pub fn sinf(x: f32) -> f32 {
    libm::sinf(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clamp() {
        assert_eq!(clampf(1.5, -1.0, 1.0), 1.0);
        assert_eq!(clampf(-1.5, -1.0, 1.0), -1.0);
        assert_eq!(clampf(0.3, -1.0, 1.0), 0.3);
    }

    #[test]
    fn deg_rad_roundtrip() {
        assert!((rad2deg(deg2rad(90.0)) - 90.0).abs() < 1e-4);
    }

    #[test]
    fn trig() {
        assert!((sqrtf(4.0) - 2.0).abs() < 1e-6);
        assert!((atan2f(1.0, 1.0) - core::f32::consts::FRAC_PI_4).abs() < 1e-6);
    }
}
