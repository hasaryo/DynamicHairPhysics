#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace DynamicHairPhysics::Math
{
	struct Vec3
	{
		float x{ 0.0f };
		float y{ 0.0f };
		float z{ 0.0f };

		constexpr Vec3() noexcept = default;
		constexpr Vec3(float a_x, float a_y, float a_z) noexcept :
			x(a_x), y(a_y), z(a_z)
		{}

		[[nodiscard]] constexpr Vec3 operator+(const Vec3& a_rhs) const noexcept
		{
			return { x + a_rhs.x, y + a_rhs.y, z + a_rhs.z };
		}

		[[nodiscard]] constexpr Vec3 operator-(const Vec3& a_rhs) const noexcept
		{
			return { x - a_rhs.x, y - a_rhs.y, z - a_rhs.z };
		}

		[[nodiscard]] constexpr Vec3 operator-() const noexcept
		{
			return { -x, -y, -z };
		}

		[[nodiscard]] constexpr Vec3 operator*(float a_s) const noexcept
		{
			return { x * a_s, y * a_s, z * a_s };
		}

		[[nodiscard]] constexpr Vec3 operator/(float a_s) const noexcept
		{
			const float inv = 1.0f / a_s;
			return { x * inv, y * inv, z * inv };
		}

		constexpr Vec3& operator+=(const Vec3& a_rhs) noexcept
		{
			x += a_rhs.x;
			y += a_rhs.y;
			z += a_rhs.z;
			return *this;
		}

		constexpr Vec3& operator-=(const Vec3& a_rhs) noexcept
		{
			x -= a_rhs.x;
			y -= a_rhs.y;
			z -= a_rhs.z;
			return *this;
		}

		constexpr Vec3& operator*=(float a_s) noexcept
		{
			x *= a_s;
			y *= a_s;
			z *= a_s;
			return *this;
		}

		[[nodiscard]] constexpr float Dot(const Vec3& a_rhs) const noexcept
		{
			return x * a_rhs.x + y * a_rhs.y + z * a_rhs.z;
		}

		[[nodiscard]] constexpr Vec3 Cross(const Vec3& a_rhs) const noexcept
		{
			return {
				y * a_rhs.z - z * a_rhs.y,
				z * a_rhs.x - x * a_rhs.z,
				x * a_rhs.y - y * a_rhs.x
			};
		}

		[[nodiscard]] constexpr float LengthSq() const noexcept
		{
			return x * x + y * y + z * z;
		}

		[[nodiscard]] float Length() const noexcept
		{
			return std::sqrt(LengthSq());
		}

		[[nodiscard]] Vec3 Normalized() const noexcept
		{
			const float lenSq = LengthSq();
			if (lenSq <= 1e-12f) {
				return { 0.0f, 0.0f, 0.0f };
			}
			return *this * (1.0f / std::sqrt(lenSq));
		}

		[[nodiscard]] bool IsFinite() const noexcept
		{
			return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
		}
	};

	[[nodiscard]] constexpr Vec3 operator*(float a_s, const Vec3& a_v) noexcept
	{
		return a_v * a_s;
	}

	struct Mat3
	{
		float m[3][3]{
			{ 1.0f, 0.0f, 0.0f },
			{ 0.0f, 1.0f, 0.0f },
			{ 0.0f, 0.0f, 1.0f }
		};

		[[nodiscard]] static constexpr Mat3 Identity() noexcept
		{
			return {};
		}

		[[nodiscard]] static constexpr Mat3 Zero() noexcept
		{
			Mat3 out{};
			for (int r = 0; r < 3; ++r) {
				for (int c = 0; c < 3; ++c) {
					out.m[r][c] = 0.0f;
				}
			}
			return out;
		}

		[[nodiscard]] static constexpr Mat3 FromColumns(const Vec3& a_c0, const Vec3& a_c1, const Vec3& a_c2) noexcept
		{
			return { {
				{ a_c0.x, a_c1.x, a_c2.x },
				{ a_c0.y, a_c1.y, a_c2.y },
				{ a_c0.z, a_c1.z, a_c2.z }
			} };
		}

		[[nodiscard]] constexpr Mat3 operator*(float a_s) const noexcept
		{
			Mat3 out{};
			for (int r = 0; r < 3; ++r) {
				for (int c = 0; c < 3; ++c) {
					out.m[r][c] = m[r][c] * a_s;
				}
			}
			return out;
		}

		[[nodiscard]] constexpr Mat3 operator+(const Mat3& a_rhs) const noexcept
		{
			Mat3 out{};
			for (int r = 0; r < 3; ++r) {
				for (int c = 0; c < 3; ++c) {
					out.m[r][c] = m[r][c] + a_rhs.m[r][c];
				}
			}
			return out;
		}

		constexpr Mat3& operator+=(const Mat3& a_rhs) noexcept
		{
			for (int r = 0; r < 3; ++r) {
				for (int c = 0; c < 3; ++c) {
					m[r][c] += a_rhs.m[r][c];
				}
			}
			return *this;
		}

		[[nodiscard]] constexpr float Determinant() const noexcept
		{
			return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
			       m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
			       m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
		}

		[[nodiscard]] bool TryInvert(Mat3& a_outInv, float a_minAbsDet = 0.05f) const noexcept
		{
			const float c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
			const float c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
			const float c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
			const float det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
			if (!std::isfinite(det) || std::abs(det) < a_minAbsDet) {
				return false;
			}
			const float invDet = 1.0f / det;
			a_outInv.m[0][0] = c00 * invDet;
			a_outInv.m[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * invDet;
			a_outInv.m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * invDet;
			a_outInv.m[1][0] = c01 * invDet;
			a_outInv.m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * invDet;
			a_outInv.m[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * invDet;
			a_outInv.m[2][0] = c02 * invDet;
			a_outInv.m[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * invDet;
			a_outInv.m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * invDet;
			return true;
		}

		[[nodiscard]] constexpr Mat3 Transpose() const noexcept
		{
			Mat3 out;
			for (int r = 0; r < 3; ++r) {
				for (int c = 0; c < 3; ++c) {
					out.m[r][c] = m[c][r];
				}
			}
			return out;
		}

		[[nodiscard]] constexpr Vec3 MulVec(const Vec3& a_v) const noexcept
		{
			return {
				m[0][0] * a_v.x + m[0][1] * a_v.y + m[0][2] * a_v.z,
				m[1][0] * a_v.x + m[1][1] * a_v.y + m[1][2] * a_v.z,
				m[2][0] * a_v.x + m[2][1] * a_v.y + m[2][2] * a_v.z
			};
		}

		[[nodiscard]] constexpr Mat3 MulMat(const Mat3& a_rhs) const noexcept
		{
			Mat3 out;
			for (int r = 0; r < 3; ++r) {
				for (int c = 0; c < 3; ++c) {
					out.m[r][c] =
						m[r][0] * a_rhs.m[0][c] +
						m[r][1] * a_rhs.m[1][c] +
						m[r][2] * a_rhs.m[2][c];
				}
			}
			return out;
		}
	};

	struct Transform
	{
		Mat3  rot{};
		Vec3  pos{};
		float scale{ 1.0f };

		[[nodiscard]] constexpr Vec3 ApplyPoint(const Vec3& a_p) const noexcept
		{
			return rot.MulVec(a_p * scale) + pos;
		}

		[[nodiscard]] constexpr Vec3 ApplyVector(const Vec3& a_v) const noexcept
		{
			return rot.MulVec(a_v * scale);
		}

		[[nodiscard]] Transform Inverse() const noexcept
		{
			Transform out;
			const float invScale = (std::abs(scale) > 1e-8f) ? (1.0f / scale) : 1.0f;
			out.scale = invScale;
			out.rot = rot.Transpose();
			out.pos = out.rot.MulVec(-pos) * invScale;
			return out;
		}

		[[nodiscard]] constexpr Transform Compose(const Transform& a_rhs) const noexcept
		{
			Transform out;
			out.scale = scale * a_rhs.scale;
			out.rot = rot.MulMat(a_rhs.rot);
			out.pos = ApplyPoint(a_rhs.pos);
			return out;
		}
	};

	[[nodiscard]] inline Vec3 ClampLength(const Vec3& a_v, float a_maxLen) noexcept
	{
		if (a_maxLen <= 0.0f) {
			return {};
		}
		const float lenSq = a_v.LengthSq();
		if (lenSq <= a_maxLen * a_maxLen) {
			return a_v;
		}
		return a_v * (a_maxLen / std::sqrt(lenSq));
	}

	[[nodiscard]] inline Mat3 MinimalRotation(const Vec3& a_from, const Vec3& a_to) noexcept
	{
		const Vec3 u = a_from.Normalized();
		const Vec3 v = a_to.Normalized();
		if (u.LengthSq() < 1e-10f || v.LengthSq() < 1e-10f) {
			return Mat3::Identity();
		}
		const float c = u.Dot(v);
		if (c > 0.999999f) {
			return Mat3::Identity();
		}
		if (c < -0.999999f) {
			const Vec3 orthoRef = (std::abs(u.x) < 0.8f) ? Vec3{ 1.0f, 0.0f, 0.0f } : Vec3{ 0.0f, 1.0f, 0.0f };
			const Vec3 axis = u.Cross(orthoRef).Normalized();
			Mat3       out{};
			const float xx = axis.x * axis.x, yy = axis.y * axis.y, zz = axis.z * axis.z;
			const float xy = axis.x * axis.y, xz = axis.x * axis.z, yz = axis.y * axis.z;
			out.m[0][0] = 2.0f * xx - 1.0f; out.m[0][1] = 2.0f * xy;        out.m[0][2] = 2.0f * xz;
			out.m[1][0] = 2.0f * xy;        out.m[1][1] = 2.0f * yy - 1.0f; out.m[1][2] = 2.0f * yz;
			out.m[2][0] = 2.0f * xz;        out.m[2][1] = 2.0f * yz;        out.m[2][2] = 2.0f * zz - 1.0f;
			return out;
		}
		const Vec3  k = u.Cross(v);
		const float inv = 1.0f / (1.0f + c);
		const float kx = k.x, ky = k.y, kz = k.z;
		const float kx2 = kx * kx, ky2 = ky * ky, kz2 = kz * kz;
		const float kxy = kx * ky, kxz = kx * kz, kyz = ky * kz;
		Mat3        out{};
		out.m[0][0] = 1.0f - (ky2 + kz2) * inv; out.m[0][1] = -kz + kxy * inv;        out.m[0][2] = ky + kxz * inv;
		out.m[1][0] = kz + kxy * inv;           out.m[1][1] = 1.0f - (kx2 + kz2) * inv; out.m[1][2] = -kx + kyz * inv;
		out.m[2][0] = -ky + kxz * inv;          out.m[2][1] = kx + kyz * inv;           out.m[2][2] = 1.0f - (kx2 + ky2) * inv;
		return out;
	}

	struct AABB
	{
		Vec3 min{
			(std::numeric_limits<float>::max)(),
			(std::numeric_limits<float>::max)(),
			(std::numeric_limits<float>::max)()
		};
		Vec3 max{
			(std::numeric_limits<float>::lowest)(),
			(std::numeric_limits<float>::lowest)(),
			(std::numeric_limits<float>::lowest)()
		};

		void Expand(const Vec3& a_p) noexcept
		{
			min.x = (std::min)(min.x, a_p.x);
			min.y = (std::min)(min.y, a_p.y);
			min.z = (std::min)(min.z, a_p.z);
			max.x = (std::max)(max.x, a_p.x);
			max.y = (std::max)(max.y, a_p.y);
			max.z = (std::max)(max.z, a_p.z);
		}

		void Expand(const AABB& a_other) noexcept
		{
			if (!a_other.IsValid()) {
				return;
			}
			Expand(a_other.min);
			Expand(a_other.max);
		}

		[[nodiscard]] bool IsValid() const noexcept
		{
			return min.x <= max.x && min.y <= max.y && min.z <= max.z;
		}

		[[nodiscard]] Vec3 Centroid() const noexcept
		{
			return (min + max) * 0.5f;
		}

		[[nodiscard]] Vec3 Size() const noexcept
		{
			return max - min;
		}
	};
}
