#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

// From StrandHair (see NOTICE.txt).
namespace DynamicHairPhysics::Strands
{
	struct Vec2
	{
		float x{ 0 }, y{ 0 };
	};

	struct Vec3
	{
		float x{ 0 }, y{ 0 }, z{ 0 };

		constexpr Vec3 operator+(const Vec3& b) const { return { x + b.x, y + b.y, z + b.z }; }
		constexpr Vec3 operator-(const Vec3& b) const { return { x - b.x, y - b.y, z - b.z }; }
		constexpr Vec3 operator-() const { return { -x, -y, -z }; }
		constexpr Vec3 operator*(float s) const { return { x * s, y * s, z * s }; }
		constexpr Vec3 operator/(float s) const { return *this * (1.0f / s); }
		constexpr Vec3& operator+=(const Vec3& b) { return *this = *this + b; }
		constexpr Vec3& operator-=(const Vec3& b) { return *this = *this - b; }
		constexpr bool  operator==(const Vec3&) const = default;
	};

	[[nodiscard]] constexpr float Dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
	[[nodiscard]] constexpr Vec3  Cross(const Vec3& a, const Vec3& b)
	{
		return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
	}
	[[nodiscard]] inline float Length(const Vec3& v) { return std::sqrt(Dot(v, v)); }
	[[nodiscard]] inline Vec3  Normalize(const Vec3& v)
	{
		const float length = Length(v);
		return length > 1e-12f ? v / length : Vec3{};
	}
	[[nodiscard]] constexpr Vec3 Lerp(const Vec3& a, const Vec3& b, float t) { return a + (b - a) * t; }
	[[nodiscard]] constexpr Vec3 Min(const Vec3& a, const Vec3& b)
	{
		return { (std::min)(a.x, b.x), (std::min)(a.y, b.y), (std::min)(a.z, b.z) };
	}
	[[nodiscard]] constexpr Vec3 Max(const Vec3& a, const Vec3& b)
	{
		return { (std::max)(a.x, b.x), (std::max)(a.y, b.y), (std::max)(a.z, b.z) };
	}

	struct Vec4
	{
		float x{ 0 }, y{ 0 }, z{ 0 }, w{ 0 };
	};

	struct Quat
	{
		float x{ 0 }, y{ 0 }, z{ 0 }, w{ 1 };

		[[nodiscard]] static Quat AxisAngle(const Vec3& a_axis, float a_radians)
		{
			const Vec3  axis = Normalize(a_axis);
			const float s = std::sin(a_radians * 0.5f);
			return { axis.x * s, axis.y * s, axis.z * s, std::cos(a_radians * 0.5f) };
		}
		constexpr Quat operator*(const Quat& b) const
		{
			return { w * b.x + x * b.w + y * b.z - z * b.y,
				w * b.y + y * b.w + z * b.x - x * b.z,
				w * b.z + z * b.w + x * b.y - y * b.x,
				w * b.w - x * b.x - y * b.y - z * b.z };
		}
		[[nodiscard]] constexpr Quat Conjugate() const { return { -x, -y, -z, w }; }
		[[nodiscard]] constexpr Vec3 Rotate(const Vec3& v) const
		{
			const Vec3 q{ x, y, z };
			const Vec3 t = Cross(q, v) * 2.0f;
			return v + t * w + Cross(q, t);
		}
	};

	[[nodiscard]] inline Quat Nlerp(const Quat& a, const Quat& b, float t)
	{
		const float sign = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0 ? -1.0f : 1.0f;
		Quat        q{ a.x + (b.x * sign - a.x) * t, a.y + (b.y * sign - a.y) * t, a.z + (b.z * sign - a.z) * t, a.w + (b.w * sign - a.w) * t };
		const float inverse = 1.0f / std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
		return { q.x * inverse, q.y * inverse, q.z * inverse, q.w * inverse };
	}

	// A rotation, then a uniform scale, then a move.
	struct Pose
	{
		Quat  rotation;
		Vec3  position;
		float scale{ 1 };

		[[nodiscard]] Vec3 Apply(const Vec3& v) const { return rotation.Rotate(v * scale) + position; }
		[[nodiscard]] Vec3 ApplyInverse(const Vec3& v) const { return rotation.Conjugate().Rotate(v - position) / scale; }
	};

	// Row vectors, as in the TressFX shaders: v' = v * M, with the translation in the last row.
	struct Mat4
	{
		float m[4][4]{ { 1, 0, 0, 0 }, { 0, 1, 0, 0 }, { 0, 0, 1, 0 }, { 0, 0, 0, 1 } };

		[[nodiscard]] static Mat4 From(const Pose& a_pose)
		{
			Mat4       out;
			const Vec3 axes[3]{ a_pose.rotation.Rotate({ a_pose.scale, 0, 0 }), a_pose.rotation.Rotate({ 0, a_pose.scale, 0 }), a_pose.rotation.Rotate({ 0, 0, a_pose.scale }) };
			for (int r = 0; r < 3; ++r) {
				out.m[r][0] = axes[r].x;
				out.m[r][1] = axes[r].y;
				out.m[r][2] = axes[r].z;
			}
			out.m[3][0] = a_pose.position.x;
			out.m[3][1] = a_pose.position.y;
			out.m[3][2] = a_pose.position.z;
			return out;
		}
		Mat4 operator*(const Mat4& b) const
		{
			Mat4 out;
			for (int r = 0; r < 4; ++r) {
				for (int c = 0; c < 4; ++c) {
					out.m[r][c] = m[r][0] * b.m[0][c] + m[r][1] * b.m[1][c] + m[r][2] * b.m[2][c] + m[r][3] * b.m[3][c];
				}
			}
			return out;
		}
		[[nodiscard]] Vec3 Apply(const Vec3& v) const
		{
			return { v.x * m[0][0] + v.y * m[1][0] + v.z * m[2][0] + m[3][0],
				v.x * m[0][1] + v.y * m[1][1] + v.z * m[2][1] + m[3][1],
				v.x * m[0][2] + v.y * m[1][2] + v.z * m[2][2] + m[3][2] };
		}
		// Of a transform without projection. Any 3x3 part that can be inverted.
		[[nodiscard]] Mat4 AffineInverse() const
		{
			const Vec3  a{ m[0][0], m[0][1], m[0][2] }, b{ m[1][0], m[1][1], m[1][2] }, c{ m[2][0], m[2][1], m[2][2] };
			const Vec3  bc = Cross(b, c), ca = Cross(c, a), ab = Cross(a, b);
			const float inverse = 1.0f / Dot(a, bc);
			Mat4        out;
			const Vec3  columns[3]{ bc * inverse, ca * inverse, ab * inverse };
			for (int i = 0; i < 3; ++i) {
				out.m[0][i] = columns[i].x;
				out.m[1][i] = columns[i].y;
				out.m[2][i] = columns[i].z;
			}
			const Vec3 t{ m[3][0], m[3][1], m[3][2] };
			out.m[3][0] = -Dot(t, columns[0]);
			out.m[3][1] = -Dot(t, columns[1]);
			out.m[3][2] = -Dot(t, columns[2]);
			return out;
		}
	};

	// Small, seedable and the same on every machine, so a hair looks the same everywhere.
	class Random
	{
	public:
		explicit Random(std::uint32_t a_seed) : state_(a_seed * 747796405u + 2891336453u) {}
		std::uint32_t Next()
		{
			const std::uint32_t old = state_;
			state_ = old * 747796405u + 2891336453u;
			const std::uint32_t word = ((old >> ((old >> 28u) + 4u)) ^ old) * 277803737u;
			return (word >> 22u) ^ word;
		}
		float Unit() { return static_cast<float>(Next() >> 8) * (1.0f / 16777216.0f); }

	private:
		std::uint32_t state_;
	};
}
