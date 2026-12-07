#pragma once

#include "MathTypes.h"

namespace DynamicHairPhysics::Math
{
	[[nodiscard]] inline Vec3 FromNi(const RE::NiPoint3& a_p) noexcept
	{
		return { a_p.x, a_p.y, a_p.z };
	}

	[[nodiscard]] inline RE::NiPoint3 ToNi(const Vec3& a_v) noexcept
	{
		return { a_v.x, a_v.y, a_v.z };
	}

	[[nodiscard]] inline Mat3 FromNi(const RE::NiMatrix3& a_m) noexcept
	{
		Mat3 out;
		for (int r = 0; r < 3; ++r) {
			for (int c = 0; c < 3; ++c) {
				out.m[r][c] = a_m.entry[r][c];
			}
		}
		return out;
	}

	[[nodiscard]] inline RE::NiMatrix3 ToNi(const Mat3& a_m) noexcept
	{
		RE::NiMatrix3 out;
		for (int r = 0; r < 3; ++r) {
			for (int c = 0; c < 3; ++c) {
				out.entry[r][c] = a_m.m[r][c];
			}
		}
		return out;
	}

	[[nodiscard]] inline Transform FromNi(const RE::NiTransform& a_t) noexcept
	{
		Transform out;
		out.rot = FromNi(a_t.rotate);
		out.pos = FromNi(a_t.translate);
		out.scale = a_t.scale;
		return out;
	}

	[[nodiscard]] inline RE::NiTransform ToNi(const Transform& a_t) noexcept
	{
		RE::NiTransform out;
		out.rotate = ToNi(a_t.rot);
		out.translate = ToNi(a_t.pos);
		out.scale = a_t.scale;
		return out;
	}
}
