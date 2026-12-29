#pragma once

#include "HairAnalyzer.h"

#include <cmath>
#include <vector>

// A short haircut: strips that cover the skull and end above the ears, and a fringe over the forehead.
namespace ShortFringeHair
{
	using DynamicHairPhysics::Analysis::HairMeshInput;
	using DynamicHairPhysics::Math::Vec3;

	inline constexpr Vec3 kCenter{ 0.0f, 2.47f, 5.18f };
	inline constexpr Vec3 kRadii{ 6.31f, 7.51f, 6.17f };

	inline void AddStrip(HairMeshInput& a_hair, const std::vector<Vec3>& a_path, Vec3 a_side, float a_width)
	{
		constexpr int kSteps = 8;  // rows per path section
		constexpr int kAcross = 3;
		const auto    first = static_cast<std::uint32_t>(a_hair.headVerts.size());
		std::uint32_t rows = 0;
		for (std::size_t s = 0; s + 1 < a_path.size(); ++s) {
			for (int i = (s == 0) ? 0 : 1; i <= kSteps; ++i, ++rows) {
				const Vec3 p = a_path[s] + (a_path[s + 1] - a_path[s]) * (static_cast<float>(i) / kSteps);
				for (int k = 0; k < kAcross; ++k) {
					a_hair.headVerts.push_back(p + a_side * (a_width * (static_cast<float>(k) / (kAcross - 1) - 0.5f)));
				}
			}
		}
		for (std::uint32_t r = 0; r + 1 < rows; ++r) {
			for (std::uint32_t k = 0; k + 1 < kAcross; ++k) {
				const std::uint32_t a = first + r * kAcross + k;
				a_hair.triIndices.insert(a_hair.triIndices.end(), { a, a + kAcross, a + 1, a + 1, a + kAcross, a + kAcross + 1 });
			}
		}
	}

	// Strips from the crown down, lying on the head: to the hem at the sides and back, to the hairline in front.
	inline void AddScalpCover(HairMeshInput& a_hair, float a_hemZ)
	{
		for (int deg = 0; deg < 360; deg += 15) {
			const float az = static_cast<float>(deg) * 3.14159265f / 180.0f;
			const float bottom = std::asin(((std::cos(az) > -0.1f ? 9.0f : a_hemZ) - kCenter.z) / (kRadii.z * 1.08f));
			std::vector<Vec3> path;
			for (int i = 0; i <= 5; ++i) {
				const float el = 1.45f + (bottom - 1.45f) * static_cast<float>(i) / 5.0f;
				path.push_back({
					kCenter.x + 1.08f * kRadii.x * std::cos(el) * std::sin(az),
					kCenter.y + 1.08f * kRadii.y * std::cos(el) * std::cos(az),
					kCenter.z + 1.08f * kRadii.z * std::sin(el) });
			}
			AddStrip(a_hair, path, { std::cos(az), -std::sin(az), 0.0f }, 2.0f);
		}
	}

	inline HairMeshInput Empty(const char* a_name)
	{
		HairMeshInput hair;
		hair.shapeName = a_name;
		hair.hasHeadEllipsoid = true;
		hair.headCenter = kCenter;
		hair.headRadii = kRadii;
		return hair;
	}

	// First vertex of the fringe goes to a_outFringe.
	inline HairMeshInput Build(std::size_t* a_outFringe = nullptr, float a_tipZ = 3.6f)
	{
		HairMeshInput hair = Empty("ShortFringe");
		AddScalpCover(hair, 2.0f);
		if (a_outFringe) {
			*a_outFringe = hair.headVerts.size();
		}
		for (int i = -4; i <= 4; ++i) {
			const float x = static_cast<float>(i);
			const float back = 0.09f * x * x;  // the forehead curves back to the temples
			AddStrip(hair,
				{ { 0.5f * x, 3.0f, 12.0f }, { 0.9f * x, 8.6f - back, 9.6f }, { x, 10.3f - back, 7.0f }, { x, 10.9f - back, a_tipZ } },
				{ 1.0f, 0.0f, 0.0f },
				1.1f);
		}
		return hair;
	}
}
