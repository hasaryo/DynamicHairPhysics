#include "DhhCompatCore.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <string>

namespace DynamicSmpHair::DhhCompat::Core
{
	namespace
	{
		// DHH 1.3.4 Settings.cpp ranges
		constexpr float        kMinMaxNPCDistance = 256.0f;
		constexpr float        kMaxMaxNPCDistance = 16384.0f;
		constexpr float        kMinPushMargin = 0.0f;
		constexpr float        kMaxPushMargin = 5.0f;
		constexpr float        kMinRimFeatherHeight = 0.0f;
		constexpr float        kMaxRimFeatherHeight = 10.0f;
		constexpr float        kMinRimSlopeFactor = 0.0f;
		constexpr float        kMaxRimSlopeFactor = 5.0f;
		constexpr std::int32_t kMinHoodHairMode = 0;
		constexpr std::int32_t kMaxHoodHairMode = 2;
		constexpr float        kMinHoodDrapeThresholdZ = -40.0f;
		constexpr float        kMaxHoodDrapeThresholdZ = 0.0f;
		constexpr float        kMinHoodCutBottomOffsetZ = -30.0f;
		constexpr float        kMaxHoodCutBottomOffsetZ = 10.0f;
		constexpr float        kMinHoodCutBackOffset = -20.0f;
		constexpr float        kMaxHoodCutBackOffset = 20.0f;
		constexpr float        kMinHoodCutFarBackOffsetY = -20.0f;
		constexpr float        kMaxHoodCutFarBackOffsetY = 0.0f;

		std::string_view Trim(std::string_view a_sv) noexcept
		{
			constexpr std::string_view kWhitespace = " \t\r\n";
			const auto                 first = a_sv.find_first_not_of(kWhitespace);
			if (first == std::string_view::npos) {
				return {};
			}
			const auto last = a_sv.find_last_not_of(kWhitespace);
			return a_sv.substr(first, last - first + 1);
		}

		std::string ToLowerAscii(std::string_view a_sv)
		{
			std::string out(a_sv);
			for (char& ch : out) {
				ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
			}
			return out;
		}

		bool EqualsIgnoreCase(std::string_view a_lhs, std::string_view a_rhs) noexcept
		{
			if (a_lhs.size() != a_rhs.size()) {
				return false;
			}
			for (std::size_t i = 0; i < a_lhs.size(); ++i) {
				if (std::tolower(static_cast<unsigned char>(a_lhs[i])) != std::tolower(static_cast<unsigned char>(a_rhs[i]))) {
					return false;
				}
			}
			return true;
		}

		std::string_view StripComment(std::string_view a_line) noexcept
		{
			const auto semiPos = a_line.find(';');
			const auto hashPos = a_line.find('#');
			const auto cutPos = (std::min)(semiPos, hashPos);
			return (cutPos == std::string_view::npos) ? a_line : a_line.substr(0, cutPos);
		}

		bool TryParseBool(std::string_view a_val, bool& a_out) noexcept
		{
			if (EqualsIgnoreCase(a_val, "true") || a_val == "1" || EqualsIgnoreCase(a_val, "yes") || EqualsIgnoreCase(a_val, "on")) {
				a_out = true;
				return true;
			}
			if (EqualsIgnoreCase(a_val, "false") || a_val == "0" || EqualsIgnoreCase(a_val, "no") || EqualsIgnoreCase(a_val, "off")) {
				a_out = false;
				return true;
			}
			return false;
		}

		void ParseClampedFloat(std::string_view a_val, float a_min, float a_max, float& a_inOut)
		{
			try {
				std::size_t idx = 0;
				const float parsed = std::stof(std::string(a_val), &idx);
				if (idx == a_val.size() && std::isfinite(parsed)) {
					a_inOut = std::clamp(parsed, a_min, a_max);
				}
			} catch (...) {
			}
		}

		void ParseClampedInt(std::string_view a_val, std::int32_t a_min, std::int32_t a_max, std::int32_t& a_inOut)
		{
			try {
				std::size_t        idx = 0;
				const std::int32_t parsed = std::stoi(std::string(a_val), &idx);
				if (idx == a_val.size()) {
					a_inOut = std::clamp(parsed, a_min, a_max);
				}
			} catch (...) {
			}
		}

		// Calls a_onKey(lowerKey, value) for every key=value line of the [General] section.
		template <class OnKey>
		void ForEachGeneralKey(std::string_view a_text, OnKey&& a_onKey)
		{
			std::string currentSection;
			std::size_t lineNum = 0;
			std::size_t pos = 0;
			while (pos <= a_text.size()) {
				const auto       nl = a_text.find('\n', pos);
				std::string_view line = (nl == std::string_view::npos) ? a_text.substr(pos) : a_text.substr(pos, nl - pos);
				pos = (nl == std::string_view::npos) ? a_text.size() + 1 : nl + 1;
				++lineNum;

				if (lineNum == 1 && line.size() >= 3 &&
				    static_cast<unsigned char>(line[0]) == 0xEF &&
				    static_cast<unsigned char>(line[1]) == 0xBB &&
				    static_cast<unsigned char>(line[2]) == 0xBF) {
					line.remove_prefix(3);
				}

				line = Trim(StripComment(line));
				if (line.empty()) {
					continue;
				}
				if (line.front() == '[' && line.back() == ']') {
					currentSection = ToLowerAscii(Trim(line.substr(1, line.size() - 2)));
					continue;
				}
				if (currentSection != "general") {
					continue;
				}
				const auto eqPos = line.find('=');
				if (eqPos == std::string_view::npos) {
					continue;
				}
				a_onKey(ToLowerAscii(Trim(line.substr(0, eqPos))), Trim(line.substr(eqPos + 1)));
			}
		}

		float SmoothStep01(float a_x) noexcept
		{
			const float t = std::clamp(a_x, 0.0f, 1.0f);
			return t * t * (3.0f - 2.0f * t);
		}

		float Axis(const Vec3& a_v, int a_axis) noexcept
		{
			return a_axis == 0 ? a_v.x : (a_axis == 1 ? a_v.y : a_v.z);
		}

		int LongestAxis(const Aabb& a_box) noexcept
		{
			const float dx = a_box.max.x - a_box.min.x;
			const float dy = a_box.max.y - a_box.min.y;
			const float dz = a_box.max.z - a_box.min.z;
			if (dx >= dy && dx >= dz) {
				return 0;
			}
			return (dy >= dz) ? 1 : 2;
		}

		bool IntersectRayBox(const Aabb& a_box, const Vec3& a_orig, const Vec3& a_invDir, float a_tMax, float& a_outEntry) noexcept
		{
			float tmin = 0.0f;
			float tmax = a_tMax;
			for (int axis = 0; axis < 3; ++axis) {
				const float invD = Axis(a_invDir, axis);
				float       t0 = (Axis(a_box.min, axis) - Axis(a_orig, axis)) * invD;
				float       t1 = (Axis(a_box.max, axis) - Axis(a_orig, axis)) * invD;
				if (invD < 0.0f) {
					std::swap(t0, t1);
				}
				tmin = t0 > tmin ? t0 : tmin;
				tmax = t1 < tmax ? t1 : tmax;
				if (tmax < tmin) {
					return false;
				}
			}
			a_outEntry = tmin;
			return true;
		}

		bool IntersectTriangleDoubleSided(
			const Vec3&     a_orig,
			const Vec3&     a_dir,
			const Triangle& a_tri,
			float           a_tMin,
			float           a_tMax,
			float&          a_outT) noexcept
		{
			constexpr float kDetEps = 1e-8f;
			constexpr float kBaryEps = 1e-5f;

			const Vec3  e1 = a_tri.v1 - a_tri.v0;
			const Vec3  e2 = a_tri.v2 - a_tri.v0;
			const Vec3  pvec = a_dir.Cross(e2);
			const float det = e1.Dot(pvec);
			if (std::abs(det) < kDetEps) {
				return false;
			}
			const float invDet = 1.0f / det;
			const Vec3  tvec = a_orig - a_tri.v0;
			const float u = tvec.Dot(pvec) * invDet;
			if (u < -kBaryEps || u > 1.0f + kBaryEps) {
				return false;
			}
			const Vec3  qvec = tvec.Cross(e1);
			const float v = a_dir.Dot(qvec) * invDet;
			if (v < -kBaryEps || (u + v) > 1.0f + kBaryEps) {
				return false;
			}
			const float t = e2.Dot(qvec) * invDet;
			if (t <= a_tMin || t >= a_tMax) {
				return false;
			}
			a_outT = t;
			return true;
		}

		// DHH's capsule-axis ray: spherical above the skull origin, horizontal below it.
		bool HitsHelmetWithin(const TriangleBVH& a_helmet, const Vec3& a_origin, const Vec3& a_v, float a_extra) noexcept
		{
			const Vec3  rayOrigin{ a_origin.x, a_origin.y, (std::min)(a_origin.z, a_v.z) };
			const Vec3  vec = a_v - rayOrigin;
			const float distV = vec.Length();
			if (distV < kMinRayDist) {
				return false;
			}
			const Vec3 dir = vec / distV;
			float      hitT = 0.0f;
			return a_helmet.IntersectClosest(rayOrigin, dir, kMinHitDist, distV + a_extra, hitT);
		}
	}

	// ---------------------------------------------------------------------------------------------
	// Settings
	// ---------------------------------------------------------------------------------------------
	std::vector<std::string> ParseCommaList(std::string_view a_val)
	{
		std::vector<std::string> tokens;
		std::size_t              start = 0;
		while (start <= a_val.size()) {
			const auto comma = a_val.find(',', start);
			const auto part = (comma == std::string_view::npos) ? a_val.substr(start) : a_val.substr(start, comma - start);
			const auto trimmed = Trim(part);
			if (!trimmed.empty()) {
				tokens.push_back(ToLowerAscii(trimmed));
			}
			if (comma == std::string_view::npos) {
				break;
			}
			start = comma + 1;
		}
		return tokens;
	}

	bool ContainsToken(std::string_view a_haystack, const std::vector<std::string>& a_lowerTokens)
	{
		if (a_haystack.empty() || a_lowerTokens.empty()) {
			return false;
		}
		const std::string lowerHaystack = ToLowerAscii(a_haystack);
		for (const auto& token : a_lowerTokens) {
			if (!token.empty() && lowerHaystack.find(token) != std::string::npos) {
				return true;
			}
		}
		return false;
	}

	bool ContainsCaseInsensitive(std::string_view a_haystack, std::string_view a_needle)
	{
		if (a_needle.empty() || a_haystack.size() < a_needle.size()) {
			return false;
		}
		const auto it = std::search(
			a_haystack.begin(),
			a_haystack.end(),
			a_needle.begin(),
			a_needle.end(),
			[](char a_c1, char a_c2) {
				return std::tolower(static_cast<unsigned char>(a_c1)) == std::tolower(static_cast<unsigned char>(a_c2));
			});
		return it != a_haystack.end();
	}

	void ParseDhhIni(std::string_view a_text, DhhSettings& a_inOut)
	{
		ForEachGeneralKey(a_text, [&](const std::string& a_key, std::string_view a_val) {
			bool b = false;
			if (a_key == "benabled") {
				if (TryParseBool(a_val, b)) {
					a_inOut.enabled = b;
				}
			} else if (a_key == "benablenpcs") {
				if (TryParseBool(a_val, b)) {
					a_inOut.enableNPCs = b;
				}
			} else if (a_key == "bfollowersonly") {
				if (TryParseBool(a_val, b)) {
					a_inOut.followersOnly = b;
				}
			} else if (a_key == "fmaxnpcdistance") {
				ParseClampedFloat(a_val, kMinMaxNPCDistance, kMaxMaxNPCDistance, a_inOut.maxNPCDistance);
			} else if (a_key == "fpushmargin") {
				ParseClampedFloat(a_val, kMinPushMargin, kMaxPushMargin, a_inOut.pushMargin);
			} else if (a_key == "fsmppushmargin") {
				ParseClampedFloat(a_val, kMinPushMargin, kMaxPushMargin, a_inOut.smpPushMargin);
			} else if (a_key == "frimfeatherheight") {
				ParseClampedFloat(a_val, kMinRimFeatherHeight, kMaxRimFeatherHeight, a_inOut.rimFeatherHeight);
			} else if (a_key == "frimslopefactor") {
				ParseClampedFloat(a_val, kMinRimSlopeFactor, kMaxRimSlopeFactor, a_inOut.rimSlopeFactor);
			} else if (a_key == "ihoodhairmode") {
				ParseClampedInt(a_val, kMinHoodHairMode, kMaxHoodHairMode, a_inOut.hoodHairMode);
			} else if (a_key == "fhooddrapethresholdz") {
				ParseClampedFloat(a_val, kMinHoodDrapeThresholdZ, kMaxHoodDrapeThresholdZ, a_inOut.hoodDrapeThresholdZ);
			} else if (a_key == "fhoodcutbottomoffsetz") {
				ParseClampedFloat(a_val, kMinHoodCutBottomOffsetZ, kMaxHoodCutBottomOffsetZ, a_inOut.hoodCutBottomOffsetZ);
			} else if (a_key == "fhoodcutbackoffsety") {
				ParseClampedFloat(a_val, kMinHoodCutBackOffset, kMaxHoodCutBackOffset, a_inOut.hoodCutBackOffsetY);
			} else if (a_key == "fhoodcutbackoffsetz") {
				ParseClampedFloat(a_val, kMinHoodCutBackOffset, kMaxHoodCutBackOffset, a_inOut.hoodCutBackOffsetZ);
			} else if (a_key == "fhoodcutfarbackoffsety") {
				ParseClampedFloat(a_val, kMinHoodCutFarBackOffsetY, kMaxHoodCutFarBackOffsetY, a_inOut.hoodCutFarBackOffsetY);
			} else if (a_key == "sforcehidehair") {
				a_inOut.forceHideTokens = ParseCommaList(a_val);
			} else if (a_key == "sforceshowhair") {
				a_inOut.forceShowTokens = ParseCommaList(a_val);
			} else if (a_key == "swigkeywords") {
				a_inOut.wigKeywordTokens = ParseCommaList(a_val);
			}
		});
	}

	void ParseDhhMcmIni(std::string_view a_text, DhhSettings& a_inOut)
	{
		ForEachGeneralKey(a_text, [&](const std::string& a_key, std::string_view a_val) {
			bool b = false;
			if (a_key == "benabled") {
				if (TryParseBool(a_val, b)) {
					a_inOut.enabled = b;
				}
			} else if (a_key == "benablenpcs") {
				if (TryParseBool(a_val, b)) {
					a_inOut.enableNPCs = b;
				}
			} else if (a_key == "bfollowersonly") {
				if (TryParseBool(a_val, b)) {
					a_inOut.followersOnly = b;
				}
			}
		});
	}

	bool MatchesWigText(std::string_view a_text, const DhhSettings& a_settings)
	{
		if (a_text.empty()) {
			return false;
		}
		if (ContainsCaseInsensitive(a_text, "wig") && !ContainsCaseInsensitive(a_text, "twig")) {
			return true;
		}
		return ContainsToken(a_text, a_settings.wigKeywordTokens);
	}

	bool HasHoodKeyword(std::string_view a_text)
	{
		constexpr std::array<std::string_view, 6> kHoodKeywords{ "hood", "cowl", "robe", "cloak", "shroud", "mantle" };
		if (a_text.empty()) {
			return false;
		}
		for (const auto kw : kHoodKeywords) {
			if (ContainsCaseInsensitive(a_text, kw)) {
				return true;
			}
		}
		return false;
	}

	bool HasHelmetOverrideKeyword(std::string_view a_text)
	{
		constexpr std::array<std::string_view, 7> kHelmetKeywords{ "helmet", "helm", "hat", "cap", "circlet", "crown", "tiara" };
		if (a_text.empty()) {
			return false;
		}
		for (const auto kw : kHelmetKeywords) {
			if (ContainsCaseInsensitive(a_text, kw)) {
				return true;
			}
		}
		return false;
	}

	bool IsPhysicsBoneName(std::string_view a_name)
	{
		if (a_name.empty()) {
			return false;
		}
		if (ContainsCaseInsensitive(a_name, "hdt")) {
			return true;
		}
		constexpr std::array<std::string_view, 10> kBodyBones{
			"Head", "Neck", "Spine", "Clavicle", "Root", "Pelvis", "COM", "Chest", "UpperArm", "Breast"
		};
		for (const auto b : kBodyBones) {
			if (ContainsCaseInsensitive(a_name, b)) {
				return false;
			}
		}
		return true;
	}

	// ---------------------------------------------------------------------------------------------
	// Geometry
	// ---------------------------------------------------------------------------------------------
	void Aabb::Expand(const Vec3& a_p) noexcept
	{
		min.x = (std::min)(min.x, a_p.x);
		min.y = (std::min)(min.y, a_p.y);
		min.z = (std::min)(min.z, a_p.z);
		max.x = (std::max)(max.x, a_p.x);
		max.y = (std::max)(max.y, a_p.y);
		max.z = (std::max)(max.z, a_p.z);
	}

	void Aabb::Expand(const Aabb& a_other) noexcept
	{
		if (!a_other.IsValid()) {
			return;
		}
		Expand(a_other.min);
		Expand(a_other.max);
	}

	bool MakeTriangle(const Vec3& a_p0, const Vec3& a_p1, const Vec3& a_p2, Triangle& a_out) noexcept
	{
		if ((a_p1 - a_p0).Cross(a_p2 - a_p0).LengthSq() < 1e-10f) {
			return false;
		}
		a_out.v0 = a_p0;
		a_out.v1 = a_p1;
		a_out.v2 = a_p2;
		a_out.centroid = (a_p0 + a_p1 + a_p2) * (1.0f / 3.0f);
		a_out.bounds = {};
		a_out.bounds.Expand(a_p0);
		a_out.bounds.Expand(a_p1);
		a_out.bounds.Expand(a_p2);
		return true;
	}

	void TriangleBVH::Build(std::vector<Triangle> a_tris)
	{
		_tris = std::move(a_tris);
		_nodes.clear();
		if (_tris.empty()) {
			return;
		}
		_nodes.reserve(_tris.size() * 2);
		_nodes.emplace_back();
		BuildRecursive(0, 0, static_cast<std::uint32_t>(_tris.size()));
	}

	void TriangleBVH::BuildRecursive(std::uint32_t a_nodeIdx, std::uint32_t a_first, std::uint32_t a_count)
	{
		Aabb nodeBounds;
		Aabb centroidBounds;
		for (std::uint32_t i = a_first; i < a_first + a_count; ++i) {
			nodeBounds.Expand(_tris[i].bounds);
			centroidBounds.Expand(_tris[i].centroid);
		}
		_nodes[a_nodeIdx].bounds = nodeBounds;

		if (a_count <= 4) {
			_nodes[a_nodeIdx].leftFirst = a_first;
			_nodes[a_nodeIdx].triCount = a_count;
			return;
		}

		const int axis = LongestAxis(centroidBounds);
		if (Axis(centroidBounds.max, axis) - Axis(centroidBounds.min, axis) < 1e-6f) {
			_nodes[a_nodeIdx].leftFirst = a_first;
			_nodes[a_nodeIdx].triCount = a_count;
			return;
		}

		const std::uint32_t mid = a_first + (a_count / 2);
		std::nth_element(
			_tris.begin() + a_first,
			_tris.begin() + mid,
			_tris.begin() + a_first + a_count,
			[axis](const Triangle& a_a, const Triangle& a_b) {
				return Axis(a_a.centroid, axis) < Axis(a_b.centroid, axis);
			});

		const auto leftIdx = static_cast<std::uint32_t>(_nodes.size());
		_nodes.emplace_back();
		_nodes.emplace_back();
		_nodes[a_nodeIdx].leftFirst = leftIdx;
		_nodes[a_nodeIdx].triCount = 0;

		BuildRecursive(leftIdx, a_first, mid - a_first);
		BuildRecursive(leftIdx + 1, mid, (a_first + a_count) - mid);
	}

	bool TriangleBVH::IntersectClosest(const Vec3& a_orig, const Vec3& a_dir, float a_tMin, float a_tMax, float& a_outT) const noexcept
	{
		if (_nodes.empty()) {
			return false;
		}
		const Vec3 invDir{
			std::abs(a_dir.x) > 1e-12f ? (1.0f / a_dir.x) : 1e30f,
			std::abs(a_dir.y) > 1e-12f ? (1.0f / a_dir.y) : 1e30f,
			std::abs(a_dir.z) > 1e-12f ? (1.0f / a_dir.z) : 1e30f
		};

		float rootEntry = 0.0f;
		if (!IntersectRayBox(_nodes[0].bounds, a_orig, invDir, a_tMax, rootEntry)) {
			return false;
		}

		std::uint32_t stack[64]{};
		std::uint32_t sp = 0;
		stack[sp++] = 0;

		float closestT = a_tMax;
		bool  hit = false;

		while (sp > 0) {
			const auto& node = _nodes[stack[--sp]];
			if (node.triCount > 0) {
				const std::uint32_t end = node.leftFirst + node.triCount;
				for (std::uint32_t i = node.leftFirst; i < end; ++i) {
					float t = 0.0f;
					if (IntersectTriangleDoubleSided(a_orig, a_dir, _tris[i], a_tMin, closestT, t)) {
						closestT = t;
						hit = true;
					}
				}
				continue;
			}

			const std::uint32_t leftIdx = node.leftFirst;
			const std::uint32_t rightIdx = node.leftFirst + 1;
			float               tLeft = 0.0f;
			float               tRight = 0.0f;
			const bool          hitLeft = IntersectRayBox(_nodes[leftIdx].bounds, a_orig, invDir, closestT, tLeft);
			const bool          hitRight = IntersectRayBox(_nodes[rightIdx].bounds, a_orig, invDir, closestT, tRight);

			if (hitLeft && hitRight) {
				if (tLeft < tRight) {
					if (sp < 64) stack[sp++] = rightIdx;
					if (sp < 64) stack[sp++] = leftIdx;
				} else {
					if (sp < 64) stack[sp++] = leftIdx;
					if (sp < 64) stack[sp++] = rightIdx;
				}
			} else if (hitLeft) {
				if (sp < 64) stack[sp++] = leftIdx;
			} else if (hitRight) {
				if (sp < 64) stack[sp++] = rightIdx;
			}
		}

		if (hit) {
			a_outT = closestT;
		}
		return hit;
	}

	std::size_t AzimuthToBin(float a_dx, float a_dy) noexcept
	{
		constexpr float kTwoPi = 6.28318530717958647692f;
		float           angle = std::atan2(a_dy, a_dx);
		if (angle < 0.0f) {
			angle += kTwoPi;
		}
		const float scaled = angle * (static_cast<float>(RimProfile::kBins) / kTwoPi);
		auto        bin = static_cast<std::size_t>(scaled);
		if (bin >= RimProfile::kBins) {
			bin = RimProfile::kBins - 1;
		}
		return bin;
	}

	RimProfile BuildRimProfile(const TriangleBVH& a_helmet, const Vec3& a_origin, const Aabb& a_helmetAabb)
	{
		RimProfile profile;
		if (a_helmet.Empty() || !a_helmetAabb.IsValid() || a_helmetAabb.min.z >= a_origin.z) {
			return profile;
		}

		constexpr float       kTwoPi = 6.28318530717958647692f;
		constexpr std::size_t kZSteps = 28;
		const float           zMin = a_helmetAabb.min.z;
		const float           zMax = a_origin.z;

		for (std::size_t b = 0; b < RimProfile::kBins; ++b) {
			const float angle = (static_cast<float>(b) + 0.5f) * (kTwoPi / static_cast<float>(RimProfile::kBins));
			const Vec3  dir{ std::cos(angle), std::sin(angle), 0.0f };
			for (std::size_t s = 0; s < kZSteps; ++s) {
				const float frac = static_cast<float>(s) / static_cast<float>(kZSteps - 1);
				const float z = zMin + frac * (zMax - zMin);
				const Vec3  rayOrig{ a_origin.x, a_origin.y, z };
				float       hitT = 0.0f;
				if (a_helmet.IntersectClosest(rayOrig, dir, kMinHitDist, 64.0f, hitT)) {
					profile.rimZ[b] = z;
					profile.rimT[b] = hitT;
					profile.hasRim[b] = true;
					profile.valid = true;
					break;
				}
			}
		}

		if (!profile.valid) {
			return profile;
		}

		auto smoothZ = profile.rimZ;
		auto smoothT = profile.rimT;
		for (std::size_t b = 0; b < RimProfile::kBins; ++b) {
			if (!profile.hasRim[b]) {
				continue;
			}
			const std::size_t prev = (b + RimProfile::kBins - 1) % RimProfile::kBins;
			const std::size_t next = (b + 1) % RimProfile::kBins;
			float             sumZ = profile.rimZ[b] * 2.0f;
			float             sumT = profile.rimT[b] * 2.0f;
			float             weight = 2.0f;
			if (profile.hasRim[prev] && std::abs(profile.rimZ[b] - profile.rimZ[prev]) < 2.5f) {
				sumZ += profile.rimZ[prev];
				sumT += profile.rimT[prev];
				weight += 1.0f;
			}
			if (profile.hasRim[next] && std::abs(profile.rimZ[b] - profile.rimZ[next]) < 2.5f) {
				sumZ += profile.rimZ[next];
				sumT += profile.rimT[next];
				weight += 1.0f;
			}
			smoothZ[b] = sumZ / weight;
			smoothT[b] = sumT / weight;
		}
		profile.rimZ = smoothZ;
		profile.rimT = smoothT;
		return profile;
	}

	Vec3 SkullOriginFromHeadAabb(const Aabb& a_headAabb) noexcept
	{
		return {
			0.5f * (a_headAabb.min.x + a_headAabb.max.x),
			0.5f * (a_headAabb.min.y + a_headAabb.max.y),
			a_headAabb.min.z + 0.55f * (a_headAabb.max.z - a_headAabb.min.z)
		};
	}

	// ---------------------------------------------------------------------------------------------
	// Pins
	// ---------------------------------------------------------------------------------------------
	PinParams MakePinParams(const DhhSettings& a_settings, const Vec3& a_origin, bool a_hoodMode, bool a_isSmpHair) noexcept
	{
		PinParams p;
		p.origin = a_origin;
		p.hoodMode = a_hoodMode;
		p.activeMargin = a_isSmpHair ? a_settings.smpPushMargin : a_settings.pushMargin;
		p.rimFeatherHeight = a_hoodMode ? 0.0f : a_settings.rimFeatherHeight;
		p.cutBottomZ = a_origin.z + a_settings.hoodCutBottomOffsetZ;
		p.cutBackY = a_origin.y + a_settings.hoodCutBackOffsetY;
		p.cutBackZ = a_origin.z + a_settings.hoodCutBackOffsetZ;
		p.cutFarBackY = a_origin.y + a_settings.hoodCutFarBackOffsetY;
		return p;
	}

	bool IsHoodTrimmed(const Vec3& a_head, const PinParams& a_params) noexcept
	{
		return (a_head.z < a_params.cutBottomZ) ||
		       (a_head.y < a_params.cutBackY && a_head.z < a_params.cutBackZ) ||
		       (a_head.y < a_params.cutFarBackY);
	}

	PinResult ComputeHeadgearPins(
		const TriangleBVH&       a_helmet,
		const RimProfile&        a_rim,
		const Aabb&              a_helmetAabb,
		const PinParams&         a_params,
		const std::vector<Vec3>& a_restHead,
		const std::vector<Vec3>& a_fittedHead)
	{
		PinResult         res;
		const std::size_t n = a_fittedHead.size();
		res.pins.assign(n, 0.0f);

		const bool restKnown = (a_restHead.size() == n);

		res.rimMinZ = a_helmetAabb.IsValid() ? a_helmetAabb.min.z : -100.0f;
		if (!a_params.hoodMode && a_rim.valid) {
			float minRim = (std::numeric_limits<float>::max)();
			for (std::size_t b = 0; b < RimProfile::kBins; ++b) {
				if (a_rim.hasRim[b]) {
					minRim = (std::min)(minRim, a_rim.rimZ[b]);
				}
			}
			if (minRim < (std::numeric_limits<float>::max)() * 0.5f) {
				res.rimMinZ = minRim;
			}
		}

		// A vertex DHH pushed sits exactly at (helmet hit - margin) along its ray; allow a little slack so
		// the boundary case still counts as "at the surface".
		const float surfaceSlack = (std::max)(a_params.surfaceSlack, 0.0f);

		float       maxDhhDispSq = 0.0f;
		std::size_t maxDhhDispIdx = n;

		for (std::size_t v = 0; v < n; ++v) {
			const Vec3& f = a_fittedHead[v];
			const Vec3& r = restKnown ? a_restHead[v] : f;
			if (!f.IsFinite() || !r.IsFinite()) {
				continue;
			}

			float pin = 0.0f;

			// 1. Hair at or through the helmet shell (DHH's "inside helmet volume" test). Every vertex DHH pushed
			//    away from the helmet sits exactly at (hit - margin), so it lands here and stays where DHH put it.
			if (!a_helmet.Empty()) {
				if (HitsHelmetWithin(a_helmet, a_params.origin, f, a_params.activeMargin + surfaceSlack) ||
				    (restKnown && HitsHelmetWithin(a_helmet, a_params.origin, r, a_params.activeMargin + surfaceSlack))) {
					pin = 1.0f;
				}
			}

			// 2. Hair DHH only nudged (its rim feathering) follows the push smoothly: big pushes hold, tiny ones
			//    simulate freely around DHH's fitted rest.
			if (restKnown) {
				const float dSq = (f - r).LengthSq();
				if (dSq > kDhhPlacedEpsilon * kDhhPlacedEpsilon) {
					++res.dhhPlacedVerts;
					pin = (std::max)(pin, SmoothStep01(std::sqrt(dSq) / kFullPinDisplacement));
					if (dSq > maxDhhDispSq) {
						maxDhhDispSq = dSq;
						maxDhhDispIdx = v;
					}
				}
			}

			if (pin < 1.0f) {
				if (a_params.hoodMode) {
					// 3a. Hood Mode: what DHH's index-buffer trim hides is locked (it must not drag visible hair),
					//     and the visible hair fades back to free over 2.5 units from the cuts.
					if (IsHoodTrimmed(r, a_params)) {
						pin = 1.0f;
					} else {
						const float dBottom = r.z - a_params.cutBottomZ;
						const float dFarBack = r.y - a_params.cutFarBackY;
						float       minMargin = (std::numeric_limits<float>::max)();
						if (dBottom >= 0.0f) {
							minMargin = (std::min)(minMargin, dBottom);
						}
						if (dFarBack >= 0.0f) {
							minMargin = (std::min)(minMargin, dFarBack);
						}
						if (minMargin < 2.5f) {
							pin = (std::max)(pin, 1.0f - SmoothStep01(minMargin / 2.5f));
						}
					}
				} else if (a_rim.valid && f.z < a_params.origin.z) {
					// 3b. Open helmet: hair just below the rim leaves the helmet gradually.
					const std::size_t bin = AzimuthToBin(f.x - a_params.origin.x, f.y - a_params.origin.y);
					if (a_rim.hasRim[bin] && f.z < a_rim.rimZ[bin]) {
						const float dz = a_rim.rimZ[bin] - f.z;
						if (!restKnown && dz <= a_params.rimFeatherHeight) {
							// Without the pre-fit pose DHH's feather band cannot be told apart; lock it.
							pin = 1.0f;
						} else {
							const float bandH = (std::max)(a_params.rimFeatherHeight, 4.0f);
							pin = (std::max)(pin, 1.0f - SmoothStep01(dz / bandH));
						}
					}
				}
			}

			res.pins[v] = std::clamp(pin, 0.0f, 1.0f);
		}

		// DHH re-applies its whole fit whenever the vertex it pushed furthest (its sentinel) moves, so that one
		// must never be simulated.
		if (maxDhhDispIdx < n) {
			res.pins[maxDhhDispIdx] = 1.0f;
			res.sentinelIndex = static_cast<std::uint32_t>(maxDhhDispIdx);
			res.hasSentinel = true;
		}

		for (const float p : res.pins) {
			if (p >= 0.999f) {
				++res.fullyPinnedVerts;
			}
		}
		return res;
	}

	// ---------------------------------------------------------------------------------------------
	// Hand-off helpers
	// ---------------------------------------------------------------------------------------------
	std::uint64_t HashPositions(const float* a_vec4, std::uint32_t a_vertexCount) noexcept
	{
		std::uint64_t hash = 0xcbf29ce484222325ULL;
		if (!a_vec4) {
			return hash;
		}
		for (std::uint32_t i = 0; i < a_vertexCount; ++i) {
			const float* v = a_vec4 + static_cast<std::size_t>(i) * 4u;
			for (std::size_t c = 0; c < 3; ++c) {
				std::uint32_t bits = 0;
				std::memcpy(&bits, v + c, sizeof(bits));
				hash ^= bits;
				hash *= 0x100000001b3ULL;
			}
		}
		return hash;
	}

	float MaxPositionDelta(const float* a_lhsVec4, const float* a_rhsVec4, std::uint32_t a_vertexCount) noexcept
	{
		if (!a_lhsVec4 || !a_rhsVec4) {
			return (std::numeric_limits<float>::max)();
		}
		float maxSq = 0.0f;
		for (std::uint32_t i = 0; i < a_vertexCount; ++i) {
			const std::size_t o = static_cast<std::size_t>(i) * 4u;
			const float       dx = a_lhsVec4[o + 0] - a_rhsVec4[o + 0];
			const float       dy = a_lhsVec4[o + 1] - a_rhsVec4[o + 1];
			const float       dz = a_lhsVec4[o + 2] - a_rhsVec4[o + 2];
			const float       dSq = dx * dx + dy * dy + dz * dz;
			if (!std::isfinite(dSq)) {
				return (std::numeric_limits<float>::max)();
			}
			maxSq = (std::max)(maxSq, dSq);
		}
		return std::sqrt(maxSq);
	}

	bool IsInwardDeformation(
		const std::vector<Vec3>& a_baseHead,
		const std::vector<Vec3>& a_deformedHead,
		const Vec3&              a_skullOrigin) noexcept
	{
		if (a_baseHead.empty() || a_baseHead.size() != a_deformedHead.size() || !a_skullOrigin.IsFinite()) {
			return false;
		}
		std::size_t     moved = 0;
		std::size_t     inward = 0;
		double          signedRadialSum = 0.0;
		constexpr float kMoveEpsSq = kDhhPlacedEpsilon * kDhhPlacedEpsilon;
		for (std::size_t i = 0; i < a_baseHead.size(); ++i) {
			const Vec3& b = a_baseHead[i];
			const Vec3& d = a_deformedHead[i];
			if (!b.IsFinite() || !d.IsFinite()) {
				return false;
			}
			if ((d - b).LengthSq() <= kMoveEpsSq) {
				continue;
			}
			++moved;
			const Vec3  rayOrig{ a_skullOrigin.x, a_skullOrigin.y, (std::min)(a_skullOrigin.z, b.z) };
			const float rb = (b - rayOrig).Length();
			const float rd = (d - rayOrig).Length();
			const float dr = rd - rb;
			signedRadialSum += static_cast<double>(dr);
			if (dr < -kDhhPlacedEpsilon * 0.25f) {
				++inward;
			}
		}
		if (moved == 0) {
			return false;
		}
		return (inward * 10u >= moved * 7u) &&
		       (signedRadialSum < -static_cast<double>(kDhhPlacedEpsilon) * static_cast<double>(moved));
	}

	PristineResolveAction DecidePristineAfterYield(
		bool a_dhhFitted,
		bool a_everWritten,
		bool a_hasRendered,
		bool a_renderedChangedFromBaseline,
		bool a_updateChangedFromBaseline,
		bool a_updateDiffersFromRendered,
		bool a_updateMatchesOriginal,
		bool a_updateToRenderedIsInward) noexcept
	{
		if (!a_dhhFitted) {
			return (a_updateChangedFromBaseline || !a_everWritten)
			           ? PristineResolveAction::kRecaptureFromUpdate
			           : PristineResolveAction::kStayUntrusted;
		}

		// On setups where the game resets dynamicData to the untouched hair during Update and DHH
		// re-applies its inward fit at render (OnVisible), Update holds the pristine mesh while
		// renderedVec4 holds DHH's fit.
		if (a_hasRendered && a_updateDiffersFromRendered && a_updateToRenderedIsInward) {
			return a_updateMatchesOriginal
			           ? PristineResolveAction::kConfirmExisting
			           : PristineResolveAction::kRecaptureFromUpdate;
		}

		// On setups without a per-frame reset, Update and render both hold DHH's fit once it runs.
		// If DHP never wrote and the post-yield mesh moved away from our initial capture, that capture
		// was the untouched hair DHH fitted from.
		if (!a_everWritten && !a_updateDiffersFromRendered && a_renderedChangedFromBaseline) {
			return PristineResolveAction::kConfirmExisting;
		}

		return PristineResolveAction::kStayUntrusted;
	}

	void SettleTracker::Begin(double a_now) noexcept
	{
		_active = true;
		_hasHash = false;
		_start = a_now;
		_lastChange = a_now;
		_hash = 0;
	}

	void SettleTracker::Observe(double a_now, std::uint64_t a_hash) noexcept
	{
		if (!_active) {
			return;
		}
		if (!_hasHash || a_hash != _hash) {
			_hash = a_hash;
			_hasHash = true;
			_lastChange = a_now;
		}
	}

	bool SettleTracker::Ready(double a_now, double a_minWait, double a_settle) const noexcept
	{
		return _active && _hasHash && (a_now - _start) >= a_minWait && (a_now - _lastChange) >= a_settle;
	}
}
