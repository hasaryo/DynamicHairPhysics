#include "DhhCompatCore.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <string>

namespace DynamicHairPhysics::DhhCompat::Core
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

	float HelmetWall::Room(const Vec3& a_pos) const noexcept
	{
		constexpr float kFarthest = 60.0f;
		const Vec3      from{ origin.x, origin.y, (std::min)(origin.z, a_pos.z) };
		const Vec3      ray = a_pos - from;
		const float     length = ray.Length();
		float           hit = 0.0f;
		if (!helmet || !(length >= kMinRayDist) || !helmet->IntersectClosest(from, ray / length, kMinHitDist, kFarthest, hit)) {
			return -1.0f;
		}
		return hit - length;
	}

	void HelmetWall::Keep(Vec3& a_ioPos) const noexcept
	{
		const Vec3  from{ origin.x, origin.y, (std::min)(origin.z, a_ioPos.z) };
		const Vec3  ray = a_ioPos - from;
		const float length = ray.Length();
		float       hit = 0.0f;
		if (helmet && length >= kMinRayDist && helmet->IntersectClosest(from, ray / length, kMinHitDist, length + margin, hit)) {
			a_ioPos = from + ray * ((std::max)(hit - margin, kMinRadius) / length);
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

	CutoutGrid BuildCutoutGrid(const TriangleBVH& a_helmet, const Vec3& a_origin, const Aabb& a_helmetAabb)
	{
		CutoutGrid grid;
		if (a_helmet.Empty() || !a_helmetAabb.IsValid()) {
			return grid;
		}

		constexpr float kTwoPi = 6.28318530717958647692f;
		constexpr float kDegPerBin = 360.0f / static_cast<float>(CutoutGrid::kAzBins);

		grid.origin = a_origin;
		grid.zMin = (std::min)(a_helmetAabb.min.z, a_origin.z - 0.5f);
		grid.zLoSpan = (std::max)(0.5f, a_origin.z - grid.zMin);
		grid.cutoutT.fill(0.0f);

		std::array<float, CutoutGrid::kRows * CutoutGrid::kAzBins> hitT{};
		hitT.fill(0.0f);

		auto idx = [](std::size_t a_r, std::size_t a_a) noexcept -> std::size_t {
			return a_r * CutoutGrid::kAzBins + a_a;
		};

		for (std::size_t ir = 0; ir < CutoutGrid::kRows; ++ir) {
			for (std::size_t ia = 0; ia < CutoutGrid::kAzBins; ++ia) {
				const float ang = (static_cast<float>(ia) + 0.5f) * (kTwoPi / static_cast<float>(CutoutGrid::kAzBins));
				const float ca = std::cos(ang);
				const float sa = std::sin(ang);
				Vec3        ro{};
				Vec3        dir{};
				if (ir < CutoutGrid::kLoRows) {
					const float z = grid.zMin + ((static_cast<float>(ir) + 0.5f) / static_cast<float>(CutoutGrid::kLoRows)) * grid.zLoSpan;
					ro = { a_origin.x, a_origin.y, z };
					dir = { ca, sa, 0.0f };
				} else {
					const float elev = ((static_cast<float>(ir - CutoutGrid::kLoRows) + 0.5f) / static_cast<float>(CutoutGrid::kHiRows)) * grid.maxElevRad;
					const float ce = std::cos(elev);
					const float se = std::sin(elev);
					ro = a_origin;
					dir = { ca * ce, sa * ce, se };
				}
				float t = 0.0f;
				if (a_helmet.IntersectClosest(ro, dir, kMinHitDist, 40.0f, t)) {
					hitT[idx(ir, ia)] = t;
				}
			}
		}

		for (std::size_t ir = 0; ir < CutoutGrid::kRows; ++ir) {
			for (std::size_t ia = 0; ia < CutoutGrid::kAzBins; ++ia) {
				if (hitT[idx(ir, ia)] > 0.0f) {
					continue;
				}
				float       aboveT = 0.0f;
				std::size_t aboveRow = CutoutGrid::kRows;
				for (std::size_t jr = ir + 1; jr < CutoutGrid::kRows; ++jr) {
					if (hitT[idx(jr, ia)] > 0.0f) {
						aboveT = hitT[idx(jr, ia)];
						aboveRow = jr;
						break;
					}
				}
				if (aboveT <= 0.0f) {
					continue;
				}

				float       belowT = 0.0f;
				std::size_t belowRow = CutoutGrid::kRows;
				for (std::size_t jr = ir; jr-- > 0;) {
					if (hitT[idx(jr, ia)] > 0.0f) {
						belowT = hitT[idx(jr, ia)];
						belowRow = jr;
						break;
					}
				}

				float       leftT = 0.0f;
				std::size_t leftSteps = 999;
				for (std::size_t st = 1; st <= 15; ++st) {
					const std::size_t ja = (ia + CutoutGrid::kAzBins - st) % CutoutGrid::kAzBins;
					if (hitT[idx(ir, ja)] > 0.0f) {
						leftT = hitT[idx(ir, ja)];
						leftSteps = st;
						break;
					}
				}

				float       rightT = 0.0f;
				std::size_t rightSteps = 999;
				for (std::size_t st = 1; st <= 15; ++st) {
					const std::size_t ja = (ia + st) % CutoutGrid::kAzBins;
					if (hitT[idx(ir, ja)] > 0.0f) {
						rightT = hitT[idx(ir, ja)];
						rightSteps = st;
						break;
					}
				}

				const float       angSpanDeg = static_cast<float>(leftSteps + rightSteps) * kDegPerBin;
				const std::size_t aboveGap = aboveRow - ir;
				const std::size_t rowGap = (belowT > 0.0f) ? (aboveRow - belowRow) : 999u;

				// Criterion A: narrow horizontally-enclosed opening under the dome (eye cutouts beside a noseguard, dome pinholes).
				// Below origin.z, require solid metal below or a close brow so open lower-face/chin openings stay natural.
				const bool narrowVerticalOk = (ir >= CutoutGrid::kLoRows)
				                                  ? (aboveGap <= 6u || belowT > 0.0f)
				                                  : (belowT > 0.0f || aboveGap <= 4u);
				const bool enclosedNarrow = (leftT > 0.0f && rightT > 0.0f && angSpanDeg <= 65.0f && narrowVerticalOk);

				// Criterion B: tight vertical visor slit (solid brow above and solid multi-cell cheek/faceguard below
				// within 8 rows, with a nearby lateral wall so dangling hat straps don't qualify).
				const bool solidBelow =
					(belowT > 0.0f) &&
					((belowRow > 0u && hitT[idx(belowRow - 1u, ia)] > 0.0f) ||
					 (hitT[idx(belowRow, (ia + CutoutGrid::kAzBins - 1u) % CutoutGrid::kAzBins)] > 0.0f &&
					  hitT[idx(belowRow, (ia + 1u) % CutoutGrid::kAzBins)] > 0.0f));
				const bool enclosedSlit =
					solidBelow && (rowGap <= 8u) &&
					(static_cast<float>((std::min)(leftSteps, rightSteps)) * kDegPerBin <= 40.0f);

				if (!enclosedNarrow && !enclosedSlit) {
					continue;
				}

				float bestT = (std::numeric_limits<float>::max)();
				if (belowT > 0.0f) {
					const float f = static_cast<float>(ir - belowRow) / static_cast<float>((std::max<std::size_t>)(1u, aboveRow - belowRow));
					bestT = (std::min)(bestT, belowT * (1.0f - f) + aboveT * f);
				}
				if (leftT > 0.0f && rightT > 0.0f) {
					const float f = static_cast<float>(leftSteps) / static_cast<float>((std::max<std::size_t>)(1u, leftSteps + rightSteps));
					bestT = (std::min)(bestT, leftT * (1.0f - f) + rightT * f);
				}
				if (bestT > 1e6f) {
					bestT = aboveT;
				}
				if (bestT > kMinHitDist) {
					grid.cutoutT[idx(ir, ia)] = bestT;
					++grid.cutoutCellCount;
				}
			}
		}

		grid.valid = (grid.cutoutCellCount > 0u);
		return grid;
	}

	bool SampleCutoutT(const CutoutGrid& a_grid, const Vec3& a_headPos, float& a_outShellT) noexcept
	{
		if (!a_grid.valid || !a_headPos.IsFinite()) {
			return false;
		}
		constexpr float kTwoPi = 6.28318530717958647692f;
		const float     dx = a_headPos.x - a_grid.origin.x;
		const float     dy = a_headPos.y - a_grid.origin.y;
		float           ang = std::atan2(dy, dx);
		if (ang < 0.0f) {
			ang += kTwoPi;
		}
		const std::size_t ia = (std::min)(
			static_cast<std::size_t>(ang * (static_cast<float>(CutoutGrid::kAzBins) / kTwoPi)),
			CutoutGrid::kAzBins - 1u);

		std::size_t ir = 0;
		if (a_headPos.z < a_grid.origin.z) {
			if (a_headPos.z < a_grid.zMin) {
				return false;
			}
			const float frac = (a_headPos.z - a_grid.zMin) / a_grid.zLoSpan;
			ir = (std::min)(
				static_cast<std::size_t>(std::clamp(frac, 0.0f, 0.9999f) * static_cast<float>(CutoutGrid::kLoRows)),
				CutoutGrid::kLoRows - 1u);
		} else {
			const float h = std::hypot(dx, dy);
			const float elev = std::atan2(a_headPos.z - a_grid.origin.z, (std::max)(h, 1e-4f));
			if (elev >= a_grid.maxElevRad) {
				return false;
			}
			const float frac = elev / a_grid.maxElevRad;
			ir = CutoutGrid::kLoRows + (std::min)(
				                           static_cast<std::size_t>(std::clamp(frac, 0.0f, 0.9999f) * static_cast<float>(CutoutGrid::kHiRows)),
				                           CutoutGrid::kHiRows - 1u);
		}

		const float t = a_grid.cutoutT[ir * CutoutGrid::kAzBins + ia];
		if (t <= 0.0f) {
			return false;
		}
		a_outShellT = t;
		return true;
	}

	namespace
	{
		float EvalHeadEllipsoidSD(const Vec3& a_p, const Vec3& a_center, const Vec3& a_radii) noexcept
		{
			const float rx = (std::max)(a_radii.x, 1e-3f);
			const float ry = (std::max)(a_radii.y, 1e-3f);
			const float rz = (std::max)(a_radii.z, 1e-3f);
			const float dx = (a_p.x - a_center.x) / rx;
			const float dy = (a_p.y - a_center.y) / ry;
			const float dz = (a_p.z - a_center.z) / rz;
			const float k0 = std::sqrt(dx * dx + dy * dy + dz * dz);
			if (k0 < 1e-6f) {
				return -(std::min)({ rx, ry, rz });
			}
			const float gx = dx / rx;
			const float gy = dy / ry;
			const float gz = dz / rz;
			const float k1 = std::sqrt(gx * gx + gy * gy + gz * gz);
			return k0 * (k0 - 1.0f) / (std::max)(k1, 1e-6f);
		}
	}

	FitRefinementStats RefineHeadgearFit(
		const CutoutGrid&               a_cutouts,
		const TriangleBVH&              a_helmet,
		const PinParams&                a_params,
		const std::vector<Vec3>&        a_restHead,
		const std::vector<MeshEdgeRef>& a_edges,
		bool                            a_hasHeadEllipsoid,
		const Vec3&                     a_headCenter,
		const Vec3&                     a_headRadii,
		std::vector<Vec3>&              a_ioFittedHead,
		PinResult&                      a_ioPins)
	{
		FitRefinementStats stats;
		const std::size_t  n = a_ioFittedHead.size();
		if (n == 0 || a_params.hoodMode || a_ioPins.pins.size() != n) {
			return stats;
		}

		const bool restKnown = (a_restHead.size() == n);

		// Determine DHH's maximum push so its sentinel (and any near-tie candidates) remain strictly immutable.
		std::vector<float> origDisp(n, 0.0f);
		float              maxDisp = 0.0f;
		if (restKnown) {
			for (std::size_t i = 0; i < n; ++i) {
				if (a_restHead[i].IsFinite() && a_ioFittedHead[i].IsFinite()) {
					const float d = (a_ioFittedHead[i] - a_restHead[i]).Length();
					origDisp[i] = d;
					maxDisp = (std::max)(maxDisp, d);
				}
			}
		}

		const auto watched = WatchedVertices(n);
		auto       isImmutable = [&](std::size_t a_i) noexcept -> bool {
			if (a_ioPins.hasSentinel && a_i == static_cast<std::size_t>(a_ioPins.sentinelIndex)) {
				return true;
			}
			if (a_params.holdWatched && std::find(watched.begin(), watched.end(), a_i) != watched.end()) {
				return true;
			}
			if (restKnown && maxDisp > kDhhPlacedEpsilon && origDisp[a_i] >= maxDisp - 0.15f) {
				return true;
			}
			return false;
		};

		std::vector<float> restR(n, 0.0f);
		std::vector<Vec3>  rayDir(n, Vec3{ 0.0f, 1.0f, 0.0f });
		std::vector<float> origPushIn(n, 0.0f);
		std::vector<float> pushIn(n, 0.0f);

		for (std::size_t i = 0; i < n; ++i) {
			const Vec3& rPos = restKnown ? a_restHead[i] : a_ioFittedHead[i];
			const Vec3& fPos = a_ioFittedHead[i];
			if (!rPos.IsFinite() || !fPos.IsFinite()) {
				continue;
			}
			const Vec3  ro{ a_params.origin.x, a_params.origin.y, (std::min)(a_params.origin.z, rPos.z) };
			const Vec3  rv = rPos - ro;
			const float rr = rv.Length();
			restR[i] = rr;
			if (rr > 1e-4f) {
				rayDir[i] = rv * (1.0f / rr);
			}
			const float fr = (fPos - ro).Length();
			origPushIn[i] = (std::max)(0.0f, rr - fr);
			pushIn[i] = origPushIn[i];
		}

		// 1. Enclosed cutout / eye-slit / pinhole containment.
		//    When rest is unknown, only tuck vertices whose ray misses the helmet (guaranteed never to be DHH's sentinel).
		if (a_cutouts.valid) {
			for (std::size_t i = 0; i < n; ++i) {
				if (isImmutable(i) || restR[i] < kMinRayDist) {
					continue;
				}
				const Vec3& refPos = restKnown ? a_restHead[i] : a_ioFittedHead[i];
				if (!restKnown && !a_helmet.Empty() &&
				    HitsHelmetWithin(a_helmet, a_params.origin, a_ioFittedHead[i], a_params.activeMargin + a_params.surfaceSlack)) {
					continue;
				}
				float shellT = 0.0f;
				if (!SampleCutoutT(a_cutouts, refPos, shellT)) {
					continue;
				}
				const float targetR = (std::max)(kMinRadius, shellT - a_params.activeMargin);
				const float needIn = restR[i] - targetR;
				if (needIn > pushIn[i] + 1e-3f) {
					pushIn[i] = needIn;
					a_ioPins.pins[i] = 1.0f;
					++stats.cutoutTuckedVerts;
				}
			}
		}

		// 2. Geodesic inward-only 1-Lipschitz smoothing along mesh edges (requires known pristine rest pose).
		//    Monotonically inward: never moves any vertex outward through helmet metal and never moves DHH's sentinel.
		if (restKnown && !a_edges.empty() && maxDisp > kDhhPlacedEpsilon) {
			std::vector<float> maxPushAllow(n, 0.0f);
			for (std::size_t i = 0; i < n; ++i) {
				if (isImmutable(i) || restR[i] < kMinRayDist) {
					maxPushAllow[i] = pushIn[i];
					continue;
				}
				float avail = (std::max)(0.0f, restR[i] - kMinRadius);
				if (a_hasHeadEllipsoid) {
					const float sdRest = EvalHeadEllipsoidSD(a_restHead[i], a_headCenter, a_headRadii);
					avail = (std::max)(0.0f, sdRest - 0.08f);
					// Inside the upper helmet dome, allow tight helmets (e.g. Blades Helmet) to flatten crest edges cleanly
					if (a_restHead[i].z > a_params.origin.z + 4.8f) {
						avail = (std::max)(avail, (std::max)(0.0f, restR[i] - 3.5f));
					}
				}
				maxPushAllow[i] = (std::max)(pushIn[i], avail);
			}

			constexpr float kMaxSlope = 0.70f;
			constexpr int   kPasses = 10;
			for (int pass = 0; pass < kPasses; ++pass) {
				bool changed = false;
				for (const auto& e : a_edges) {
					if (e.u >= n || e.v >= n || e.restLen < 0.02f) {
						continue;
					}
					const float lim = kMaxSlope * e.restLen;
					const float pu = pushIn[e.u];
					const float pv = pushIn[e.v];
					if (pu - pv > lim) {
						const float cand = (std::min)(pu - lim, maxPushAllow[e.v]);
						if (cand > pv + 1e-4f) {
							pushIn[e.v] = cand;
							changed = true;
						}
					} else if (pv - pu > lim) {
						const float cand = (std::min)(pv - lim, maxPushAllow[e.u]);
						if (cand > pu + 1e-4f) {
							pushIn[e.u] = cand;
							changed = true;
						}
					}
				}
				if (!changed) {
					break;
				}
			}
		}

		// Reconstruct only refined non-immutable vertices; leave every other vertex bit-identical to DHH's write.
		for (std::size_t i = 0; i < n; ++i) {
			if (isImmutable(i)) {
				continue;
			}
			const float added = pushIn[i] - origPushIn[i];
			if (added > 1e-4f) {
				const Vec3& rPos = restKnown ? a_restHead[i] : a_ioFittedHead[i];
				const Vec3  ro{ a_params.origin.x, a_params.origin.y, (std::min)(a_params.origin.z, rPos.z) };
				const float newR = (std::max)(1.5f, restR[i] - pushIn[i]);
				a_ioFittedHead[i] = ro + rayDir[i] * newR;
				if (a_ioPins.pins[i] < 0.999f) {
					// Hold smoothed vertices near/above the rim gently; lower strands still simulate around the smooth rest
					if (rPos.z > a_ioPins.rimMinZ - 2.5f) {
						const float pAdd = SmoothStep01(added / kFullPinDisplacement) * 0.75f;
						a_ioPins.pins[i] = (std::max)(a_ioPins.pins[i], pAdd);
					}
					++stats.smoothedVerts;
				}
			}
		}

		a_ioPins.fullyPinnedVerts = 0;
		for (const float p : a_ioPins.pins) {
			if (p >= 0.999f) {
				++a_ioPins.fullyPinnedVerts;
			}
		}
		return stats;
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
		p.holdWatched = a_settings.watchesFixedVertices;
		return p;
	}

	std::array<std::size_t, 3> WatchedVertices(std::size_t a_vertexCount) noexcept
	{
		return { 0, a_vertexCount / 2, a_vertexCount > 0 ? a_vertexCount - 1 : 0 };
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

		if (a_params.holdWatched && n > 0) {
			for (const std::size_t w : WatchedVertices(n)) {
				const bool alreadyHeld = res.pins[w] >= 1.0f;
				res.pins[w] = 1.0f;
				if (alreadyHeld || !a_fittedHead[w].IsFinite()) {
					continue;  // under the helmet the hair around it is held as well
				}
				for (std::size_t v = 0; v < n; ++v) {
					const float d = (a_fittedHead[v] - a_fittedHead[w]).Length();
					if (d < kWatchedFadeRadius) {
						const float fade = (d - kWatchedHoldRadius) / (kWatchedFadeRadius - kWatchedHoldRadius);
						res.pins[v] = (std::max)(res.pins[v], 1.0f - SmoothStep01(fade));
					}
				}
			}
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
