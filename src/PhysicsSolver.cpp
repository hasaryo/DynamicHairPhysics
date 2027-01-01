#include "PhysicsSolver.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <execution>
#include <limits>
#include <memory>
#include <numeric>
#include <utility>

namespace DynamicHairPhysics::Physics
{
	namespace
	{
		constexpr float kFixedDt = 1.0f / 120.0f;
		constexpr float kRadToDeg = 57.29577951308232f;
		constexpr float kLockPinThreshold = 0.90f;
		// Idle breeze acceleration (head-space units/s^2 at fIdleMotion 1) and per-hair-type gains.
		constexpr float kIdleWindAccel = 100.0f;
		constexpr float kIdleShortGain = 2.0f;
		constexpr float kIdleLongGain = 1.1f;

		[[nodiscard]] Math::Mat3 BuildSegmentFrame(
			const Math::Vec3& a_tangent,
			const Math::Vec3& a_refNormal) noexcept
		{
			Math::Vec3 t = a_tangent.Normalized();
			if (t.LengthSq() < 1e-10f) {
				t = { 0.0f, 0.0f, -1.0f };
			}
			Math::Vec3 n = a_refNormal - t * a_refNormal.Dot(t);
			if (n.LengthSq() < 1e-8f) {
				const Math::Vec3 fallback = (std::abs(t.y) < 0.8f) ? Math::Vec3{ 0.0f, 1.0f, 0.0f } : Math::Vec3{ 1.0f, 0.0f, 0.0f };
				n = fallback - t * fallback.Dot(t);
			}
			n = n.Normalized();
			const Math::Vec3 b = t.Cross(n).Normalized();
			return Math::Mat3::FromColumns(t, n, b);
		}

		[[nodiscard]] Math::Mat3 TransportSegmentFrame(
			const Math::Mat3& a_prevFrame,
			const Math::Vec3& a_prevTangent,
			const Math::Vec3& a_currTangent) noexcept
		{
			const Math::Vec3 tCurr = a_currTangent.Normalized();
			if (tCurr.LengthSq() < 1e-10f) {
				return a_prevFrame;
			}
			const Math::Mat3 rot = Math::MinimalRotation(a_prevTangent, tCurr);
			const Math::Vec3 prevN{ a_prevFrame.m[0][1], a_prevFrame.m[1][1], a_prevFrame.m[2][1] };
			return BuildSegmentFrame(tCurr, rot.MulVec(prevN));
		}

		[[nodiscard]] float SmoothStep(float a_edge0, float a_edge1, float a_x) noexcept
		{
			if (a_edge1 <= a_edge0) {
				return (a_x >= a_edge1) ? 1.0f : 0.0f;
			}
			const float t = std::clamp((a_x - a_edge0) / (a_edge1 - a_edge0), 0.0f, 1.0f);
			return t * t * (3.0f - 2.0f * t);
		}

		[[nodiscard]] Math::Vec3 SoftDeadzone(const Math::Vec3& a_v, float a_deadzone) noexcept
		{
			const float lenSq = a_v.LengthSq();
			if (lenSq <= a_deadzone * a_deadzone) {
				return {};
			}
			const float len = std::sqrt(lenSq);
			return a_v * ((len - a_deadzone) / len);
		}

		[[nodiscard]] Math::Vec3 ClosestPointOnSegment(
			const Math::Vec3& a_p,
			const Math::Vec3& a_a,
			const Math::Vec3& a_b) noexcept
		{
			const Math::Vec3 ab = a_b - a_a;
			const float      abSq = ab.LengthSq();
			if (abSq < 1e-8f) {
				return a_a;
			}
			const float t = std::clamp((a_p - a_a).Dot(ab) / abSq, 0.0f, 1.0f);
			return a_a + ab * t;
		}

		[[nodiscard]] float ComputeColliderMaxShift(
			const ColliderSet& a_a,
			const ColliderSet& a_b) noexcept
		{
			float maxSq = 0.0f;
			for (std::size_t i = 0; i < ColliderSet::kMaxCapsules; ++i) {
				if (a_a.capsules[i].valid && a_b.capsules[i].valid) {
					maxSq = (std::max)(maxSq, (a_a.capsules[i].a - a_b.capsules[i].a).LengthSq());
					maxSq = (std::max)(maxSq, (a_a.capsules[i].b - a_b.capsules[i].b).LengthSq());
					const float dr = a_a.capsules[i].radius - a_b.capsules[i].radius;
					maxSq = (std::max)(maxSq, dr * dr);
				} else if (a_a.capsules[i].valid != a_b.capsules[i].valid) {
					return 10.0f;
				}
			}
			if (a_a.torsoValid != a_b.torsoValid || a_a.torsoSurface.valid != a_b.torsoSurface.valid) {
				return 10.0f;
			}
			if (a_a.torsoValid) {
				maxSq = (std::max)(maxSq, (a_a.torsoOrigin - a_b.torsoOrigin).LengthSq());
				const float fwdShift = (a_a.torsoFwd - a_b.torsoFwd).Length() * 25.0f;
				const float upShift = (a_a.torsoUp - a_b.torsoUp).Length() * 25.0f;
				maxSq = (std::max)(maxSq, fwdShift * fwdShift);
				maxSq = (std::max)(maxSq, upShift * upShift);
			}
			if (a_a.torsoSurface.valid) {
				const float dmr = a_a.torsoSurface.maxRadius - a_b.torsoSurface.maxRadius;
				maxSq = (std::max)(maxSq, dmr * dmr);
				for (std::size_t r = 0; r < TorsoSurfaceGrid::kZRows; r += 4) {
					const float dx = a_a.torsoSurface.centerX[r] - a_b.torsoSurface.centerX[r];
					const float dy = a_a.torsoSurface.centerY[r] - a_b.torsoSurface.centerY[r];
					maxSq = (std::max)(maxSq, dx * dx + dy * dy);
				}
			}
			return std::sqrt(maxSq);
		}

		[[nodiscard]] std::uint32_t CountActiveColliders(const ColliderSet& a_c) noexcept
		{
			std::uint32_t cnt = a_c.head.valid ? 1u : 0u;
			if (a_c.torsoSurface.valid) {
				++cnt;
			}
			for (const auto& cap : a_c.capsules) {
				if (cap.valid) {
					++cnt;
				}
			}
			return cnt;
		}

		[[nodiscard]] float BodyZoneMask(float a_torsoZ) noexcept
		{
			// Torso-local height z_t relative to Neck: 0.0 above nape/jaw (z_t >= +1.5, z_head >= -5.8),
			// smoothly ramping to 1.0 by collarbones / upper back (z_t <= -1.5, z_head <= -8.8)
			return 1.0f - SmoothStep(-1.5f, 1.5f, a_torsoZ);
		}

		void SampleTorsoGridBilinear(
			const TorsoSurfaceGrid& a_grid,
			float                   a_ztClamped,
			float                   a_theta,
			float&                  a_outR,
			float&                  a_outCX,
			float&                  a_outCY) noexcept
		{
			constexpr float kPi = 3.14159265358979323846f;
			constexpr float kTwoPi = 6.28318530717958647692f;
			constexpr std::size_t kRows = TorsoSurfaceGrid::kZRows;
			constexpr std::size_t kCols = TorsoSurfaceGrid::kThetaCols;

			const float fz = std::clamp((a_ztClamped - TorsoSurfaceGrid::kZMin) / TorsoSurfaceGrid::kZStep, 0.0f, static_cast<float>(kRows - 1));
			const auto  r0 = (std::min)(static_cast<std::size_t>(fz), kRows - 1);
			const auto  r1 = (std::min)(r0 + 1, kRows - 1);
			const float tz = fz - static_cast<float>(r0);

			a_outCX = a_grid.centerX[r0] + (a_grid.centerX[r1] - a_grid.centerX[r0]) * tz;
			a_outCY = a_grid.centerY[r0] + (a_grid.centerY[r1] - a_grid.centerY[r0]) * tz;

			float u = (a_theta + kPi) * (static_cast<float>(kCols) / kTwoPi);
			u = u - std::floor(u / static_cast<float>(kCols)) * static_cast<float>(kCols);
			const auto  c0 = static_cast<std::size_t>(u) % kCols;
			const auto  c1 = (c0 + 1) % kCols;
			const float tt = u - std::floor(u);

			const float r00 = a_grid.radii[r0 * kCols + c0];
			const float r01 = a_grid.radii[r0 * kCols + c1];
			const float r10 = a_grid.radii[r1 * kCols + c0];
			const float r11 = a_grid.radii[r1 * kCols + c1];

			const float rTop = r00 + (r01 - r00) * tt;
			const float rBot = r10 + (r11 - r10) * tt;
			a_outR = rTop + (rBot - rTop) * tz;
		}

		// The radius at a_theta and one column either side of it (the theta finite difference below steps by
		// exactly one column), sharing the row and column lookup that three SampleTorsoGridBilinear calls repeat.
		void SampleTorsoRadiusWithNeighbours(
			const TorsoSurfaceGrid& a_grid,
			float                   a_ztClamped,
			float                   a_theta,
			float&                  a_outR,
			float&                  a_outRPlus,
			float&                  a_outRMinus) noexcept
		{
			constexpr float       kPi = 3.14159265358979323846f;
			constexpr float       kTwoPi = 6.28318530717958647692f;
			constexpr std::size_t kRows = TorsoSurfaceGrid::kZRows;
			constexpr std::size_t kCols = TorsoSurfaceGrid::kThetaCols;

			const float fz = std::clamp((a_ztClamped - TorsoSurfaceGrid::kZMin) / TorsoSurfaceGrid::kZStep, 0.0f, static_cast<float>(kRows - 1));
			const auto  r0 = (std::min)(static_cast<std::size_t>(fz), kRows - 1);
			const auto  r1 = (std::min)(r0 + 1, kRows - 1);
			const float tz = fz - static_cast<float>(r0);

			float u = (a_theta + kPi) * (static_cast<float>(kCols) / kTwoPi);
			u = u - std::floor(u / static_cast<float>(kCols)) * static_cast<float>(kCols);
			const auto  c0 = static_cast<std::size_t>(u) % kCols;
			const float tt = u - std::floor(u);

			const float* row0 = a_grid.radii.data() + r0 * kCols;
			const float* row1 = a_grid.radii.data() + r1 * kCols;
			const auto   blend = [&](std::size_t a_ca, std::size_t a_cb) noexcept {
                const float rTop = row0[a_ca] + (row0[a_cb] - row0[a_ca]) * tt;
                const float rBot = row1[a_ca] + (row1[a_cb] - row1[a_ca]) * tt;
                return rTop + (rBot - rTop) * tz;
			};
			const std::size_t cMinus = (c0 + kCols - 1) % kCols;
			const std::size_t c1 = (c0 + 1) % kCols;
			const std::size_t c2 = (c0 + 2) % kCols;
			a_outR = blend(c0, c1);
			a_outRPlus = blend(c1, c2);
			a_outRMinus = blend(cMinus, c0);
		}

		void BuildChainFrames(
			const std::vector<Math::Vec3>& a_nodes,
			std::vector<Math::Mat3>&       a_outFrames)
		{
			const std::size_t n = a_nodes.size();
			if (n < 2) {
				a_outFrames.clear();
				return;
			}
			a_outFrames.resize(n - 1);
			const Math::Vec3 t0 = (a_nodes[1] - a_nodes[0]).Normalized();
			const Math::Vec3 ref0 = (std::abs(t0.y) < 0.8f) ? Math::Vec3{ 0.0f, 1.0f, 0.0f } : Math::Vec3{ 1.0f, 0.0f, 0.0f };
			a_outFrames[0] = BuildSegmentFrame(t0, ref0);
			Math::Vec3 prevT = t0;
			for (std::size_t s = 1; s + 1 < n; ++s) {
				const Math::Vec3 ts = (a_nodes[s + 1] - a_nodes[s]).Normalized();
				a_outFrames[s] = TransportSegmentFrame(a_outFrames[s - 1], prevT, ts);
				prevT = ts;
			}
		}
	}

	void EvalEllipsoidSignedDist(
		const Math::Vec3&        a_p,
		const EllipsoidCollider& a_e,
		float&                   a_outDist,
		Math::Vec3&              a_outNormal) noexcept
	{
		const float      rx = (std::max)(a_e.radii.x, 1.0f);
		const float      ry = (std::max)(a_e.radii.y, 1.0f);
		const float      rz = (std::max)(a_e.radii.z, 1.0f);
		const Math::Vec3 d = a_p - a_e.center;
		const Math::Vec3 q{ d.x / rx, d.y / ry, d.z / rz };
		const float      k0 = q.Length();
		if (k0 < 1e-6f) {
			a_outDist = -(std::min)({ rx, ry, rz });
			a_outNormal = { 0.0f, -1.0f, 0.0f };
			return;
		}
		const Math::Vec3 grad{ q.x / rx, q.y / ry, q.z / rz };
		const float      k1 = (std::max)(grad.Length(), 1e-5f);
		a_outDist = (k0 * (k0 - 1.0f)) / k1;
		a_outNormal = grad * (1.0f / k1);
	}

	std::shared_ptr<const FaceSurface> BuildFaceSurface(const std::vector<Math::Vec3>& a_headVerts)
	{
		constexpr float kReach = 1.6f;
		constexpr float kLayerDepth = 2.5f;  // skin this far behind the front-most vertex nearby is another layer (ears, neck)
		constexpr int   kCellReach = static_cast<int>(kReach / FaceSurface::kStep);

		constexpr int   kLastCol = static_cast<int>(FaceSurface::kCols) - 1;
		constexpr int   kLastRow = static_cast<int>(FaceSurface::kRows) - 1;

		// Only the front-most vertex of each cell counts, so detailed heads cost no more than vanilla ones.
		std::vector<std::pair<std::size_t, Math::Vec3>> skin;
		{
			std::vector<Math::Vec3> front(FaceSurface::kCols * FaceSurface::kRows, Math::Vec3{ 0.0f, 0.0f, 0.0f });
			for (const auto& v : a_headVerts) {
				if (!v.IsFinite() || v.y <= 0.0f || std::abs(v.x) > 20.0f || std::abs(v.z) > 20.0f) {
					continue;
				}
				const int x = static_cast<int>(std::lround((v.x - FaceSurface::kXMin) / FaceSurface::kStep));
				const int z = static_cast<int>(std::lround((v.z - FaceSurface::kZMin) / FaceSurface::kStep));
				if (x >= 0 && x <= kLastCol && z >= 0 && z <= kLastRow) {
					auto& best = front[static_cast<std::size_t>(z) * FaceSurface::kCols + static_cast<std::size_t>(x)];
					best = (v.y > best.y) ? v : best;
				}
			}
			for (std::size_t c = 0; c < front.size(); ++c) {
				if (front[c].y > 0.0f) {
					skin.emplace_back(c, front[c]);
				}
			}
		}

		struct Cell
		{
			float               frontY{ FaceSurface::kNoSkin };
			float               weight{ 0.0f };
			float               sum{ 0.0f };
			std::array<bool, 4> sides{};
		};
		std::vector<Cell> cells(FaceSurface::kCols * FaceSurface::kRows);
		const auto        forCellsNear = [&](const auto& a_visit) {
			for (const auto& [c, v] : skin) {
				const int cx = static_cast<int>(c % FaceSurface::kCols);
				const int cz = static_cast<int>(c / FaceSurface::kCols);
				for (int z = (std::max)(0, cz - kCellReach); z <= (std::min)(kLastRow, cz + kCellReach); ++z) {
					for (int x = (std::max)(0, cx - kCellReach); x <= (std::min)(kLastCol, cx + kCellReach); ++x) {
						const float dx = FaceSurface::kXMin + static_cast<float>(x) * FaceSurface::kStep - v.x;
						const float dz = FaceSurface::kZMin + static_cast<float>(z) * FaceSurface::kStep - v.z;
						if (dx * dx + dz * dz <= kReach * kReach) {
							a_visit(cells[static_cast<std::size_t>(z) * FaceSurface::kCols + static_cast<std::size_t>(x)], v.y, dx, dz);
						}
					}
				}
			}
		};
		forCellsNear([](Cell& a_cell, float a_y, float, float) { a_cell.frontY = (std::max)(a_cell.frontY, a_y); });
		forCellsNear([&](Cell& a_cell, float a_y, float a_dx, float a_dz) {
			a_cell.sides[(a_dx > 0.0f ? 1u : 0u) + (a_dz > 0.0f ? 2u : 0u)] = true;
			if (a_y >= a_cell.frontY - kLayerDepth) {
				const float k = 1.0f / (a_dx * a_dx + a_dz * a_dz + 0.04f);
				a_cell.weight += k * k;
				a_cell.sum += k * k * a_y;
			}
		});

		auto        face = std::make_shared<FaceSurface>();
		std::size_t known = 0;
		for (std::size_t c = 0; c < cells.size(); ++c) {
			const bool found = cells[c].weight > 0.0f;
			face->skinY[c] = found ? (cells[c].sum / cells[c].weight) : FaceSurface::kNoSkin;
			known += found ? 1 : 0;
		}
		if (known < cells.size() / 5) {
			return nullptr;
		}

		std::vector<float> facing(cells.size(), 0.0f);
		for (std::size_t z = 1; z + 1 < FaceSurface::kRows; ++z) {
			for (std::size_t x = 1; x + 1 < FaceSurface::kCols; ++x) {
				const std::size_t c = z * FaceSurface::kCols + x;
				const float       left = face->skinY[c - 1];
				const float       right = face->skinY[c + 1];
				const float       below = face->skinY[c - FaceSurface::kCols];
				const float       above = face->skinY[c + FaceSurface::kCols];
				if ((std::min)({ face->skinY[c], left, right, below, above }) <= FaceSurface::kNoSkin) {
					continue;
				}
				// Past the outline of the head the heights only repeat the nearest skin.
				if (std::ranges::count(cells[c].sides, true) < 3) {
					continue;
				}
				face->normal[c] = Math::Vec3{ (left - right) / (2.0f * FaceSurface::kStep), 1.0f, (below - above) / (2.0f * FaceSurface::kStep) }.Normalized();
				const float skinZ = FaceSurface::kZMin + static_cast<float>(z) * FaceSurface::kStep;
				facing[c] = SmoothStep(0.35f, 0.60f, face->normal[c].y) * SmoothStep(-5.8f, -4.6f, skinZ);  // ends at the chin
			}
		}
		// Averaged with the cells around it, so hair crossing the outline is let go gradually.
		for (std::size_t z = 1; z + 1 < FaceSurface::kRows; ++z) {
			for (std::size_t x = 1; x + 1 < FaceSurface::kCols; ++x) {
				const std::size_t c = z * FaceSurface::kCols + x;
				if (facing[c] <= 0.0f) {
					continue;
				}
				float sum = 0.0f;
				for (const std::size_t row : { c - FaceSurface::kCols, c, c + FaceSurface::kCols }) {
					sum += facing[row - 1] + facing[row] + facing[row + 1];
				}
				face->facing[c] = (std::min)(facing[c], sum / 9.0f);
			}
		}
		return face;
	}

	bool EvalFace(const Math::Vec3& a_p, const FaceSurface& a_face, FaceContact& a_out) noexcept
	{
		const float fx = (a_p.x - FaceSurface::kXMin) / FaceSurface::kStep;
		const float fz = (a_p.z - FaceSurface::kZMin) / FaceSurface::kStep;
		if (!(fx >= 0.0f && fx < static_cast<float>(FaceSurface::kCols - 1)) || !(fz >= 0.0f && fz < static_cast<float>(FaceSurface::kRows - 1))) {
			return false;
		}
		const auto        x = static_cast<std::size_t>(fx);
		const auto        z = static_cast<std::size_t>(fz);
		const float       tx = fx - static_cast<float>(x);
		const float       tz = fz - static_cast<float>(z);
		const std::size_t c = z * FaceSurface::kCols + x;
		const std::array<std::pair<std::size_t, float>, 4> corners{ {
			{ c, (1.0f - tx) * (1.0f - tz) },
			{ c + 1, tx * (1.0f - tz) },
			{ c + FaceSurface::kCols, (1.0f - tx) * tz },
			{ c + FaceSurface::kCols + 1, tx * tz },
		} };
		float      skinY = 0.0f;
		float      facing = 0.0f;
		Math::Vec3 normal{};
		for (const auto& [i, w] : corners) {
			if (a_face.skinY[i] <= FaceSurface::kNoSkin) {
				return false;
			}
			skinY += a_face.skinY[i] * w;
			facing += a_face.facing[i] * w;
			normal += a_face.normal[i] * w;
		}
		if (facing <= 1e-3f) {
			return false;
		}
		a_out.normal = normal.Normalized();
		a_out.ahead = a_p.y - skinY;
		a_out.gap = a_out.ahead * a_out.normal.y;
		a_out.facing = facing;
		return true;
	}

	float FaceFloor(const Math::Vec3& a_rest, const FaceSurface& a_face, float a_margin) noexcept
	{
		// Hair sunk a little into the skin at rest may stay there. The deeper it starts, the less the skin holds it.
		constexpr float kSunk = -0.3f;
		constexpr float kInside = -1.5f;  // from here on it belongs to the back of the head
		constexpr float kCheekY = 3.5f;

		// Beside the face: hair in front of the ears may swing in over the cheek, but not through it.
		FaceContact contact;
		const bool  known = EvalFace(a_rest, a_face, contact);
		const float beside = a_rest.y - kCheekY;
		const float ahead = known ? beside + (contact.ahead - beside) * contact.facing : beside;
		if (ahead < kInside) {
			return kNoFaceFloor;
		}
		const float floor = (std::min)(a_margin, (known ? contact.gap : beside) - 0.02f) + 4.0f * (std::min)(0.0f, ahead - kSunk);
		return floor > -3.0f ? floor : kNoFaceFloor;
	}

	bool KeepOutOfFace(
		Math::Vec3&        a_ioPoint,
		const FaceSurface& a_face,
		float              a_floor,
		Math::Vec3*        a_outPushNormal) noexcept
	{
		if (a_floor <= kNoFaceFloor) {
			return false;
		}
		// The skin curves under the push, so one step can fall short.
		bool moved = false;
		for (int pass = 0; pass < 3; ++pass) {
			FaceContact contact;
			if (!EvalFace(a_ioPoint, a_face, contact) || contact.gap >= a_floor - 1e-3f) {
				break;
			}
			// Far behind the skin it is not inside the face but swung around to the neck.
			const float hold = contact.facing * SmoothStep(-6.0f, -4.0f, contact.ahead);
			a_ioPoint += contact.normal * ((a_floor - contact.gap) * hold);
			moved = true;
			if (a_outPushNormal) {
				*a_outPushNormal = contact.normal;
			}
			if (hold < 0.99f) {
				break;
			}
		}
		return moved;
	}

	void EvalCapsuleSignedDist(
		const Math::Vec3&      a_p,
		const CapsuleCollider& a_c,
		float&                 a_outDist,
		Math::Vec3&            a_outNormal) noexcept
	{
		const Math::Vec3 closest = ClosestPointOnSegment(a_p, a_c.a, a_c.b);
		const Math::Vec3 diff = a_p - closest;
		const float      len = diff.Length();
		a_outDist = len - a_c.radius;
		if (len > 1e-5f) {
			a_outNormal = diff * (1.0f / len);
		} else {
			const Math::Vec3 axis = (a_c.b - a_c.a).Normalized();
			const Math::Vec3 ref = (std::abs(axis.y) < 0.8f) ? Math::Vec3{ 0.0f, 1.0f, 0.0f } : Math::Vec3{ 1.0f, 0.0f, 0.0f };
			a_outNormal = axis.Cross(ref).Normalized();
		}
	}

	void FinalizeTorsoSurfaceGrid(
		TorsoSurfaceGrid& a_ioGrid,
		float             a_neckRadius) noexcept
	{
		constexpr std::size_t kRows = TorsoSurfaceGrid::kZRows;
		constexpr std::size_t kCols = TorsoSurfaceGrid::kThetaCols;
		constexpr float       kPi = 3.14159265358979323846f;
		constexpr float       kTwoPi = 6.28318530717958647692f;

		const float neckR = std::clamp(a_neckRadius, 2.6f, 5.0f);
		const auto  neckRow = static_cast<std::size_t>(std::clamp(
			std::lround((0.0f - TorsoSurfaceGrid::kZMin) / TorsoSurfaceGrid::kZStep),
			0L,
			static_cast<long>(kRows - 1)));

		auto rowIsPopulated = [&](std::size_t a_r) noexcept -> bool {
			const float zRow = TorsoSurfaceGrid::kZMin + static_cast<float>(a_r) * TorsoSurfaceGrid::kZStep;
			std::size_t popCols = 0;
			std::size_t backPopCols = 0;
			for (std::size_t c = 0; c < kCols; ++c) {
				if (a_ioGrid.radii[a_r * kCols + c] > 0.5f) {
					++popCols;
					if (zRow > 0.5f) {
						const float theta = -kPi + static_cast<float>(c) * (kTwoPi / static_cast<float>(kCols));
						if (std::sin(theta) <= -0.70f) {
							++backPopCols;
						}
					}
				}
			}
			// Above the neck line (z > +0.5), only count a row as a genuine collar if it wraps behind the
			// nape (+/-45 deg of straight back), not isolated left/right shoulder/pauldron horns.
			if (zRow > 0.5f) {
				return popCols >= 5 && backPopCols >= 3;
			}
			return popCols >= 6;
		};

		// Discard isolated non-collar outlier cells above z = +0.5 (e.g. stray pauldron spikes with an open nape)
		for (std::size_t r = neckRow + 1; r < kRows; ++r) {
			if (!rowIsPopulated(r)) {
				for (std::size_t c = 0; c < kCols; ++c) {
					a_ioGrid.radii[r * kCols + c] = 0.0f;
				}
			}
		}

		std::size_t minPopRow = kRows;
		std::size_t maxPopRow = 0;
		for (std::size_t r = 0; r < kRows; ++r) {
			if (rowIsPopulated(r)) {
				minPopRow = (std::min)(minPopRow, r);
				maxPopRow = (std::max)(maxPopRow, r);
			}
		}
		if (minPopRow > maxPopRow) {
			a_ioGrid.maxRadius = 0.0f;
			a_ioGrid.valid = false;
			return;
		}

		// Step 1: Angular hole fill.
		// Below the shoulders (z <= -3.5) the torso is a closed ring so wider gaps (up to 6 cols) can be bridged.
		// In the neck / collar zone (z > -3.5) only bridge small 1-2 col interior mesh gaps (dLeft + dRight <= 3);
		// never bridge wide open air behind the neck or extrapolate one-sided around the circumference.
		for (std::size_t r = minPopRow; r <= maxPopRow; ++r) {
			const float zRow = TorsoSurfaceGrid::kZMin + static_cast<float>(r) * TorsoSurfaceGrid::kZStep;
			const bool  upperNeckZone = (zRow > -3.5f);
			std::array<float, kCols> rowCopy{};
			for (std::size_t c = 0; c < kCols; ++c) {
				rowCopy[c] = a_ioGrid.radii[r * kCols + c];
			}
			for (std::size_t c = 0; c < kCols; ++c) {
				if (rowCopy[c] > 0.5f) {
					continue;
				}
				const std::size_t maxSearch = upperNeckZone ? 2u : 6u;
				float             vLeft = 0.0f;
				float             vRight = 0.0f;
				std::size_t       dLeft = 0;
				std::size_t       dRight = 0;
				for (std::size_t step = 1; step <= maxSearch; ++step) {
					const float cand = rowCopy[(c + kCols - step) % kCols];
					if (cand > 0.5f) {
						vLeft = cand;
						dLeft = step;
						break;
					}
				}
				for (std::size_t step = 1; step <= maxSearch; ++step) {
					const float cand = rowCopy[(c + step) % kCols];
					if (cand > 0.5f) {
						vRight = cand;
						dRight = step;
						break;
					}
				}
				if (dLeft > 0 && dRight > 0 && (!upperNeckZone || (dLeft + dRight) <= 3u)) {
					const float t = static_cast<float>(dLeft) / static_cast<float>(dLeft + dRight);
					a_ioGrid.radii[r * kCols + c] = vLeft + (vRight - vLeft) * t;
				} else if (!upperNeckZone) {
					if (dLeft > 0) {
						a_ioGrid.radii[r * kCols + c] = vLeft;
					} else if (dRight > 0) {
						a_ioGrid.radii[r * kCols + c] = vRight;
					}
				}
			}
		}

		// Step 2: Vertical hole fill across [minPopRow..maxPopRow].
		// Interpolate interior vertical gaps (both rDn and rUp present) and fill downward to minPopRow,
		// but never extrude lower torso/back/chest radii upward into empty air above z = -4.5.
		for (std::size_t c = 0; c < kCols; ++c) {
			for (std::size_t r = minPopRow; r <= maxPopRow; ++r) {
				if (a_ioGrid.radii[r * kCols + c] > 0.5f) {
					continue;
				}
				const float zRow = TorsoSurfaceGrid::kZMin + static_cast<float>(r) * TorsoSurfaceGrid::kZStep;
				std::size_t rDn = kRows;
				std::size_t rUp = kRows;
				for (std::size_t s = r; s > minPopRow; --s) {
					if (a_ioGrid.radii[(s - 1) * kCols + c] > 0.5f) {
						rDn = s - 1;
						break;
					}
				}
				for (std::size_t s = r + 1; s <= maxPopRow; ++s) {
					if (a_ioGrid.radii[s * kCols + c] > 0.5f) {
						rUp = s;
						break;
					}
				}
				if (rDn < kRows && rUp < kRows) {
					const float t = static_cast<float>(r - rDn) / static_cast<float>(rUp - rDn);
					a_ioGrid.radii[r * kCols + c] =
						a_ioGrid.radii[rDn * kCols + c] +
						(a_ioGrid.radii[rUp * kCols + c] - a_ioGrid.radii[rDn * kCols + c]) * t;
				} else if (rUp < kRows) {
					a_ioGrid.radii[r * kCols + c] = a_ioGrid.radii[rUp * kCols + c];
				} else if (rDn < kRows && zRow <= -4.5f) {
					a_ioGrid.radii[r * kCols + c] = a_ioGrid.radii[rDn * kCols + c];
				}
			}
		}

		// Step 2b: Per-column nape taper up to neckRow (z_t = 0) for back/side columns whose mesh stops below z_t = 0.
		// Bridges the upper back smoothly to the neck radius without protruding into chin/front face columns.
		for (std::size_t c = 0; c < kCols; ++c) {
			const float theta = -kPi + static_cast<float>(c) * (kTwoPi / static_cast<float>(kCols));
			if (std::sin(theta) > 0.25f) {
				continue;
			}
			std::size_t topR = kRows;
			for (std::size_t r = kRows; r > 0; --r) {
				if (a_ioGrid.radii[(r - 1) * kCols + c] > 0.5f) {
					topR = r - 1;
					break;
				}
			}
			if (topR < neckRow) {
				const float baseR = a_ioGrid.radii[topR * kCols + c];
				const float endR = (std::min)(baseR, neckR);
				for (std::size_t r = topR + 1; r <= neckRow; ++r) {
					const float t = static_cast<float>(r - topR) / static_cast<float>(neckRow - topR);
					a_ioGrid.radii[r * kCols + c] = baseR + (endR - baseR) * t;
				}
			}
		}

		// Step 3: Two gentle horizontal-only angular smoothing passes (preserves steep vertical slopes and open air)
		for (int pass = 0; pass < 2; ++pass) {
			const auto prev = a_ioGrid.radii;
			for (std::size_t r = 0; r < kRows; ++r) {
				for (std::size_t c = 0; c < kCols; ++c) {
					const float cur = prev[r * kCols + c];
					if (cur < 0.5f) {
						continue;
					}
					const std::size_t cL = (c + kCols - 1) % kCols;
					const std::size_t cR = (c + 1) % kCols;
					const float       avg = prev[r * kCols + cL] * 0.25f + cur * 0.50f + prev[r * kCols + cR] * 0.25f;
					a_ioGrid.radii[r * kCols + c] = (std::max)(cur, avg);
				}
			}
		}

		// Recompute active Z range and maxRadius from final populated rows
		std::size_t finalMinRow = kRows;
		std::size_t finalMaxRow = 0;
		float       maxR = 0.0f;
		for (std::size_t r = 0; r < kRows; ++r) {
			if (rowIsPopulated(r)) {
				finalMinRow = (std::min)(finalMinRow, r);
				finalMaxRow = (std::max)(finalMaxRow, r);
			}
			for (std::size_t c = 0; c < kCols; ++c) {
				maxR = (std::max)(maxR, a_ioGrid.radii[r * kCols + c]);
			}
		}
		if (finalMinRow > finalMaxRow || maxR < 3.0f) {
			a_ioGrid.maxRadius = maxR;
			a_ioGrid.valid = false;
			return;
		}

		a_ioGrid.activeZMin = TorsoSurfaceGrid::kZMin + static_cast<float>(finalMinRow) * TorsoSurfaceGrid::kZStep;
		a_ioGrid.activeZMax = TorsoSurfaceGrid::kZMin + static_cast<float>(finalMaxRow) * TorsoSurfaceGrid::kZStep;
		a_ioGrid.maxRadius = maxR;
		a_ioGrid.valid = true;
	}

	bool EvalTorsoSurfaceSignedDist(
		const Math::Vec3&  a_p,
		const ColliderSet& a_colliders,
		float&             a_outDist,
		Math::Vec3&        a_outNormal) noexcept
	{
		const auto& grid = a_colliders.torsoSurface;
		if (!grid.valid || !a_colliders.torsoValid || grid.maxRadius < 0.5f) {
			return false;
		}

		const Math::Vec3 rel = a_p - a_colliders.torsoOrigin;
		const float      zt = rel.Dot(a_colliders.torsoUp);
		const float      xt = rel.Dot(a_colliders.torsoRight);
		const float      yt = rel.Dot(a_colliders.torsoFwd);

		const float zClamped = std::clamp(zt, grid.activeZMin, grid.activeZMax);
		const float dzTop = (zt > grid.activeZMax) ? (zt - grid.activeZMax) : 0.0f;
		const float dzBot = (zt < grid.activeZMin) ? (grid.activeZMin - zt) : 0.0f;

		const float fz = std::clamp((zClamped - TorsoSurfaceGrid::kZMin) / TorsoSurfaceGrid::kZStep, 0.0f, static_cast<float>(TorsoSurfaceGrid::kZRows - 1));
		const auto  r0 = (std::min)(static_cast<std::size_t>(fz), TorsoSurfaceGrid::kZRows - 1);
		const auto  r1 = (std::min)(r0 + 1, TorsoSurfaceGrid::kZRows - 1);
		const float tz = fz - static_cast<float>(r0);
		const float cx = grid.centerX[r0] + (grid.centerX[r1] - grid.centerX[r0]) * tz;
		const float cy = grid.centerY[r0] + (grid.centerY[r1] - grid.centerY[r0]) * tz;

		const float dx = xt - cx;
		const float dy = yt - cy;
		const float rSq = dx * dx + dy * dy;
		const float r = std::sqrt(rSq);

		const float theta = (r > 1e-4f) ? std::atan2(dy, dx) : 0.0f;
		float       R = 0.0f, dummyCX = 0.0f, dummyCY = 0.0f;
		SampleTorsoGridBilinear(grid, zClamped, theta, R, dummyCX, dummyCY);
		if (R < 0.5f) {
			return false;
		}

		constexpr float kDTheta = 6.28318530717958647692f / static_cast<float>(TorsoSurfaceGrid::kThetaCols);
		float           rPlusT = R, rMinusT = R, rPlusZ = R, rMinusZ = R;
		SampleTorsoGridBilinear(grid, zClamped, theta + kDTheta, rPlusT, dummyCX, dummyCY);
		SampleTorsoGridBilinear(grid, zClamped, theta - kDTheta, rMinusT, dummyCX, dummyCY);
		const float zUp = (std::min)(grid.activeZMax, zClamped + TorsoSurfaceGrid::kZStep);
		const float zDn = (std::max)(grid.activeZMin, zClamped - TorsoSurfaceGrid::kZStep);
		SampleTorsoGridBilinear(grid, zUp, theta, rPlusZ, dummyCX, dummyCY);
		SampleTorsoGridBilinear(grid, zDn, theta, rMinusZ, dummyCX, dummyCY);

		const float dRdTheta = (rPlusT - rMinusT) / (2.0f * kDTheta);
		const float dZSpan = zUp - zDn;
		const float dRdZ = (dZSpan > 0.25f) ? ((rPlusZ - rMinusZ) / dZSpan) : 0.0f;

		const float erX = (r > 1e-4f) ? (dx / r) : 0.0f;
		const float erY = (r > 1e-4f) ? (dy / r) : -1.0f;
		const float etX = -erY;
		const float etY = erX;

		const float gradT = -std::clamp(dRdTheta / (std::max)(r, 2.5f), -0.80f, 0.80f);
		const float gradZ = -std::clamp(dRdZ, -0.75f, 0.75f);
		const float gradLen = std::sqrt(1.0f + gradT * gradT + gradZ * gradZ);
		const float invGradLen = 1.0f / gradLen;

		const float ntX = (erX + etX * gradT) * invGradLen;
		const float ntY = (erY + etY * gradT) * invGradLen;
		const float ntZ = gradZ * invGradLen;

		const float sdRad = (r - R) * invGradLen;
		if (dzTop > 0.0f) {
			if (sdRad <= 0.0f) {
				a_outDist = dzTop;
				a_outNormal = a_colliders.torsoUp;
			} else {
				const float d = std::hypot(sdRad, dzTop);
				const float invD = 1.0f / (std::max)(d, 1e-5f);
				const float wRad = sdRad * invD;
				const float wTop = dzTop * invD;
				a_outDist = d;
				a_outNormal = (a_colliders.torsoRight * (ntX * wRad) +
				               a_colliders.torsoFwd * (ntY * wRad) +
				               a_colliders.torsoUp * (ntZ * wRad + wTop))
				                  .Normalized();
			}
			return true;
		}
		if (dzBot > 0.0f) {
			if (sdRad <= 0.0f) {
				a_outDist = dzBot;
				a_outNormal = -a_colliders.torsoUp;
			} else {
				const float d = std::hypot(sdRad, dzBot);
				const float invD = 1.0f / (std::max)(d, 1e-5f);
				const float wRad = sdRad * invD;
				const float wBot = dzBot * invD;
				a_outDist = d;
				a_outNormal = (a_colliders.torsoRight * (ntX * wRad) +
				               a_colliders.torsoFwd * (ntY * wRad) +
				               a_colliders.torsoUp * (ntZ * wRad - wBot))
				                  .Normalized();
			}
			return true;
		}

		a_outDist = sdRad;
		a_outNormal = (a_colliders.torsoRight * ntX +
		               a_colliders.torsoFwd * ntY +
		               a_colliders.torsoUp * ntZ)
		                  .Normalized();
		return true;
	}

	bool ProjectPointOutsideTorsoSurfaceDirectional(
		Math::Vec3&        a_ioPoint,
		const ColliderSet& a_colliders,
		float              a_effectiveOffset,
		std::int8_t        a_sideHint,
		bool               a_useTorsoGuard,
		Math::Vec3*        a_outPushNormal) noexcept
	{
		const auto& grid = a_colliders.torsoSurface;
		if (!grid.valid || !a_colliders.torsoValid || grid.maxRadius < 0.5f) {
			return false;
		}

		const Math::Vec3 rel = a_ioPoint - a_colliders.torsoOrigin;
		const float      zt = rel.Dot(a_colliders.torsoUp);
		const float      pad = (std::max)(a_effectiveOffset, 0.0f) + 0.10f;
		if (zt > grid.activeZMax + pad || zt < grid.activeZMin - pad) {
			return false;
		}

		const float xt = rel.Dot(a_colliders.torsoRight);
		const float yt = rel.Dot(a_colliders.torsoFwd);
		const float zClamped = std::clamp(zt, grid.activeZMin, grid.activeZMax);
		const float dzTop = (zt > grid.activeZMax) ? (zt - grid.activeZMax) : 0.0f;
		const float dzBot = (zt < grid.activeZMin) ? (grid.activeZMin - zt) : 0.0f;

		const float fz = std::clamp((zClamped - TorsoSurfaceGrid::kZMin) / TorsoSurfaceGrid::kZStep, 0.0f, static_cast<float>(TorsoSurfaceGrid::kZRows - 1));
		const auto  r0 = (std::min)(static_cast<std::size_t>(fz), TorsoSurfaceGrid::kZRows - 1);
		const auto  r1 = (std::min)(r0 + 1, TorsoSurfaceGrid::kZRows - 1);
		const float tz = fz - static_cast<float>(r0);
		const float cx = grid.centerX[r0] + (grid.centerX[r1] - grid.centerX[r0]) * tz;
		const float cy = grid.centerY[r0] + (grid.centerY[r1] - grid.centerY[r0]) * tz;

		const float dx = xt - cx;
		const float dy = yt - cy;
		const float maxBound = grid.maxRadius + pad;
		const float rSq = dx * dx + dy * dy;
		if (rSq > maxBound * maxBound) {
			return false;
		}

		// Outside top/bottom Z cap: use exact 3D cap distance
		if (dzTop > 0.0f || dzBot > 0.0f) {
			float      sd = 0.0f;
			Math::Vec3 nrm{};
			if (!EvalTorsoSurfaceSignedDist(a_ioPoint, a_colliders, sd, nrm)) {
				return false;
			}
			const float pen = a_effectiveOffset - sd;
			if (pen <= 0.0f) {
				return false;
			}
			a_ioPoint += nrm * pen;
			if (a_outPushNormal) {
				*a_outPushNormal = nrm;
			}
			return true;
		}

		// Inside active Z band [activeZMin..activeZMax]: exact horizontal radial projection
		// (guarantees full clearance on steep backs/shoulder blades/chests with zero Z-drift or upward bunching)
		const float r = std::sqrt(rSq);
		const float theta = (r > 1e-4f) ? std::atan2(dy, dx) : ((a_sideHint > 0) ? 1.5707963f : -1.5707963f);
		float       R = 0.0f, rPlusT = 0.0f, rMinusT = 0.0f;
		SampleTorsoRadiusWithNeighbours(grid, zClamped, theta, R, rPlusT, rMinusT);
		if (R < 0.5f) {
			return false;
		}

		constexpr float kDTheta = 6.28318530717958647692f / static_cast<float>(TorsoSurfaceGrid::kThetaCols);
		const float     dRdTheta = (rPlusT - rMinusT) / (2.0f * kDTheta);

		const float erX = (r > 1e-4f) ? (dx / r) : 0.0f;
		const float erY = (r > 1e-4f) ? (dy / r) : ((a_sideHint > 0) ? 1.0f : -1.0f);
		const float etX = -erY;
		const float etY = erX;

		const float gradT = -std::clamp(dRdTheta / (std::max)(R, 2.5f), -0.75f, 0.75f);
		const float gradLen2D = std::sqrt(1.0f + gradT * gradT);
		const float invGrad2D = 1.0f / gradLen2D;

		const float sd2D = (r - R) * invGrad2D;
		const float pen2D = a_effectiveOffset - sd2D;
		const float radPen = (R + a_effectiveOffset) - r;
		if (pen2D <= 0.0f && radPen <= 0.0f) {
			return false;
		}

		const float hX = (erX + etX * gradT) * invGrad2D;
		const float hY = (erY + etY * gradT) * invGrad2D;
		const Math::Vec3 hNrm = (a_colliders.torsoRight * hX + a_colliders.torsoFwd * hY).Normalized();

		Math::Vec3 horizTarget = a_ioPoint;
		Math::Vec3 horizNrm = hNrm;
		bool       handledWrongSide = false;

		if (a_useTorsoGuard && a_sideHint != 0) {
			const float nDotF = hY;
			const float wrongComp = (a_sideHint < 0) ? nDotF : -nDotF;
			if (wrongComp > 0.0f) {
				handledWrongSide = true;
				const Math::Vec3 preferDir = (a_sideHint < 0) ? -a_colliders.torsoFwd : a_colliders.torsoFwd;
				const float      latSign = (hX >= 0.0f) ? 1.0f : -1.0f;
				const Math::Vec3 slideDir = (std::abs(hX) > 1e-3f) ? (a_colliders.torsoRight * latSign) : preferDir;
				const float      proj = (std::max)(0.50f, std::abs(hX));
				const float      pushNeed = (std::max)(pen2D, radPen * (std::min)(gradLen2D, 1.25f));
				const Math::Vec3 slidePt = a_ioPoint + slideDir * (pushNeed / proj);

				if (wrongComp <= 0.45f || a_effectiveOffset < 0.0f) {
					horizTarget = slidePt;
					horizNrm = slideDir;
				} else {
					// Deep cross-over onto wrong side of torso shell: smoothly blend into allowed-side exit
					const float exitYSign = (a_sideHint < 0) ? -1.0f : 1.0f;
					const float dirX = dx * 0.35f;
					const float dirY = exitYSign * (std::max)(std::abs(dy), 3.0f);
					const float dLen = std::hypot(dirX, dirY);
					const float ux = dirX / (std::max)(dLen, 1e-4f);
					const float uy = dirY / (std::max)(dLen, 1e-4f);
					float       rExit = 0.0f, dCX = 0.0f, dCY = 0.0f;
					SampleTorsoGridBilinear(grid, zClamped, std::atan2(uy, ux), rExit, dCX, dCY);
					const float      targetR = (std::max)(rExit, 1.5f) + (std::max)(a_effectiveOffset, 0.1f);
					const float      newXT = cx + ux * targetR;
					const float      newYT = cy + uy * targetR;
					const Math::Vec3 exitPt = a_colliders.torsoOrigin +
					                          a_colliders.torsoRight * newXT +
					                          a_colliders.torsoFwd * newYT +
					                          a_colliders.torsoUp * zt;
					const float tBlend = std::clamp((wrongComp - 0.45f) / 0.20f, 0.0f, 1.0f);
					const float wExit = tBlend * tBlend * (3.0f - 2.0f * tBlend);
					horizTarget = slidePt * (1.0f - wExit) + exitPt * wExit;
					const Math::Vec3 exitN = (a_colliders.torsoRight * ux + a_colliders.torsoFwd * uy).Normalized();
					horizNrm = (slideDir * (1.0f - wExit) + exitN * wExit).Normalized();
				}
			}
		}

		if (!handledWrongSide) {
			// Step guarantees both perpendicular clearance >= effectiveOffset AND r_new >= R + effectiveOffset in 1 pass
			const float step = (r < R)
			                       ? (std::max)(pen2D, radPen * (std::min)(gradLen2D, 1.25f))
			                       : (std::max)(pen2D, radPen);
			horizTarget = a_ioPoint + hNrm * step;
			horizNrm = hNrm;
		}

		// Smooth top-rim corner bevel within 2.8u of activeZMax: avoids both the shelf discontinuity across
		// dzTop == 0 and hyperbolic ray-slope spikes near wTop -> 0. Moves linearly along the outer corner
		// perimeter (top cap -> outer corner -> side wall), guaranteeing strict outside clearance at every
		// point while leaving deep back/torso rows (topDist >= 2.8) purely horizontal with exact zero Z-shift.
		const Math::Vec3 horizDelta = horizTarget - a_ioPoint;
		const float      horizDist = horizDelta.Length();
		const float      topDist = grid.activeZMax - zt;
		constexpr float  kTopCapBand = 2.8f;
		if (topDist < kTopCapBand && a_effectiveOffset >= 0.0f && horizDist > 1e-5f) {
			const float tTop = topDist + a_effectiveOffset;
			const float zWeight = 1.0f - std::clamp(topDist / kTopCapBand, 0.0f, 1.0f);
			const float rWeight = SmoothStep(-a_effectiveOffset, 0.25f, R - r);
			const float ratioWeight = SmoothStep(0.45f, 1.15f, horizDist / (std::max)(tTop, 0.05f));
			const float wTop = zWeight * rWeight * ratioWeight;
			if (wTop > 1e-4f) {
				const float      s = 1.0f - wTop;
				const Math::Vec3 bevelTarget = (s <= 0.5f)
				                                   ? (a_ioPoint + a_colliders.torsoUp * tTop + horizDelta * (s * 2.0f))
				                                   : (horizTarget + a_colliders.torsoUp * (tTop * (1.0f - (s - 0.5f) * 2.0f)));
				const Math::Vec3 pushVec = bevelTarget - a_ioPoint;
				const float      pushLen = pushVec.Length();
				a_ioPoint = bevelTarget;
				if (a_outPushNormal) {
					*a_outPushNormal = (pushLen > 1e-5f) ? (pushVec * (1.0f / pushLen)) : a_colliders.torsoUp;
				}
				return true;
			}
		}

		a_ioPoint = horizTarget;
		if (a_outPushNormal) {
			*a_outPushNormal = horizNrm;
		}
		return true;
	}

	bool ProjectPointOutsideCapsuleDirectional(
		Math::Vec3&            a_ioPoint,
		const CapsuleCollider& a_cap,
		float                  a_effectiveOffset,
		std::int8_t            a_sideHint,
		bool                   a_useTorsoGuard,
		const Math::Vec3&      a_torsoFwd,
		Math::Vec3*            a_outPushNormal) noexcept
	{
		const Math::Vec3 closest = ClosestPointOnSegment(a_ioPoint, a_cap.a, a_cap.b);
		const Math::Vec3 diff = a_ioPoint - closest;
		const float      len = diff.Length();
		const float      sd = len - a_cap.radius;
		const float      pen = a_effectiveOffset - sd;
		if (pen <= 0.0f) {
			return false;
		}

		Math::Vec3 nrm{};
		if (len > 1e-5f) {
			nrm = diff * (1.0f / len);
		} else if (a_useTorsoGuard && a_sideHint != 0) {
			nrm = (a_sideHint < 0) ? -a_torsoFwd : a_torsoFwd;
		} else {
			const Math::Vec3 axis = (a_cap.b - a_cap.a).Normalized();
			const Math::Vec3 ref = (std::abs(axis.y) < 0.8f) ? Math::Vec3{ 0.0f, 1.0f, 0.0f } : Math::Vec3{ 1.0f, 0.0f, 0.0f };
			nrm = axis.Cross(ref).Normalized();
		}

		if (a_useTorsoGuard && a_sideHint != 0) {
			const float nDotF = nrm.Dot(a_torsoFwd);
			const float wrongComp = (a_sideHint < 0) ? nDotF : -nDotF;
			if (wrongComp > 0.0f) {
				const Math::Vec3 preferDir = (a_sideHint < 0) ? -a_torsoFwd : a_torsoFwd;
				const Math::Vec3 slide = nrm - a_torsoFwd * nDotF;
				const float      slideLen = slide.Length();
				const Math::Vec3 slideDir = (slideLen > 1e-4f) ? (slide * (1.0f / slideLen)) : preferDir;
				const float      proj = (std::max)(0.50f, nrm.Dot(slideDir));
				const Math::Vec3 slidePt = a_ioPoint + slideDir * (pen / proj);

				if (wrongComp <= 0.45f || a_effectiveOffset < 0.0f) {
					a_ioPoint = slidePt;
					if (a_outPushNormal) {
						*a_outPushNormal = slideDir;
					}
					return true;
				}

				// Deep cross-over past capsule centerline onto the wrong side: smoothly blend into allowed-side exit
				const Math::Vec3 lat = diff - a_torsoFwd * diff.Dot(a_torsoFwd);
				const Math::Vec3 latDir = (lat.LengthSq() > 1e-4f) ? lat.Normalized() : Math::Vec3{};
				const Math::Vec3 exitDir = (preferDir * 0.85f + latDir * 0.35f).Normalized();

				const float      R = (std::max)(a_cap.radius + a_effectiveOffset, 0.1f);
				const float      b = diff.Dot(exitDir);
				const float      c = diff.LengthSq() - R * R;
				const float      disc = (std::max)(0.0f, b * b - c);
				const float      t = (std::max)(0.0f, -b + std::sqrt(disc));
				const Math::Vec3 exitPt = a_ioPoint + exitDir * t;

				const float tBlend = std::clamp((wrongComp - 0.45f) / 0.20f, 0.0f, 1.0f);
				const float wExit = tBlend * tBlend * (3.0f - 2.0f * tBlend);
				a_ioPoint = slidePt * (1.0f - wExit) + exitPt * wExit;
				// Guarantee surface clearance when blending mid-transition
				const Math::Vec3 cl2 = ClosestPointOnSegment(a_ioPoint, a_cap.a, a_cap.b);
				const Math::Vec3 d2 = a_ioPoint - cl2;
				const float      l2 = d2.Length();
				if (l2 < R && l2 > 1e-5f) {
					a_ioPoint += d2 * ((R - l2) / l2);
				}
				if (a_outPushNormal) {
					*a_outPushNormal = (slideDir * (1.0f - wExit) + exitDir * wExit).Normalized();
				}
				return true;
			}
		}

		a_ioPoint += nrm * pen;
		if (a_outPushNormal) {
			*a_outPushNormal = nrm;
		}
		return true;
	}

	bool ProjectPointOutsideCapsuleSmooth(
		Math::Vec3&            a_ioPoint,
		const CapsuleCollider& a_cap,
		float                  a_effectiveOffset,
		float                  a_sideStrength,
		bool                   a_useTorsoGuard,
		const Math::Vec3&      a_torsoFwd,
		const Math::Vec3&      a_torsoRight,
		const Math::Vec3&      a_torsoOrigin,
		Math::Vec3*            a_outPushNormal) noexcept
	{
		const Math::Vec3 closest = ClosestPointOnSegment(a_ioPoint, a_cap.a, a_cap.b);
		const Math::Vec3 diff = a_ioPoint - closest;
		const float      len = diff.Length();
		const float      R = a_cap.radius + a_effectiveOffset;
		const float      pen = R - len;
		if (pen <= 0.0f) {
			return false;
		}

		const Math::Vec3 capMid = (a_cap.a + a_cap.b) * 0.5f;
		const Math::Vec3 outLat = ((capMid - a_torsoOrigin).Dot(a_torsoRight) >= 0.0f) ? a_torsoRight : -a_torsoRight;

		Math::Vec3 nrm{};
		if (len > 1e-5f) {
			nrm = diff * (1.0f / len);
		} else if (a_useTorsoGuard) {
			const Math::Vec3 fallback = outLat * 0.5f + a_torsoFwd * std::clamp(a_sideStrength, -1.0f, 1.0f);
			nrm = (fallback.LengthSq() > 1e-6f) ? fallback.Normalized() : outLat;
		} else {
			nrm = outLat;
		}

		// Gently steer away from the wrong coronal side without ever flipping hemispheres at pen -> 0
		// (dot(nrm, pushDir) >= 0.75 => displacement <= 1.33 * pen -> 0 continuously across surface).
		Math::Vec3  pushDir = nrm;
		const float absSide = std::clamp(std::abs(a_sideStrength), 0.0f, 1.0f);
		if (a_useTorsoGuard && absSide > 1e-3f && a_effectiveOffset >= 0.0f) {
			const float nDotF = nrm.Dot(a_torsoFwd);
			const float wrongComp = (a_sideStrength < 0.0f) ? nDotF : -nDotF;
			if (wrongComp > 0.0f) {
				const float depthT = std::clamp(pen / (std::max)(R * 0.4f, 0.5f), 0.0f, 1.0f);
				const float rem = (std::min)(0.55f, absSide * (0.25f + 0.30f * depthT));
				const Math::Vec3 slide = nrm - a_torsoFwd * (nDotF * rem);
				const float      slideLen = slide.Length();
				if (slideLen > 0.65f) {
					pushDir = slide * (1.0f / slideLen);
				}
			}
		}

		const float proj = (std::max)(0.75f, nrm.Dot(pushDir));
		a_ioPoint += pushDir * (pen / proj);

		// Guarantee exact clearance >= a_effectiveOffset in 1 pass
		const Math::Vec3 cl2 = ClosestPointOnSegment(a_ioPoint, a_cap.a, a_cap.b);
		const Math::Vec3 d2 = a_ioPoint - cl2;
		const float      l2 = d2.Length();
		if (l2 < R && l2 > 1e-5f) {
			a_ioPoint += d2 * ((R - l2) / l2);
		}
		if (a_outPushNormal) {
			*a_outPushNormal = pushDir;
		}
		return true;
	}

	namespace
	{
		// Sorts the edges of a mesh into pieces that share no vertex (EdgeRelaxScratch::Piece).
		void SortEdgesIntoPieces(const std::vector<Analysis::MeshEdge>& a_edges, std::size_t a_verts, EdgeRelaxScratch& a_scratch)
		{
			constexpr std::uint32_t kNone = 0xFFFFFFFFu;
			constexpr std::size_t   kSmallest = 256;  // edges: fewer are not worth handing to another core
			auto&                   S = a_scratch;

			std::vector<std::uint32_t> root(a_verts);
			std::iota(root.begin(), root.end(), 0u);
			const auto find = [&](std::uint32_t a_v) {
				while (root[a_v] != a_v) {
					a_v = root[a_v] = root[root[a_v]];
				}
				return a_v;
			};
			const auto valid = [&](const Analysis::MeshEdge& a_e) { return a_e.u < a_verts && a_e.v < a_verts; };
			for (const auto& e : a_edges) {
				if (valid(e)) {
					const auto a = find(e.u), b = find(e.v);
					root[(std::max)(a, b)] = (std::min)(a, b);
				}
			}

			std::vector<std::uint32_t> count(a_verts, 0);  // edges, at the root of what they connect
			for (const auto& e : a_edges) {
				if (valid(e)) {
					++count[find(e.u)];
				}
			}
			S.pieces.clear();
			S.pieceOf.assign(a_verts, kNone);
			std::vector<std::uint32_t> sizes;
			for (std::uint32_t v = 0; v < a_verts; ++v) {
				const auto r = find(v);  // never after v
				if (r == v && count[v] > 0) {
					if (sizes.empty() || sizes.back() >= kSmallest) {
						sizes.push_back(0);
					}
					sizes.back() += count[v];
					S.pieceOf[v] = static_cast<std::uint32_t>(sizes.size() - 1);
				}
				S.pieceOf[v] = S.pieceOf[r];
			}
			std::uint32_t at = 0;
			for (const auto size : sizes) {
				auto& piece = S.pieces.emplace_back();
				piece.firstEdge = piece.endEdge = at;
				at = (at + size + 63u) & ~63u;
			}
			S.edges.assign(at, {});
			for (const auto& e : a_edges) {
				if (valid(e)) {
					S.edges[S.pieces[S.pieceOf[e.u]].endEdge++] = e;
				}
			}

			S.adjStart.assign(a_verts + 1, 0);
			const auto each = [&](auto&& a_do) {
				for (const auto& piece : S.pieces) {
					for (std::uint32_t ei = piece.firstEdge; ei < piece.endEdge; ++ei) {
						a_do(S.edges[ei].u, ei);
						if (S.edges[ei].v != S.edges[ei].u) {
							a_do(S.edges[ei].v, ei);
						}
					}
				}
			};
			each([&](std::uint32_t a_v, std::uint32_t) { ++S.adjStart[a_v + 1]; });
			std::partial_sum(S.adjStart.begin(), S.adjStart.end(), S.adjStart.begin());
			S.adjList.resize(S.adjStart[a_verts]);
			std::vector<std::uint32_t> fill(S.adjStart.begin(), S.adjStart.end() - 1);
			each([&](std::uint32_t a_v, std::uint32_t a_ei) { S.adjList[fill[a_v]++] = a_ei; });

			S.vertMark.assign(a_verts, 0);
			S.markStamp = 0;
			S.passMark.assign(a_verts, 0);
			S.passStamp = 0;
			S.movedFlag.assign(a_verts, 0);
			S.restZt.assign(a_verts, 0.0f);
			S.arcNudge.assign(a_verts, 0.0f);
			S.arcDir.assign(a_verts, Math::Vec3{});
			S.activeBits.assign(at / 64, 0);
			S.curBits.assign(at / 64, 0);
			S.nextBits.assign(at / 64, 0);
		}
	}

	bool RelaxCollisionEdgeStretch(
		std::vector<Math::Vec3>&               a_ioHeadPos,
		const std::vector<Math::Vec3>&         a_restHeadPos,
		const std::vector<float>&              a_mobility,
		const std::vector<float>&              a_sideStrength,
		const std::vector<Analysis::MeshEdge>& a_edges,
		const std::vector<std::uint8_t>&       a_collidedFlags,
		const Math::Vec3&                      a_torsoOrigin,
		const Math::Vec3&                      a_torsoFwd,
		const Math::Vec3&                      a_torsoRight,
		const Math::Vec3&                      a_torsoUp,
		ReprojectVertexFn                      a_reprojectFn,
		void*                                  a_reprojectCtx,
		EdgeRelaxScratch&                      a_scratch,
		int                                    a_maxPasses)
	{
		const std::size_t n = a_ioHeadPos.size();
		if (n == 0 || a_edges.empty() || a_restHeadPos.size() != n ||
		    a_mobility.size() != n || a_collidedFlags.size() != n || a_maxPasses <= 0) {
			a_scratch.movedVerts.clear();
			return false;
		}

		const std::size_t edgeCount = a_edges.size();
		auto&             S = a_scratch;

		// Sorted into pieces only when the edge list changes.
		const auto edgeSignature = [&]() noexcept {
			std::uint64_t     h = 1469598103934665603ull;
			const std::size_t probes[3] = { 0, edgeCount / 2, edgeCount - 1 };
			for (const std::size_t p : probes) {
				h = (h ^ a_edges[p].u) * 1099511628211ull;
				h = (h ^ a_edges[p].v) * 1099511628211ull;
				h = (h ^ std::bit_cast<std::uint32_t>(a_edges[p].restLen)) * 1099511628211ull;
			}
			return h;
		};
		const std::uint64_t sig = edgeSignature();
		if (S.adjEdgesKey != a_edges.data() || S.adjEdgeCount != edgeCount || S.adjVertCount != n || S.adjSignature != sig) {
			S.adjEdgesKey = a_edges.data();
			S.adjEdgeCount = edgeCount;
			S.adjVertCount = n;
			S.adjSignature = sig;
			SortEdgesIntoPieces(a_edges, n, S);
		}
		if (++S.markStamp == 0) {
			std::fill(S.vertMark.begin(), S.vertMark.end(), 0u);
			S.markStamp = 1;
		}
		if (S.passStamp > 0xFFFF0000u) {
			std::fill(S.passMark.begin(), S.passMark.end(), 0u);
			S.passStamp = 0;
		}
		const std::uint32_t stamp = S.markStamp;
		const std::uint32_t passBase = S.passStamp + 1;
		S.passStamp += static_cast<std::uint32_t>(a_maxPasses) + 1;

		S.movedVerts.clear();
		for (const std::uint32_t p : S.busy) {
			if (p < S.pieces.size()) {
				S.pieces[p].pushed.clear();
			}
		}
		S.busy.clear();
		std::size_t pushedCount = 0;
		for (std::uint32_t i = 0; i < static_cast<std::uint32_t>(n); ++i) {
			if (a_collidedFlags[i] && S.pieceOf[i] < S.pieces.size()) {
				auto& pushed = S.pieces[S.pieceOf[i]].pushed;
				if (pushed.empty()) {
					S.busy.push_back(S.pieceOf[i]);
				}
				pushed.push_back(i);
				++pushedCount;
			}
		}

		const bool hasSide = (a_sideStrength.size() == n);
		const auto relaxPiece = [&](std::uint32_t a_piece) {
			auto&             P = S.pieces[a_piece];
			const std::size_t firstWord = P.firstEdge / 64;
			const std::size_t endWord = (static_cast<std::size_t>(P.endEdge) + 63) / 64;
			P.movedVerts.clear();
			P.ringVerts.clear();

			// A collision push stretches the edges at the pushed vertices before any other, so the relax grows from the
			// pushed vertices that have an over-stretched edge. On dense hair most of a contact patch is pushed out
			// evenly and keeps its edge lengths; growing rings from all of it would make the relax walk the whole patch
			// for a few torn spots. When no pushed vertex has an over-stretched edge there is nothing to relax.
			// Each one kept is marked as part of this relax.
			for (const std::uint32_t s : P.pushed) {
				for (std::uint32_t k = S.adjStart[s]; k < S.adjStart[s + 1]; ++k) {
					const auto& e = S.edges[S.adjList[k]];
					const float thresh = e.restLen * 1.25f;
					if ((a_ioHeadPos[e.v] - a_ioHeadPos[e.u]).LengthSq() > thresh * thresh) {
						S.vertMark[s] = stamp;
						P.ringVerts.push_back(s);
						break;
					}
				}
			}
			if (P.ringVerts.empty()) {
				return;
			}

			// Three rings of neighbours around those vertices (breadth-first: only the new ring expands).
			std::size_t frontierBegin = 0;
			for (int ring = 0; ring < 3; ++ring) {
				const std::size_t frontierEnd = P.ringVerts.size();
				for (std::size_t k = frontierBegin; k < frontierEnd; ++k) {
					const std::uint32_t v = P.ringVerts[k];
					for (std::uint32_t a = S.adjStart[v]; a < S.adjStart[v + 1]; ++a) {
						const auto& e = S.edges[S.adjList[a]];
						if (S.vertMark[e.u] != stamp) {
							S.vertMark[e.u] = stamp;
							P.ringVerts.push_back(e.u);
						}
						if (S.vertMark[e.v] != stamp) {
							S.vertMark[e.v] = stamp;
							P.ringVerts.push_back(e.v);
						}
					}
				}
				frontierBegin = frontierEnd;
			}

			// Edges touching the rings with at least one movable end, as a bitset over the edge list: walking its set
			// bits visits them in mesh order (the passes below are order-dependent, like a full sweep of the list).
			for (std::size_t w = firstWord; w < endWord; ++w) {
				S.activeBits[w] = S.curBits[w] = S.nextBits[w] = 0;
			}
			for (const std::uint32_t v : P.ringVerts) {
				for (std::uint32_t a = S.adjStart[v]; a < S.adjStart[v + 1]; ++a) {
					const std::uint32_t ei = S.adjList[a];
					const std::uint64_t bit = 1ull << (ei & 63u);
					if (S.activeBits[ei >> 6] & bit) {
						continue;
					}
					const auto& e = S.edges[ei];
					if (a_mobility[e.u] <= 1e-4f && a_mobility[e.v] <= 1e-4f) {
						continue;
					}
					S.activeBits[ei >> 6] |= bit;
				}
			}

			bool anyStretched = false;
			for (std::size_t w = firstWord; w < endWord && !anyStretched; ++w) {
				for (std::uint64_t bits = S.activeBits[w]; bits != 0; bits &= bits - 1) {
					const auto& e = S.edges[(w << 6) + static_cast<std::size_t>(std::countr_zero(bits))];
					const float curSq = (a_ioHeadPos[e.v] - a_ioHeadPos[e.u]).LengthSq();
					const float thresh = e.restLen * 1.30f;
					if (curSq > thresh * thresh) {
						anyStretched = true;
						break;
					}
				}
			}

			if (!anyStretched) {
				return;
			}

			P.activeVerts.clear();
			for (const std::uint32_t v : P.ringVerts) {
				if (a_mobility[v] > 1e-4f) {
					P.activeVerts.push_back(v);
				}
			}
			// Only the entries this relax can touch are reset.
			for (std::size_t w = firstWord; w < endWord; ++w) {
				for (std::uint64_t bits = S.activeBits[w]; bits != 0; bits &= bits - 1) {
					const auto& e = S.edges[(w << 6) + static_cast<std::size_t>(std::countr_zero(bits))];
					S.movedFlag[e.u] = 0;
					S.movedFlag[e.v] = 0;
					S.arcNudge[e.u] = 0.0f;
					S.arcNudge[e.v] = 0.0f;
				}
			}
			for (const std::uint32_t i : P.activeVerts) {
				S.movedFlag[i] = 0;
				S.arcNudge[i] = 0.0f;
				S.restZt[i] = (a_restHeadPos[i] - a_torsoOrigin).Dot(a_torsoUp);
			}

			// Pass bookkeeping. Pass 0 measures every active edge. A later pass measures an edge only when it was still
			// stretched last time, or when one of its vertices moved after it was measured: any other edge has the
			// length it had then, which was within bounds, so skipping it changes nothing.
			P.nudged.clear();
			constexpr std::uint32_t kEndOfPass = 0xFFFFFFFFu;

			float prevExcess = 0.0f;

			for (int pass = 0; pass < a_maxPasses; ++pass) {
				bool                passStretched = false;
				bool                anyArcNudge = false;
				const std::uint32_t curStamp = passBase + static_cast<std::uint32_t>(pass);
				// A vertex moved while edge a_at was handled: its edges later in this sweep are measured in this pass
				// (pass 0 measures them all anyway), the ones already behind, and all of them when the move comes
				// after the sweep, in the next pass.
				const auto touchVertex = [&](std::uint32_t a_v, std::uint32_t a_at) noexcept {
					for (std::uint32_t a = S.adjStart[a_v]; a < S.adjStart[a_v + 1]; ++a) {
						const std::uint32_t j = S.adjList[a];
						const std::uint64_t bit = 1ull << (j & 63u);
						if (a_at != kEndOfPass && j > a_at) {
							if (pass > 0) {
								S.curBits[j >> 6] |= bit;
							}
						} else {
							S.nextBits[j >> 6] |= bit;
						}
					}
				};
				// Only ring vertices are put back and reported (an edge's far end outside the rings moves, but is
				// neither re-projected nor written).
				const auto markPassMoved = [&](std::uint32_t a_v) {
					if (S.vertMark[a_v] == stamp && S.passMark[a_v] != curStamp) {
						S.passMark[a_v] = curStamp;
						P.passMoved.push_back(a_v);
					}
				};
				P.passMoved.clear();
				for (const std::uint32_t v : P.nudged) {
					S.arcNudge[v] = 0.0f;
				}
				P.nudged.clear();

				const auto relaxEdge = [&](std::uint32_t ei) {
					const auto&      e = S.edges[ei];
					const Math::Vec3 pu = a_ioHeadPos[e.u];
					const Math::Vec3 pw = a_ioHeadPos[e.v];
					const Math::Vec3 d = pw - pu;
					const float      ln = d.Length();
					const float      maxL = e.restLen * 1.25f;
					if (ln <= maxL || ln <= 1e-5f) {
						return;
					}
					passStretched = true;
					S.nextBits[ei >> 6] |= 1ull << (ei & 63u);  // a correction only takes 85% of the excess

					const float sAvg = hasSide ? (0.5f * (a_sideStrength[e.u] + a_sideStrength[e.v])) : 0.0f;
					const float dz = S.restZt[e.u] - S.restZt[e.v];
					float       bias = std::clamp(dz * 0.35f, -0.40f, 0.40f);

					// Break antipodal shoulder/pauldron saddle deadlocks toward the allowed coronal side & outward lateral
					const bool severeAntipodal = (ln > e.restLen * 2.0f) && ((ln - e.restLen) > 1.8f);
					if (std::abs(bias) < 0.15f || severeAntipodal) {
						const float fu = (pu - a_torsoOrigin).Dot(a_torsoFwd) * sAvg;
						const float fw = (pw - a_torsoOrigin).Dot(a_torsoFwd) * sAvg;
						const float lu = std::abs((pu - a_torsoOrigin).Dot(a_torsoRight));
						const float lw = std::abs((pw - a_torsoOrigin).Dot(a_torsoRight));
						const float scoreDiff = (fu - fw) * 0.50f + (lu - lw) * 0.25f;
						const float corBias = std::clamp(scoreDiff * 0.18f, -0.38f, 0.38f);
						bias = severeAntipodal ? corBias : (bias * 0.4f + corBias * 0.6f);
					}

					const float wu = a_mobility[e.u] * (0.50f - bias);
					const float ww = a_mobility[e.v] * (0.50f + bias);
					const float wSum = wu + ww;
					if (wSum <= 1e-4f) {
						return;
					}

					const float      corr = (ln - maxL) * 0.85f / (ln * wSum);
					const Math::Vec3 du = d * (corr * wu);
					const Math::Vec3 dw = d * (corr * ww);
					a_ioHeadPos[e.u] += du;
					a_ioHeadPos[e.v] -= dw;
					touchVertex(e.u, ei);
					touchVertex(e.v, ei);

					if (severeAntipodal && pass + 1 < a_maxPasses) {
						// Record a single capped per-vertex arc lift (MAX, never summed across incident edges!)
						// so antipodally-split vertices slide smoothly onto the same hemisphere without overshooting.
						const Math::Vec3 restMid = (a_restHeadPos[e.u] + a_restHeadPos[e.v]) * 0.5f;
						const float      latSign = ((restMid - a_torsoOrigin).Dot(a_torsoRight) >= 0.0f) ? 1.0f : -1.0f;
						const Math::Vec3 arcRaw = a_torsoFwd * (sAvg * 0.85f) + a_torsoRight * (latSign * 0.55f) + a_torsoUp * 0.25f;
						const Math::Vec3 arcDir = (arcRaw.LengthSq() > 1e-6f) ? arcRaw.Normalized() : a_torsoUp;
						const float      nudge = (std::min)(2.8f, (ln - maxL) * 0.30f);
						const auto recordNudge = [&](std::uint32_t a_v) {
							if (a_mobility[a_v] > 1e-4f && nudge > S.arcNudge[a_v]) {
								if (S.arcNudge[a_v] == 0.0f && S.vertMark[a_v] == stamp) {
									P.nudged.push_back(a_v);
								}
								S.arcNudge[a_v] = nudge;
								S.arcDir[a_v] = arcDir;
								anyArcNudge = true;
							}
						};
						recordNudge(e.u);
						recordNudge(e.v);
					}

					if (wu > 1e-4f) {
						S.movedFlag[e.u] = 1;
						markPassMoved(e.u);
					}
					if (ww > 1e-4f) {
						S.movedFlag[e.v] = 1;
						markPassMoved(e.v);
					}
				};

				if (pass == 0) {
					for (std::size_t w = firstWord; w < endWord; ++w) {
						for (std::uint64_t bits = S.activeBits[w]; bits != 0; bits &= bits - 1) {
							relaxEdge(static_cast<std::uint32_t>((w << 6) + static_cast<std::size_t>(std::countr_zero(bits))));
						}
					}
				} else {
					// Edges flagged for this pass, in order; one handled here can flag a later one in the same word.
					for (std::size_t w = firstWord; w < endWord; ++w) {
						std::uint64_t bits = S.curBits[w] & S.activeBits[w];
						while (bits != 0) {
							const int b = std::countr_zero(bits);
							relaxEdge(static_cast<std::uint32_t>((w << 6) + static_cast<std::size_t>(b)));
							const std::uint64_t above = (b == 63) ? 0ull : (~0ull << (b + 1));
							bits = S.curBits[w] & S.activeBits[w] & above;
						}
					}
				}

				if (!passStretched) {
					break;
				}

				if (anyArcNudge) {
					for (const std::uint32_t v : P.nudged) {
						const float nudge = S.arcNudge[v];
						if (nudge > 1e-4f) {
							a_ioHeadPos[v] += S.arcDir[v] * (nudge * a_mobility[v]);
							S.movedFlag[v] = 1;
							markPassMoved(v);
							touchVertex(v, kEndOfPass);
						}
					}
				}

				// Put the vertices this pass moved back outside the colliders (one put back earlier and not moved since
				// is still outside).
				if (a_reprojectFn) {
					for (const std::uint32_t v : P.passMoved) {
						const Math::Vec3 before = a_ioHeadPos[v];
						a_reprojectFn(a_reprojectCtx, v, a_ioHeadPos[v]);
						const Math::Vec3& after = a_ioHeadPos[v];
						if (after.x != before.x || after.y != before.y || after.z != before.z) {
							touchVertex(v, kEndOfPass);
						}
					}
				}

				// Stop once the relax and the re-projection have settled against each other. The edges the next pass
				// would measure hold all the stretch left; when this pass took less than a tenth off it (an edge pulled
				// in and the collider pushing it back out), more passes would only repeat that. A pass that lifted
				// vertices along the arc always gets the next pass to smooth them in. Every pass ends re-projected, so
				// stopping early never leaves a vertex inside a collider.
				if (pass + 1 < a_maxPasses) {
					float excess = 0.0f;
					for (std::size_t w = firstWord; w < endWord; ++w) {
						for (std::uint64_t bits = S.nextBits[w] & S.activeBits[w]; bits != 0; bits &= bits - 1) {
							const auto& e = S.edges[(w << 6) + static_cast<std::size_t>(std::countr_zero(bits))];
							const float maxL = e.restLen * 1.25f;
							const float curSq = (a_ioHeadPos[e.v] - a_ioHeadPos[e.u]).LengthSq();
							if (curSq > maxL * maxL) {
								excess += std::sqrt(curSq) - maxL;
							}
						}
					}
					if (excess <= 0.0f || (!anyArcNudge && pass > 0 && excess > prevExcess * 0.9f)) {
						break;
					}
					prevExcess = excess;
				}

				// The next pass measures what this one flagged.
				for (std::size_t w = firstWord; w < endWord; ++w) {
					S.curBits[w] = std::exchange(S.nextBits[w], 0ull);
				}
			}

			for (const std::uint32_t v : P.activeVerts) {
				if (S.movedFlag[v]) {
					P.movedVerts.push_back(v);
				}
			}
		};
		// Handing the pieces to other cores costs about as much as relaxing a few dozen vertices.
		constexpr std::size_t kParallelFrom = 128;
		if (pushedCount >= kParallelFrom && S.busy.size() > 1) {
			std::for_each(std::execution::par, S.busy.begin(), S.busy.end(), relaxPiece);
		} else {
			std::for_each(S.busy.begin(), S.busy.end(), relaxPiece);
		}
		for (const std::uint32_t p : S.busy) {
			S.movedVerts.insert(S.movedVerts.end(), S.pieces[p].movedVerts.begin(), S.pieces[p].movedVerts.end());
		}
		return !S.movedVerts.empty();
	}

	bool ProjectPointToTorsoCoronalSide(
		Math::Vec3&       a_ioPoint,
		std::int8_t       a_sideHint,
		float             a_restTorsoFwd,
		float             a_maxForwardSwing,
		const Math::Vec3& a_torsoOrigin,
		const Math::Vec3& a_torsoFwd,
		Math::Vec3*       a_outPushNormal) noexcept
	{
		if (a_sideHint == 0) {
			return false;
		}
		const float fwdCoord = (a_ioPoint - a_torsoOrigin).Dot(a_torsoFwd);
		if (a_sideHint < 0) {
			const float maxAllowed = (std::min)(0.25f, a_restTorsoFwd + a_maxForwardSwing);
			if (fwdCoord > maxAllowed) {
				a_ioPoint -= a_torsoFwd * (fwdCoord - maxAllowed);
				if (a_outPushNormal) {
					*a_outPushNormal = -a_torsoFwd;
				}
				return true;
			}
		} else {
			const float minAllowed = (std::max)(-0.25f, a_restTorsoFwd - a_maxForwardSwing);
			if (fwdCoord < minAllowed) {
				a_ioPoint += a_torsoFwd * (minAllowed - fwdCoord);
				if (a_outPushNormal) {
					*a_outPushNormal = a_torsoFwd;
				}
				return true;
			}
		}
		return false;
	}

	HeadgearOverride BuildHeadgearOverrideFromPose(
		const std::vector<FittedMesh>& a_meshes,
		bool                           a_isHoodMode,
		bool                           a_hasHelmetShell,
		const EllipsoidCollider&       a_helmetShell,
		float                          a_helmetRimMinZ)
	{
		HeadgearOverride ov;
		if (a_meshes.empty()) {
			return ov;
		}
		const auto& chains = a_meshes.front().asset->chains;
		ov.active = !chains.empty();
		ov.isHoodMode = a_isHoodMode;
		ov.hasHelmetShell = a_hasHelmetShell && a_helmetShell.valid;
		ov.helmetShell = a_helmetShell;
		ov.helmetRimMinZ = a_helmetRimMinZ;

		const std::size_t chainCount = chains.size();
		ov.chainNodePins.resize(chainCount);
		ov.chainFittedRestNodes.resize(chainCount);

		std::vector<std::vector<float>>      wSums(chainCount);
		std::vector<std::vector<float>>      pinAccums(chainCount);
		std::vector<std::vector<Math::Vec3>> deltaAccums(chainCount);

		for (std::size_t c = 0; c < chainCount; ++c) {
			const std::size_t n = chains[c].restNodes.size();
			ov.chainNodePins[c].assign(n, 0.0f);
			ov.chainFittedRestNodes[c] = chains[c].restNodes;
			wSums[c].assign(n, 0.0f);
			pinAccums[c].assign(n, 0.0f);
			deltaAccums[c].assign(n, Math::Vec3{});
		}

		for (const auto& mesh : a_meshes) {
			const std::size_t vertCount = mesh.asset->bindings.size();
			const bool        hasDeltas = (mesh.origHeadVerts.size() == vertCount && mesh.fittedHeadVerts.size() == vertCount);
			const bool        hasPins = (mesh.headgearPins.size() == vertCount);
			if (!hasPins && !hasDeltas) {
				continue;
			}
			for (std::size_t v = 0; v < vertCount; ++v) {
				const auto& b = mesh.asset->bindings[v];
				if (b.influenceCount == 0) {
					continue;
				}
				const float      vPin = hasPins ? std::clamp(mesh.headgearPins[v], 0.0f, 1.0f) : 0.0f;
				const Math::Vec3 vDelta = hasDeltas ? (mesh.fittedHeadVerts[v] - mesh.origHeadVerts[v]) : Math::Vec3{};

				for (std::uint8_t k = 0; k < b.influenceCount; ++k) {
					const std::uint16_t cid = b.chainIdx[k];
					const float         bw = b.weight[k];
					if (cid >= chainCount || bw <= 1e-5f) {
						continue;
					}
					const std::size_t nNodes = chains[cid].restNodes.size();
					if (nNodes == 0) {
						continue;
					}
					const std::size_t n0 = (std::min)(static_cast<std::size_t>(b.segIdx[k]), nNodes - 1);
					const std::size_t n1 = (std::min)(n0 + 1, nNodes - 1);
					float             tSeg = 0.5f;
					if (n1 != n0 && hasDeltas) {
						const Math::Vec3 p0 = chains[cid].restNodes[n0];
						const Math::Vec3 p1 = chains[cid].restNodes[n1];
						const Math::Vec3 seg = p1 - p0;
						const float      segSq = seg.LengthSq();
						if (segSq > 1e-6f) {
							tSeg = std::clamp((mesh.origHeadVerts[v] - p0).Dot(seg) / segSq, 0.0f, 1.0f);
						}
					}
					const float hw0 = bw * (1.0f - tSeg);
					const float hw1 = bw * tSeg;

					if (hw0 > 1e-6f) {
						wSums[cid][n0] += hw0;
						pinAccums[cid][n0] += vPin * hw0;
						deltaAccums[cid][n0] += vDelta * hw0;
					}
					if (hw1 > 1e-6f) {
						wSums[cid][n1] += hw1;
						pinAccums[cid][n1] += vPin * hw1;
						deltaAccums[cid][n1] += vDelta * hw1;
					}
				}
			}
		}

		for (std::size_t c = 0; c < chainCount; ++c) {
			const std::size_t n = chains[c].restNodes.size();
			for (std::size_t j = 0; j < n; ++j) {
				if (wSums[c][j] > 1e-5f) {
					const float inv = 1.0f / wSums[c][j];
					float       nodePin = std::clamp(pinAccums[c][j] * inv, 0.0f, 1.0f);
					// Strongly lock nodes mostly inside the helmet so upper segments don't swing and shear rim hair
					if (nodePin >= 0.78f) {
						nodePin = 1.0f;
					}
					ov.chainNodePins[c][j] = nodePin;
					ov.chainFittedRestNodes[c][j] = chains[c].restNodes[j] + (deltaAccums[c][j] * inv);
				}
			}
			// Ensure the root node is locked when any upper nodes are pinned
			if (n >= 2 && ov.chainNodePins[c][1] > ov.chainNodePins[c][0]) {
				ov.chainNodePins[c][0] = ov.chainNodePins[c][1];
			}
			// Bangs hold the fitted shape: nothing pins hair that sits loose inside a helmet, and it would swing
			// through the metal.
			if (chains[c].isBangs) {
				std::ranges::fill(ov.chainNodePins[c], 1.0f);
			}
			// Prevent degenerate collapsed rest segments when DHH pushes upper nodes sharply inward
			for (std::size_t j = 1; j < n; ++j) {
				const float origLen = (chains[c].restNodes[j] - chains[c].restNodes[j - 1]).Length();
				const float minLen = origLen * 0.35f;
				const Math::Vec3 seg = ov.chainFittedRestNodes[c][j] - ov.chainFittedRestNodes[c][j - 1];
				const float      segLen = seg.Length();
				if (origLen > 1e-3f && segLen < minLen) {
					const Math::Vec3 dir = (segLen > 1e-4f)
					                           ? (seg * (1.0f / segLen))
					                           : (chains[c].restNodes[j] - chains[c].restNodes[j - 1]).Normalized();
					ov.chainFittedRestNodes[c][j] = ov.chainFittedRestNodes[c][j - 1] + dir * minLen;
				}
			}
		}

		return ov;
	}

	void HairPhysicsInstance::RebuildChainRestGeometry(SimChain& a_sc)
	{
		const std::size_t n = a_sc.restNodes.size();
		if (n < 2) {
			return;
		}
		a_sc.segmentLengths.resize(n - 1);
		a_sc.restSegDirs.resize(n - 1);
		a_sc.arcFromRoot.resize(n, 0.0f);
		for (std::size_t s = 0; s + 1 < n; ++s) {
			const Math::Vec3 seg = a_sc.restNodes[s + 1] - a_sc.restNodes[s];
			const float      len = seg.Length();
			a_sc.segmentLengths[s] = (std::max)(len, 1e-4f);
			a_sc.restSegDirs[s] = (len > 1e-6f) ? (seg * (1.0f / len)) : Math::Vec3{ 0.0f, 0.0f, -1.0f };
			a_sc.arcFromRoot[s + 1] = a_sc.arcFromRoot[s] + a_sc.segmentLengths[s];
		}
		float sumY = 0.0f;
		a_sc.nodeRestSide.assign(n, 0);
		for (std::size_t j = 0; j < n; ++j) {
			if (j >= 1) {
				sumY += a_sc.restNodes[j].y;
			}
			if (a_sc.restNodes[j].y > 2.0f) {
				a_sc.nodeRestSide[j] = 1;
			} else if (a_sc.restNodes[j].y < -1.5f) {
				a_sc.nodeRestSide[j] = -1;
			}
		}
		const float meanY = sumY / static_cast<float>(n - 1);
		a_sc.isFrontChain = (meanY > 2.0f);
		a_sc.isBackChain = (meanY < -1.0f);
		if (n >= 3) {
			a_sc.skip2RestLengths.resize(n - 2);
			for (std::size_t s = 0; s + 2 < n; ++s) {
				a_sc.skip2RestLengths[s] = (a_sc.restNodes[s + 2] - a_sc.restNodes[s]).Length();
			}
		}
		BuildChainFrames(a_sc.restNodes, a_sc.restFrames);
		if (a_sc.bindRestNodes.size() == n) {
			BuildChainFrames(a_sc.bindRestNodes, a_sc.bindRestFrames);
		} else {
			a_sc.bindRestNodes = a_sc.restNodes;
			a_sc.bindRestFrames = a_sc.restFrames;
		}
	}

	void HairPhysicsInstance::ApplyBodyRestDrape(
		const ColliderSet& a_restColliders,
		float              a_collisionMargin)
	{
		if (!_chains.empty()) {
			// Always start from un-draped bindRestNodes (origRestNodes or headgear-fitted rest nodes)
			for (auto& sc : _chains) {
				if (sc.bindRestNodes.size() != sc.origRestNodes.size()) {
					sc.bindRestNodes = sc.origRestNodes;
				}
				sc.restNodes = sc.bindRestNodes;
				RebuildChainRestGeometry(sc);
			}
		}

		// Only deform rest equilibrium when we have a real mesh-extracted body/armor surface
		if (!a_restColliders.torsoSurface.valid || !a_restColliders.torsoValid) {
			return;
		}

		const Math::Vec3 torsoFwd = a_restColliders.torsoFwd;
		const Math::Vec3 torsoUp = a_restColliders.torsoUp;
		const Math::Vec3 torsoOrigin = a_restColliders.torsoOrigin;

		for (auto& sc : _chains) {
			const std::size_t n = sc.restNodes.size();
			if (n < 2) {
				continue;
			}

			// Lock node 1 on upper-head chains so Segment 0 (crown -> ear/neck) never tilts and distorts the top of the head
			const bool lockNode1Upper =
				(n >= 3) && ((sc.bindRestNodes[1] - torsoOrigin).Dot(torsoUp) > -1.5f);
			const float maxDrapeDist = sc.isShortShapeHold ? 5.0f : 8.5f;
			const float baseSurfOff = sc.isShortShapeHold
			                              ? std::clamp(a_collisionMargin * 0.85f, 0.25f, 0.60f)
			                              : std::clamp(a_collisionMargin * 1.15f, 0.35f, 0.80f);
			const float baseCapOff = sc.isShortShapeHold
			                             ? std::clamp(a_collisionMargin * 0.45f, 0.14f, 0.40f)
			                             : std::clamp(a_collisionMargin * 0.55f, 0.16f, 0.45f);

			// Preserve original segment lengths during draping so hair never stretches over armor
			std::vector<float> origSegLens(n - 1, 1.0f);
			for (std::size_t s = 0; s + 1 < n; ++s) {
				origSegLens[s] = (std::max)((sc.bindRestNodes[s + 1] - sc.bindRestNodes[s]).Length(), 1e-4f);
			}

			const Math::Vec3 seg0BindDir = (sc.bindRestNodes[1] - sc.bindRestNodes[0]).Normalized();
			constexpr float  kMaxSeg0DrapeCos = 0.990268f;  // cos(8 deg): keeps top-of-head silhouette faithful
			constexpr float  kMaxSeg0DrapeSin = 0.139173f;

			for (int iter = 0; iter < 6; ++iter) {
				const int subSweeps = (iter == 5) ? 2 : 1;
				for (int sw = 0; sw < subSweeps; ++sw) {
					for (std::size_t j = 1; j < n; ++j) {
						const float hPin = (j < sc.nodeHeadgearPin.size()) ? sc.nodeHeadgearPin[j] : 0.0f;
						if (hPin >= kLockPinThreshold || (j == 1 && lockNode1Upper)) {
							sc.restNodes[j] = sc.bindRestNodes[j];
							continue;
						}
						const std::int8_t side = (j < sc.nodeRestSide.size()) ? sc.nodeRestSide[j] : 0;
						const float       zt = (sc.restNodes[j] - torsoOrigin).Dot(torsoUp);
						const float       bodyMask =
							BodyZoneMask(zt - CollarMaskLift(a_restColliders.torsoSurface, side)) * (1.0f - hPin);
						if (bodyMask <= 1e-3f) {
							continue;
						}

						const bool inBodyZone = ((sc.bindRestNodes[j] - torsoOrigin).Dot(torsoUp) < 1.5f);

						Math::Vec3 surfProj = sc.restNodes[j];
						if (ProjectPointOutsideTorsoSurfaceDirectional(
								surfProj,
								a_restColliders,
								baseSurfOff,
								side,
								inBodyZone)) {
							sc.restNodes[j] += (surfProj - sc.restNodes[j]) * bodyMask;
						}

						for (std::size_t c = 0; c < ColliderSet::kMaxCapsules; ++c) {
							const auto& cap = a_restColliders.capsules[c];
							if (!cap.valid || !cap.isFitted) {
								continue;
							}
							Math::Vec3 capProj = sc.restNodes[j];
							if (ProjectPointOutsideCapsuleDirectional(
									capProj,
									cap,
									baseCapOff,
									side,
									inBodyZone,
									torsoFwd)) {
								sc.restNodes[j] += (capProj - sc.restNodes[j]) * bodyMask;
							}
						}

						// Cap Segment 0 rest tilt even on low-starting chains so top of head never balloons
						if (j == 1 && seg0BindDir.LengthSq() > 1e-6f) {
							const Math::Vec3 seg = sc.restNodes[1] - sc.restNodes[0];
							const float      segLen = seg.Length();
							if (segLen > 1e-4f) {
								const Math::Vec3 dir = seg * (1.0f / segLen);
								const float      cosA = std::clamp(dir.Dot(seg0BindDir), -1.0f, 1.0f);
								if (cosA < kMaxSeg0DrapeCos) {
									const Math::Vec3 perp = (dir - seg0BindDir * cosA).Normalized();
									if (perp.LengthSq() > 1e-6f) {
										const Math::Vec3 clampedDir = (seg0BindDir * kMaxSeg0DrapeCos + perp * kMaxSeg0DrapeSin).Normalized();
										sc.restNodes[1] = sc.restNodes[0] + clampedDir * origSegLens[0];
									}
								}
							}
						}

						// Bound max drape offset so extreme modded armor spikes cannot distort silhouette
						sc.restNodes[j] = sc.bindRestNodes[j] + Math::ClampLength(sc.restNodes[j] - sc.bindRestNodes[j], maxDrapeDist);
					}
				}

				// Restore segment lengths root-to-tip on intermediate passes
				if (iter < 5) {
					for (std::size_t j = 1; j < n; ++j) {
						const float hPin = (j < sc.nodeHeadgearPin.size()) ? sc.nodeHeadgearPin[j] : 0.0f;
						if (hPin >= kLockPinThreshold || (j == 1 && lockNode1Upper)) {
							continue;
						}
						const Math::Vec3 diff = sc.restNodes[j] - sc.restNodes[j - 1];
						const float      len = diff.Length();
						if (len > 1e-5f) {
							sc.restNodes[j] = sc.restNodes[j - 1] + diff * (origSegLens[j - 1] / len);
						}
					}
				}
			}

			RebuildChainRestGeometry(sc);
		}
	}

	void HairPhysicsInstance::CalibrateRestDistances(const ColliderSet& a_restColliders)
	{
		_restSignedDist.resize(_totalNodes);
		_restHelmetShellSD.assign(_totalNodes, 100.0f);

		const Math::Vec3 restTorsoOrigin = a_restColliders.torsoValid
		                                       ? a_restColliders.torsoOrigin
		                                       : (a_restColliders.capsules[0].valid
		                                              ? ((a_restColliders.capsules[0].a + a_restColliders.capsules[0].b) * 0.5f)
		                                              : Math::Vec3{ 0.0f, -1.1f, -7.3f });
		const Math::Vec3 restTorsoFwd = a_restColliders.torsoValid
		                                    ? a_restColliders.torsoFwd
		                                    : Math::Vec3{ 0.0f, 1.0f, 0.0f };

		for (auto& sc : _chains) {
			const std::size_t n = sc.restNodes.size();
			sc.nodeRestTorsoFwd.resize(n, 0.0f);
			sc.nodeFaceFloor.assign(n, kNoFaceFloor);
			sc.nodeScalpPin.assign(n, 0.0f);
			if (n > 0) {
				sc.nodeScalpPin[0] = 1.0f;
			}
			std::size_t freeNodes = 0;
			for (std::size_t j = 0; j < n; ++j) {
				auto&             sd = _restSignedDist[sc.flatNodeOffset + j];
				const Math::Vec3& p = sc.restNodes[j];
				sc.nodeRestTorsoFwd[j] = (p - restTorsoOrigin).Dot(restTorsoFwd);
				Math::Vec3 dummyN{};
				if (a_restColliders.head.valid) {
					EvalEllipsoidSignedDist(p, a_restColliders.head, sd[0], dummyN);
				} else {
					sd[0] = 100.0f;
				}
				if (a_restColliders.face) {
					sc.nodeFaceFloor[j] = FaceFloor(p, *a_restColliders.face, (j < sc.nodeRadius.size()) ? sc.nodeRadius[j] : 0.4f);
				}
				for (std::size_t c = 0; c < ColliderSet::kMaxCapsules; ++c) {
					if (a_restColliders.capsules[c].valid) {
						EvalCapsuleSignedDist(p, a_restColliders.capsules[c], sd[1 + c], dummyN);
					} else {
						sd[1 + c] = 100.0f;
					}
				}
				if (_hasHelmetShell && _helmetShell.valid) {
					EvalEllipsoidSignedDist(p, _helmetShell, _restHelmetShellSD[sc.flatNodeOffset + j], dummyN);
				}
				if (j >= 1 && sc.isShortShapeHold && !sc.isBangs && p.z > 0.5f) {
					const float zRamp = SmoothStep(0.5f, 3.0f, p.z);
					const float skullNear = a_restColliders.head.valid
					                            ? (1.0f - SmoothStep(6.0f, 9.0f, std::abs(sd[0])))
					                            : 1.0f;
					// Loose tips of short layers may move, except under headgear, where they would poke through it.
					const float release = (!_hasHeadgearOverride && j < sc.nodeScalpRelease.size()) ? sc.nodeScalpRelease[j] : 0.0f;
					sc.nodeScalpPin[j] = zRamp * skullNear * (1.0f - release);
				}
				if (j >= 1 && sc.nodeScalpPin[j] < kLockPinThreshold) {
					++freeNodes;
				}
			}
			// Never lock the entire chain if all nodes sit high on the crown (e.g. high updo loops)
			if (n >= 2 && freeNodes == 0) {
				sc.nodeScalpPin[n - 1] = (std::min)(sc.nodeScalpPin[n - 1], 0.50f);
			}
		}
	}

	void HairPhysicsInstance::Initialize(
		const Analysis::AnalyzedHairAsset& a_asset,
		const ColliderSet&                 a_restColliders,
		const Math::Transform&             a_initialHeadWorld,
		float                              a_collisionMargin)
	{
		_chains.clear();
		_bundleLinks = a_asset.bundleLinks;
		_restSignedDist.clear();
		_restHelmetShellSD.clear();
		_assetCacheKey = a_asset.cacheKey;
		_lastCollisionMargin = a_collisionMargin;
		_totalNodes = 0;
		_idleTime = 0.0f;
		_idlePhase = static_cast<float>((a_asset.cacheKey * 0x9E3779B97F4A7C15ULL) >> 40) / static_cast<float>(1ULL << 24);
		_totalSegments = 0;
		_hasHeadgearOverride = false;
		_overrideIsHoodMode = false;
		_hasHelmetShell = false;
		_helmetShell = {};
		_helmetRimMinZ = -100.0f;

		_chains.reserve(a_asset.chains.size());
		for (const auto& src : a_asset.chains) {
			SimChain sc;
			sc.isRope = src.isRope;
			sc.isShortShapeHold = src.isShortShapeHold;
			sc.isCurled = src.isCurled;
			sc.isBangs = src.isBangs;
			sc.nodeScalpRelease = src.nodeScalpRelease;
			sc.nodeBodyReach = src.nodeBodyReach;
			sc.parentChain = src.parentChain;
			sc.parentNodeIndex = src.parentNodeIndex;
			sc.origRestNodes = src.restNodes;
			sc.bindRestNodes = src.restNodes;
			sc.restNodes = src.restNodes;
			sc.currNodes = src.restNodes;
			sc.prevNodes = src.restNodes;
			sc.renderNodes = src.restNodes;
			sc.vel.assign(src.restNodes.size(), Math::Vec3{});
			sc.prevVel.assign(src.restNodes.size(), Math::Vec3{});
			sc.nodeStiffness = src.nodeStiffness;
			sc.nodeRadius = src.nodeRadius;
			sc.nodeHeadgearPin.assign(src.restNodes.size(), 0.0f);
			sc.flatNodeOffset = _totalNodes;
			sc.segOffset = _totalSegments;

			const std::size_t n = sc.restNodes.size();
			if (n >= 2) {
				RebuildChainRestGeometry(sc);
				_totalSegments += static_cast<std::uint32_t>(n - 1);
			}
			_totalNodes += static_cast<std::uint32_t>(n);
			_chains.push_back(std::move(sc));
		}

		ApplyBodyRestDrape(a_restColliders, a_collisionMargin);
		for (auto& sc : _chains) {
			sc.currNodes = sc.restNodes;
			sc.prevNodes = sc.restNodes;
			sc.renderNodes = sc.restNodes;
		}
		CalibrateRestDistances(a_restColliders);

		// Build topological update order so parent chains always precede child chains
		_chainUpdateOrder.clear();
		_chainUpdateOrder.reserve(_chains.size());
		std::vector<std::uint8_t> visited(_chains.size(), 0);
		auto                      visitChain = [&](auto& self, std::size_t idx) -> void {
            if (idx >= _chains.size() || visited[idx] != 0) {
                return;
            }
            visited[idx] = 1;
            const std::int32_t pc = _chains[idx].parentChain;
            if (pc >= 0 && static_cast<std::size_t>(pc) < _chains.size() && visited[static_cast<std::size_t>(pc)] == 0) {
                self(self, static_cast<std::size_t>(pc));
            }
            visited[idx] = 2;
            _chainUpdateOrder.push_back(static_cast<std::uint32_t>(idx));
		};
		for (std::size_t c = 0; c < _chains.size(); ++c) {
			visitChain(visitChain, c);
		}
		_contactNormalSum.assign(_totalNodes, Math::Vec3{});
		_hadContact.assign(_totalNodes, 0);

		_prevHeadWorld = a_initialHeadWorld;
		_prevHeadLinVel = {};
		_prevHeadAngVel = {};
		_prevColliders = a_restColliders;
		_accumulator = 0.0f;
		_stillTimer = 0.0f;
		_isSleeping = false;
		_forceDirty = true;
		_initialized = !_chains.empty();
	}

	void HairPhysicsInstance::UpdateBodyColliders(
		const ColliderSet& a_restColliders,
		float              a_collisionMargin)
	{
		if (!_initialized) {
			return;
		}
		_lastCollisionMargin = a_collisionMargin;
		ApplyBodyRestDrape(a_restColliders, a_collisionMargin);
		CalibrateRestDistances(a_restColliders);
		Wake();
	}

	void HairPhysicsInstance::SetHeadgearOverride(const HeadgearOverride& a_override, const ColliderSet& a_currColliders)
	{
		if (!_initialized) {
			return;
		}
		if (!a_override.active) {
			ClearHeadgearOverride(a_currColliders);
			return;
		}

		_hasHeadgearOverride = true;
		_overrideIsHoodMode = a_override.isHoodMode;
		_hasHelmetShell = a_override.hasHelmetShell && a_override.helmetShell.valid;
		_helmetShell = a_override.helmetShell;
		_helmetRimMinZ = a_override.helmetRimMinZ;

		for (std::size_t c = 0; c < _chains.size(); ++c) {
			auto& sc = _chains[c];
			const std::size_t n = sc.origRestNodes.size();

			if (c < a_override.chainFittedRestNodes.size() &&
			    a_override.chainFittedRestNodes[c].size() == n) {
				sc.bindRestNodes = a_override.chainFittedRestNodes[c];
			} else {
				sc.bindRestNodes = sc.origRestNodes;
			}
			sc.restNodes = sc.bindRestNodes;

			if (c < a_override.chainNodePins.size() &&
			    a_override.chainNodePins[c].size() == n) {
				sc.nodeHeadgearPin = a_override.chainNodePins[c];
			} else {
				sc.nodeHeadgearPin.assign(n, 0.0f);
			}

			RebuildChainRestGeometry(sc);

			for (std::size_t j = 0; j < n; ++j) {
				if (sc.nodeHeadgearPin[j] >= kLockPinThreshold) {
					sc.currNodes[j] = sc.restNodes[j];
					sc.prevNodes[j] = sc.restNodes[j];
					sc.renderNodes[j] = sc.restNodes[j];
					sc.vel[j] = {};
					sc.prevVel[j] = {};
				} else {
					const float pin = std::clamp(sc.nodeHeadgearPin[j], 0.0f, 1.0f);
					if (pin > 0.0f) {
						sc.currNodes[j] = sc.currNodes[j] * (1.0f - pin) + sc.restNodes[j] * pin;
						sc.prevNodes[j] = sc.currNodes[j];
						sc.renderNodes[j] = sc.currNodes[j];
					}
				}
			}
		}

		ApplyBodyRestDrape(a_currColliders, _lastCollisionMargin);
		CalibrateRestDistances(a_currColliders);
		Wake();
	}

	void HairPhysicsInstance::ClearHeadgearOverride(const ColliderSet& a_currColliders)
	{
		if (!_initialized || !_hasHeadgearOverride) {
			return;
		}
		_hasHeadgearOverride = false;
		_overrideIsHoodMode = false;
		_hasHelmetShell = false;
		_helmetShell = {};
		_helmetRimMinZ = -100.0f;

		for (auto& sc : _chains) {
			sc.bindRestNodes = sc.origRestNodes;
			sc.restNodes = sc.origRestNodes;
			sc.nodeHeadgearPin.assign(sc.restNodes.size(), 0.0f);
			RebuildChainRestGeometry(sc);
		}
		ApplyBodyRestDrape(a_currColliders, _lastCollisionMargin);
		CalibrateRestDistances(a_currColliders);
		Wake();
	}

	void HairPhysicsInstance::ResetToRestPose(const Math::Transform& a_headWorld)
	{
		for (auto& sc : _chains) {
			sc.currNodes = sc.restNodes;
			sc.prevNodes = sc.restNodes;
			sc.renderNodes = sc.restNodes;
			std::fill(sc.vel.begin(), sc.vel.end(), Math::Vec3{});
			std::fill(sc.prevVel.begin(), sc.prevVel.end(), Math::Vec3{});
		}
		_prevHeadWorld = a_headWorld;
		_prevHeadLinVel = {};
		_prevHeadAngVel = {};
		_accumulator = 0.0f;
		_stillTimer = 0.0f;
		_isSleeping = false;
		_forceDirty = true;
	}

	void HairPhysicsInstance::Wake() noexcept
	{
		_isSleeping = false;
		_stillTimer = 0.0f;
		_forceDirty = true;
	}

	// Hair keeps the place it was modeled in relative to the head, but the animated back usually sits further
	// forward under the head than in the pose it was modeled for, which leaves an empty space behind the back.
	template <class PitchedRest, class NodePin>
	void HairPhysicsInstance::SettleBackHair(
		const ColliderSet& a_colliders,
		float              a_collisionMargin,
		float              a_amount,
		const PitchedRest& a_pitchedRest,
		const NodePin&     a_nodePin)
	{
		constexpr float kMaxMove = 16.0f;
		constexpr float kInwardSlope = 0.15f;  // hair hangs down from where it touches, it does not follow a hollow back

		const bool        canSettle = a_amount > 1e-3f && a_colliders.torsoValid && a_colliders.torsoSurface.valid;
		const Math::Vec3& fwd = a_colliders.torsoFwd;
		const float       clearance = std::clamp(a_collisionMargin * 1.15f, 0.35f, 0.85f) + BackHairExtraMargin(-1.0f);

		for (const std::uint32_t ci : _chainUpdateOrder) {
			auto&             sc = _chains[ci];
			const std::size_t n = sc.restNodes.size();
			sc.backSettle.clear();
			sc.settledSegDirs.clear();
			sc.settledSkip2.clear();
			if (!canSettle || n < 2 || sc.isBangs) {
				continue;
			}

			// A child chain rides on its parent, which has already been moved.
			Math::Vec3 carried{};
			if (sc.parentChain >= 0 && static_cast<std::size_t>(sc.parentChain) < _chains.size()) {
				const auto& moved = _chains[static_cast<std::size_t>(sc.parentChain)].backSettle;
				if (!moved.empty()) {
					carried = moved[(std::min)(static_cast<std::size_t>(sc.parentNodeIndex), moved.size() - 1)];
				}
			}

			std::vector<Math::Vec3> settled(n);
			settled[0] = sc.restNodes[0] + carried;
			bool any = false;
			for (std::size_t j = 1; j < n; ++j) {
				Math::Vec3       target = a_pitchedRest(sc, j) + carried;
				const Math::Vec3 rel = target - a_colliders.torsoOrigin;
				const float      lateral = std::abs(rel.Dot(a_colliders.torsoRight));
				const float      weight = a_amount * (1.0f - a_nodePin(sc, j)) *
				                     SmoothStep(1.0f, 4.0f, -sc.bindRestNodes[j].y) *
				                     SmoothStep(-3.0f, 2.0f, -rel.Dot(a_colliders.torsoUp)) *
				                     (1.0f - std::clamp((lateral - 8.0f) / 4.5f, 0.0f, 1.0f));
				const float keepOff = clearance + (j < sc.nodeBodyReach.size() ? sc.nodeBodyReach[j] : 0.0f);
				bool        moved = false;
				if (weight > 1e-3f) {
					float       room = 0.0f;
					for (int step = 0; step < 6 && room < kMaxMove; ++step) {
						float      dist = 0.0f;
						Math::Vec3 nrm{};
						if (!EvalTorsoSurfaceSignedDist(target + fwd * room, a_colliders, dist, nrm) || dist - keepOff < 0.05f) {
							break;
						}
						room += dist - keepOff;
					}
					const float segLen = sc.segmentLengths[j - 1];
					const float hang = (settled[j - 1] - target).Dot(fwd) + kInwardSlope * segLen;
					const float move = (std::min)((std::min)(room, kMaxMove) * weight, (std::max)(hang, 0.0f));
					if (move > 1e-3f) {
						target += fwd * move;
						moved = true;
						any = true;
					}
				}
				const auto keepLength = [&](const Math::Vec3& a_target) {
					const Math::Vec3 dir = (a_target - settled[j - 1]).Normalized();
					const bool       held = a_nodePin(sc, j) >= kLockPinThreshold || dir.LengthSq() <= 1e-8f;
					return held ? a_target : (settled[j - 1] + dir * sc.segmentLengths[j - 1]);
				};
				settled[j] = keepLength(target);
				// Keeping the length slides the node along the strand, which on a sloped back can bring it too close.
				for (int step = 0; moved && step < 4; ++step) {
					float      dist = 0.0f;
					Math::Vec3 nrm{};
					if (!EvalTorsoSurfaceSignedDist(settled[j], a_colliders, dist, nrm) || keepOff - dist < 0.05f) {
						break;
					}
					settled[j] = keepLength(settled[j] - fwd * (keepOff - dist));
				}
			}
			if (!any) {
				continue;
			}
			sc.backSettle.resize(n);
			sc.settledSegDirs.resize(n - 1);
			sc.settledSkip2.resize(n - 2);
			for (std::size_t j = 0; j < n; ++j) {
				sc.backSettle[j] = (j == 0) ? Math::Vec3{} : (settled[j] - carried - a_pitchedRest(sc, j));
				if (j >= 1) {
					sc.settledSegDirs[j - 1] = (settled[j] - settled[j - 1]).Normalized();
				}
				if (j >= 2) {
					sc.settledSkip2[j - 2] = (settled[j] - settled[j - 2]).Length();
				}
			}
		}
	}

	StepTelemetry HairPhysicsInstance::Step(
		float                  a_dt,
		const Math::Transform& a_currHeadWorld,
		const ColliderSet&     a_colliders,
		const SolverConfig&    a_cfg)
	{
		StepTelemetry tel;
		if (!_initialized || _chains.empty()) {
			return tel;
		}

		tel.activeChains = static_cast<std::uint32_t>(_chains.size());
		tel.activeNodes = _totalNodes;
		tel.activeColliders = CountActiveColliders(a_colliders);

		// Short/medium (shape-hold) hair blends from the old hold tuning (motion 0) toward long-hair motion (motion 2).
		// Eased so the default (1.0) sits seven eighths of the way: vanilla-length hair clearly moves.
		// Bangs do the same with their own setting.
		const auto looseness = [](float a_motion) noexcept {
			const float u = 1.0f - std::clamp(a_motion, 0.0f, 2.0f) * 0.5f;
			return 1.0f - u * u * u;
		};
		const float shortW = looseness(a_cfg.shortHairMotion);
		const float bangW = looseness(a_cfg.bangMotion);
		// How far bangs may swing, and how hard the head's motion pulls them. A style holds them: without a limit a
		// sudden stop throws them straight out from the forehead.
		const float bangSwing = std::clamp(a_cfg.bangMotion, 0.0f, 2.0f);
		const auto  pullOn = [bangSwing](const SimChain& a_sc) noexcept { return a_sc.isBangs ? (std::min)(1.0f, 0.6f * bangSwing) : 1.0f; };
		const auto  shortMix = [shortW, bangW](const SimChain& a_sc, float a_hold, float a_long) noexcept {
			return a_hold + (a_long - a_hold) * (a_sc.isBangs ? bangW : shortW);
		};

		const float           safeDt = (std::max)(a_dt, 1e-4f);
		const Math::Vec3      prevHeadPos = _prevHeadWorld.pos;
		const Math::Transform T_rel = a_currHeadWorld.Inverse().Compose(_prevHeadWorld);
		const float           transJump = (a_currHeadWorld.pos - prevHeadPos).Length();
		const float           trace = T_rel.rot.m[0][0] + T_rel.rot.m[1][1] + T_rel.rot.m[2][2];
		const float           rotJumpRad = std::acos(std::clamp((trace - 1.0f) * 0.5f, -1.0f, 1.0f));
		const float           maxColliderShift = ComputeColliderMaxShift(a_colliders, _prevColliders);

		tel.headLinearSpeed = transJump / safeDt;
		tel.headAngularSpeedDeg = (rotJumpRad * kRadToDeg) / safeDt;

		// Teleport / NaN safety snap
		if (transJump > a_cfg.teleportDistance || !a_currHeadWorld.pos.IsFinite()) {
			_prevColliders = a_colliders;
			ResetToRestPose(a_currHeadWorld);
			tel.teleportSnapped = true;
			return tel;
		}

		// Sleep wake check (keep _prevHeadWorld / _prevColliders anchored while asleep so slow drift wakes cleanly)
		const float idleAmt = std::clamp(a_cfg.idleMotion, 0.0f, 2.0f);
		if (a_cfg.sleepThreshold > 0.0f && _isSleeping) {
			if (transJump >= 0.015f || rotJumpRad >= 0.0015f || maxColliderShift >= 0.05f || _forceDirty || idleAmt > 1e-3f) {
				_isSleeping = false;
				_stillTimer = 0.0f;
			} else {
				tel.isSleeping = true;
				return tel;
			}
		}

		_prevHeadWorld = a_currHeadWorld;
		_prevColliders = a_colliders;

		const bool wasForceDirty = _forceDirty;
		_forceDirty = false;

		// Real head-frame linear + angular acceleration impulses (zero impulse during steady running)
		const Math::Vec3 rawLinVelWorld = (a_currHeadWorld.pos - prevHeadPos) * (1.0f / safeDt);
		const Math::Mat3 M = T_rel.rot.Transpose();
		const Math::Vec3 skewAxis{
			(M.m[2][1] - M.m[1][2]) * 0.5f,
			(M.m[0][2] - M.m[2][0]) * 0.5f,
			(M.m[1][0] - M.m[0][1]) * 0.5f
		};
		const float sinA = skewAxis.Length();
		Math::Vec3  rawAngVelLoc{};
		if (sinA > 1e-6f && rotJumpRad > 1e-6f) {
			const float clampedRot = (std::min)(rotJumpRad, 0.45f);
			rawAngVelLoc = skewAxis * (clampedRot / (sinA * safeDt));
		}

		const float      velAlpha = 1.0f - std::exp(-safeDt / 0.018f);
		const Math::Vec3 prevAngInCurr = T_rel.rot.MulVec(_prevHeadAngVel);
		const Math::Vec3 smoothLinWorld = _prevHeadLinVel + (rawLinVelWorld - _prevHeadLinVel) * velAlpha;
		const Math::Vec3 smoothAngLoc = prevAngInCurr + (rawAngVelLoc - prevAngInCurr) * velAlpha;

		const Math::Vec3 dLinWorld = SoftDeadzone(smoothLinWorld - _prevHeadLinVel, 1.2f);
		const Math::Vec3 dAngLoc = SoftDeadzone(smoothAngLoc - prevAngInCurr, 0.05f);

		_prevHeadLinVel = smoothLinWorld;
		_prevHeadAngVel = smoothAngLoc;

		const Math::Mat3 invCurrRot = a_currHeadWorld.rot.Transpose();
		const Math::Vec3 headLinVelLoc = invCurrRot.MulVec(smoothLinWorld);
		const Math::Vec3 headAngVelLoc = Math::ClampLength(smoothAngLoc, 10.0f);

		const Math::Vec3 linInertiaDv = Math::ClampLength(
			invCurrRot.MulVec(dLinWorld) * (-a_cfg.inertiaScale),
			a_cfg.maxNodeSpeed * 0.75f);
		const Math::Vec3 angInertiaDw = Math::ClampLength(
			dAngLoc * (-a_cfg.inertiaScale),
			12.0f);

		auto nodePin = [](const SimChain& a_sc, std::size_t a_j) noexcept -> float {
			const float hp = (a_j < a_sc.nodeHeadgearPin.size()) ? a_sc.nodeHeadgearPin[a_j] : 0.0f;
			const float sp = (a_j < a_sc.nodeScalpPin.size()) ? a_sc.nodeScalpPin[a_j] : 0.0f;
			return (std::max)(hp, sp);
		};

		for (auto& sc : _chains) {
			const float chainInertiaScale = (sc.isShortShapeHold ? shortMix(sc, 0.90f, 1.0f) : 1.0f) * pullOn(sc);
			for (std::size_t j = 1; j < sc.currNodes.size(); ++j) {
				const float pin = nodePin(sc, j);
				if (pin >= kLockPinThreshold) {
					sc.currNodes[j] = sc.restNodes[j];
					sc.prevNodes[j] = sc.restNodes[j];
					sc.vel[j] = {};
					continue;
				}
				const float       mobility = 1.0f - pin;
				const std::int8_t side = (j < sc.nodeRestSide.size()) ? sc.nodeRestSide[j] : 0;
				sc.vel[j] = T_rel.rot.MulVec(sc.vel[j]) * mobility;

				const float nodeInertiaRamp = (j == 1) ? (sc.isShortShapeHold ? shortMix(sc, 0.65f, 0.78f) : 0.78f) : 1.0f;
				Math::Vec3  dvNode = (linInertiaDv + angInertiaDw.Cross(sc.currNodes[j])) * (chainInertiaScale * nodeInertiaRamp);
				const float zScale = (j == 1) ? 0.22f : 0.42f;
				dvNode.z = std::clamp(dvNode.z * zScale, -55.0f, 55.0f);
				if ((sc.isFrontChain || side > 0) && dvNode.y < 0.0f) {
					// Face/neck/chest blocks backward surge on frontal hair
					dvNode.y *= (j == 1) ? 0.25f : 0.40f;
				} else if ((sc.isBackChain || side < 0) && dvNode.y > 0.0f) {
					// Back/shoulders/neck block forward surge on back hair (e.g. sudden stop from sprint)
					dvNode.y *= (j == 1) ? 0.18f : 0.30f;
				}
				sc.vel[j] = Math::ClampLength(sc.vel[j] + dvNode * mobility, a_cfg.maxNodeSpeed);
			}
		}

		// Accumulate fixed substeps
		const std::uint32_t maxSubs = (std::max)(1u, a_cfg.maxSubsteps);
		const std::uint32_t numIters = (std::max)(1u, a_cfg.solverIterations);
		_accumulator = (std::min)(_accumulator + (std::max)(a_dt, 0.0f), kFixedDt * static_cast<float>(maxSubs));

		// Head-space gravity vector
		const Math::Vec3 gWorld{ 0.0f, 0.0f, -a_cfg.gravity };
		const Math::Vec3 gHead = a_currHeadWorld.rot.Transpose().MulVec(gWorld);

		// Idle sway: a slow gusting breeze, fixed in the world (turning changes how it lands on the hair). Short
		// hair holds its shape harder, so it gets a stronger push to show about as much life as long hair.
		_idleTime += (std::min)(safeDt, 0.1f);
		if (_idleTime > 4096.0f) {
			_idleTime -= 4096.0f;
		}
		Math::Vec3 windHead{};
		if (idleAmt > 1e-3f) {
			const float t = _idleTime + _idlePhase * 97.0f;
			const float dirAng = _idlePhase * 6.2831853f + 0.85f * std::sin(t * 0.071f) + 0.45f * std::sin(t * 0.163f + 1.3f);
			const float gust = 0.60f + 0.28f * std::sin(t * 0.37f + 0.7f) + 0.12f * std::sin(t * 0.91f + 2.1f);
			const Math::Vec3 windWorld{ std::cos(dirAng) * gust, std::sin(dirAng) * gust, 0.12f * std::sin(t * 0.29f + 0.4f) };
			windHead = a_currHeadWorld.rot.Transpose().MulVec(windWorld) * (kIdleWindAccel * idleAmt);
		}
		const float      baseDampRate = 1.0f + std::clamp(a_cfg.damping, 0.0f, 1.0f) * 14.0f;
		const float      normalDamp = std::exp(-baseDampRate * kFixedDt);
		const float      curledDamp = std::exp(-(baseDampRate * 1.30f) * kFixedDt);
		const auto       shortDampOf = [&](const SimChain& a_sc) noexcept {
			return std::exp(-(baseDampRate * (a_sc.isCurled ? shortMix(a_sc, 1.85f, 1.30f) : shortMix(a_sc, 1.55f, 1.0f))) * kFixedDt);
		};

		// Resolve live torso frame (use explicit torso basis when present, else head-space fallback if torso capsules exist)
		const bool hasTorsoFrame = a_colliders.torsoValid || a_colliders.capsules[0].valid || a_colliders.capsules[1].valid;
		const Math::Vec3 liveTorsoOrigin = a_colliders.torsoValid
		                                       ? a_colliders.torsoOrigin
		                                       : (a_colliders.capsules[0].valid
		                                              ? ((a_colliders.capsules[0].a + a_colliders.capsules[0].b) * 0.5f)
		                                              : Math::Vec3{ 0.0f, -1.1f, -7.3f });
		const Math::Vec3 liveTorsoFwd = a_colliders.torsoValid
		                                    ? a_colliders.torsoFwd
		                                    : Math::Vec3{ 0.0f, 1.0f, 0.0f };
		const Math::Vec3 liveTorsoUp = a_colliders.torsoValid
		                                   ? a_colliders.torsoUp
		                                   : Math::Vec3{ 0.0f, 0.0f, 1.0f };

		auto rotateBackwardX = [](const Math::Vec3& a_v, float a_ang) noexcept -> Math::Vec3 {
			const float c = std::cos(a_ang);
			const float s = std::sin(a_ang);
			return { a_v.x, a_v.y * c + a_v.z * s, -a_v.y * s + a_v.z * c };
		};

		// Looking-up pitch angle (> 0 only when the head tilts backward relative to world gravity or the torso;
		// strictly 0 at neutral bind lean <= 8.6 deg and whenever looking down).
		const float gravBackPitch = (a_cfg.gravity > 1e-4f && -gHead.z > 1e-3f)
		                                ? (std::max)(0.0f, std::atan2(-gHead.y, -gHead.z))
		                                : 0.0f;
		const float torsoBackPitch = (hasTorsoFrame && liveTorsoUp.z > 1e-3f)
		                                 ? (std::max)(0.0f, std::atan2(liveTorsoUp.y, liveTorsoUp.z) - 0.15f)
		                                 : 0.0f;
		const float backPitchRad = std::clamp((std::max)(gravBackPitch, torsoBackPitch), 0.0f, 1.15f);

		auto chainBackPitchOf = [&](const SimChain& a_sc) noexcept -> float {
			if (!a_sc.isBackChain || backPitchRad <= 1e-4f) {
				return 0.0f;
			}
			return backPitchRad * (a_sc.isShortShapeHold ? shortMix(a_sc, 0.35f, 0.85f) : 1.0f);
		};

		SettleBackHair(
			a_colliders,
			a_cfg.collisionMargin,
			1.0f - std::clamp(a_cfg.backHairDistance, 0.0f, 1.0f),
			[&](const SimChain& a_sc, std::size_t a_j) noexcept -> Math::Vec3 {
				const float pitchAng = chainBackPitchOf(a_sc) * (1.0f - nodePin(a_sc, a_j));
				return (pitchAng > 1e-4f)
				           ? (a_sc.restNodes[0] + rotateBackwardX(a_sc.restNodes[a_j] - a_sc.restNodes[0], pitchAng))
				           : a_sc.restNodes[a_j];
			},
			nodePin);

		auto node1UpperFade = [&](const SimChain& a_sc) noexcept -> float {
			if (!hasTorsoFrame || a_sc.bindRestNodes.size() < 3 || a_sc.currNodes.size() < 3) {
				return 1.0f;
			}
			const float ztBind = (a_sc.bindRestNodes[1] - liveTorsoOrigin).Dot(liveTorsoUp);
			const float ztCurr = (a_sc.currNodes[1] - liveTorsoOrigin).Dot(liveTorsoUp);
			return 1.0f - SmoothStep(-1.5f, 1.5f, (std::min)(ztBind, ztCurr));
		};

		const bool headNearlyStill = (transJump < 0.04f && rotJumpRad < 0.004f && maxColliderShift < 0.08f);

		auto syncChildRoot = [&](SimChain& a_sc) {
			if (a_sc.currNodes.empty()) {
				return;
			}
			const float rootPin = !a_sc.nodeHeadgearPin.empty() ? a_sc.nodeHeadgearPin[0] : 0.0f;
			if (rootPin >= kLockPinThreshold || a_sc.parentChain < 0 || static_cast<std::size_t>(a_sc.parentChain) >= _chains.size()) {
				a_sc.currNodes[0] = a_sc.restNodes[0];
			} else {
				const auto&       pc = _chains[static_cast<std::size_t>(a_sc.parentChain)];
				const std::size_t pIdx = (std::min)(static_cast<std::size_t>(a_sc.parentNodeIndex), pc.currNodes.size() - 1);
				Math::Vec3        rel = a_sc.restNodes[0] - pc.restNodes[pIdx];
				if (pc.currNodes.size() >= 2 && !pc.restSegDirs.empty()) {
					const std::size_t pSeg = (pIdx + 1 < pc.currNodes.size()) ? pIdx : (pIdx - 1);
					const Math::Vec3  currDir = (pc.currNodes[pSeg + 1] - pc.currNodes[pSeg]).Normalized();
					if (currDir.LengthSq() > 1e-8f && pSeg < pc.restSegDirs.size()) {
						rel = Math::MinimalRotation(pc.restSegDirs[pSeg], currDir).MulVec(rel);
					}
				}
				a_sc.currNodes[0] = pc.currNodes[pIdx] + rel;
			}
		};

		while (_accumulator >= kFixedDt) {
			_accumulator -= kFixedDt;
			++tel.substepsRun;

			// 1. Root attachment (topological order) + prediction
			for (const std::uint32_t ci : _chainUpdateOrder) {
				auto& sc = _chains[ci];
				if (sc.currNodes.empty()) {
					continue;
				}
				syncChildRoot(sc);
				sc.prevNodes[0] = sc.currNodes[0];

				const float      gravScale = sc.isShortShapeHold ? shortMix(sc, 0.25f, 0.55f) : (sc.isRope ? 0.80f : 0.55f);
				const Math::Vec3 gEff = gHead * gravScale;
				const float      dampFactor = sc.isShortShapeHold
				                                  ? shortDampOf(sc)
				                                  : (sc.isCurled ? curledDamp : normalDamp);
				const float      chainBackPitch = chainBackPitchOf(sc);

				for (std::size_t j = 1; j < sc.currNodes.size(); ++j) {
					const float pin = nodePin(sc, j);
					if (pin >= kLockPinThreshold) {
						sc.currNodes[j] = sc.restNodes[j];
						sc.prevNodes[j] = sc.restNodes[j];
						sc.vel[j] = {};
						continue;
					}
					sc.prevNodes[j] = sc.currNodes[j];
					const float       mobility = 1.0f - pin;
					const std::int8_t side = (j < sc.nodeRestSide.size()) ? sc.nodeRestSide[j] : 0;

					const Math::Vec3 centAccel = Math::ClampLength(
						-(headAngVelLoc.Cross(headAngVelLoc.Cross(sc.currNodes[j]))),
						220.0f) * (a_cfg.inertiaScale * (sc.isShortShapeHold ? shortMix(sc, 0.35f, 0.75f) : 0.75f) * pullOn(sc));

					const Math::Vec3 vAir = headLinVelLoc + headAngVelLoc.Cross(sc.currNodes[j]);
					const Math::Vec3 vAirHoriz{ vAir.x, vAir.y, 0.0f };
					const float      horizSpeed = vAirHoriz.Length();
					const float      dragScale = std::clamp(a_cfg.inertiaScale, 0.0f, 1.5f) * (sc.isShortShapeHold ? shortMix(sc, 0.45f, 1.0f) : 1.0f) * pullOn(sc);
					Math::Vec3       dragAccel{};
					if (horizSpeed > 1e-4f) {
						const float dragMag = (std::min)(0.18f * horizSpeed + 0.00050f * horizSpeed * horizSpeed, 240.0f) * dragScale;
						dragAccel = vAirHoriz * (-dragMag / horizSpeed);
					}
					dragAccel.z = std::clamp(-vAir.z * 0.08f * dragScale, -45.0f, 45.0f);
					if ((sc.isFrontChain || side > 0) && dragAccel.y < 0.0f) {
						dragAccel.y *= (j == 1) ? 0.15f : 0.22f;
					} else if ((sc.isBackChain || side < 0) && dragAccel.y > 0.0f) {
						dragAccel.y *= (j == 1) ? 0.15f : 0.22f;
					}

					Math::Vec3 windAccel{};
					if (idleAmt > 1e-3f) {
						// Phase from horizontal mid-chain position rather than root Z so radially stacked
						// layers starting at different heights sway in phase instead of crossing through each other.
						const Math::Vec3& mid = sc.restNodes[sc.restNodes.size() / 2];
						const float       chainPhase = mid.x * 0.25f + mid.y * 0.15f;
						const float       flutter = 1.0f + 0.35f * std::sin(_idleTime * 1.9f + chainPhase + static_cast<float>(j) * 0.8f);
						windAccel = windHead * (flutter * (sc.isShortShapeHold ? kIdleShortGain : kIdleLongGain));
						if ((sc.isFrontChain || side > 0) && windAccel.y < 0.0f) {
							windAccel.y *= 0.25f;  // never blow bangs into the face
						} else if ((sc.isBackChain || side < 0) && windAccel.y > 0.0f) {
							windAccel.y *= 0.25f;  // nor back hair into the neck and shoulders
						}
					}

					// Exact gravitational equilibrium along the chain's active drape direction (vertical in world
					// space when upright or when back hair pitches back during look-up; zero residual force at rest)
					const float      pitchAng = chainBackPitch * mobility;
					Math::Vec3       restTarget = (pitchAng > 1e-4f)
					                                  ? (sc.restNodes[0] + rotateBackwardX(sc.restNodes[j] - sc.restNodes[0], pitchAng))
					                                  : sc.restNodes[j];
					if (!sc.backSettle.empty()) {
						restTarget += sc.backSettle[j];
					}
					const Math::Vec3 gRestDir = (pitchAng > 1e-4f)
					                                ? rotateBackwardX({ 0.0f, 0.0f, -1.0f }, pitchAng)
					                                : Math::Vec3{ 0.0f, 0.0f, -1.0f };
					const float      restAlign = (a_cfg.gravity > 1e-4f)
					                                 ? std::clamp(gHead.Dot(gRestDir) / a_cfg.gravity, 0.0f, 1.0f)
					                                 : 0.0f;
					const Math::Vec3 gRestEff = gRestDir * (a_cfg.gravity * gravScale);
					Math::Vec3       gNet = gEff - gRestEff * restAlign;
					if (restAlign > 1e-4f) {
						const float lift = (restTarget - sc.currNodes[j]).Dot(gRestDir);
						if (lift > 0.0f) {
							const float segL = ((j - 1) < sc.segmentLengths.size()) ? (std::max)(sc.segmentLengths[j - 1], 1.0f) : 6.0f;
							const float liftFrac = std::clamp(lift / segL, 0.0f, 1.0f);
							gNet += gRestDir * (a_cfg.gravity * gravScale * restAlign * liftFrac);
						}
					}
					if ((sc.isBackChain || side < 0) && gNet.y > 0.0f) {
						// Looking down should not plunge back hair forward through the torso
						gNet.y *= 0.20f;
					}

					sc.vel[j] += (gNet + centAccel + dragAccel + windAccel) * (kFixedDt * mobility);
					sc.vel[j] *= dampFactor;
					sc.currNodes[j] += sc.vel[j] * kFixedDt;

					// Leash prevents runaway
					const float maxExcursion = (sc.arcFromRoot[j] * 1.15f + 2.0f) * mobility + 0.5f;
					sc.currNodes[j] = restTarget + Math::ClampLength(sc.currNodes[j] - restTarget, maxExcursion);
				}
			}

			// 2. Constraint & collision iterations
			// Ordered so springs/bending/bundling/cone run BEFORE hard stretch & directional collision projection
			std::fill(_contactNormalSum.begin(), _contactNormalSum.end(), Math::Vec3{});
			std::fill(_hadContact.begin(), _hadContact.end(), static_cast<std::uint8_t>(0));

			const float invIters = 1.0f / static_cast<float>(numIters);
			for (std::uint32_t iter = 0; iter < numIters; ++iter) {
				for (const std::uint32_t ci : _chainUpdateOrder) {
					auto&             sc = _chains[ci];
					const std::size_t n = sc.currNodes.size();
					if (n < 2) {
						continue;
					}
					syncChildRoot(sc);
					const Math::Vec3 rootOffset = sc.currNodes[0] - sc.restNodes[0];

					// 2a. Rest-pose shape-holding + headgear rim pinning springs
					const float S = std::clamp(sc.isShortShapeHold ? a_cfg.shortHairStiffness : a_cfg.stiffness, 0.0f, 1.0f);
					const float holdRawK = 0.006f + 0.085f * S * S;
					const float rawBaseK = sc.isShortShapeHold
					                           ? shortMix(sc, holdRawK, 0.0025f + 0.045f * S * S)
					                           : (0.0025f + 0.045f * S * S);
					const float baseK = (S > 1e-4f) ? (rawBaseK * invIters) : 0.0f;
					// Short hair keeps the scalp-side node at the full hold so the crown never deforms; only the
					// strand below it loosens with fShortHairMotion.
					const float holdBaseK = (S > 1e-4f) ? (holdRawK * invIters) : 0.0f;
					const float invDen = 1.0f / static_cast<float>((std::max<std::size_t>)(1, n - 1));
					const float chainBackPitch = chainBackPitchOf(sc);
					for (std::size_t j = 1; j < n; ++j) {
						const float hPin = nodePin(sc, j);
						if (hPin >= kLockPinThreshold) {
							sc.currNodes[j] = sc.restNodes[j];
							continue;
						}
						const float frac = static_cast<float>(j) * invDen;
						const bool  shortRootNode = sc.isShortShapeHold && j == 1;
						const float taper = sc.isShortShapeHold
						                        ? (1.0f - (shortRootNode ? 0.50f : shortMix(sc, 0.50f, 0.85f)) * frac)
						                        : (1.0f - 0.85f * frac);
						const float nodeFactor = (j < sc.nodeStiffness.size()) ? sc.nodeStiffness[j] : 1.0f;
						const float restK = (shortRootNode ? holdBaseK : baseK) * taper * (0.5f + 0.5f * nodeFactor) * (1.0f - hPin);
						const float hgK = hPin * 0.65f * invIters;
						const float k = std::clamp(restK + hgK, 0.0f, 0.95f);
						if (k > 1e-5f) {
							const float      pitchAng = chainBackPitch * (1.0f - hPin);
							Math::Vec3       pitchedRest = (pitchAng > 1e-4f)
							                                   ? (sc.restNodes[0] + rotateBackwardX(sc.restNodes[j] - sc.restNodes[0], pitchAng))
							                                   : sc.restNodes[j];
							if (!sc.backSettle.empty()) {
								pitchedRest += sc.backSettle[j];
							}
							const Math::Vec3 target = (sc.parentChain >= 0 && hPin < 0.5f)
							                              ? (pitchedRest + rootOffset)
							                              : pitchedRest;
							sc.currNodes[j] += (target - sc.currNodes[j]) * k;
						}
					}

					// 2b. Skip-1 bending constraints (moderated on short/curled chains to avoid stiffness fighting)
					const float bendAlpha = (sc.isShortShapeHold ? shortMix(sc, 0.35f, 0.25f) : 0.25f) *
					                        (sc.isCurled ? 0.50f : 1.0f) * invIters;
					for (std::size_t j = 2; j < n; ++j) {
						const float pinB = nodePin(sc, j);
						if (pinB >= kLockPinThreshold) {
							continue;
						}
						const float pinA = nodePin(sc, j - 2);
						const Math::Vec3 diff = sc.currNodes[j] - sc.currNodes[j - 2];
						const float      len = diff.Length();
						if (len < 1e-6f) {
							continue;
						}
						const float      err = len - (sc.settledSkip2.empty() ? sc.skip2RestLengths[j - 2] : sc.settledSkip2[j - 2]);
						const Math::Vec3 corr = diff * ((err / len) * bendAlpha);
						const float      invA = (j == 2 || pinA >= kLockPinThreshold) ? 0.0f : (1.0f - pinA) * 0.35f;
						const float      invB = (1.0f - pinB) * 0.65f;
						const float      invSum = invA + invB;
						if (invSum > 1e-5f) {
							if (invA > 0.0f) {
								sc.currNodes[j - 2] += corr * (invA / invSum);
							}
							sc.currNodes[j] -= corr * (invB / invSum);
						}
					}
				}

				// 2c. Lateral bundle links
				if (a_cfg.bundleStiffness > 1e-4f) {
					const float bK = std::clamp(0.40f * a_cfg.bundleStiffness * invIters, 0.0f, 0.8f);
					for (const auto& bl : _bundleLinks) {
						if (bl.restDist < 0.25f || bl.chainA >= _chains.size() || bl.chainB >= _chains.size()) {
							continue;
						}
						auto& cA = _chains[bl.chainA];
						auto& cB = _chains[bl.chainB];
						if (bl.nodeA == 0 || bl.nodeB == 0 ||
						    bl.nodeA >= cA.currNodes.size() || bl.nodeB >= cB.currNodes.size()) {
							continue;
						}
						const float pinA = nodePin(cA, bl.nodeA);
						const float pinB = nodePin(cB, bl.nodeB);
						const float invA = (pinA >= kLockPinThreshold) ? 0.0f : (1.0f - pinA);
						const float invB = (pinB >= kLockPinThreshold) ? 0.0f : (1.0f - pinB);
						const float invSum = invA + invB;
						if (invSum <= 1e-5f) {
							continue;
						}
						const Math::Vec3 diff = cB.currNodes[bl.nodeB] - cA.currNodes[bl.nodeA];
						const float      len = diff.Length();
						if (len < 1e-5f) {
							continue;
						}
						const Math::Vec3 corr = diff * (bK * (len - bl.restDist) / len);
						if (invA > 0.0f) {
							cA.currNodes[bl.nodeA] += corr * (invA / invSum);
						}
						if (invB > 0.0f) {
							cB.currNodes[bl.nodeB] -= corr * (invB / invSum);
						}
					}
				}

				// 2d. Per-segment angular cone limit relative to rest bend (scaled by invIters, tighter forward on back chains)
				for (const std::uint32_t ci : _chainUpdateOrder) {
					auto&             sc = _chains[ci];
					const std::size_t n = sc.currNodes.size();
					if (n < 2 || sc.restSegDirs.size() + 1 < n) {
						continue;
					}
					const float baseMaxAng = sc.isShortShapeHold
					                             ? shortMix(sc, 0.28f, sc.isFrontChain ? 0.35f : 0.48f)
					                             : (sc.isRope ? 0.55f : (sc.isFrontChain ? 0.35f : 0.48f));
					const float chainBackPitch = chainBackPitchOf(sc);
					const auto& shapeDirs = sc.settledSegDirs.empty() ? sc.restSegDirs : sc.settledSegDirs;
					for (std::size_t s = 0; s + 1 < n; ++s) {
						const std::size_t j = s + 1;
						const float       pin = nodePin(sc, j);
						if (pin >= kLockPinThreshold) {
							continue;
						}
						Math::Vec3 refDir = shapeDirs[0];
						if (sc.isBangs) {
							refDir = sc.restSegDirs[s];
						} else if (s == 0) {
							const float pitchAng = chainBackPitch * (1.0f - pin);
							if (pitchAng > 1e-4f && sc.settledSegDirs.empty()) {
								refDir = rotateBackwardX(sc.restSegDirs[0], pitchAng).Normalized();
							}
						} else {
							const Math::Vec3 prevCurrDir = (sc.currNodes[s] - sc.currNodes[s - 1]).Normalized();
							if (prevCurrDir.LengthSq() > 1e-8f) {
								refDir = Math::MinimalRotation(shapeDirs[s - 1], prevCurrDir).MulVec(shapeDirs[s]).Normalized();
							} else {
								refDir = shapeDirs[s];
							}
						}
						const Math::Vec3 seg = sc.currNodes[j] - sc.currNodes[s];
						const float      segLen = seg.Length();
						if (segLen < 1e-5f) {
							continue;
						}
						const Math::Vec3  currDir = seg * (1.0f / segLen);
						const std::int8_t side = (j < sc.nodeRestSide.size()) ? sc.nodeRestSide[j] : 0;
						float             maxAng = (sc.isFrontChain && s == 0) ? 0.26f : baseMaxAng;
						if (sc.isBangs) {
							// Measured from the rest shape, so the whole lock stays within it: 10 degrees at the hairline
							// to 32 at the tip.
							maxAng = (0.18f + 0.37f * static_cast<float>(s) / static_cast<float>((std::max)(std::size_t{ 1 }, n - 2))) * bangSwing;
						}
						if ((sc.isBackChain || side < 0) && currDir.y > refDir.y + 0.04f) {
							// Prevent back hair from folding forward into/over the torso while allowing backward trail
							maxAng = (std::min)(maxAng, (s == 0) ? 0.22f : 0.28f);
						}
						const float cosMax = std::cos(maxAng);
						const float cosAng = std::clamp(currDir.Dot(refDir), -1.0f, 1.0f);
						if (cosAng < cosMax) {
							Math::Vec3 perp = currDir - refDir * cosAng;
							if (perp.LengthSq() < 1e-8f) {
								const Math::Vec3 fb = (std::abs(refDir.y) < 0.8f) ? Math::Vec3{ 0.0f, 1.0f, 0.0f } : Math::Vec3{ 1.0f, 0.0f, 0.0f };
								perp = fb - refDir * fb.Dot(refDir);
							}
							perp = perp.Normalized();
							const Math::Vec3 clampedDir = (refDir * cosMax + perp * std::sin(maxAng)).Normalized();
							const Math::Vec3 targetPos = sc.currNodes[s] + clampedDir * sc.segmentLengths[s];
							const float      coneAlpha = (sc.isShortShapeHold ? shortMix(sc, 0.55f, 0.70f) : 0.70f) * invIters * (1.0f - pin);
							sc.currNodes[j] += (targetPos - sc.currNodes[j]) * coneAlpha;
						}
					}
				}

				// 2e. Inextensible root-to-tip distance (stretch) constraints
				for (const std::uint32_t ci : _chainUpdateOrder) {
					auto&             sc = _chains[ci];
					const std::size_t n = sc.currNodes.size();
					syncChildRoot(sc);
					for (std::size_t j = 1; j < n; ++j) {
						const float pin1 = nodePin(sc, j);
						if (pin1 >= kLockPinThreshold) {
							sc.currNodes[j] = sc.restNodes[j];
							continue;
						}
						const float      pin0 = nodePin(sc, j - 1);
						const Math::Vec3 diff = sc.currNodes[j] - sc.currNodes[j - 1];
						const float      len = diff.Length();
						if (len < 1e-6f) {
							continue;
						}
						const float      err = len - sc.segmentLengths[j - 1];
						const Math::Vec3 corr = diff * (err / len);
						const float      w0 = (j == 1 || pin0 >= kLockPinThreshold) ? 0.0f : 0.25f * (1.0f - pin0);
						const float      w1 = 1.0f - pin1;
						const float      wSum = w0 + w1;
						if (wSum > 1e-5f) {
							if (w0 > 0.0f) {
								sc.currNodes[j - 1] += corr * (w0 / wSum);
							}
							sc.currNodes[j] -= corr * (w1 / wSum);
						}
					}
				}

				// 2f. Directional collision projection + torso coronal side barrier
				if (a_cfg.enableCollisions) {
					for (const std::uint32_t ci : _chainUpdateOrder) {
						auto& sc = _chains[ci];
						for (std::size_t j = 1; j < sc.currNodes.size(); ++j) {
							if (nodePin(sc, j) >= kLockPinThreshold) {
								sc.currNodes[j] = sc.restNodes[j];
								continue;
							}
							const std::uint32_t flatIdx = sc.flatNodeOffset + static_cast<std::uint32_t>(j);
							const float         nodeRad = (j < sc.nodeRadius.size()) ? sc.nodeRadius[j] : 0.75f;
							const float         desiredOffset = nodeRad + a_cfg.collisionMargin;
							const auto&         restSD = _restSignedDist[flatIdx];
							const std::int8_t   side = (j < sc.nodeRestSide.size()) ? sc.nodeRestSide[j] : 0;
							const Math::Vec3&   bindRef = (j < sc.bindRestNodes.size()) ? sc.bindRestNodes[j] : sc.restNodes[j];
							const bool          inBodyZone = hasTorsoFrame && ((bindRef - liveTorsoOrigin).Dot(liveTorsoUp) < 1.5f);
							const float         node1Fade = (j == 1) ? node1UpperFade(sc) : 1.0f;
							const bool          skipBodyOnNode1 = (node1Fade <= 1e-3f);

							auto recordContact = [&](const Math::Vec3& a_pushN) {
								_contactNormalSum[flatIdx] += a_pushN;
								_hadContact[flatIdx] = 1;
								++tel.collisionHits;
							};

							if (a_colliders.head.valid) {
								float      sd = 0.0f;
								Math::Vec3 nrm{};
								EvalEllipsoidSignedDist(sc.currNodes[j], a_colliders.head, sd, nrm);
								const float effectiveOffset = (restSD[0] >= 0.0f)
								                                  ? std::clamp(restSD[0] - 0.05f, 0.0f, desiredOffset)
								                                  : (restSD[0] - 0.05f);
								const float pen = effectiveOffset - sd;
								if (pen > 0.0f) {
									sc.currNodes[j] += nrm * pen;
									recordContact(nrm);
								}
							}
							if (a_colliders.face && side > 0) {
								Math::Vec3 pushN{};
								if (KeepOutOfFace(sc.currNodes[j], *a_colliders.face, sc.nodeFaceFloor[j], &pushN)) {
									recordContact(pushN);
								}
							}
							const float pin = nodePin(sc, j);
							const float ztCurr = hasTorsoFrame
							                         ? (sc.currNodes[j] - liveTorsoOrigin).Dot(liveTorsoUp)
							                         : (sc.currNodes[j].z + 7.3f);
							const float bodyMask =
								BodyZoneMask(ztCurr - CollarMaskLift(a_colliders.torsoSurface, side)) * (1.0f - pin) * node1Fade;

							if (a_colliders.torsoSurface.valid && bodyMask > 1e-3f) {
								const float baseSurfOff = sc.isShortShapeHold
								                              ? std::clamp(a_cfg.collisionMargin * 0.85f, 0.25f, 0.65f)
								                              : std::clamp(a_cfg.collisionMargin * 1.15f, 0.35f, 0.85f);
								Math::Vec3  surfProj = sc.currNodes[j];
								Math::Vec3  pushN{};
								if (ProjectPointOutsideTorsoSurfaceDirectional(
										surfProj,
										a_colliders,
										baseSurfOff,
										side,
										inBodyZone,
										&pushN)) {
									const Math::Vec3 delta = (surfProj - sc.currNodes[j]) * bodyMask;
									if (delta.LengthSq() > 1e-8f) {
										sc.currNodes[j] += delta;
										recordContact(pushN);
									}
								}
							}

							if (!skipBodyOnNode1) {
								for (std::size_t c = 0; c < ColliderSet::kMaxCapsules; ++c) {
									const auto& cap = a_colliders.capsules[c];
									if (!cap.valid) {
										continue;
									}
									const float capWeight = (cap.isFitted && c != 0) ? bodyMask : ((1.0f - pin) * node1Fade);
									if (capWeight <= 1e-3f) {
										continue;
									}
									const float rsd = restSD[1 + c];
									float       effectiveOffset = 0.0f;
									if (cap.isFitted) {
										const float fittedTarget = std::clamp(a_cfg.collisionMargin * 0.55f, 0.16f, 0.55f);
										const float baseOff = (rsd >= 0.0f)
										                          ? std::clamp(rsd - 0.05f, 0.0f, fittedTarget)
										                          : (rsd - 0.05f);
										effectiveOffset = baseOff + (fittedTarget - baseOff) * bodyMask;
									} else {
										effectiveOffset = (rsd >= 0.0f)
										                      ? std::clamp(rsd - 0.05f, 0.0f, desiredOffset)
										                      : (rsd - 0.05f);
									}
									Math::Vec3 capProj = sc.currNodes[j];
									Math::Vec3 pushN{};
									if (ProjectPointOutsideCapsuleDirectional(
											capProj,
											cap,
											effectiveOffset,
											side,
											inBodyZone,
											liveTorsoFwd,
											&pushN)) {
										const Math::Vec3 delta = (capProj - sc.currNodes[j]) * capWeight;
										if (delta.LengthSq() > 1e-8f) {
											sc.currNodes[j] += delta;
											recordContact(pushN);
										}
									}
								}
							}

							if (inBodyZone && side != 0 && j < sc.nodeRestTorsoFwd.size()) {
								Math::Vec3 pushN{};
								if (ProjectPointToTorsoCoronalSide(
										sc.currNodes[j],
										side,
										sc.nodeRestTorsoFwd[j],
										5.0f,
										liveTorsoOrigin,
										liveTorsoFwd,
										&pushN)) {
									recordContact(pushN);
								}
							}

							if (_hasHelmetShell && _helmetShell.valid &&
							    sc.currNodes[j].z > _helmetRimMinZ - 0.5f) {
								const float hRest = _restHelmetShellSD[flatIdx];
								// Only deflect nodes whose rest pose actually starts OUTSIDE the helmet shell:
								// pushing nodes that live under/inside the helmet outward drives hair through the metal.
								if (hRest > 0.25f) {
									float      sd = 0.0f;
									Math::Vec3 nrm{};
									EvalEllipsoidSignedDist(sc.currNodes[j], _helmetShell, sd, nrm);
									const float safeOff = (std::min)(nodeRad + 0.15f, hRest - 0.10f);
									if (sd < safeOff) {
										sc.currNodes[j] += nrm * (safeOff - sd);
										recordContact(nrm);
									}
								}
							}
						}
					}
				}
			}

			// 3. Inelastic contact velocity update + buzz & stationary micro-jitter suppression
			const float invH = 1.0f / kFixedDt;
			for (auto& sc : _chains) {
				for (std::size_t j = 1; j < sc.currNodes.size(); ++j) {
					if (nodePin(sc, j) >= kLockPinThreshold) {
						sc.vel[j] = {};
						sc.prevVel[j] = {};
						continue;
					}
					const std::uint32_t flatIdx = sc.flatNodeOffset + static_cast<std::uint32_t>(j);
					Math::Vec3          newVel = Math::ClampLength((sc.currNodes[j] - sc.prevNodes[j]) * invH, a_cfg.maxNodeSpeed);

					if (_hadContact[flatIdx]) {
						const Math::Vec3 cn = _contactNormalSum[flatIdx].Normalized();
						if (cn.LengthSq() > 1e-6f) {
							// Kill elastic rebound off colliders (stops contact-vs-spring limit-cycle jiggle)
							const float vn = newVel.Dot(cn);
							if (vn > 0.0f) {
								newVel -= cn * (vn * 0.85f);
							}
							// Apply clean single-pass contact friction along tangent
							const Math::Vec3 vTan = newVel - cn * newVel.Dot(cn);
							newVel -= vTan * 0.35f;
						}
					}

					if (newVel.Dot(sc.prevVel[j]) < 0.0f) {
						newVel *= sc.isCurled ? 0.35f : (sc.isShortShapeHold ? shortMix(sc, 0.35f, 0.55f) : 0.55f);
					}

					if (headNearlyStill && newVel.LengthSq() < 2.25f) {
						newVel *= sc.isCurled ? 0.78f : (sc.isShortShapeHold ? shortMix(sc, 0.78f, 0.88f) : 0.88f);
					}

					sc.prevVel[j] = sc.vel[j];
					sc.vel[j] = newVel;
				}
			}
		}

		// Exponentially smooth rendered positions (stronger on short/curled chains to prevent TAA shimmer)
		const float renderAlphaCurled = 1.0f - std::exp(-safeDt * 50.0f);
		const float renderAlphaNormal = 1.0f - std::exp(-safeDt * 85.0f);

		float maxSpeedSq = 0.0f;
		float maxDispSq = 0.0f;
		for (auto& sc : _chains) {
			const float alpha = sc.isCurled
			                        ? renderAlphaCurled
			                        : (sc.isShortShapeHold ? (1.0f - std::exp(-safeDt * shortMix(sc, 50.0f, 85.0f))) : renderAlphaNormal);
			for (std::size_t j = 0; j < sc.currNodes.size(); ++j) {
				if (j >= 1 && nodePin(sc, j) >= kLockPinThreshold) {
					sc.renderNodes[j] = sc.restNodes[j];
				} else {
					sc.renderNodes[j] += (sc.currNodes[j] - sc.renderNodes[j]) * alpha;
				}
				if (j >= 1) {
					maxSpeedSq = (std::max)(maxSpeedSq, sc.vel[j].LengthSq());
					maxDispSq = (std::max)(maxDispSq, (sc.renderNodes[j] - sc.restNodes[j]).LengthSq());
				}
			}
		}
		tel.maxNodeSpeed = std::sqrt(maxSpeedSq);
		tel.maxTipDisplacement = std::sqrt(maxDispSq);

		if (a_cfg.sleepThreshold > 0.0f &&
		    idleAmt <= 1e-3f &&
		    !wasForceDirty &&
		    transJump < 0.015f &&
		    rotJumpRad < 0.0015f &&
		    maxColliderShift < 0.05f &&
		    tel.maxNodeSpeed < a_cfg.sleepThreshold) {
			_stillTimer += a_dt;
			if (_stillTimer >= 0.40f) {
				_isSleeping = true;
				_prevHeadLinVel = {};
				_prevHeadAngVel = {};
			}
		} else {
			_stillTimer = 0.0f;
		}
		tel.isSleeping = _isSleeping;
		return tel;
	}

	void HairPhysicsInstance::ComputeSegmentTransforms(
		std::vector<SegmentTransform>& a_outTransforms,
		std::vector<std::uint32_t>&    a_outChainSegOffsets) const
	{
		a_outTransforms.resize(_totalSegments);
		a_outChainSegOffsets.resize(_chains.size());

		for (std::size_t c = 0; c < _chains.size(); ++c) {
			const auto& sc = _chains[c];
			a_outChainSegOffsets[c] = sc.segOffset;
			const auto&       nodes = (sc.renderNodes.size() == sc.currNodes.size()) ? sc.renderNodes : sc.currNodes;
			const std::size_t n = nodes.size();
			if (n < 2) {
				continue;
			}

			const auto& bindNodes = (sc.bindRestNodes.size() == n) ? sc.bindRestNodes : sc.restNodes;
			const auto& bindFrames = (sc.bindRestFrames.size() + 1 == n) ? sc.bindRestFrames : sc.restFrames;

			const Math::Vec3 t0Rest = (bindNodes[1] - bindNodes[0]).Normalized();
			const Math::Vec3 t0Curr = (nodes[1] - nodes[0]).Normalized();
			const Math::Mat3 r0 = Math::MinimalRotation(t0Rest, t0Curr);
			const Math::Vec3 restN0{ bindFrames[0].m[0][1], bindFrames[0].m[1][1], bindFrames[0].m[2][1] };
			Math::Mat3       prevFrame = BuildSegmentFrame(t0Curr, r0.MulVec(restN0));
			Math::Vec3       prevT = t0Curr;

			for (std::size_t s = 0; s + 1 < n; ++s) {
				Math::Mat3 currFrame = prevFrame;
				if (s > 0) {
					const Math::Vec3 tsCurr = (nodes[s + 1] - nodes[s]).Normalized();
					if (sc.isCurled || prevT.Dot(tsCurr) < -0.80f) {
						// Direct rest-to-current minimal rotation avoids threshold pops and twist accumulation on curls
						const Math::Vec3 tsRest = (bindNodes[s + 1] - bindNodes[s]).Normalized();
						const Math::Mat3 rs = Math::MinimalRotation(tsRest, tsCurr);
						const Math::Vec3 restNs{ bindFrames[s].m[0][1], bindFrames[s].m[1][1], bindFrames[s].m[2][1] };
						currFrame = BuildSegmentFrame(tsCurr, rs.MulVec(restNs));
					} else {
						currFrame = TransportSegmentFrame(prevFrame, prevT, tsCurr);
					}
					prevFrame = currFrame;
					prevT = tsCurr;
				}
				const Math::Mat3 R = currFrame.MulMat(bindFrames[s].Transpose());
				const Math::Vec3 t = nodes[s] - R.MulVec(bindNodes[s]);
				a_outTransforms[sc.segOffset + s] = { R, t };
			}
		}
	}
}
