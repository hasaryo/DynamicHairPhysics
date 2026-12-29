#include "ColliderRig.h"
#include "REMathBridge.h"

#include <algorithm>
#include <array>

namespace DynamicHairPhysics::ColliderRig
{
	namespace
	{
		[[nodiscard]] Math::Vec3 Lerp(const Math::Vec3& a_a, const Math::Vec3& a_b, float a_t) noexcept
		{
			return a_a + (a_b - a_a) * a_t;
		}

		constexpr std::size_t Idx(HairDiscovery::CollisionBoneId a_id) noexcept
		{
			return static_cast<std::size_t>(a_id);
		}

		void ComputeTorsoBasis(
			const std::array<Math::Vec3, HairDiscovery::SkeletonBoneCache::kBoneCount>& a_pos,
			const std::array<bool, HairDiscovery::SkeletonBoneCache::kBoneCount>&       a_valid,
			Math::Vec3&                                                                 a_outRight,
			Math::Vec3&                                                                 a_outFwd,
			Math::Vec3&                                                                 a_outUp) noexcept
		{
			constexpr auto kNeck = Idx(HairDiscovery::CollisionBoneId::kNeck);
			constexpr auto kSpine2 = Idx(HairDiscovery::CollisionBoneId::kSpine2);
			constexpr auto kLClavicle = Idx(HairDiscovery::CollisionBoneId::kLClavicle);
			constexpr auto kRClavicle = Idx(HairDiscovery::CollisionBoneId::kRClavicle);
			constexpr auto kLUpperArm = Idx(HairDiscovery::CollisionBoneId::kLUpperArm);
			constexpr auto kRUpperArm = Idx(HairDiscovery::CollisionBoneId::kRUpperArm);

			Math::Vec3 up{ 0.0f, 0.0f, 1.0f };
			if (a_valid[kNeck] && a_valid[kSpine2]) {
				const Math::Vec3 u = (a_pos[kNeck] - a_pos[kSpine2]).Normalized();
				if (u.LengthSq() > 1e-6f) {
					up = u;
				}
			}

			Math::Vec3 right{ 1.0f, 0.0f, 0.0f };
			if (a_valid[kLUpperArm] && a_valid[kRUpperArm]) {
				const Math::Vec3 r = (a_pos[kRUpperArm] - a_pos[kLUpperArm]).Normalized();
				if (r.LengthSq() > 1e-6f) {
					right = r;
				}
			} else if (a_valid[kLClavicle] && a_valid[kRClavicle]) {
				const Math::Vec3 r = (a_pos[kRClavicle] - a_pos[kLClavicle]).Normalized();
				if (r.LengthSq() > 1e-6f) {
					right = r;
				}
			}

			right = (right - up * right.Dot(up)).Normalized();
			if (right.LengthSq() < 1e-6f) {
				const Math::Vec3 fb = (std::abs(up.x) < 0.8f) ? Math::Vec3{ 1.0f, 0.0f, 0.0f } : Math::Vec3{ 0.0f, 1.0f, 0.0f };
				right = (fb - up * fb.Dot(up)).Normalized();
			}

			Math::Vec3 fwd = up.Cross(right).Normalized();
			if (a_valid[kNeck] && (a_valid[kLClavicle] || a_valid[kRClavicle])) {
				const Math::Vec3 midClav = (a_valid[kLClavicle] && a_valid[kRClavicle])
				                               ? ((a_pos[kLClavicle] + a_pos[kRClavicle]) * 0.5f)
				                               : (a_valid[kLClavicle] ? a_pos[kLClavicle] : a_pos[kRClavicle]);
				if (fwd.Dot(midClav - a_pos[kNeck]) < -0.5f) {
					fwd = -fwd;
					right = fwd.Cross(up).Normalized();
				}
			}

			a_outRight = right;
			a_outFwd = fwd;
			a_outUp = up;
		}

		[[nodiscard]] Physics::ColliderSet BuildFromSampledPositions(
			const HairDiscovery::HeadEllipsoid&                                         a_headEllipsoid,
			const std::array<Math::Vec3, HairDiscovery::SkeletonBoneCache::kBoneCount>& a_pos,
			const std::array<bool, HairDiscovery::SkeletonBoneCache::kBoneCount>&       a_valid,
			const HairDiscovery::BodySurfaceProfile*                                    a_bodySurface)
		{
			Physics::ColliderSet out;
			if (a_headEllipsoid.valid) {
				out.head.valid = true;
				out.head.center = a_headEllipsoid.center;
				out.head.radii = a_headEllipsoid.radii;
				out.face = a_headEllipsoid.face;
			}

			constexpr auto kHead = Idx(HairDiscovery::CollisionBoneId::kHead);
			constexpr auto kNeck = Idx(HairDiscovery::CollisionBoneId::kNeck);
			constexpr auto kSpine2 = Idx(HairDiscovery::CollisionBoneId::kSpine2);
			constexpr auto kSpine1 = Idx(HairDiscovery::CollisionBoneId::kSpine1);
			constexpr auto kSpine0 = Idx(HairDiscovery::CollisionBoneId::kSpine0);
			constexpr auto kPelvis = Idx(HairDiscovery::CollisionBoneId::kPelvis);
			constexpr auto kLClavicle = Idx(HairDiscovery::CollisionBoneId::kLClavicle);
			constexpr auto kRClavicle = Idx(HairDiscovery::CollisionBoneId::kRClavicle);
			constexpr auto kLUpperArm = Idx(HairDiscovery::CollisionBoneId::kLUpperArm);
			constexpr auto kRUpperArm = Idx(HairDiscovery::CollisionBoneId::kRUpperArm);
			constexpr auto kLForearm = Idx(HairDiscovery::CollisionBoneId::kLForearm);
			constexpr auto kRForearm = Idx(HairDiscovery::CollisionBoneId::kRForearm);
			constexpr auto kLBreast = Idx(HairDiscovery::CollisionBoneId::kLBreast);
			constexpr auto kRBreast = Idx(HairDiscovery::CollisionBoneId::kRBreast);

			float shoulderSpan = 27.0f;
			if (a_valid[kLUpperArm] && a_valid[kRUpperArm]) {
				shoulderSpan = std::clamp((a_pos[kLUpperArm] - a_pos[kRUpperArm]).Length(), 18.0f, 38.0f);
			}

			Math::Vec3 torsoRight{}, torsoFwd{}, torsoUp{};
			ComputeTorsoBasis(a_pos, a_valid, torsoRight, torsoFwd, torsoUp);

			if (a_valid[kNeck] || a_valid[kSpine2]) {
				out.torsoValid = true;
				out.torsoOrigin = a_valid[kNeck] ? a_pos[kNeck] : (a_pos[kSpine2] + torsoUp * 22.0f);
				out.torsoRight = torsoRight;
				out.torsoFwd = torsoFwd;
				out.torsoUp = torsoUp;
			}

			const bool hasProfile = (a_bodySurface != nullptr) && a_bodySurface->valid && out.torsoValid;
			float      liveScale = 1.0f;
			if (hasProfile && a_valid[kNeck] && a_valid[kSpine2] && a_bodySurface->bindNeckToSpine2Len > 5.0f) {
				liveScale = std::clamp((a_pos[kNeck] - a_pos[kSpine2]).Length() / a_bodySurface->bindNeckToSpine2Len, 0.75f, 1.35f);
			}

			// Articulated live Torso/Chest/Back/Armor radial envelope tracking live Neck->Spine2->Spine1->Spine0->Pelvis
			if (hasProfile && a_bodySurface->torsoGrid.valid) {
				out.torsoSurface = a_bodySurface->torsoGrid;
				if (std::abs(liveScale - 1.0f) > 0.02f) {
					for (float& r : out.torsoSurface.radii) {
						r *= liveScale;
					}
					out.torsoSurface.maxRadius *= liveScale;
				}

				struct SpineKnot
				{
					float z;
					float x;
					float y;
				};
				std::array<SpineKnot, 5> knots{};
				std::size_t              knotCount = 0;
				auto                     pushKnot = [&](std::size_t a_id) {
                    if (a_valid[a_id] && knotCount < knots.size()) {
                        const Math::Vec3 rel = a_pos[a_id] - out.torsoOrigin;
                        knots[knotCount++] = { rel.Dot(torsoUp), rel.Dot(torsoRight), rel.Dot(torsoFwd) };
                    }
				};
				pushKnot(kNeck);
				pushKnot(kSpine2);
				pushKnot(kSpine1);
				pushKnot(kSpine0);
				pushKnot(kPelvis);
				std::sort(knots.begin(), knots.begin() + static_cast<std::ptrdiff_t>(knotCount), [](const SpineKnot& a_a, const SpineKnot& a_b) {
					return a_a.z > a_b.z;
				});

				if (knotCount > 0) {
					for (std::size_t r = 0; r < Physics::TorsoSurfaceGrid::kZRows; ++r) {
						const float zRow = Physics::TorsoSurfaceGrid::kZMin + static_cast<float>(r) * Physics::TorsoSurfaceGrid::kZStep;
						float       spineX = 0.0f, spineY = 0.0f;
						if (zRow >= knots[0].z) {
							spineX = knots[0].x;
							spineY = knots[0].y;
						} else if (zRow <= knots[knotCount - 1].z) {
							spineX = knots[knotCount - 1].x;
							spineY = knots[knotCount - 1].y;
						} else {
							for (std::size_t k = 0; k + 1 < knotCount; ++k) {
								if (zRow >= knots[k + 1].z) {
									const float span = knots[k].z - knots[k + 1].z;
									const float t = (span > 1e-4f) ? std::clamp((knots[k].z - zRow) / span, 0.0f, 1.0f) : 0.0f;
									spineX = knots[k].x + (knots[k + 1].x - knots[k].x) * t;
									spineY = knots[k].y + (knots[k + 1].y - knots[k].y) * t;
									break;
								}
							}
						}
						out.torsoSurface.centerX[r] = spineX;
						out.torsoSurface.centerY[r] = spineY + out.torsoSurface.spineFwdOffset[r] * liveScale;
					}
				}
			}

			const bool useExactTorso = out.torsoSurface.valid;

			// 0: Neck (kept strictly below skull/jaw/ears so it never inflates upper-head hair)
			if (a_valid[kHead] && a_valid[kNeck]) {
				const Math::Vec3 b = a_valid[kSpine2] ? Lerp(a_pos[kNeck], a_pos[kSpine2], 0.16f) : (a_pos[kNeck] + Math::Vec3{ 0.0f, 0.0f, -3.5f });
				const bool       fit = hasProfile && a_bodySurface->neck.valid;
				const float      rad = fit ? (a_bodySurface->neck.radius * liveScale) : (0.145f * shoulderSpan);
				out.capsules[0] = { true, Lerp(a_pos[kHead], a_pos[kNeck], 0.72f), b, rad, fit };
			}
			// 1: Upper Torso (slim inner core when torsoSurface is active, full parametric fallback otherwise)
			if (a_valid[kNeck] && a_valid[kSpine2]) {
				const float rad = (useExactTorso ? 0.19f : 0.29f) * shoulderSpan;
				out.capsules[1] = { true, Lerp(a_pos[kNeck], a_pos[kSpine2], 0.28f), a_pos[kSpine2], rad, false };
			}
			// 2: Lower Torso (Mid Back — parametric fallback only when torsoSurface is unavailable)
			if (!useExactTorso && a_valid[kSpine2] && a_valid[kSpine1]) {
				out.capsules[2] = { true, a_pos[kSpine2], a_pos[kSpine1], 0.26f * shoulderSpan, false };
			}
			// 3: Left Shoulder (Clavicle -> UpperArm, top-aligned to real shoulder skin / armor ridge;
			//    cap inner collarbone lift so high outer pauldron spikes never float beside the neck)
			if (a_valid[kLClavicle] && a_valid[kLUpperArm]) {
				const bool       fit = hasProfile && a_bodySurface->lShoulder.valid;
				const float      rad = fit ? (a_bodySurface->lShoulder.radius * liveScale) : (0.14f * shoulderSpan);
				const float      upOff = fit ? (a_bodySurface->lShoulder.upOffset * liveScale) : (-0.80f * liveScale);
				const float      innerUpOff = (std::min)(upOff, 0.25f * liveScale);
				const Math::Vec3 a = Lerp(a_pos[kLClavicle], a_pos[kLUpperArm], 0.22f) + torsoUp * innerUpOff;
				const Math::Vec3 b = a_pos[kLUpperArm] + torsoUp * upOff;
				out.capsules[3] = { true, a, b, rad, fit };
			}
			// 4: Right Shoulder (Clavicle -> UpperArm, top-aligned to real shoulder skin / armor ridge)
			if (a_valid[kRClavicle] && a_valid[kRUpperArm]) {
				const bool       fit = hasProfile && a_bodySurface->rShoulder.valid;
				const float      rad = fit ? (a_bodySurface->rShoulder.radius * liveScale) : (0.14f * shoulderSpan);
				const float      upOff = fit ? (a_bodySurface->rShoulder.upOffset * liveScale) : (-0.80f * liveScale);
				const float      innerUpOff = (std::min)(upOff, 0.25f * liveScale);
				const Math::Vec3 a = Lerp(a_pos[kRClavicle], a_pos[kRUpperArm], 0.22f) + torsoUp * innerUpOff;
				const Math::Vec3 b = a_pos[kRUpperArm] + torsoUp * upOff;
				out.capsules[4] = { true, a, b, rad, fit };
			}
			// 5: Left Upper Arm
			if (a_valid[kLUpperArm] && a_valid[kLForearm]) {
				const bool  fit = hasProfile && a_bodySurface->lUpperArm.valid;
				const float rad = fit ? (a_bodySurface->lUpperArm.radius * liveScale) : (0.165f * shoulderSpan);
				out.capsules[5] = { true, a_pos[kLUpperArm], Lerp(a_pos[kLUpperArm], a_pos[kLForearm], 0.85f), rad, fit };
			}
			// 6: Right Upper Arm
			if (a_valid[kRUpperArm] && a_valid[kRForearm]) {
				const bool  fit = hasProfile && a_bodySurface->rUpperArm.valid;
				const float rad = fit ? (a_bodySurface->rUpperArm.radius * liveScale) : (0.165f * shoulderSpan);
				out.capsules[6] = { true, a_pos[kRUpperArm], Lerp(a_pos[kRUpperArm], a_pos[kRForearm], 0.85f), rad, fit };
			}
			// 7: Lower Torso / Waist (parametric fallback when torsoSurface doesn't cover lower waist)
			if ((!useExactTorso || out.torsoSurface.activeZMin > -34.0f) && a_valid[kSpine1] && a_valid[kSpine0]) {
				out.capsules[7] = { true, a_pos[kSpine1], a_pos[kSpine0], 0.25f * shoulderSpan, false };
			}
			// 8: Pelvis / Hips (parametric fallback when torsoSurface doesn't cover pelvis)
			if ((!useExactTorso || out.torsoSurface.activeZMin > -42.0f) && a_valid[kPelvis] && (a_valid[kSpine0] || a_valid[kSpine1])) {
				const Math::Vec3 start = a_valid[kSpine0] ? a_pos[kSpine0] : a_pos[kSpine1];
				const Math::Vec3 dir = (a_pos[kPelvis] - start).Normalized();
				const Math::Vec3 end = a_pos[kPelvis] + ((dir.LengthSq() > 1e-6f) ? dir * 4.0f : Math::Vec3{ 0.0f, 0.0f, -4.0f });
				out.capsules[8] = { true, start, end, 0.30f * shoulderSpan, false };
			}
			// 9: Front Chest / Bust (parametric fallback when torsoSurface is unavailable)
			if (!useExactTorso && a_valid[kNeck] && a_valid[kSpine2]) {
				const bool       hasBreastBones = a_valid[kLBreast] || a_valid[kRBreast];
				const float      tChest = hasBreastBones ? 0.50f : 0.52f;
				const float      fwdOff = hasBreastBones ? 0.20f : 0.22f;
				const float      halfW = (hasBreastBones ? 0.20f : 0.21f) * shoulderSpan;
				const float      chestRad = (hasBreastBones ? 0.24f : 0.25f) * shoulderSpan;
				const Math::Vec3 chestBase = Lerp(a_pos[kNeck], a_pos[kSpine2], tChest);
				const Math::Vec3 chestCenter = chestBase + torsoFwd * (fwdOff * shoulderSpan);
				out.capsules[9] = {
					true,
					chestCenter - torsoRight * halfW,
					chestCenter + torsoRight * halfW,
					chestRad,
					false
				};
			}
			// 10-11: Live Left / Right Breast colliders (present on XPMSSE / CBBE / 3BA / BHUNP skeletons)
			if (a_valid[kLBreast]) {
				const bool fit = hasProfile && a_bodySurface->lBreast.valid;
				if (fit) {
					const auto&      lb = a_bodySurface->lBreast;
					const Math::Vec3 c = a_pos[kLBreast] + torsoFwd * (lb.fwdOffset * liveScale) + torsoUp * (lb.upOffset * liveScale);
					out.capsules[10] = { true, a_pos[kLBreast], c, lb.radius * liveScale, true };
				} else {
					out.capsules[10] = {
						true,
						a_pos[kLBreast],
						a_pos[kLBreast] + torsoFwd * (0.08f * shoulderSpan),
						0.17f * shoulderSpan,
						false
					};
				}
			}
			if (a_valid[kRBreast]) {
				const bool fit = hasProfile && a_bodySurface->rBreast.valid;
				if (fit) {
					const auto&      rb = a_bodySurface->rBreast;
					const Math::Vec3 c = a_pos[kRBreast] + torsoFwd * (rb.fwdOffset * liveScale) + torsoUp * (rb.upOffset * liveScale);
					out.capsules[11] = { true, a_pos[kRBreast], c, rb.radius * liveScale, true };
				} else {
					out.capsules[11] = {
						true,
						a_pos[kRBreast],
						a_pos[kRBreast] + torsoFwd * (0.08f * shoulderSpan),
						0.17f * shoulderSpan,
						false
					};
				}
			}
			// 12: Upper Back / Shoulder Blades (parametric fallback when torsoSurface is unavailable)
			if (!useExactTorso && a_valid[kNeck] && a_valid[kSpine2]) {
				const Math::Vec3 ubCenter = Lerp(a_pos[kNeck], a_pos[kSpine2], 0.34f) - torsoFwd * (0.04f * shoulderSpan);
				const float      ubHalfW = 0.32f * shoulderSpan;
				out.capsules[12] = {
					true,
					ubCenter - torsoRight * ubHalfW,
					ubCenter + torsoRight * ubHalfW,
					0.25f * shoulderSpan,
					false
				};
			}
			// 13: Mid Ribcage (parametric fallback when torsoSurface is unavailable)
			if (!useExactTorso && a_valid[kNeck] && a_valid[kSpine2]) {
				const Math::Vec3 ribCenter = Lerp(a_pos[kNeck], a_pos[kSpine2], 0.78f) + torsoFwd * (0.04f * shoulderSpan);
				const float      ribHalfW = 0.20f * shoulderSpan;
				out.capsules[13] = {
					true,
					ribCenter - torsoRight * ribHalfW,
					ribCenter + torsoRight * ribHalfW,
					0.25f * shoulderSpan,
					false
				};
			}
			// 14-15: Back Shoulders / Trapezius (parametric fallback ONLY when exact TorsoSurfaceGrid is unavailable;
			// when TorsoSurfaceGrid is active, it models the exact organic upper back without circular pipe halos!)
			if (!useExactTorso && a_valid[kNeck]) {
				const Math::Vec3 neckBase = a_valid[kSpine2]
				                                ? Lerp(a_pos[kNeck], a_pos[kSpine2], 0.22f)
				                                : (a_pos[kNeck] - torsoUp * (0.18f * shoulderSpan));
				if (a_valid[kLUpperArm]) {
					const Math::Vec3 lBack = a_pos[kLUpperArm] - torsoFwd * (0.08f * shoulderSpan);
					out.capsules[14] = { true, neckBase - torsoRight * (0.08f * shoulderSpan), lBack, 0.16f * shoulderSpan, false };
				}
				if (a_valid[kRUpperArm]) {
					const Math::Vec3 rBack = a_pos[kRUpperArm] - torsoFwd * (0.08f * shoulderSpan);
					out.capsules[15] = { true, neckBase + torsoRight * (0.08f * shoulderSpan), rBack, 0.16f * shoulderSpan, false };
				}
			}
			// 16-17: Mesh-fitted Left / Right Armor Pauldron Domes (ONLY when armored pauldrons protrude beyond the arm!)
			if (hasProfile && a_bodySurface->hasEquippedBodyArmor && a_bodySurface->lPauldron.valid && a_valid[kLUpperArm]) {
				const auto& lp = a_bodySurface->lPauldron;
				const float armRef = a_bodySurface->lUpperArm.valid ? a_bodySurface->lUpperArm.radius : 3.8f;
				if (lp.radius > armRef + 0.45f) {
					const Math::Vec3 c = a_pos[kLUpperArm] - torsoRight * (lp.outOffset * liveScale) +
					                     torsoFwd * (lp.fwdOffset * liveScale) + torsoUp * (lp.upOffset * liveScale);
					out.capsules[16] = { true, c - torsoUp * 0.4f, c + torsoUp * 0.4f, lp.radius * liveScale, true };
				}
			}
			if (hasProfile && a_bodySurface->hasEquippedBodyArmor && a_bodySurface->rPauldron.valid && a_valid[kRUpperArm]) {
				const auto& rp = a_bodySurface->rPauldron;
				const float armRef = a_bodySurface->rUpperArm.valid ? a_bodySurface->rUpperArm.radius : 3.8f;
				if (rp.radius > armRef + 0.45f) {
					const Math::Vec3 c = a_pos[kRUpperArm] + torsoRight * (rp.outOffset * liveScale) +
					                     torsoFwd * (rp.fwdOffset * liveScale) + torsoUp * (rp.upOffset * liveScale);
					out.capsules[17] = { true, c - torsoUp * 0.4f, c + torsoUp * 0.4f, rp.radius * liveScale, true };
				}
			}
			// 18-19: Mesh-fitted Left / Right Elbow / Upper Forearm Capsules (stays on real arm without extrapolating past bent elbow)
			if (hasProfile && a_bodySurface->lForearm.valid && a_valid[kLUpperArm] && a_valid[kLForearm]) {
				out.capsules[18] = {
					true,
					Lerp(a_pos[kLUpperArm], a_pos[kLForearm], 0.78f),
					Lerp(a_pos[kLUpperArm], a_pos[kLForearm], 1.04f),
					a_bodySurface->lForearm.radius * liveScale,
					true
				};
			}
			if (hasProfile && a_bodySurface->rForearm.valid && a_valid[kRUpperArm] && a_valid[kRForearm]) {
				out.capsules[19] = {
					true,
					Lerp(a_pos[kRUpperArm], a_pos[kRForearm], 0.78f),
					Lerp(a_pos[kRUpperArm], a_pos[kRForearm], 1.04f),
					a_bodySurface->rForearm.radius * liveScale,
					true
				};
			}

			return out;
		}
	}

	Physics::ColliderSet BuildHeadSpaceColliders(
		const HairDiscovery::HeadEllipsoid&       a_headEllipsoid,
		const HairDiscovery::SkeletonBoneCache&   a_bones,
		Math::Transform*                          a_outHeadWorld,
		const HairDiscovery::BodySurfaceProfile*  a_bodySurface)
	{
		const auto* headObj = a_bones.bones[Idx(HairDiscovery::CollisionBoneId::kHead)].get();
		if (a_outHeadWorld) {
			*a_outHeadWorld = headObj ? Math::FromNi(headObj->world) : Math::Transform{};
		}
		if (!headObj) {
			Physics::ColliderSet out;
			if (a_headEllipsoid.valid) {
				out.head.valid = true;
				out.head.center = a_headEllipsoid.center;
				out.head.radii = a_headEllipsoid.radii;
				out.face = a_headEllipsoid.face;
			}
			return out;
		}

		std::array<Math::Vec3, HairDiscovery::SkeletonBoneCache::kBoneCount> pos{};
		std::array<bool, HairDiscovery::SkeletonBoneCache::kBoneCount>       valid{};
		a_bones.SampleHeadSpacePositions(pos, valid);
		return BuildFromSampledPositions(a_headEllipsoid, pos, valid, a_bodySurface);
	}

	Physics::ColliderSet BuildNeutralRestColliders(
		const HairDiscovery::HeadEllipsoid&       a_headEllipsoid,
		const HairDiscovery::SkeletonBoneCache&   a_bones,
		Math::Transform*                          a_outHeadWorld,
		const HairDiscovery::BodySurfaceProfile*  a_bodySurface)
	{
		const auto* headObj = a_bones.bones[Idx(HairDiscovery::CollisionBoneId::kHead)].get();
		if (a_outHeadWorld) {
			*a_outHeadWorld = headObj ? Math::FromNi(headObj->world) : Math::Transform{};
		}
		if (!headObj) {
			Physics::ColliderSet out;
			if (a_headEllipsoid.valid) {
				out.head.valid = true;
				out.head.center = a_headEllipsoid.center;
				out.head.radii = a_headEllipsoid.radii;
				out.face = a_headEllipsoid.face;
			}
			return out;
		}

		std::array<Math::Vec3, HairDiscovery::SkeletonBoneCache::kBoneCount> pos{};
		std::array<bool, HairDiscovery::SkeletonBoneCache::kBoneCount>       valid{};
		a_bones.SampleHeadSpacePositions(pos, valid);

		constexpr auto kHead = Idx(HairDiscovery::CollisionBoneId::kHead);
		constexpr auto kNeck = Idx(HairDiscovery::CollisionBoneId::kNeck);
		if (!valid[kNeck]) {
			return BuildFromSampledPositions(a_headEllipsoid, pos, valid, a_bodySurface);
		}

		Math::Vec3 torsoRight{}, torsoFwd{}, torsoUp{};
		ComputeTorsoBasis(pos, valid, torsoRight, torsoFwd, torsoUp);

		const RestFrame::BindHeadFrame frame = ResolveBindHeadFrame(pos, valid, a_bodySurface);

		// The live torso pose (arms included) is kept, only re-hung under the head in the bind-pose relation, so
		// inspecting mid head-turn or mid-nod never skews the rest pose.
		std::array<Math::Vec3, HairDiscovery::SkeletonBoneCache::kBoneCount> neutralPos{};
		for (std::size_t i = 0; i < HairDiscovery::SkeletonBoneCache::kBoneCount; ++i) {
			if (!valid[i]) {
				continue;
			}
			if (i == kHead) {
				neutralPos[i] = { 0.0f, 0.0f, 0.0f };
			} else {
				const Math::Vec3 rel = pos[i] - pos[kNeck];
				neutralPos[i] = RestFrame::TorsoLocalToHead(frame, { rel.Dot(torsoRight), rel.Dot(torsoFwd), rel.Dot(torsoUp) });
			}
		}

		return BuildFromSampledPositions(a_headEllipsoid, neutralPos, valid, a_bodySurface);
	}

	RestFrame::BindHeadFrame ResolveBindHeadFrame(
		const std::array<Math::Vec3, HairDiscovery::SkeletonBoneCache::kBoneCount>& a_pos,
		const std::array<bool, HairDiscovery::SkeletonBoneCache::kBoneCount>&       a_valid,
		const HairDiscovery::BodySurfaceProfile*                                    a_bodySurface) noexcept
	{
		if (a_bodySurface && a_bodySurface->valid && a_bodySurface->hasBindHead) {
			return RestFrame::SkinBindHeadFrame(a_bodySurface->bindHeadToTorso, a_bodySurface->bindNeckInTorso);
		}
		constexpr auto kHead = Idx(HairDiscovery::CollisionBoneId::kHead);
		constexpr auto kNeck = Idx(HairDiscovery::CollisionBoneId::kNeck);
		const float    neckDist = (a_valid[kHead] && a_valid[kNeck])
		                              ? std::clamp((a_pos[kHead] - a_pos[kNeck]).Length(), 4.0f, 14.0f)
		                              : RestFrame::kCanonicalBindNeck.Length();
		return RestFrame::CanonicalBindHeadFrame(neckDist);
	}
}
