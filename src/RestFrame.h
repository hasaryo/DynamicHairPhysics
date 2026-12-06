#pragma once

#include "MathTypes.h"

#include <cmath>

// Bind-pose relation between the head bone and the torso, used to place the rest-pose body colliders.
// Pure math (no game types) so the offline tests can exercise it.
namespace DynamicSmpHair::RestFrame
{
	// Vanilla skeleton reference pose sampled in head space: Neck at (0,-1.4,-7.3) and Spine2 at (0,-4.4,-29.1),
	// so the Neck->Spine2 line leans about 7.8 degrees forward of the head's up axis.
	inline constexpr Math::Vec3 kCanonicalBindNeck{ 0.0f, -1.4f, -7.3f };
	inline constexpr float      kCanonicalTorsoLeanRad = 0.13678f;  // atan2(3.0, 21.8)

	struct BindHeadFrame
	{
		bool            fromSkin{ false };
		Math::Transform torsoToHead{};  // bind torso space (right, fwd, up) -> head bone space
		Math::Vec3      neckInTorso{};  // bind Neck position in bind torso space
	};

	// Fallback when no skinned mesh links the Head bone to the torso: the vanilla reference lean, with the Neck at
	// the live head-to-neck distance.
	[[nodiscard]] inline BindHeadFrame CanonicalBindHeadFrame(float a_neckDist) noexcept
	{
		const float s = std::sin(kCanonicalTorsoLeanRad);
		const float c = std::cos(kCanonicalTorsoLeanRad);

		BindHeadFrame f;
		f.fromSkin = false;
		f.torsoToHead.rot = Math::Mat3::FromColumns(
			{ 1.0f, 0.0f, 0.0f },  // torso right
			{ 0.0f, c, -s },       // torso forward
			{ 0.0f, s, c });       // torso up (leans toward the face)
		f.torsoToHead.pos = kCanonicalBindNeck.Normalized() * a_neckDist;
		f.torsoToHead.scale = 1.0f;
		f.neckInTorso = {};
		return f;
	}

	[[nodiscard]] inline BindHeadFrame SkinBindHeadFrame(
		const Math::Transform& a_bindHeadToTorso,
		const Math::Vec3&      a_bindNeckInTorso) noexcept
	{
		BindHeadFrame f;
		f.fromSkin = true;
		f.torsoToHead = a_bindHeadToTorso.Inverse();
		f.neckInTorso = a_bindNeckInTorso;
		return f;
	}

	// Maps a point given relative to the Neck in torso axes (right, fwd, up) into bind-pose head space.
	[[nodiscard]] inline Math::Vec3 TorsoLocalToHead(const BindHeadFrame& a_frame, const Math::Vec3& a_neckRelTorsoLocal) noexcept
	{
		return a_frame.torsoToHead.ApplyPoint(a_frame.neckInTorso + a_neckRelTorsoLocal);
	}

	// Torso up axis expressed in head space (for logging and checks).
	[[nodiscard]] inline Math::Vec3 TorsoUpInHead(const BindHeadFrame& a_frame) noexcept
	{
		return a_frame.torsoToHead.ApplyVector({ 0.0f, 0.0f, 1.0f }).Normalized();
	}

	// Forward lean of the torso up axis relative to the head's up axis, in degrees (positive = leans toward the face).
	[[nodiscard]] inline float TorsoLeanDeg(const BindHeadFrame& a_frame) noexcept
	{
		const Math::Vec3 up = TorsoUpInHead(a_frame);
		return std::atan2(up.y, up.z) * 57.29577951308232f;
	}

	// Places a head-part mesh's Head bone in bind torso space using bone POSITIONS only. Meshes authored on different
	// skeletons agree on where bones sit in model space but can disagree by 10+ degrees on a bone's orientation, so
	// chaining through the anchor bone's rotation would swing the head around that bone. Both meshes' skin spaces
	// are model space, so only the anchor offset is carried over; the head's own orientation comes from the part
	// mesh, which is mostly weighted to it and therefore authored to match the live skeleton.
	[[nodiscard]] inline Math::Transform HeadToTorsoFromPositions(
		const Math::Mat3&      a_refSkinToTorsoRot,
		const Math::Vec3&      a_anchorInTorso,
		const Math::Transform& a_partHeadSkinToBone,
		const Math::Transform& a_partAnchorSkinToBone) noexcept
	{
		const Math::Transform headBind = a_partHeadSkinToBone.Inverse();  // Head bone -> part skin space
		const Math::Vec3      anchorSkin = a_partAnchorSkinToBone.Inverse().pos;
		Math::Transform       out;
		out.rot = a_refSkinToTorsoRot.MulMat(headBind.rot);
		out.pos = a_anchorInTorso + a_refSkinToTorsoRot.MulVec(headBind.pos - anchorSkin);
		out.scale = headBind.scale;
		return out;
	}

	// Rejects skin data that would put the head somewhere a humanoid head cannot be: far from the neck, below it,
	// facing away from the torso, tilted past 40 degrees, or with the torso leaning outside 0..20 degrees under it
	// (vanilla bind is ~7.8 degrees forward).
	[[nodiscard]] inline bool IsPlausibleBindHead(
		const Math::Transform& a_bindHeadToTorso,
		const Math::Vec3&      a_bindNeckInTorso) noexcept
	{
		if (!a_bindHeadToTorso.pos.IsFinite() || !std::isfinite(a_bindHeadToTorso.scale) ||
		    a_bindHeadToTorso.scale < 0.5f || a_bindHeadToTorso.scale > 2.0f) {
			return false;
		}
		const Math::Vec3 neckToHead = a_bindHeadToTorso.pos - a_bindNeckInTorso;
		const float      dist = neckToHead.Length();
		if (dist < 3.0f || dist > 16.0f || neckToHead.z < 2.5f) {
			return false;
		}
		const Math::Vec3 headUp = a_bindHeadToTorso.rot.MulVec({ 0.0f, 0.0f, 1.0f }).Normalized();
		const Math::Vec3 headFwd = a_bindHeadToTorso.rot.MulVec({ 0.0f, 1.0f, 0.0f }).Normalized();
		if (!headUp.IsFinite() || !headFwd.IsFinite()) {
			return false;
		}
		if (headUp.z <= 0.766f || headFwd.y <= 0.5f) {
			return false;
		}
		const Math::Vec3 torsoUpInHead = a_bindHeadToTorso.rot.Transpose().MulVec({ 0.0f, 0.0f, 1.0f });
		const float      leanDeg = std::atan2(torsoUpInHead.y, torsoUpInHead.z) * 57.29577951308232f;
		return std::isfinite(leanDeg) && leanDeg >= 0.0f && leanDeg <= 20.0f;
	}
}
