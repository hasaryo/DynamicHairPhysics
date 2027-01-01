#pragma once

#include "HairAnalyzer.h"
#include "MathTypes.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace DynamicHairPhysics::Physics
{
	struct EllipsoidCollider
	{
		bool       valid{ false };
		Math::Vec3 center{};
		Math::Vec3 radii{ 6.5f, 7.5f, 6.2f };
	};

	// The front of the actor's own head mesh (head space): how far forward the skin reaches at each (x, z). The head
	// ellipsoid fits the skull, but brows, nose, cheeks and mouth reach up to 3 units past it, where bangs hang.
	struct FaceSurface
	{
		static constexpr std::size_t kCols = 41;  // x -8 .. 8
		static constexpr std::size_t kRows = 51;  // z -8 .. 12
		static constexpr float       kStep = 0.4f;
		static constexpr float       kXMin = -8.0f;
		static constexpr float       kZMin = -8.0f;
		static constexpr float       kNoSkin = -1000.0f;

		std::array<float, kCols * kRows>      skinY{};
		std::array<Math::Vec3, kCols * kRows> normal{};
		// 1 where the skin faces forward, fading to 0 where it turns to the side of the head: hair there hangs
		// beside the face, not in front of it.
		std::array<float, kCols * kRows>      facing{};
	};

	// Null when the vertices do not describe a face.
	[[nodiscard]] std::shared_ptr<const FaceSurface> BuildFaceSurface(const std::vector<Math::Vec3>& a_headVerts);

	struct FaceContact
	{
		float      ahead{ 0.0f };  // along y: how far in front of the skin, negative inside the face
		float      gap{ 0.0f };    // the same as a distance to the skin
		float      facing{ 0.0f };
		Math::Vec3 normal{ 0.0f, 1.0f, 0.0f };
	};

	// False beside, above or below the face.
	[[nodiscard]] bool EvalFace(const Math::Vec3& a_p, const FaceSurface& a_face, FaceContact& a_out) noexcept;

	inline constexpr float kNoFaceFloor = -1000.0f;

	// The gap a point that rests at a_rest has to keep: a_margin, or what it has at rest if that is less.
	// kNoFaceFloor for hair that does not hang in front of the face.
	[[nodiscard]] float FaceFloor(const Math::Vec3& a_rest, const FaceSurface& a_face, float a_margin) noexcept;

	// Moves the point until it keeps the gap; true when it moved.
	bool KeepOutOfFace(
		Math::Vec3&        a_ioPoint,
		const FaceSurface& a_face,
		float              a_floor,
		Math::Vec3*        a_outPushNormal = nullptr) noexcept;

	struct CapsuleCollider
	{
		bool       valid{ false };
		Math::Vec3 a{};
		Math::Vec3 b{};
		float      radius{ 4.0f };
		bool       isFitted{ false };
	};

	// Articulated cylindrical radial envelope fitted directly from the actor's live body + armor meshes.
	// Radii are measured around the per-height spine centerline (centerX, centerY) in live torso space.
	struct TorsoSurfaceGrid
	{
		static constexpr std::size_t kZRows = 28;
		static constexpr std::size_t kThetaCols = 36;
		static constexpr float       kZMin = -50.0f;
		static constexpr float       kZMax = 4.0f;
		static constexpr float       kZStep = (kZMax - kZMin) / static_cast<float>(kZRows - 1);

		bool                                   valid{ false };
		std::array<float, kZRows * kThetaCols> radii{};
		std::array<float, kZRows>              centerX{};
		std::array<float, kZRows>              centerY{};
		std::array<float, kZRows>              spineFwdOffset{};
		float                                  maxRadius{ 0.0f };
		float                                  activeZMin{ kZMin };
		float                                  activeZMax{ kZMax };
	};

	// How far the body collision zone extends above the Neck for back-side hair (side < 0). Armor collars that
	// rise past the Neck fill grid rows above z_t = 0 (up to the grid top); a bare body stops at 0 through the
	// nape taper, so it gets no lift. Front and undecided hair keep the bare-neck fade, so collar fills never push
	// bangs off the throat.
	[[nodiscard]] inline float CollarMaskLift(const TorsoSurfaceGrid& a_grid, std::int8_t a_side) noexcept
	{
		if (a_side >= 0 || !a_grid.valid) {
			return 0.0f;
		}
		return std::clamp(a_grid.activeZMax, 0.0f, TorsoSurfaceGrid::kZMax);
	}

	// Extra torso clearance for back hair (side strength -1 back .. +1 front). Card faces bridge the back between
	// vertices and the fitted envelope keeps a robust, not absolute, maximum, so back strands sit a little further
	// out; while walking the body also moves under the hair (a_walkMotion, see TorsoBackMotion), capped at 0.8.
	// Smooth in the side strength so there is no seam where the side hint flips.
	[[nodiscard]] inline float BackHairExtraMargin(float a_sideStrength, float a_walkMotion = 0.0f) noexcept
	{
		return (0.25f + std::clamp(a_walkMotion, 0.0f, 0.8f)) * std::clamp(-a_sideStrength, 0.0f, 1.0f);
	}

	// The torso frame of a collider set (head space), kept from one frame to the next.
	struct TorsoFrame
	{
		bool       valid{ false };
		Math::Vec3 origin{};
		Math::Vec3 right{ 1.0f, 0.0f, 0.0f };
		Math::Vec3 fwd{ 0.0f, 1.0f, 0.0f };
		Math::Vec3 up{ 0.0f, 0.0f, 1.0f };
	};
	// How far the back (points 10 units behind the spine, Neck to lower back) moved relative to the head since the
	// last frame. Zero while standing still; walking makes it grow. A jump over 3 units is a teleport or a resumed
	// upload, not motion, and reads as 0.
	[[nodiscard]] inline float TorsoBackMotion(const TorsoFrame& a_prev, const TorsoFrame& a_now) noexcept
	{
		if (!a_prev.valid || !a_now.valid) {
			return 0.0f;
		}
		constexpr std::array<float, 4> kProbeZ{ -6.0f, -18.0f, -30.0f, -42.0f };
		float                          motion = 0.0f;
		for (const float z : kProbeZ) {
			const Math::Vec3 pNow = a_now.origin + a_now.fwd * -10.0f + a_now.up * z;
			const Math::Vec3 pPrev = a_prev.origin + a_prev.fwd * -10.0f + a_prev.up * z;
			motion = (std::max)(motion, (pNow - pPrev).Length());
		}
		return motion > 3.0f ? 0.0f : motion;
	}

	struct ColliderSet
	{
		static constexpr std::size_t kMaxCapsules = 20;
		static constexpr std::size_t kTotalPrimitives = 1 + kMaxCapsules;

		EllipsoidCollider                         head{};
		std::shared_ptr<const FaceSurface>        face;  // null when the head mesh is unknown
		std::array<CapsuleCollider, kMaxCapsules> capsules{};
		TorsoSurfaceGrid                          torsoSurface{};

		bool       torsoValid{ false };
		Math::Vec3 torsoOrigin{};
		Math::Vec3 torsoRight{ 1.0f, 0.0f, 0.0f };
		Math::Vec3 torsoFwd{ 0.0f, 1.0f, 0.0f };
		Math::Vec3 torsoUp{ 0.0f, 0.0f, 1.0f };
	};

	[[nodiscard]] inline TorsoFrame TorsoFrameOf(const ColliderSet& a_colliders) noexcept
	{
		return { a_colliders.torsoValid, a_colliders.torsoOrigin, a_colliders.torsoRight, a_colliders.torsoFwd, a_colliders.torsoUp };
	}

	void EvalEllipsoidSignedDist(
		const Math::Vec3&        a_p,
		const EllipsoidCollider& a_e,
		float&                   a_outDist,
		Math::Vec3&              a_outNormal) noexcept;

	void EvalCapsuleSignedDist(
		const Math::Vec3&      a_p,
		const CapsuleCollider& a_c,
		float&                 a_outDist,
		Math::Vec3&            a_outNormal) noexcept;

	// Fills interior holes, tapers bare neck columns up to z_t = 0, smooths angular dips, and sets activeZMin/Max.
	// Never bridges wide open neck gaps between left/right shoulder spikes or extrudes lower back radii upward
	// into empty air above the neck.
	void FinalizeTorsoSurfaceGrid(
		TorsoSurfaceGrid& a_ioGrid,
		float             a_neckRadius = 3.6f) noexcept;

	[[nodiscard]] bool EvalTorsoSurfaceSignedDist(
		const Math::Vec3&  a_p,
		const ColliderSet& a_colliders,
		float&             a_outDist,
		Math::Vec3&        a_outNormal) noexcept;

	bool ProjectPointOutsideTorsoSurfaceDirectional(
		Math::Vec3&        a_ioPoint,
		const ColliderSet& a_colliders,
		float              a_effectiveOffset,
		std::int8_t        a_sideHint,
		bool               a_useTorsoGuard,
		Math::Vec3*        a_outPushNormal = nullptr) noexcept;

	bool ProjectPointOutsideCapsuleDirectional(
		Math::Vec3&            a_ioPoint,
		const CapsuleCollider& a_cap,
		float                  a_effectiveOffset,
		std::int8_t            a_sideHint,
		bool                   a_useTorsoGuard,
		const Math::Vec3&      a_torsoFwd,
		Math::Vec3*            a_outPushNormal = nullptr) noexcept;

	// Boundary-continuous per-vertex capsule projection (continuous in sideStrength [-1..+1],
	// zero wrongComp teleport cliff, exact radial clearance guarantee).
	bool ProjectPointOutsideCapsuleSmooth(
		Math::Vec3&            a_ioPoint,
		const CapsuleCollider& a_cap,
		float                  a_effectiveOffset,
		float                  a_sideStrength,
		bool                   a_useTorsoGuard,
		const Math::Vec3&      a_torsoFwd,
		const Math::Vec3&      a_torsoRight,
		const Math::Vec3&      a_torsoOrigin,
		Math::Vec3*            a_outPushNormal = nullptr) noexcept;

	struct EdgeRelaxScratch
	{
		// The mesh's edges, sorted into pieces that share no vertex (separate locks and cards; small ones are put
		// together), each in mesh order. No piece can affect another, so they are relaxed across cores. A piece's
		// edges start at a multiple of 64, so that the bits below of two pieces are never in the same word.
		struct Piece
		{
			std::uint32_t firstEdge{ 0 };
			std::uint32_t endEdge{ 0 };
			// Reused from one relax to the next.
			std::vector<std::uint32_t> pushed;
			std::vector<std::uint32_t> ringVerts;
			std::vector<std::uint32_t> activeVerts;
			std::vector<std::uint32_t> nudged;     // ring vertices with an arc nudge in the current pass
			std::vector<std::uint32_t> passMoved;  // the vertices moved in it, which are put back outside the colliders
			std::vector<std::uint32_t> movedVerts;
		};
		std::vector<Piece>              pieces;
		std::vector<Analysis::MeshEdge> edges;
		std::vector<std::uint32_t>      pieceOf;  // of each vertex
		std::vector<std::uint32_t>      busy;     // the pieces that have a pushed vertex
		// Vertex -> incident edges (CSR). All of this is built once per edge list.
		const void*                adjEdgesKey{ nullptr };
		std::size_t                adjEdgeCount{ 0 };
		std::size_t                adjVertCount{ 0 };
		std::uint64_t              adjSignature{ 0 };
		std::vector<std::uint32_t> adjStart;
		std::vector<std::uint32_t> adjList;
		// Generation marks: a vertex is in the current relax when its mark equals markStamp (no clearing).
		std::vector<std::uint32_t> vertMark;
		std::uint32_t              markStamp{ 0 };
		std::vector<std::uint8_t>  movedFlag;
		// One bit per edge: the edges this relax works on, and those to measure in this pass and the next.
		std::vector<std::uint64_t> activeBits;
		std::vector<std::uint64_t> curBits;
		std::vector<std::uint64_t> nextBits;
		std::vector<float>         restZt;
		std::vector<float>         arcNudge;
		std::vector<Math::Vec3>    arcDir;
		std::vector<std::uint32_t> passMark;  // the pass that last moved each vertex
		std::uint32_t              passStamp{ 0 };
		std::vector<std::uint32_t> movedVerts;
	};

	using ReprojectVertexFn = void (*)(void* a_ctx, std::uint32_t a_vertIdx, Math::Vec3& a_ioHeadPos);

	// Fast on-demand PBD edge-stretch relaxation for vertices pushed over shoulders/pauldrons/arms.
	// Early-outs at near-zero cost when no active edge exceeds stretch threshold; locks zero-mobility
	// vertices (scalp, DHH-pinned, sentinel) and re-projects moved vertices outside colliders each pass.
	// Works within three rings of the pushed vertices that have an over-stretched edge, and runs up to
	// a_maxPasses passes, stopping early once a pass takes less than a tenth off the remaining stretch. Separate pieces
	// of the mesh are relaxed at the same time and stop on their own, so a_reprojectFn is called from several threads.
	bool RelaxCollisionEdgeStretch(
		std::vector<Math::Vec3>&                 a_ioHeadPos,
		const std::vector<Math::Vec3>&           a_restHeadPos,
		const std::vector<float>&                a_mobility,
		const std::vector<float>&                a_sideStrength,
		const std::vector<Analysis::MeshEdge>&   a_edges,
		const std::vector<std::uint8_t>&         a_collidedFlags,
		const Math::Vec3&                        a_torsoOrigin,
		const Math::Vec3&                        a_torsoFwd,
		const Math::Vec3&                        a_torsoRight,
		const Math::Vec3&                        a_torsoUp,
		ReprojectVertexFn                        a_reprojectFn,
		void*                                    a_reprojectCtx,
		EdgeRelaxScratch&                        a_scratch,
		int                                      a_maxPasses = 5);

	bool ProjectPointToTorsoCoronalSide(
		Math::Vec3&       a_ioPoint,
		std::int8_t       a_sideHint,
		float             a_restTorsoFwd,
		float             a_maxForwardSwing,
		const Math::Vec3& a_torsoOrigin,
		const Math::Vec3& a_torsoFwd,
		Math::Vec3*       a_outPushNormal = nullptr) noexcept;

	struct SolverConfig
	{
		float         gravity{ 380.0f };
		float         inertiaScale{ 0.85f };
		float         damping{ 0.50f };
		float         stiffness{ 0.55f };
		float         shortHairStiffness{ 0.82f };
		// How freely short/medium (shape-hold) hair moves: 0 = old shape-hold tuning (barely moves),
		// 1 = three quarters of the way to long-hair motion (default), 2 = moves like long hair.
		float         shortHairMotion{ 1.0f };
		// The same scale for bangs, which hang from the front hairline over the face.
		float         bangMotion{ 1.0f };
		// Idle sway: a slow gusting breeze that keeps resting hair moving (0 = off and hair can sleep, 2 = strong).
		// Off here so solver tests keep exact rest behaviour; the plugin passes fIdleMotion (default 1.0).
		float         idleMotion{ 0.0f };
		float         bundleStiffness{ 0.50f };
		float         collisionMargin{ 0.40f };
		// How far back hair hangs from the back: 1 = where it was modeled relative to the head, 0 = settled on the
		// live back. Collision clearance applies on top either way.
		float         backHairDistance{ 1.0f };
		// Strands the "AMD TressFX" mode finds in a hair, at most. The solver itself has no use for it.
		std::uint32_t strands{ 1000 };
		std::uint32_t maxSubsteps{ 4 };
		std::uint32_t solverIterations{ 4 };
		float         sleepThreshold{ 0.35f };
		bool          enableCollisions{ true };
		float         teleportDistance{ 60.0f };
		float         maxNodeTransport{ 12.0f };
		float         maxNodeSpeed{ 260.0f };
	};

	struct SegmentTransform
	{
		Math::Mat3 rot{};
		Math::Vec3 trans{};

		[[nodiscard]] Math::Vec3 TransformPoint(const Math::Vec3& a_restHead) const noexcept
		{
			return rot.MulVec(a_restHead) + trans;
		}
	};

	struct StepTelemetry
	{
		bool          isSleeping{ false };
		std::uint32_t substepsRun{ 0 };
		std::uint32_t activeChains{ 0 };
		std::uint32_t activeNodes{ 0 };
		std::uint32_t activeColliders{ 0 };
		std::uint32_t collisionHits{ 0 };
		float         headLinearSpeed{ 0.0f };
		float         headAngularSpeedDeg{ 0.0f };
		float         maxNodeSpeed{ 0.0f };
		float         maxTipDisplacement{ 0.0f };
		bool          teleportSnapped{ false };
	};

	struct HeadgearOverride
	{
		bool                                  active{ false };
		bool                                  isHoodMode{ false };
		std::vector<std::vector<float>>       chainNodePins;
		std::vector<std::vector<Math::Vec3>>  chainFittedRestNodes;
		bool                                  hasHelmetShell{ false };
		EllipsoidCollider                     helmetShell{};
		float                                 helmetRimMinZ{ -100.0f };
	};

	// One mesh of a hair under headgear: its own pose, the fitted one (both in head space) and how firmly the
	// headgear holds each vertex.
	struct FittedMesh
	{
		const Analysis::AnalyzedHairAsset* asset{ nullptr };
		std::vector<Math::Vec3>            origHeadVerts;
		std::vector<Math::Vec3>            fittedHeadVerts;
		std::vector<float>                 headgearPins;
	};

	// Carries the fit over to the guides. The meshes are those of one hair, so they share the guides.
	[[nodiscard]] HeadgearOverride BuildHeadgearOverrideFromPose(
		const std::vector<FittedMesh>& a_meshes,
		bool                           a_isHoodMode,
		bool                           a_hasHelmetShell,
		const EllipsoidCollider&       a_helmetShell,
		float                          a_helmetRimMinZ);

	class HairPhysicsInstance
	{
	public:
		void Initialize(
			const Analysis::AnalyzedHairAsset& a_asset,
			const ColliderSet&                 a_restColliders,
			const Math::Transform&             a_initialHeadWorld,
			float                              a_collisionMargin = 0.40f);

		void UpdateBodyColliders(
			const ColliderSet& a_restColliders,
			float              a_collisionMargin = 0.40f);

		void SetHeadgearOverride(const HeadgearOverride& a_override, const ColliderSet& a_currColliders);
		void ClearHeadgearOverride(const ColliderSet& a_currColliders);

		void ResetToRestPose(const Math::Transform& a_headWorld);
		void Wake() noexcept;
		// Offsets the idle breeze timing (0..1) so actors with the same hair do not sway in lockstep.
		void SetIdlePhase(float a_phase) noexcept { _idlePhase = a_phase - static_cast<float>(static_cast<int>(a_phase)); }

		[[nodiscard]] bool          IsInitialized() const noexcept { return _initialized; }
		[[nodiscard]] bool          IsSleeping() const noexcept { return _isSleeping; }
		[[nodiscard]] bool          HasHeadgearOverride() const noexcept { return _hasHeadgearOverride; }
		[[nodiscard]] std::uint64_t GetAssetCacheKey() const noexcept { return _assetCacheKey; }

		StepTelemetry Step(
			float                  a_dt,
			const Math::Transform& a_currHeadWorld,
			const ColliderSet&     a_colliders,
			const SolverConfig&    a_cfg);

		void ComputeSegmentTransforms(
			std::vector<SegmentTransform>& a_outTransforms,
			std::vector<std::uint32_t>&    a_outChainSegOffsets) const;

		[[nodiscard]] const std::vector<Math::Vec3>& GetChainCurrentNodes(std::size_t a_chainIdx) const
		{
			return _chains[a_chainIdx].currNodes;
		}

		[[nodiscard]] const std::vector<Math::Vec3>& GetChainActiveRestNodes(std::size_t a_chainIdx) const
		{
			return _chains[a_chainIdx].restNodes;
		}

		[[nodiscard]] const std::vector<float>& GetChainNodeHeadgearPins(std::size_t a_chainIdx) const
		{
			return _chains[a_chainIdx].nodeHeadgearPin;
		}

	private:
		struct SimChain
		{
			bool                    isRope{ false };
			bool                    isShortShapeHold{ false };
			bool                    isCurled{ false };
			bool                    isFrontChain{ false };
			bool                    isBackChain{ false };
			bool                    isBangs{ false };
			std::int32_t            parentChain{ -1 };
			std::uint16_t           parentNodeIndex{ 0 };
			std::vector<Math::Vec3> origRestNodes;
			std::vector<Math::Vec3> bindRestNodes;
			std::vector<Math::Vec3> restNodes;
			std::vector<Math::Vec3> currNodes;
			std::vector<Math::Vec3> prevNodes;
			std::vector<Math::Vec3> renderNodes;
			std::vector<Math::Vec3> vel;
			std::vector<Math::Vec3> prevVel;
			std::vector<float>      segmentLengths;
			std::vector<float>      skip2RestLengths;
			std::vector<float>      arcFromRoot;
			std::vector<float>      nodeStiffness;
			std::vector<float>      nodeRadius;
			std::vector<float>      nodeScalpRelease;
			std::vector<float>      nodeScalpPin;
			std::vector<float>      nodeBodyReach;
			std::vector<Math::Vec3> backSettle;      // this frame's move of the rest shape toward the back; empty = none
			std::vector<Math::Vec3> settledSegDirs;  // segment directions of the moved rest shape
			std::vector<float>      settledSkip2;    // its distances between every other node
			std::vector<float>      nodeFaceFloor;
			std::vector<float>      nodeHeadgearPin;
			std::vector<std::int8_t> nodeRestSide;
			std::vector<float>      nodeRestTorsoFwd;
			std::vector<Math::Vec3> restSegDirs;
			std::vector<Math::Mat3> bindRestFrames;
			std::vector<Math::Mat3> restFrames;
			std::uint32_t           flatNodeOffset{ 0 };
			std::uint32_t           segOffset{ 0 };
		};

		void RebuildChainRestGeometry(SimChain& a_sc);
		void ApplyBodyRestDrape(const ColliderSet& a_restColliders, float a_collisionMargin);
		void CalibrateRestDistances(const ColliderSet& a_restColliders);
		// Moves the rest shape of back hair toward the live back by a_amount (0..1) of the room there is.
		template <class PitchedRest, class NodePin>
		void SettleBackHair(
			const ColliderSet& a_colliders,
			float              a_collisionMargin,
			float              a_amount,
			const PitchedRest& a_pitchedRest,
			const NodePin&     a_nodePin);

		bool                                                        _initialized{ false };
		float                                                       _lastCollisionMargin{ 0.40f };
		std::uint64_t                                               _assetCacheKey{ 0 };
		std::vector<SimChain>                                       _chains;
		std::vector<std::uint32_t>                                  _chainUpdateOrder;
		std::vector<Analysis::BundleLink>                           _bundleLinks;
		std::vector<std::array<float, ColliderSet::kTotalPrimitives>> _restSignedDist;
		std::vector<float>                                          _restHelmetShellSD;
		std::vector<Math::Vec3>                                     _contactNormalSum;
		std::vector<std::uint8_t>                                   _hadContact;
		std::uint32_t                                               _totalNodes{ 0 };
		std::uint32_t                                               _totalSegments{ 0 };

		bool              _hasHeadgearOverride{ false };
		bool              _overrideIsHoodMode{ false };
		bool              _hasHelmetShell{ false };
		EllipsoidCollider _helmetShell{};
		float             _helmetRimMinZ{ -100.0f };

		Math::Transform _prevHeadWorld{};
		Math::Vec3      _prevHeadLinVel{};
		Math::Vec3      _prevHeadAngVel{};
		ColliderSet     _prevColliders{};
		float           _accumulator{ 0.0f };
		float           _stillTimer{ 0.0f };
		float           _idleTime{ 0.0f };
		float           _idlePhase{ 0.0f };
		bool            _isSleeping{ false };
		bool            _forceDirty{ true };
	};
}
