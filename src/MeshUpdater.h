#pragma once

#include "DhhCompatCore.h"
#include "HairAnalyzer.h"
#include "MathTypes.h"
#include "PhysicsSolver.h"
#include "StaticHairMesh.h"
#include "StrandTracer.h"

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace DynamicHairPhysics::MeshUpdater
{
	struct VertexSkinWeights
	{
		std::array<std::uint16_t, 4> boneIdx{};
		std::array<float, 4>         weight{};
		std::uint8_t                 count{ 0 };
		bool                         hasNonHead{ false };
	};

	struct DynamicHairBackup
	{
		std::string                          shapeName;
		RE::NiPointer<RE::BSTriShape>        shapeRef;
		std::unique_ptr<StaticHair::Mesh>    staticMesh;  // static hair only: its vertices are in GPU buffers
		const void*                          dynamicDataPtr{ nullptr };
		std::uint32_t                        vertexCount{ 0 };
		std::vector<Math::Vec3>              originalPositions;
		std::vector<float>                   originalW;
		RE::NiTransform                      skinToHeadBone{};
		Math::Transform                      skinToHead{};
		Math::Transform                      headToSkin{};
		std::vector<Math::Vec3>              restHeadPositions;

		std::uint32_t                  headBoneIndex{ 0 };
		std::vector<RE::NiTransform>   boneSkinToBone;
		std::vector<VertexSkinWeights> skinWeights;
		bool                           hasMultiBoneWeights{ false };

		// Per-vertex skull ellipsoid clearance calibration (head space)
		bool               hasSkullCache{ false };
		Math::Vec3         cachedHeadCenter{};
		Math::Vec3         cachedHeadRadii{};
		std::vector<float> restSkullSignedDist;
		std::vector<float> restFaceFloor;  // how close to the face each vertex may come (Physics::FaceFloor)
		std::shared_ptr<const Physics::FaceSurface> cachedFace;

		// Per-vertex neutral-rest body capsule clearance + smooth torso side classification
		bool                                                                      hasBodyCache{ false };
		std::vector<std::array<std::int16_t, Physics::ColliderSet::kMaxCapsules>> restBodySDCenti;
		std::vector<float>                                                        restVertSideStrength; // smooth [-1 back .. +1 front]
		const void*                                                               sideSmoothAsset{ nullptr };
		std::vector<float>                                                        restVertTorsoFwd;
		std::vector<float>                                                        restTorsoSurfSD; // bind-rest signed distance outside torso surface (preserves layer depth order under walk compression)
		Physics::TorsoFrame                                                       prevTorsoFrame{};  // last write's torso frame
		float                                                                     walkMargin{ 0.0f }; // back clearance from body motion
		// Reusable scratch buffers for on-demand collision edge-stretch relaxation (zero per-frame heap allocs)
		std::vector<Math::Vec3>                                                   workHeadPos;
		std::vector<float>                                                        workMob;
		std::vector<std::uint8_t>                                                 workTouched;
		Physics::EdgeRelaxScratch                                                 workRelaxScratch;
		// Vertices the analyzer keeps rigid (authored skinning) whose rest pose is below the jaw; refreshed per asset
		std::vector<std::uint32_t>                                                rigidZoneVerts;
		const void*                                                               rigidZoneAsset{ nullptr };
		std::size_t                                                               rigidZoneActiveCount{ 0 };
		bool                                                                      rigidZoneWritten{ false };
		// The "AMD TressFX" mode: which vertices strands move (1), and what the last write was made of.
		enum class StrandWrite : std::uint8_t
		{
			kNone,
			kPartly,  // blended with what the guides make of them
			kOnly     // the guides move nothing
		};
		std::vector<std::uint8_t>                                                 onStrands, workOnStrands;
		StrandWrite                                                               strandWrite{ StrandWrite::kNone };

		// Phase 4 DynamicHelmetHair interop fitted pose + interior pin mask
		bool                    interopActive{ false };
		bool                    interopIsHoodMode{ false };
		std::vector<Math::Vec3> fittedHeadPositions;
		std::vector<Math::Vec3> fittedSkinPositions;
		std::vector<Math::Vec3> rawDhhFittedSkinPositions; // DHH's untouched buffer (for re-apply detection & re-refinement)
		std::vector<float>      headgearPinWeights;
		std::vector<float>      fittedSkullSignedDist;
		DhhCompat::Core::HelmetWall helmetWall;
		std::vector<float>          helmetRoom;  // of each vertex, as fitted: how far it can move and still be inside. Negative: it is not
		std::uint32_t           fitSerial{ 0 };  // which fit this is: no two are ever the same
		// Whether this mesh is fitted the way the mesh it repeats is, and the fits of both that was found out for.
		struct SameFit
		{
			const void*   source{ nullptr };
			std::uint32_t sourceFit{ 0 };
			std::uint32_t fit{ 0 };
			bool          same{ false };
		};
		SameFit                 sameFit;
		std::uint32_t           interopPinnedVerts{ 0 };
		std::uint32_t           interopSimulatedVerts{ 0 };

		float        originalBoundRadius{ 0.0f };
		bool         hasOriginalVRBound{ false };
		RE::NiPoint3 originalVRHalfExtents{};
		bool         boundPadded{ false };

		std::vector<std::array<float, 4>> latestVec4;
		std::uint32_t                     sentinelIndex{ 0 };
		bool                              isModified{ false };
		bool                              hasActiveSimulation{ false };

		// Dynamic Helmet Hair companion mode
		bool                              pristineTrusted{ true };  // originalPositions are the hair's own rest pose, not a DHH fit
		bool                              everWritten{ false };     // DHP has written this shape since it was captured
		std::vector<std::array<float, 4>> baselineVec4;             // dynamicData as DHP last left it (write, restore, adoption)
		// The hair as it went to render while DHP waited, after every OnVisible fix-up (DHH re-applies its fit
		// there). The game can reset the hair to its own pose during its update, so the buffer read then is not
		// what DHH fitted.
		std::vector<std::array<float, 4>> renderedVec4;
		bool                              renderedValid{ false };
		std::uint32_t                     adoptedSwaps{ 0 };  // static hair: staticMesh's SwapCount as DHP last took it over
	};

	struct CompanionShapeData
	{
		std::uint32_t           vertexCount{ 0 };
		std::vector<Math::Vec3> fittedSkin;    // DHH's fitted pose (skin space)
		std::vector<Math::Vec3> fittedHead;    // the same in head-bone space
		std::vector<Math::Vec3> pristineHead;  // DHP's captured rest pose (head-bone space)
		Math::Transform         headToSkin{};
		bool                    pristineTrusted{ true };
		bool                    fromStoredFit{ false };
		bool                    everWritten{ false };
	};

	struct CompanionResolveStats
	{
		std::uint32_t shapes{ 0 };
		std::uint32_t recaptured{ 0 };
		std::uint32_t upgraded{ 0 };
		std::uint32_t untrusted{ 0 };
	};

	struct FaceNodeStats
	{
		std::size_t   trackedActors{ 0 };
		std::size_t   trackedShapes{ 0 };
		std::uint64_t totalVisibleCallbacks{ 0 };
		std::uint64_t totalOverwriteGuards{ 0 };
	};

	struct ApplyResult
	{
		bool          wrote{ false };
		bool          pointerMismatch{ false };
		bool          usedMultiBoneComp{ false };
		std::uint32_t activeVertsWritten{ 0 };
		std::uint32_t interopPinnedVerts{ 0 };
		std::uint32_t interopSimulatedVerts{ 0 };
		float         maxVertexDisp{ 0.0f };
		bool          suspended{ false };     // companion mode: writes are paused while DHH works
		bool          foreignWrite{ false };  // companion mode: someone else rewrote the hair; nothing written
		bool          dhhReapplied{ false };  // companion mode: DHH re-applied its fit over the last frame
		bool          mirrorUnsupported{ false };  // MirrorSimulatedPose: use ApplySimulatedPose for this shape
		bool          missingBackup{ false };      // nothing captured for this actor/shape (state was cleared): re-inspect
		bool          mirrored{ false };           // written by MirrorSimulatedPose
		bool          relaxRan{ false };           // the collision edge relax moved vertices this frame
		std::uint32_t rigidVerts{ 0 };             // rigid below-the-jaw vertices given collision this frame
		// Per-phase cost of this write, for the periodic performance line in the log.
		float activeMs{ 0.0f };
		float rigidMs{ 0.0f };
		float relaxMs{ 0.0f };
		float uploadMs{ 0.0f };
	};

	// a_trustAsPristine: false when the hair may already carry a DHH fit (only used for a newly created backup).
	// a_outCreated: set to true when a new backup was captured (false when an existing one was reused).
	bool CaptureBackup(
		RE::FormID             a_actorID,
		RE::BSFaceGenNiNode*   a_faceNode,
		RE::BSTriShape*        a_shape,
		const RE::NiTransform& a_skinToHeadBone,
		bool                   a_trustAsPristine = true,
		bool*                  a_outCreated = nullptr);

	[[nodiscard]] bool TryGetOriginalPositions(
		RE::FormID                   a_actorID,
		const RE::BSTriShape*        a_shape,
		const void*                  a_expectedDynamicDataPtr,
		std::vector<Math::Vec3>&     a_outPositions);

	[[nodiscard]] bool TryGetRestHeadPositions(
		RE::FormID                   a_actorID,
		const RE::BSTriShape*        a_shape,
		std::vector<Math::Vec3>&     a_outHeadPositions);

	bool SetInteropOverride(
		RE::FormID                     a_actorID,
		const RE::BSTriShape*          a_shape,
		const std::vector<Math::Vec3>& a_fittedHeadPositions,
		const std::vector<Math::Vec3>& a_fittedSkinPositions,
		const std::vector<float>&      a_headgearPinWeights,
		bool                           a_isHoodMode,
		const std::vector<Math::Vec3>* a_rawDhhSkinPositions = nullptr,
		DhhCompat::Core::HelmetWall    a_helmet = {});

	void ClearInteropOverride(RE::FormID a_actorID);

	// What SetInteropOverride() was given last. False when there is no fit on the shape.
	[[nodiscard]] bool TryGetFit(
		RE::FormID                   a_actorID,
		const RE::BSTriShape*        a_shape,
		std::vector<Math::Vec3>&     a_outHeadPositions,
		std::vector<float>&          a_outPinWeights);

	void CalibrateActorBodyRest(
		RE::FormID                  a_actorID,
		const Physics::ColliderSet& a_neutralRestColliders,
		bool                        a_forceRecalibrate = false);

	// Vertices that hang on strands, which were moved elsewhere (the "AMD TressFX" physics mode).
	struct PlacedVertices
	{
		std::span<const Strands::TracedHair::Moved> vertices;    // of this mesh, and which of places each is at
		std::span<const Strands::Vec4>              places;      // in head-bone space
		std::size_t                                 of{ 0 };     // how many vertices the mesh had when the strands were found
		float                                       share{ 1 };  // 0..1: how far they have taken over from the guides
	};

	// a_placed: at a share of 1 the guides are not needed, and a_segTransforms can be anything. The headgear's hold on a vertex
	// counts for strands as it does for guides: what it holds fully stays exactly where Dynamic Helmet Hair put it.
	ApplyResult ApplySimulatedPose(
		RE::FormID                                    a_actorID,
		RE::BSTriShape*                               a_shape,
		const Analysis::AnalyzedHairAsset&            a_asset,
		const std::vector<Physics::SegmentTransform>& a_segTransforms,
		const std::vector<std::uint32_t>&             a_chainSegOffsets,
		const RE::NiTransform&                        a_invHeadWorld,
		const Physics::ColliderSet&                   a_colliders,
		bool                                          a_enableCollisions,
		bool                                          a_enableMultiBoneComp,
		float                                         a_collisionMargin = 0.40f,
		const PlacedVertices*                         a_placed = nullptr);

	// A mesh that repeats a_source vertex for vertex (AnalyzedHairAsset::indexDuplicate) takes the motion just
	// written to it instead of skinning and colliding every vertex again: each vertex moves by its source vertex's
	// offset. Under a DHH fit it does that from the fitted pose, and what the headgear holds fully stays exactly where
	// DHH put it. Sets mirrorUnsupported when the shapes do not line up or are not fitted alike: call ApplySimulatedPose
	// then.
	ApplyResult MirrorSimulatedPose(
		RE::FormID                         a_actorID,
		const RE::BSTriShape*              a_source,
		RE::BSTriShape*                    a_shape,
		const Analysis::AnalyzedHairAsset& a_asset);

	// Main thread, every frame before anything else here, also while DHP is disabled: puts static hair back that was
	// released on another thread.
	void OnMainThreadFrame();

	void PruneActorShapes(
		RE::FormID                                 a_actorID,
		const std::vector<RE::BSTriShape*>&        a_liveShapes);

	void RestoreActorHair(RE::FormID a_actorID);

	// Shapes captured while Dynamic Helmet Hair held them fitted (pristineTrusted == false): their "original"
	// positions are that fit. Drop forgets them without writing anything back, so the next capture re-reads them.
	[[nodiscard]] bool  HasUnconfirmedCaptures(RE::FormID a_actorID);
	std::size_t         DropUnconfirmedCaptures(RE::FormID a_actorID);

	void CleanupActor(RE::FormID a_actorID);
	void CleanupAllNPCs(RE::FormID a_playerFormID);
	void ClearAllBackups();

	enum class ActorVisibility
	{
		kNoMeshState,  // nothing captured for this actor (cleared or never captured): it needs a fresh inspection
		kVisible,      // face node went through OnVisible within the window, or never reported at all
		kHidden        // face node reported before, but not within the window (off screen)
	};
	[[nodiscard]] ActorVisibility GetActorVisibility(RE::FormID a_actorID, std::uint64_t a_frame, std::uint64_t a_window);

	void                        OnFaceNodeVisible(const RE::BSFaceGenNiNode* a_faceNode, std::uint64_t a_frame);
	// After the rest of the OnVisible chain (DHH's re-apply included): while companion mode waits, keeps a copy
	// of the hair as it renders. Hand-back reads DHH's fit from it.
	void                        OnFaceNodeRendered(const RE::BSFaceGenNiNode* a_faceNode, std::uint64_t a_frame);
	[[nodiscard]] FaceNodeStats GetTrackedFaceNodeStats();

	// ---------------------------------------------------------------------------------------------
	// Dynamic Helmet Hair companion mode
	// ---------------------------------------------------------------------------------------------

	// Companion mode: never fight another writer. A frame that finds dynamicData changed by someone else is
	// not written (unless the change is DHH re-applying the adopted fit) and is reported instead.
	void SetCompanionMode(RE::FormID a_actorID, bool a_enabled);

	// Pauses every DHP write to the actor's hair (simulation upload and the OnVisible guard).
	void               SetWriteSuspended(RE::FormID a_actorID, bool a_suspended);
	[[nodiscard]] bool ConsumeForeignWrite(RE::FormID a_actorID);
	// A writer that is not DHH keeps rewriting the hair: overwrite it (like outside companion mode) instead of
	// handing over. DHH re-applying the adopted fit is still recognised.
	void SetForeignWritesTolerated(RE::FormID a_actorID, bool a_tolerated);
	[[nodiscard]] std::uint32_t ConsumeDhhReapplies(RE::FormID a_actorID);

	// Combined hash of what every tracked hair shape of the actor holds. Main thread.
	[[nodiscard]] std::uint64_t HashActorShapes(RE::FormID a_actorID);

	// After a hand-off: decides, per shape, whether the captured rest pose can be trusted. With DHH fitting,
	// an untouched capture that DHH then rewrote was pristine. Without a DHH fit, whatever DHH restored is the
	// rest pose and is recaptured.
	CompanionResolveStats ResolvePristineAfterYield(RE::FormID a_actorID, bool a_dhhFitted);

	// The baseline becomes the current dynamicData of every shape (DHP takes over from here).
	void ResetBaselines(RE::FormID a_actorID);

	// a_preferStoredFit: use the fitted pose stored by SetInteropOverride when present, else the current data.
	[[nodiscard]] bool GetCompanionShapeData(
		RE::FormID                   a_actorID,
		const RE::BSTriShape*        a_shape,
		bool                         a_preferStoredFit,
		CompanionShapeData&          a_out);
}
