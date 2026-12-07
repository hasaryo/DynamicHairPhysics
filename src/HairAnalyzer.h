#pragma once

#include "MathTypes.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace DynamicHairPhysics::Analysis
{
	struct HairMeshInput
	{
		std::string                shapeName;
		std::vector<Math::Vec3>    headVerts;
		std::vector<std::uint32_t> triIndices;
		bool                       hasHeadEllipsoid{ false };
		Math::Vec3                 headCenter{ 0.0f, 1.5f, 5.5f };
		Math::Vec3                 headRadii{ 8.5f, 10.5f, 10.5f };
	};

	struct AnalyzerConfig
	{
		float         rootHeight{ 4.0f };
		float         rigidHang{ 1.5f };
		float         blendHang{ 2.5f };
		float         minHangLength{ 5.5f };
		float         shortHairThreshold{ 30.0f };
		bool          enableShortHair{ true };
		float         nodeSpacing{ 6.5f };
		std::uint32_t minChainNodes{ 3 };
		std::uint32_t maxChainNodes{ 8 };
		std::uint32_t maxTotalChains{ 20 };
		std::uint32_t maxTotalNodes{ 140 };
		std::uint32_t smoothPasses{ 10 };
		float         duplicatePartMaxDist{ 0.35f };
	};

	enum class HairRegime : std::uint8_t
	{
		kRigidSkip = 0,
		kShortStrand,
		kLongRegion,
		kCompanionInherited
	};

	struct GuideChain
	{
		std::uint16_t           id{ 0 };
		std::string             label;
		bool                    isRope{ false };
		bool                    isShortShapeHold{ false };
		bool                    isCurled{ false };
		std::int32_t            parentChain{ -1 };
		std::uint16_t           parentNodeIndex{ 0 };
		std::int32_t            bundleId{ -1 };
		float                   s0{ 0.0f };
		float                   length{ 0.0f };
		std::vector<Math::Vec3> restNodes;
		std::vector<float>      nodeArc;
		std::vector<float>      segmentLengths;
		std::vector<float>      nodeStiffness;
		std::vector<float>      nodeRadius;
	};

	struct BundleLink
	{
		std::uint16_t chainA{ 0 };
		std::uint16_t nodeA{ 0 };
		std::uint16_t chainB{ 0 };
		std::uint16_t nodeB{ 0 };
		float         restDist{ 0.0f };
	};

	struct VertexBinding
	{
		std::array<std::uint16_t, 4> chainIdx{ 0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu };
		std::array<std::uint8_t, 4>  segIdx{ 0, 0, 0, 0 };
		std::array<float, 4>         weight{ 0.0f, 0.0f, 0.0f, 0.0f };
		std::uint8_t                 influenceCount{ 0 };
		float                        pinWeight{ 1.0f };
		float                        skullStandOff{ 0.0f };
	};

	struct MeshEdge
	{
		std::uint32_t u{ 0 };
		std::uint32_t v{ 0 };
		float         restLen{ 0.0f };
	};

	struct AnalyzedHairAsset
	{
		std::uint64_t              cacheKey{ 0 };
		HairRegime                 regime{ HairRegime::kRigidSkip };
		std::string                summaryReason;
		float                      maxHangDepth{ 0.0f };
		float                      maxGeodesicHang{ 0.0f };
		std::uint32_t              pieceCount{ 0 };
		std::uint32_t              cardCount{ 0 };
		std::uint32_t              foldCount{ 0 };
		std::uint32_t              curlCount{ 0 };
		std::uint32_t              ropeCount{ 0 };
		std::uint32_t              wispCount{ 0 };
		std::uint32_t              tornEdgeCount{ 0 };
		float                      maxEdgeWeightJump{ 0.0f };
		double                     analysisTimeMs{ 0.0 };
		std::vector<GuideChain>    chains;
		std::vector<BundleLink>    bundleLinks;
		std::vector<VertexBinding> bindings;
		std::vector<std::uint32_t> activeVertexIndices;
		std::vector<Math::Vec3>    referenceHeadVerts;
		std::vector<MeshEdge>      meshEdges;
		// Companion hairline that is a vertex-for-vertex copy of its primary (same count, same order, shared bindings).
		bool                       indexDuplicate{ false };
	};

	[[nodiscard]] const char* RegimeToString(HairRegime a_regime) noexcept;

	[[nodiscard]] std::uint64_t ComputeMeshKey(
		const HairMeshInput&  a_input,
		const AnalyzerConfig& a_cfg) noexcept;

	[[nodiscard]] std::shared_ptr<const AnalyzedHairAsset> AnalyzeHair(
		const HairMeshInput&  a_input,
		const AnalyzerConfig& a_cfg = {});

	[[nodiscard]] std::shared_ptr<const AnalyzedHairAsset> TryBindCompanionHairline(
		const HairMeshInput&     a_companion,
		const AnalyzedHairAsset& a_mainAsset,
		const AnalyzerConfig&    a_cfg = {});

	class HairAnalysisCache
	{
	public:
		struct Stats
		{
			std::size_t   entries{ 0 };
			std::uint64_t hits{ 0 };
			std::uint64_t misses{ 0 };
		};

		[[nodiscard]] std::shared_ptr<const AnalyzedHairAsset> GetOrAnalyze(
			const HairMeshInput&  a_input,
			const AnalyzerConfig& a_cfg,
			bool*                 a_outCacheHit = nullptr);

		[[nodiscard]] std::shared_ptr<const AnalyzedHairAsset> GetOrBindCompanion(
			const HairMeshInput&     a_companion,
			const AnalyzedHairAsset& a_mainAsset,
			const AnalyzerConfig&    a_cfg,
			bool*                    a_outCacheHit = nullptr);

		void Clear();
		[[nodiscard]] Stats GetStats() const;

	private:
		mutable std::shared_mutex                                            _mutex;
		std::unordered_map<std::uint64_t, std::shared_ptr<const AnalyzedHairAsset>> _map;
		mutable std::atomic<std::uint64_t>                                   _hits{ 0 };
		mutable std::atomic<std::uint64_t>                                   _misses{ 0 };
	};
}
