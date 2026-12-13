#include "StaticHairMesh.h"

#include "REX/W32/D3D11.h"
#include "REX/W32/KERNEL32.h"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <mutex>
#include <span>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace DynamicHairPhysics::StaticHair
{
	struct Target
	{
		RE::NiPointer<RE::NiSkinPartition> partition;  // keeps the slots alive
		SlotBuffers                        buffers;
	};

	namespace
	{
		std::atomic<std::uint32_t> g_mainThread{ 0 };

		bool OnMainThread() noexcept
		{
			return REX::W32::GetCurrentThreadId() == g_mainThread.load(std::memory_order_relaxed);
		}

		std::mutex g_pendingMutex;
		// Never destroyed: when the process ends, the renderer is gone before this DLL's statics are.
		auto& g_pendingRestores = *new std::vector<std::shared_ptr<Target>>();

		class ScopedLock
		{
		public:
			explicit ScopedLock(REX::W32::CRITICAL_SECTION* a_lock) : lock_(a_lock)
			{
				if (lock_) {
					REX::W32::EnterCriticalSection(lock_);
				}
			}
			~ScopedLock()
			{
				if (lock_) {
					REX::W32::LeaveCriticalSection(lock_);
				}
			}
			ScopedLock(const ScopedLock&) = delete;
			ScopedLock& operator=(const ScopedLock&) = delete;

		private:
			REX::W32::CRITICAL_SECTION* lock_;
		};

		// CommonLib closes the game when the address library lacks an id it needs. Only the VR library, which still
		// grows, can lack these.
		bool HasEngineFunctions()
		{
			static const bool ok = [] {
				if (!REL::Module::IsVR()) {
					return true;
				}
				constexpr std::uint64_t kCreateDeepCopy = 68839;
				constexpr std::uint64_t kRenderer = 524907;
				const REL::Offset2ID    library;
				const auto              has = [&](std::uint64_t a_id) {
					return std::any_of(library.begin(), library.end(), [a_id](const auto& a_entry) { return a_entry.id == a_id; });
				};
				return has(kCreateDeepCopy) && has(kRenderer);
			}();
			return ok;
		}

		const char* ReadPartition(const RE::NiSkinPartition* a_partition, Source& a_out)
		{
			if (!a_partition || !a_partition->partitions.data() || a_partition->numPartitions == 0 || a_partition->vertexCount == 0) {
				return "no skin partition";
			}
			const std::span parts(a_partition->partitions.data(), a_partition->numPartitions);
			const auto*     first = parts.front().buffData;
			if (!first || !first->rawVertexData || !first->vertexBuffer) {
				return "no vertices in memory";
			}

			using Vertex = RE::BSGraphics::Vertex;
			REX::W32::D3D11_BUFFER_DESC desc{};
			first->vertexBuffer->GetDesc(&desc);
			const auto&        format = first->vertexDesc;
			const VertexLayout layout{
				a_partition->vertexCount,
				desc.byteWidth / a_partition->vertexCount,
				format.GetAttributeOffset(Vertex::VA_POSITION)
			};
			const std::uint32_t positionEnd = layout.posOffset + sizeof(float) * 3;
			if (!format.HasFlag(Vertex::VF_VERTEX) ||
			    layout.ByteSize() != desc.byteWidth ||
			    positionEnd > layout.stride ||
			    (format.HasFlag(Vertex::VF_UV) && format.GetAttributeOffset(Vertex::VA_TEXCOORD0) < positionEnd)) {
				return "unknown vertex format";
			}
			for (const auto& part : parts.subspan(1)) {
				if (!part.buffData || !part.buffData->rawVertexData || !part.buffData->vertexBuffer) {
					return "no vertices in memory";
				}
				REX::W32::D3D11_BUFFER_DESC other{};
				part.buffData->vertexBuffer->GetDesc(&other);
				if (other.byteWidth != desc.byteWidth ||
				    std::memcmp(part.buffData->rawVertexData, first->rawVertexData, layout.ByteSize()) != 0) {
					return "its partitions hold different vertices";
				}
			}
			a_out = { layout, first->rawVertexData, format.GetAttributeOffset(Vertex::VA_SKINNING) };
			return nullptr;
		}

		std::vector<SlotBuffers::Slot> SlotsOf(const RE::NiSkinPartition& a_partition)
		{
			std::vector<SlotBuffers::Slot> slots;
			for (const auto& part : std::span(a_partition.partitions.data(), a_partition.numPartitions)) {
				slots.push_back(reinterpret_cast<SlotBuffers::Slot>(&part.buffData->vertexBuffer));
			}
			return slots;
		}

		// Once per hair shape and message: every actor and every 3D reset would repeat it.
		bool IsNews(const std::string& a_message)
		{
			static std::mutex                      s_mutex;
			static std::unordered_set<std::string> s_said;
			std::scoped_lock                       lock(s_mutex);
			return s_said.insert(a_message).second;
		}
	}

	const char* ReadSource(const RE::BSTriShape& a_shape, Source& a_out)
	{
		if (!HasEngineFunctions()) {
			return "the VR Address Library is too old for static hair";
		}
		const auto* skin = a_shape.GetGeometryRuntimeData().skinInstance.get();
		return ReadPartition(skin ? skin->skinPartition.get() : nullptr, a_out);
	}

	// The game's Direct3D device and immediate context, kept from its loading threads while this lives.
	struct Gpu
	{
		RE::BSGraphics::Renderer* renderer{ RE::BSGraphics::Renderer::GetSingleton() };
		ScopedLock                lock{ &renderer->GetLock() };
		::ID3D11Device*           device{ reinterpret_cast<::ID3D11Device*>(renderer->GetRuntimeData().forwarder) };
		::ID3D11DeviceContext*    context{ reinterpret_cast<::ID3D11DeviceContext*>(renderer->GetRuntimeData().context) };
	};

	std::unique_ptr<Mesh> Mesh::Open(RE::BSTriShape& a_shape)
	{
		Source source;
		return ReadSource(a_shape, source) ? nullptr : std::unique_ptr<Mesh>(new Mesh(a_shape, source));
	}

	Mesh::Mesh(RE::BSTriShape& a_shape, const Source& a_source) :
		shape_(&a_shape),
		skin_(a_shape.GetGeometryRuntimeData().skinInstance),
		target_(std::make_shared<Target>())
	{
		target_->partition = skin_->skinPartition;
		target_->buffers.Attach(a_source.layout, a_source.vertices, SlotsOf(*target_->partition));
		live_.dataSize = static_cast<std::uint32_t>(a_source.layout.vertexCount * sizeof(Position));
	}

	Mesh::~Mesh()
	{
		Restore();
	}

	bool Mesh::Fail(const char* a_why)
	{
		failed_ = true;
		const auto message = std::format("'{}' stays rigid: {}", shape_->name.c_str(), a_why);
		if (IsNews(message)) {
			logs::warn("[StaticHair] {}", message);
		}
		return false;
	}

	Mesh::Data& Mesh::Live()
	{
		// A failed mesh stays "attached": reopening it would only fail again, every frame.
		const auto* skin = shape_->GetGeometryRuntimeData().skinInstance.get();
		const bool  attached = failed_ || (skin == skin_.get() && skin->skinPartition == target_->partition);
		live_.dynamicData = attached ? target_->buffers.Positions() : nullptr;
		return live_;
	}

	bool Mesh::Sync(bool a_wait)
	{
		if (failed_ || !Live().dynamicData) {
			return false;
		}
		auto& buffers = target_->buffers;
		if (buffers.IsCurrent()) {
			return true;
		}
		if (!OnMainThread()) {
			return false;
		}
		const Gpu gpu;
		return buffers.Sync(gpu.device, gpu.context, a_wait);
	}

	bool Mesh::Write(const Position* a_pose, bool a_dhhFitted)
	{
		if (failed_ || !Live().dynamicData || !OnMainThread()) {
			return false;
		}
		if (!private_ && !a_dhhFitted && !MakePrivate()) {
			return false;
		}
		auto&     buffers = target_->buffers;
		const Gpu gpu;
		if (!buffers.CanWrite() && !buffers.InstallOwnBuffer(gpu.device, gpu.context)) {
			return Fail("no video memory for its vertices");
		}
		std::copy_n(a_pose, buffers.Layout().vertexCount, buffers.Positions());
		return buffers.Write(gpu.context);
	}

	bool Mesh::MakePrivate()
	{
		Restore();  // other actors wear the shared mesh: no pose may stay in it

		RE::NiPointer<RE::NiObject> object;
		target_->partition->CreateDeepCopy(object);
		const RE::NiPointer<RE::NiSkinPartition> copy(static_cast<RE::NiSkinPartition*>(object.get()));

		Source old;
		Source now;
		if (ReadPartition(target_->partition.get(), old) || ReadPartition(copy.get(), now) ||
		    now.layout.ByteSize() != old.layout.ByteSize() ||
		    std::memcmp(now.vertices, old.vertices, old.layout.ByteSize()) != 0) {
			return Fail("the game made no usable copy of its mesh");
		}

		target_->buffers.Attach(now.layout, now.vertices, SlotsOf(*copy));
		target_->partition = copy;
		{
			const Gpu gpu;
			// Skyrim VR's skin instance has no lock.
			const ScopedLock skinLock(REL::Module::IsVR() ? nullptr : reinterpret_cast<REX::W32::CRITICAL_SECTION*>(&skin_->unk60));
			skin_->skinPartition = copy;
		}
		private_ = true;

		const auto message = std::format("'{}' is a static mesh ({} verts): moving this actor's own copy", shape_->name.c_str(), now.layout.vertexCount);
		if (IsNews(message)) {
			logs::info("[StaticHair] {}", message);
		}
		return true;
	}

	void Mesh::Restore()
	{
		if (!target_->buffers.HasPose()) {
			return;
		}
		if (OnMainThread()) {
			target_->buffers.Restore(Gpu().context);
		} else {
			std::scoped_lock lock(g_pendingMutex);
			g_pendingRestores.push_back(target_);
		}
	}

	std::uint32_t Mesh::SwapCount() const
	{
		return target_->buffers.SwapCount();
	}

	void RunPendingRestores()
	{
		g_mainThread.store(REX::W32::GetCurrentThreadId(), std::memory_order_relaxed);
		std::vector<std::shared_ptr<Target>> pending;
		{
			std::scoped_lock lock(g_pendingMutex);
			pending.swap(g_pendingRestores);
		}
		for (const auto& target : pending) {
			target->buffers.Restore(Gpu().context);
		}
	}
}
