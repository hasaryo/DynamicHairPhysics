// Offline tests for static hair (src/StaticHairBuffers.*), on Windows' software Direct3D device.

#include "StaticHairBuffers.h"

#include <d3d11.h>
#include <wrl/client.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{
	using namespace DynamicHairPhysics::StaticHair;
	using Microsoft::WRL::ComPtr;

	void Require(bool a_cond, const char* a_msg)
	{
		if (!a_cond) {
			throw std::runtime_error(a_msg);
		}
	}

	// HG Hairdos' vertex: position, bitangent x, UV, normal + bitangent y, tangent + bitangent z, skinning.
	constexpr VertexLayout  kLayout{ 64, 40, 0 };
	constexpr std::uint32_t kSkinOffset = 28;

	std::uint16_t Half(float a_value)  // exact for the weights used here
	{
		std::uint32_t bits = 0;
		std::memcpy(&bits, &a_value, sizeof(bits));
		return a_value == 0.0f ? std::uint16_t{ 0 } :
		                         static_cast<std::uint16_t>((((bits >> 23) - 127 + 15) << 10) | ((bits >> 13) & 0x3FF));
	}

	std::vector<std::uint8_t> MakeMesh()
	{
		std::vector<std::uint8_t> bytes(kLayout.ByteSize());
		for (std::size_t i = 0; i < bytes.size(); ++i) {
			bytes[i] = static_cast<std::uint8_t>(i * 7 + 3);
		}
		for (std::uint32_t v = 0; v < kLayout.vertexCount; ++v) {
			auto*               vertex = bytes.data() + static_cast<std::size_t>(v) * kLayout.stride;
			const float         pos[3]{ static_cast<float>(v), 1.0f, -2.0f };
			const std::uint16_t weights[4]{ Half(0.75f), Half(0.25f), 0, 0 };
			const std::uint8_t  bones[4]{ 1, 0, 0, 0 };
			std::memcpy(vertex, pos, sizeof(pos));
			std::memcpy(vertex + kSkinOffset, weights, sizeof(weights));
			std::memcpy(vertex + kSkinOffset + 8, bones, sizeof(bones));
		}
		return bytes;
	}

	// The mesh with every vertex moved by a_dz, everything else untouched: what a fit or a pose looks like.
	std::vector<std::uint8_t> Moved(std::vector<std::uint8_t> a_mesh, float a_dz)
	{
		std::vector<Position> pos(kLayout.vertexCount);
		ReadPositions(kLayout, a_mesh.data(), pos.data());
		for (auto& p : pos) {
			p[2] += a_dz;
		}
		WritePositions(kLayout, pos.data(), a_mesh.data());
		return a_mesh;
	}

	void Pose(SlotBuffers& a_buffers, float a_z)
	{
		for (std::uint32_t v = 0; v < kLayout.vertexCount; ++v) {
			a_buffers.Positions()[v][2] = a_z;
		}
	}

	bool Shows(SlotBuffers& a_buffers, const std::vector<std::uint8_t>& a_mesh)
	{
		std::vector<Position> pos(kLayout.vertexCount);
		ReadPositions(kLayout, a_mesh.data(), pos.data());
		return std::equal(pos.begin(), pos.end(), a_buffers.Positions());
	}

	struct Gpu
	{
		ComPtr<ID3D11Device>        device;
		ComPtr<ID3D11DeviceContext> context;

		Gpu()
		{
			Require(
				SUCCEEDED(D3D11CreateDevice(
					nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION, &device, nullptr, &context)),
				"No software Direct3D device");
		}

		ID3D11Buffer* Create(const std::vector<std::uint8_t>& a_bytes, D3D11_USAGE a_usage = D3D11_USAGE_DEFAULT) const
		{
			D3D11_BUFFER_DESC desc{};
			desc.ByteWidth = static_cast<UINT>(a_bytes.size());
			desc.Usage = a_usage;
			desc.BindFlags = D3D11_BIND_VERTEX_BUFFER;
			D3D11_SUBRESOURCE_DATA data{};
			data.pSysMem = a_bytes.data();
			ID3D11Buffer* out = nullptr;
			Require(SUCCEEDED(device->CreateBuffer(&desc, &data, &out)), "CreateBuffer failed");
			return out;
		}

		std::vector<std::uint8_t> Contents(ID3D11Buffer* a_buffer) const
		{
			D3D11_BUFFER_DESC desc{};
			a_buffer->GetDesc(&desc);
			desc.Usage = D3D11_USAGE_STAGING;
			desc.BindFlags = 0;
			desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
			ComPtr<ID3D11Buffer> staging;
			Require(SUCCEEDED(device->CreateBuffer(&desc, nullptr, &staging)), "CreateBuffer failed");
			context->CopyResource(staging.Get(), a_buffer);
			D3D11_MAPPED_SUBRESOURCE mapped{};
			Require(SUCCEEDED(context->Map(staging.Get(), 0, D3D11_MAP_READ, 0, &mapped)), "Map failed");
			const auto*               bytes = static_cast<const std::uint8_t*>(mapped.pData);
			std::vector<std::uint8_t> out(bytes, bytes + desc.ByteWidth);
			context->Unmap(staging.Get(), 0);
			return out;
		}
	};

	ULONG RefCount(IUnknown* a_object)
	{
		a_object->AddRef();
		return a_object->Release();
	}

	// One skin partition's vertexBuffer slots. Like the engine, each slot owns a reference.
	struct Slots
	{
		std::vector<ID3D11Buffer*> buffers;

		Slots(std::size_t a_count, ID3D11Buffer* a_buffer) : buffers(a_count, a_buffer)
		{
			for (std::size_t i = 1; i < a_count; ++i) {
				a_buffer->AddRef();
			}
		}
		~Slots()
		{
			for (auto* buffer : buffers) {
				if (buffer) {
					buffer->Release();
				}
			}
		}
		Slots(const Slots&) = delete;
		Slots& operator=(const Slots&) = delete;

		std::vector<SlotBuffers::Slot> All()
		{
			std::vector<SlotBuffers::Slot> out;
			for (auto& buffer : buffers) {
				out.push_back(&buffer);
			}
			return out;
		}

		// What Dynamic Helmet Hair does: the new buffer in every slot that holds a_from.
		void Swap(ID3D11Buffer* a_from, ID3D11Buffer* a_to)
		{
			for (auto& buffer : buffers) {
				if (buffer == a_from) {
					a_to->AddRef();
					buffer = a_to;
					a_from->Release();
				}
			}
		}
	};

	void Test_Static_PositionsOnlyTouchTheirBytes()
	{
		const auto mesh = MakeMesh();
		const auto moved = Moved(mesh, 5.0f);
		for (std::size_t i = 0; i < mesh.size(); ++i) {
			const std::size_t inVertex = i % kLayout.stride;
			Require((inVertex >= 8 && inVertex < 12) || mesh[i] == moved[i], "Only z may change");
		}
		std::vector<Position> pos(kLayout.vertexCount);
		ReadPositions(kLayout, moved.data(), pos.data());
		Require(pos[7] == Position{ 7.0f, 1.0f, 3.0f, 0.0f }, "Positions must round-trip, w reads 0");
	}

	void Test_Static_VertexWeights()
	{
		Require(HalfToFloat(0x3C00) == 1.0f && HalfToFloat(0x3800) == 0.5f && HalfToFloat(0) == 0.0f, "Half decoding");

		auto                       mesh = MakeMesh();
		std::vector<VertexWeights> weights;
		Require(ReadVertexWeights(kLayout, mesh.data(), kSkinOffset, 2, weights), "Skinning must be recognised");
		Require(weights.size() == kLayout.vertexCount, "One entry per vertex");
		Require(weights[5].weight[0] == 0.75f && weights[5].bone[0] == 1 && weights[5].weight[1] == 0.25f && weights[5].bone[1] == 0,
			"Weights and bones must match the vertex");

		Require(!ReadVertexWeights(kLayout, mesh.data(), kSkinOffset, 1, weights), "Bones the skin does not have are not skinning");
		Require(!ReadVertexWeights(kLayout, mesh.data(), 12, 2, weights), "Other vertex data is not skinning");
		Require(!ReadVertexWeights(kLayout, mesh.data(), 32, 2, weights), "Skinning must fit in the vertex");
	}

	void Test_Static_WriteAndRestoreInPlace()
	{
		const Gpu  gpu;
		const auto mesh = MakeMesh();
		Slots      slots(1, gpu.Create(mesh));

		SlotBuffers buffers;
		buffers.Attach(kLayout, mesh.data(), slots.All());
		const auto* address = buffers.Positions();
		Require(Shows(buffers, mesh), "A new mesh starts at its authored pose");
		Require(!buffers.IsCurrent() && !buffers.CanWrite(), "Contents are unknown until they are read");
		Require(!buffers.Write(gpu.context.Get()), "An unknown buffer must not be written");

		Require(buffers.Sync(gpu.device.Get(), gpu.context.Get(), true) && buffers.CanWrite(), "Read back");
		Pose(buffers, 9.0f);
		Require(buffers.Write(gpu.context.Get()) && buffers.HasPose(), "Write");
		Require(gpu.Contents(slots.buffers[0]) == Moved(mesh, 11.0f), "The pose must replace the positions and nothing else");

		buffers.Restore(gpu.context.Get());
		Require(!buffers.HasPose() && Shows(buffers, mesh), "Restored positions are the authored ones");
		Require(gpu.Contents(slots.buffers[0]) == mesh, "Restore must put the authored mesh back bit for bit");
		Require(buffers.Positions() == address, "Positions() must not move");
		Require(buffers.SwapCount() == 0, "Nobody swapped anything");
	}

	void Test_Static_OwnBufferOwnership()
	{
		const Gpu            gpu;
		const auto           mesh = MakeMesh();
		ComPtr<ID3D11Buffer> original;
		original.Attach(gpu.Create(mesh));
		original->AddRef();  // the first slot's reference
		{
			Slots slots(3, original.Get());
			Require(RefCount(original.Get()) == 4, "Test setup: one reference per slot plus the test's");
			{
				SlotBuffers buffers;
				buffers.Attach(kLayout, mesh.data(), slots.All());
				const auto* address = buffers.Positions();
				Require(buffers.InstallOwnBuffer(gpu.device.Get(), gpu.context.Get()), "Install");
				Require(buffers.CanWrite() && buffers.IsCurrent() && buffers.Positions() == address, "An own buffer is writable at once");
				Require(RefCount(original.Get()) == 1, "Every slot must give its old buffer back");
				Require(slots.buffers[0] != original.Get() && slots.buffers[0] == slots.buffers[1] && slots.buffers[1] == slots.buffers[2],
					"All slots share the own buffer");
				Pose(buffers, 4.0f);
				Require(buffers.Write(gpu.context.Get()), "Write");
				Require(gpu.Contents(slots.buffers[2]) == Moved(mesh, 6.0f), "The pose reaches the GPU");
				Require(gpu.Contents(original.Get()) == mesh, "The shared original stays untouched");
				Require(RefCount(slots.buffers[0]) == 4, "One reference per slot and one held");
			}
			Require(RefCount(slots.buffers[0]) == 3, "Only the slots keep the buffer afterwards");
		}
	}

	// Helmet on, physics over the fit, helmet off: the sequence of a real session.
	void Test_Static_FollowsHelmetFit()
	{
		const Gpu  gpu;
		const auto mesh = MakeMesh();
		const auto fit = Moved(mesh, -3.0f);
		Slots      slots(1, gpu.Create(mesh));

		SlotBuffers buffers;
		buffers.Attach(kLayout, mesh.data(), slots.All());
		Require(buffers.InstallOwnBuffer(gpu.device.Get(), gpu.context.Get()), "Install");
		Pose(buffers, 9.0f);
		Require(buffers.Write(gpu.context.Get()), "Physics without a helmet");

		// DHH keeps a reference to the buffer it replaces, and one to its own.
		ComPtr<ID3D11Buffer> replaced = slots.buffers[0];
		ComPtr<ID3D11Buffer> fitted;
		fitted.Attach(gpu.Create(fit));
		slots.Swap(replaced.Get(), fitted.Get());

		Require(!buffers.IsCurrent(), "The swap must be noticed");
		Require(buffers.Sync(gpu.device.Get(), gpu.context.Get(), true), "Read DHH's fit");
		Require(buffers.SwapCount() == 1 && Shows(buffers, fit), "Positions() must be DHH's fit");
		Require(gpu.Contents(replaced.Get()) == mesh, "The buffer DHH puts back later must hold the authored mesh, not a pose");

		Pose(buffers, 2.0f);
		Require(buffers.Write(gpu.context.Get()), "Physics over the fit writes into DHH's buffer");
		Require(slots.buffers[0] == fitted.Get(), "DHH's buffer must stay in the slot, or DHH cannot take it out");
		Require(gpu.Contents(fitted.Get()) == Moved(mesh, 4.0f), "The pose reaches DHH's buffer");

		buffers.Restore(gpu.context.Get());
		Require(Shows(buffers, fit) && gpu.Contents(fitted.Get()) == fit, "Restore must give DHH's fit back");

		Pose(buffers, 2.0f);
		Require(buffers.Write(gpu.context.Get()), "Write");
		slots.Swap(fitted.Get(), replaced.Get());
		replaced.Reset();
		Require(buffers.Sync(gpu.device.Get(), gpu.context.Get(), true), "Read what DHH put back");
		Require(buffers.SwapCount() == 2 && Shows(buffers, mesh), "Helmet off: the authored mesh is back");
		Require(gpu.Contents(slots.buffers[0]) == mesh, "No leftover pose or fit in the buffer");
		Require(RefCount(fitted.Get()) == 1, "DHH's buffer must be let go");
		Require(buffers.CanWrite(), "Physics can continue at once");
	}

	void Test_Static_PollsWithoutWaiting()
	{
		const Gpu  gpu;
		const auto mesh = MakeMesh();
		const auto fit = Moved(mesh, -3.0f);
		Slots      slots(1, gpu.Create(mesh));

		SlotBuffers buffers;
		buffers.Attach(kLayout, mesh.data(), slots.All());
		ComPtr<ID3D11Buffer> fitted;
		fitted.Attach(gpu.Create(fit));
		slots.Swap(slots.buffers[0], fitted.Get());

		bool done = false;
		for (int frame = 0; frame < 2000 && !done; ++frame) {
			done = buffers.Sync(gpu.device.Get(), gpu.context.Get(), false);
			Require(done == buffers.CanWrite(), "Writable exactly when the contents are known");
			Require(Shows(buffers, done ? fit : mesh), "Positions() changes only when the contents have arrived");
			if (!done) {
				gpu.context->Flush();
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
		}
		Require(done, "The contents must arrive without a blocking wait");
	}

	void Test_Static_BuffersThatCannotBeWritten()
	{
		const Gpu  gpu;
		const auto mesh = MakeMesh();
		{
			Slots       slots(1, gpu.Create(mesh, D3D11_USAGE_IMMUTABLE));
			SlotBuffers buffers;
			buffers.Attach(kLayout, mesh.data(), slots.All());
			Require(buffers.Sync(gpu.device.Get(), gpu.context.Get(), true), "A read-only buffer can be read");
			Require(!buffers.CanWrite() && !buffers.Write(gpu.context.Get()), "but not written");
			Require(buffers.InstallOwnBuffer(gpu.device.Get(), gpu.context.Get()) && buffers.CanWrite(), "Own buffer instead");
		}
		{
			auto larger = mesh;
			larger.resize(mesh.size() + kLayout.stride);
			Slots       slots(1, gpu.Create(larger));
			SlotBuffers buffers;
			buffers.Attach(kLayout, mesh.data(), slots.All());
			Require(buffers.Sync(gpu.device.Get(), gpu.context.Get(), true) && !buffers.CanWrite(), "Another mesh's buffer is left alone");
			Require(Shows(buffers, mesh), "and not read as this mesh");
		}
		{
			Slots slots(2, gpu.Create(mesh));
			slots.buffers[1]->Release();
			slots.buffers[1] = nullptr;
			SlotBuffers buffers;
			buffers.Attach(kLayout, mesh.data(), slots.All());
			Require(buffers.Sync(gpu.device.Get(), gpu.context.Get(), true) && !buffers.CanWrite(), "An empty slot cannot be driven");
		}
	}

	void Test_Static_SeveralBuffers()
	{
		const Gpu  gpu;
		const auto mesh = MakeMesh();
		const auto fit = Moved(mesh, -3.0f);
		Slots      slots(2, gpu.Create(mesh));
		slots.buffers[1]->Release();
		slots.buffers[1] = gpu.Create(mesh);  // the engine gives each partition its own buffer

		SlotBuffers buffers;
		buffers.Attach(kLayout, mesh.data(), slots.All());
		Require(buffers.Sync(gpu.device.Get(), gpu.context.Get(), true), "Read back");
		Pose(buffers, 9.0f);
		Require(buffers.Write(gpu.context.Get()), "Write");
		Require(gpu.Contents(slots.buffers[0]) == Moved(mesh, 11.0f) && gpu.Contents(slots.buffers[1]) == Moved(mesh, 11.0f),
			"Every partition shows the pose");

		// Only the second one gets fitted: the next pose still has to keep each buffer's own contents.
		ComPtr<ID3D11Buffer> fitted;
		fitted.Attach(gpu.Create(fit));
		slots.Swap(slots.buffers[1], fitted.Get());
		Require(buffers.Sync(gpu.device.Get(), gpu.context.Get(), true) && Shows(buffers, fit), "The newcomer decides what is shown");
		Pose(buffers, 5.0f);
		Require(buffers.Write(gpu.context.Get()), "Write");
		buffers.Restore(gpu.context.Get());
		Require(gpu.Contents(slots.buffers[0]) == mesh && gpu.Contents(slots.buffers[1]) == fit, "Each buffer gets its own contents back");
	}
}

int RunStaticHairTests()
{
	struct TestCase
	{
		const char* name;
		void (*fn)();
	};

	const std::vector<TestCase> tests{
		{ "Static_PositionsOnlyTouchTheirBytes", Test_Static_PositionsOnlyTouchTheirBytes },
		{ "Static_VertexWeights", Test_Static_VertexWeights },
		{ "Static_WriteAndRestoreInPlace", Test_Static_WriteAndRestoreInPlace },
		{ "Static_OwnBufferOwnership", Test_Static_OwnBufferOwnership },
		{ "Static_FollowsHelmetFit", Test_Static_FollowsHelmetFit },
		{ "Static_PollsWithoutWaiting", Test_Static_PollsWithoutWaiting },
		{ "Static_BuffersThatCannotBeWritten", Test_Static_BuffersThatCannotBeWritten },
		{ "Static_SeveralBuffers", Test_Static_SeveralBuffers }
	};

	int failed = 0;
	for (const auto& t : tests) {
		try {
			t.fn();
			std::printf("[PASS] %s\n", t.name);
		} catch (const std::exception& ex) {
			std::printf("[FAIL] %s: %s\n", t.name, ex.what());
			++failed;
		}
	}

	std::printf("\nStaticHair Summary: %zu/%zu passed\n", tests.size() - static_cast<std::size_t>(failed), tests.size());
	return failed;
}
