#include "StaticHairBuffers.h"

#include <d3d11.h>
#include <wrl/client.h>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <utility>

namespace DynamicHairPhysics::StaticHair
{
	using Microsoft::WRL::ComPtr;

	void ReadPositions(const VertexLayout& a_layout, const std::uint8_t* a_bytes, Position* a_out) noexcept
	{
		const std::uint8_t* src = a_bytes + a_layout.posOffset;
		for (std::uint32_t v = 0; v < a_layout.vertexCount; ++v, src += a_layout.stride) {
			std::memcpy(a_out[v].data(), src, sizeof(float) * 3);
			a_out[v][3] = 0.0f;
		}
	}

	void WritePositions(const VertexLayout& a_layout, const Position* a_positions, std::uint8_t* a_bytes) noexcept
	{
		std::uint8_t* dst = a_bytes + a_layout.posOffset;
		for (std::uint32_t v = 0; v < a_layout.vertexCount; ++v, dst += a_layout.stride) {
			std::memcpy(dst, a_positions[v].data(), sizeof(float) * 3);
		}
	}

	float HalfToFloat(std::uint16_t a_half) noexcept
	{
		const std::uint32_t sign = static_cast<std::uint32_t>(a_half & 0x8000u) << 16;
		const std::uint32_t exp = (a_half >> 10) & 0x1Fu;
		const std::uint32_t mant = a_half & 0x03FFu;

		std::uint32_t outBits = 0;
		if (exp == 0) {
			if (mant == 0) {
				outBits = sign;
			} else {
				std::uint32_t m = mant;
				std::uint32_t e = 127 - 14;
				while ((m & 0x0400u) == 0) {
					m <<= 1;
					--e;
				}
				m &= 0x03FFu;
				outBits = sign | (e << 23) | (m << 13);
			}
		} else if (exp == 31) {
			outBits = sign | 0x7F800000u | (mant << 13);
		} else {
			outBits = sign | ((exp + (127 - 15)) << 23) | (mant << 13);
		}
		return std::bit_cast<float>(outBits);
	}

	bool ReadVertexWeights(
		const VertexLayout&         a_layout,
		const std::uint8_t*         a_bytes,
		std::uint32_t               a_skinOffset,
		std::uint32_t               a_boneCount,
		std::vector<VertexWeights>& a_out)
	{
		a_out.clear();
		if (!a_bytes || a_layout.vertexCount == 0 || a_boneCount == 0 || a_skinOffset + 12u > a_layout.stride) {
			return false;
		}
		a_out.resize(a_layout.vertexCount);
		std::uint32_t       bad = 0;
		const std::uint8_t* src = a_bytes + a_skinOffset;
		for (std::uint32_t v = 0; v < a_layout.vertexCount; ++v, src += a_layout.stride) {
			auto& out = a_out[v];
			std::memcpy(out.bone.data(), src + 8, 4);
			float sum = 0.0f;
			bool  ok = true;
			for (std::size_t k = 0; k < 4; ++k) {
				std::uint16_t half = 0;
				std::memcpy(&half, src + k * 2, sizeof(half));
				const float w = HalfToFloat(half);
				ok = ok && std::isfinite(w) && w >= 0.0f && w <= 1.001f && (w == 0.0f || out.bone[k] < a_boneCount);
				out.weight[k] = w;
				sum += w;
			}
			if (!ok || std::abs(sum - 1.0f) > 0.02f) {
				out = {};
				++bad;
			}
		}
		// A few odd vertices are normal; more than one in a hundred means this is not skinning.
		if (static_cast<std::uint64_t>(bad) * 100u > a_layout.vertexCount) {
			a_out.clear();
			return false;
		}
		return true;
	}

	struct SlotBuffers::Held
	{
		ComPtr<ID3D11Buffer>      buffer;
		ComPtr<ID3D11Buffer>      readback;  // copy on its way back from the GPU
		std::vector<std::uint8_t> contents;  // what its owner put in it; empty: the authored mesh
		bool                      known{ false };
		bool                      writable{ false };
		bool                      posed{ false };  // Write put another pose in it
	};

	SlotBuffers::SlotBuffers() = default;
	SlotBuffers::~SlotBuffers() = default;

	const std::uint8_t* SlotBuffers::ContentsOf(const Held& a_held) const noexcept
	{
		return a_held.contents.empty() ? authored_ : a_held.contents.data();
	}

	SlotBuffers::Held SlotBuffers::Hold(ID3D11Buffer* a_buffer) const
	{
		Held held;
		held.buffer = a_buffer;
		D3D11_BUFFER_DESC desc{};
		a_buffer->GetDesc(&desc);
		// A buffer of another size is not this mesh's data: never read or written.
		const bool sameSize = desc.ByteWidth == layout_.ByteSize();
		held.known = !sameSize;
		held.writable = sameSize && desc.Usage == D3D11_USAGE_DEFAULT;
		return held;
	}

	void SlotBuffers::Attach(const VertexLayout& a_layout, const std::uint8_t* a_authored, std::vector<Slot> a_slots)
	{
		layout_ = a_layout;
		authored_ = a_authored;
		slots_ = std::move(a_slots);
		seen_.assign(slots_.size(), nullptr);
		held_.clear();
		uploadOf_ = nullptr;
		positions_.resize(layout_.vertexCount);
		ReadPositions(layout_, authored_, positions_.data());
		const auto swaps = swapCount_;
		LookAtSlots(nullptr);  // nothing held yet, so no pose to take off
		swapCount_ = swaps;
	}

	bool SlotBuffers::IsCurrent() const noexcept
	{
		for (std::size_t i = 0; i < slots_.size(); ++i) {
			if (*slots_[i] != seen_[i]) {
				return false;
			}
		}
		return std::all_of(held_.begin(), held_.end(), [](const Held& a_h) { return a_h.known; });
	}

	void SlotBuffers::LookAtSlots(ID3D11DeviceContext* a_context)
	{
		bool swapped = false;
		for (std::size_t i = 0; i < slots_.size(); ++i) {
			swapped = swapped || *slots_[i] != seen_[i];
		}
		if (!swapped) {
			return;
		}

		++swapCount_;
		uploadOf_ = nullptr;
		std::vector<Held> now;
		for (std::size_t i = 0; i < slots_.size(); ++i) {
			auto* buffer = *slots_[i];
			seen_[i] = buffer;
			const auto holds = [buffer](const Held& a_h) { return a_h.buffer.Get() == buffer; };
			if (!buffer || std::any_of(now.begin(), now.end(), holds)) {
				continue;
			}
			if (const auto it = std::find_if(held_.begin(), held_.end(), holds); it != held_.end()) {
				now.push_back(std::move(*it));
				held_.erase(it);
			} else {
				now.push_back(Hold(buffer));
			}
		}
		// Whoever took a buffer out may put it back later (DHH does): it must not come back with an old pose in it.
		for (auto& gone : held_) {
			TakePoseOff(a_context, gone);
		}
		held_ = std::move(now);
		RefreshPositions();
	}

	void SlotBuffers::ReadBack(ID3D11Device* a_device, ID3D11DeviceContext* a_context, bool a_wait, Held& a_held) const
	{
		HRESULT hr = S_OK;
		if (!a_held.readback) {
			D3D11_BUFFER_DESC desc{};
			desc.ByteWidth = static_cast<UINT>(layout_.ByteSize());
			desc.Usage = D3D11_USAGE_STAGING;
			desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
			hr = a_device->CreateBuffer(&desc, nullptr, &a_held.readback);
			if (SUCCEEDED(hr)) {
				a_context->CopyResource(a_held.readback.Get(), a_held.buffer.Get());
			}
		}
		if (SUCCEEDED(hr)) {
			D3D11_MAPPED_SUBRESOURCE mapped{};
			hr = a_context->Map(a_held.readback.Get(), 0, D3D11_MAP_READ, a_wait ? 0u : D3D11_MAP_FLAG_DO_NOT_WAIT, &mapped);
			if (hr == DXGI_ERROR_WAS_STILL_DRAWING) {
				return;
			}
			if (SUCCEEDED(hr)) {
				if (std::memcmp(mapped.pData, authored_, layout_.ByteSize()) != 0) {
					const auto* bytes = static_cast<const std::uint8_t*>(mapped.pData);
					a_held.contents.assign(bytes, bytes + layout_.ByteSize());
				}
				a_context->Unmap(a_held.readback.Get(), 0);
			}
		}
		a_held.readback.Reset();
		a_held.known = true;
		a_held.writable = a_held.writable && SUCCEEDED(hr);  // what cannot be read could not be put back
	}

	bool SlotBuffers::Sync(ID3D11Device* a_device, ID3D11DeviceContext* a_context, bool a_wait)
	{
		LookAtSlots(a_context);
		bool learned = false;
		for (auto& held : held_) {
			if (!held.known) {
				ReadBack(a_device, a_context, a_wait, held);
				learned = learned || held.known;
			}
		}
		if (learned) {
			RefreshPositions();
		}
		return IsCurrent();
	}

	void SlotBuffers::RefreshPositions()
	{
		if (std::any_of(held_.begin(), held_.end(), [](const Held& a_h) { return !a_h.known; })) {
			return;
		}
		// After a swap the newcomer is what matters; a buffer that still holds the pose matches Positions() already.
		const auto it = std::find_if(held_.begin(), held_.end(), [](const Held& a_h) { return !a_h.posed; });
		if (it != held_.end()) {
			ReadPositions(layout_, ContentsOf(*it), positions_.data());
		}
	}

	bool SlotBuffers::CanWrite() const noexcept
	{
		return !slots_.empty() &&
		       std::none_of(seen_.begin(), seen_.end(), [](const ID3D11Buffer* a_b) { return a_b == nullptr; }) &&
		       std::all_of(held_.begin(), held_.end(), [](const Held& a_h) { return a_h.known && a_h.writable; });
	}

	bool SlotBuffers::HasPose() const noexcept
	{
		return std::any_of(held_.begin(), held_.end(), [](const Held& a_h) { return a_h.posed; });
	}

	bool SlotBuffers::Write(ID3D11DeviceContext* a_context)
	{
		if (!CanWrite()) {
			return false;
		}
		for (auto& held : held_) {
			if (uploadOf_ != held.buffer.Get()) {
				const auto* contents = ContentsOf(held);
				upload_.assign(contents, contents + layout_.ByteSize());
				uploadOf_ = held.buffer.Get();
			}
			WritePositions(layout_, positions_.data(), upload_.data());
			a_context->UpdateSubresource(held.buffer.Get(), 0, nullptr, upload_.data(), 0, 0);
			held.posed = true;
		}
		return true;
	}

	void SlotBuffers::TakePoseOff(ID3D11DeviceContext* a_context, Held& a_held) const
	{
		if (a_held.posed) {
			a_context->UpdateSubresource(a_held.buffer.Get(), 0, nullptr, ContentsOf(a_held), 0, 0);
			a_held.posed = false;
		}
	}

	void SlotBuffers::Restore(ID3D11DeviceContext* a_context)
	{
		LookAtSlots(a_context);
		for (auto& held : held_) {
			TakePoseOff(a_context, held);
		}
		RefreshPositions();
	}

	bool SlotBuffers::InstallOwnBuffer(ID3D11Device* a_device, ID3D11DeviceContext* a_context)
	{
		D3D11_BUFFER_DESC desc{};
		desc.ByteWidth = static_cast<UINT>(layout_.ByteSize());
		desc.Usage = D3D11_USAGE_DEFAULT;
		desc.BindFlags = D3D11_BIND_VERTEX_BUFFER;
		D3D11_SUBRESOURCE_DATA data{};
		data.pSysMem = authored_;

		Held own;
		if (FAILED(a_device->CreateBuffer(&desc, &data, &own.buffer))) {
			return false;
		}
		own.known = true;
		own.writable = true;

		Restore(a_context);
		for (std::size_t i = 0; i < slots_.size(); ++i) {
			auto* previous = *slots_[i];
			own.buffer->AddRef();
			*slots_[i] = own.buffer.Get();
			seen_[i] = own.buffer.Get();
			if (previous) {
				previous->Release();
			}
		}
		held_.clear();
		held_.push_back(std::move(own));
		uploadOf_ = nullptr;
		ReadPositions(layout_, authored_, positions_.data());
		return true;
	}
}
