#include "Gpu.h"

#include <algorithm>
#include <cstring>
#include <format>

#include "generated/StrandShaders.h"

namespace DynamicHairPhysics::Strands
{
	namespace
	{
		void Check(HRESULT a_result, const char* a_what)
		{
			if (FAILED(a_result)) {
				throw GpuError{ a_what, a_result };
			}
		}
	}

	std::shared_ptr<Gpu> Gpu::Create(ID3D11Device* a_device, std::string& a_error)
	{
		if (a_device->GetFeatureLevel() < D3D_FEATURE_LEVEL_11_0) {
			a_error = "the graphics device does not support Direct3D 11.0";
			return nullptr;
		}
		auto gpu = std::make_shared<Gpu>();
		gpu->device_ = a_device;
		static_assert(std::size(Shaders::kAll) == kShaderCount);
		for (std::size_t i = 0; i < kShaderCount; ++i) {
			const auto&   code = Shaders::kAll[i];
			const HRESULT result = a_device->CreateComputeShader(code.data, code.size, nullptr, &gpu->shaders_[i]);
			if (FAILED(result)) {
				a_error = std::format("the device refused the {} shader (0x{:08X})", code.name, static_cast<unsigned>(result));
				return nullptr;
			}
		}
		D3D11_SAMPLER_DESC sampler{};
		sampler.Filter = D3D11_FILTER_MIN_MAG_LINEAR_MIP_POINT;
		sampler.AddressU = sampler.AddressV = sampler.AddressW = D3D11_TEXTURE_ADDRESS_BORDER;  // no hair outside the grid
		sampler.ComparisonFunc = D3D11_COMPARISON_NEVER;
		if (FAILED(a_device->CreateSamplerState(&sampler, &gpu->linear_))) {
			a_error = "the device refused a sampler";
			return nullptr;
		}
		return gpu;
	}

	Buffer Gpu::Structured(std::uint32_t a_stride, std::uint32_t a_count, const void* a_data, bool a_writable) const
	{
		Buffer            out;
		D3D11_BUFFER_DESC desc{};
		desc.ByteWidth = a_stride * a_count;
		desc.Usage = a_writable ? D3D11_USAGE_DEFAULT : D3D11_USAGE_IMMUTABLE;
		desc.BindFlags = D3D11_BIND_SHADER_RESOURCE | (a_writable ? D3D11_BIND_UNORDERED_ACCESS : 0);
		desc.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
		desc.StructureByteStride = a_stride;
		const D3D11_SUBRESOURCE_DATA data{ a_data, 0, 0 };
		Check(device_->CreateBuffer(&desc, a_data ? &data : nullptr, &out.buffer), "structured buffer");
		Check(device_->CreateShaderResourceView(out.buffer.Get(), nullptr, &out.srv), "structured buffer view");
		if (a_writable) {
			Check(device_->CreateUnorderedAccessView(out.buffer.Get(), nullptr, &out.uav), "structured buffer view");
		}
		return out;
	}

	Buffer Gpu::Constants(std::uint32_t a_size) const
	{
		Buffer            out;
		D3D11_BUFFER_DESC desc{};
		desc.ByteWidth = (a_size + 15) & ~15u;
		desc.Usage = D3D11_USAGE_DYNAMIC;
		desc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
		desc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
		Check(device_->CreateBuffer(&desc, nullptr, &out.buffer), "constant buffer");
		return out;
	}

	ComPtr<ID3D11Buffer> Gpu::Readable(std::uint32_t a_bytes) const
	{
		ComPtr<ID3D11Buffer> out;
		D3D11_BUFFER_DESC    desc{};
		desc.ByteWidth = a_bytes;
		desc.Usage = D3D11_USAGE_STAGING;
		desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
		Check(device_->CreateBuffer(&desc, nullptr, &out), "readable buffer");
		return out;
	}

	Buffer Gpu::Dynamic(std::uint32_t a_stride, std::uint32_t a_count) const
	{
		Buffer            out;
		D3D11_BUFFER_DESC desc{};
		desc.ByteWidth = a_stride * a_count;
		desc.Usage = D3D11_USAGE_DYNAMIC;
		desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
		desc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
		desc.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
		desc.StructureByteStride = a_stride;
		Check(device_->CreateBuffer(&desc, nullptr, &out.buffer), "dynamic buffer");
		Check(device_->CreateShaderResourceView(out.buffer.Get(), nullptr, &out.srv), "dynamic buffer view");
		return out;
	}

	Grid Gpu::Cells(DXGI_FORMAT a_format, std::uint32_t a_x, std::uint32_t a_y, std::uint32_t a_z) const
	{
		Grid                       out;
		const D3D11_TEXTURE3D_DESC desc{ a_x, a_y, a_z, 1, a_format, D3D11_USAGE_DEFAULT, D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_UNORDERED_ACCESS, 0, 0 };
		ComPtr<ID3D11Texture3D>    texture;
		Check(device_->CreateTexture3D(&desc, nullptr, &texture), "grid");
		Check(device_->CreateShaderResourceView(texture.Get(), nullptr, &out.srv), "grid view");
		Check(device_->CreateUnorderedAccessView(texture.Get(), nullptr, &out.uav), "grid view");
		return out;
	}

	void Gpu::Upload(ID3D11DeviceContext* a_context, const Buffer& a_buffer, const void* a_data, std::size_t a_size)
	{
		D3D11_MAPPED_SUBRESOURCE mapped;
		Check(a_context->Map(a_buffer.buffer.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped), "buffer upload");
		std::memcpy(mapped.pData, a_data, a_size);
		a_context->Unmap(a_buffer.buffer.Get(), 0);
	}

	void Gpu::Run(ID3D11DeviceContext* a_context, Shader a_shader, std::uint32_t a_x, std::uint32_t a_y, std::uint32_t a_z) const
	{
		a_context->CSSetShader(shaders_[a_shader].Get(), nullptr, 0);
		a_context->Dispatch(a_x, a_y, a_z);
	}

	ComputeState::ComputeState(ID3D11DeviceContext* a_context) : context_(a_context)
	{
		context_->CSGetShader(&shader_, nullptr, nullptr);
		context_->CSGetConstantBuffers(0, 1, &constants_);
		context_->CSGetSamplers(0, 1, &sampler_);
		context_->CSGetShaderResources(0, kSrvs, srvs_[0].GetAddressOf());
		context_->CSGetUnorderedAccessViews(0, kUavs, uavs_[0].GetAddressOf());
	}

	ComputeState::~ComputeState()
	{
		Unbind(context_);
		context_->CSSetShader(shader_.Get(), nullptr, 0);
		context_->CSSetConstantBuffers(0, 1, constants_.GetAddressOf());
		context_->CSSetSamplers(0, 1, sampler_.GetAddressOf());
		context_->CSSetShaderResources(0, kSrvs, srvs_[0].GetAddressOf());
		constexpr std::array<UINT, kUavs> keep{ UINT(-1), UINT(-1), UINT(-1), UINT(-1), UINT(-1), UINT(-1), UINT(-1), UINT(-1) };
		context_->CSSetUnorderedAccessViews(0, kUavs, uavs_[0].GetAddressOf(), keep.data());
	}

	void SetSrvs(ID3D11DeviceContext* a_context, std::uint32_t a_first, std::initializer_list<ID3D11ShaderResourceView*> a_views)
	{
		a_context->CSSetShaderResources(a_first, static_cast<UINT>(a_views.size()), a_views.begin());
	}

	void SetUavs(ID3D11DeviceContext* a_context, std::initializer_list<ID3D11UnorderedAccessView*> a_views)
	{
		constexpr std::array<UINT, 8> keep{ UINT(-1), UINT(-1), UINT(-1), UINT(-1), UINT(-1), UINT(-1), UINT(-1), UINT(-1) };
		a_context->CSSetUnorderedAccessViews(0, static_cast<UINT>(a_views.size()), a_views.begin(), keep.data());
	}

	void SetConstants(ID3D11DeviceContext* a_context, const Buffer& a_buffer)
	{
		a_context->CSSetConstantBuffers(0, 1, a_buffer.buffer.GetAddressOf());
	}

	void Unbind(ID3D11DeviceContext* a_context)
	{
		constexpr std::array<ID3D11UnorderedAccessView*, 8> noUavs{};
		constexpr std::array<ID3D11ShaderResourceView*, 13> noSrvs{};
		a_context->CSSetUnorderedAccessViews(0, static_cast<UINT>(noUavs.size()), noUavs.data(), nullptr);
		a_context->CSSetShaderResources(0, static_cast<UINT>(noSrvs.size()), noSrvs.data());
	}
}
