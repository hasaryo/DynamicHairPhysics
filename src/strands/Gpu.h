#pragma once

// From StrandHair (see NOTICE.txt), without what draws strands.

#include <d3d11.h>
#include <wrl/client.h>

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace DynamicHairPhysics::Strands
{
	using Microsoft::WRL::ComPtr;

	struct Buffer
	{
		ComPtr<ID3D11Buffer>              buffer;
		ComPtr<ID3D11ShaderResourceView>  srv;
		ComPtr<ID3D11UnorderedAccessView> uav;
	};

	// Numbers in space, that compute shaders write and others read blended.
	struct Grid
	{
		ComPtr<ID3D11ShaderResourceView>  srv;
		ComPtr<ID3D11UnorderedAccessView> uav;
	};

	// The device and the compute shaders. One for the whole game.
	class Gpu
	{
	public:
		enum Shader
		{
			kIntegrate,
			kStrandLevel,
			kLocalShape,
			kKinks,
			kGather,
			kTogether,
			kLength,
			kLengthExact,
			kSdfClear,
			kSdfBuild,
			kSdfFinish,
			kSdfSpread,
			kSdfDrape,
			kSdfCollide,
			kSdfMeasure,
			kSkinCollider,
			kMarkInside,
			kMeshMeasure,
			kMeshSkin,
			kMeshTogether,
			kMeshFinish,
			kShaderCount
		};

		// Null with a reason when the device lacks something.
		[[nodiscard]] static std::shared_ptr<Gpu> Create(ID3D11Device* a_device, std::string& a_error);

		// These throw GpuError: they only fail when video memory runs out or the device is gone.
		[[nodiscard]] Buffer Structured(std::uint32_t a_stride, std::uint32_t a_count, const void* a_data, bool a_writable) const;
		[[nodiscard]] Buffer Constants(std::uint32_t a_size) const;
		[[nodiscard]] ComPtr<ID3D11Buffer> Readable(std::uint32_t a_bytes) const;  // to copy into, and read by the CPU
		[[nodiscard]] Buffer Dynamic(std::uint32_t a_stride, std::uint32_t a_count) const;  // written by the CPU each frame
		[[nodiscard]] Grid   Cells(DXGI_FORMAT a_format, std::uint32_t a_x, std::uint32_t a_y, std::uint32_t a_z) const;

		static void Upload(ID3D11DeviceContext* a_context, const Buffer& a_buffer, const void* a_data, std::size_t a_size);

		void Run(ID3D11DeviceContext* a_context, Shader a_shader, std::uint32_t a_x, std::uint32_t a_y = 1, std::uint32_t a_z = 1) const;

		[[nodiscard]] ID3D11Device*       Device() const { return device_.Get(); }
		[[nodiscard]] ID3D11SamplerState* LinearSampler() const { return linear_.Get(); }

	private:
		ComPtr<ID3D11Device>                                  device_;
		std::array<ComPtr<ID3D11ComputeShader>, kShaderCount> shaders_;
		ComPtr<ID3D11SamplerState>                            linear_;
	};

	struct GpuError
	{
		const char* what;
		HRESULT     result;
	};

	// Puts back what the compute stage held. Someone else's renderer is in the middle of a frame when we run.
	class ComputeState
	{
	public:
		explicit ComputeState(ID3D11DeviceContext* a_context);
		~ComputeState();
		ComputeState(const ComputeState&) = delete;
		ComputeState& operator=(const ComputeState&) = delete;

	private:
		static constexpr UINT kSrvs = 13;
		static constexpr UINT kUavs = 8;

		ID3D11DeviceContext*                                  context_;
		ComPtr<ID3D11ComputeShader>                           shader_;
		ComPtr<ID3D11Buffer>                                  constants_;
		ComPtr<ID3D11SamplerState>                            sampler_;
		std::array<ComPtr<ID3D11ShaderResourceView>, kSrvs>   srvs_;
		std::array<ComPtr<ID3D11UnorderedAccessView>, kUavs>  uavs_;
	};

	void SetSrvs(ID3D11DeviceContext* a_context, std::uint32_t a_first, std::initializer_list<ID3D11ShaderResourceView*> a_views);
	void SetUavs(ID3D11DeviceContext* a_context, std::initializer_list<ID3D11UnorderedAccessView*> a_views);
	void SetConstants(ID3D11DeviceContext* a_context, const Buffer& a_buffer);
	void Unbind(ID3D11DeviceContext* a_context);
}
