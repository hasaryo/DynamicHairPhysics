#pragma once

#include "StrandInstance.h"

#include <array>
#include <memory>
#include <span>
#include <vector>

namespace DynamicHairPhysics::Strands
{
	// Moves a mesh with the strands it hangs on, on the graphics card, and brings its vertices back from there. One actor's.
	class MeshSkinner
	{
	public:
		struct Hold  // on a strand: they are counted through all parts of the model
		{
			std::uint32_t strand{ 0 };
			float         at{ 0 };      // in points from its root
			float         weight{ 0 };  // all of a vertex's come to 1, the strongest first
		};
		static constexpr std::size_t kEach = 8;  // EACH in MeshSkin.hlsl
		struct Vertex
		{
			Vec3                    rest;  // in head-bone space
			std::array<Hold, kEach> on;
		};

		// a_points: of all strands as they rest, in head-bone space. a_vertices: the first a_moving of them move, the rest stays with
		// the head. a_edges: between them. a_margin: units the mesh keeps from the body. Only uses the device, so any thread will do.
		// Throws GpuError.
		MeshSkinner(std::shared_ptr<const Gpu> a_gpu, const StrandModel& a_model, std::span<const Vec3> a_points, std::span<const Vertex> a_vertices, std::uint32_t a_moving, std::span<const std::array<std::uint32_t, 2>> a_edges, float a_margin);

		// After StrandInstance::Simulate(). a_restarted: the hair went back to how it rests (Task::restarted). a_time: what Read()
		// is to say about it.
		void Skin(ID3D11DeviceContext* a_context, const StrandInstance& a_hair, const MeshCollider* a_collider, bool a_restarted, double a_time);
		// The oldest that was not read yet, once it has arrived: the vertices that move, in head-bone space. Nothing waits for the
		// card, so that takes a frame or more. False when there is none.
		bool Read(ID3D11DeviceContext* a_context, std::vector<Vec4>& a_out, double& a_time);

	private:
		struct OnItsWay
		{
			ComPtr<ID3D11Buffer> buffer;
			std::uint32_t        number{ 0 };  // 0: free
			double               time{ 0 };
		};

		std::shared_ptr<const Gpu> gpu_;
		std::uint32_t              vertexCount_{ 0 }, moving_{ 0 };
		float                      margin_{ 0 };
		Buffer                     vertices_, holds_, beside_;
		Buffer                     points_, frames_, visible_;  // of all parts, one after the other
		Buffer                     gaps_, constants_;
		std::array<Buffer, 2>      moved_;
		std::array<OnItsWay, 4>    back_;
		std::uint32_t              number_{ 0 };
	};
}
