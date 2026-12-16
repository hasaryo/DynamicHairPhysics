#pragma once

#include <unordered_set>

namespace DynamicHairPhysics
{
	// The nodes of an actor's loaded 3D, to check a skinned mesh's bones before reading them.
	//
	// A skin instance's bone list holds raw pointers that the game sets when it binds the mesh to the skeleton. A mesh
	// skinned to a bone the skeleton lacks can keep a pointer to a node that is already freed (an NPC's modded earring
	// under the face node did). The game only reads matrices through such a pointer, but a bone's name is a second
	// pointer: following it out of freed memory crashes. So a bone is read only when it is one of these nodes.
	class LiveNodeSet
	{
	public:
		explicit LiveNodeSet(RE::Actor* a_actor)
		{
			if (!a_actor) {
				return;
			}
			auto* thirdPerson = a_actor->Get3D(false);
			auto* firstPerson = a_actor->Get3D(true);
			Add(thirdPerson);
			if (firstPerson != thirdPerson) {
				Add(firstPerson);
			}
		}

		[[nodiscard]] bool Contains(const RE::NiAVObject* a_obj) const
		{
			return a_obj && _nodes.contains(a_obj);
		}

	private:
		void Add(RE::NiAVObject* a_root)
		{
			if (!a_root) {
				return;
			}
			RE::BSVisit::TraverseScenegraphObjects(a_root, [this](RE::NiAVObject* a_obj) {
				_nodes.insert(a_obj);
				return RE::BSVisit::BSVisitControl::kContinue;
			});
		}

		std::unordered_set<const RE::NiAVObject*> _nodes;
	};
}
