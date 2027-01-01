#include "StrandTracer.h"
#include "strands/Parallel.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <ranges>
#include <unordered_map>
#include <utility>

// Windows has these as macros.
#undef near
#undef far

namespace DynamicHairPhysics::Strands
{
	namespace
	{
		constexpr std::uint32_t kNone = 0xFFFFFFFF;
		constexpr float         kInfinity = std::numeric_limits<float>::infinity();
		constexpr float         kStays = 0.98f;       // pins from there on: the vertex goes with the head
		constexpr float         kMoves = 0.9f;        // pins below that: the analyzer has it move
		constexpr float         kShortest = 0.5f;     // units: shorter lines are no hair
		constexpr float         kOnHead = 1.5f;       // units off the head where strands may begin
		constexpr float         kGoesOn = 1.5f;       // units between the end of a lock and the beginning of the one that goes on from there
		constexpr float         kBehind = 3.0f;       // hair that begins before that has none above it
		constexpr float         kAbove = 2.5f;        // units higher up begins the hair that others are beneath,
		constexpr float         kBeneath = 2.6f;      // when they are that close
		constexpr float         kApart = 0.35f;       // and that much of it stays where it begins all the same
		constexpr float         kReaches = 4.0f;      // units from its beginning in the air to the strand it grows out of
		constexpr std::size_t   kMostSteps = 400;     // triangles a line goes through, each way
		constexpr std::size_t   kFine = 64;           // points to judge a strand by
		constexpr float         kLyingOff = 2.5f;     // units off the head where hair still lies on it,
		constexpr float         kSteep = 0.65f;       // how steeply down it hangs, and
		constexpr float         kFor = 2.5f;          // units it has to do so
		constexpr float         kFirmest = 0.95f;     // the most hair that lies on the head is held
		constexpr float         kWhole = 0.9f;        // hair that lies on it that far is combed back, into a band or a bun: held to its end, and so that
		constexpr float         kPastEnd = 3.0f;      // the end is, too
		constexpr float         kLoosely = 1.3f;      // units between strands where a few are enough
		constexpr float         kWisp = 2.0f;         // units, about: as wide are wisps that move their own way
		constexpr float         kStub = 9.0f;         // units: shorter locks are stiffer
		constexpr float         kFront = 3.5f;        // in front of the ears: bangs begin and end there,
		constexpr float         kBrow = 5.0f;         // above the eyes, and
		constexpr float         kChin = -8.5f;        // not lower than that
		constexpr std::size_t   kAlike = 9;           // strands beside each other are held as far as each other,
		constexpr float         kBeside = 2.5f;       // when they are no more units apart than that
		constexpr float         kLongHair = 20.0f;    // units: strands with twice the points
		constexpr int           kRounded = 2;         // times the corners of the mesh are taken off a strand
		constexpr float         kTieReach = 2.0f;     // units around a tie: what comes by there is in it
		constexpr float         kTieBefore = 5.0f;    // units before it, where the hair still comes from all sides
		constexpr float         kTieAfter = 3.0f;     // and after it,
		constexpr float         kTieApart = 0.9f;     // 1: all of it comes from the same one
		constexpr float         kTieOff = 4.0f;       // units off the head: farther out locks only cross each other,
		constexpr float         kTieSkull = 7.0f;     // and off the skull: a bead lower on a braid holds nothing to the head
		constexpr float         kBand = 5.0f;         // units: what holds hair together is no larger
		constexpr float         kHangs = 3.0f;        // units a lock goes down that hangs
		constexpr float         kStill = 0.12f;       // hair that is this firmly held stays with the head where the analyzer has it so
		constexpr float         kThin = 0.35f;        // as wide as that, against their length, are single locks and braids
		constexpr float         kStands = 1.6f;       // units off the head, where the tips of hair are that stands up

		Vec3 V(const Math::Vec3& v) { return { v.x, v.y, v.z }; }

		// The head as an egg on a neck.
		class Head
		{
		public:
			explicit Head(const TraceHead& a_head) : at_(V(a_head.center)), radii_(V(a_head.radii)) {}

			// Units outside of the skull, below 0 inside.
			[[nodiscard]] float OffSkull(const Vec3& p) const
			{
				const Vec3  q = p - at_;
				const Vec3  k{ q.x / radii_.x, q.y / radii_.y, q.z / radii_.z };
				const Vec3  g{ k.x / radii_.x, k.y / radii_.y, k.z / radii_.z };
				const float far = Length(k), steep = Length(g);
				return steep > 1e-6f ? far * (far - 1) / steep : -radii_.x;
			}
			// And of the neck, that goes down from its back.
			[[nodiscard]] float Off(const Vec3& p) const
			{
				const Vec3  top{ 0, -0.5f, -2.5f }, way{ 0, -0.5f, -9 };
				const float along = std::clamp(Dot(p - top, way) / Dot(way, way), 0.0f, 1.0f);
				return (std::min)(OffSkull(p), Length(p - top - way * along) - 4.3f);
			}
			// Away from it.
			[[nodiscard]] Vec3 Out(const Vec3& p) const
			{
				constexpr float h = 0.1f;
				const Vec3      slope{ Off(p + Vec3{ h, 0, 0 }) - Off(p - Vec3{ h, 0, 0 }), Off(p + Vec3{ 0, h, 0 }) - Off(p - Vec3{ 0, h, 0 }), Off(p + Vec3{ 0, 0, h }) - Off(p - Vec3{ 0, 0, h }) };
				return Normalize(slope);
			}
			// Where hair grows: not on the face and not on the neck.
			[[nodiscard]] bool Scalp(const Vec3& p) const
			{
				const bool face = p.y > at_.y + 0.35f * radii_.y && p.z < at_.z + 0.35f * radii_.z;
				return !face && p.z > -4.5f;
			}

		private:
			Vec3 at_, radii_;
		};

		// Where a line crosses the edge from vertex a to vertex b, both counted through all meshes.
		struct Crossing
		{
			std::uint32_t a, b;
			float         share;
		};

		struct Line
		{
			std::vector<Crossing> way;     // root to tip
			std::vector<float>    texture;  // of its own part: how far along the texture each crossing is
			std::vector<float>    length;  // units from the root, for all of it
			std::size_t           own{ 0 };  // where its own part begins, after the way to it along another
			StrandKind            kind{ StrandKind::kLong };
			std::uint32_t         strand{ kNone };
			std::uint32_t         lock{ 0 };      // which one it is in
			bool                  first{ false };  // one of the few that tell what the hair is like, however many strands there are
			const Line*           on{ nullptr };  // goes on where this one ends, and has all of it: one strand for both
			std::shared_ptr<Line> rooted;         // the same, from where it begins on the head beneath other hair
		};

		const Line& Whole(const Line& a_line)
		{
			const auto* line = &a_line;
			while (line->on) {
				line = line->on;
			}
			return *line;
		}

		// A lock of hair: triangles that hang together in space and in the texture.
		struct Sheet
		{
			std::vector<std::uint32_t> faces, vertices;  // vertices: welded
			int                        axis{ 1 };        // of the texture, that the hair runs along: 0 across, 1 down
			bool                       up{ false };      // the roots are at the higher end of it
			std::vector<Line>          lines;
			std::uint32_t              rope{ kNone };    // the analyzer's guide it belongs to as a whole
			std::size_t                moving{ 0 };      // vertices that the analyzer has move
			bool                       hair{ false };    // it has strands
			bool                       goesOn{ false };  // it would, if there is hair where it begins
			float                      width{ 0 };       // against its length
			bool                       band{ false };    // it ties hair
		};

		// Vertices of all meshes together.
		struct Vertices
		{
			std::vector<Vec3>          at;
			std::vector<float>         pin;   // of hair that the strands move, 0: they know better what lies on the head
			std::vector<float>         given;  // the analyzer's
			std::vector<std::uint32_t> first;

			[[nodiscard]] Vec3 On(const Crossing& a_crossing) const { return Lerp(at[a_crossing.a], at[a_crossing.b], a_crossing.share); }
		};

		class Mesh
		{
		public:
			struct Face
			{
				std::array<std::uint32_t, 3> corner;                      // welded vertices
				std::array<std::uint32_t, 3> next{ kNone, kNone, kNone };  // the face on the other side of the edge across from each corner
				std::array<std::array<float, 3>, 2> step{};  // how much more it is at each corner, for each axis of the texture and each step along it
				std::array<bool, 2>          runs{};         // whether that is known
			};

			Mesh(const TraceMesh& a_mesh, const Vertices& a_all, std::uint32_t a_first) : all_(a_all), first_(a_first)
			{
				Weld(a_mesh);
				Join();
			}

			std::vector<Face>          faces;
			std::vector<std::uint32_t> vertex;    // of each welded one, the first it was made of. Counted through all meshes
			std::vector<std::uint32_t> weldedOf;  // of each vertex of the mesh
			std::vector<Vec2>          uv;        // of each welded one
			std::vector<Sheet>         sheets;
			std::vector<std::uint32_t> sheetOf;   // of each welded one

			[[nodiscard]] float Texture(std::uint32_t a_welded, int a_axis) const { return a_axis ? uv[a_welded].y : uv[a_welded].x; }
			[[nodiscard]] Vec3  At(std::uint32_t a_welded) const { return all_.at[vertex[a_welded]]; }
			[[nodiscard]] float Pin(std::uint32_t a_welded) const { return all_.pin[vertex[a_welded]]; }
			[[nodiscard]] const Vertices& All() const { return all_; }

			// The line through a place on a face, along an axis of the texture, from where it is lowest to where it is highest.
			[[nodiscard]] Line Through(std::uint32_t a_face, const std::array<float, 3>& a_at, int a_axis) const
			{
				Line back, out;
				Walk(a_face, a_at, a_axis, -1, back);
				out.way.assign(back.way.rbegin(), back.way.rend());
				out.texture.assign(back.texture.rbegin(), back.texture.rend());
				Walk(a_face, a_at, a_axis, 1, out);
				Measure(out);
				return out;
			}

			void Measure(Line& a_line) const
			{
				a_line.length.assign(a_line.way.size(), 0.0f);
				for (std::size_t i = 1; i < a_line.way.size(); ++i) {
					a_line.length[i] = a_line.length[i - 1] + Length(all_.On(a_line.way[i]) - all_.On(a_line.way[i - 1]));
				}
			}

		private:
			void Weld(const TraceMesh& a_mesh)
			{
				struct Key
				{
					std::array<std::int64_t, 5> of;
					bool                        operator==(const Key&) const = default;
				};
				struct Hash
				{
					std::size_t operator()(const Key& a_key) const
					{
						std::size_t out = 14695981039346656037ull;
						for (const auto value : a_key.of) {
							out = (out ^ static_cast<std::size_t>(value)) * 1099511628211ull;
						}
						return out;
					}
				};
				std::unordered_map<Key, std::uint32_t, Hash> known;
				known.reserve(a_mesh.positions.size());
				weldedOf.reserve(a_mesh.positions.size());
				for (std::uint32_t v = 0; v < a_mesh.positions.size(); ++v) {
					const auto& p = a_mesh.positions[v];
					const auto& t = a_mesh.uv[v];
					const auto  round = [](float a_value, float a_fine) { return static_cast<std::int64_t>(std::llround(static_cast<double>(a_value) * a_fine)); };
					const auto [found, fresh] = known.try_emplace(Key{ { round(p.x, 200), round(p.y, 200), round(p.z, 200), round(t.x, 2000), round(t.y, 2000) } }, static_cast<std::uint32_t>(vertex.size()));
					if (fresh) {
						vertex.push_back(first_ + v);
						uv.push_back(t);
					}
					weldedOf.push_back(found->second);
				}

				// A lock that shows from both sides has all triangles twice, back to back.
				std::vector<std::array<std::uint32_t, 4>> sorted;
				for (std::uint32_t i = 0; i + 2 < a_mesh.triangles.size(); i += 3) {
					std::array<std::uint32_t, 3> c{ weldedOf[a_mesh.triangles[i]], weldedOf[a_mesh.triangles[i + 1]], weldedOf[a_mesh.triangles[i + 2]] };
					if (c[0] != c[1] && c[1] != c[2] && c[0] != c[2]) {
						std::ranges::sort(c);
						sorted.push_back({ c[0], c[1], c[2], i });
					}
				}
				std::ranges::sort(sorted);
				std::vector<std::uint32_t> kept;
				for (std::size_t i = 0; i < sorted.size(); ++i) {
					if (i == 0 || !std::equal(sorted[i].begin(), sorted[i].begin() + 3, sorted[i - 1].begin())) {
						kept.push_back(sorted[i][3]);
					}
				}
				std::ranges::sort(kept);
				for (const auto i : kept) {
					Face face{ { weldedOf[a_mesh.triangles[i]], weldedOf[a_mesh.triangles[i + 1]], weldedOf[a_mesh.triangles[i + 2]] } };
					const Vec2  a = uv[face.corner[0]], b = uv[face.corner[1]], c = uv[face.corner[2]];
					const float u1 = b.x - a.x, v1 = b.y - a.y, u2 = c.x - a.x, v2 = c.y - a.y;
					const float area = u1 * v2 - u2 * v1;
					if (std::abs(area) > 1e-9f) {
						for (int axis = 0; axis < 2; ++axis) {
							const float tu = axis ? 0.0f : 1.0f, tv = axis ? 1.0f : 0.0f;
							const float second = (tu * v2 - u2 * tv) / area, third = (u1 * tv - tu * v1) / area;
							face.step[axis] = { -second - third, second, third };
							face.runs[axis] = std::isfinite(second) && std::isfinite(third);
						}
					}
					faces.push_back(face);
				}
			}

			void Join()
			{
				std::unordered_map<std::uint64_t, std::pair<std::uint32_t, std::uint32_t>> open;  // face and corner, by the edge across from it
				open.reserve(faces.size() * 2);
				std::vector<std::uint32_t> up(vertex.size());
				std::iota(up.begin(), up.end(), 0u);
				const auto top = [&](std::uint32_t v) {
					while (up[v] != v) {
						v = up[v] = up[up[v]];
					}
					return v;
				};
				for (std::uint32_t f = 0; f < faces.size(); ++f) {
					auto& face = faces[f];
					for (std::uint32_t i = 0; i < 3; ++i) {
						const std::uint32_t a = face.corner[(i + 1) % 3], b = face.corner[(i + 2) % 3];
						up[top(a)] = top(b);
						const std::uint64_t key = std::uint64_t{ (std::min)(a, b) } << 32 | (std::max)(a, b);
						if (const auto found = open.find(key); found == open.end()) {
							open.emplace(key, std::pair{ f, i });
						} else if (found->second.first != kNone) {
							face.next[i] = found->second.first;
							faces[found->second.first].next[found->second.second] = f;
							found->second.first = kNone;  // a third one there has none beside it
						}
					}
				}
				std::vector<std::uint32_t> topOf(vertex.size(), kNone);
				for (std::uint32_t f = 0; f < faces.size(); ++f) {
					auto& sheet = topOf[top(faces[f].corner[0])];
					if (sheet == kNone) {
						sheet = static_cast<std::uint32_t>(sheets.size());
						sheets.emplace_back();
					}
					sheets[sheet].faces.push_back(f);
				}
				sheetOf.assign(vertex.size(), 0);
				for (std::uint32_t v = 0; v < vertex.size(); ++v) {
					if (topOf[top(v)] == kNone) {  // of no triangle
						topOf[top(v)] = static_cast<std::uint32_t>(sheets.size());
						sheets.emplace_back();
					}
					const auto sheet = sheetOf[v] = topOf[top(v)];
					sheets[sheet].vertices.push_back(v);
					sheets[sheet].moving += Pin(v) < kMoves;
				}
			}

			// From triangle to triangle until the mesh ends, or the texture runs back from there, as it does on both sides of a parting.
			void Walk(std::uint32_t f, std::array<float, 3> at, int a_axis, float a_way, Line& a_out) const
			{
				float place = 0;
				for (int i = 0; i < 3; ++i) {
					place += at[i] * Texture(faces[f].corner[i], a_axis);
				}
				for (std::size_t n = 0; n < kMostSteps && faces[f].runs[a_axis]; ++n) {
					const Face& face = faces[f];
					float       far = kInfinity;
					int         across = -1;
					for (int i = 0; i < 3; ++i) {
						if (const float step = face.step[a_axis][i] * a_way; step < -1e-9f) {
							if (const float way = (std::max)(at[i], 0.0f) / -step; way < far) {
								far = way;
								across = i;
							}
						}
					}
					if (across < 0) {
						return;
					}
					const int a = (across + 1) % 3, b = (across + 2) % 3;
					for (int i = 0; i < 3; ++i) {
						at[i] = i == across ? 0.0f : (std::max)(at[i] + face.step[a_axis][i] * a_way * far, 0.0f);
					}
					const float sum = (std::max)(at[a] + at[b], 1e-9f);
					place += a_way * far;
					a_out.way.push_back({ vertex[face.corner[a]], vertex[face.corner[b]], at[b] / sum });
					a_out.texture.push_back(place);
					const auto next = face.next[across];
					if (next == kNone || !faces[next].runs[a_axis]) {
						return;
					}
					const auto&          beside = faces[next];
					std::array<float, 3> there{};
					int                  opposite = -1;
					for (int i = 0; i < 3; ++i) {
						if (beside.corner[i] == face.corner[a]) {
							there[i] = at[a] / sum;
						} else if (beside.corner[i] == face.corner[b]) {
							there[i] = at[b] / sum;
						} else {
							opposite = i;
						}
					}
					if (opposite < 0 || beside.step[a_axis][opposite] * a_way <= 0) {
						return;
					}
					f = next;
					at = there;
				}
			}

			const Vertices& all_;
			std::uint32_t   first_;
		};

		// Where a line is at some place along the texture, at one of its ends if that is not on it.
		float LengthAt(const Line& a_line, float a_texture)
		{
			const auto&       t = a_line.texture;
			const auto        own = std::span(a_line.length).subspan(a_line.own);
			const bool        rises = t.back() >= t.front();
			const std::size_t next = static_cast<std::size_t>((rises ? std::ranges::lower_bound(t, a_texture) : std::ranges::lower_bound(t, a_texture, std::greater{})) - t.begin());
			if (next == 0) {
				return own.front();
			}
			if (next == t.size()) {
				return own.back();
			}
			const float wide = t[next] - t[next - 1];
			return std::lerp(own[next - 1], own[next], std::abs(wide) > 1e-9f ? (a_texture - t[next - 1]) / wide : 0.0f);
		}

		Crossing CrossingAt(const Line& a_line, float a_length, std::size_t& a_after, float& a_share)
		{
			const auto next = std::ranges::lower_bound(a_line.length, a_length);
			a_after = static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(next - a_line.length.begin() - 1, 0, static_cast<std::ptrdiff_t>(a_line.way.size()) - 2));
			const float wide = a_line.length[a_after + 1] - a_line.length[a_after];
			a_share = wide > 1e-9f ? std::clamp((a_length - a_line.length[a_after]) / wide, 0.0f, 1.0f) : 0.0f;
			return a_line.way[a_after];
		}

		Vec3 PlaceAt(const Line& a_line, const Vertices& a_all, float a_length)
		{
			std::size_t after;
			float       share;
			const auto  from = CrossingAt(a_line, a_length, after, share);
			return Lerp(a_all.On(from), a_all.On(a_line.way[after + 1]), share);
		}

		// Points at even distances along a line.
		std::vector<Vec3> Even(const Line& a_line, const Vertices& a_all, std::size_t a_count)
		{
			std::vector<Vec3> out(a_count);
			for (std::size_t i = 0; i < a_count; ++i) {
				out[i] = PlaceAt(a_line, a_all, a_line.length.back() * static_cast<float>(i) / static_cast<float>(a_count - 1));
			}
			return out;
		}

		// How much more an end of a line looks like where hair grows than the other: closer to the head, and higher.
		float RootAt(const Head& a_head, const Vec3& a_end, const Vec3& a_other)
		{
			return std::clamp(a_head.Off(a_other) - a_head.Off(a_end), -3.0f, 3.0f) + std::clamp(0.25f * (a_end.z - a_other.z), -2.5f, 2.5f);
		}

		// Which way the hair of a lock runs in the texture. Down it in nearly all of them, but some use a stretch of it that is drawn
		// across. Along the hair a lock goes away from the head; across it, it does not.
		void FindAxis(const Mesh& a_mesh, Sheet& a_sheet, const Vertices& a_all, const Head& a_head, const std::array<float, 2>& a_favor)
		{
			constexpr std::size_t kLooks = 9;
			std::array<float, 2>  score{};
			for (int axis = 0; axis < 2; ++axis) {
				float       length = 0, grows = 0;
				const auto  looks = (std::min)(a_sheet.faces.size(), kLooks);
				std::size_t many = 0;
				for (std::size_t i = 0; i < looks; ++i) {
					const auto line = a_mesh.Through(a_sheet.faces[(2 * i + 1) * a_sheet.faces.size() / (2 * looks)], { 0.33f, 0.36f, 0.31f }, axis);
					if (line.way.size() < 2 || line.length.back() < 1e-3f) {
						continue;
					}
					length += line.length.back();
					grows += std::abs(RootAt(a_head, a_all.On(line.way.front()), a_all.On(line.way.back()))) / (std::max)(line.length.back(), 1.0f);
					++many;
				}
				if (many) {
					score[axis] = length / static_cast<float>(many) * (0.15f + grows / static_cast<float>(many)) * a_favor[axis];
				}
			}
			a_sheet.axis = score[0] > score[1] ? 0 : 1;
		}

		// Strands through a lock, evenly spread across it: always the next one where it is the farthest to any. Those for a wide spacing
		// are the first of those for a narrow one, so it can go on from there, and what is too much can be left out again.
		class Comb
		{
		public:
			Comb(const Mesh& a_mesh, Sheet& a_sheet, bool a_still = false) : mesh_(a_mesh), sheet_(a_sheet), still_(a_still)
			{
				a_sheet.lines.clear();
				for (const auto v : a_sheet.vertices) {
					if (a_still || a_mesh.Pin(v) < kStays) {
						moving_.push_back(v);
						middle_ += a_mesh.Texture(v, 1 - a_sheet.axis);
					}
				}
				middle_ /= static_cast<float>((std::max)(moving_.size(), std::size_t{ 1 }));
				off_.assign(moving_.size(), kInfinity);
				asked_.resize(moving_.size());
			}

			// Until nothing is farther than that from a strand, or there are so many.
			void Go(float a_apart, std::size_t a_most = (std::numeric_limits<std::size_t>::max)())
			{
				if (moving_.empty() || (sheet_.lines.empty() && !First())) {
					return;
				}
				while (sheet_.lines.size() < a_most) {
					std::size_t farthest = moving_.size();
					for (std::size_t i = 0; i < moving_.size(); ++i) {
						if (!asked_[i] && off_[i] > a_apart && (farthest == moving_.size() || off_[i] > off_[farthest])) {
							farthest = i;
						}
					}
					if (farthest == moving_.size()) {
						return;
					}
					asked_[farthest] = true;
					// Not along the very edge of the lock, where a line would fall off it.
					for (const auto f : facesOf_[moving_[farthest]]) {
						std::array<float, 3> at{};
						for (int i = 0; i < 3; ++i) {
							at[i] = mesh_.faces[f].corner[i] == moving_[farthest] ? 0.8f : 0.1f;
						}
						const auto before = sheet_.lines.size();
						if (mesh_.faces[f].runs[sheet_.axis]) {
							Add(f, at, off_[farthest]);
						}
						if (sheet_.lines.size() > before && off_[farthest] <= a_apart) {
							break;
						}
					}
				}
			}

			// How far from the others each of the lock's lines was when it was added.
			[[nodiscard]] const std::vector<float>& Gaps() const { return gaps_; }

			// Leaves out those that were closer than that.
			void Keep(float a_apart)
			{
				std::size_t kept = 0;
				for (std::size_t i = 0; i < gaps_.size(); ++i) {
					if (gaps_[i] > a_apart) {
						if (kept != i) {
							sheet_.lines[kept] = std::move(sheet_.lines[i]);
						}
						++kept;
					}
				}
				sheet_.lines.resize(kept);
			}

		private:
			void Add(std::uint32_t a_face, const std::array<float, 3>& a_at, float a_gap)
			{
				auto line = mesh_.Through(a_face, a_at, sheet_.axis);
				if (line.way.size() < 2 || line.length.back() < kShortest) {
					return;
				}
				for (std::size_t i = 0; i < moving_.size(); ++i) {
					off_[i] = (std::min)(off_[i], Length(mesh_.At(moving_[i]) - PlaceAt(line, mesh_.All(), LengthAt(line, mesh_.Texture(moving_[i], sheet_.axis)))));
				}
				line.first = a_gap > kLoosely;
				sheet_.lines.push_back(std::move(line));
				gaps_.push_back(a_gap);
			}

			// The first one through the middle, over the most of it.
			bool First()
			{
				facesOf_.clear();
				std::uint32_t        best = kNone;
				std::array<float, 3> bestAt{};
				float                least = kInfinity;
				for (const auto f : sheet_.faces) {
					const auto& corner = mesh_.faces[f].corner;
					float       low = kInfinity, high = -kInfinity;
					for (const auto c : corner) {
						facesOf_[c].push_back(f);
						low = (std::min)(low, mesh_.Texture(c, 1 - sheet_.axis));
						high = (std::max)(high, mesh_.Texture(c, 1 - sheet_.axis));
					}
					if (!mesh_.faces[f].runs[sheet_.axis] || (!still_ && mesh_.Pin(corner[0]) >= kStays && mesh_.Pin(corner[1]) >= kStays && mesh_.Pin(corner[2]) >= kStays)) {
						continue;
					}
					// The place on it that is the closest to the middle.
					for (int i = 0; i < 3; ++i) {
						const int   j = (i + 1) % 3, k = (i + 2) % 3;
						const float from = mesh_.Texture(corner[i], 1 - sheet_.axis), to = mesh_.Texture(corner[j], 1 - sheet_.axis);
						const float share = std::clamp(std::abs(to - from) > 1e-9f ? (middle_ - from) / (to - from) : 0.5f, 0.1f, 0.9f);
						const float miss = std::abs(std::lerp(from, to, share) - middle_) / (std::max)(high - low, 1e-6f);
						if (miss < least - 1e-4f) {
							least = miss;
							best = f;
							bestAt = {};
							bestAt[i] = (1 - share) * 0.98f;
							bestAt[j] = share * 0.98f;
							bestAt[k] = 0.02f;
						}
					}
				}
				if (best == kNone) {
					return false;
				}
				Add(best, bestAt, kInfinity);
				return true;
			}

			const Mesh&                                                   mesh_;
			Sheet&                                                        sheet_;
			bool                                                          still_;
			std::vector<std::uint32_t>                                    moving_;
			float                                                         middle_{ 0 };
			std::vector<float>                                            off_;    // of each moving vertex, from the closest strand
			std::vector<bool>                                             asked_;  // each of them, for a strand through it
			std::vector<float>                                            gaps_;
			std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> facesOf_;
		};

		// The lines of a lock all begin at the same end of it.
		void Turn(Sheet& a_sheet, const Vertices& a_all, const Head& a_head)
		{
			float roots = 0;
			for (const auto& line : a_sheet.lines) {
				roots += RootAt(a_head, a_all.On(line.way.front()), a_all.On(line.way.back())) * (std::min)(line.length.back(), 10.0f);
			}
			a_sheet.up = roots < 0;
			if (a_sheet.up) {
				for (auto& line : a_sheet.lines) {
					std::ranges::reverse(line.way);
					std::ranges::reverse(line.texture);
					const float whole = line.length.back();
					std::ranges::reverse(line.length);
					for (auto& length : line.length) {
						length = whole - length;
					}
				}
			}
		}

		// Whether a lock hangs down: most of its lines go down by enough, end steeply, and that far off the head.
		bool Hangs(const Sheet& a_sheet, const Vertices& a_all, const Head& a_head, float a_down, float a_off)
		{
			float hangs = 0, whole = 0;
			for (const auto& line : a_sheet.lines) {
				const float length = line.length.back();
				const Vec3  root = a_all.On(line.way.front()), tip = a_all.On(line.way.back());
				const Vec3  end = Normalize(tip - PlaceAt(line, a_all, 0.7f * length));
				whole += length;
				hangs += root.z - tip.z > a_down && end.z < -0.5f && a_head.Off(tip) > a_off ? length : 0;
			}
			return whole > 0 && hangs > 0.5f * whole;
		}

		// -1..1, the same for the same numbers.
		float Unlike(std::uint32_t a_of, std::uint32_t a_which)
		{
			std::uint32_t x = a_of * 0x9E3779B9u ^ a_which * 0x85EBCA6Bu;
			x = (x ^ (x >> 16)) * 0x7FEB352Du;
			x = (x ^ (x >> 15)) * 0x846CA68Bu;
			x ^= x >> 16;
			return static_cast<float>(x) / 2147483648.0f - 1;
		}

		// The same, but alike where places are close: they are apart by about 1 when it changes.
		float Noise(const Vec3& a_at, std::uint32_t a_which)
		{
			const float x = std::floor(a_at.x), y = std::floor(a_at.y), z = std::floor(a_at.z);
			const auto  smooth = [](float t) { return t * t * (3 - 2 * t); };
			const float u = smooth(a_at.x - x), v = smooth(a_at.y - y), w = smooth(a_at.z - z);
			float       out = 0;
			for (int i = 0; i < 8; ++i) {
				const int  dx = i & 1, dy = i >> 1 & 1, dz = i >> 2;
				const auto cell = [](float a_low, int a_more) { return static_cast<std::uint32_t>(static_cast<std::int32_t>(a_low) + a_more); };
				out += (dx ? u : 1 - u) * (dy ? v : 1 - v) * (dz ? w : 1 - w) * Unlike(cell(x, dx) * 73856093u ^ cell(y, dy) * 19349663u ^ cell(z, dz) * 83492791u, a_which);
			}
			return std::clamp(1.6f * out, -1.0f, 1.0f);
		}

		// How wide a lock is, against its length.
		float Width(const Mesh& a_mesh, const Sheet& a_sheet)
		{
			float area = 0, longest = 0;
			for (const auto f : a_sheet.faces) {
				const auto& c = a_mesh.faces[f].corner;
				const Vec3  a = a_mesh.At(c[0]);
				area += 0.5f * Length(Cross(a_mesh.At(c[1]) - a, a_mesh.At(c[2]) - a));
			}
			for (const auto& line : a_sheet.lines) {
				longest = (std::max)(longest, line.length.back());
			}
			return area / (std::max)(longest * longest, 1e-6f);
		}

		// The parts of a texture that moving hair uses.
		class Drawn
		{
		public:
			void Add(const Mesh& a_mesh, const Sheet& a_sheet)
			{
				for (const auto f : a_sheet.faces) {
					const auto& c = a_mesh.faces[f].corner;
					const Vec2  a = a_mesh.uv[c[0]], b = a_mesh.uv[c[1]], d = a_mesh.uv[c[2]];
					const int   left = Cell((std::min)({ a.x, b.x, d.x })), right = Cell((std::max)({ a.x, b.x, d.x }));
					const int   top = Cell((std::min)({ a.y, b.y, d.y })), bottom = Cell((std::max)({ a.y, b.y, d.y }));
					for (int y = top; y <= bottom && bottom - top < kCells && right - left < kCells; ++y) {
						for (int x = left; x <= right; ++x) {
							used_[At(x, y)] = true;
						}
					}
				}
			}
			// As a share of a lock's vertices.
			[[nodiscard]] float Shares(const Mesh& a_mesh, const Sheet& a_sheet) const
			{
				std::size_t count = 0;
				for (const auto v : a_sheet.vertices) {
					count += used_[At(Cell(a_mesh.uv[v].x), Cell(a_mesh.uv[v].y))];
				}
				return static_cast<float>(count) / static_cast<float>(a_sheet.vertices.size());
			}

		private:
			static constexpr int kCells = 64;
			static int           Cell(float a_value) { return static_cast<int>(std::floor(std::clamp(a_value, -100.0f, 100.0f) * kCells)); }
			static std::size_t   At(int a_x, int a_y)
			{
				const auto wrap = [](int a_value) { return static_cast<std::size_t>(((a_value % kCells) + kCells) % kCells); };
				return wrap(a_y) * kCells + wrap(a_x);
			}
			std::array<bool, static_cast<std::size_t>(kCells) * kCells> used_{};
		};

		// Points in space, to find the closest of.
		class Grid
		{
		public:
			explicit Grid(float a_cell) : cell_(a_cell) {}

			void Add(const Vec3& a_point, std::uint32_t a_what) { cells_[Key(Cell(a_point.x), Cell(a_point.y), Cell(a_point.z))].push_back({ a_point, a_what }); }

			// kNone when there is none within a_reach.
			[[nodiscard]] std::uint32_t Closest(const Vec3& a_point, float a_reach) const
			{
				std::uint32_t out = kNone;
				float         least = a_reach;
				const int     x = Cell(a_point.x), y = Cell(a_point.y), z = Cell(a_point.z), rings = static_cast<int>(std::ceil(a_reach / cell_));
				for (int ring = 0; ring <= rings && static_cast<float>(ring - 1) * cell_ < least; ++ring) {
					for (int i = -ring; i <= ring; ++i) {
						for (int j = -ring; j <= ring; ++j) {
							const bool side = std::abs(i) == ring || std::abs(j) == ring;
							for (int k = -ring; k <= ring; k += side || ring == 0 ? 1 : 2 * ring) {
								const auto found = cells_.find(Key(x + i, y + j, z + k));
								if (found == cells_.end()) {
									continue;
								}
								for (const auto& [at, what] : found->second) {
									if (const float far = Length(at - a_point); far < least || (far == least && what < out)) {
										least = far;
										out = what;
									}
								}
							}
						}
					}
				}
				return out;
			}

			// Whether a_is true for any that may be within a_reach, no more than a cell.
			template <class Is>
			[[nodiscard]] bool Any(const Vec3& a_point, float a_reach, Is&& a_is) const
			{
				for (int x = Cell(a_point.x - a_reach); x <= Cell(a_point.x + a_reach); ++x) {
					for (int y = Cell(a_point.y - a_reach); y <= Cell(a_point.y + a_reach); ++y) {
						for (int z = Cell(a_point.z - a_reach); z <= Cell(a_point.z + a_reach); ++z) {
							if (const auto found = cells_.find(Key(x, y, z)); found != cells_.end()) {
								for (const auto& [at, what] : found->second) {
									if (a_is(what)) {
										return true;
									}
								}
							}
						}
					}
				}
				return false;
			}

		private:
			[[nodiscard]] int           Cell(float a_value) const { return static_cast<int>(std::floor(a_value / cell_)); }
			static std::uint64_t        Key(int a_x, int a_y, int a_z)
			{
				const auto part = [](int a_value) { return static_cast<std::uint64_t>(static_cast<std::uint32_t>(a_value + (1 << 20)) & 0x1FFFFF); };
				return part(a_x) << 42 | part(a_y) << 21 | part(a_z);
			}

			float                                                                       cell_;
			std::unordered_map<std::uint64_t, std::vector<std::pair<Vec3, std::uint32_t>>> cells_;
		};

		// Where hair is tied: it comes together there from different sides of the head. Loose hair runs side by side.
		struct Tie
		{
			Vec3  at;
			float apart{ 0 };  // 1: all hair comes from the same side
		};

		std::vector<Tie> FindTies(const std::vector<Line*>& a_lines, const Vertices& a_all, const Head& a_head)
		{
			struct Point
			{
				Vec3          at, from, to;  // from: where it was kTieBefore units earlier, to: where it goes, 0 when it ends there
				std::uint32_t line;
			};
			std::vector<Point> points;
			for (std::uint32_t l = 0; l < a_lines.size(); ++l) {
				const auto& line = *a_lines[l];
				for (float along = line.length.back(); along > kTieBefore; along -= 1) {
					if (const Vec3 at = PlaceAt(line, a_all, along); a_head.Off(at) < kTieOff && a_head.OffSkull(at) < kTieSkull) {
						const float after = line.length.back() - along;
						points.push_back({ at, PlaceAt(line, a_all, along - kTieBefore), after > kTieAfter ? Normalize(PlaceAt(line, a_all, along + kTieAfter) - at) : Vec3{}, l });
					}
				}
			}
			const auto cell = [](float a_value) { return static_cast<int>(std::floor(a_value / kTieReach)); };
			const auto key = [](int a_x, int a_y, int a_z) { return (static_cast<std::uint64_t>(a_x + 4096) << 40) | (static_cast<std::uint64_t>(a_y + 4096) << 20) | static_cast<std::uint64_t>(a_z + 4096); };
			std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> cells;
			for (std::uint32_t i = 0; i < points.size(); ++i) {
				cells[key(cell(points[i].at.x), cell(points[i].at.y), cell(points[i].at.z))].push_back(i);
			}
			// Two locks that end in the same place are not tied: much of the hair is.
			const std::size_t least = (std::max)(std::size_t{ 5 }, a_lines.size() / 12);
			std::vector<Tie>  found;
			std::vector<std::pair<std::uint32_t, std::pair<float, std::uint32_t>>> near;  // line; how far, and which point
			std::vector<std::uint32_t>                                             in;
			for (const auto& center : points) {
				near.clear();
				const int x = cell(center.at.x), y = cell(center.at.y), z = cell(center.at.z);
				for (int i = 0; i < 27; ++i) {
					if (const auto there = cells.find(key(x + i % 3 - 1, y + i / 3 % 3 - 1, z + i / 9 - 1)); there != cells.end()) {
						for (const auto p : there->second) {
							if (const float far = Length(points[p].at - center.at); far < kTieReach) {
								near.push_back({ points[p].line, { far, p } });
							}
						}
					}
				}
				std::ranges::sort(near);
				in.clear();
				for (std::size_t i = 0; i < near.size(); ++i) {
					if (i == 0 || near[i].first != near[i - 1].first) {
						in.push_back(near[i].second.second);
					}
				}
				if (in.size() < least) {
					continue;
				}
				Vec3        way, before, there, to;
				std::size_t goes = 0;
				for (const auto p : in) {
					to += points[p].to;
					goes += Dot(points[p].to, points[p].to) > 0.5f;
					way += Normalize(points[p].from - points[p].at);
					before += points[p].from;
					there += points[p].at;
				}
				const float many = 1 / static_cast<float>(in.size());
				const float apart = Length(way) * many;
				before = before * many;
				there = there * many;
				float wideBefore = 0, wideThere = 0;
				for (const auto p : in) {
					const Vec3 a = points[p].from - before, b = points[p].at - there;
					wideBefore += Dot(a, a);
					wideThere += Dot(b, b);
				}
				// It ends there, or leaves as a tail does. Locks that only cross each other go on where they went.
				const bool ends = 3 * goes <= in.size();
				const bool tail = in.size() >= 8 && a_head.Off(there) > 1 && Length(to) > 0.9f * static_cast<float>(goes);
				if (apart < kTieApart && wideBefore > 4.5f * wideThere && (ends || tail)) {
					found.push_back({ there, apart });
				}
			}
			std::ranges::stable_sort(found, {}, &Tie::apart);
			std::vector<Tie> ties;
			for (const auto& tie : found) {
				if (std::ranges::all_of(ties, [&](const Tie& a_other) { return Length(a_other.at - tie.at) > 2 * kTieReach; })) {
					ties.push_back(tie);
				}
			}
			return ties;
		}

		// The middle of a small thing that goes around hair. False if it is no such thing.
		bool Band(const Mesh& a_mesh, const Sheet& a_sheet, const std::vector<Line*>& a_lines, const Vertices& a_all, Vec3& a_center)
		{
			Vec3 low{ kInfinity, kInfinity, kInfinity }, high = -low;
			for (const auto v : a_sheet.vertices) {
				const Vec3 p = a_mesh.At(v);
				low = { (std::min)(low.x, p.x), (std::min)(low.y, p.y), (std::min)(low.z, p.z) };
				high = { (std::max)(high.x, p.x), (std::max)(high.y, p.y), (std::max)(high.z, p.z) };
			}
			a_center = (low + high) * 0.5f;
			const Vec3  size = high - low;
			const float reach = 0.5f * (std::max)({ size.x, size.y, size.z });
			if (2 * reach > kBand || a_sheet.vertices.size() < 6) {
				return false;
			}
			std::vector<float> around;
			for (const auto* line : a_lines) {
				float least = reach, at = -1;
				for (float along = line->length.back(); along > 0; along -= 0.5f) {
					if (const float far = Length(PlaceAt(*line, a_all, along) - a_center); far < least) {
						least = far;
						at = along;
					}
				}
				if (at < 0 || std::ranges::any_of(a_sheet.lines, [&](const Line& a_own) { return &a_own == line; })) {
					continue;
				}
				const Vec3 in = PlaceAt(*line, a_all, at);
				const Vec3 way = Normalize(PlaceAt(*line, a_all, (std::min)(at + 1, line->length.back())) - PlaceAt(*line, a_all, (std::max)(at - 1, 0.0f)));
				const Vec3 side = Normalize(Cross(way, std::abs(way.z) < 0.9f ? Vec3{ 0, 0, 1 } : Vec3{ 1, 0, 0 })), up = Cross(way, side);
				around.clear();
				for (const auto v : a_sheet.vertices) {
					const Vec3 to = a_mesh.At(v) - in;
					around.push_back(std::atan2(Dot(to, up), Dot(to, side)));
				}
				std::ranges::sort(around);
				float open = around.front() + 6.2832f - around.back();
				for (std::size_t i = 1; i < around.size(); ++i) {
					open = (std::max)(open, around[i] - around[i - 1]);
				}
				if (open < 2.1f) {
					return true;
				}
			}
			return false;
		}

		bool Tied(const std::vector<Tie>& a_ties, const Vec3& a_at)
		{
			return std::ranges::any_of(a_ties, [&](const Tie& a_tie) { return Length(a_tie.at - a_at) < kTieReach; });
		}

		// Finds which strand another one grows out of.
		class Hosts
		{
		public:
			struct Found
			{
				Line* line{ nullptr };
				float at{ 0 };           // units along it
				float far{ kInfinity };  // to there. Better a bit farther than one that goes another way: that counts, too
			};

			explicit Hosts(const Vertices& a_all) : all_(a_all) {}

			void Add(Line* a_line) { lines_.push_back({ a_line, Even(*a_line, all_, kPoints) }); }

			// a_above: units it has to come from higher up.
			[[nodiscard]] Found For(const Line& a_line, float a_above, std::size_t a_from = 0) const
			{
				const Vec3 begin = all_.On(a_line.way.front());
				const Vec3 way = Normalize(PlaceAt(a_line, all_, (std::min)(2.0f, a_line.length.back())) - begin);
				Found      out;
				for (std::size_t l = a_from; l < lines_.size(); ++l) {
					const auto& [line, points] = lines_[l];
					if (points.front().z < begin.z + a_above) {
						continue;
					}
					for (std::size_t i = 0; i + 1 < points.size(); ++i) {
						if (const float far = Length(points[i] - begin); far < out.far) {
							if (const float all = far + 1.5f * (1 - Dot(way, Normalize(points[i + 1] - points[i]))); all < out.far) {
								out = { line, line->length.back() * static_cast<float>(i) / static_cast<float>(kPoints - 1), all };
							}
						}
					}
				}
				return out;
			}
			[[nodiscard]] std::size_t Count() const { return lines_.size(); }

		private:
			static constexpr std::size_t kPoints = 32;
			struct Host
			{
				Line*             line;
				std::vector<Vec3> points;
			};
			const Vertices&   all_;
			std::vector<Host> lines_;
		};

		// Puts the way along another strand in front of one. It leaves that a bit above, not square to it.
		void Grow(Line& a_line, const Hosts::Found& a_from, const Vertices& a_all)
		{
			const auto& host = *a_from.line;
			const float gap = Length(PlaceAt(host, a_all, a_from.at) - a_all.On(a_line.way.front()));
			std::size_t last = 0;
			while (last + 1 < host.way.size() && host.length[last + 1] <= a_from.at - gap) {
				++last;
			}
			a_line.way.insert(a_line.way.begin(), host.way.begin(), host.way.begin() + static_cast<std::ptrdiff_t>(last + 1));
			a_line.own = last + 1;
			a_line.length.assign(a_line.way.size(), 0.0f);
			for (std::size_t i = 1; i < a_line.way.size(); ++i) {
				a_line.length[i] = a_line.length[i - 1] + Length(a_all.On(a_line.way[i]) - a_all.On(a_line.way[i - 1]));
			}
			if (!a_from.line->on && gap < kGoesOn && a_from.at > host.length.back() - kGoesOn) {
				a_from.line->on = &a_line;
			}
		}

		// Hair in layers has locks that begin in the air, on others: they grow out of the closest strand that comes from the head. So do
		// those that begin on the head beneath others, or the two would come apart when they swing. What hangs out of a tie begins
		// there: the hair before it does not move.
		std::uint32_t Root(std::vector<Line*>& a_lines, const Vertices& a_all, const Head& a_head, const std::vector<Tie>& a_ties)
		{
			std::uint32_t joined = 0;
			Hosts         hosts(a_all);

			std::vector<Line*>                                                         open;
			std::map<std::pair<std::uint32_t, int>, std::vector<Line*>>                layers;  // a lock may have more than one
			std::vector<std::pair<float, const std::vector<Line*>*>>                   order;
			for (auto* line : a_lines) {
				const Vec3 begin = a_all.On(line->way.front());
				if (Tied(a_ties, begin)) {
					hosts.Add(line);
				} else if (a_head.Off(begin) < kOnHead) {
					layers[{ line->lock, static_cast<int>(std::floor(begin.z / 2)) }].push_back(line);
				} else {
					open.push_back(line);
				}
			}
			for (const auto& [which, lines] : layers) {
				float height = 0;
				for (const auto* line : lines) {
					height += a_all.On(line->way.front()).z / static_cast<float>(lines.size());
				}
				order.emplace_back(height, &lines);
			}
			std::ranges::stable_sort(order, std::greater{}, [](const auto& a_layer) { return a_layer.first; });
			std::vector<Hosts::Found> found;
			for (const auto& [height, lines] : order) {
				found.clear();
				std::size_t beneath = 0;
				for (const auto* line : *lines) {
					const bool behind = a_all.On(line->way.front()).y < kBehind;
					found.push_back(behind ? hosts.For(*line, kAbove) : Hosts::Found{});
					beneath += found.back().far < kBeneath;
				}
				if (2 * beneath > lines->size()) {
					for (std::size_t i = 0; i < lines->size(); ++i) {
						if (found[i].far < 2 * kBeneath) {
							(*lines)[i]->rooted = std::make_shared<Line>(*(*lines)[i]);
							Grow(*(*lines)[i], found[i], a_all);
							++joined;
						}
					}
				}
				for (auto* line : *lines) {
					hosts.Add(line);
				}
			}

			// The rest always from the closest.
			std::vector<Hosts::Found> best(open.size());
			for (std::size_t i = 0; i < open.size(); ++i) {
				best[i] = hosts.For(*open[i], -kInfinity);
			}
			while (!open.empty()) {
				const auto next = static_cast<std::size_t>(std::ranges::min_element(best, {}, &Hosts::Found::far) - best.begin());
				if (best[next].far > kReaches) {
					break;  // nothing near them: the head holds them where they begin
				}
				auto* line = open[next];
				Grow(*line, best[next], a_all);
				++joined;
				open.erase(open.begin() + static_cast<std::ptrdiff_t>(next));
				best.erase(best.begin() + static_cast<std::ptrdiff_t>(next));
				hosts.Add(line);
				for (std::size_t i = 0; i < open.size(); ++i) {
					if (const auto closer = hosts.For(*open[i], -kInfinity, hosts.Count() - 1); closer.far < best[i].far) {
						best[i] = closer;
					}
				}
			}
			return joined;
		}

		// What does not move and lies over hair: a headband, a hat, a layer of hair that is held.
		class Covers
		{
		public:
			void Add(const Vec3& a, const Vec3& b, const Vec3& c)
			{
				const auto many = static_cast<int>(std::ceil((std::max)({ Length(b - a), Length(c - b), Length(a - c) }) / 0.6f));
				for (int i = 0; i <= many && many < 64; ++i) {
					for (int j = 0; i + j <= many; ++j) {
						const float u = static_cast<float>(i) / static_cast<float>((std::max)(many, 1)), v = static_cast<float>(j) / static_cast<float>((std::max)(many, 1));
						points_.push_back(a + (b - a) * u + (c - a) * v);
						grid_.Add(points_.back(), static_cast<std::uint32_t>(points_.size() - 1));
					}
				}
			}
			[[nodiscard]] bool Over(const Vec3& a_point, const Vec3& a_out) const
			{
				return grid_.Any(a_point, kOver, [&](std::uint32_t a_which) {
					const Vec3  to = points_[a_which] - a_point;
					const float far = Length(to);
					return far < kOver && Dot(to, a_out) > 0.05f + 0.4f * far;
				});
			}

		private:
			static constexpr float kOver = 1.2f;  // units
			std::vector<Vec3>      points_;
			Grid                   grid_{ 1.2f };
		};

		// How much of a strand is held by the head, as a share of its length: what lies on it, until it begins to hang down, and goes on
		// doing so; and what is beneath things that do not move.
		float Lies(const std::vector<Vec3>& a_fine, const Head& a_head, const std::vector<Tie>& a_ties, const Covers& a_covers)
		{
			float whole = 0;
			for (std::size_t i = 1; i < a_fine.size(); ++i) {
				whole += Length(a_fine[i] - a_fine[i - 1]);
			}
			const auto  last = static_cast<int>(a_fine.size()) - 1;
			const float each = (std::max)(whole / static_cast<float>(last), 1e-3f);
			const int   many = static_cast<int>(std::ceil(kFor / each));
			int         until = 0;
			for (int i = 0; i <= last; ++i) {
				const int  from = std::clamp(i, 2, last - 2);
				const Vec3 way = Normalize(a_fine[from + 2] - a_fine[from - 2]);
				if (way.z > -kSteep && a_head.Off(a_fine[i]) < kLyingOff && a_head.Scalp(a_fine[i])) {
					if (i - until > many) {
						break;
					}
					until = i;
				}
			}
			for (int i = last; i > until; --i) {
				if (a_covers.Over(a_fine[static_cast<std::size_t>(i)], a_head.Out(a_fine[static_cast<std::size_t>(i)]))) {
					until = i;
				}
			}
			// A tie holds what goes into it, all the way there. What begins at one hangs out of it. Some locks end shortly before it.
			const Vec3& tip = a_fine.back();
			const Vec3  heading = Normalize(tip - a_fine[static_cast<std::size_t>(last) * 3 / 4]);
			if (whole > kTieBefore && std::ranges::any_of(a_ties, [&](const Tie& a_tie) { return Length(a_tie.at - tip) < kTieBefore && Dot(Normalize(a_tie.at - tip), heading) > 0.6f; })) {
				return 1;
			}
			for (int i = last; i > until && static_cast<float>(i) * each > 3; --i) {
				if (Tied(a_ties, a_fine[i])) {
					until = static_cast<float>(last - i) * each < kFor ? last : i;
				}
			}
			return static_cast<float>(until) / static_cast<float>(last);
		}

		struct Guide  // of the analyzer's, from the head on
		{
			std::vector<Vec3>  nodes;
			std::vector<float> length;
			std::uint32_t      strand{ kNone };
		};

		Guide GuideFor(const Analysis::AnalyzedHairAsset& a_asset, std::size_t a_chain)
		{
			std::vector<std::pair<std::size_t, std::size_t>> way{ { a_chain, a_asset.chains[a_chain].restNodes.size() } };
			while (way.size() <= a_asset.chains.size()) {
				const auto& at = a_asset.chains[way.back().first];
				if (at.parentChain < 0 || static_cast<std::size_t>(at.parentChain) >= a_asset.chains.size()) {
					break;
				}
				const auto parent = static_cast<std::size_t>(at.parentChain);
				way.emplace_back(parent, (std::min)(static_cast<std::size_t>(at.parentNodeIndex) + 1, a_asset.chains[parent].restNodes.size()));
			}
			Guide out;
			for (auto it = way.rbegin(); it != way.rend(); ++it) {
				for (std::size_t j = 0; j < it->second; ++j) {
					const Vec3 node = V(a_asset.chains[it->first].restNodes[j]);
					if (!out.nodes.empty()) {
						const float far = Length(node - out.nodes.back());
						if (far < 1e-3f) {
							continue;
						}
						out.length.push_back(out.length.back() + far);
					} else {
						out.length.push_back(0);
					}
					out.nodes.push_back(node);
				}
			}
			return out;
		}

		// Units from the root to the place on a guide that is the closest.
		float ClosestOn(const Guide& a_guide, const Vec3& a_point)
		{
			float least = kInfinity, out = 0;
			for (std::size_t i = 1; i < a_guide.nodes.size(); ++i) {
				const Vec3  way = a_guide.nodes[i] - a_guide.nodes[i - 1];
				const float share = std::clamp(Dot(a_point - a_guide.nodes[i - 1], way) / (std::max)(Dot(way, way), 1e-9f), 0.0f, 1.0f);
				if (const float far = Length(a_guide.nodes[i - 1] + way * share - a_point); far < least) {
					least = far;
					out = std::lerp(a_guide.length[i - 1], a_guide.length[i], share);
				}
			}
			return out;
		}

		Vec3 PlaceAt(const Guide& a_guide, float a_length)
		{
			const auto  next = std::clamp<std::ptrdiff_t>(std::ranges::lower_bound(a_guide.length, a_length) - a_guide.length.begin(), 1, static_cast<std::ptrdiff_t>(a_guide.nodes.size()) - 1);
			const float from = a_guide.length[next - 1];
			return Lerp(a_guide.nodes[next - 1], a_guide.nodes[next], std::clamp((a_length - from) / (std::max)(a_guide.length[next] - from, 1e-9f), 0.0f, 1.0f));
		}

		using Holds = std::array<TracedHair::Hold, TracedHair::kEach>;

		// Keeps the strongest ones, together 1. False if there are none.
		bool Settle(std::vector<TracedHair::Hold>& a_from, Holds& a_out)
		{
			// Each strand once.
			std::ranges::sort(a_from, [](const auto& a, const auto& b) { return a.strand < b.strand; });
			std::vector<TracedHair::Hold> each;
			for (const auto& hold : a_from) {
				if (hold.weight <= 0) {
					continue;
				}
				if (!each.empty() && each.back().strand == hold.strand) {
					auto&       last = each.back();
					const float sum = last.weight + hold.weight;
					last.at = (last.at * last.weight + hold.at * hold.weight) / sum;
					last.weight = sum;
				} else {
					each.push_back(hold);
				}
			}
			std::ranges::stable_sort(each, std::greater{}, &TracedHair::Hold::weight);
			// What is left out must not matter: it comes and goes from one vertex to the next.
			const float least = each.size() > a_out.size() ? each[a_out.size()].weight : 0.0f;
			float       sum = 0;
			a_out = {};
			for (std::size_t i = 0; i < (std::min)(each.size(), a_out.size()); ++i) {
				a_out[i] = each[i];
				a_out[i].weight = i == 0 ? each[i].weight : each[i].weight - least;
				sum += a_out[i].weight;
			}
			if (sum <= 0) {
				return false;
			}
			for (auto& hold : a_out) {
				hold.weight /= sum;
			}
			return true;
		}

		StrandKind KindOf(const Analysis::GuideChain& a_chain)
		{
			return a_chain.isBangs ? StrandKind::kBangs : a_chain.isRope ? StrandKind::kRope : a_chain.isShortShapeHold ? StrandKind::kShort : StrandKind::kLong;
		}
	}

	Vec3 Along(const Vec3* a_strand, std::uint32_t a_points, float a_at)
	{
		const float at = std::clamp(a_at, 0.0f, static_cast<float>(a_points - 1));
		const auto  i = (std::min)(static_cast<std::uint32_t>(at), a_points - 2);
		return Lerp(a_strand[i], a_strand[i + 1], at - static_cast<float>(i));
	}

	StrandKind TracedHair::KindOf(std::uint32_t a_strand) const
	{
		std::size_t kind = 0;
		for (std::uint32_t before = strands[0]; kind + 1 < kStrandKinds && a_strand >= before; before += strands[kind]) {
			++kind;
		}
		return static_cast<StrandKind>(kind);
	}

	std::vector<Vec3> TracedHair::Points(std::span<const std::span<const Math::Vec3>> a_meshes) const
	{
		std::vector<Vec3> all;
		for (const auto& mesh : a_meshes) {
			for (const auto& p : mesh) {
				all.push_back(V(p));
			}
		}
		std::vector<Vec3> out(spots.size());
		for (std::size_t i = 0; i < spots.size(); ++i) {
			Vec3 at = spots[i].offset;
			for (std::size_t k = 0; k < 4; ++k) {
				if (spots[i].share[k] != 0) {
					at += all[spots[i].vertex[k]] * spots[i].share[k];
				}
			}
			out[i] = at;
		}
		// Without the corners of a mesh made of few triangles. The ends stay where they are.
		for (std::size_t strand = 0; strand < out.size(); strand += pointsPerStrand) {
			for (int round = 0; round < kRounded; ++round) {
				Vec3 before = out[strand];
				for (std::size_t i = strand + 1; i + 1 < strand + pointsPerStrand; ++i) {
					const Vec3 here = out[i];
					out[i] = (before + here * 2 + out[i + 1]) * 0.25f;
					before = here;
				}
			}
		}
		return out;
	}

	TracedHair TraceStrands(std::span<const TraceMesh> a_meshes, const TraceHead& a_head, const TraceOptions& a_options)
	{
		const Head head(a_head);
		TracedHair out;
		out.moved.resize(a_meshes.size());

		Vertices all;
		for (const auto& mesh : a_meshes) {
			all.first.push_back(static_cast<std::uint32_t>(all.at.size()));
			for (std::size_t v = 0; v < mesh.positions.size(); ++v) {
				all.at.push_back(V(mesh.positions[v]));
				all.pin.push_back(mesh.asset && v < mesh.asset->bindings.size() && mesh.asset->bindings[v].influenceCount ? mesh.asset->bindings[v].pinWeight : 1.0f);
			}
		}
		all.given = all.pin;
		out.firstVertex = all.first;

		const auto chainOf = [&](std::size_t a_mesh, std::uint32_t a_vertex) -> const Analysis::GuideChain* {
			const auto& asset = *a_meshes[a_mesh].asset;
			const auto  chain = asset.bindings[a_vertex].chainIdx[0];
			return chain < asset.chains.size() ? &asset.chains[chain] : nullptr;
		};
		const auto follows = [&](std::size_t a_mesh) { return a_meshes[a_mesh].asset && a_meshes[a_mesh].asset->regime == Analysis::HairRegime::kCompanionInherited; };

		// The locks of every mesh that has its own hair.
		std::vector<std::unique_ptr<Mesh>> meshes(a_meshes.size());
		std::array<float, 2>               favor{ 1.0f, 1.25f };
		for (std::size_t m = 0; m < a_meshes.size(); ++m) {
			if (!a_meshes[m].asset || follows(m) || a_meshes[m].uv.size() != a_meshes[m].positions.size() || a_meshes[m].asset->chains.empty() || a_meshes[m].asset->regime == Analysis::HairRegime::kRigidSkip) {
				continue;
			}
			meshes[m] = std::make_unique<Mesh>(a_meshes[m], all, all.first[m]);
			for (auto& sheet : meshes[m]->sheets) {
				std::unordered_map<std::uint32_t, std::size_t> ropes;
				for (const auto v : sheet.vertices) {
					if (const auto index = meshes[m]->vertex[v] - all.first[m]; meshes[m]->Pin(v) < kStays) {
						if (const auto* chain = chainOf(m, index); chain && chain->isRope) {
							++ropes[a_meshes[m].asset->bindings[index].chainIdx[0]];
						}
					}
				}
				for (const auto& [chain, count] : ropes) {
					if (2 * count > sheet.moving) {
						sheet.rope = chain;
					}
				}
			}
		}
		// What most of a hair does, the locks that could be either way do, too.
		for (int round = 0; round < 2; ++round) {
			std::array<float, 2> much{};
			for (auto& mesh : meshes) {
				for (std::size_t s = 0; mesh && s < mesh->sheets.size(); ++s) {
					if (auto& sheet = mesh->sheets[s]; sheet.moving) {
						FindAxis(*mesh, sheet, all, head, favor);
						much[sheet.axis] += static_cast<float>(sheet.vertices.size());
					}
				}
			}
			favor = much[0] > 2 * much[1] ? std::array{ 1.5f, 1.0f } : much[1] > 2 * much[0] ? std::array{ 1.0f, 1.5f } : favor;
		}

		// The analyzer has some locks stay with the head that hang from it. The texture tells them from the other things there: they use
		// the same parts of it as the rest of the hair, or are as thin as only a lock or a braid is.
		for (std::size_t m = 0; m < meshes.size(); ++m) {
			auto* mesh = meshes[m].get();
			if (!mesh || std::ranges::none_of(mesh->sheets, &Sheet::moving)) {
				continue;
			}
			Drawn drawn;
			for (const auto& sheet : mesh->sheets) {
				if (sheet.moving) {
					drawn.Add(*mesh, sheet);
				}
			}
			for (auto& sheet : mesh->sheets) {
				sheet.hair = sheet.moving && sheet.rope == kNone;
				if (!sheet.moving && sheet.vertices.size() >= 6) {
					FindAxis(*mesh, sheet, all, head, favor);
					Comb(*mesh, sheet, true).Go(kLoosely);
					Turn(sheet, all, head);
					sheet.width = Width(*mesh, sheet);
					const bool thin = sheet.width < kThin;
					// A wide one that lies on the head is the scalp, which must not come off it.
					sheet.hair = (thin || drawn.Shares(*mesh, sheet) > 0.5f) && Hangs(sheet, all, head, kHangs, thin ? -kInfinity : 0.5f);
					sheet.goesOn = !sheet.hair && sheet.width < 0.8f && Hangs(sheet, all, head, 2, 0.5f) && std::ranges::none_of(sheet.vertices, [&](std::uint32_t v) { return head.Off(mesh->At(v)) < 0.8f; });
					out.freed += sheet.hair;
					sheet.lines.clear();
				}
			}
			// Pieces of a braid, off the head, that go on from others.
			for (bool more = true; std::exchange(more, false);) {
				Grid grid(1);
				for (const auto& sheet : mesh->sheets) {
					for (std::size_t i = 0; sheet.hair && i < sheet.vertices.size(); ++i) {
						grid.Add(mesh->At(sheet.vertices[i]), sheet.vertices[i]);
					}
				}
				for (auto& sheet : mesh->sheets) {
					if (sheet.goesOn && !sheet.hair && std::ranges::any_of(sheet.vertices, [&](std::uint32_t v) { return grid.Closest(mesh->At(v), 1) != kNone; })) {
						sheet.hair = more = true;
						++out.freed;
					}
				}
			}
			for (std::uint32_t v = 0; v < mesh->weldedOf.size(); ++v) {
				if (mesh->sheets[mesh->sheetOf[mesh->weldedOf[v]]].hair) {
					all.pin[all.first[m] + v] = 0;
				}
			}
		}

		// As close to each other as there is room for that many.
		std::vector<Comb> combs;
		for (auto& mesh : meshes) {
			for (std::size_t s = 0; mesh && s < mesh->sheets.size(); ++s) {
				if (auto& sheet = mesh->sheets[s]; sheet.hair) {
					combs.emplace_back(*mesh, sheet);
				}
			}
		}
		std::vector<float> gaps;
		for (out.apart = (std::max)(kLoosely, a_options.apart);; out.apart = (std::max)(0.6f * out.apart, a_options.apart)) {
			InParallel(static_cast<std::uint32_t>(combs.size()), [&](Pieces& a_pieces) {
				for (std::uint32_t i, end; a_pieces.Take(i, end);) {
					combs[i].Go(out.apart, std::size_t{ a_options.most } + 1);
				}
			}, 1);
			gaps.clear();
			for (const auto& comb : combs) {
				gaps.insert(gaps.end(), comb.Gaps().begin(), comb.Gaps().end());
			}
			if (gaps.size() > a_options.most || out.apart <= a_options.apart) {
				break;
			}
		}
		if (gaps.size() > a_options.most) {
			const auto first = gaps.begin() + a_options.most;  // of those that are too many
			std::ranges::nth_element(gaps, first, std::greater{});
			const float cut = (std::min)(*first, (std::numeric_limits<float>::max)());  // every lock keeps its first
			out.apart = *first < kInfinity ? (std::max)(out.apart, cut) : kLoosely;
			for (auto& comb : combs) {
				comb.Keep(cut);
			}
		}
		std::vector<Line*> lines;
		for (auto& mesh : meshes) {
			for (std::size_t s = 0; mesh && s < mesh->sheets.size(); ++s) {
				if (mesh->sheets[s].hair) {
					for (auto& line : mesh->sheets[s].lines) {
						lines.push_back(&line);
					}
				}
			}
		}
		const auto kindsOf = [&](std::size_t m, const Sheet& a_sheet, std::array<std::size_t, kStrandKinds>& a_out) {
			for (const auto v : a_sheet.vertices) {
				const auto at = meshes[m]->vertex[v];
				if (const auto* chain = all.given[at] < kStays ? chainOf(m, at - all.first[m]) : nullptr) {
					++a_out[static_cast<std::size_t>(KindOf(*chain))];
				}
			}
		};
		std::array<std::size_t, kStrandKinds> most{};
		for (std::size_t m = 0; m < meshes.size(); ++m) {
			for (std::size_t s = 0; meshes[m] && s < meshes[m]->sheets.size(); ++s) {
				kindsOf(m, meshes[m]->sheets[s], most);
			}
		}
		const auto usual = most[static_cast<std::size_t>(StrandKind::kShort)] > most[static_cast<std::size_t>(StrandKind::kLong)] ? StrandKind::kShort : StrandKind::kLong;
		for (std::size_t m = 0; m < meshes.size(); ++m) {
			for (std::size_t s = 0; meshes[m] && s < meshes[m]->sheets.size(); ++s) {
				auto& sheet = meshes[m]->sheets[s];
				Turn(sheet, all, head);
				if (sheet.lines.empty()) {
					continue;
				}
				++out.locks;
				std::array<std::size_t, kStrandKinds> kinds{};
				kindsOf(m, sheet, kinds);
				kinds[static_cast<std::size_t>(StrandKind::kRope)] = kinds[static_cast<std::size_t>(StrandKind::kBangs)] = 0;
				const auto top = std::ranges::max_element(kinds);
				auto       kind = *top ? static_cast<StrandKind>(top - kinds.begin()) : usual;
				auto       few = sheet.lines | std::views::filter(&Line::first);
				const auto many = static_cast<std::size_t>(std::ranges::distance(few));
				auto       lengths = few | std::views::transform([](const Line& a_line) { return a_line.length.back(); }) | std::ranges::to<std::vector>();
				const auto median = lengths.begin() + static_cast<std::ptrdiff_t>(lengths.size() / 2);
				std::ranges::nth_element(lengths, median);
				if (*median <= kStub) {
					kind = StrandKind::kStub;
				}
				const auto front = std::ranges::count_if(few, [&](const Line& a_line) {
					const Vec3 root = all.On(a_line.way.front()), tip = all.On(a_line.way.back());
					return root.y > kFront && root.z > kBrow && tip.y > kFront && tip.z > kChin && tip.z < root.z - 2;
				});
				if (2 * static_cast<std::size_t>(front) > many) {
					kind = StrandKind::kBangs;
				}
				const auto stand = std::ranges::count_if(few, [&](const Line& a_line) {
					const Vec3 root = all.On(a_line.way.front()), tip = all.On(a_line.way.back());
					return head.Off(tip) > kStands && tip.z > root.z - 2.5f && tip.z > 2;
				});
				if (2 * static_cast<std::size_t>(stand) > many) {
					kind = StrandKind::kCrest;
				}
				for (auto& line : sheet.lines) {
					line.kind = kind;
					line.lock = out.locks;
				}
			}
		}
		// More locks than strands: the smallest go with those beside them.
		if (lines.size() > a_options.most) {
			std::ranges::stable_sort(lines, std::greater{}, [](const Line* a_line) { return a_line->length.back(); });
			const std::vector<Line*> dropped(lines.begin() + a_options.most, lines.end());
			lines.resize(a_options.most);
			for (auto& mesh : meshes) {
				for (std::size_t s = 0; mesh && s < mesh->sheets.size(); ++s) {
					std::erase_if(mesh->sheets[s].lines, [&](const Line& a_line) { return std::ranges::find(dropped, &a_line) != dropped.end(); });
				}
			}
			lines.clear();
			for (auto& mesh : meshes) {
				for (std::size_t s = 0; mesh && s < mesh->sheets.size(); ++s) {
					for (auto& line : mesh->sheets[s].lines) {
						lines.push_back(&line);
					}
				}
			}
		}
		// What goes around tied hair is what ties it. It stays with the head, and so does the hair up to there.
		std::vector<Line*> few;
		std::ranges::copy_if(lines, std::back_inserter(few), &Line::first);
		auto ties = FindTies(few, all, head);
		for (std::size_t m = 0; m < meshes.size(); ++m) {
			for (std::size_t s = 0; meshes[m] && s < meshes[m]->sheets.size(); ++s) {
				auto& sheet = meshes[m]->sheets[s];
				Vec3  center;
				if (sheet.rope != kNone || !Band(*meshes[m], sheet, few, all, center) || head.OffSkull(center) > kTieSkull) {
					continue;
				}
				const auto tie = std::ranges::find_if(ties, [&](const Tie& a_tie) { return Length(a_tie.at - center) < 2 * kTieReach; });
				if (tie == ties.end() && sheet.moving) {
					continue;  // around a lock that swings
				}
				if (tie == ties.end()) {
					ties.push_back({ center, 0 });
				} else {
					tie->at = center;
				}
				const auto own = [&](const Line* a_line) { return std::ranges::any_of(sheet.lines, [&](const Line& a_own) { return &a_own == a_line; }); };
				std::erase_if(lines, own);
				std::erase_if(few, own);
				sheet.lines.clear();
				sheet.hair = false;
				sheet.moving = 0;
				sheet.band = true;
				for (std::uint32_t v = 0; v < meshes[m]->weldedOf.size(); ++v) {
					if (meshes[m]->sheetOf[meshes[m]->weldedOf[v]] == s) {
						all.pin[all.first[m] + v] = 1;
					}
				}
			}
		}
		std::ranges::transform(ties, std::back_inserter(out.ties), &Tie::at);
		out.joined = Root(lines, all, head, ties);
		for (auto* line : lines) {
			if (line->own && line->kind == StrandKind::kStub && line->length.back() > kStub) {
				line->kind = usual;
			}
		}

		// Guides for what has no strands of its own: braids, and meshes whose texture says nothing.
		std::vector<std::unordered_map<std::uint32_t, Guide>> guides(a_meshes.size());
		const auto                                            guide = [&](std::size_t a_mesh, std::uint32_t a_chain) -> Guide& {
			const auto [found, fresh] = guides[a_mesh].try_emplace(a_chain);
			if (fresh) {
				found->second = GuideFor(*a_meshes[a_mesh].asset, a_chain);
			}
			return found->second;
		};
		struct Lone  // vertices of a mesh that hang on guides
		{
			std::size_t   mesh;
			std::uint32_t vertex;
		};
		std::vector<Lone> lone;
		for (std::size_t m = 0; m < a_meshes.size(); ++m) {
			if (!a_meshes[m].asset || follows(m) || a_meshes[m].asset->chains.empty()) {
				continue;
			}
			if (!meshes[m]) {
				for (std::uint32_t v = 0; v < a_meshes[m].positions.size(); ++v) {
					if (all.pin[all.first[m] + v] < kStays) {
						lone.push_back({ m, v });
					}
				}
				continue;
			}
			std::vector<bool> onRope(meshes[m]->vertex.size());
			for (const auto& sheet : meshes[m]->sheets) {
				for (std::size_t i = 0; sheet.rope != kNone && i < sheet.vertices.size(); ++i) {
					onRope[sheet.vertices[i]] = true;
				}
			}
			for (std::uint32_t v = 0; v < a_meshes[m].positions.size(); ++v) {
				if (onRope[meshes[m]->weldedOf[v]] && all.pin[all.first[m] + v] < kStays) {
					lone.push_back({ m, v });
				}
			}
		}
		if (lines.empty() && lone.empty()) {
			return out;
		}

		// How long the hair is decides how fine its strands are.
		std::vector<float> longest;
		for (const auto* line : few) {
			longest.push_back(line->length.back());
		}
		for (const auto& [m, v] : lone) {
			const auto& binding = a_meshes[m].asset->bindings[v];
			for (std::size_t k = 0; k < binding.influenceCount; ++k) {
				if (binding.chainIdx[k] < a_meshes[m].asset->chains.size() && binding.weight[k] > 1e-3f) {
					(void)guide(m, binding.chainIdx[k]);
				}
			}
		}
		if (few.empty()) {
			for (const auto& of : guides) {
				for (const auto& [chain, one] : of) {
					longest.push_back(one.length.back());
				}
			}
		}
		std::ranges::nth_element(longest, longest.begin() + static_cast<std::ptrdiff_t>(longest.size() / 2));
		out.pointsPerStrand = longest[longest.size() / 2] > kLongHair ? 32 : 16;
		const auto  points = out.pointsPerStrand;
		const float last = static_cast<float>(points - 1);

		// Strands of a kind go together.
		struct Source
		{
			Line*         line{ nullptr };
			Guide*        guide{ nullptr };
			std::size_t   mesh{ 0 };
			std::uint32_t chain{ 0 };
			StrandKind    kind{ StrandKind::kLong };
		};
		std::vector<Source> sources;
		for (auto* line : lines) {
			if (!line->on) {
				sources.push_back({ .line = line, .kind = line->kind });
			}
			if (line->rooted) {
				line->rooted->kind = line->kind;
				sources.push_back({ .line = line->rooted.get(), .kind = line->kind });
			}
		}
		for (std::size_t m = 0; m < guides.size(); ++m) {
			std::vector<std::uint32_t> chains;
			for (const auto& [chain, one] : guides[m]) {
				if (one.nodes.size() > 1) {
					chains.push_back(chain);
				}
			}
			std::ranges::sort(chains);
			for (const auto chain : chains) {
				sources.push_back({ .guide = &guides[m][chain], .mesh = m, .chain = chain, .kind = KindOf(a_meshes[m].asset->chains[chain]) });
			}
		}
		std::ranges::stable_sort(sources, {}, &Source::kind);

		std::vector<std::vector<Vec3>> fine;
		for (std::uint32_t s = 0; s < sources.size(); ++s) {
			auto& source = sources[s];
			++out.strands[static_cast<std::size_t>(source.kind)];
			fine.emplace_back(kFine);
			if (source.line) {
				source.line->strand = s;
				fine.back() = Even(*source.line, all, kFine);
				for (std::uint32_t i = 0; i < points; ++i) {
					std::size_t      after;
					float            share;
					const Crossing   from = CrossingAt(*source.line, source.line->length.back() * static_cast<float>(i) / last, after, share);
					const Crossing&  to = source.line->way[after + 1];
					TracedHair::Spot spot;
					spot.vertex = { from.a, from.b, to.a, to.b };
					spot.share = { (1 - share) * (1 - from.share), (1 - share) * from.share, share * (1 - to.share), share * to.share };
					out.spots.push_back(spot);
				}
			} else {
				source.guide->strand = s;
				for (std::size_t i = 0; i < kFine; ++i) {
					fine.back()[i] = PlaceAt(*source.guide, source.guide->length.back() * static_cast<float>(i) / static_cast<float>(kFine - 1));
				}
				// It goes along with the closest vertices of its own.
				std::vector<std::uint32_t> own;
				for (const auto& [m, v] : lone) {
					if (m == source.mesh && a_meshes[m].asset->bindings[v].chainIdx[0] == source.chain) {
						own.push_back(all.first[m] + v);
					}
				}
				for (std::uint32_t i = 0; i < points; ++i) {
					const Vec3       at = PlaceAt(*source.guide, source.guide->length.back() * static_cast<float>(i) / last);
					TracedHair::Spot spot;
					spot.offset = at;
					const auto many = (std::min)(own.size(), std::size_t{ 4 });
					std::ranges::partial_sort(own, own.begin() + static_cast<std::ptrdiff_t>(many), {}, [&](std::uint32_t a_vertex) { return Length(all.at[a_vertex] - at); });
					for (std::size_t k = 0; k < many; ++k) {
						spot.vertex[k] = own[k];
						spot.share[k] = 1 / static_cast<float>(many);
						spot.offset -= all.at[own[k]] * spot.share[k];
					}
					out.spots.push_back(spot);
				}
			}
		}

		// Each lock its own way, and what is some units apart in a wide one, too.
		for (std::size_t s = 0; s < sources.size(); ++s) {
			const auto lock = sources[s].line ? sources[s].line->lock : 0x10000u + static_cast<std::uint32_t>(sources[s].mesh) * 0x1000u + sources[s].chain;
			const Vec3 at = fine[s][kFine * 2 / 3] * (1 / kWisp);
			out.varied.push_back({ std::clamp(0.7f * Unlike(lock, 1) + 0.6f * Noise(at, 1), -1.0f, 1.0f), std::clamp(0.7f * Unlike(lock, 2) + 0.6f * Noise(at, 2), -1.0f, 1.0f) });
		}

		// The head holds hair as far as it lies on it. A strand between others is held as far as they are.
		Covers covers;
		for (std::size_t m = 0; m < a_meshes.size(); ++m) {
			if (meshes[m]) {
				for (const auto& sheet : meshes[m]->sheets) {
					for (std::size_t i = 0; !sheet.moving && !sheet.hair && i < sheet.faces.size(); ++i) {
						const auto& corner = meshes[m]->faces[sheet.faces[i]].corner;
						covers.Add(meshes[m]->At(corner[0]), meshes[m]->At(corner[1]), meshes[m]->At(corner[2]));
					}
				}
			} else if (a_meshes[m].asset && a_meshes[m].asset->regime == Analysis::HairRegime::kRigidSkip) {
				for (std::size_t i = 0; i + 2 < a_meshes[m].triangles.size(); i += 3) {
					const auto at = [&](std::size_t k) { return all.at[all.first[m] + a_meshes[m].triangles[i + k]]; };
					covers.Add(at(0), at(1), at(2));
				}
			}
		}
		std::vector<float> lies(sources.size());
		for (std::size_t s = 0; s < sources.size(); ++s) {
			lies[s] = Lies(fine[s], head, ties, covers);
		}
		// Most of a lock is tied: then all of it is.
		for (const auto& mesh : meshes) {
			for (std::size_t s = 0; mesh && s < mesh->sheets.size(); ++s) {
				const auto& own = mesh->sheets[s].lines;
				const auto  held = std::ranges::count_if(own, [&](const Line& a_line) { return lies[Whole(a_line).strand] > kWhole; });
				if (held > 1 && 2 * static_cast<std::size_t>(held) >= own.size()) {
					for (const auto& line : own) {
						lies[Whole(line).strand] = 1;
						if (line.rooted) {
							lies[line.rooted->strand] = 1;
						}
					}
				}
			}
		}
		std::vector<std::pair<float, std::size_t>> near;
		std::vector<float>                         theirs;
		for (std::size_t s = 0; s < sources.size(); ++s) {
			near.clear();
			for (std::size_t other = 0; other < sources.size(); ++other) {
				float far = 0;
				for (std::size_t i = 0; i < 6; ++i) {
					const Vec3 way = fine[other][i * (kFine - 1) / 5] - fine[s][i * (kFine - 1) / 5];
					far += Dot(way, way);
				}
				if (far <= 6 * kBeside * kBeside) {
					near.emplace_back(far, other);
				}
			}
			const auto many = (std::min)(near.size(), kAlike);
			std::ranges::nth_element(near, near.begin() + static_cast<std::ptrdiff_t>(many - 1));
			theirs.clear();
			for (std::size_t i = 0; i < many; ++i) {
				theirs.push_back(lies[near[i].second]);
			}
			std::ranges::nth_element(theirs, theirs.begin() + static_cast<std::ptrdiff_t>(many / 2));
			const float held = theirs[many / 2] > kWhole ? kPastEnd : (std::max)(theirs[many / 2], 1e-3f);
			for (std::uint32_t i = 0; i < points; ++i) {
				const float along = static_cast<float>(i) / last / held;
				out.loose.push_back(held > 1 ? -1.0f : 1 - kFirmest * std::clamp(1 - along * along, 0.0f, 1.0f));
			}
		}

		// On which strands the vertices hang.
		std::vector<std::vector<TracedHair::Hold>> holds(all.at.size());
		for (std::size_t m = 0; m < meshes.size(); ++m) {
			if (!meshes[m]) {
				continue;
			}
			const auto&                                mesh = *meshes[m];
			std::vector<std::vector<TracedHair::Hold>> welded(mesh.vertex.size());
			for (const auto& sheet : mesh.sheets) {
				if (!sheet.hair) {
					continue;
				}
				for (const auto v : sheet.vertices) {
					std::vector<std::pair<float, float>> off;  // to each line, and where on it
					float                                least = kInfinity;
					for (const auto& line : sheet.lines) {
						const float at = LengthAt(line, mesh.Texture(v, sheet.axis));
						off.emplace_back(Length(mesh.At(v) - PlaceAt(line, all, at)), at);
						least = (std::min)(least, off.back().first);
					}
					const float reach = (std::max)(1.6f * out.apart, 1.5f * least);
					for (std::size_t i = 0; i < off.size(); ++i) {
						const float weight = (std::max)(1 - off[i].first / reach, 0.0f);
						if (weight > 0) {
							const auto& line = sheet.lines[i];
							const auto& whole = Whole(line);
							const float apart = line.rooted ? kApart : 0;
							welded[v].push_back({ whole.strand, (std::min)(off[i].second / whole.length.back(), 1.0f) * last, weight * weight * (1 - apart) });
							if (line.rooted) {
								const float own = line.rooted->length.back(), before = line.length.back() - own;
								welded[v].push_back({ line.rooted->strand, std::clamp((off[i].second - before) / own, 0.0f, 1.0f) * last, weight * weight * apart });
							}
						}
					}
				}
			}
			for (std::uint32_t v = 0; v < a_meshes[m].positions.size(); ++v) {
				holds[all.first[m] + v] = welded[mesh.weldedOf[v]];
			}
		}
		for (const auto& [m, v] : lone) {
			const auto& binding = a_meshes[m].asset->bindings[v];
			for (std::size_t k = 0; k < binding.influenceCount; ++k) {
				const auto found = guides[m].find(binding.chainIdx[k]);
				if (binding.weight[k] > 1e-3f && found != guides[m].end() && found->second.strand != kNone) {
					holds[all.first[m] + v].push_back({ found->second.strand, ClosestOn(found->second, all.at[all.first[m] + v]) / found->second.length.back() * last, binding.weight[k] });
				}
			}
		}

		// Small pieces and locks without a strand: as a whole on the closest one, so that they keep their shape.
		{
			Grid grid(2);
			for (std::uint32_t s = 0; s < sources.size(); ++s) {
				for (std::uint32_t i = 0; i < kFine; ++i) {
					grid.Add(fine[s][i], s * static_cast<std::uint32_t>(kFine) + i);
				}
			}
			for (std::size_t m = 0; m < meshes.size(); ++m) {
				if (!meshes[m]) {
					continue;
				}
				const auto&                                    mesh = *meshes[m];
				std::unordered_map<std::uint32_t, TracedHair::Hold> whole;
				for (const auto& sheet : mesh.sheets) {
					if (sheet.rope != kNone || (sheet.hair && !sheet.lines.empty())) {
						continue;
					}
					// What the analyzer has stay with the head, but touches only hair, goes with that.
					const bool hangsOn = !sheet.moving;
					if (sheet.band || (hangsOn && std::ranges::any_of(sheet.vertices, [&](std::uint32_t v) { return head.Off(mesh.At(v)) < 0.8f; }))) {
						continue;
					}
					// Where it is attached: its vertex that is the closest to a strand.
					std::uint32_t best = kNone;
					float         least = kInfinity;
					for (const auto v : sheet.vertices) {
						if (const auto found = grid.Closest(mesh.At(v), (std::min)(least, 12.0f)); found != kNone) {
							if (const float far = Length(fine[found / kFine][found % kFine] - mesh.At(v)); far < least) {
								least = far;
								best = found;
							}
						}
					}
					if (best != kNone && (!hangsOn || least < 1)) {
						const TracedHair::Hold hold{ best / static_cast<std::uint32_t>(kFine), static_cast<float>(best % kFine) / static_cast<float>(kFine - 1) * last, 1 };
						for (const auto v : sheet.vertices) {
							whole.emplace(v, hold);
						}
					}
				}
				for (std::uint32_t v = 0; v < a_meshes[m].positions.size(); ++v) {
					if (const auto found = whole.find(mesh.weldedOf[v]); found != whole.end()) {
						all.pin[all.first[m] + v] = 0;
						holds[all.first[m] + v] = { found->second };
					}
				}
			}
		}

		// Vertices in the same place stay together, whatever lock they belong to.
		for (std::size_t m = 0; m < a_meshes.size(); ++m) {
			if (follows(m) || !a_meshes[m].asset) {
				continue;
			}
			std::vector<std::uint32_t> order(a_meshes[m].positions.size());
			std::iota(order.begin(), order.end(), all.first[m]);
			const auto key = [&](std::uint32_t v) {
				const auto round = [](float a_value) { return static_cast<std::int64_t>(std::llround(static_cast<double>(a_value) * 200)); };
				return std::array{ round(all.at[v].x), round(all.at[v].y), round(all.at[v].z) };
			};
			std::ranges::sort(order, {}, [&](std::uint32_t v) { return std::pair{ key(v), v }; });
			for (std::size_t from = 0, to = 0; from < order.size(); from = to) {
				bool                          stays = false, given = false;
				std::vector<TracedHair::Hold> together;
				for (to = from; to < order.size() && key(order[to]) == key(order[from]); ++to) {
					stays = stays || all.pin[order[to]] >= kStays;
					given = given || all.given[order[to]] >= kStays;
					together.insert(together.end(), holds[order[to]].begin(), holds[order[to]].end());
				}
				Holds settled;
				stays = stays || !Settle(together, settled);
				if (!stays && given) {
					float loose = 0;
					for (const auto& hold : settled) {
						if (hold.weight > 0) {
							const auto before = (std::min)(static_cast<std::uint32_t>(hold.at), points - 2);
							const auto first = hold.strand * points + before;
							loose += hold.weight * std::lerp((std::max)(out.loose[first], 0.0f), (std::max)(out.loose[first + 1], 0.0f), hold.at - static_cast<float>(before));
						}
					}
					stays = loose < kStill;
				}
				if (stays) {
					for (std::size_t i = from; i < to; ++i) {
						holds[order[i]].clear();
					}
					continue;
				}
				for (std::size_t i = from; i < to; ++i) {
					holds[order[i]].assign(settled.begin(), settled.end());
				}
			}
		}

		// A hairline goes where the hair it lies on goes.
		if (std::ranges::any_of(std::views::iota(std::size_t{ 0 }, a_meshes.size()), follows)) {
			Grid grid(1);
			for (std::size_t m = 0; m < a_meshes.size(); ++m) {
				for (std::uint32_t v = 0; !follows(m) && v < a_meshes[m].positions.size(); ++v) {
					if (const auto at = all.first[m] + v; !holds[at].empty()) {
						grid.Add(all.at[at], at);
					}
				}
			}
			for (std::size_t m = 0; m < a_meshes.size(); ++m) {
				for (std::uint32_t v = 0; follows(m) && v < a_meshes[m].positions.size(); ++v) {
					if (const auto at = all.first[m] + v; all.pin[at] < kStays) {
						if (const auto found = grid.Closest(all.at[at], 12); found != kNone) {
							holds[at] = holds[found];
						}
					}
				}
			}
		}

		// Places, and which are beside each other.
		constexpr auto             kStaying = kNone - 1;
		std::vector<std::uint32_t> placeOf(all.at.size(), kNone);
		std::vector<std::uint32_t> order;
		const auto                 key = [&](std::uint32_t v) {
            const auto round = [](float a_value) { return static_cast<std::int64_t>(std::llround(static_cast<double>(a_value) * 200)); };
            return std::array{ round(all.at[v].x), round(all.at[v].y), round(all.at[v].z) };
		};
		const auto places = [&](auto&& a_wanted) {
			for (std::size_t m = 0; m < a_meshes.size(); ++m) {
				order.clear();
				for (std::uint32_t v = 0; v < a_meshes[m].positions.size(); ++v) {
					if (a_wanted(all.first[m] + v)) {
						order.push_back(all.first[m] + v);
					}
				}
				std::ranges::sort(order, {}, [&](std::uint32_t v) { return std::pair{ key(v), v }; });
				for (std::size_t i = 0; i < order.size(); ++i) {
					if (i == 0 || key(order[i]) != key(order[i - 1])) {
						TracedHair::Place place{ order[i], {} };
						const auto&       from = holds[order[i]];
						std::ranges::copy_n(from.begin(), static_cast<std::ptrdiff_t>((std::min)(from.size(), place.on.size())), place.on.begin());
						out.places.push_back(place);
					}
					placeOf[order[i]] = static_cast<std::uint32_t>(out.places.size() - 1);
				}
			}
		};
		places([&](std::uint32_t v) { return !holds[v].empty(); });
		out.moving = static_cast<std::uint32_t>(out.places.size());
		for (std::size_t m = 0; m < a_meshes.size(); ++m) {
			for (std::uint32_t v = 0; v < a_meshes[m].positions.size(); ++v) {
				if (const auto place = placeOf[all.first[m] + v]; place != kNone) {
					out.moved[m].push_back({ v, place });
				}
			}
			for (std::size_t i = 0; i + 2 < a_meshes[m].triangles.size(); i += 3) {
				std::array<std::uint32_t, 3> corner;
				for (std::size_t k = 0; k < 3; ++k) {
					corner[k] = all.first[m] + a_meshes[m].triangles[i + k];
				}
				if (std::ranges::any_of(corner, [&](std::uint32_t v) { return !holds[v].empty(); })) {
					for (const auto v : corner) {
						placeOf[v] = placeOf[v] == kNone ? kStaying : placeOf[v];
					}
				}
			}
		}
		places([&](std::uint32_t v) { return placeOf[v] == kStaying; });
		for (std::size_t m = 0; m < a_meshes.size(); ++m) {
			for (std::size_t i = 0; i + 2 < a_meshes[m].triangles.size(); i += 3) {
				for (std::size_t k = 0; k < 3; ++k) {
					const auto a = placeOf[all.first[m] + a_meshes[m].triangles[i + k]], b = placeOf[all.first[m] + a_meshes[m].triangles[i + (k + 1) % 3]];
					if (a != b && a != kNone && b != kNone && (std::min)(a, b) < out.moving) {
						out.edges.push_back({ (std::min)(a, b), (std::max)(a, b) });
					}
				}
			}
		}
		std::ranges::sort(out.edges);
		out.edges.erase(std::ranges::unique(out.edges).begin(), out.edges.end());
		return out;
	}
}
