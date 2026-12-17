// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
//
// How a model is split:
//   1. Vertices of every draw unit are welded, so parts that touch are one mesh again.
//   2. Vertices the artist painted as wind-fixed (vertex alpha 0) cut the mesh. What is left falls into islands:
//      free leaf/needle geometry, fixed card geometry (twigs, stems) and opaque geometry (wood).
//   3. Thick or stubby wood is the rigid core. It never moves. A trunk that is one welded mesh with its branches
//      (scanned dead trees) has its thin limbs cut off first: they become islands of their own.
//   4. Every other island is hung on its support: the fixed geometry it is welded to, else the core it touches,
//      else the ground (or the top, for hanging plants), else the nearest island that is already hung.
//   5. An island on the core or the ground is a first-level piece. Softer islands on it (leaves on a stem) become
//      its child pieces; the rest moves with it. Pieces are merged with their neighbours until the count fits.
#include "Analysis.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <numeric>
#include <unordered_map>

namespace IFol::Analysis
{
    namespace
    {
        constexpr std::int32_t kCore = -1;     // parent: the rigid core or the ground
        constexpr std::int32_t kNone = -2;     // not hung yet
        constexpr std::uint32_t kNoComp = 0xFFFFFFFFu;

        inline V3    operator+(const V3& a, const V3& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
        inline V3    operator-(const V3& a, const V3& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
        inline V3    operator*(const V3& a, float s) { return { a.x * s, a.y * s, a.z * s }; }
        inline float Dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
        inline V3    Cross(const V3& a, const V3& b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
        inline float Len(const V3& a) { return std::sqrt(Dot(a, a)); }
        inline float Dist(const V3& a, const V3& b) { return Len(a - b); }
        inline float Axis(const V3& a, int i) { return i == 0 ? a.x : (i == 1 ? a.y : a.z); }

        struct Dsu
        {
            std::vector<std::uint32_t> p;
            explicit Dsu(std::size_t n) :
                p(n)
            {
                std::iota(p.begin(), p.end(), 0u);
            }
            std::uint32_t Find(std::uint32_t a)
            {
                while (p[a] != a) {
                    p[a] = p[p[a]];
                    a = p[a];
                }
                return a;
            }
            void Union(std::uint32_t a, std::uint32_t b)
            {
                a = Find(a);
                b = Find(b);
                if (a != b) {
                    p[b] = a;
                }
            }
        };

        // Static kd-tree over all welded vertices. Only vertices marked live are found, so the same tree answers
        // "nearest vertex of something already hung" while islands are hung one after another.
        class KdTree
        {
        public:
            void Build(const std::vector<V3>& a_pts)
            {
                _pts = &a_pts;
                _order.resize(a_pts.size());
                std::iota(_order.begin(), _order.end(), 0u);
                _leafOf.assign(a_pts.size(), -1);
                _live.assign(a_pts.size(), 0);
                _nodes.clear();
                _nodes.reserve(a_pts.size() / 4 + 8);
                if (!a_pts.empty()) {
                    BuildNode(0, static_cast<std::uint32_t>(a_pts.size()), -1);
                }
            }

            void SetLive(std::uint32_t a_point)
            {
                if (_live[a_point]) {
                    return;
                }
                _live[a_point] = 1;
                for (std::int32_t n = _leafOf[a_point]; n >= 0; n = _nodes[n].parent) {
                    ++_nodes[n].live;
                }
            }

            void SetDead(std::uint32_t a_point)
            {
                if (!_live[a_point]) {
                    return;
                }
                _live[a_point] = 0;
                for (std::int32_t n = _leafOf[a_point]; n >= 0; n = _nodes[n].parent) {
                    --_nodes[n].live;
                }
            }

            [[nodiscard]] bool IsLive(std::uint32_t a_point) const { return _live[a_point] != 0; }
            [[nodiscard]] std::uint32_t LiveCount() const { return _nodes.empty() ? 0 : _nodes[0].live; }

            // Nearest live vertex within a_maxDist. Returns false when there is none.
            bool Nearest(const V3& a_q, float a_maxDist, float& a_dist, std::uint32_t& a_point) const
            {
                if (_nodes.empty() || _nodes[0].live == 0) {
                    return false;
                }
                float         best = a_maxDist * a_maxDist;
                std::uint32_t bestPt = kNoComp;
                Search(0, a_q, best, bestPt);
                if (bestPt == kNoComp) {
                    return false;
                }
                a_dist = std::sqrt(best);
                a_point = bestPt;
                return true;
            }

        private:
            struct Node
            {
                std::int32_t  left{ -1 }, right{ -1 }, parent{ -1 };
                std::uint32_t lo{ 0 }, hi{ 0 }, live{ 0 };
                float         split{ 0.0f };
                std::uint8_t  axis{ 0 };
            };

            std::int32_t BuildNode(std::uint32_t a_lo, std::uint32_t a_hi, std::int32_t a_parent)
            {
                const auto id = static_cast<std::int32_t>(_nodes.size());
                _nodes.emplace_back();
                _nodes[id].lo = a_lo;
                _nodes[id].hi = a_hi;
                _nodes[id].parent = a_parent;
                if (a_hi - a_lo <= 12) {
                    for (std::uint32_t i = a_lo; i < a_hi; ++i) {
                        _leafOf[_order[i]] = id;
                    }
                    return id;
                }
                V3 lo = (*_pts)[_order[a_lo]], hi = lo;
                for (std::uint32_t i = a_lo + 1; i < a_hi; ++i) {
                    const V3& p = (*_pts)[_order[i]];
                    lo.x = std::min(lo.x, p.x);
                    lo.y = std::min(lo.y, p.y);
                    lo.z = std::min(lo.z, p.z);
                    hi.x = std::max(hi.x, p.x);
                    hi.y = std::max(hi.y, p.y);
                    hi.z = std::max(hi.z, p.z);
                }
                const V3  ext = hi - lo;
                const int axis = ext.x >= ext.y && ext.x >= ext.z ? 0 : (ext.y >= ext.z ? 1 : 2);
                const auto mid = a_lo + (a_hi - a_lo) / 2;
                std::nth_element(_order.begin() + a_lo, _order.begin() + mid, _order.begin() + a_hi,
                    [&](std::uint32_t a, std::uint32_t b) { return Axis((*_pts)[a], axis) < Axis((*_pts)[b], axis); });
                _nodes[id].axis = static_cast<std::uint8_t>(axis);
                _nodes[id].split = Axis((*_pts)[_order[mid]], axis);
                const auto l = BuildNode(a_lo, mid, id);
                const auto r = BuildNode(mid, a_hi, id);
                _nodes[id].left = l;
                _nodes[id].right = r;
                return id;
            }

            void Search(std::int32_t a_node, const V3& a_q, float& a_best, std::uint32_t& a_bestPt) const
            {
                const Node& n = _nodes[a_node];
                if (n.live == 0) {
                    return;
                }
                if (n.left < 0) {
                    for (std::uint32_t i = n.lo; i < n.hi; ++i) {
                        const auto pt = _order[i];
                        if (!_live[pt]) {
                            continue;
                        }
                        const V3    d = (*_pts)[pt] - a_q;
                        const float d2 = Dot(d, d);
                        if (d2 < a_best) {
                            a_best = d2;
                            a_bestPt = pt;
                        }
                    }
                    return;
                }
                const float d = Axis(a_q, n.axis) - n.split;
                Search(d < 0.0f ? n.left : n.right, a_q, a_best, a_bestPt);
                if (d * d < a_best) {
                    Search(d < 0.0f ? n.right : n.left, a_q, a_best, a_bestPt);
                }
            }

            const std::vector<V3>*     _pts{ nullptr };
            std::vector<std::uint32_t> _order;
            std::vector<std::int32_t>  _leafOf;
            std::vector<std::uint8_t>  _live;
            std::vector<Node>          _nodes;
        };

        struct Tri
        {
            std::uint32_t v[3];
            std::uint32_t local;  // triangle index inside its source
            std::uint16_t src;
            bool          card;
            bool          fixed;
        };

        // Dirt Cliffs Enhancement uses thousands of small disconnected leaves. Keep whole
        // islands together and give nearby ones a common upper hinge. The Grumbledook
        // stems are a separate material, often under both living and dead leaf cards.
        std::vector<std::vector<std::uint32_t>> IvyGroups(const std::vector<Tri>& ivy, const std::vector<V3>& pos,
            const std::vector<Source>& sources, std::uint32_t limit, Result& result)
        {
            if (!limit || ivy.empty()) {
                return {};
            }
            Dsu links(pos.size());
            for (const auto& t : ivy) {
                links.Union(t.v[0], t.v[1]);
                links.Union(t.v[0], t.v[2]);
            }
            struct Island
            {
                V3 centre;
                float count{ 0.0f };
                bool stem{ false };
                float distance{ 1e18f };
                std::uint32_t group{ 0 };
            };
            std::vector<Island> islands;
            std::vector<std::uint32_t> index(pos.size(), kNoComp);
            for (const auto& t : ivy) {
                auto& id = index[links.Find(t.v[0])];
                if (id == kNoComp) {
                    id = static_cast<std::uint32_t>(islands.size());
                    islands.emplace_back();
                }
                auto& island = islands[id];
                island.stem |= sources[t.src].ivy == CliffIvy::kVines;
                for (const auto v : t.v) {
                    island.centre = island.centre + pos[v];
                    ++island.count;
                }
            }
            result.islands += static_cast<std::uint32_t>(islands.size());
            for (auto& island : islands) {
                island.centre = island.centre * (1.0f / island.count);
            }
            // Spread the available hinges across the cliff. Stop when every island
            // centre is within roughly one body width of its nearest hinge.
            std::vector<std::vector<std::uint32_t>> groups;
            V3 seed = islands.front().centre;
            while (groups.size() < limit) {
                float farthest = 0.0f;
                V3 next;
                for (auto& island : islands) {
                    const float d = Dist(island.centre, seed);
                    if (d < island.distance) {
                        island.distance = d;
                        island.group = static_cast<std::uint32_t>(groups.size());
                    }
                    if (island.distance > farthest) {
                        farthest = island.distance;
                        next = island.centre;
                    }
                }
                groups.emplace_back();
                if (farthest <= 42.0f) {
                    break;
                }
                seed = next;
            }
            if (std::any_of(islands.begin(), islands.end(), [](const Island& a) { return a.stem; })) {
                KdTree stems;
                stems.Build(pos);
                for (const auto& t : ivy) {
                    if (sources[t.src].ivy == CliffIvy::kVines) {
                        for (const auto v : t.v) {
                            stems.SetLive(v);
                        }
                    }
                }
                for (auto& island : islands) {
                    float distance;
                    std::uint32_t point;
                    if (!island.stem && stems.Nearest(island.centre, 16.0f, distance, point)) {
                        island.group = islands[index[links.Find(point)]].group;
                    }
                }
            }
            for (std::uint32_t i = 0; i < ivy.size(); ++i) {
                const auto id = index[links.Find(ivy[i].v[0])];
                groups[islands[id].group].push_back(i);
            }
            return groups;
        }

        struct Comp
        {
            std::vector<std::uint32_t> tris;
            std::vector<std::uint32_t> verts;  // own vertices (a free island does not own its seam vertices)
            std::vector<std::uint32_t> seam;   // fixed vertices its triangles use
            std::vector<std::uint32_t> probe;  // subset of verts used for distance queries
            bool                       fixed{ false };
            bool                       card{ false };
            bool                       rigid{ false };
            bool                       rest{ false };  // stays put: rigid, or lies flat on its support
            Kind                       kind{ Kind::kCard };
            V3                         lo, hi, centre;
            float                      length{ 0.0f }, radius{ 0.0f };
            float                      thickness{ 0.0f };  // a limb: its radius where it starts (0: not known)
            float                      coreMin{ std::numeric_limits<float>::max() }, coreMax{ 0.0f };
            std::int32_t               parent{ kNone };
            V3                         pivot;
            std::vector<std::uint32_t> kids;      // islands hung on this one
            std::vector<std::uint32_t> extra;     // extra distance points on the faces (opaque geometry only)
            bool                       ownSeam{ false };  // the pivot is its own seam of fixed vertices
            bool                       limb{ false };     // cut off a welded trunk or off another limb
            std::int32_t               piece{ -1 };
        };

        struct Builder  // a piece while it is put together
        {
            std::int32_t               parent{ -1 };
            Kind                       kind{ Kind::kCard };
            V3                         pivot;
            std::vector<std::uint32_t> comps;
            std::vector<std::uint32_t> seam;  // anchor vertices when it is welded to its support
            std::uint32_t              tris{ 0 };
            float                      zmin{ 0.0f };
            float                      ownReach{ 0.0f };  // how farthest the first island alone reaches from the pivot
            float                      thickness{ 0.0f };
            bool                       dead{ false };
        };

        struct Limb
        {
            std::vector<std::uint32_t> verts;  // local vertex indices; a limb growing on this one has its own
            std::vector<std::uint32_t> ring;   // its vertices next to what it grows from
            float                      radius{ 0.0f };  // where it starts
            std::int32_t               parent{ -1 };    // the limb it grows from, -1: the trunk
        };

        // Finds the thin limbs of one welded mesh (a scanned dead tree, a branch with its twigs).
        // The mesh is cut into bands of equal distance along its surface from one point. Every connected part of a
        // band is a cross-section with a centre and a radius, and the cross-sections joined up are the skeleton of the
        // mesh. Rooted at the thickest cross-section, a branch of the skeleton that starts thin is a limb, and a much
        // thinner branch on a limb is a limb of its own. Branches that end in the ground (roots, wood lying on the
        // ground) and branches grown together in a ring stay put.
        void FindLimbs(const std::vector<V3>& a_pos, const std::vector<std::uint32_t>& a_idx, float a_maxRadius, float a_minLength,
            float a_maxLength, float a_minChild, float a_groundZ, std::vector<Limb>& a_out)
        {
            const auto n = static_cast<std::uint32_t>(a_pos.size());
            const auto nt = static_cast<std::uint32_t>(a_idx.size() / 3);
            if (n < 24 || nt < 48) {
                return;
            }
            // neighbours
            std::vector<std::uint32_t> start(n + 1, 0);
            for (const auto v : a_idx) {
                start[v + 1] += 2;
            }
            for (std::uint32_t i = 0; i < n; ++i) {
                start[i + 1] += start[i];
            }
            std::vector<std::uint32_t> nbr(start[n]), fill(start.begin(), start.end() - 1);
            for (std::uint32_t t = 0; t < nt; ++t) {
                const std::uint32_t v[3] = { a_idx[t * 3], a_idx[t * 3 + 1], a_idx[t * 3 + 2] };
                for (int k = 0; k < 3; ++k) {
                    nbr[fill[v[k]]++] = v[(k + 1) % 3];
                    nbr[fill[v[k]]++] = v[(k + 2) % 3];
                }
            }

            // distance along the surface from the lowest vertex
            std::vector<float> g(n, std::numeric_limits<float>::max());
            {
                std::uint32_t src = 0;
                for (std::uint32_t i = 1; i < n; ++i) {
                    if (a_pos[i].z < a_pos[src].z) {
                        src = i;
                    }
                }
                using Item = std::pair<float, std::uint32_t>;
                std::vector<Item> heap;
                auto              later = [](const Item& x, const Item& y) { return x.first > y.first; };
                g[src] = 0.0f;
                heap.push_back({ 0.0f, src });
                float farthest = 0.0f;
                while (!heap.empty()) {
                    std::pop_heap(heap.begin(), heap.end(), later);
                    const auto [d, v] = heap.back();
                    heap.pop_back();
                    if (d > g[v]) {
                        continue;
                    }
                    farthest = d;
                    for (auto k = start[v]; k < start[v + 1]; ++k) {
                        const auto  u = nbr[k];
                        const float nd = d + Dist(a_pos[v], a_pos[u]);
                        if (nd < g[u]) {
                            g[u] = nd;
                            heap.push_back({ nd, u });
                            std::push_heap(heap.begin(), heap.end(), later);
                        }
                    }
                }
                for (auto& d : g) {
                    d = std::min(d, farthest);  // not reached: cannot happen within one island
                }
            }

            // bands, and the parts of every triangle in them
            constexpr float            kBand = 6.0f;
            std::vector<std::uint32_t> lv(n), tlo(nt), off(nt + 1, 0);
            for (std::uint32_t i = 0; i < n; ++i) {
                lv[i] = static_cast<std::uint32_t>(g[i] / kBand);
            }
            for (std::uint32_t t = 0; t < nt; ++t) {
                const auto a = lv[a_idx[t * 3]], b = lv[a_idx[t * 3 + 1]], c = lv[a_idx[t * 3 + 2]];
                tlo[t] = std::min({ a, b, c });
                off[t + 1] = off[t] + (std::max({ a, b, c }) - tlo[t] + 1);
            }
            if (off[nt] > 4000000u) {
                return;
            }
            Dsu dsu(off[nt]);
            struct EdgeUse
            {
                std::uint64_t key;
                std::uint32_t tri;
            };
            std::vector<EdgeUse> uses;
            uses.reserve(static_cast<std::size_t>(nt) * 3);
            for (std::uint32_t t = 0; t < nt; ++t) {
                for (int k = 0; k < 3; ++k) {
                    const std::uint64_t u = a_idx[t * 3 + k], v = a_idx[t * 3 + (k + 1) % 3];
                    if (u != v) {
                        uses.push_back({ (std::min(u, v) << 32) | std::max(u, v), t });
                    }
                }
            }
            std::sort(uses.begin(), uses.end(), [](const EdgeUse& x, const EdgeUse& y) { return x.key < y.key; });
            // two triangles are joined within a band when the edge they share passes through it
            for (std::size_t i = 0; i < uses.size();) {
                std::size_t j = i + 1;
                while (j < uses.size() && uses[j].key == uses[i].key) {
                    ++j;
                }
                const auto u = static_cast<std::uint32_t>(uses[i].key >> 32), v = static_cast<std::uint32_t>(uses[i].key & 0xFFFFFFFFu);
                const auto k0 = std::min(lv[u], lv[v]), k1 = std::max(lv[u], lv[v]);
                const auto first = uses[i].tri;
                for (std::size_t m = i + 1; m < j; ++m) {
                    const auto other = uses[m].tri;
                    for (auto k = k0; k <= k1; ++k) {
                        dsu.Union(off[first] + k - tlo[first], off[other] + k - tlo[other]);
                    }
                }
                i = j;
            }
            std::vector<std::uint32_t> nodeOfItem(off[nt], kNoComp);
            std::uint32_t              nodes = 0;
            for (std::uint32_t i = 0; i < off[nt]; ++i) {
                const auto r = dsu.Find(i);
                if (nodeOfItem[r] == kNoComp) {
                    nodeOfItem[r] = nodes++;
                }
                nodeOfItem[i] = nodeOfItem[r];
            }
            if (nodes < 8) {
                return;
            }
            std::vector<std::uint32_t> nodeOfVert(n, 0);
            for (std::uint32_t t = 0; t < nt; ++t) {
                for (int k = 0; k < 3; ++k) {
                    const auto v = a_idx[t * 3 + k];
                    nodeOfVert[v] = nodeOfItem[off[t] + lv[v] - tlo[t]];
                }
            }

            // cross-sections: where the middle of the band cuts the edges
            std::vector<V3>            centre(nodes);
            std::vector<float>         rad(nodes, 0.0f);
            std::vector<std::uint32_t> cuts(nodes, 0);
            for (int pass = 0; pass < 2; ++pass) {
                for (std::size_t i = 0; i < uses.size();) {
                    std::size_t j = i + 1;
                    while (j < uses.size() && uses[j].key == uses[i].key) {
                        ++j;
                    }
                    auto u = static_cast<std::uint32_t>(uses[i].key >> 32), v = static_cast<std::uint32_t>(uses[i].key & 0xFFFFFFFFu);
                    if (g[u] > g[v]) {
                        std::swap(u, v);
                    }
                    const auto t = uses[i].tri;
                    for (auto k = lv[u]; k <= lv[v]; ++k) {
                        const float level = (static_cast<float>(k) + 0.5f) * kBand;
                        if (g[u] <= level && level < g[v]) {
                            const V3   q = a_pos[u] + (a_pos[v] - a_pos[u]) * ((level - g[u]) / (g[v] - g[u]));
                            const auto node = nodeOfItem[off[t] + k - tlo[t]];
                            if (pass == 0) {
                                centre[node] = centre[node] + q;
                                ++cuts[node];
                            } else {
                                const V3 d = q - centre[node];
                                rad[node] += Dot(d, d);
                            }
                        }
                    }
                    i = j;
                }
                if (pass == 0) {
                    for (std::uint32_t k = 0; k < nodes; ++k) {
                        if (cuts[k]) {
                            centre[k] = centre[k] * (1.0f / static_cast<float>(cuts[k]));
                        }
                    }
                }
            }
            // a part the middle of its band misses (a tip): its vertices instead
            std::vector<std::uint32_t> ownVerts(nodes, 0);
            std::vector<V3>            vertSum(nodes);
            for (std::uint32_t v = 0; v < n; ++v) {
                ++ownVerts[nodeOfVert[v]];
                vertSum[nodeOfVert[v]] = vertSum[nodeOfVert[v]] + a_pos[v];
            }
            for (std::uint32_t k = 0; k < nodes; ++k) {
                if (cuts[k] >= 3) {
                    rad[k] = std::sqrt(rad[k] / static_cast<float>(cuts[k]));
                } else {
                    rad[k] = 0.0f;
                    if (ownVerts[k]) {
                        centre[k] = vertSum[k] * (1.0f / static_cast<float>(ownVerts[k]));
                    }
                }
            }
            for (std::uint32_t v = 0; v < n; ++v) {
                const auto k = nodeOfVert[v];
                if (cuts[k] < 3) {
                    rad[k] = std::max(rad[k], Dist(a_pos[v], centre[k]));
                }
            }

            // the skeleton: cross-sections joined through the triangles that reach into the next band
            std::vector<std::uint64_t> links;
            for (std::uint32_t t = 0; t < nt; ++t) {
                for (auto i = off[t]; i + 1 < off[t + 1]; ++i) {
                    const std::uint64_t x = nodeOfItem[i], y = nodeOfItem[i + 1];
                    if (x != y) {
                        links.push_back((std::min(x, y) << 32) | std::max(x, y));
                    }
                }
            }
            std::sort(links.begin(), links.end());
            links.erase(std::unique(links.begin(), links.end()), links.end());
            std::vector<std::uint32_t> lstart(nodes + 1, 0);
            for (const auto l : links) {
                ++lstart[(l >> 32) + 1];
                ++lstart[(l & 0xFFFFFFFFu) + 1];
            }
            for (std::uint32_t k = 0; k < nodes; ++k) {
                lstart[k + 1] += lstart[k];
            }
            std::vector<std::uint32_t> lnbr(lstart[nodes]), lfill(lstart.begin(), lstart.end() - 1);
            for (const auto l : links) {
                const auto x = static_cast<std::uint32_t>(l >> 32), y = static_cast<std::uint32_t>(l & 0xFFFFFFFFu);
                lnbr[lfill[x]++] = y;
                lnbr[lfill[y]++] = x;
            }

            // rooted at the thickest cross-section that is no fork (a cut through a fork spans both branches)
            std::uint32_t root = kNoComp;
            for (int pass = 0; pass < 2 && root == kNoComp; ++pass) {
                for (std::uint32_t k = 0; k < nodes; ++k) {
                    if ((pass == 1 || lstart[k + 1] - lstart[k] <= 2) && (root == kNoComp || rad[k] > rad[root])) {
                        root = k;
                    }
                }
            }
            std::vector<std::uint32_t> parent(nodes, kNoComp), depth(nodes, 0), order;
            std::vector<std::uint8_t>  reached(nodes, 0);
            order.reserve(nodes);
            order.push_back(root);
            reached[root] = 1;
            for (std::size_t i = 0; i < order.size(); ++i) {
                const auto x = order[i];
                for (auto k = lstart[x]; k < lstart[x + 1]; ++k) {
                    const auto y = lnbr[k];
                    if (!reached[y]) {
                        reached[y] = 1;
                        parent[y] = x;
                        depth[y] = depth[x] + 1;
                        order.push_back(y);
                    }
                }
            }
            // children lists and subtree intervals
            std::vector<std::uint32_t> cstart(nodes + 1, 0);
            for (const auto x : order) {
                if (parent[x] != kNoComp) {
                    ++cstart[parent[x] + 1];
                }
            }
            for (std::uint32_t k = 0; k < nodes; ++k) {
                cstart[k + 1] += cstart[k];
            }
            std::vector<std::uint32_t> child(cstart[nodes]), cfill(cstart.begin(), cstart.end() - 1);
            for (const auto x : order) {
                if (parent[x] != kNoComp) {
                    child[cfill[parent[x]]++] = x;
                }
            }
            std::vector<std::uint32_t> tin(nodes, 0), tout(nodes, 0);
            {
                std::uint32_t                                        clock = 0;
                std::vector<std::pair<std::uint32_t, std::uint32_t>> stack{ { root, cstart[root] } };
                tin[root] = clock++;
                while (!stack.empty()) {
                    auto& [x, next] = stack.back();
                    if (next < cstart[x + 1]) {
                        const auto y = child[next++];
                        tin[y] = clock++;
                        stack.push_back({ y, cstart[y] });
                    } else {
                        tout[x] = clock;
                        stack.pop_back();
                    }
                }
            }
            auto within = [&](std::uint32_t a_top, std::uint32_t a_node) { return tin[a_top] <= tin[a_node] && tin[a_node] < tout[a_top]; };
            // a branch joined to the rest a second time (grown together) cannot swing
            std::vector<std::uint8_t> bad(nodes, 0);
            for (const auto l : links) {
                const auto x = static_cast<std::uint32_t>(l >> 32), y = static_cast<std::uint32_t>(l & 0xFFFFFFFFu);
                if (!reached[x] || !reached[y] || parent[x] == y || parent[y] == x) {
                    continue;
                }
                for (auto k = x; !within(k, y); k = parent[k]) {
                    bad[k] = 1;
                }
                for (auto k = y; !within(k, x); k = parent[k]) {
                    bad[k] = 1;
                }
            }
            // per branch: how long, how many vertices, how low it goes, where its middle is
            std::vector<std::uint32_t> deepest(nodes, 0), vcount(nodes, 0);
            std::vector<float>         lowZ(nodes, std::numeric_limits<float>::max()), sumZ(nodes, 0.0f);
            for (std::uint32_t v = 0; v < n; ++v) {
                const auto k = nodeOfVert[v];
                lowZ[k] = std::min(lowZ[k], a_pos[v].z);
                sumZ[k] += a_pos[v].z;
            }
            for (std::uint32_t k = 0; k < nodes; ++k) {
                deepest[k] = depth[k];
                vcount[k] = ownVerts[k];
            }
            for (std::size_t i = order.size(); i-- > 1;) {
                const auto x = order[i], up = parent[x];
                deepest[up] = std::max(deepest[up], deepest[x]);
                vcount[up] += vcount[x];
                lowZ[up] = std::min(lowZ[up], lowZ[x]);
                sumZ[up] += sumZ[x];
            }
            auto lengthOf = [&](std::uint32_t k) { return static_cast<float>(deepest[k] - depth[k] + 1) * kBand; };

            const float                thin = std::min(a_maxRadius, 0.6f * rad[root]);
            std::vector<std::uint32_t> baseOf;  // per limb: the cross-section it starts at
            std::vector<std::uint32_t> stack, inner;
            for (auto k = cstart[root]; k < cstart[root + 1]; ++k) {
                stack.push_back(child[k]);
            }
            while (!stack.empty()) {
                const auto x = stack.back();
                stack.pop_back();
                const float length = lengthOf(x);
                bool        limb = !bad[x] && rad[x] <= thin && vcount[x] >= 6 && length >= std::max(a_minLength, 5.0f * rad[x]) && length <= a_maxLength;
                if (limb && lowZ[x] <= a_groundZ && sumZ[x] / static_cast<float>(vcount[x]) - centre[x].z < 0.25f * length) {
                    limb = false;  // a root, or wood lying on the ground
                }
                if (!limb) {
                    if (length >= a_minLength) {
                        for (auto k = cstart[x]; k < cstart[x + 1]; ++k) {
                            stack.push_back(child[k]);
                        }
                    }
                    continue;
                }
                const auto self = static_cast<std::int32_t>(a_out.size());
                a_out.emplace_back();
                a_out.back().radius = rad[x];
                baseOf.push_back(x);
                // much thinner branches on it, and its own thin end
                const float   thinner = 0.6f * std::max(rad[x], 1.0f);
                std::uint32_t left = vcount[x];
                inner.clear();
                for (auto k = cstart[x]; k < cstart[x + 1]; ++k) {
                    inner.push_back(child[k]);
                }
                while (!inner.empty()) {
                    const auto y = inner.back();
                    inner.pop_back();
                    const float len = lengthOf(y);
                    if (len < a_minChild) {
                        continue;
                    }
                    if (!bad[y] && depth[y] >= depth[x] + 3 && rad[y] <= thinner && vcount[y] >= 4 && left >= vcount[y] + 6 &&
                        len >= 5.0f * rad[y] && len <= 0.75f * length) {
                        left -= vcount[y];
                        a_out.emplace_back();
                        a_out.back().radius = rad[y];
                        a_out.back().parent = self;
                        baseOf.push_back(y);
                        continue;
                    }
                    for (auto k = cstart[y]; k < cstart[y + 1]; ++k) {
                        inner.push_back(child[k]);
                    }
                }
            }
            if (a_out.empty()) {
                return;
            }
            // which limb every cross-section belongs to: limbs are listed before the limbs on them
            std::vector<std::int32_t> limbOfNode(nodes, -1);
            for (std::uint32_t li = 0; li < a_out.size(); ++li) {
                stack.assign(1, baseOf[li]);
                while (!stack.empty()) {
                    const auto x = stack.back();
                    stack.pop_back();
                    limbOfNode[x] = static_cast<std::int32_t>(li);
                    for (auto k = cstart[x]; k < cstart[x + 1]; ++k) {
                        stack.push_back(child[k]);
                    }
                }
            }
            for (std::uint32_t v = 0; v < n; ++v) {
                const auto li = limbOfNode[nodeOfVert[v]];
                if (li < 0) {
                    continue;
                }
                auto& limb = a_out[li];
                limb.verts.push_back(v);
                for (auto k = start[v]; k < start[v + 1]; ++k) {
                    if (limbOfNode[nodeOfVert[nbr[k]]] == limb.parent) {
                        limb.ring.push_back(v);
                        break;
                    }
                }
            }
            for (auto& limb : a_out) {
                if (limb.ring.empty()) {
                    limb.ring = limb.verts;  // no vertex next to its support: cannot happen
                }
            }
        }
    }

    float IvyTravel(const Piece& piece)
    {
        // Maximum shear (radians). Keep trailing ends within 32 model units
        // of rest, including at the highest bend setting.
        return std::min(1.4f, 32.0f / std::max(piece.reach, 1.0f));
    }

    void LimitIvy(const Piece& piece, V3& turn, V3& velocity)
    {
        const float cap = IvyTravel(piece);
        if (const float len = Len(turn); len > cap) {
            const auto dir = turn * (1.0f / len);
            turn = dir * cap;
            velocity = velocity - dir * std::max(0.0f, Dot(dir, velocity));
        }
        // Slide along the face. At a corner the nearest legal turn lies on
        // the new boundary, between its intersections with earlier limits.
        const auto wanted = turn;
        for (const auto& plane : piece.limits) {
            const auto n = plane.outward;
            if (Dot(turn, n) >= -plane.room) {
                continue;
            }
            const V3 edge{ -n.y, n.x, 0 };
            const auto base = n * -plane.room;
            float lo = -cap, hi = cap;
            for (const auto& prev : piece.limits) {
                if (&prev == &plane) {
                    break;
                }
                const float a = Dot(edge, prev.outward);
                const float b = -prev.room - Dot(base, prev.outward);
                if (a > 1e-6f) {
                    lo = std::max(lo, b / a);
                } else if (a < -1e-6f) {
                    hi = std::min(hi, b / a);
                }
            }
            turn = lo <= hi ? base + edge * std::clamp(Dot(wanted, edge), lo, hi) : V3{};
            velocity = velocity - n * std::min(0.0f, Dot(velocity, n));
        }
    }

    Result Analyse(const std::vector<Source>& a_sources, const Params& a_params)
    {
        const auto t0 = std::chrono::steady_clock::now();
        Result     res;
        res.pieceOfTri.resize(a_sources.size());
        res.sharedOfTri.resize(a_sources.size());
        res.addedVerts.resize(a_sources.size());
        res.newIdx.resize(a_sources.size());
        for (std::size_t s = 0; s < a_sources.size(); ++s) {
            res.pieceOfTri[s].assign(a_sources[s].idx.size() / 3, static_cast<std::int16_t>(-1));
        }

        // ---- 1. weld ----
        std::vector<V3>            wpos;
        std::vector<std::uint8_t>  wHasWind, wFixed;
        std::vector<Tri>           tris, ivy;
        {
            std::unordered_map<std::uint64_t, std::uint32_t> grid, ivyGrid;
            std::size_t                                      totalVerts = 0, totalTris = 0;
            for (const auto& s : a_sources) {
                totalVerts += s.pos.size();
                totalTris += s.idx.size() / 3;
            }
            grid.reserve(totalVerts * 2);
            tris.reserve(totalTris);
            const float inv = 1.0f / std::max(a_params.weld, 1e-3f);
            for (std::size_t si = 0; si < a_sources.size(); ++si) {
                const auto& s = a_sources[si];
                // wind weights only count when the artist actually varied them
                const bool isIvy = s.ivy != CliffIvy::kNone && s.card && !a_params.grown;
                bool hasWind = !isIvy && s.wind.size() == s.pos.size() && !s.pos.empty();
                if (hasWind) {
                    float lo = 1e9f, hi = -1e9f;
                    for (const auto i : s.idx) {
                        if (i < s.wind.size()) {
                            lo = std::min(lo, s.wind[i]);
                            hi = std::max(hi, s.wind[i]);
                        }
                    }
                    hasWind = hi - lo > 0.05f;
                }
                std::vector<std::uint32_t> map(s.pos.size(), kNoComp);
                auto weldOf = [&](std::uint16_t a_i) {
                    if (map[a_i] != kNoComp) {
                        return map[a_i];
                    }
                    // Nirnroot blades meet the crown at coincident but separate indices.
                    if (a_params.nirnroot) {
                        map[a_i] = static_cast<std::uint32_t>(wpos.size());
                        wpos.push_back(s.pos[a_i]);
                        wHasWind.push_back(hasWind);
                        wFixed.push_back(hasWind && s.wind[a_i] <= a_params.fixedAlpha);
                        return map[a_i];
                    }
                    const V3&           p = s.pos[a_i];
                    const auto          ix = static_cast<std::int64_t>(std::llround(p.x * inv));
                    const auto          iy = static_cast<std::int64_t>(std::llround(p.y * inv));
                    const auto          iz = static_cast<std::int64_t>(std::llround(p.z * inv));
                    // painted and unpainted geometry are welded apart: a branch tube must not be cut by the fixed
                    // vertices of the needle cards that sit on it. They find each other by distance instead.
                    const std::uint64_t key = (static_cast<std::uint64_t>(ix) & 0x1FFFFF) | ((static_cast<std::uint64_t>(iy) & 0x1FFFFF) << 21) |
                                              ((static_cast<std::uint64_t>(iz) & 0x1FFFFF) << 42) | (hasWind ? 1ull << 63 : 0ull);
                    auto [it, isNew] = (isIvy ? ivyGrid : grid).try_emplace(key, static_cast<std::uint32_t>(wpos.size()));
                    if (isNew) {
                        wpos.push_back(p);
                        wHasWind.push_back(0);
                        wFixed.push_back(0);
                    }
                    const auto w = it->second;
                    if (hasWind) {
                        const bool fixed = s.wind[a_i] <= a_params.fixedAlpha;
                        if (!wHasWind[w]) {
                            wHasWind[w] = 1;
                            wFixed[w] = fixed ? 1 : 0;
                        } else if (fixed) {
                            wFixed[w] = 1;
                        }
                    }
                    map[a_i] = w;
                    return w;
                };
                for (std::size_t t = 0; t + 2 < s.idx.size(); t += 3) {
                    const auto a = s.idx[t], b = s.idx[t + 1], c = s.idx[t + 2];
                    if (a >= s.pos.size() || b >= s.pos.size() || c >= s.pos.size()) {
                        continue;
                    }
                    Tri tri;
                    tri.v[0] = weldOf(a);
                    tri.v[1] = weldOf(b);
                    tri.v[2] = weldOf(c);
                    tri.local = static_cast<std::uint32_t>(t / 3);
                    tri.src = static_cast<std::uint16_t>(si);
                    tri.card = s.card;
                    tri.fixed = false;
                    (isIvy ? ivy : tris).push_back(tri);
                }
            }
        }
        res.triangles = static_cast<std::uint32_t>(tris.size() + ivy.size());
        if (tris.empty()) {
            return res;
        }
        const auto nv = static_cast<std::uint32_t>(wpos.size());

        // Keep the crown and the underground fingers on the original shape.
        // A blade is one indexed island that rises from the crown. Wind paint
        // distinguishes the fixed stub on vanilla meshes. Some replacers have
        // uniform alpha, so also check where the island starts and ends.
        if (a_params.nirnroot) {
            Dsu links(nv);
            for (const auto& t : tris) {
                links.Union(t.v[0], t.v[1]);
                links.Union(t.v[0], t.v[2]);
            }
            std::vector<std::vector<std::uint32_t>> islands(nv);
            for (std::uint32_t i = 0; i < tris.size(); ++i) {
                islands[links.Find(tris[i].v[0])].push_back(i);
            }
            for (const auto& v : wpos) {
                res.zmin = std::min(res.zmin, v.z);
                res.zmax = std::max(res.zmax, v.z);
            }
            std::vector<bool> seen(nv);
            for (const auto& island : islands) {
                if (island.empty()) {
                    continue;
                }
                ++res.islands;
                std::vector<V3> verts;
                bool free = false;
                V3 lo{ 1e9f, 1e9f, 1e9f }, hi{ -1e9f, -1e9f, -1e9f };
                for (auto i : island) {
                    for (auto v : tris[i].v) {
                        if (seen[v]) {
                            continue;
                        }
                        seen[v] = true;
                        free |= !wFixed[v];
                        const auto& q = wpos[v];
                        verts.push_back(q);
                        lo = { std::min(lo.x, q.x), std::min(lo.y, q.y), std::min(lo.z, q.z) };
                        hi = { std::max(hi.x, q.x), std::max(hi.y, q.y), std::max(hi.z, q.z) };
                    }
                }
                if (!tris[island.front()].card || !free || lo.z < -0.12f * res.zmax ||
                    hi.z - lo.z < 0.25f * res.zmax || hi.z <= lo.z || res.pieces.size() >= std::min(32767u, a_params.maxPieces)) {
                    ++res.rigidIslands;
                    res.rigidTris += static_cast<std::uint32_t>(island.size());
                    continue;
                }
                Piece p;
                p.shear = true;
                p.axis = { 0, 0, 1 };
                p.zmin = lo.z;
                p.reach = hi.z - lo.z;
                p.boundCenter = p.treeBoundCenter = (lo + hi) * 0.5f;
                p.pivot = *std::min_element(verts.begin(), verts.end(), [](auto a, auto b) { return a.z < b.z; });
                for (const auto& v : verts) {
                    p.length = std::max(p.length, Dist(v, p.pivot));
                    p.boundRadius = std::max(p.boundRadius, Dist(v, p.boundCenter));
                }
                p.treeBoundRadius = p.boundRadius;
                const auto count = std::min<std::size_t>(verts.size(), a_params.maxSamples);
                for (std::size_t j = 0; j < count; ++j) {
                    p.samples.push_back(verts[j * verts.size() / count]);
                }
                for (auto i : island) {
                    res.pieceOfTri[tris[i].src][tris[i].local] = static_cast<std::int16_t>(res.pieces.size());
                }
                p.triCount = static_cast<std::uint32_t>(island.size());
                res.pieceTris += p.triCount;
                res.pieces.push_back(std::move(p));
            }
            res.millis = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
            return res;
        }

        // ---- 2. islands ----
        Dsu dsu(nv);
        for (auto& t : tris) {
            t.fixed = wFixed[t.v[0]] && wFixed[t.v[1]] && wFixed[t.v[2]];
            if (t.fixed) {
                dsu.Union(t.v[0], t.v[1]);
                dsu.Union(t.v[0], t.v[2]);
                ++res.fixedTris;
            } else {
                std::uint32_t first = kNoComp;
                for (const auto v : t.v) {
                    if (wFixed[v]) {
                        continue;
                    }
                    if (first == kNoComp) {
                        first = v;
                    } else {
                        dsu.Union(first, v);
                    }
                }
            }
        }
        std::vector<Comp>          comps;
        std::vector<std::uint32_t> compOfRoot(nv, kNoComp), compOfVert(nv, kNoComp), triComp(tris.size(), kNoComp);
        std::vector<std::uint8_t>  vertInFixedTri(nv, 0);
        for (const auto& t : tris) {
            if (t.fixed) {
                vertInFixedTri[t.v[0]] = vertInFixedTri[t.v[1]] = vertInFixedTri[t.v[2]] = 1;
            }
        }
        for (std::size_t ti = 0; ti < tris.size(); ++ti) {
            const auto&   t = tris[ti];
            std::uint32_t key = t.v[0];
            if (!t.fixed) {
                key = !wFixed[t.v[0]] ? t.v[0] : (!wFixed[t.v[1]] ? t.v[1] : t.v[2]);
            }
            const auto root = dsu.Find(key);
            if (compOfRoot[root] == kNoComp) {
                compOfRoot[root] = static_cast<std::uint32_t>(comps.size());
                comps.emplace_back();
                comps.back().fixed = t.fixed;
            }
            const auto ci = compOfRoot[root];
            triComp[ti] = ci;
            comps[ci].tris.push_back(static_cast<std::uint32_t>(ti));
        }
        std::vector<std::uint32_t> stamp(nv, kNoComp);
        V3                         mlo{ 1e9f, 1e9f, 1e9f }, mhi{ -1e9f, -1e9f, -1e9f };
        for (std::uint32_t ci = 0; ci < comps.size(); ++ci) {
            auto&         c = comps[ci];
            std::uint32_t cards = 0;
            c.lo = { 1e9f, 1e9f, 1e9f };
            c.hi = { -1e9f, -1e9f, -1e9f };
            V3     sum;
            double area = 0.0;
            for (const auto ti : c.tris) {
                const auto& t = tris[ti];
                cards += t.card ? 1 : 0;
                for (const auto v : t.v) {
                    if (stamp[v] == ci) {
                        continue;
                    }
                    stamp[v] = ci;
                    const bool own = c.fixed || !wFixed[v];
                    (own ? c.verts : c.seam).push_back(v);
                    if (own) {
                        compOfVert[v] = ci;
                    }
                    const V3& p = wpos[v];
                    c.lo = { std::min(c.lo.x, p.x), std::min(c.lo.y, p.y), std::min(c.lo.z, p.z) };
                    c.hi = { std::max(c.hi.x, p.x), std::max(c.hi.y, p.y), std::max(c.hi.z, p.z) };
                    sum = sum + p;
                }
            }
            const auto n = static_cast<float>(c.verts.size() + c.seam.size());
            c.centre = sum * (1.0f / std::max(n, 1.0f));
            for (const auto ti : c.tris) {
                const auto& t = tris[ti];
                area += 0.5 * static_cast<double>(Len(Cross(wpos[t.v[1]] - wpos[t.v[0]], wpos[t.v[2]] - wpos[t.v[0]])));
            }
            c.card = cards * 2 >= c.tris.size();
            c.length = Len(c.hi - c.lo);
            // a tube of radius r and length L has the surface 2 pi r L
            c.radius = c.card ? 0.0f : static_cast<float>(area) / (6.2831853f * std::max(c.length, 1.0f));
            mlo = { std::min(mlo.x, c.lo.x), std::min(mlo.y, c.lo.y), std::min(mlo.z, c.lo.z) };
            mhi = { std::max(mhi.x, c.hi.x), std::max(mhi.y, c.hi.y), std::max(mhi.z, c.hi.z) };
            // probe vertices: every vertex of a small island, a spread of a big one
            const auto&       pool = c.verts.empty() ? c.seam : c.verts;
            const std::size_t step = std::max<std::size_t>(1, pool.size() / 160);
            for (std::size_t i = 0; i < pool.size(); i += step) {
                c.probe.push_back(pool[i]);
            }
        }
        const float diag = Len(mhi - mlo);
        const float height = std::max(mhi.z - mlo.z, 1.0f);
        res.zmin = mlo.z;
        res.zmax = mhi.z;
        res.hanging = mhi.z <= 0.12f * height + 6.0f && mlo.z < -20.0f;
        if (!res.hanging) {
            // A hanging plant whose model is centred on its middle: what the artist fixed against the wind lies
            // well above what the wind moves.
            double        zFixed = 0.0, zFree = 0.0;
            std::uint32_t nFixed = 0, nFree = 0;
            for (std::uint32_t v = 0; v < nv; ++v) {
                if (wHasWind[v]) {
                    (wFixed[v] ? zFixed : zFree) += static_cast<double>(wpos[v].z);
                    ++(wFixed[v] ? nFixed : nFree);
                }
            }
            res.hanging = nFixed >= 8 && nFree >= 8 && zFixed / nFixed - zFree / nFree > 0.2 * static_cast<double>(height);
        }
        res.islands = static_cast<std::uint32_t>(comps.size());

        // ---- 3. rigid core ----
        // An alpha tested island that encloses a volume as thick as a wrist is a trunk or a branch, not a leaf card:
        // some tree mods alpha test their whole bark atlas. Closed = few open edges and a real volume for its
        // surface. Thinner tubes (flower stems, twigs) and everything on a hanging plant stay soft.
        {
            std::unordered_map<std::uint64_t, std::uint8_t>                     edges;
            std::vector<std::pair<std::array<std::uint32_t, 3>, std::uint32_t>> seen;
            struct Trunk
            {
                Comp* comp;
                float byArea, byVolume;
            };
            std::vector<Trunk> trunks;
            std::size_t        trunkTris = 0, closedTris = 0;
            for (auto& c : comps) {
                if (!a_params.solidTubes || res.hanging || !c.card || c.fixed || c.tris.size() < 12) {
                    continue;
                }
                edges.clear();
                // the same triangle twice (a copy for the back side, a second copy of the shape) counts once: two
                // sheets lying in each other are no volume
                seen.clear();
                for (const auto ti : c.tris) {
                    std::array<std::uint32_t, 3> v{ tris[ti].v[0], tris[ti].v[1], tris[ti].v[2] };
                    std::sort(v.begin(), v.end());
                    seen.push_back({ v, ti });
                }
                std::sort(seen.begin(), seen.end(), [](const auto& x, const auto& y) { return x.first < y.first; });
                double volume = 0.0, area = 0.0;
                for (std::size_t i = 0; i < seen.size(); ++i) {
                    if (i > 0 && seen[i].first == seen[i - 1].first) {
                        continue;
                    }
                    const auto& t = tris[seen[i].second];
                    const V3    a = wpos[t.v[0]] - c.centre, b = wpos[t.v[1]] - c.centre, d = wpos[t.v[2]] - c.centre;
                    volume += static_cast<double>(Dot(a, Cross(b, d)));
                    area += 0.5 * static_cast<double>(Len(Cross(b - a, d - a)));
                    for (int k = 0; k < 3; ++k) {
                        const std::uint64_t lo = std::min(t.v[k], t.v[(k + 1) % 3]), hi = std::max(t.v[k], t.v[(k + 1) % 3]);
                        auto&               count = edges[(lo << 32) | hi];
                        count = static_cast<std::uint8_t>(std::min<int>(count + 1, 3));
                    }
                }
                std::size_t open = 0;
                for (const auto& [key, count] : edges) {
                    open += count == 1 ? 1 : 0;
                }
                const float byVolume = area > 0.0 ? static_cast<float>(std::abs(volume) / 3.0 / area) : 0.0f;  // 2V/A: a tube's radius
                const float byArea = static_cast<float>(area) / (6.2831853f * std::max(c.length, 1.0f));
                // long like a branch, or plainly thick: a small closed lump is a flower head or a clump of snow
                const bool woodShape = byVolume >= 6.0f || (byVolume >= 2.5f && c.length >= 6.0f * byVolume);
                // The trunk of a small tree is thinner than that, but it is what the tree stands on: a closed tube
                // that starts at the ground, stands upright and spans the model. Without it the whole tree would be
                // one piece. Decided below, once every island has been looked at.
                const float tall = c.hi.z - c.lo.z;
                const bool  trunkShape = byVolume >= 1.5f && c.length >= 150.0f && c.length >= a_params.rigidShare * diag &&
                                         c.lo.z <= mlo.z + std::clamp(0.15f * height, 10.0f, 40.0f) && tall >= 0.6f * height &&
                                         std::max(c.hi.x - c.lo.x, c.hi.y - c.lo.y) <= 0.35f * tall;
                closedTris += open * 4 <= edges.size() ? c.tris.size() : 0;
                if (open * 4 <= edges.size() && byVolume >= 0.3f * byArea) {
                    if (woodShape) {
                        c.card = false;
                        c.radius = byArea;
                        c.thickness = byVolume;
                        ++res.solidCards;
                    } else if (trunkShape) {
                        trunks.push_back({ &c, byArea, byVolume });
                        trunkTris += c.tris.size();
                    }
                }
            }
            // A trunk carries a crown: it is a small part of its tree, and most of the tree is open cards. Where the
            // model is closed tubes all over (the vines of a vine wall, a bundle of reeds), they are the plant itself
            // and stay soft.
            if (trunkTris * 5 <= tris.size() && closedTris * 2 <= tris.size()) {
                for (const auto& t : trunks) {
                    t.comp->card = false;
                    t.comp->radius = t.byArea;
                    t.comp->thickness = t.byVolume;
                    ++res.solidCards;
                }
            }
        }
        for (auto& c : comps) {
            if (!c.card) {
                c.rigid = c.fixed || c.radius >= a_params.rigidRadius || c.length >= a_params.rigidShare * diag ||
                          c.length < a_params.slender * std::max(c.radius, 1.0f);
            }
            c.kind = !c.card ? Kind::kWood : (c.fixed ? Kind::kStiff : Kind::kCard);
        }
        // Wood that is one mesh with its branches: the thin limbs are cut off as islands of their own.
        std::vector<std::uint8_t> triShared(tris.size(), 0);
        {
            std::vector<std::uint32_t> localOf(nv, kNoComp), toWelded, idx;
            std::vector<std::int32_t>  limbOfLocal;
            std::vector<V3>            pos;
            std::vector<Limb>          limbs;
            const auto                 firstComps = static_cast<std::uint32_t>(comps.size());
            // where the ground is: near the bottom of the model, and at its origin when the model stands on it
            const float ground = res.hanging ? -std::numeric_limits<float>::max()
                                             : std::max(mlo.z + std::clamp(0.15f * height, 24.0f, 40.0f), (mlo.z <= 8.0f && mhi.z > 8.0f) ? 30.0f : -1e9f);
            for (std::uint32_t ci = 0; ci < firstComps; ++ci) {
                if (!a_params.findLimbs || comps[ci].card || comps[ci].fixed || !comps[ci].rigid || comps[ci].tris.size() < 120) {
                    continue;
                }
                toWelded.clear();
                idx.clear();
                pos.clear();
                limbs.clear();
                for (const auto ti : comps[ci].tris) {
                    for (const auto v : tris[ti].v) {
                        if (localOf[v] == kNoComp) {
                            localOf[v] = static_cast<std::uint32_t>(toWelded.size());
                            toWelded.push_back(v);
                            pos.push_back(wpos[v]);
                        }
                        idx.push_back(localOf[v]);
                    }
                }
                FindLimbs(pos, idx, a_params.limbRadius, 2.0f * a_params.minFree, a_params.limbLength, a_params.minChild, ground, limbs);
                if (!limbs.empty()) {
                    limbOfLocal.assign(toWelded.size(), -1);
                    for (std::uint32_t li = 0; li < limbs.size(); ++li) {
                        for (const auto v : limbs[li].verts) {
                            limbOfLocal[v] = static_cast<std::int32_t>(li);
                        }
                    }
                    const auto                 base = static_cast<std::uint32_t>(comps.size());
                    std::vector<std::uint32_t> keepTris, keepVerts;
                    comps.resize(comps.size() + limbs.size());
                    for (std::size_t k = 0; k < comps[ci].tris.size(); ++k) {
                        // a triangle goes with the outermost limb it touches; where it also touches what that limb
                        // grows from, it is the joint
                        const auto         ti = comps[ci].tris[k];
                        const std::int32_t l[3] = { limbOfLocal[idx[k * 3]], limbOfLocal[idx[k * 3 + 1]], limbOfLocal[idx[k * 3 + 2]] };
                        std::int32_t       li = -1;
                        for (const auto x : l) {
                            if (x >= 0 && (li < 0 || limbs[x].parent == li)) {
                                li = x;
                            }
                        }
                        if (li < 0) {
                            keepTris.push_back(ti);
                            continue;
                        }
                        comps[base + li].tris.push_back(ti);
                        triComp[ti] = base + static_cast<std::uint32_t>(li);
                        triShared[ti] = (l[0] == li && l[1] == li && l[2] == li) ? 0 : 1;
                    }
                    for (std::uint32_t li = 0; li < limbs.size(); ++li) {
                        auto& lc = comps[base + li];
                        lc.limb = true;
                        lc.kind = Kind::kWood;
                        lc.parent = limbs[li].parent < 0 ? kCore : static_cast<std::int32_t>(base) + limbs[li].parent;
                        lc.ownSeam = true;
                        lc.radius = lc.thickness = limbs[li].radius;
                        lc.lo = { 1e9f, 1e9f, 1e9f };
                        lc.hi = { -1e9f, -1e9f, -1e9f };
                        V3 sum;
                        for (const auto v : limbs[li].verts) {
                            const auto w = toWelded[v];
                            const V3&  q = wpos[w];
                            lc.verts.push_back(w);
                            compOfVert[w] = base + li;
                            lc.lo = { std::min(lc.lo.x, q.x), std::min(lc.lo.y, q.y), std::min(lc.lo.z, q.z) };
                            lc.hi = { std::max(lc.hi.x, q.x), std::max(lc.hi.y, q.y), std::max(lc.hi.z, q.z) };
                            sum = sum + q;
                        }
                        for (const auto v : limbs[li].ring) {
                            lc.seam.push_back(toWelded[v]);
                        }
                        lc.centre = sum * (1.0f / static_cast<float>(std::max<std::size_t>(lc.verts.size(), 1)));
                        lc.length = Len(lc.hi - lc.lo);
                        const std::size_t step = std::max<std::size_t>(1, lc.verts.size() / 160);
                        for (std::size_t i = 0; i < lc.verts.size(); i += step) {
                            lc.probe.push_back(lc.verts[i]);
                        }
                    }
                    for (std::uint32_t v = 0; v < toWelded.size(); ++v) {
                        if (limbOfLocal[v] < 0) {
                            keepVerts.push_back(toWelded[v]);
                        }
                    }
                    auto& c = comps[ci];
                    c.tris.swap(keepTris);
                    c.verts.swap(keepVerts);
                    c.probe.clear();
                    const std::size_t step = std::max<std::size_t>(1, c.verts.size() / 160);
                    for (std::size_t i = 0; i < c.verts.size(); i += step) {
                        c.probe.push_back(c.verts[i]);
                    }
                    res.limbs += static_cast<std::uint32_t>(limbs.size());
                }
                for (const auto v : toWelded) {
                    localOf[v] = kNoComp;
                }
            }
        }
        // Vertices alone are too coarse to measure the distance to a low-poly trunk or branch, so opaque geometry
        // also gets points on its faces.
        std::vector<V3>            kpts = wpos;
        std::vector<std::uint32_t> ownerOfPoint = compOfVert;
        for (std::uint32_t ci = 0; ci < comps.size() && kpts.size() < nv + 200000u; ++ci) {
            auto& c = comps[ci];
            if (c.card) {
                continue;
            }
            for (const auto ti : c.tris) {
                const auto& t = tris[ti];
                const V3&   a = wpos[t.v[0]];
                const V3&   b = wpos[t.v[1]];
                const V3&   d = wpos[t.v[2]];
                const float edge = std::max({ Dist(a, b), Dist(b, d), Dist(a, d) });
                if (edge <= 14.0f) {
                    continue;
                }
                // thin branch tubes get dense points, big trunk faces coarse ones
                const float area = 0.5f * Len(Cross(b - a, d - a));
                const float width = 2.0f * area / edge;
                const int   n = std::clamp(static_cast<int>(std::ceil(edge / std::clamp(width, 12.0f, 28.0f))), 2, 12);
                for (int u = 0; u <= n; ++u) {
                    for (int v = 0; u + v <= n; ++v) {
                        if ((u == 0 && v == 0) || (u == n && v == 0) || (u == 0 && v == n)) {
                            continue;
                        }
                        const float fu = static_cast<float>(u) / static_cast<float>(n);
                        const float fv = static_cast<float>(v) / static_cast<float>(n);
                        c.extra.push_back(static_cast<std::uint32_t>(kpts.size()));
                        kpts.push_back(a * (1.0f - fu - fv) + b * fu + d * fv);
                        ownerOfPoint.push_back(ci);
                    }
                }
            }
        }
        KdTree tree;
        tree.Build(kpts);
        auto setLive = [&](const Comp& a_c) {
            for (const auto v : a_c.verts) {
                tree.SetLive(v);
            }
            for (const auto v : a_c.extra) {
                tree.SetLive(v);
            }
        };
        // A limb with leaves on it stays put: the leaves move one by one, as they do on any other wood, which looks
        // better than a whole branch turning with its leaves in a few lumps. A bare limb on it still moves.
        if (res.limbs) {
            std::vector<std::uint8_t> leafy(comps.size(), 0);
            for (const auto& c : comps) {
                if (c.limb) {
                    setLive(c);
                }
            }
            for (const auto& c : comps) {
                if (c.limb || c.rigid) {
                    continue;
                }
                for (const auto v : c.probe) {
                    float         d = 0.0f;
                    std::uint32_t pt = 0;
                    if (tree.Nearest(wpos[v], 16.0f, d, pt)) {
                        for (auto x = static_cast<std::int32_t>(ownerOfPoint[pt]); x >= 0 && comps[x].limb && !leafy[x]; x = comps[x].parent) {
                            leafy[x] = 1;
                        }
                    }
                }
            }
            for (std::uint32_t ci = 0; ci < comps.size(); ++ci) {
                auto& c = comps[ci];
                if (!c.limb) {
                    continue;
                }
                for (const auto v : c.verts) {
                    tree.SetDead(v);
                }
                for (const auto v : c.extra) {
                    tree.SetDead(v);
                }
                if (leafy[ci]) {
                    c.rigid = true;
                    --res.limbs;
                } else if (c.parent >= 0 && leafy[c.parent]) {
                    c.parent = kCore;
                }
            }
            for (std::uint32_t ci = 0; ci < comps.size(); ++ci) {
                if (leafy[ci]) {
                    comps[ci].limb = false;
                }
            }
        }
        for (auto& c : comps) {
            if (c.rigid) {
                c.rest = true;
                c.parent = kCore;
                ++res.rigidIslands;
                res.rigidTris += static_cast<std::uint32_t>(c.tris.size());
                setLive(c);
            }
        }
        const bool coreExists = tree.LiveCount() > 0;
        if (coreExists) {
            for (auto& c : comps) {
                if (c.rigid) {
                    continue;
                }
                for (const auto v : c.probe) {
                    float         d = 0.0f;
                    std::uint32_t pt = 0;
                    if (tree.Nearest(wpos[v], 1e9f, d, pt)) {
                        c.coreMin = std::min(c.coreMin, d);
                        c.coreMax = std::max(c.coreMax, d);
                    }
                }
            }
        }

        // An island can pass through the core's surface with none of its vertices near a point of it: a branch that
        // starts on the centre line of a wide trunk, a card standing in the bark. It grows from the core where it comes
        // out of it. Measured by distance alone such a branch was hung on whatever its tip came near, and a whole whorl
        // of boughs became one piece that turned about a point none of them starts at.
        std::vector<V3>           pierceAt(comps.size());
        std::vector<std::uint8_t> pierced(comps.size(), 0);
        for (const auto& c : comps) {
            if (c.rigid) {
                res.coreRadius = std::max(res.coreRadius, c.radius);
            }
        }
        // (trees and plants only: what comes out of a cliff or a wall hinges on that surface, step 7b)
        if (coreExists && a_params.grown) {
            struct Solid
            {
                V3 a, b, c, lo, hi;
            };
            std::vector<Solid> solid;
            for (const auto& c : comps) {
                if (!c.rigid) {
                    continue;
                }
                for (const auto ti : c.tris) {
                    Solid s{ wpos[tris[ti].v[0]], wpos[tris[ti].v[1]], wpos[tris[ti].v[2]], {}, {} };
                    s.lo = { std::min({ s.a.x, s.b.x, s.c.x }), std::min({ s.a.y, s.b.y, s.c.y }), std::min({ s.a.z, s.b.z, s.c.z }) };
                    s.hi = { std::max({ s.a.x, s.b.x, s.c.x }), std::max({ s.a.y, s.b.y, s.c.y }), std::max({ s.a.z, s.b.z, s.c.z }) };
                    solid.push_back(s);
                }
            }
            // the core's triangles in a grid of cells; a triangle too big for that is looked at every time
            const float                                                    cell = 48.0f;
            std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> cells;
            std::vector<std::uint32_t>                                     wide;
            auto cellOf = [&](float a_x) { return static_cast<std::int64_t>(std::floor(a_x / cell)); };
            auto keyOf = [](std::int64_t a_x, std::int64_t a_y, std::int64_t a_z) {
                return (static_cast<std::uint64_t>(a_x) & 0x1FFFFF) | ((static_cast<std::uint64_t>(a_y) & 0x1FFFFF) << 21) |
                       ((static_cast<std::uint64_t>(a_z) & 0x1FFFFF) << 42);
            };
            for (std::uint32_t si = 0; si < solid.size(); ++si) {
                const auto&        s = solid[si];
                const std::int64_t x0 = cellOf(s.lo.x), x1 = cellOf(s.hi.x), y0 = cellOf(s.lo.y), y1 = cellOf(s.hi.y), z0 = cellOf(s.lo.z), z1 = cellOf(s.hi.z);
                if ((x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1) > 512) {
                    wide.push_back(si);
                    continue;
                }
                for (auto x = x0; x <= x1; ++x) {
                    for (auto y = y0; y <= y1; ++y) {
                        for (auto z = z0; z <= z1; ++z) {
                            cells[keyOf(x, y, z)].push_back(si);
                        }
                    }
                }
            }
            // where the segment p-q passes through the triangle (not where the two merely touch)
            auto crosses = [](const V3& p, const V3& q, const V3& a, const V3& b, const V3& c, V3& a_out) {
                const V3    d = q - p, e1 = b - a, e2 = c - a;
                const V3    h = Cross(d, e2);
                const float det = Dot(e1, h);
                if (std::fabs(det) < 1e-7f) {
                    return false;
                }
                const float f = 1.0f / det;
                const V3    s = p - a;
                const float u = f * Dot(s, h);
                if (u < 1e-3f || u > 1.0f - 1e-3f) {
                    return false;
                }
                const V3    k = Cross(s, e1);
                const float v = f * Dot(d, k);
                if (v < 1e-3f || u + v > 1.0f - 1e-3f) {
                    return false;
                }
                const float t = f * Dot(e2, k);
                if (t < 1e-3f || t > 1.0f - 1e-3f) {
                    return false;
                }
                a_out = p + d * t;
                return true;
            };
            std::vector<std::uint32_t> seenIn(solid.size(), kNoComp), nearby;
            std::uint32_t              round = 0;
            for (std::uint32_t ci = 0; ci < comps.size() && !solid.empty(); ++ci) {
                const auto& c = comps[ci];
                if (c.rigid || c.limb || c.parent != kNone || c.tris.size() > 4000) {
                    continue;
                }
                V3            sum;
                std::uint32_t count = 0;
                for (const auto ti : c.tris) {
                    const V3 q[3] = { wpos[tris[ti].v[0]], wpos[tris[ti].v[1]], wpos[tris[ti].v[2]] };
                    const V3 lo{ std::min({ q[0].x, q[1].x, q[2].x }), std::min({ q[0].y, q[1].y, q[2].y }), std::min({ q[0].z, q[1].z, q[2].z }) };
                    const V3 hi{ std::max({ q[0].x, q[1].x, q[2].x }), std::max({ q[0].y, q[1].y, q[2].y }), std::max({ q[0].z, q[1].z, q[2].z }) };
                    const std::int64_t x0 = cellOf(lo.x), x1 = cellOf(hi.x), y0 = cellOf(lo.y), y1 = cellOf(hi.y), z0 = cellOf(lo.z), z1 = cellOf(hi.z);
                    nearby = wide;
                    ++round;
                    if ((x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1) > 4096) {
                        continue;  // a card as big as the model: left to the distance test
                    }
                    for (auto x = x0; x <= x1; ++x) {
                        for (auto y = y0; y <= y1; ++y) {
                            for (auto z = z0; z <= z1; ++z) {
                                const auto it = cells.find(keyOf(x, y, z));
                                if (it == cells.end()) {
                                    continue;
                                }
                                for (const auto si : it->second) {
                                    if (seenIn[si] != round) {
                                        seenIn[si] = round;
                                        nearby.push_back(si);
                                    }
                                }
                            }
                        }
                    }
                    for (const auto si : nearby) {
                        const auto& s = solid[si];
                        if (s.lo.x > hi.x || s.hi.x < lo.x || s.lo.y > hi.y || s.hi.y < lo.y || s.lo.z > hi.z || s.hi.z < lo.z) {
                            continue;
                        }
                        const V3 e[3] = { s.a, s.b, s.c };
                        V3       x;
                        for (int k = 0; k < 3; ++k) {
                            if (crosses(q[k], q[(k + 1) % 3], s.a, s.b, s.c, x)) {
                                sum = sum + x;
                                ++count;
                            }
                            if (crosses(e[k], e[(k + 1) % 3], q[0], q[1], q[2], x)) {
                                sum = sum + x;
                                ++count;
                            }
                        }
                    }
                }
                if (count > 0) {
                    pierced[ci] = 1;
                    pierceAt[ci] = sum * (1.0f / static_cast<float>(count));
                }
            }
        }

        // ---- 4. hang every island on its support: wood first, then fixed cards, then free cards ----
        std::vector<std::vector<std::uint32_t>> seamKids(comps.size());  // free islands welded to a fixed island
        std::vector<std::uint8_t>               hung(comps.size(), 0);
        const float                             band = std::clamp(0.15f * height, 10.0f, 40.0f);

        auto meanOf = [&](const std::vector<std::uint32_t>& a_verts) {
            V3 s;
            for (const auto v : a_verts) {
                s = s + wpos[v];
            }
            return s * (1.0f / static_cast<float>(std::max<std::size_t>(a_verts.size(), 1)));
        };
        // hang an island and every island welded to it
        auto hang = [&](std::uint32_t a_ci) {
            std::vector<std::uint32_t> stack{ a_ci };
            while (!stack.empty()) {
                const auto ci = stack.back();
                stack.pop_back();
                if (hung[ci]) {
                    continue;
                }
                hung[ci] = 1;
                setLive(comps[ci]);
                for (const auto k : seamKids[ci]) {
                    stack.push_back(k);
                }
            }
        };
        // where an island joins what it hangs on: its seam when it has one, else its points nearest the support
        auto contactPivot = [&](const Comp& a_c, float a_dist) {
            if (a_c.ownSeam) {
                return meanOf(a_c.seam);
            }
            V3            s;
            std::uint32_t n = 0;
            for (const auto v : a_c.probe) {
                float         d = 0.0f;
                std::uint32_t pt = 0;
                if (tree.Nearest(wpos[v], a_dist + 3.0f, d, pt)) {
                    s = s + wpos[v];
                    ++n;
                }
            }
            return n ? s * (1.0f / static_cast<float>(n)) : a_c.centre;
        };

        for (std::uint32_t ci = 0; ci < comps.size(); ++ci) {
            auto& c = comps[ci];
            if (c.rigid) {
                hung[ci] = 1;
                continue;
            }
            if (c.limb) {
                c.pivot = meanOf(c.seam);
                if (c.parent >= 0) {
                    seamKids[c.parent].push_back(ci);
                }
                continue;
            }
            if (c.fixed || c.seam.empty()) {
                continue;
            }
            // welded to fixed geometry: the island that owns most of the seam is the parent
            std::unordered_map<std::uint32_t, std::uint32_t> votes;
            for (const auto v : c.seam) {
                ++votes[vertInFixedTri[v] ? compOfVert[v] : kNoComp];
            }
            std::uint32_t owner = kNoComp, best = 0;
            for (const auto& [o, n] : votes) {
                if (n > best) {
                    best = n;
                    owner = o;
                }
            }
            c.pivot = meanOf(c.seam);
            if (owner == kNoComp) {
                c.ownSeam = true;  // fixed at its own root vertices: it still has to find what those sit on
            } else if (comps[owner].rigid) {
                c.parent = kCore;
                c.ownSeam = true;
            } else {
                c.parent = static_cast<std::int32_t>(owner);
                seamKids[owner].push_back(ci);
            }
        }

        for (const Kind stage : { Kind::kWood, Kind::kStiff, Kind::kCard }) {
            std::vector<std::uint32_t> pending;
            for (std::uint32_t ci = 0; ci < comps.size(); ++ci) {
                auto& c = comps[ci];
                if (c.rigid || hung[ci] || c.kind != stage || c.parent >= 0) {
                    continue;
                }
                if (c.parent == kCore) {  // welded to the core
                    hang(ci);
                    continue;
                }
                if (coreExists && (pierced[ci] || c.coreMin <= a_params.touch)) {
                    c.parent = kCore;
                    c.pivot = pierced[ci] && !c.ownSeam ? pierceAt[ci] : contactPivot(c, c.coreMin);
                    hang(ci);
                    continue;
                }
                if (res.hanging ? c.hi.z >= mhi.z - band : c.lo.z <= mlo.z + band) {
                    // stands on the ground (or hangs from the top)
                    c.parent = kCore;
                    if (!c.ownSeam) {
                        V3            s;
                        std::uint32_t n = 0;
                        const float   slice = std::max(2.0f, 0.1f * (c.hi.z - c.lo.z));
                        for (const auto v : c.verts) {
                            const float z = wpos[v].z;
                            if (res.hanging ? z >= c.hi.z - slice : z <= c.lo.z + slice) {
                                s = s + wpos[v];
                                ++n;
                            }
                        }
                        c.pivot = n ? s * (1.0f / static_cast<float>(n)) : c.centre;
                    }
                    pending.push_back(ci);  // hung after the loop, so no island counts as ground for another
                    continue;
                }
                pending.push_back(ci);
            }
            {
                std::vector<std::uint32_t> rest;
                for (const auto ci : pending) {
                    if (comps[ci].parent == kCore) {
                        hang(ci);
                    } else {
                        rest.push_back(ci);
                    }
                }
                pending.swap(rest);
            }
            if (tree.LiveCount() == 0 && !pending.empty()) {
                // nothing rigid and nothing rooted: the lowest island stands on the ground
                std::uint32_t low = pending[0];
                for (const auto ci : pending) {
                    if (res.hanging ? comps[ci].hi.z > comps[low].hi.z : comps[ci].lo.z < comps[low].lo.z) {
                        low = ci;
                    }
                }
                auto& c = comps[low];
                c.parent = kCore;
                if (!c.ownSeam) {
                    c.pivot = c.centre;
                    c.pivot.z = res.hanging ? c.hi.z : c.lo.z;
                }
                hang(low);
                pending.erase(std::find(pending.begin(), pending.end(), low));
            }
            // wood farthest from everything is a separate object, not a branch
            const float maxRadius = stage == Kind::kWood ? 100.0f : 1e5f;
            float       radius = 6.0f;
            while (!pending.empty() && radius < maxRadius) {
                bool                       progressed = false;
                std::vector<std::uint32_t> rest;
                for (const auto ci : pending) {
                    auto&         c = comps[ci];
                    float         best = radius;
                    std::uint32_t bestPt = kNoComp;
                    for (const auto v : c.ownSeam ? c.seam : c.probe) {
                        float         d = 0.0f;
                        std::uint32_t pt = 0;
                        if (tree.Nearest(wpos[v], best, d, pt)) {
                            best = d;
                            bestPt = pt;
                        }
                    }
                    if (bestPt == kNoComp) {
                        rest.push_back(ci);
                        continue;
                    }
                    const auto owner = ownerOfPoint[bestPt];
                    c.parent = (owner == kNoComp || comps[owner].rigid) ? kCore : static_cast<std::int32_t>(owner);
                    c.pivot = contactPivot(c, best);
                    hang(ci);
                    progressed = true;
                }
                pending.swap(rest);
                if (!progressed) {
                    radius *= 2.0f;
                }
            }
            for (const auto ci : pending) {
                auto& c = comps[ci];
                c.rest = true;
                c.rigid = true;
                c.parent = kCore;
                ++res.rigidIslands;
                res.rigidTris += static_cast<std::uint32_t>(c.tris.size());
                hang(ci);
            }
        }

        // A limb with leaves on it stays put: the leaves move one by one, as they do on any other wood, which looks
        // better than a whole branch turning with its leaves in a few lumps. Bare limbs on it still move.
        {
            std::vector<std::uint8_t> leafy(comps.size(), 0);
            for (const auto& c : comps) {
                if (c.limb || c.parent < 0) {
                    continue;
                }
                for (auto x = c.parent; x >= 0 && comps[x].limb && !leafy[x]; x = comps[x].parent) {
                    leafy[x] = 1;
                }
            }
            for (std::uint32_t ci = 0; ci < comps.size(); ++ci) {
                auto& c = comps[ci];
                if (c.parent >= 0 && leafy[c.parent]) {
                    c.parent = kCore;
                }
                if (leafy[ci]) {
                    c.rest = true;
                    c.rigid = true;
                    c.parent = kCore;
                    ++res.rigidIslands;
                    res.rigidTris += static_cast<std::uint32_t>(c.tris.size());
                }
            }
        }

        // ---- 5. islands lying flat on the core stay put; what hangs on them goes to the core ----
        for (std::uint32_t ci = 0; ci < comps.size(); ++ci) {
            if (comps[ci].parent >= 0) {
                comps[comps[ci].parent].kids.push_back(ci);
            }
        }
        {
            std::vector<std::uint32_t> queue;
            for (std::uint32_t ci = 0; ci < comps.size(); ++ci) {
                if (!comps[ci].rest && comps[ci].parent == kCore) {
                    queue.push_back(ci);
                }
            }
            while (!queue.empty()) {
                const auto ci = queue.back();
                queue.pop_back();
                auto& c = comps[ci];
                if (c.rest || c.parent != kCore || !coreExists || c.coreMax >= a_params.minFree) {
                    continue;
                }
                c.rest = true;
                ++res.flatDropped;
                for (const auto k : c.kids) {
                    comps[k].parent = kCore;
                    queue.push_back(k);
                }
                c.kids.clear();
            }
        }

        // ---- 6. pieces ----
        std::vector<Builder> build;
        {
            // breadth first from the core so a parent's piece exists before its islands' pieces
            std::vector<std::uint32_t> order;
            for (std::uint32_t ci = 0; ci < comps.size(); ++ci) {
                if (!comps[ci].rest && comps[ci].parent == kCore) {
                    order.push_back(ci);
                }
            }
            for (std::size_t i = 0; i < order.size(); ++i) {
                for (const auto k : comps[order[i]].kids) {
                    if (!comps[k].rest) {
                        order.push_back(k);
                    }
                }
            }
            // length of an island with everything that hangs on it, measured from its pivot
            std::vector<float> reachOf(comps.size(), 0.0f);
            for (std::size_t i = order.size(); i-- > 0;) {
                const auto ci = order[i];
                auto&      c = comps[ci];
                float      r = 0.0f;
                for (const auto v : c.probe) {
                    r = std::max(r, Dist(wpos[v], c.pivot));
                }
                for (const auto k : c.kids) {
                    if (!comps[k].rest) {
                        r = std::max(r, Dist(comps[k].pivot, c.pivot) + reachOf[k]);
                    }
                }
                reachOf[ci] = r;
            }
            std::vector<std::uint8_t> depth(comps.size(), 0);
            for (const auto ci : order) {
                auto& c = comps[ci];
                if (c.parent == kCore) {
                    if (reachOf[ci] < a_params.minFree) {
                        // too short to see: it and everything on it stays put
                        std::vector<std::uint32_t> stack{ ci };
                        while (!stack.empty()) {
                            const auto x = stack.back();
                            stack.pop_back();
                            comps[x].rest = true;
                            for (const auto k : comps[x].kids) {
                                stack.push_back(k);
                            }
                        }
                        ++res.flatDropped;
                        continue;
                    }
                    c.piece = static_cast<std::int32_t>(build.size());
                    depth[ci] = 1;
                    Builder b;
                    b.kind = c.kind;
                    b.pivot = c.pivot;
                    b.thickness = c.thickness;
                    b.comps.push_back(ci);
                    b.seam = c.seam;
                    for (const auto v : c.probe) {
                        b.ownReach = std::max(b.ownReach, Dist(wpos[v], c.pivot));
                    }
                    build.push_back(std::move(b));
                    continue;
                }
                auto& p = comps[c.parent];
                if (p.rest || p.piece < 0) {
                    c.rest = true;
                    continue;
                }
                // a fixed root too small to see is no stem: the leaf on it is the piece
                if (build[p.piece].parent < 0 && build[p.piece].kind == Kind::kStiff && c.kind == Kind::kCard &&
                    build[p.piece].ownReach < a_params.minFree) {
                    build[p.piece].kind = Kind::kCard;
                }
                const bool ownPiece = build[p.piece].parent < 0 && reachOf[ci] >= a_params.minChild &&
                                      (c.limb || (c.kind == Kind::kCard && static_cast<int>(build[p.piece].kind) > static_cast<int>(c.kind)));
                if (ownPiece) {
                    c.piece = static_cast<std::int32_t>(build.size());
                    depth[ci] = 2;
                    Builder b;
                    b.parent = p.piece;
                    b.kind = c.kind;
                    b.pivot = c.pivot;
                    b.thickness = c.thickness;
                    b.comps.push_back(ci);
                    b.seam = c.seam;
                    build.push_back(std::move(b));
                } else {
                    c.piece = p.piece;
                    depth[ci] = depth[c.parent];
                    build[p.piece].comps.push_back(ci);
                    if (build[p.piece].parent < 0 && static_cast<int>(c.kind) > static_cast<int>(build[p.piece].kind)) {
                        build[p.piece].kind = c.kind;
                    }
                }
            }
        }
        for (auto& b : build) {
            b.zmin = 1e9f;
            b.tris = 0;
            for (const auto ci : b.comps) {
                b.tris += static_cast<std::uint32_t>(comps[ci].tris.size());
                b.zmin = std::min(b.zmin, comps[ci].lo.z);
            }
        }

        auto mergeInto = [&](std::uint32_t a_dst, std::uint32_t a_src) {
            auto& d = build[a_dst];
            auto& s = build[a_src];
            const float wd = static_cast<float>(std::max(d.tris, 1u)), ws = static_cast<float>(std::max(s.tris, 1u));
            d.pivot = (d.pivot * wd + s.pivot * ws) * (1.0f / (wd + ws));
            d.comps.insert(d.comps.end(), s.comps.begin(), s.comps.end());
            d.seam.insert(d.seam.end(), s.seam.begin(), s.seam.end());
            d.tris += s.tris;
            d.zmin = std::min(d.zmin, s.zmin);
            d.thickness = std::max(d.thickness, s.thickness);
            if (static_cast<int>(s.kind) > static_cast<int>(d.kind)) {
                d.kind = s.kind;
            }
            s.dead = true;
            for (auto& o : build) {
                if (!o.dead && o.parent == static_cast<std::int32_t>(a_src)) {
                    o.parent = static_cast<std::int32_t>(a_dst);
                }
            }
        };

        // out of reach: leave alone (first-level pieces take their children with them)
        if (!res.hanging) {
            std::vector<float> treeZmin(build.size());
            for (std::size_t i = 0; i < build.size(); ++i) {
                treeZmin[i] = build[i].zmin;
            }
            for (std::size_t i = 0; i < build.size(); ++i) {
                if (build[i].parent >= 0) {
                    treeZmin[build[i].parent] = std::min(treeZmin[build[i].parent], build[i].zmin);
                }
            }
            for (std::size_t i = 0; i < build.size(); ++i) {
                if (build[i].parent < 0 && treeZmin[i] > mlo.z + a_params.reach) {
                    build[i].dead = true;
                    ++res.highDropped;
                }
            }
            for (auto& b : build) {
                if (b.parent >= 0 && build[b.parent].dead) {
                    b.dead = true;
                }
            }
        }

        // too many children on one piece: merge the closest pairs
        {
            std::vector<std::vector<std::uint32_t>> kidsOf(build.size());
            for (std::uint32_t i = 0; i < build.size(); ++i) {
                if (!build[i].dead && build[i].parent >= 0) {
                    kidsOf[build[i].parent].push_back(i);
                }
            }
            for (auto& kids : kidsOf) {
                // coarse pass for very large sets, then exact closest-pair merging
                float cell = 12.0f;
                while (kids.size() > 64) {
                    std::unordered_map<std::uint64_t, std::uint32_t> cells;
                    std::vector<std::uint32_t>                       keep;
                    for (const auto k : kids) {
                        const V3&           p = build[k].pivot;
                        const std::uint64_t key = (static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(p.x / cell))) & 0x1FFFFF) |
                                                  ((static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(p.y / cell))) & 0x1FFFFF) << 21) |
                                                  ((static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(p.z / cell))) & 0x1FFFFF) << 42);
                        auto [it, isNew] = cells.try_emplace(key, k);
                        if (isNew) {
                            keep.push_back(k);
                        } else {
                            mergeInto(it->second, k);
                        }
                    }
                    kids.swap(keep);
                    cell *= 1.5f;
                }
                while (kids.size() > a_params.maxChildren) {
                    float       best = 1e18f;
                    std::size_t bi = 0, bj = 1;
                    for (std::size_t i = 0; i < kids.size(); ++i) {
                        for (std::size_t j = i + 1; j < kids.size(); ++j) {
                            const float d = Dist(build[kids[i]].pivot, build[kids[j]].pivot);
                            if (d < best) {
                                best = d;
                                bi = i;
                                bj = j;
                            }
                        }
                    }
                    mergeInto(kids[bi], kids[bj]);
                    kids.erase(kids.begin() + static_cast<std::ptrdiff_t>(bj));
                }
            }
        }

        // too many first-level pieces: merge neighbours of the same kind, in wider and wider cells
        {
            auto countTop = [&]() {
                std::uint32_t n = 0;
                for (const auto& b : build) {
                    n += (!b.dead && b.parent < 0) ? 1 : 0;
                }
                return n;
            };
            float cell = 20.0f;
            while (countTop() > a_params.maxPieces && cell < 600.0f) {
                std::unordered_map<std::uint64_t, std::uint32_t> cells;
                for (std::uint32_t i = 0; i < build.size(); ++i) {
                    auto& b = build[i];
                    if (b.dead || b.parent >= 0) {
                        continue;
                    }
                    const std::uint64_t key = (static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(b.pivot.x / cell))) & 0xFFFFF) |
                                              ((static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(b.pivot.y / cell))) & 0xFFFFF) << 20) |
                                              ((static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(b.pivot.z / cell))) & 0xFFFFF) << 40) |
                                              (static_cast<std::uint64_t>(b.kind) << 60);
                    auto [it, isNew] = cells.try_emplace(key, i);
                    if (!isNew) {
                        mergeInto(it->second, i);
                    }
                }
                res.mergeDist = cell;
                cell *= 1.5f;
            }
        }

        // ---- 7. final piece data ----
        std::vector<std::int32_t> finalOf(build.size(), -1);
        for (int pass = 0; pass < 2; ++pass) {  // parents first
            for (std::uint32_t i = 0; i < build.size(); ++i) {
                const auto& b = build[i];
                if (b.dead || (pass == 0) != (b.parent < 0) || res.pieces.size() >= 32000) {
                    continue;
                }
                if (b.parent >= 0 && finalOf[b.parent] < 0) {
                    continue;
                }
                finalOf[i] = static_cast<std::int32_t>(res.pieces.size());
                Piece p;
                p.parent = b.parent >= 0 ? finalOf[b.parent] : -1;
                p.kind = b.kind;
                p.pivot = b.pivot;
                p.zmin = b.zmin;
                p.thickness = b.kind == Kind::kWood ? b.thickness : 0.0f;
                p.triCount = b.tris;
                res.pieces.push_back(std::move(p));
            }
        }
        // length, bounds and contact points of a piece from its triangles; its axis and anchor too when asked
        std::vector<std::uint32_t> vstamp(nv, kNoComp);
        std::uint32_t              ownStamp = 0;
        auto finish = [&](Piece& p, const std::vector<std::uint32_t>& a_tris, const std::vector<std::uint32_t>* a_seam, bool a_shape) {
            // own vertices (seam vertices included: they are part of the piece's triangles)
            ++ownStamp;
            std::vector<std::uint32_t> verts;
            for (const auto ti : a_tris) {
                for (const auto v : tris[ti].v) {
                    if (vstamp[v] != ownStamp) {
                        vstamp[v] = ownStamp;
                        verts.push_back(v);
                    }
                }
            }
            p.samples.clear();
            p.boundRadius = 0.0f;
            if (verts.empty()) {
                return;
            }
            std::vector<float> dist(verts.size());
            float              farthest = 0.0f;
            V3                 lo{ 1e9f, 1e9f, 1e9f }, hi{ -1e9f, -1e9f, -1e9f };
            for (std::size_t k = 0; k < verts.size(); ++k) {
                const V3& q = wpos[verts[k]];
                dist[k] = Dist(q, p.pivot);
                farthest = std::max(farthest, dist[k]);
                lo = { std::min(lo.x, q.x), std::min(lo.y, q.y), std::min(lo.z, q.z) };
                hi = { std::max(hi.x, q.x), std::max(hi.y, q.y), std::max(hi.z, q.z) };
            }
            p.length = farthest;
            if (a_shape) {
                // axis: from the pivot to the farthest third of the piece
                V3    tip;
                float tipN = 0.0f;
                for (std::size_t k = 0; k < verts.size(); ++k) {
                    if (dist[k] >= 0.6f * farthest) {
                        tip = tip + wpos[verts[k]];
                        tipN += 1.0f;
                    }
                }
                V3 axis = tipN > 0.0f ? tip * (1.0f / tipN) - p.pivot : V3{};
                if (Len(axis) < 1e-3f) {
                    axis = { 0.0f, 0.0f, res.hanging ? -1.0f : 1.0f };
                }
                p.axis = axis * (1.0f / Len(axis));
                // how wide the anchor is: seam vertices when welded, else the vertices nearest the pivot along the axis
                float sum = 0.0f, n = 0.0f, hmax = 0.0f;
                for (const auto v : verts) {
                    hmax = std::max(hmax, Dot(wpos[v] - p.pivot, p.axis));
                }
                auto add = [&](std::uint32_t v) {
                    const V3 d = wpos[v] - p.pivot;
                    const V3 perp = d - p.axis * Dot(d, p.axis);
                    sum += Dot(perp, perp);
                    n += 1.0f;
                };
                if (a_seam && !a_seam->empty()) {
                    for (const auto v : *a_seam) {
                        add(v);
                    }
                } else {
                    for (const auto v : verts) {
                        if (Dot(wpos[v] - p.pivot, p.axis) <= 0.15f * hmax) {
                            add(v);
                        }
                    }
                }
                p.anchorRadius = n > 0.0f ? std::sqrt(sum / n) : 0.0f;
                p.shear = p.anchorRadius > 0.3f * std::max(p.length, 1.0f);
                p.reach = hmax;
            }
            p.boundCenter = (lo + hi) * 0.5f;
            for (const auto v : verts) {
                p.boundRadius = std::max(p.boundRadius, Dist(wpos[v], p.boundCenter));
            }
            p.treeBoundCenter = p.boundCenter;
            p.treeBoundRadius = p.boundRadius;

            // contact points: a lattice over the triangles, thinned by farthest point sampling
            std::vector<V3> cand;
            for (const auto ti : a_tris) {
                const auto& t = tris[ti];
                const V3&   a = wpos[t.v[0]];
                const V3&   bb = wpos[t.v[1]];
                const V3&   c = wpos[t.v[2]];
                const float edge = std::max({ Dist(a, bb), Dist(bb, c), Dist(a, c) });
                const int   n = std::clamp(static_cast<int>(std::ceil(edge / 22.0f)), 1, 5);
                for (int u = 0; u <= n; ++u) {
                    for (int v = 0; u + v <= n; ++v) {
                        const float fu = static_cast<float>(u) / static_cast<float>(n);
                        const float fv = static_cast<float>(v) / static_cast<float>(n);
                        cand.push_back(a * (1.0f - fu - fv) + bb * fu + c * fv);
                    }
                }
            }
            if (cand.size() > 6000) {
                const std::size_t step = cand.size() / 3000;
                std::vector<V3>   thin;
                for (std::size_t k = 0; k < cand.size(); k += step) {
                    thin.push_back(cand[k]);
                }
                cand.swap(thin);
            }
            if (!cand.empty()) {
                std::vector<float> dmin(cand.size(), 1e18f);
                std::size_t        cur = 0;
                float              best = -1.0f;
                for (std::size_t k = 0; k < cand.size(); ++k) {
                    const float d = Dist(cand[k], p.pivot);
                    if (d > best) {
                        best = d;
                        cur = k;
                    }
                }
                while (p.samples.size() < a_params.maxSamples) {
                    p.samples.push_back(cand[cur]);
                    float       far2 = -1.0f;
                    std::size_t next = cur;
                    for (std::size_t k = 0; k < cand.size(); ++k) {
                        dmin[k] = std::min(dmin[k], Dist(cand[k], cand[cur]));
                        if (dmin[k] > far2) {
                            far2 = dmin[k];
                            next = k;
                        }
                    }
                    if (far2 < 9.0f) {
                        break;
                    }
                    cur = next;
                }
                float sum = 0.0f;
                for (std::size_t a = 0; a < p.samples.size(); ++a) {
                    float nn = 1e18f;
                    for (std::size_t c = 0; c < p.samples.size(); ++c) {
                        if (a != c) {
                            nn = std::min(nn, Dist(p.samples[a], p.samples[c]));
                        }
                    }
                    sum += nn;
                }
                p.sampleRadius = p.samples.size() > 1 ? std::clamp(0.55f * sum / static_cast<float>(p.samples.size()), 6.0f, 24.0f)
                                                      : std::clamp(0.5f * p.length, 6.0f, 24.0f);
            }
        };
        auto markShared = [&](std::uint32_t ti) {
            const auto& t = tris[ti];
            auto&       shared = res.sharedOfTri[t.src];
            if (shared.empty()) {
                shared.assign(res.pieceOfTri[t.src].size(), 0);
            }
            shared[t.local] = 1;
        };

        std::vector<std::vector<std::uint32_t>> ptris(res.pieces.size());
        // A limb that is an island of its own (not cut off a trunk, so no radius measured where it starts) bent as far
        // as a thumb-thick twig: the leg-thick limb of a fallen pine (treepineforestlog01, radius 5 to 6) swung like
        // its twig cards. Its radius near the base: the median distance of its first third from the line through it.
        // A spray of thin twigs is wide there too but encloses almost no volume, so the radius may not pass twice its
        // 2V/A (the radius of a tube; two thirds of the base radius on a tapering limb). Only a limb thicker than the
        // one that bends fully gets it: thinner wood bends as before.
        std::vector<std::uint32_t> limbStamp(nv, kNoComp);
        std::uint32_t              limbRound = 0;
        auto looseLimb = [&](Piece& p, const std::vector<std::uint32_t>& a_tris) {
            constexpr float kFullBend = 2.5f;  // Foliage's kWoodRadius
            if (p.kind != Kind::kWood || p.thickness > 0.0f) {
                return;
            }
            ++limbRound;
            std::vector<std::uint32_t> verts;
            std::vector<std::pair<std::array<std::uint32_t, 3>, std::uint32_t>> own;  // sorted corners (to find copies), triangle
            for (const auto ti : a_tris) {
                const auto& t = tris[ti];
                if (t.card) {
                    continue;
                }
                std::array<std::uint32_t, 3> s{ t.v[0], t.v[1], t.v[2] };
                std::sort(s.begin(), s.end());
                own.push_back({ s, ti });
                for (const auto v : t.v) {
                    if (limbStamp[v] != limbRound) {
                        limbStamp[v] = limbRound;
                        verts.push_back(v);
                    }
                }
            }
            if (verts.size() < 12 || own.size() < 12) {
                return;
            }
            float span = 0.0f;
            V3    centre;
            for (const auto v : verts) {
                span = std::max(span, Dist(wpos[v], p.pivot));
                centre = centre + wpos[v];
            }
            centre = centre * (1.0f / static_cast<float>(verts.size()));
            std::vector<V3> base;
            for (const auto v : verts) {
                if (Dist(wpos[v], p.pivot) <= 0.35f * span) {
                    base.push_back(wpos[v]);
                }
            }
            if (base.size() < 6) {
                return;
            }
            V3 mid;
            for (const auto& q : base) {
                mid = mid + q;
            }
            mid = mid * (1.0f / static_cast<float>(base.size()));
            double cov[3][3]{};
            for (const auto& q : base) {
                const double d[3] = { q.x - mid.x, q.y - mid.y, q.z - mid.z };
                for (int r = 0; r < 3; ++r) {
                    for (int c = 0; c < 3; ++c) {
                        cov[r][c] += d[r] * d[c];
                    }
                }
            }
            V3 dir = p.axis;
            for (int it = 0; it < 24; ++it) {
                const V3 next{ static_cast<float>(cov[0][0] * dir.x + cov[0][1] * dir.y + cov[0][2] * dir.z),
                    static_cast<float>(cov[1][0] * dir.x + cov[1][1] * dir.y + cov[1][2] * dir.z),
                    static_cast<float>(cov[2][0] * dir.x + cov[2][1] * dir.y + cov[2][2] * dir.z) };
                const float n = Len(next);
                if (n < 1e-6f) {
                    break;
                }
                dir = next * (1.0f / n);
            }
            std::vector<float> off;
            off.reserve(base.size());
            for (const auto& q : base) {
                const V3 d = q - mid;
                off.push_back(Len(d - dir * Dot(d, dir)));
            }
            std::nth_element(off.begin(), off.begin() + static_cast<std::ptrdiff_t>(off.size() / 2), off.end());
            const float radius = off[off.size() / 2];
            // the same triangle twice (a back side, a second copy) counts once
            std::sort(own.begin(), own.end());
            own.erase(std::unique(own.begin(), own.end(), [](const auto& x, const auto& y) { return x.first == y.first; }), own.end());
            double volume = 0.0, area = 0.0;
            for (const auto& [key, ti] : own) {
                const auto& t = tris[ti];
                const V3    a = wpos[t.v[0]] - centre, b2 = wpos[t.v[1]] - centre, d = wpos[t.v[2]] - centre;
                volume += static_cast<double>(Dot(a, Cross(b2, d)));
                area += 0.5 * static_cast<double>(Len(Cross(b2 - a, d - a)));
            }
            if (area <= 0.0) {
                return;
            }
            const float tube = static_cast<float>(std::abs(volume) / 3.0 / area);  // 2V/A
            const float thick = std::min(radius, 2.0f * tube);
            if (thick > kFullBend) {
                p.thickness = thick;
                p.loose = true;
                ++res.looseLimbs;
            }
        };

        std::vector<std::uint8_t>               welded(res.pieces.size(), 0);  // a limb: one mesh with what it grows from
        for (std::uint32_t i = 0; i < build.size(); ++i) {
            if (finalOf[i] < 0) {
                continue;
            }
            const auto& b = build[i];
            auto&       list = ptris[finalOf[i]];
            for (const auto ci : b.comps) {
                for (const auto ti : comps[ci].tris) {
                    const auto& t = tris[ti];
                    res.pieceOfTri[t.src][t.local] = static_cast<std::int16_t>(finalOf[i]);
                    if (triShared[ti]) {
                        markShared(ti);
                        welded[finalOf[i]] = 1;
                    }
                    list.push_back(ti);
                }
            }
            res.pieceTris += b.tris;
            finish(res.pieces[finalOf[i]], list, &b.seam, true);
            looseLimb(res.pieces[finalOf[i]], list);
        }

        // ---- 7a. Ground cover: a card lying flat on the ground (a clover mat) does not swing about one of its ends
        // like a door. It shears about the ground as grass does: what lies on the ground stays, what stands up leans.
        if (a_params.groundCover && !res.hanging) {
            for (std::size_t i = 0; i < res.pieces.size(); ++i) {
                auto& p = res.pieces[i];
                if (p.parent >= 0 || welded[i] || p.kind == Kind::kWood || ptris[i].empty()) {
                    continue;
                }
                V3 lo{ 1e9f, 1e9f, 1e9f }, hi{ -1e9f, -1e9f, -1e9f };
                for (const auto ti : ptris[i]) {
                    for (const auto v : tris[ti].v) {
                        const V3& q = wpos[v];
                        lo = { std::min(lo.x, q.x), std::min(lo.y, q.y), std::min(lo.z, q.z) };
                        hi = { std::max(hi.x, q.x), std::max(hi.y, q.y), std::max(hi.z, q.z) };
                    }
                }
                const float up = hi.z - lo.z, wide = std::max(hi.x - lo.x, hi.y - lo.y);
                if (up > 20.0f || up > 0.25f * wide || lo.z > res.zmin + 12.0f) {
                    continue;
                }
                p.pivot = { 0.5f * (lo.x + hi.x), 0.5f * (lo.y + hi.y), lo.z };
                p.axis = { 0.0f, 0.0f, 1.0f };
                finish(p, ptris[i], nullptr, false);
                p.shear = true;
                p.anchorRadius = 0.5f * wide;
                p.reach = up;
                ++res.groundFlat;
            }
        }

        // ---- 7b. Roots out of a dirt cliff, vines out of a wall: a piece that passes through the model's own rock or
        // soil along a wide line. Turning it about a point would slide it through that surface, so it hinges on the
        // surface instead: it shears along the surface, and what lies on the surface stays where it is.
        std::vector<std::uint8_t> hingedPiece(res.pieces.size(), 0);
        struct Wall
        {
            V3 a, b, c, n, lo, hi;
            std::uint16_t source;
        };
        std::vector<Wall> wall;  // the model's own solid surface: what is neither a card nor part of a piece
        // how far a point is from that surface (a_limit: farther than this is not looked for)
        auto wallDistance = [&](const V3& a_point, float a_limit, const Wall** nearest = nullptr) {
            float best = a_limit;
            for (const auto& w : wall) {
                if (w.lo.x > a_point.x + best || w.hi.x < a_point.x - best || w.lo.y > a_point.y + best || w.hi.y < a_point.y - best ||
                    w.lo.z > a_point.z + best || w.hi.z < a_point.z - best) {
                    continue;
                }
                // the closest point of the triangle: on its face, or on one of its edges
                const float d = Dot(a_point - w.a, w.n);
                const V3    q = a_point - w.n * d;
                const V3    c[3] = { w.a, w.b, w.c };
                bool        inside = true;
                for (int k = 0; k < 3 && inside; ++k) {
                    inside = Dot(Cross(c[(k + 1) % 3] - c[k], q - c[k]), w.n) >= 0.0f;
                }
                float dist = std::fabs(d);
                if (!inside) {
                    dist = 1e9f;
                    for (int k = 0; k < 3; ++k) {
                        const V3    e = c[(k + 1) % 3] - c[k];
                        const float f = std::clamp(Dot(a_point - c[k], e) / std::max(Dot(e, e), 1e-9f), 0.0f, 1.0f);
                        dist = std::min(dist, Len(a_point - (c[k] + e * f)));
                    }
                }
                if (dist < best) {
                    best = dist;
                    if (nearest) {
                        *nearest = &w;
                    }
                }
            }
            return best;
        };
        if (a_params.hinge) {
            for (const auto& t : tris) {
                if (t.card || res.pieceOfTri[t.src][t.local] >= 0) {
                    continue;
                }
                Wall        w{ wpos[t.v[0]], wpos[t.v[1]], wpos[t.v[2]], {}, {}, {}, t.src };
                const V3    n = Cross(w.b - w.a, w.c - w.a);
                const float l = Len(n);
                if (l < 1e-4f) {
                    continue;
                }
                w.n = n * (1.0f / l);
                w.lo = { std::min({ w.a.x, w.b.x, w.c.x }), std::min({ w.a.y, w.b.y, w.c.y }), std::min({ w.a.z, w.b.z, w.c.z }) };
                w.hi = { std::max({ w.a.x, w.b.x, w.c.x }), std::max({ w.a.y, w.b.y, w.c.y }), std::max({ w.a.z, w.b.z, w.c.z }) };
                wall.push_back(w);
            }
            // where the segment p-q passes through the triangle (not where the two merely touch)
            auto pierce = [](const V3& p, const V3& q, const V3& a, const V3& b, const V3& c, V3& a_out) {
                const V3    d = q - p, e1 = b - a, e2 = c - a;
                const V3    h = Cross(d, e2);
                const float det = Dot(e1, h);
                if (std::fabs(det) < 1e-7f) {
                    return false;
                }
                const float f = 1.0f / det;
                const V3    s = p - a;
                const float u = f * Dot(s, h);
                if (u < 1e-3f || u > 1.0f - 1e-3f) {
                    return false;
                }
                const V3    k = Cross(s, e1);
                const float v = f * Dot(d, k);
                if (v < 1e-3f || u + v > 1.0f - 1e-3f) {
                    return false;
                }
                const float t = f * Dot(e2, k);
                if (t < 1e-3f || t > 1.0f - 1e-3f) {
                    return false;
                }
                a_out = p + d * t;
                return true;
            };
            std::vector<std::uint32_t> close;
            std::vector<V3>            cuts;
            for (std::size_t i = 0; i < res.pieces.size() && !wall.empty(); ++i) {
                auto& p = res.pieces[i];
                if (p.parent >= 0 || welded[i] || ptris[i].empty()) {
                    continue;
                }
                V3 lo{ 1e9f, 1e9f, 1e9f }, hi{ -1e9f, -1e9f, -1e9f };
                for (const auto ti : ptris[i]) {
                    for (const auto v : tris[ti].v) {
                        const V3& q = wpos[v];
                        lo = { std::min(lo.x, q.x), std::min(lo.y, q.y), std::min(lo.z, q.z) };
                        hi = { std::max(hi.x, q.x), std::max(hi.y, q.y), std::max(hi.z, q.z) };
                    }
                }
                close.clear();
                for (std::uint32_t w = 0; w < wall.size(); ++w) {
                    const auto& r = wall[w];
                    if (r.lo.x <= hi.x && r.hi.x >= lo.x && r.lo.y <= hi.y && r.hi.y >= lo.y && r.lo.z <= hi.z && r.hi.z >= lo.z) {
                        close.push_back(w);
                    }
                }
                if (close.empty() || ptris[i].size() * close.size() > 3000000) {
                    continue;
                }
                cuts.clear();
                V3 nsum;
                for (const auto ti : ptris[i]) {
                    const V3 q[3] = { wpos[tris[ti].v[0]], wpos[tris[ti].v[1]], wpos[tris[ti].v[2]] };
                    const V3 tlo{ std::min({ q[0].x, q[1].x, q[2].x }), std::min({ q[0].y, q[1].y, q[2].y }), std::min({ q[0].z, q[1].z, q[2].z }) };
                    const V3 thi{ std::max({ q[0].x, q[1].x, q[2].x }), std::max({ q[0].y, q[1].y, q[2].y }), std::max({ q[0].z, q[1].z, q[2].z }) };
                    for (const auto w : close) {
                        const auto& r = wall[w];
                        if (r.lo.x > thi.x || r.hi.x < tlo.x || r.lo.y > thi.y || r.hi.y < tlo.y || r.lo.z > thi.z || r.hi.z < tlo.z) {
                            continue;
                        }
                        const V3 e[3] = { r.a, r.b, r.c };
                        V3       x;
                        for (int k = 0; k < 3; ++k) {
                            if (pierce(q[k], q[(k + 1) % 3], r.a, r.b, r.c, x)) {
                                cuts.push_back(x);
                                nsum = nsum + r.n;
                            }
                            if (pierce(e[k], e[(k + 1) % 3], q[0], q[1], q[2], x)) {
                                cuts.push_back(x);
                                nsum = nsum + r.n;
                            }
                        }
                    }
                }
                // on a tree the surface must face one way where the piece passes through it (not a card around a trunk)
                const float nlen = Len(nsum);
                if (cuts.size() < 6 || nlen < (a_params.grown ? 0.6f : 0.15f) * static_cast<float>(cuts.size())) {
                    continue;
                }
                const V3 n = nsum * (1.0f / nlen);
                V3       mid;
                for (const auto& x : cuts) {
                    mid = mid + x;
                }
                mid = mid * (1.0f / static_cast<float>(cuts.size()));
                float spread = 0.0f;
                for (const auto& x : cuts) {
                    const V3 d = x - mid;
                    const V3 perp = d - n * Dot(d, n);
                    spread += Dot(perp, perp);
                }
                spread = std::sqrt(spread / static_cast<float>(cuts.size()));
                float out = 0.0f, in = 0.0f;
                for (const auto ti : ptris[i]) {
                    for (const auto v : tris[ti].v) {
                        const float d = Dot(wpos[v] - mid, n);
                        out = std::max(out, d);
                        in = std::max(in, -d);
                    }
                }
                // A narrow crossing (a branch into its trunk) turns about its pivot as before. So does, on a tree, a
                // piece that only just enters the surface (a bough card on a trunk): only what is buried deep slides.
                if (spread < 0.3f * std::max(out, 1.0f) || (a_params.grown && (in < 30.0f || in < 0.4f * out))) {
                    continue;
                }
                p.pivot = mid;
                p.axis = n;
                finish(p, ptris[i], nullptr, false);
                p.shear = true;
                p.anchorRadius = spread;
                p.reach = out;
                p.hinged = true;
                hingedPiece[i] = 1;
                ++res.hinged;
            }
        }

        // ---- 8. a strand that hangs is cut into a chain of segments, so it bends along its length ----
        if (a_params.segments > 1) {
            const std::size_t          first = res.pieces.size();
            std::vector<std::uint8_t>  chained(first, 0);
            std::vector<float>         tlo, thi, ext;
            std::vector<std::int32_t>  segOf;
            std::vector<std::uint32_t> count;
            std::vector<std::uint8_t>  wholeCard;                                      // per triangle of a bough: its island goes with one segment
            std::unordered_map<std::uint32_t, std::pair<float, float>> span;      // per island of a bough: from where to where along it
            for (std::size_t i = 0; i < first && res.pieces.size() + a_params.segments < 4000; ++i) {
                // A long bough of a tree bends along its length too. As one piece hinged at the trunk it turns only the
                // few degrees that take it out of a body's way, which on a bough 400 long is hard to see. Its needle
                // and leaf cards are islands of their own: each goes wholeCard with one segment, so none is drawn twice.
                const bool bough = a_params.boughSegment > 0.0f && a_params.grown && !res.hanging && coreExists && res.pieces[i].parent < 0 &&
                                   res.pieces[i].kind == Kind::kCard && !res.pieces[i].shear && !hingedPiece[i] &&
                                   res.pieces[i].length >= 2.0f * a_params.boughSegment;
                if (res.pieces[i].kind == Kind::kWood || (!bough && res.pieces[i].axis.z > -0.7f) || ptris[i].size() < 6) {
                    continue;
                }
                const V3   pivot = res.pieces[i].pivot;
                const V3   axis = res.pieces[i].axis;
                const auto list = ptris[i];
                tlo.assign(list.size(), 0.0f);
                thi.assign(list.size(), 0.0f);
                ext.assign(list.size(), 0.0f);
                float hmax = 0.0f;
                for (std::size_t k = 0; k < list.size(); ++k) {
                    const auto& t = tris[list[k]];
                    const float h0 = Dot(wpos[t.v[0]] - pivot, axis), h1 = Dot(wpos[t.v[1]] - pivot, axis), h2 = Dot(wpos[t.v[2]] - pivot, axis);
                    tlo[k] = std::min({ h0, h1, h2 });
                    thi[k] = std::max({ h0, h1, h2 });
                    ext[k] = thi[k] - tlo[k];
                    hmax = std::max(hmax, thi[k]);
                }
                // a segment must be longer than the triangles it is made of
                const auto nth = ext.begin() + static_cast<std::ptrdiff_t>((ext.size() * 9) / 10);
                std::nth_element(ext.begin(), nth, ext.end());
                const float big = *nth;
                int         n = static_cast<int>(std::min(static_cast<float>(a_params.segments), hmax / std::max(a_params.segmentMin, 1.25f * big)));
                float       segLen = 0.0f;
                wholeCard.assign(list.size(), 0);
                span.clear();
                if (bough) {
                    n = std::min(4, static_cast<int>(hmax / a_params.boughSegment));
                    for (std::size_t k = 0; k < list.size(); ++k) {  // how far along the bough each island reaches
                        auto& sp = span.try_emplace(triComp[list[k]], tlo[k], thi[k]).first->second;
                        sp.first = std::min(sp.first, tlo[k]);
                        sp.second = std::max(sp.second, thi[k]);
                    }
                }
                for (; n >= 2; --n) {
                    segLen = hmax / static_cast<float>(n);
                    segOf.assign(list.size(), 0);
                    count.assign(static_cast<std::size_t>(n), 0);
                    for (std::size_t k = 0; k < list.size(); ++k) {
                        // a triangle across a cut goes with the segment below the cut
                        segOf[k] = std::clamp(static_cast<std::int32_t>(std::floor(thi[k] / segLen - 1e-3f)), 0, n - 1);
                        if (bough) {
                            // ... but a card of a bough goes wholeCard with the segment its middle is in
                            const auto& sp = span[triComp[list[k]]];
                            wholeCard[k] = sp.second - sp.first <= 1.25f * segLen ? 1 : 0;
                            if (wholeCard[k]) {
                                segOf[k] = std::clamp(static_cast<std::int32_t>(std::floor(0.5f * (sp.first + sp.second) / segLen)), 0, n - 1);
                            }
                        }
                        ++count[segOf[k]];
                    }
                    if (std::ranges::all_of(count, [](std::uint32_t c) { return c >= 2; })) {
                        break;
                    }
                }
                if (n < 2) {
                    continue;
                }
                // Its triangles allow far fewer segments than its length and the setting ask for: where the card can
                // be cut instead (step 8b, same conditions), that gives the segments asked for.
                if (!bough && a_params.subdivide > 0 && !welded[i] && list.size() <= 2000 &&
                    (hingedPiece[i] || a_params.subdivide >= 2 || !a_params.grown || res.hanging)) {
                    const int want = static_cast<int>(std::min(static_cast<float>(a_params.segments), hmax / std::max(a_params.segmentMin, 1.0f)));
                    if (n * 2 <= want && std::ranges::all_of(list, [&](std::uint32_t ti) { return a_sources[tris[ti].src].canSplit; })) {
                        continue;
                    }
                }
                chained[i] = 1;
                std::vector<std::int32_t>               indexOf(static_cast<std::size_t>(n), static_cast<std::int32_t>(i));
                std::vector<std::vector<std::uint32_t>> segTris(static_cast<std::size_t>(n));
                for (std::size_t k = 0; k < list.size(); ++k) {
                    segTris[segOf[k]].push_back(list[k]);
                }
                for (int sgm = 1; sgm < n; ++sgm) {
                    const float cut = segLen * static_cast<float>(sgm);
                    Piece       q;
                    q.parent = indexOf[sgm - 1];
                    q.kind = res.pieces[i].kind;
                    q.chain = true;
                    q.hinged = res.pieces[i].hinged;
                    q.shear = res.pieces[i].shear;
                    q.axis = axis;
                    q.anchorRadius = res.pieces[i].anchorRadius;
                    q.zmin = res.pieces[i].zmin;
                    q.reach = hmax - cut;
                    // its pivot: the middle of the strand where it is cut
                    V3    sum;
                    float cnt = 0.0f;
                    for (std::size_t k = 0; k < list.size(); ++k) {
                        if (tlo[k] < cut + 0.15f * segLen && thi[k] > cut - 0.15f * segLen) {
                            for (const auto v : tris[list[k]].v) {
                                sum = sum + wpos[v] - axis * (Dot(wpos[v] - pivot, axis) - cut);
                                cnt += 1.0f;
                            }
                        }
                    }
                    q.pivot = cnt > 0.0f ? sum * (1.0f / cnt) : pivot + axis * cut;
                    indexOf[sgm] = static_cast<std::int32_t>(res.pieces.size());
                    for (std::size_t k = 0; k < list.size(); ++k) {
                        if (segOf[k] != sgm) {
                            continue;
                        }
                        const auto& t = tris[list[k]];
                        res.pieceOfTri[t.src][t.local] = static_cast<std::int16_t>(indexOf[sgm]);
                        if (tlo[k] < cut - 0.05f && !wholeCard[k]) {
                            markShared(list[k]);  // across the cut: drawn with both segments
                        }
                    }
                    finish(q, segTris[sgm], nullptr, false);
                    res.pieces.push_back(std::move(q));
                    ptris.push_back(segTris[sgm]);
                    ++res.segments;
                }
                // what sat on the strand sits on the segment it grows from
                for (std::size_t j = 0; j < first; ++j) {
                    if (res.pieces[j].parent == static_cast<std::int32_t>(i)) {
                        const float h = Dot(res.pieces[j].pivot - pivot, axis);
                        res.pieces[j].parent = indexOf[std::clamp(static_cast<std::int32_t>(std::floor(h / segLen)), 0, n - 1)];
                    }
                }
                ptris[i] = segTris[0];
                const float anchor = res.pieces[i].anchorRadius;
                const bool  shear = res.pieces[i].shear;
                finish(res.pieces[i], ptris[i], nullptr, false);
                res.pieces[i].anchorRadius = anchor;
                res.pieces[i].shear = shear;
                res.pieces[i].reach = hmax;
            }

            // ---- 8b. A flat card is a few big triangles: nothing to make segments of. Where its vertex data allows,
            // the card is cut across at the segment borders (new vertices on its edges) and each slab is a segment. A
            // segment of such a card shears against the one before it: nothing moves on the cut, so the card stays in
            // one piece however wide it is.
            if (a_params.subdivide > 0) {
                std::vector<std::vector<std::uint16_t>>                                     lidx(a_sources.size());
                std::vector<std::uint32_t>                                                  srcCount(a_sources.size());
                std::unordered_map<std::uint64_t, std::pair<std::uint16_t, std::uint32_t>> edge;
                // for step 8c: how opaque a source's texture is, and the texture coordinates of its vertices (the added
                // ones included)
                std::vector<std::shared_ptr<const AlphaMap>> alphaMaps(a_sources.size());
                std::vector<std::uint8_t>                    alphaAsked(a_sources.size(), 0);
                std::vector<std::vector<float>>              suv(a_sources.size());
                auto alphaOf = [&](std::uint32_t s) -> const AlphaMap* {
                    if (!alphaAsked[s]) {
                        alphaAsked[s] = 1;
                        if (a_sources[s].alpha && !a_sources[s].pos.empty() && a_sources[s].uv.size() == a_sources[s].pos.size() * 2) {
                            alphaMaps[s] = a_sources[s].alpha();
                        }
                    }
                    return alphaMaps[s].get();
                };
                auto uvOf = [&](std::uint32_t s) -> const std::vector<float>& {
                    auto& uv = suv[s];
                    if (uv.empty()) {
                        uv = a_sources[s].uv;
                    }
                    const std::size_t own = a_sources[s].pos.size();
                    for (std::size_t k = uv.size() / 2 - own; k < res.addedVerts[s].size(); ++k) {
                        const auto& sv = res.addedVerts[s][k];
                        const float u0 = uv[static_cast<std::size_t>(sv.a) * 2], v0 = uv[static_cast<std::size_t>(sv.a) * 2 + 1];
                        const float u1 = uv[static_cast<std::size_t>(sv.b) * 2], v1 = uv[static_cast<std::size_t>(sv.b) * 2 + 1];
                        uv.push_back(u0 + (u1 - u0) * sv.t);
                        uv.push_back(v0 + (v1 - v0) * sv.t);
                    }
                    return uv;
                };
                // How opaque a card is, on a grid over it: rows along a_row (from a_rowMin to a_rowMax), columns along
                // a_col, both measured from a_origin. 0: clear, 1: opaque.
                struct Grid
                {
                    std::vector<float> opaque;
                    float              cell{ 1.0f }, cmin{ 0.0f }, total{ 0.0f };
                    int                rows{ 0 }, cols{ 0 };
                    bool               flat{ false };  // seen along the card's normal it is one layer
                };
                auto rasterCard = [&](const std::vector<std::uint32_t>& a_list, const V3& a_origin, const V3& a_row, const V3& a_col, float a_rowMin,
                                      float a_rowMax, Grid& g) {
                    float cmin = 1e9f, cmax = -1e9f;
                    for (const auto ti : a_list) {
                        if (!alphaOf(tris[ti].src)) {
                            return false;
                        }
                        for (const auto v : tris[ti].v) {
                            const float c = Dot(wpos[v] - a_origin, a_col);
                            cmin = std::min(cmin, c);
                            cmax = std::max(cmax, c);
                        }
                    }
                    if (a_list.empty() || cmax - cmin < 1.0f || a_rowMax - a_rowMin < 1.0f) {
                        return false;
                    }
                    g.cmin = cmin;
                    g.cell = std::max(1.5f, std::max(cmax - cmin, a_rowMax - a_rowMin) / 220.0f);
                    g.cols = static_cast<int>(std::ceil((cmax - cmin) / g.cell)) + 1;
                    g.rows = static_cast<int>(std::ceil((a_rowMax - a_rowMin) / g.cell)) + 1;
                    const float cell = g.cell;
                    const int   rows = g.rows, cols = g.cols;
                    const auto  cells = static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols);
                    g.opaque.assign(cells, 0.0f);
                    std::vector<std::uint8_t> cover(cells, 0);
                    for (const auto ti : a_list) {
                        const Tri&  t = tris[ti];
                        const auto& li = lidx[t.src].empty() ? a_sources[t.src].idx : lidx[t.src];
                        const auto& uv = uvOf(t.src);
                        const auto* map = alphaOf(t.src);
                        float       ph[3], ps[3], pu[3], pv[3];
                        for (int j = 0; j < 3; ++j) {
                            const V3 d = wpos[t.v[j]] - a_origin;
                            ph[j] = (Dot(d, a_row) - a_rowMin) / cell;
                            ps[j] = (Dot(d, a_col) - cmin) / cell;
                            const std::size_t l = li[static_cast<std::size_t>(t.local) * 3 + static_cast<std::size_t>(j)];
                            pu[j] = uv[l * 2];
                            pv[j] = uv[l * 2 + 1];
                        }
                        const float area = (ph[1] - ph[0]) * (ps[2] - ps[0]) - (ph[2] - ph[0]) * (ps[1] - ps[0]);
                        if (std::fabs(area) < 1e-5f) {
                            continue;
                        }
                        const int r0 = std::clamp(static_cast<int>(std::floor(std::min({ ph[0], ph[1], ph[2] }))), 0, rows - 1);
                        const int r1 = std::clamp(static_cast<int>(std::ceil(std::max({ ph[0], ph[1], ph[2] }))), 0, rows - 1);
                        const int c0 = std::clamp(static_cast<int>(std::floor(std::min({ ps[0], ps[1], ps[2] }))), 0, cols - 1);
                        const int c1 = std::clamp(static_cast<int>(std::ceil(std::max({ ps[0], ps[1], ps[2] }))), 0, cols - 1);
                        // the texture's opacity at a point of the grid
                        auto alphaAt = [&](float a_r, float a_c) {
                            const float b0 = ((ph[1] - a_r) * (ps[2] - a_c) - (ph[2] - a_r) * (ps[1] - a_c)) / area;
                            const float b1 = ((ph[2] - a_r) * (ps[0] - a_c) - (ph[0] - a_r) * (ps[2] - a_c)) / area;
                            const float b2 = 1.0f - b0 - b1;
                            return map->At(pu[0] * b0 + pu[1] * b1 + pu[2] * b2, pv[0] * b0 + pv[1] * b1 + pv[2] * b2);
                        };
                        for (int r = r0; r <= r1; ++r) {
                            for (int c = c0; c <= c1; ++c) {
                                const float fr = static_cast<float>(r), fc = static_cast<float>(c);
                                const float w0 = ((ph[1] - fr) * (ps[2] - fc) - (ph[2] - fr) * (ps[1] - fc)) / area;
                                const float w1 = ((ph[2] - fr) * (ps[0] - fc) - (ph[0] - fr) * (ps[2] - fc)) / area;
                                const float w2 = 1.0f - w0 - w1;
                                if (w0 < -0.03f || w1 < -0.03f || w2 < -0.03f) {
                                    continue;
                                }
                                const auto at = static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c);
                                // the most opaque of five points of the cell: a thin root must not slip between
                                g.opaque[at] = std::max({ g.opaque[at], alphaAt(fr, fc), alphaAt(fr - 0.33f, fc - 0.33f), alphaAt(fr - 0.33f, fc + 0.33f),
                                    alphaAt(fr + 0.33f, fc - 0.33f), alphaAt(fr + 0.33f, fc + 0.33f) });
                                if (w0 > 0.01f && w1 > 0.01f && w2 > 0.01f && cover[at] < 255) {
                                    ++cover[at];
                                }
                            }
                        }
                    }
                    std::size_t covered = 0, twice = 0;
                    g.total = 0.0f;
                    for (std::size_t k = 0; k < cells; ++k) {
                        // (a low mip level shows a thin root as a faint line: that counts as opaque too)
                        g.opaque[k] = std::clamp((g.opaque[k] - 0.06f) / 0.24f, 0.0f, 1.0f);
                        g.total += g.opaque[k];
                        covered += cover[k] > 0 ? 1 : 0;
                        twice += cover[k] > 1 ? 1 : 0;
                    }
                    g.flat = twice * 8 <= covered;
                    return true;
                };
                // The way the strands on a card run, as an angle from its rows towards its columns (-pi/2 .. pi/2): across
                // a strand the opacity changes, along it it does not. False: the card shows no one direction.
                auto strandAngle = [&](const Grid& g, float& a_angle) {
                    double jrr = 0.0, jcc = 0.0, jrc = 0.0;
                    for (int r = 1; r + 1 < g.rows; ++r) {
                        for (int c = 1; c + 1 < g.cols; ++c) {
                            const auto   at = static_cast<std::size_t>(r) * static_cast<std::size_t>(g.cols) + static_cast<std::size_t>(c);
                            const double gr = g.opaque[at + static_cast<std::size_t>(g.cols)] - g.opaque[at - static_cast<std::size_t>(g.cols)];
                            const double gc = g.opaque[at + 1] - g.opaque[at - 1];
                            jrr += gr * gr;
                            jcc += gc * gc;
                            jrc += gr * gc;
                        }
                    }
                    const double sum = jrr + jcc, diff = std::sqrt((jrr - jcc) * (jrr - jcc) + 4.0 * jrc * jrc);
                    if (sum < 1.0 || diff < 0.12 * sum) {
                        return false;
                    }
                    // the opacity changes most along this angle; the strands run square to it
                    float angle = 0.5f * static_cast<float>(std::atan2(2.0 * jrc, jrr - jcc)) + 1.5707963f;
                    if (angle > 1.5707963f) {
                        angle -= 3.1415927f;
                    }
                    a_angle = angle;
                    return true;
                };
                std::vector<std::size_t> work(first);
                std::iota(work.begin(), work.end(), std::size_t{ 0 });
                for (std::size_t wi = 0; wi < work.size() && res.pieces.size() + a_params.segments < 4000; ++wi) {
                    const std::size_t i = work[wi];
                    if (chained[i] || welded[i] || res.pieces[i].kind == Kind::kWood || ptris[i].empty() || ptris[i].size() > 2000) {
                        continue;
                    }
                    V3 axis = res.pieces[i].axis;
                    if (!hingedPiece[i] && (axis.z > -0.7f || (a_params.subdivide < 2 && a_params.grown && !res.hanging))) {
                        continue;
                    }
                    // ---- A card island with a fold in it is often two or more cards, each with its own roots or vines
                    // (side by side, or crossing). Where a fold shows nothing opaque, the sides become pieces of their own
                    // (and are then cut like any card); a bend that roots run across stays one card.
                    if (a_params.strands > 1 && i < first && ptris[i].size() >= 2 && ptris[i].size() <= 64 && res.pieces.size() + 8 < 4000) {
                        const std::vector<std::uint32_t> pl = ptris[i];
                        std::vector<std::uint32_t>       side(pl.size());
                        std::iota(side.begin(), side.end(), 0u);
                        auto rootOf = [&](std::uint32_t a) {
                            while (side[a] != a) {
                                side[a] = side[side[a]];
                                a = side[a];
                            }
                            return a;
                        };
                        std::vector<V3> normal(pl.size());
                        for (std::size_t k = 0; k < pl.size(); ++k) {
                            const auto& t = tris[pl[k]];
                            const V3    nn = Cross(wpos[t.v[1]] - wpos[t.v[0]], wpos[t.v[2]] - wpos[t.v[0]]);
                            normal[k] = nn * (1.0f / std::max(Len(nn), 1e-9f));
                        }
                        struct Fold
                        {
                            std::uint32_t a, b;    // the triangles on its two sides (indices into pl)
                            int           corner;  // the edge of b it is: corner, corner + 1
                        };
                        std::vector<Fold>                                folds;
                        // every edge with the triangles on it (triangle, and which of its edges it is)
                        std::unordered_map<std::uint64_t, std::vector<std::pair<std::uint32_t, int>>> edgeTris;
                        for (std::uint32_t k = 0; k < pl.size(); ++k) {
                            const auto& t = tris[pl[k]];
                            for (int e = 0; e < 3; ++e) {
                                const std::uint32_t v0 = t.v[e], v1 = t.v[(e + 1) % 3];
                                edgeTris[(static_cast<std::uint64_t>(std::min(v0, v1)) << 32) | std::max(v0, v1)].emplace_back(k, e);
                            }
                        }
                        for (const auto& [key, on] : edgeTris) {
                            for (std::size_t x = 0; x < on.size(); ++x) {
                                for (std::size_t y = x + 1; y < on.size(); ++y) {
                                    const auto&         t = tris[pl[on[y].first]];
                                    const auto&         o = tris[pl[on[x].first]];
                                    const int           e = on[y].second;
                                    const std::uint32_t v0 = t.v[e], v1 = t.v[(e + 1) % 3];
                                    const V3            dir = wpos[v1] - wpos[v0];
                                    const float         len = Len(dir);
                                    if (len <= 1e-3f) {
                                        continue;
                                    }
                                    // bent there, or folded back on itself (both triangles on the same side of the edge)
                                    const V3 unit = dir * (1.0f / len);
                                    V3       mine = wpos[t.v[(e + 2) % 3]] - wpos[v0], theirs;
                                    for (const auto v : o.v) {
                                        if (v != v0 && v != v1) {
                                            theirs = wpos[v] - wpos[v0];
                                        }
                                    }
                                    mine = mine - unit * Dot(mine, unit);
                                    theirs = theirs - unit * Dot(theirs, unit);
                                    const bool back = Dot(mine, theirs) > 0.5f * Len(mine) * Len(theirs) && Len(mine) > 1e-3f && Len(theirs) > 1e-3f;
                                    const bool bent = std::fabs(Dot(normal[on[y].first], normal[on[x].first])) < 0.978f;
                                    if (!bent && !back) {
                                        side[rootOf(on[y].first)] = rootOf(on[x].first);
                                    } else if (on.size() == 2) {
                                        folds.push_back({ on[x].first, on[y].first, e });
                                    }
                                    // (more than two triangles on the edge: cards that cross there. Those that lie in one
                                    // plane are one card, the others are other cards.)
                                }
                            }
                        }
                        // (only where the texture can be read)
                        bool known = true;
                        for (std::uint32_t k = 0; k < pl.size() && known; ++k) {
                            known = alphaOf(tris[pl[k]].src) != nullptr;
                        }
                        // a fold that runs through opaque texture is no border
                        for (const auto& f : folds) {
                            if (!known) {
                                break;
                            }
                            const auto& t = tris[pl[f.b]];
                            const auto* map = alphaOf(t.src);
                            if (!map) {
                                known = false;
                                break;
                            }
                            const auto&       li = lidx[t.src].empty() ? a_sources[t.src].idx : lidx[t.src];
                            const auto&       uv = uvOf(t.src);
                            const std::size_t l0 = li[static_cast<std::size_t>(t.local) * 3 + static_cast<std::size_t>(f.corner)];
                            const std::size_t l1 = li[static_cast<std::size_t>(t.local) * 3 + static_cast<std::size_t>((f.corner + 1) % 3)];
                            const float       len = Dist(wpos[t.v[f.corner]], wpos[t.v[(f.corner + 1) % 3]]);
                            const int         m = std::max(2, static_cast<int>(len));
                            float             across = 0.0f;
                            for (int q = 0; q < m; ++q) {
                                const float fq = (static_cast<float>(q) + 0.5f) / static_cast<float>(m);
                                const float al = map->At(uv[l0 * 2] + (uv[l1 * 2] - uv[l0 * 2]) * fq, uv[l0 * 2 + 1] + (uv[l1 * 2 + 1] - uv[l0 * 2 + 1]) * fq);
                                across += std::clamp((al - 0.06f) / 0.24f, 0.0f, 1.0f) * len / static_cast<float>(m);
                            }
                            if (across > a_params.strandTear) {
                                side[rootOf(f.a)] = rootOf(f.b);
                            }
                        }
                        std::vector<std::uint32_t> roots;
                        for (std::uint32_t k = 0; k < pl.size() && known; ++k) {
                            if (std::ranges::find(roots, rootOf(k)) == roots.end()) {
                                roots.push_back(rootOf(k));
                            }
                        }
                        if (known && roots.size() >= 2 && roots.size() <= 4) {
                            const Piece own = res.pieces[i];
                            for (std::size_t part = 0; part < roots.size(); ++part) {
                                std::vector<std::uint32_t> mine;
                                for (std::uint32_t k = 0; k < pl.size(); ++k) {
                                    if (rootOf(k) == roots[part]) {
                                        mine.push_back(pl[k]);
                                    }
                                }
                                std::size_t index = i;
                                if (part > 0) {
                                    index = res.pieces.size();
                                    res.pieces.push_back(own);
                                    // (the pieces cut from earlier cards have no entries in these lists)
                                    ptris.resize(index + 1);
                                    chained.resize(index + 1, 0);
                                    welded.resize(index + 1, 0);
                                    hingedPiece.resize(index + 1, 0);
                                    hingedPiece[index] = hingedPiece[i];
                                    work.push_back(index);
                                    for (const auto ti : mine) {
                                        res.pieceOfTri[tris[ti].src][tris[ti].local] = static_cast<std::int16_t>(index);
                                    }
                                }
                                // its own place on the hinge: under the middle of its upper edge
                                float low = 1e9f, high = -1e9f;
                                for (const auto ti : mine) {
                                    for (const auto v : tris[ti].v) {
                                        const float h = Dot(wpos[v] - own.pivot, axis);
                                        low = std::min(low, h);
                                        high = std::max(high, h);
                                    }
                                }
                                V3    top;
                                float cnt = 0.0f;
                                for (const auto ti : mine) {
                                    for (const auto v : tris[ti].v) {
                                        if (Dot(wpos[v] - own.pivot, axis) <= low + 0.15f * (high - low)) {
                                            top = top + wpos[v];
                                            cnt += 1.0f;
                                        }
                                    }
                                }
                                auto& p = res.pieces[index];
                                if (cnt > 0.0f) {
                                    const V3 d = top * (1.0f / cnt) - own.pivot;
                                    p.pivot = own.pivot + (d - axis * Dot(d, axis));
                                }
                                ptris[index] = mine;
                                finish(p, mine, nullptr, false);
                                p.anchorRadius = own.anchorRadius / std::sqrt(static_cast<float>(roots.size()));
                                p.shear = own.shear;
                                p.reach = high;
                            }
                            ++res.unfolded;
                        }
                    }
                    // ---- A hinged card whose roots run along the surface it comes out of, not away from it, would swing
                    // like a door, all its roots as one. Its texture shows which way they run: such a card hangs from
                    // where its roots start instead.
                    if (a_params.strands > 1 && hingedPiece[i] && ptris[i].size() <= 64) {
                        const auto& pl = ptris[i];
                        V3          centre, nrm;
                        float       cnt = 0.0f;
                        for (const auto ti : pl) {
                            const auto& t = tris[ti];
                            for (const auto v : t.v) {
                                centre = centre + wpos[v];
                                cnt += 1.0f;
                            }
                            V3 nn = Cross(wpos[t.v[1]] - wpos[t.v[0]], wpos[t.v[2]] - wpos[t.v[0]]);
                            nrm = nrm + (Dot(nn, nrm) < 0.0f ? nn * -1.0f : nn);
                        }
                        centre = centre * (1.0f / cnt);
                        if (Len(nrm) > 1e-6f) {
                            nrm = nrm * (1.0f / Len(nrm));
                            V3         along = axis - nrm * Dot(axis, nrm);
                            const bool flatOn = Len(along) < 0.35f;  // it lies flat on that surface: no hinge to speak of
                            if (Len(along) < 0.2f) {
                                along = Cross(nrm, std::fabs(nrm.z) < 0.9f ? V3{ 0.0f, 0.0f, 1.0f } : V3{ 1.0f, 0.0f, 0.0f });
                            }
                            along = along * (1.0f / Len(along));
                            const V3 side = Cross(nrm, along);
                            float    rmin = 1e9f, rmax = -1e9f;
                            for (const auto ti : pl) {
                                for (const auto v : tris[ti].v) {
                                    const float r = Dot(wpos[v] - centre, along);
                                    rmin = std::min(rmin, r);
                                    rmax = std::max(rmax, r);
                                }
                            }
                            Grid  g;
                            float angle = 0.0f;
                            if (rasterCard(pl, centre, along, side, rmin, rmax, g) && g.flat && g.total >= 20.0f && strandAngle(g, angle)) {
                                V3 dir = along * std::cos(angle) + side * std::sin(angle);
                                // Which end the roots start at. They hang; where they run level, the end that shows more is
                                // the start (roots thin out towards their tips); else as the card was hinged.
                                auto pointOf = [&](int r, int c) {
                                    return along * (rmin + static_cast<float>(r) * g.cell) + side * (g.cmin + static_cast<float>(c) * g.cell);
                                };
                                int sign = 0;
                                if (std::fabs(dir.z) > 0.3f) {
                                    sign = dir.z < 0.0f ? 1 : -1;
                                } else {
                                    float lo = 1e9f, hi = -1e9f;
                                    for (int r = 0; r < g.rows; ++r) {
                                        for (int c = 0; c < g.cols; ++c) {
                                            if (g.opaque[static_cast<std::size_t>(r) * static_cast<std::size_t>(g.cols) + static_cast<std::size_t>(c)] >= 0.5f) {
                                                const float h = Dot(pointOf(r, c), dir);
                                                lo = std::min(lo, h);
                                                hi = std::max(hi, h);
                                            }
                                        }
                                    }
                                    float first2 = 0.0f, all = 0.0f;
                                    for (int r = 0; r < g.rows; ++r) {
                                        for (int c = 0; c < g.cols; ++c) {
                                            const float o = g.opaque[static_cast<std::size_t>(r) * static_cast<std::size_t>(g.cols) + static_cast<std::size_t>(c)];
                                            if (o >= 0.5f) {
                                                all += o;
                                                first2 += Dot(pointOf(r, c), dir) < 0.5f * (lo + hi) ? o : 0.0f;
                                            }
                                        }
                                    }
                                    sign = first2 >= 0.6f * all ? 1 : first2 <= 0.4f * all ? -1 : 0;
                                }
                                if (sign == 0) {
                                    sign = Dot(dir, along) >= 0.0f ? 1 : -1;
                                }
                                dir = dir * static_cast<float>(sign);
                                if (!flatOn && Dot(dir, along) > 0.64f) {
                                    dir = V3{};  // within 50 degrees of how it is hinged: it stays
                                }
                                const V3 across = Cross(nrm, dir);
                                float    top = 1e9f, mid = 0.0f, mass = 0.0f;
                                for (int r = 0; r < g.rows && Len(dir) > 0.5f; ++r) {
                                    for (int c = 0; c < g.cols; ++c) {
                                        const float o = g.opaque[static_cast<std::size_t>(r) * static_cast<std::size_t>(g.cols) + static_cast<std::size_t>(c)];
                                        if (o < 0.5f) {
                                            continue;
                                        }
                                        const V3 pt = pointOf(r, c);
                                        top = std::min(top, Dot(pt, dir));
                                        mid += Dot(pt, across) * o;
                                        mass += o;
                                    }
                                }
                                // Only where its roots start at the surface too: a bough card on a trunk has its needles
                                // hang beside the trunk, and must stay on the trunk.
                                const V3    hangAt = centre + dir * (top - 1.0f) + across * (mass > 0.0f ? mid / mass : 0.0f);
                                const float allow = 0.08f * std::max(rmax - rmin, 40.0f);
                                if (mass > 0.0f && wallDistance(hangAt, allow) < allow) {
                                    auto& p = res.pieces[i];
                                    p.axis = dir;
                                    p.pivot = hangAt;
                                    float reach = 0.0f, lo = 1e9f, hi = -1e9f;
                                    for (const auto ti : pl) {
                                        for (const auto v : tris[ti].v) {
                                            reach = std::max(reach, Dot(wpos[v] - p.pivot, dir));
                                            lo = std::min(lo, Dot(wpos[v] - p.pivot, across));
                                            hi = std::max(hi, Dot(wpos[v] - p.pivot, across));
                                        }
                                    }
                                    finish(p, pl, nullptr, false);
                                    p.reach = reach;
                                    p.shear = true;
                                    p.anchorRadius = 0.3f * (hi - lo);
                                    axis = dir;
                                    ++res.rehung;
                                }
                            }
                        }
                    }
                    const V3 pivot = res.pieces[i].pivot;
                    std::vector<std::uint32_t> list = ptris[i];
                    float                      hmax = 0.0f;
                    bool                       ok = true;
                    std::ranges::fill(srcCount, 0u);
                    for (const auto ti : list) {
                        const auto& t = tris[ti];
                        ok = ok && a_sources[t.src].canSplit;
                        ++srcCount[t.src];
                        for (const auto v : t.v) {
                            hmax = std::max(hmax, Dot(wpos[v] - pivot, axis));
                        }
                    }
                    const int n = static_cast<int>(std::min(static_cast<float>(a_params.segments), hmax / std::max(a_params.segmentMin, 1.0f)));
                    if (!ok || n < 2) {
                        continue;
                    }
                    // a cut adds at most two vertices and two triangles for a triangle it passes through
                    for (std::size_t s = 0; s < a_sources.size() && ok; ++s) {
                        const std::size_t grow = static_cast<std::size_t>(srcCount[s]) * 2 * static_cast<std::size_t>(n - 1);
                        const std::size_t trisNow = (lidx[s].empty() ? a_sources[s].idx.size() : lidx[s].size()) / 3;
                        ok = srcCount[s] == 0 || (a_sources[s].pos.size() + res.addedVerts[s].size() + grow <= 65000 && trisNow + grow <= 65000);
                    }
                    if (!ok) {
                        continue;
                    }
                    const float     segLen = hmax / static_cast<float>(n);
                    const float     eps = std::max(0.5f, 0.02f * segLen);
                    std::vector<std::vector<V3>> cutPts(static_cast<std::size_t>(n));
                    // cuts the triangles of a_list that a_dist (the signed distance to the cut) changes sign over; the
                    // triangles made join a_list
                    auto cutBy = [&](std::vector<std::uint32_t>& a_list, const auto& a_dist, std::vector<V3>* a_pts) {
                        edge.clear();
                        const std::size_t before = a_list.size();
                        for (std::size_t k = 0; k < before; ++k) {
                            const std::uint32_t ti = a_list[k];
                            const Tri           t = tris[ti];
                            float               h[3];
                            int                 sign[3], above = 0, below = 0;
                            for (int j = 0; j < 3; ++j) {
                                h[j] = a_dist(wpos[t.v[j]]);
                                sign[j] = h[j] > eps ? 1 : h[j] < -eps ? -1 : 0;
                                above += sign[j] > 0 ? 1 : 0;
                                below += sign[j] < 0 ? 1 : 0;
                            }
                            if (above == 0 || below == 0) {
                                continue;
                            }
                            auto& li = lidx[t.src];
                            if (li.empty()) {
                                li = a_sources[t.src].idx;
                            }
                            const std::size_t   at = static_cast<std::size_t>(t.local) * 3;
                            const std::uint16_t l[3] = { li[at], li[at + 1], li[at + 2] };
                            // the vertex where the cut passes through the edge between corners a and b
                            auto mid = [&](int a, int b) {
                                const int           lo = l[a] < l[b] ? a : b, hi = lo == a ? b : a;
                                const std::uint64_t key = (static_cast<std::uint64_t>(t.src) << 32) | (static_cast<std::uint64_t>(l[lo]) << 16) | l[hi];
                                if (const auto it = edge.find(key); it != edge.end()) {
                                    return it->second;
                                }
                                const float tt = std::clamp(h[lo] / (h[lo] - h[hi]), 0.0f, 1.0f);
                                const auto  local = static_cast<std::uint16_t>(a_sources[t.src].pos.size() + res.addedVerts[t.src].size());
                                res.addedVerts[t.src].push_back({ l[lo], l[hi], tt });
                                const V3   x = wpos[t.v[lo]] + (wpos[t.v[hi]] - wpos[t.v[lo]]) * tt;
                                const auto w = static_cast<std::uint32_t>(wpos.size());
                                wpos.push_back(x);
                                vstamp.push_back(kNoComp);
                                if (a_pts) {
                                    a_pts->push_back(x);
                                }
                                const std::pair<std::uint16_t, std::uint32_t> made{ local, w };
                                edge.emplace(key, made);
                                return made;
                            };
                            bool first3 = true;
                            auto emit = [&](std::pair<std::uint16_t, std::uint32_t> p0, std::pair<std::uint16_t, std::uint32_t> p1,
                                            std::pair<std::uint16_t, std::uint32_t> p2) {
                                if (first3) {  // takes the place of the triangle that was cut
                                    first3 = false;
                                    li[at] = p0.first;
                                    li[at + 1] = p1.first;
                                    li[at + 2] = p2.first;
                                    tris[ti].v[0] = p0.second;
                                    tris[ti].v[1] = p1.second;
                                    tris[ti].v[2] = p2.second;
                                    return;
                                }
                                Tri nt = t;
                                nt.v[0] = p0.second;
                                nt.v[1] = p1.second;
                                nt.v[2] = p2.second;
                                nt.local = static_cast<std::uint32_t>(li.size() / 3);
                                li.push_back(p0.first);
                                li.push_back(p1.first);
                                li.push_back(p2.first);
                                res.pieceOfTri[t.src].push_back(static_cast<std::int16_t>(i));
                                if (!res.sharedOfTri[t.src].empty()) {
                                    res.sharedOfTri[t.src].push_back(0);
                                }
                                a_list.push_back(static_cast<std::uint32_t>(tris.size()));
                                tris.push_back(nt);
                                ++res.pieceTris;
                            };
                            auto corner = [&](int j) { return std::pair<std::uint16_t, std::uint32_t>{ l[j], t.v[j] }; };
                            if (above + below == 3) {
                                // one corner on its own side: a small triangle there, and the rest in two
                                int a = 0;
                                for (int j = 0; j < 3; ++j) {
                                    if (sign[j] != sign[(j + 1) % 3] && sign[j] != sign[(j + 2) % 3]) {
                                        a = j;
                                    }
                                }
                                const int  b = (a + 1) % 3, c2 = (a + 2) % 3;
                                const auto x = mid(a, b), y = mid(a, c2);
                                emit(corner(a), x, y);
                                emit(x, corner(b), corner(c2));
                                emit(x, corner(c2), y);
                            } else {
                                // one corner on the cut: the edge opposite it is cut
                                int z = 0;
                                for (int j = 0; j < 3; ++j) {
                                    if (sign[j] == 0) {
                                        z = j;
                                    }
                                }
                                const int  b = (z + 1) % 3, c2 = (z + 2) % 3;
                                const auto x = mid(b, c2);
                                emit(corner(z), corner(b), x);
                                emit(corner(z), x, corner(c2));
                            }
                        }
                    };
                    for (int c = 1; c < n; ++c) {
                        const float cut = segLen * static_cast<float>(c);
                        cutBy(list, [&](const V3& x) { return Dot(x - pivot, axis) - cut; }, &cutPts[c]);
                    }
                    // each triangle now lies in one slab
                    std::vector<std::int32_t>               indexOf(static_cast<std::size_t>(n), static_cast<std::int32_t>(i));
                    std::vector<std::vector<std::uint32_t>> segTris(static_cast<std::size_t>(n));
                    for (const auto ti : list) {
                        const auto& t = tris[ti];
                        const float hc = (Dot(wpos[t.v[0]] - pivot, axis) + Dot(wpos[t.v[1]] - pivot, axis) + Dot(wpos[t.v[2]] - pivot, axis)) / 3.0f;
                        segTris[std::clamp(static_cast<std::int32_t>(std::floor(hc / segLen)), 0, n - 1)].push_back(ti);
                    }
                    if (std::ranges::any_of(segTris, [](const auto& a) { return a.empty(); })) {
                        // (the cuts stay: they change nothing that is drawn)
                        ptris[i] = list;
                        continue;
                    }

                    // ---- 8c. One card often shows many roots or vines side by side. Its texture says where they are:
                    // the card is parted lengthwise along paths that run through nothing opaque. A path starts at the
                    // first segment border from which it can run clear to the tip: above that border the strands stay
                    // one piece (there they cross each other in the picture), below it each goes its own way.
                    struct Seam
                    {
                        std::vector<float> c;          // where it passes each segment border, across the card
                        int                open{ 0 };  // the first slab it parts
                    };
                    std::vector<Seam>  seams;
                    V3                 lat;
                    std::vector<float> opaque;  // how opaque the card is, on a grid over it (rows along it, columns across)
                    float              cell = 1.0f, smin = 0.0f;
                    int                cols = 0, rows = 0;
                    bool               haveGrid = false;
                    if (a_params.strands > 1 &&
                        res.pieces.size() + static_cast<std::size_t>(n) * static_cast<std::size_t>(a_params.strands) < 4000) {
                        // the card's own frame: along it (axis), across it (lat)
                        V3 e1 = Cross(axis, std::fabs(axis.z) < 0.9f ? V3{ 0.0f, 0.0f, 1.0f } : V3{ 1.0f, 0.0f, 0.0f });
                        e1 = e1 * (1.0f / std::max(Len(e1), 1e-6f));
                        const V3 e2 = Cross(axis, e1);
                        double   m1 = 0.0, m2 = 0.0, s11 = 0.0, s12 = 0.0, s22 = 0.0, cnt = 0.0;
                        for (const auto ti : list) {
                            for (const auto v : tris[ti].v) {
                                const V3 d = wpos[v] - pivot;
                                m1 += Dot(d, e1);
                                m2 += Dot(d, e2);
                                cnt += 1.0;
                            }
                        }
                        m1 /= cnt;
                        m2 /= cnt;
                        for (const auto ti : list) {
                            for (const auto v : tris[ti].v) {
                                const V3     d = wpos[v] - pivot;
                                const double a = Dot(d, e1) - m1, b = Dot(d, e2) - m2;
                                s11 += a * a;
                                s12 += a * b;
                                s22 += b * b;
                            }
                        }
                        const float ang = 0.5f * static_cast<float>(std::atan2(2.0 * s12, s11 - s22));
                        lat = e1 * std::cos(ang) + e2 * std::sin(ang);
                        const V3 nrm = Cross(axis, lat);
                        float    smax = -1e9f, tmin = 1e9f, tmax = -1e9f;
                        smin = 1e9f;
                        for (const auto ti : list) {
                            for (const auto v : tris[ti].v) {
                                const V3    d = wpos[v] - pivot;
                                const float sv = Dot(d, lat), tv = Dot(d, nrm);
                                smin = std::min(smin, sv);
                                smax = std::max(smax, sv);
                                tmin = std::min(tmin, tv);
                                tmax = std::max(tmax, tv);
                            }
                        }
                        const float wide = smax - smin;
                        bool        can = wide >= 8.0f;  // (whether it is one layer, the grid tells)
                        std::ranges::fill(srcCount, 0u);
                        for (const auto ti : list) {
                            ++srcCount[tris[ti].src];
                        }
                        for (std::uint32_t sc = 0; sc < a_sources.size() && can; ++sc) {
                            if (srcCount[sc] == 0) {
                                continue;
                            }
                            const std::size_t grow = static_cast<std::size_t>(srcCount[sc]) * 2 * static_cast<std::size_t>(a_params.strands - 1);
                            const std::size_t trisNow = (lidx[sc].empty() ? a_sources[sc].idx.size() : lidx[sc].size()) / 3;
                            can = a_sources[sc].pos.size() + res.addedVerts[sc].size() + grow <= 65000 && trisNow + grow <= 65000;
                        }
                        Grid grid;
                        if (can && rasterCard(list, pivot, axis, lat, 0.0f, hmax, grid) && grid.flat) {
                            haveGrid = true;
                            opaque = std::move(grid.opaque);
                            cell = grid.cell;
                            cols = grid.cols;
                            rows = grid.rows;
                            smin = grid.cmin;
                            grid.opaque = opaque;  // (strandAngle reads it)
                            const float total = grid.total;
                            auto        costAt = [&](float h, float sAt) {
                                const int r = std::clamp(static_cast<int>(std::lround(h)), 0, rows - 1);
                                const int c = std::clamp(static_cast<int>(std::lround(sAt)), 0, cols - 1);
                                return opaque[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c)];
                            };
                            const float minMass = 30.0f / (cell * cell);  // a strand worth parting: this much opaque card
                            if (total >= 4.0f * minMass && wide >= 2.0f * a_params.strandWidth) {
                                // the lean of the strands, as columns per row (the surface a root card hinges on is seldom
                                // square to its roots)
                                float tilt = 0.0f, angle = 0.0f;
                                if (strandAngle(grid, angle)) {
                                    tilt = std::clamp(std::tan(std::clamp(angle, -1.2f, 1.2f)), -1.0f, 1.0f);
                                }
                                // where, across the leaning columns, the card shows something
                                const int          offset = static_cast<int>(std::ceil(std::fabs(tilt) * static_cast<float>(rows))) + 1;
                                std::vector<float> profile(static_cast<std::size_t>(cols + 2 * offset), 0.0f);
                                for (int r = 0; r < rows; ++r) {
                                    const int skew = static_cast<int>(std::lround(tilt * static_cast<float>(r)));
                                    for (int c = 0; c < cols; ++c) {
                                        profile[static_cast<std::size_t>(c - skew + offset)] += opaque[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c)];
                                    }
                                }
                                float lo = 0.0f, hi = 0.0f, run = 0.0f;
                                bool  haveLo = false;
                                for (std::size_t k = 0; k < profile.size(); ++k) {
                                    run += profile[k];
                                    if (!haveLo && run >= 0.015f * total) {
                                        lo = static_cast<float>(static_cast<int>(k) - offset);
                                        haveLo = true;
                                    }
                                    if (run <= 0.985f * total) {
                                        hi = static_cast<float>(static_cast<int>(k) - offset) + 1.0f;
                                    }
                                }
                                const int strips = std::min(a_params.strands, static_cast<int>((hi - lo) * cell / std::max(a_params.strandWidth, 4.0f)));
                                // how much opaque texture (model units) a straight cut through slab j runs through
                                auto lineCost = [&](int j, float a_from, float a_to) {
                                    const float h0 = static_cast<float>(j) * segLen / cell, h1 = static_cast<float>(j + 1) * segLen / cell;
                                    const float len = std::sqrt((h1 - h0) * (h1 - h0) + (a_to - a_from) * (a_to - a_from));
                                    const int   m = std::max(2, static_cast<int>(std::ceil(len / 0.7f)));
                                    float       sum = 0.0f;
                                    for (int q = 0; q < m; ++q) {
                                        const float f = (static_cast<float>(q) + 0.5f) / static_cast<float>(m);
                                        sum += costAt(h0 + (h1 - h0) * f, a_from + (a_to - a_from) * f);
                                    }
                                    return sum * len * cell / static_cast<float>(m);
                                };
                                std::vector<Seam>  found;
                                std::vector<float> best;
                                std::vector<int>   next;
                                for (int k = 1; k < strips; ++k) {
                                    // a parting stays in its own leaning band of the card, so partings never cross
                                    const float mid = lo + (hi - lo) * static_cast<float>(k) / static_cast<float>(strips);
                                    const int   half = std::max(1, static_cast<int>(0.38f * (hi - lo) / static_cast<float>(strips)));
                                    const int   nb = 2 * half + 1;
                                    const int   shift = std::max(1, static_cast<int>(0.6f * segLen / cell));
                                    auto        column = [&](int j, int b) {
                                        return mid + static_cast<float>(b - half) + tilt * static_cast<float>(j) * segLen / cell;
                                    };
                                    best.assign(static_cast<std::size_t>(n + 1) * static_cast<std::size_t>(nb), 0.0f);
                                    next.assign(static_cast<std::size_t>(n) * static_cast<std::size_t>(nb), 0);
                                    for (int j = n - 1; j >= 0; --j) {
                                        for (int b = 0; b < nb; ++b) {
                                            float bc = 1e30f;
                                            int   bn = b;
                                            for (int b2 = std::max(0, b - shift); b2 <= std::min(nb - 1, b + shift); ++b2) {
                                                const float c = lineCost(j, column(j, b), column(j + 1, b2)) + best[static_cast<std::size_t>(j + 1) * nb + b2] +
                                                                0.002f * cell * static_cast<float>(std::abs(b2 - b));
                                                if (c < bc) {
                                                    bc = c;
                                                    bn = b2;
                                                }
                                            }
                                            best[static_cast<std::size_t>(j) * nb + b] = bc;
                                            next[static_cast<std::size_t>(j) * nb + b] = bn;
                                        }
                                    }
                                    // the first border from which a clear path runs to the tip
                                    for (int j = 0; j < n; ++j) {
                                        int at = half;
                                        for (int d = 1; d <= half; ++d) {  // the middle of the band first
                                            for (const int b : { half - d, half + d }) {
                                                if (best[static_cast<std::size_t>(j) * nb + b] < best[static_cast<std::size_t>(j) * nb + at] - 1e-4f) {
                                                    at = b;
                                                }
                                            }
                                        }
                                        if (best[static_cast<std::size_t>(j) * nb + at] > a_params.strandTear) {
                                            continue;
                                        }
                                        Seam sm;
                                        sm.open = j;
                                        sm.c.assign(static_cast<std::size_t>(n) + 1, 0.0f);
                                        for (int jj = j; jj <= n; ++jj) {
                                            sm.c[jj] = column(jj, at);
                                            if (jj < n) {
                                                at = next[static_cast<std::size_t>(jj) * nb + at];
                                            }
                                        }
                                        for (int jj = j - 1; jj >= 0; --jj) {
                                            sm.c[jj] = sm.c[jj + 1] - tilt * segLen / cell;
                                        }
                                        found.push_back(std::move(sm));
                                        break;
                                    }
                                }
                                // a parting must have something to part: opaque card on both sides of it, below where it
                                // opens (a_left / a_right: the neighbouring partings, or none)
                                auto columnAt = [&](const Seam& sm, int r) {
                                    const float h = static_cast<float>(r) * cell / segLen;
                                    const int   j = std::clamp(static_cast<int>(h), 0, n - 1);
                                    return sm.c[j] + (sm.c[j + 1] - sm.c[j]) * (h - static_cast<float>(j));
                                };
                                auto massBetween = [&](const Seam* a_left, const Seam* a_right, int a_open) {
                                    float sum = 0.0f;
                                    for (int r = static_cast<int>(std::ceil(static_cast<float>(a_open) * segLen / cell)); r < rows; ++r) {
                                        const int from = a_left ? std::clamp(static_cast<int>(std::ceil(columnAt(*a_left, r))), 0, cols) : 0;
                                        const int to = a_right ? std::clamp(static_cast<int>(std::ceil(columnAt(*a_right, r))), 0, cols) : cols;
                                        for (int c = from; c < to; ++c) {
                                            sum += opaque[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c)];
                                        }
                                    }
                                    return sum;
                                };
                                for (auto& sm : found) {
                                    if (massBetween(seams.empty() ? nullptr : &seams.back(), &sm, sm.open) >= minMass) {
                                        seams.push_back(std::move(sm));
                                    }
                                }
                                while (!seams.empty() && massBetween(&seams.back(), nullptr, seams.back().open) < minMass) {
                                    seams.pop_back();
                                }
                                for (auto& sm : seams) {  // from columns to model units across the card
                                    for (auto& c : sm.c) {
                                        c = smin + c * cell;
                                    }
                                }
                            }
                        }
                    }
                    if (haveGrid) {
                        for (int j = 0; j < n; ++j) {
                            for (const auto& sm : seams) {
                                if (sm.open > j) {
                                    continue;
                                }
                                const float h0 = segLen * static_cast<float>(j), c0 = sm.c[j], slope = (sm.c[j + 1] - sm.c[j]) / segLen;
                                cutBy(segTris[j], [&](const V3& x) {
                                    const V3 d = x - pivot;
                                    return Dot(d, lat) - (c0 + slope * (Dot(d, axis) - h0));
                                }, nullptr);
                            }
                        }
                        // The strands of slab j: what lies between the partings open there, counted across the card.
                        auto groupOf = [&](int j, const V3& x) {
                            const V3    d = x - pivot;
                            const float s = Dot(d, lat), h = Dot(d, axis) - segLen * static_cast<float>(j);
                            int         g = 0;
                            for (const auto& sm : seams) {
                                g += sm.open <= j && s > sm.c[j] + (sm.c[j + 1] - sm.c[j]) * h / segLen ? 1 : 0;
                            }
                            return g;
                        };
                        // ... and the strand of the slab above that strand g of slab j hangs from
                        auto parentGroup = [&](int j, int g) {
                            int seen = 0, prev = 0;
                            for (const auto& sm : seams) {
                                if (seen == g) {
                                    break;
                                }
                                if (sm.open <= j) {
                                    ++seen;
                                    prev += sm.open <= j - 1 ? 1 : 0;
                                }
                            }
                            return prev;
                        };
                        std::vector<std::vector<std::vector<std::uint32_t>>> gtris(static_cast<std::size_t>(n));
                        std::vector<std::vector<std::int32_t>>               pieceAt(static_cast<std::size_t>(n));
                        for (int j = 0; j < n; ++j) {
                            const auto groups = 1 + static_cast<std::size_t>(std::ranges::count_if(seams, [&](const Seam& sm) { return sm.open <= j; }));
                            gtris[j].resize(groups);
                            pieceAt[j].assign(groups, -1);
                            for (const auto ti : segTris[j]) {
                                const auto& t = tris[ti];
                                gtris[j][groupOf(j, (wpos[t.v[0]] + wpos[t.v[1]] + wpos[t.v[2]]) * (1.0f / 3.0f))].push_back(ti);
                            }
                        }
                        // how much each strand of each slab shows
                        std::vector<std::vector<float>> shows(static_cast<std::size_t>(n));
                        for (int j = 0; j < n; ++j) {
                            shows[j].assign(gtris[j].size(), 0.0f);
                        }
                        float showsAll = 0.0f;
                        for (int r = 0; r < rows; ++r) {
                            const float h = static_cast<float>(r) * cell;
                            const int   j = std::clamp(static_cast<int>(h / segLen), 0, n - 1);
                            for (int c = 0; c < cols; ++c) {
                                const float o = opaque[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c)];
                                if (o <= 0.0f) {
                                    continue;
                                }
                                const float sAt = smin + static_cast<float>(c) * cell;
                                std::size_t g = 0;
                                for (const auto& sm : seams) {
                                    g += sm.open <= j && sAt > sm.c[j] + (sm.c[j + 1] - sm.c[j]) * (h - segLen * static_cast<float>(j)) / segLen ? 1 : 0;
                                }
                                shows[j][g] += o;
                                showsAll += o;
                            }
                        }
                        const float                kShows = showsAll >= 4.0f ? 2.0f : -1.0f;  // (a card that shows nothing at all: as it was)
                        const Piece                own = res.pieces[i];
                        bool                       ownUsed = false;
                        std::vector<std::uint32_t> border;
                        for (int j = 0; j < n; ++j) {
                            for (std::size_t g = 0; g < gtris[j].size(); ++g) {
                                const auto& gt = gtris[j][g];
                                if (gt.empty()) {
                                    continue;
                                }
                                if (shows[j][g] < kShows) {
                                    // nothing to see on it: it stays with what the plant draws, and is no draw of its own
                                    for (const auto ti : gt) {
                                        res.pieceOfTri[tris[ti].src][tris[ti].local] = -1;
                                    }
                                    res.pieceTris -= std::min(res.pieceTris, static_cast<std::uint32_t>(gt.size()));
                                    continue;
                                }
                                // the strand above it (the nearest that is a piece)
                                std::int32_t above = -1;
                                if (j > 0) {
                                    int jj = j - 1, gg = parentGroup(j, static_cast<int>(g));
                                    while (jj > 0 && pieceAt[jj][gg] < 0) {
                                        gg = parentGroup(jj, gg);
                                        --jj;
                                    }
                                    above = pieceAt[jj][gg];
                                }
                                const float cut = segLen * static_cast<float>(j);
                                // where it starts: its vertices on the border above it
                                float low = 1e9f;
                                for (const auto ti : gt) {
                                    for (const auto v : tris[ti].v) {
                                        low = std::min(low, Dot(wpos[v] - pivot, axis));
                                    }
                                }
                                const float upper = j == 0 ? low + 0.25f * segLen : cut + 2.0f * eps;
                                border.clear();
                                for (const auto ti : gt) {
                                    for (const auto v : tris[ti].v) {
                                        if (Dot(wpos[v] - pivot, axis) <= upper) {
                                            border.push_back(v);
                                        }
                                    }
                                }
                                std::ranges::sort(border);
                                border.erase(std::unique(border.begin(), border.end()), border.end());
                                V3 top = pivot + axis * cut;
                                if (!border.empty()) {
                                    top = V3{};
                                    for (const auto v : border) {
                                        top = top + wpos[v];
                                    }
                                    top = top * (1.0f / static_cast<float>(border.size()));
                                }
                                const bool whole = j == 0 && gtris[0].size() == 1;  // the first slab, not parted: as it was
                                const V3   at = whole ? pivot : j == 0 ? pivot + lat * Dot(top - pivot, lat) : top - axis * (Dot(top - pivot, axis) - cut);
                                const bool start = above < 0;  // nothing above it is a piece: it hangs from what the card hung from
                                float      spread = 0.0f;
                                for (const auto v : border) {
                                    const V3 d = wpos[v] - at;
                                    const V3 perp = d - axis * Dot(d, axis);
                                    spread += Dot(perp, perp);
                                }
                                const float anchor = whole ? own.anchorRadius : border.empty() ? own.anchorRadius / static_cast<float>(gtris[j].size()) :
                                                                                               std::sqrt(spread / static_cast<float>(border.size()));
                                std::int32_t index = static_cast<std::int32_t>(i);
                                if (start) {
                                    if (ownUsed) {
                                        index = static_cast<std::int32_t>(res.pieces.size());
                                        res.pieces.push_back(own);
                                        ptris.emplace_back();
                                    }
                                    ownUsed = true;
                                    auto& p = res.pieces[index];
                                    p.pivot = at;
                                    p.card = static_cast<std::int32_t>(i);
                                    ptris[index] = gt;
                                    finish(p, gt, nullptr, false);
                                    p.anchorRadius = anchor;
                                    p.shear = own.shear || j > 0;
                                    p.reach = hmax - cut;
                                } else {
                                    Piece q;
                                    q.parent = above;
                                    q.kind = own.kind;
                                    q.chain = true;
                                    q.hinged = own.hinged;
                                    q.shear = true;
                                    q.axis = axis;
                                    q.zmin = own.zmin;
                                    q.pivot = at;
                                    q.card = static_cast<std::int32_t>(i);
                                    index = static_cast<std::int32_t>(res.pieces.size());
                                    finish(q, gt, nullptr, false);
                                    q.anchorRadius = anchor;
                                    q.reach = hmax - cut;
                                    res.pieces.push_back(std::move(q));
                                    ptris.push_back(gt);
                                    ++res.segments;
                                }
                                pieceAt[j][g] = index;
                                for (const auto ti : gt) {
                                    res.pieceOfTri[tris[ti].src][tris[ti].local] = static_cast<std::int16_t>(index);
                                }
                            }
                        }
                        // what sat on the card sits on the strand it grows from
                        for (std::size_t j2 = 0; j2 < first; ++j2) {
                            if (res.pieces[j2].parent != static_cast<std::int32_t>(i)) {
                                continue;
                            }
                            int lv = std::clamp(static_cast<std::int32_t>(std::floor(Dot(res.pieces[j2].pivot - pivot, axis) / segLen)), 0, n - 1);
                            int gg = groupOf(lv, res.pieces[j2].pivot);
                            while (lv > 0 && pieceAt[lv][gg] < 0) {
                                gg = parentGroup(lv, gg);
                                --lv;
                            }
                            res.pieces[j2].parent = pieceAt[lv][gg] >= 0 ? pieceAt[lv][gg] : ownUsed ? static_cast<std::int32_t>(i) : own.parent;
                        }
                        res.partings += static_cast<std::uint32_t>(seams.size());
                        res.partedCards += seams.empty() ? 0 : 1;
                        ++res.split;
                        continue;
                    }
                    for (int sgm = 1; sgm < n; ++sgm) {
                        const float cut = segLen * static_cast<float>(sgm);
                        Piece       q;
                        q.parent = indexOf[sgm - 1];
                        q.kind = res.pieces[i].kind;
                        q.chain = true;
                        q.hinged = res.pieces[i].hinged;
                        q.shear = true;
                        q.axis = axis;
                        q.zmin = res.pieces[i].zmin;
                        q.pivot = pivot + axis * cut;
                        if (!cutPts[sgm].empty()) {
                            V3 sum;
                            for (const auto& x : cutPts[sgm]) {
                                sum = sum + x;
                            }
                            q.pivot = sum * (1.0f / static_cast<float>(cutPts[sgm].size()));
                            q.pivot = q.pivot - axis * (Dot(q.pivot - pivot, axis) - cut);
                        }
                        float spread = 0.0f;
                        for (const auto& x : cutPts[sgm]) {
                            const V3 d = x - q.pivot;
                            spread += Dot(d, d);
                        }
                        indexOf[sgm] = static_cast<std::int32_t>(res.pieces.size());
                        for (const auto ti : segTris[sgm]) {
                            res.pieceOfTri[tris[ti].src][tris[ti].local] = static_cast<std::int16_t>(indexOf[sgm]);
                        }
                        finish(q, segTris[sgm], nullptr, false);
                        q.anchorRadius = cutPts[sgm].empty() ? res.pieces[i].anchorRadius : std::sqrt(spread / static_cast<float>(cutPts[sgm].size()));
                        q.reach = hmax - cut;
                        res.pieces.push_back(std::move(q));
                        ptris.push_back(segTris[sgm]);
                        ++res.segments;
                    }
                    for (std::size_t j = 0; j < first; ++j) {
                        if (res.pieces[j].parent == static_cast<std::int32_t>(i)) {
                            const float h = Dot(res.pieces[j].pivot - pivot, axis);
                            res.pieces[j].parent = indexOf[std::clamp(static_cast<std::int32_t>(std::floor(h / segLen)), 0, n - 1)];
                        }
                    }
                    ptris[i] = segTris[0];
                    const float anchor = res.pieces[i].anchorRadius;
                    const bool  shear = res.pieces[i].shear;
                    finish(res.pieces[i], ptris[i], nullptr, false);
                    res.pieces[i].anchorRadius = anchor;
                    res.pieces[i].shear = shear;
                    res.pieces[i].reach = hmax;
                    ++res.split;
                }
                for (std::size_t s = 0; s < a_sources.size(); ++s) {
                    if (res.addedVerts[s].empty()) {
                        lidx[s].clear();
                    }
                    res.newIdx[s] = std::move(lidx[s]);
                }
            }
            if (res.pieces.size() > first) {
                // parents before their children again
                std::vector<std::int32_t> depth(res.pieces.size(), -1);
                for (std::size_t i = 0; i < res.pieces.size(); ++i) {
                    std::int32_t d = 0;
                    for (auto a = res.pieces[i].parent; a >= 0 && d < 64; a = res.pieces[a].parent) {
                        ++d;
                    }
                    depth[i] = d;
                }
                std::vector<std::int32_t> order(res.pieces.size());
                for (std::size_t i = 0; i < order.size(); ++i) {
                    order[i] = static_cast<std::int32_t>(i);
                }
                std::stable_sort(order.begin(), order.end(), [&](std::int32_t a, std::int32_t b) { return depth[a] < depth[b]; });
                std::vector<std::int32_t> newOf(res.pieces.size());
                std::vector<Piece>        sorted;
                sorted.reserve(res.pieces.size());
                for (std::size_t k = 0; k < order.size(); ++k) {
                    newOf[order[k]] = static_cast<std::int32_t>(k);
                    sorted.push_back(std::move(res.pieces[order[k]]));
                }
                for (auto& q : sorted) {
                    if (q.parent >= 0) {
                        q.parent = newOf[q.parent];
                    }
                }
                res.pieces = std::move(sorted);
                for (auto& map : res.pieceOfTri) {
                    for (auto& pc : map) {
                        if (pc >= 0) {
                            pc = static_cast<std::int16_t>(newOf[pc]);
                        }
                    }
                }
            }
        }
        // Add the ivy after the ordinary roots have been cut. Preserve its original
        // triangles and use the same contact sampling and bounds as other pieces.
        if (!ivy.empty()) {
            const auto used = static_cast<std::uint32_t>(std::count_if(res.pieces.begin(), res.pieces.end(),
                [](const Piece& p) { return p.parent < 0; }));
            const auto limit = a_params.maxPieces - std::min(used, a_params.maxPieces);
            // Fixed parts of the root tubes helped locate the hinges, but
            // their many opposing faces are not the cliff behind the ivy.
            std::vector<bool> moving(res.pieceOfTri.size());
            for (std::size_t i = 0; i < moving.size(); ++i) {
                const auto& ids = res.pieceOfTri[i];
                moving[i] = std::any_of(ids.begin(), ids.end(), [](auto id) { return id >= 0; });
            }
            std::erase_if(wall, [&](const Wall& w) { return moving[w.source]; });

            // The original hanging roots can share a cliff with the ivy.
            // Cache nearby support planes once, after the last strand split.
            for (auto& root : res.pieces) {
                for (const auto& q : root.samples) {
                    const Wall* nearFace = nullptr;
                    wallDistance(q, 96.0f, &nearFace);
                    if (nearFace) {
                        const float gap = Dot(q - nearFace->a, nearFace->n);
                        if (gap > 0.1f) {
                            root.rock.push_back({ q, nearFace->n, gap * 0.95f });
                        }
                    }
                }
            }
            auto groups = IvyGroups(ivy, wpos, a_sources, limit, res);
            const auto start = static_cast<std::uint32_t>(tris.size());
            tris.insert(tris.end(), ivy.begin(), ivy.end());
            for (auto& group : groups) {
                if (group.empty() || res.pieces.size() >= 32767) {
                    continue;
                }
                V3 lo{ 1e9f, 1e9f, 1e9f }, hi{ -1e9f, -1e9f, -1e9f };
                for (auto& i : group) {
                    i += start;
                    const auto& t = tris[i];
                    res.pieceOfTri[t.src][t.local] = static_cast<std::int16_t>(res.pieces.size());
                    const auto& source = a_sources[t.src];
                    for (int k = 0; k < 3; ++k) {
                        const V3& p = source.pos[source.idx[t.local * 3 + k]];
                        lo = { std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z) };
                        hi = { std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z) };
                    }
                }
                Piece p;
                p.cliffIvy = p.hinged = p.shear = true;
                p.pivot = { (lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, hi.z };
                p.axis = { 0.0f, 0.0f, -1.0f };
                p.zmin = lo.z;
                p.reach = hi.z - lo.z;
                finish(p, group, nullptr, false);

                // A vertex h below the anchor travels h * (turn x axis).
                // Bound that displacement against each reachable rock face.
                // The motion is affine, so the three corners bound the whole
                // triangle. A stem already touching the rock may slide out.
                const float cap = IvyTravel(p), travel = cap * p.reach;
                for (const auto& w : wall) {
                    if (w.hi.z < lo.z || w.lo.z > hi.z || w.hi.x < lo.x - travel || w.lo.x > hi.x + travel ||
                        w.hi.y < lo.y - travel || w.lo.y > hi.y + travel) {
                        continue;
                    }
                    const V3 dir = Cross(p.axis, w.n);
                    const float len = Len(dir);
                    if (len < 1e-4f) {
                        continue;
                    }
                    float room = cap;
                    for (auto i : group) {
                        const auto& t = tris[i];
                        const auto& source = a_sources[t.src];
                        const auto* idx = &source.idx[t.local * 3];
                        const auto &a = source.pos[idx[0]], &b = source.pos[idx[1]], &c = source.pos[idx[2]];
                        const float bottom = std::min({ a.z, b.z, c.z });
                        const float reach = (hi.z - bottom) * cap;
                        if (bottom > w.hi.z || std::max({ a.z, b.z, c.z }) < w.lo.z ||
                            std::min({ a.x, b.x, c.x }) > w.hi.x + reach || std::max({ a.x, b.x, c.x }) < w.lo.x - reach ||
                            std::min({ a.y, b.y, c.y }) > w.hi.y + reach || std::max({ a.y, b.y, c.y }) < w.lo.y - reach) {
                            continue;
                        }
                        for (int k = 0; k < 3; ++k) {
                            const auto& q = source.pos[idx[k]];
                            const float h = hi.z - q.z, gap = Dot(q - w.a, w.n);
                            if (h > 1e-4f && gap >= -1.0f) {
                                room = std::min(room, std::max(0.0f, gap - 0.5f) / (len * h));
                            }
                        }
                        if (room == 0.0f) {
                            break;
                        }
                    }
                    if (room < cap) {
                        p.limits.push_back({ dir * (1.0f / len), room });
                    }
                }
                res.pieces.push_back(std::move(p));
                res.pieceTris += static_cast<std::uint32_t>(group.size());
                ++res.hinged;
            }
        }
        for (auto& q : res.pieces) {
            q.triCount = 0;
        }
        for (const auto& map : res.pieceOfTri) {
            for (const auto pc : map) {
                if (pc >= 0) {
                    ++res.pieces[pc].triCount;
                }
            }
        }
        // bounds of a piece with everything that sits on it
        for (std::size_t i = res.pieces.size(); i-- > 0;) {
            const auto& p = res.pieces[i];
            if (p.parent >= 0) {
                auto&       q = res.pieces[p.parent];
                const float d = Dist(q.treeBoundCenter, p.treeBoundCenter) + p.treeBoundRadius;
                q.treeBoundRadius = std::max(q.treeBoundRadius, d);
            }
        }
        res.millis = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
        return res;
    }
}
