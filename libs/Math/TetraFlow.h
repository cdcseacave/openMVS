////////////////////////////////////////////////////////////////////
// TetraFlow.h
//
// Copyright 2026 cDc@seacave
// Distributed under the Boost Software License, Version 1.0
// (See http://www.boost.org/LICENSE_1_0.txt)

#ifndef _MATH_TETRAFLOW_H_
#define _MATH_TETRAFLOW_H_


// I N C L U D E S /////////////////////////////////////////////////

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <vector>
#if defined(__has_include)
#if __has_include(<version>)
#include <version>
#endif
#endif
#if defined(__cpp_lib_bitops) && __cpp_lib_bitops >= 201907L
#include <bit>
#endif


// D E F I N E S ///////////////////////////////////////////////////

// software prefetch (no-op on compilers without a builtin; may be overridden)
#ifndef TETRAFLOW_PREFETCH
#if defined(__GNUC__) || defined(__clang__)
#define TETRAFLOW_PREFETCH(ptr) __builtin_prefetch(ptr)
#elif defined(_MSC_VER) && (defined(_M_IX86) || defined(_M_X64))
#include <xmmintrin.h>
#define TETRAFLOW_PREFETCH(ptr) _mm_prefetch(reinterpret_cast<const char*>(ptr), _MM_HINT_T0)
#else
#define TETRAFLOW_PREFETCH(ptr) static_cast<void>(ptr)
#endif
#endif
// branch hints (no-ops on compilers without the builtin)
#if defined(__GNUC__) || defined(__clang__)
#define TETRAFLOW_LIKELY(cond) __builtin_expect(!!(cond), 1)
#define TETRAFLOW_UNLIKELY(cond) __builtin_expect(!!(cond), 0)
#else
#define TETRAFLOW_LIKELY(cond) (cond)
#define TETRAFLOW_UNLIKELY(cond) (cond)
#endif

// C++20 branch attributes (empty in C++17)
#if defined(__has_cpp_attribute) && __cplusplus >= 202002L
#if __has_cpp_attribute(likely) >= 201803L && __has_cpp_attribute(unlikely) >= 201803L
#define TETRAFLOW_LIKELY_BRANCH [[likely]]
#define TETRAFLOW_UNLIKELY_BRANCH [[unlikely]]
#endif
#endif
#ifndef TETRAFLOW_LIKELY_BRANCH
#define TETRAFLOW_LIKELY_BRANCH
#define TETRAFLOW_UNLIKELY_BRANCH
#endif

// bookkeeping used only by assertions
#ifndef _RELEASE
#define TETRAFLOW_DEBUG(...) __VA_ARGS__
#else
#define TETRAFLOW_DEBUG(...)
#endif


namespace SEACAVE {

// S T R U C T S ///////////////////////////////////////////////////

// Independent implementation of the incremental breadth-first search max-flow algorithm
// (A. V. Goldberg, S. Hed, H. Kaplan, R. E. Tarjan, R. F. Werneck, "Maximum flows by incremental
// breadth-first search", ESA 2011), written from a behavioral description of the published method,
// with the data structures specialized for graphs in which every node has exactly four arcs (the
// dual graph of a tetrahedralization: one node per cell, one edge per facet shared by two cells).
// No source code of any existing max-flow implementation was consulted while writing it.
//
// Two breadth-first trees are maintained in the residual graph: S grows from the source (positive
// labels = tree depth), T grows from the sink (negative labels); free nodes have label 0. The trees
// grow one full level at a time; whenever a tree arc reaches a node of the other tree the augmenting
// path is saturated and the orphaned sub-trees are re-attached (or relabeled deeper, or freed) by the
// adoption procedure. The flow is maximum when one of the trees can no longer grow.
//
// The S side of the augmentations is settled in batches: an augmentation pushes the bottleneck on
// the bridge and the T path right away and only records the amount as a deficit at its S endpoint;
// one level-ordered sweep at the end of the growth pass pulls every deficit down the tree to the
// source roots, so each S tree arc is traversed once per pass however many paths used it. A deficit
// node that loses its tree keeps the deficit while free, until S re-adopts it or T reaches it (it
// then becomes a sink root worth exactly the flow already pushed towards it).
//
// Every node occupies exactly one 64-byte cache line holding its four arcs and all its tree state.
class TetraFlow
{
public:
	using NodeID = uint32_t;
	using Cap = float;
	using Label = int32_t;
	static constexpr NodeID NO_NODE = ~NodeID(0);
	static constexpr size_t MAX_NODES = size_t(0x7FFFFFFF);

	TetraFlow() = default;
	// same as Reset(numNodes)
	explicit TetraFlow(size_t numNodes) { Reset(numNodes); }
	TetraFlow(TetraFlow&&) = default;
	TetraFlow& operator=(TetraFlow&&) = default;

	// (re)allocate storage for numNodes nodes; all capacities zero; any previous state is discarded
	void Reset(size_t numNodes) {
		ASSERT(numNodes <= MAX_NODES);
		storage.clear();
		// reuse the buffer unless it is too small or wastefully large
		if (storage.capacity() < numNodes || storage.capacity() > numNodes + numNodes/2) {
			std::vector<Node>().swap(storage);
			storage.reserve(numNodes);
		}
		storage.resize(numNodes); // value-initialized: all zero
		ASSERT(storage.empty() || reinterpret_cast<uintptr_t>(storage.data()) % alignof(Node) == 0);
		SetRange(storage.data(), 0, numNodes);
		ResetSolverState();
	}

	// free all storage (the object can be reused with Reset())
	void Release() { *this = TetraFlow(); }

	// accumulate terminal capacities of node n (may be called several times for the same node)
	void AddNode(NodeID n, Cap capSource, Cap capSink) {
		ASSERT(n < last);
		Node& node = nodes[n];
		ASSERT(IsValidCapacitySum(node.excess, capSource));
		ASSERT(IsValidCapacitySum(node.capSink, capSink));
		node.excess += capSource;  // holds the accumulated source capacity until ComputeMaxFlow()
		node.capSink += capSink;   // aliases the (unused until then) prev link
	}

	// add the undirected edge (u,v) with capacity capUV for u->v and capVU for v->u;
	// called exactly once per edge; u != v; every node must end up with at most 4 edges
	void AddEdge(NodeID u, NodeID v, Cap capUV, Cap capVU) {
		ASSERT(u < last && v < last && u != v);
		ASSERT(IsValidCapacitySum(capUV, capVU));
		Node& nu = nodes[u];
		Node& nv = nodes[v];
		ASSERT(nu.fill != SLOT_MASK && nv.fill != SLOT_MASK);
		const unsigned iu = FreeSlot(nu.fill);
		const unsigned iv = FreeSlot(nv.fill);
		nu.head[iu] = v; nu.rcap[iu] = capUV; SetRev(nu, iu, iv); nu.fill |= Bit(iu);
		nv.head[iv] = u; nv.rcap[iv] = capVU; SetRev(nv, iv, iu); nv.fill |= Bit(iv);
	}

	// slot-addressed construction, the alternative to AddNode()/AddEdge() for callers that assign the
	// slots themselves (e.g. slot i of a tetrahedron = its facet i): the capacities are accumulated in
	// place through EdgeCapacity() / SourceCapacity() / SinkCapacity() and the edge is linked with
	// LinkEdge() at any time before ComputeMaxFlow(), so that no separate per-node weight storage is
	// needed while the weights are being gathered; every capacity must be finite and non-negative by
	// the time ComputeMaxFlow() is called

	// link slot iu of node u with slot iv of node v; called exactly once per edge; u != v;
	// the capacities of the two arcs are whatever EdgeCapacity() accumulated (and keeps accumulating)
	void LinkEdge(NodeID u, unsigned iu, NodeID v, unsigned iv) {
		ASSERT(u < last && v < last && u != v);
		ASSERT(iu < NUM_SLOTS && iv < NUM_SLOTS);
		Node& nu = nodes[u];
		Node& nv = nodes[v];
		ASSERT(!(nu.fill & Bit(iu)) && !(nv.fill & Bit(iv)));
		nu.head[iu] = v; SetRev(nu, iu, iv); nu.fill |= Bit(iu);
		nv.head[iv] = u; SetRev(nv, iv, iu); nv.fill |= Bit(iv);
	}

	// capacity of the arc leaving node n through slot i (construction only: zero after Reset(),
	// assign or accumulate freely until ComputeMaxFlow(); an arc left unlinked is dropped by Init())
	[[nodiscard]] Cap& EdgeCapacity(NodeID n, unsigned i) noexcept { ASSERT(n < last && i < NUM_SLOTS); return nodes[n].rcap[i]; }
	[[nodiscard]] Cap EdgeCapacity(NodeID n, unsigned i) const noexcept { ASSERT(n < last && i < NUM_SLOTS); return nodes[n].rcap[i]; }
	// source capacity of node n (construction only, same rules as EdgeCapacity())
	[[nodiscard]] Cap& SourceCapacity(NodeID n) noexcept { ASSERT(n < last); return nodes[n].excess; }
	[[nodiscard]] Cap SourceCapacity(NodeID n) const noexcept { ASSERT(n < last); return nodes[n].excess; }
	// sink capacity of node n (construction only, same rules as EdgeCapacity())
	[[nodiscard]] Cap& SinkCapacity(NodeID n) noexcept { ASSERT(n < last); return nodes[n].capSink; }
	[[nodiscard]] Cap SinkCapacity(NodeID n) const noexcept { ASSERT(n < last); return nodes[n].capSink; }

	// finalize the graph and compute the maximum flow; returns its value; call once;
	// numBlocks > 1 solves the graph in blocks of consecutive node ids first, in parallel if OpenMP is
	// enabled (see SolveBlocks()): worth it if neighbor nodes have mostly close ids; the result depends
	// on the number of blocks (rounding of the flow, choice among equal cuts), not on the number of threads
	double ComputeMaxFlow(size_t numBlocks = 1) {
		ASSERT(IsValidGraph());
		ASSERT(numBlocks > 0);
		const double folded = FoldTerminals();
		return folded + (numBlocks > 1 ? SolveBlocks(numBlocks) : Solve());
	}

	// true if node n is on the source side of the minimum cut (valid after ComputeMaxFlow):
	// if T could not grow it is exactly the set of nodes that can still reach the sink and everything
	// else is on the source side; otherwise S is exactly the set of nodes reachable from the source
	[[nodiscard]] bool IsNodeOnSrcSide(NodeID n) const noexcept {
		ASSERT(n < last);
		const Label label = nodes[n].label;
		return label > 0 || (label == 0 && frontierT.empty());
	}

	// number of nodes
	[[nodiscard]] size_t GetNumNodes() const noexcept { return last; }

	// optimality check for tests: breadth-first search from all nodes with residual source capacity
	// over residual arcs must not reach a node with residual sink capacity; O(N)
	[[nodiscard]] bool CheckMaxFlow() const {
		std::vector<uint8_t> marks(last, 0);
		std::vector<NodeID> queue;
		for (size_t x = 0; x < last; ++x) {
			if (nodes[x].excess > 0) {
				marks[x] = 1;
				queue.push_back(NodeID(x));
			}
		}
		for (size_t k = 0; k < queue.size(); ++k) {
			const Node& node = nodes[queue[k]];
			for (unsigned i = 0; i < NUM_SLOTS; ++i) {
				if (node.rcap[i] <= 0)
					continue;
				const NodeID y = node.head[i];
				if (marks[y])
					continue;
				if (nodes[y].excess < 0)
					return false;
				marks[y] = 1;
				queue.push_back(y);
			}
		}
		return true;
	}


private:
	using Slot = uint8_t;
	static constexpr unsigned NUM_SLOTS = 4;
	static constexpr Slot NO_SLOT = 0xFF;
	static constexpr size_t PREFETCH_DIST = 4; // scan-list look-ahead (in entries) of the node-line prefetch during growth

	// one node = one cache line: the four arcs (residual capacity and neighbor id per slot) and the
	// complete tree state, so that every step of a path walk touches a single line
	struct alignas(64) Node {
		Cap rcap[NUM_SLOTS];      // residual capacity of the arc through slot i (this node -> head[i])
		NodeID head[NUM_SLOTS];   // neighbor reached through slot i
		Cap excess;               // residual source capacity (> 0, S root) or minus the residual sink capacity (< 0, T root); 0 otherwise
		Label label;              // depth in S (> 0), minus the depth in T (< 0), or 0 if free
		NodeID next;              // link for the orphan list and the buckets
		union {
			NodeID prev;          // link for the buckets
			Cap capSink;          // accumulated sink capacity during construction (prev is unused until ComputeMaxFlow)
		};
		NodeID parent;            // parent node id (== head[parentSlot], cached to shorten the walks)
		Cap deficit;              // flow pushed towards the sink but not yet received from the parent (S nodes only)
		uint16_t lastAugTs;       // timestamp of the last push phase in which the node was orphaned
		Slot parentSlot;          // slot towards the parent, NO_SLOT for roots and free nodes
		uint8_t isParentCurr;     // true if the slots before parentSlot are known useless as parent arcs at the current label
		uint8_t revres;           // bit i set iff the reverse arc head[i] -> this node has residual capacity
		uint8_t revSlots;         // 2 bits per slot: the slot of head[i] through which it sees this node back
		uint8_t children;         // bit i set iff head[i] is a child of this node in its tree
		union {
			uint8_t fill;         // bit i set iff slot i is linked (construction only)
			uint8_t listState;    // debug-only: which intrusive list holds the node (LIST_NONE/LIST_ORPHAN/LIST_BUCKET)
		};
	};
	static_assert(sizeof(Node) == 64, "a node must occupy exactly one cache line");
	static_assert(alignof(Node) == 64, "a node must be cache-line aligned");

	static constexpr uint8_t SETTLED = 2; // value of isParentCurr marking a node settled by the block solver
	enum : uint8_t { LIST_NONE = 0, LIST_ORPHAN = 1, LIST_BUCKET = 2 };
	using AugTs = uint16_t; // wraps around: harmless, it only feeds the unique-orphan heuristic

	// finite and non-negative (false for NaN)
	static constexpr bool IsValidCap(Cap c) noexcept { return c >= 0 && c <= std::numeric_limits<Cap>::max(); }
	static constexpr bool IsValidCapacitySum(Cap first, Cap second) noexcept {
		return IsValidCap(first) && IsValidCap(second) &&
			double(first) + double(second) <= double(std::numeric_limits<Cap>::max());
	}
	static constexpr uint8_t Bit(unsigned i) noexcept { return uint8_t(1u << i); }
	static constexpr uint8_t SLOT_MASK = uint8_t((1u << NUM_SLOTS) - 1); // all slots linked
	// lowest slot not linked yet (mask != SLOT_MASK)
	static unsigned FreeSlot(uint8_t mask) noexcept { unsigned i = 0; while (mask & Bit(i)) ++i; return i; }
	// index of the lowest set bit of a non-zero mask
	static unsigned LowestBit(unsigned mask) noexcept {
		ASSERT(mask != 0);
		#if defined(__cpp_lib_bitops) && __cpp_lib_bitops >= 201907L
		return unsigned(std::countr_zero(mask));
		#elif defined(__GNUC__) || defined(__clang__)
		return unsigned(__builtin_ctz(mask));
		#else
		unsigned i = 0;
		while (!(mask & (1u << i)))
			++i;
		return i;
		#endif
	}
	// rev(x,i): slot of head[i] through which it sees x back
	static unsigned Rev(const Node& node, unsigned i) noexcept { return (node.revSlots >> (2*i)) & 3u; }
	static void SetRev(Node& node, unsigned i, unsigned j) noexcept { node.revSlots = uint8_t((node.revSlots & ~(3u << (2*i))) | (j << (2*i))); }
	// signed label of the level L in tree S/T
	template <bool S>
	static constexpr Label Sgn(Label L) noexcept { return S ? L : -L; }
	// residual arc in the growth direction of the tree: away from the root (S: x->y, T: y->x)
	template <bool S>
	static bool Forward(const Node& node, unsigned i) noexcept { return S ? node.rcap[i] > 0 : ((node.revres >> i) & 1u) != 0; }
	// residual arc towards the root of the tree (S: y->x, T: x->y): the candidate-parent direction
	template <bool S>
	static bool Backward(const Node& node, unsigned i) noexcept { return S ? ((node.revres >> i) & 1u) != 0 : node.rcap[i] > 0; }
	// a root or a node with a parent (as opposed to a pending orphan waiting in a bucket)
	static bool IsAttached(const Node& node) noexcept { return node.excess != 0 || node.parentSlot != NO_SLOT; }
	// the parent of an attached node
	static NodeID ParentOf(const Node& node) noexcept { return node.head[node.parentSlot]; }
	template <bool S>
	std::vector<NodeID>& Frontier() noexcept { if constexpr (S) return frontierS; else return frontierT; }
	template <bool S>
	Label Top() const noexcept { return S ? levelS : levelT; }
	template <bool S>
	uint64_t& UniqOrphans() noexcept { if constexpr (S) return uniqOrphansS; else return uniqOrphansT; }

	void ResetSolverState() noexcept {
		frontierS.clear();
		frontierT.clear();
		scan.clear();
		orphanHead = orphanTail = NO_NODE;
		bucketMaxLevel = 0;
		for (std::vector<NodeID>& level: deficitQueue)
			level.clear();
		maxDeficitLevel = 0;
		pendingFree.clear();
		levelS = levelT = 1;
		uniqOrphansS = uniqOrphansT = 0;
		augTs = 0;
		flow = 0;
	}

	// validate all construction data before changing it: paired residuals must remain representable
	// when flow moves between directions, and a node's total incident residual capacity bounds the
	// largest deficit that can collect there during a batched source-side augmentation
	bool IsValidGraph() const noexcept {
		for (size_t x = 0; x < last; ++x) {
			const Node& node = nodes[x];
			if (!IsValidCap(node.excess) || !IsValidCap(node.capSink))
				return false;
			double incidentCapacity = 0;
			for (unsigned i = 0; i < NUM_SLOTS; ++i) {
				if (!(node.fill & Bit(i)))
					continue;
				const NodeID y = node.head[i];
				if (y >= last || y == x)
					return false;
				const unsigned j = Rev(node, i);
				const Node& reverseNode = nodes[y];
				if (!(reverseNode.fill & Bit(j)) || reverseNode.head[j] != x || Rev(reverseNode, j) != i)
					return false;
				const Cap cap = node.rcap[i];
				const Cap reverseCap = reverseNode.rcap[j];
				if (!IsValidCapacitySum(cap, reverseCap))
					return false;
				incidentCapacity += double(cap) + double(reverseCap);
				if (incidentCapacity > double(std::numeric_limits<Cap>::max()))
					return false;
			}
		}
		return true;
	}

	// arc entering a block: from the outside node nodes[node].head[slot] to the inside node
	struct CutArc {
		NodeID node;
		Slot slot;
		Cap cap; // its residual capacity
	};
	void SetRange(Node* _nodes, size_t _first, size_t _last) noexcept { nodes = _nodes; first = _first; last = _last; }
	bool IsInside(NodeID x) const noexcept { return x >= first && x < last; }
	static bool IsSettled(const Node& node) noexcept { return node.isParentCurr == SETTLED; }

	// fold the terminal capacities into the initial flow (returned) and fill the unused slots with
	// zero-capacity self-arcs
	double FoldTerminals() {
		double folded = 0;
		for (size_t x = first; x < last; ++x) {
			Node& node = nodes[x];
			for (unsigned i = 0; i < NUM_SLOTS; ++i) {
				if (node.fill & Bit(i))
					continue;
				node.head[i] = NodeID(x);
				node.rcap[i] = 0;
				SetRev(node, i, i);
			}
			const Cap capSource = node.excess;
			const Cap capSink = node.capSink;
			folded += double(std::min(capSource, capSink));
			node.excess = capSource - capSink;
			node.deficit = 0;
			node.isParentCurr = 0;
		}
		return folded;
	}

	// Bottom-up block solver. The nodes are split in blocks of consecutive ids, each block is solved
	// alone, and groups of FAN_IN neighbor blocks are merged and solved again until one is left; the
	// last pass sees the entire graph, so the result is a maximum flow whatever the previous ones did.
	//
	// The reconstruction graph has sinks everywhere but only a few sources (the camera cells), so a
	// block cannot wait for the flow to arrive from outside. It is solved as if the outside could
	// supply every arc entering it at full capacity, and what it drew through each of these arcs then
	// becomes a demand (sink capacity) at the outside node. Moving the terminal capacities along an arc
	// like this changes the cost of every cut by the same amount, so the minimum cuts are preserved.
	//
	// The supply assumed by a block can only shrink in the later passes, so a node that is on the sink
	// side despite it is there in the final cut as well: it is settled, and skipped from then on.
	double SolveBlocks(size_t numBlocks) {
		constexpr size_t FAN_IN = 4;
		const size_t numNodes = last;
		std::vector<TetraFlow> blocks(numBlocks);
		#ifdef _OPENMP
		#pragma omp parallel for schedule(dynamic)
		#endif
		for (int64_t b = 0; b < int64_t(numBlocks); ++b) {
			blocks[b].SetRange(nodes, numNodes*b/numBlocks, numNodes*(b+1)/numBlocks);
			blocks[b].CollectCutArcs();
		}
		std::vector<double> consumed;
		double total = 0;
		while (numBlocks > 1) {
			consumed.assign(numBlocks, 0);
			#ifdef _OPENMP
			#pragma omp parallel for schedule(dynamic)
			#endif
			for (int64_t b = 0; b < int64_t(numBlocks); ++b)
				consumed[b] = blocks[b].SolveBlock();
			#ifdef _OPENMP
			#pragma omp parallel for schedule(dynamic)
			#endif
			for (int64_t b = 0; b < int64_t(numBlocks); ++b)
				consumed[b] += blocks[b].ExchangeDemands();
			for (double c: consumed)
				total += c; // summed in block order: independent of the number of threads
			std::vector<TetraFlow> merged((numBlocks + FAN_IN - 1) / FAN_IN);
			#ifdef _OPENMP
			#pragma omp parallel for schedule(dynamic)
			#endif
			for (int64_t m = 0; m < int64_t(merged.size()); ++m) {
				const size_t begin = m*FAN_IN, end = std::min(begin + FAN_IN, numBlocks);
				merged[m].SetRange(nodes, blocks[begin].first, blocks[end-1].last);
				for (size_t b = begin; b < end; ++b)
					merged[m].AttachBlock(blocks[b]);
			}
			blocks.swap(merged);
			numBlocks = blocks.size();
		}
		ASSERT(blocks.front().cutArcs.empty());
		blocks.clear();
		return total + Solve();
	}
	void CollectCutArcs() {
		for (size_t x = first; x < last; ++x)
			for (unsigned i = 0; i < NUM_SLOTS; ++i)
				if (!IsInside(nodes[x].head[i]))
					cutArcs.push_back(CutArc{NodeID(x), Slot(i), nodes[nodes[x].head[i]].rcap[Rev(nodes[x], i)]});
	}
	// call func(node, begin, end, supply) for each node with cut arcs [begin,end) and total capacity supply
	template <typename FUNC>
	void ForEachBorderNode(FUNC func) {
		for (size_t begin = 0, end; begin < cutArcs.size(); begin = end) {
			Cap supply = 0;
			for (end = begin; end < cutArcs.size() && cutArcs[end].node == cutArcs[begin].node; ++end)
				supply += cutArcs[end].cap;
			func(nodes[cutArcs[begin].node], begin, end, supply);
		}
	}
	// solve the block with the outside supplying every cut arc at full capacity; returns the source
	// capacity consumed inside; the arcs leaving the block do not take part, their capacity (known to
	// the block they enter) is replaced by the flow drawn through the opposite cut arc
	double SolveBlock() {
		double consumed = 0;
		ForEachBorderNode([&](Node& node, size_t begin, size_t end, Cap supply) {
			for (size_t a = begin; a < end; ++a)
				node.rcap[cutArcs[a].slot] = 0;
			if (node.excess < 0)
				consumed += double(std::min(supply, -node.excess));
			node.excess += supply;
		});
		consumed += Solve();
		// the final S is exactly what the supply can reach, or the final T exactly what reaches a sink
		const Label settledLabel = frontierT.empty() ? -1 : 0;
		for (size_t x = first; x < last; ++x) {
			Node& node = nodes[x];
			if (node.deficit > 0)
				FoldDeficit(node);
			if (node.label <= settledLabel) {
				node.label = -1;
				node.isParentCurr = SETTLED;
			}
		}
		ForEachBorderNode([&](Node& node, size_t begin, size_t end, Cap supply) {
			// the node's own source capacity is used before the supply; if it is so large that it absorbs
			// the supply in rounding, the full supply is drawn, which is as valid: the demand it creates
			// outside comes with as much capacity from this node to satisfy it
			const Cap left = std::max(node.excess, Cap(0));
			const Cap ownLeft = std::max(left - supply, Cap(0));
			Cap drawn = std::max(supply - (left - ownLeft), Cap(0));
			if (left > 0)
				node.excess = ownLeft;
			consumed -= double(drawn);
			for (size_t a = begin; a < end; ++a) {
				const Cap d = std::min(drawn, cutArcs[a].cap);
				node.rcap[cutArcs[a].slot] = d;
				drawn -= d;
			}
		});
		return consumed;
	}
	// turn what the other blocks drew from the nodes of this block into demand here, and take back what
	// this block drew from a settled node, which has no supply; returns the source capacity consumed
	double ExchangeDemands() {
		double consumed = 0;
		for (CutArc& arc: cutArcs) {
			Node& node = nodes[arc.node];
			const Node& outer = nodes[node.head[arc.slot]];
			const Cap drawnIn = node.rcap[arc.slot];
			const Cap drawnOut = outer.rcap[Rev(node, arc.slot)];
			Cap demand = 0;
			if (!IsSettled(node))
				demand += drawnOut;
			if (IsSettled(outer))
				demand += drawnIn;
			// no flow crosses an arc of a settled node anymore
			arc.cap = IsSettled(node) || IsSettled(outer) ? Cap(0) : arc.cap - drawnIn + drawnOut;
			if (node.excess > 0)
				consumed += double(std::min(node.excess, demand));
			node.excess -= demand;
		}
		return consumed;
	}
	// take over the cut arcs of a block merged in this one: those that are now inside become usual arcs
	void AttachBlock(const TetraFlow& block) {
		for (const CutArc& arc: block.cutArcs) {
			const Node& node = nodes[arc.node];
			const NodeID outer = node.head[arc.slot];
			if (IsInside(outer))
				nodes[outer].rcap[Rev(node, arc.slot)] = arc.cap;
			else
				cutArcs.push_back(arc);
		}
	}
	// a node still holding a deficit is a sink worth the flow it pushed and never received
	static void FoldDeficit(Node& node) noexcept {
		ASSERT(node.deficit > 0 && node.excess == 0);
		node.excess = -node.deficit;
		node.deficit = 0;
	}

	// create the tree roots from the terminal residuals and compute the reverse-residual bits
	void InitTrees() {
		ResetSolverState();
		bucketHead.assign(4, NO_NODE);
		for (size_t x = first; x < last; ++x) {
			Node& node = nodes[x];
			if (IsSettled(node))
				continue;
			node.prev = NO_NODE;
			node.next = NO_NODE;
			node.parent = NO_NODE;
			node.lastAugTs = 0;
			node.parentSlot = NO_SLOT;
			node.isParentCurr = 0;
			node.children = 0;
			node.listState = LIST_NONE;
			if (node.excess > 0) {
				node.label = 1;
				frontierS.push_back(NodeID(x));
			} else if (node.excess < 0) {
				node.label = -1;
				frontierT.push_back(NodeID(x));
			} else {
				node.label = 0;
			}
			uint8_t revres = 0;
			for (unsigned i = 0; i < NUM_SLOTS; ++i)
				if (IsInside(node.head[i]) && nodes[node.head[i]].rcap[Rev(node, i)] > 0)
					revres |= Bit(i);
			node.revres = revres;
		}
	}

	// compute the maximum flow between the terminals of the nodes in range; returns the source capacity consumed
	double Solve() {
		InitTrees();
		bool dirS = true;
		for (;;) {
			if (dirS) {
				++levelS;
				Grow<true>();
			} else {
				++levelT;
				Grow<false>();
			}
			ResolveDeficits();
			if (frontierT.empty())
				ConvertPendingFree(); // T exhausted: the free deficit nodes become sinks, T may grow again
			if (frontierS.empty() || frontierT.empty()) {
				break;
			}
			// grow next the tree that produced fewer unique orphans so far; alternate on a tie
			dirS = !((uniqOrphansT == uniqOrphansS && dirS) || uniqOrphansT < uniqOrphansS);
		}
		return flow;
	}

	// grow tree S/T by one level: scan the nodes of the current deepest level, attach their free
	// neighbors as the new level and augment along every arc that reaches the other tree
	template <bool S>
	void Grow() {
		std::vector<NodeID>& frontier = Frontier<S>();
		scan.swap(frontier);
		frontier.clear();
		const Label top = Top<S>();
		if (bucketHead.size() <= size_t(top))
			bucketHead.resize(size_t(top) + 1, NO_NODE);
		const size_t numScan = scan.size();
		for (size_t k = 0; k < numScan; ++k) {
			if (k + PREFETCH_DIST < numScan)
				TETRAFLOW_PREFETCH(&nodes[scan[k + PREFETCH_DIST]]);
			if (k + 1 < numScan) {
				const Node& nodeNext = nodes[scan[k + 1]];
				for (unsigned i = 0; i < NUM_SLOTS; ++i)
					TETRAFLOW_PREFETCH(&nodes[nodeNext.head[i]]);
			}
			ScanNode<S>(scan[k], top);
		}
	}

	// scan one node of level top-1 of tree S/T
	template <bool S>
	void ScanNode(NodeID x, Label top) {
		const Label labelScan = Sgn<S>(top - 1);
		Node& nx = nodes[x];
		if (nx.label != labelScan)
			return; // stale entry: x was relabeled or freed since it was appended to the frontier
		const Label labelChild = Sgn<S>(top);
		for (unsigned i = 0; i < NUM_SLOTS; ++i) {
			while (Forward<S>(nx, i)) {
				const NodeID y = nx.head[i];
				Node& ny = nodes[y];
				if (TETRAFLOW_LIKELY(ny.label == 0)) TETRAFLOW_LIKELY_BRANCH {
					if constexpr (!S) {
						if (ny.deficit > 0) {
							ConvertToSink(y, ny); // a free node holding a deficit becomes a sink at this level
							break;
						}
					}
					// free node: it becomes a child of x at the new level
					ny.label = labelChild;
					ny.parentSlot = Slot(Rev(nx, i));
					ny.parent = x;
					ny.isParentCurr = 0;
					nx.children |= Bit(i);
					Frontier<S>().push_back(y);
					if constexpr (S) {
						if (ny.deficit > 0)
							DeficitAdd(y, ny.label); // the sweep pulls the deficit it carried while free
					}
					break;
				}
				if (Sgn<S>(ny.label) > 0)
					break; // y is in the same tree
				// y is in the other tree: augment along source -> ... -> x -> y -> ... -> sink
				if constexpr (S)
					Augment(x, i);
				else
					Augment(y, Rev(nx, i));
				if (nx.label != labelScan)
					return; // x left this level (it is in the frontier if it was relabeled to top)
				// re-examine the same slot: y may still be in the other tree, or be free now
			}
		}
	}

	// bottleneck of the augmenting path on the T side given the bridge residual d: walk from y down to
	// its T root (tree arc n -> parent), recording the path (leaf first, root last) so that the push
	// walk iterates an array instead of re-chasing the links; the S side is settled later by the
	// deficit sweep, so the bridge commits min(bridge, T bottleneck) and the source root is charged then
	Cap BottleneckT(NodeID y, Cap d) {
		const Node* nt = &nodes[y];
		pathT.clear();
		pathT.push_back(y);
		while (nt->excess == 0) {
			d = std::min(d, nt->rcap[nt->parentSlot]);
			pathT.push_back(nt->parent);
			nt = &nodes[nt->parent];
		}
		return std::min(d, -nt->excess); // residual sink capacity of the T root
	}

	// x in S, y = head[i] in T, rcap(x,i) > 0: push the bottleneck of the path x -> y -> ... -> sink
	// on the bridge and the T path now, and record it as a deficit at x for the S side
	void Augment(NodeID x, unsigned i) {
		Node& nx = nodes[x];
		const NodeID y = nx.head[i];
		Node& ny = nodes[y];
		const unsigned j = Rev(nx, i);
		ASSERT(nx.label > 0 && ny.label < 0 && nx.rcap[i] > 0);
		ASSERT(orphanHead == NO_NODE);
		Cap d = BottleneckT(y, nx.rcap[i]);
		ASSERT(d > 0);
		// push d on the bridge
		nx.rcap[i] -= d;
		ny.rcap[j] += d;
		nx.revres |= Bit(i);
		if (nx.rcap[i] > 0)
			ny.revres |= Bit(j);
		else
			ny.revres &= uint8_t(~Bit(j));
		// push on the T path and adopt the T orphans
		++augTs;
		PushT(d);
		Adopt<false>();
		// the S side is settled by the deficit sweep at the end of the growth pass: x records what it pushed
		if (nx.deficit == 0)
			DeficitAdd(x, nx.label);
		nx.deficit += d;
		ASSERT(orphanHead == NO_NODE);
	}

	// push d along the recorded T path (leaf first, root last); a saturated tree arc detaches its
	// child, and the root is detached too if it loses its terminal arc; the orphans are pushed to the
	// front of the orphan list so that the one nearest the root is processed first
	void PushT(Cap d) {
		const size_t len = pathT.size();
		ASSERT(len > 0);
		for (size_t k = 0; k + 1 < len; ++k) {
			// tree arc n -> q is (n,p); q -> n gains residual
			const NodeID n = pathT[k];
			Node& pn = nodes[n];
			Node& nq = nodes[pathT[k + 1]];
			const unsigned p = pn.parentSlot;
			const unsigned r = Rev(pn, p);
			nq.rcap[r] += d;
			pn.revres |= Bit(p);
			pn.rcap[p] -= d;
			if (pn.rcap[p] == 0) {
				nq.revres &= uint8_t(~Bit(r));
				nq.children &= uint8_t(~Bit(r));
				OrphanPushFront(n);
			}
		}
		// the terminal arc of the root
		const NodeID root = pathT[len - 1];
		Node& pr = nodes[root];
		pr.excess += d;
		if (pr.excess == 0)
			OrphanPushFront(root); // the root lost its terminal arc
	}

	// process the orphan list of tree S/T: re-attach every orphan to a parent of the same level if
	// possible, otherwise orphan its children and relabel it deeper (directly, or through the buckets
	// of the three-pass procedure when the same nodes keep getting orphaned) or free it
	template <bool S>
	void Adopt() {
		const Label top = Top<S>();
		bool threePass = false;
		size_t numOrphans = 0, numUniq = 0;
		while (orphanHead != NO_NODE) {
			const NodeID x = OrphanPopFront();
			if (orphanHead != NO_NODE)
				TETRAFLOW_PREFETCH(&nodes[orphanHead]);
			Node& nx = nodes[x];
			ASSERT(nx.excess == 0);
			++numOrphans;
			if (nx.lastAugTs != AugTs(augTs)) {
				nx.lastAugTs = AugTs(augTs);
				++UniqOrphans<S>();
				++numUniq;
			}
			if (numOrphans >= 3*numUniq)
				threePass = true;
			const Label lx = Sgn<S>(nx.label);
			ASSERT(lx > 0 && lx <= top);
			ASSERT(lx == 1 || nx.parentSlot != NO_SLOT || !S); // converted T roots can be at any level
			// (a) look for a parent at the same level as before, starting from the current arc
			const unsigned start = nx.isParentCurr ? nx.parentSlot : 0;
			nx.isParentCurr = 1;
			nx.parentSlot = NO_SLOT;
			if (lx != 1) { // roots have no possible parent
				const Label want = Sgn<S>(lx - 1);
				for (unsigned i = start; i < NUM_SLOTS; ++i) {
					if (!Backward<S>(nx, i))
						continue;
					const NodeID y = nx.head[i];
					Node& ny = nodes[y];
					if (ny.label == want) {
						nx.parentSlot = Slot(i);
						nx.parent = y;
						ny.children |= Bit(Rev(nx, i));
						Attached<S>(x, nx);
						break;
					}
				}
				if (nx.parentSlot != NO_SLOT)
					continue; // adopted, label unchanged
			}
			// (b) no parent at that level: the children become orphans
			for (unsigned mask = nx.children; mask != 0; mask &= mask - 1)
				OrphanPushBack(nx.head[LowestBit(mask)]);
			nx.children = 0;
			// (c) a node of the deepest level is dropped: growth re-discovers it if it is reachable
			if (lx == top) {
				Free<S>(x, nx);
				continue;
			}
			// (d) bucket mode: the relabeling is deferred to the three-pass procedure
			if (threePass) {
				nx.label = Sgn<S>(lx + 1);
				BucketAdd(x);
				continue;
			}
			// (e) relabel: attach to the candidate parent with the lowest level
			Label best = top;
			unsigned bestSlot = NO_SLOT;
			for (unsigned i = 0; i < NUM_SLOTS; ++i) {
				if (!Backward<S>(nx, i))
					continue;
				const Label ly = Sgn<S>(nodes[nx.head[i]].label);
				if (ly > 0 && ly < best) {
					best = ly;
					bestSlot = i;
					if (best == lx)
						break; // cannot do better than lx+1: labels are BFS distances
				}
			}
			if (bestSlot != NO_SLOT) {
				const NodeID y = nx.head[bestSlot];
				nx.label = Sgn<S>(best + 1);
				nx.parentSlot = Slot(bestSlot);
				nx.parent = y;
				nodes[y].children |= Bit(Rev(nx, bestSlot));
				Attached<S>(x, nx);
				if (best + 1 == top)
					Frontier<S>().push_back(x); // it must be scanned in the next growth pass
			} else {
				Free<S>(x, nx); // no way back into the tree
			}
		}
		if (threePass)
			ThreePass<S>();
	}

	// relabel the pending orphans stored in the buckets level by level: pass 2 attaches each of them
	// to its lowest attached candidate parent (or moves it to a deeper bucket, or frees it), pass 3
	// pulls its free or deeper-pending neighbors down to the level below it
	template <bool S>
	void ThreePass() {
		const Label top = Top<S>();
		for (Label L = 2; L <= bucketMaxLevel; ++L) { // bucketMaxLevel may grow while iterating
			for (NodeID x; (x = BucketPopFront(L)) != NO_NODE; ) {
				Node& nx = nodes[x];
				ASSERT(Sgn<S>(nx.label) == L);
				if (nx.parentSlot == NO_SLOT) {
					// pass 2: the candidate parent with the lowest level among the attached nodes
					Label best = top;
					unsigned bestSlot = NO_SLOT;
					const Label dest = L - 1;
					for (unsigned i = 0; i < NUM_SLOTS; ++i) {
						if (!Backward<S>(nx, i))
							continue;
						const Node& ny = nodes[nx.head[i]];
						const Label ly = Sgn<S>(ny.label);
						if (ly > 0 && ly < best && IsAttached(ny)) {
							best = ly;
							bestSlot = i;
							if (best == dest)
								break;
						}
					}
					if (bestSlot == NO_SLOT) {
						Free<S>(x, nx); // free (or, holding a deficit, converted into a T root)
						continue;
					}
					nx.parentSlot = Slot(bestSlot);
					nx.parent = nx.head[bestSlot];
					nx.label = Sgn<S>(best + 1);
					if (best + 1 != L) {
						ASSERT(best + 1 > L);
						BucketAdd(x); // moved to a deeper bucket, processed later
						continue;
					}
				}
				// pass 3: pull the free or deeper-pending neighbors down to level L+1
				if (L != top) {
					const Label childLabel = L + 1;
					for (unsigned i = 0; i < NUM_SLOTS; ++i) {
						if (!Forward<S>(nx, i))
							continue;
						const NodeID y = nx.head[i];
						Node& ny = nodes[y];
						const Label ly = Sgn<S>(ny.label);
						if (ly == 0 || ly > childLabel) {
							if constexpr (!S) {
								if (ly == 0 && ny.deficit > 0) {
									ConvertToSink(y, ny); // a free node holding a deficit becomes a sink at the top level
									continue;
								}
							}
							// y is free, or a pending orphan in a deeper bucket (an attached node can never be deeper than L+1)
							if (ly != 0)
								BucketRemove(y);
							ny.label = Sgn<S>(childLabel);
							ny.parentSlot = Slot(Rev(nx, i));
							ny.parent = x;
							BucketAdd(y);
						}
					}
				}
				// attach x to its parent
				nodes[ParentOf(nx)].children |= Bit(Rev(nx, nx.parentSlot));
				nx.isParentCurr = 0;
				Attached<S>(x, nx);
				if (L == top)
					Frontier<S>().push_back(x);
			}
		}
		bucketMaxLevel = 0;
	}

	// hook: the node x of tree S/T has just been attached to a parent
	template <bool S>
	void Attached([[maybe_unused]] NodeID x, [[maybe_unused]] Node& nx) {
		if constexpr (S) {
			if (nx.deficit > 0)
				DeficitAdd(x, nx.label); // the sweep must pull the deficit through the new arc
		}
	}
	// hook: the node x of tree S/T has no way back into its tree: it becomes free; an S node holding a
	// deficit keeps it while free (until S re-adopts it or T reaches it) and is remembered
	template <bool S>
	void Free([[maybe_unused]] NodeID x, Node& nx) {
		nx.label = 0;
		if constexpr (S) {
			if (nx.deficit > 0)
				pendingFree.push_back(x);
		}
	}

	// a free node holding a deficit that T has reached (or that is left when T is exhausted) becomes a
	// T root at T's current top level: the flow it pushed is still on the arcs, so its deficit is exactly
	// the sink capacity that any S node reaching it later can fill (counted at the source root as usual)
	void ConvertToSink(NodeID x, Node& nx) {
		ASSERT(nx.label == 0 && nx.deficit > 0 && nx.excess == 0 && nx.parentSlot == NO_SLOT && nx.children == 0);
		nx.excess = -nx.deficit;
		nx.deficit = 0;
		nx.label = -levelT;
		nx.isParentCurr = 0;
		frontierT.push_back(x);
	}
	// T is exhausted: every free node still holding a deficit becomes a sink at T's top level
	void ConvertPendingFree() {
		for (NodeID x: pendingFree) {
			Node& nx = nodes[x];
			if (nx.label == 0 && nx.deficit > 0)
				ConvertToSink(x, nx);
		}
		pendingFree.clear();
	}
	// queue x (an S node holding a deficit) for the sweep at level L
	void DeficitAdd(NodeID x, Label L) {
		ASSERT(L > 0);
		if (size_t(L) >= deficitQueue.size())
			deficitQueue.resize(size_t(L) + 1);
		deficitQueue[L].push_back(x);
		if (L > maxDeficitLevel)
			maxDeficitLevel = L;
	}
	// settle the deficits recorded by the augmentations of the last growth pass: deepest level first,
	// each deficit is pulled through the tree arc from the parent (which inherits it) until a root
	// consumes it from its source capacity; a saturated tree arc or an exhausted root orphans the node,
	// and the usual adoption re-attaches it (re-queueing its leftover deficit) or frees it (the deficit
	// then waits on the free node); each tree arc is traversed once per sweep however many
	// augmentations used it
	void ResolveDeficits() {
		for (;;) {
			while (maxDeficitLevel > 0 && deficitQueue[maxDeficitLevel].empty())
				--maxDeficitLevel;
			if (maxDeficitLevel == 0)
				break;
			const Label L = maxDeficitLevel;
			const NodeID x = deficitQueue[L].back();
			deficitQueue[L].pop_back();
			Node& nx = nodes[x];
			if (nx.deficit == 0 || nx.label <= 0)
				continue; // stale entry: resolved, freed or converted meanwhile
			if (nx.label != L) {
				DeficitAdd(x, nx.label); // relabeled meanwhile: process it at its real level
				continue;
			}
			if (nx.parentSlot == NO_SLOT) {
				// an S root: consume source capacity
				ASSERT(nx.excess > 0);
				const Cap d = std::min(nx.deficit, nx.excess);
				nx.excess -= d;
				nx.deficit -= d;
				flow += double(d);
				if (nx.excess == 0) {
					// terminal arc saturated: x is an orphan (adoption re-queues or converts a leftover deficit)
					OrphanPushFront(x);
					++augTs;
					Adopt<true>();
				}
				continue;
			}
			// pull through the tree arc q -> x = (q,r); x -> q gains residual
			const unsigned p = nx.parentSlot;
			const NodeID q = ParentOf(nx);
			Node& nq = nodes[q];
			const unsigned r = Rev(nx, p);
			ASSERT(q != x && nq.label == nx.label - 1 && nq.head[r] == x);
			const Cap d = std::min(nx.deficit, nq.rcap[r]);
			ASSERT(d > 0);
			nq.rcap[r] -= d;
			nx.rcap[p] += d;
			nq.revres |= Bit(r);
			nx.deficit -= d;
			if (nq.deficit == 0)
				DeficitAdd(q, nq.label);
			nq.deficit += d;
			if (nq.rcap[r] == 0) {
				// tree arc saturated: x is an orphan
				nx.revres &= uint8_t(~Bit(p));
				nq.children &= uint8_t(~Bit(r));
				OrphanPushFront(x);
				++augTs;
				Adopt<true>();
			}
		}
		#ifndef NDEBUG
		for (size_t x = first; x < last; ++x)
			ASSERT(nodes[x].label <= 0 || nodes[x].deficit == 0); // every tree deficit was drained (free nodes may keep one)
		#endif
	}

	// orphan list: intrusive singly-linked through next, with head and tail
	void OrphanPushFront(NodeID x) noexcept {
		Node& node = nodes[x];
		ASSERT(node.listState == LIST_NONE);
		TETRAFLOW_DEBUG(node.listState = LIST_ORPHAN);
		node.next = orphanHead;
		orphanHead = x;
		if (orphanTail == NO_NODE)
			orphanTail = x;
	}
	void OrphanPushBack(NodeID x) noexcept {
		Node& node = nodes[x];
		ASSERT(node.listState == LIST_NONE);
		TETRAFLOW_DEBUG(node.listState = LIST_ORPHAN);
		node.next = NO_NODE;
		if (orphanTail == NO_NODE)
			orphanHead = x;
		else
			nodes[orphanTail].next = x;
		orphanTail = x;
	}
	NodeID OrphanPopFront() noexcept {
		const NodeID x = orphanHead;
		Node& node = nodes[x];
		ASSERT(node.listState == LIST_ORPHAN);
		TETRAFLOW_DEBUG(node.listState = LIST_NONE);
		orphanHead = node.next;
		if (orphanHead == NO_NODE)
			orphanTail = NO_NODE;
		return x;
	}

	// buckets: one intrusive doubly-linked list per absolute label, linked through next/prev
	void BucketAdd(NodeID x) noexcept {
		Node& node = nodes[x];
		ASSERT(node.listState == LIST_NONE);
		TETRAFLOW_DEBUG(node.listState = LIST_BUCKET);
		const Label L = std::abs(node.label);
		ASSERT(L >= 2 && size_t(L) < bucketHead.size());
		const NodeID head = bucketHead[L];
		node.next = head;
		node.prev = NO_NODE;
		if (head != NO_NODE)
			nodes[head].prev = x;
		bucketHead[L] = x;
		if (L > bucketMaxLevel)
			bucketMaxLevel = L;
	}
	void BucketRemove(NodeID x) noexcept {
		Node& node = nodes[x];
		ASSERT(node.listState == LIST_BUCKET);
		TETRAFLOW_DEBUG(node.listState = LIST_NONE);
		const Label L = std::abs(node.label);
		ASSERT(L >= 2 && size_t(L) < bucketHead.size());
		if (node.prev == NO_NODE) {
			ASSERT(bucketHead[L] == x);
			bucketHead[L] = node.next;
		} else {
			nodes[node.prev].next = node.next;
		}
		if (node.next != NO_NODE)
			nodes[node.next].prev = node.prev;
	}
	NodeID BucketPopFront(Label L) noexcept {
		const NodeID x = bucketHead[L];
		if (x != NO_NODE) {
			Node& node = nodes[x];
			ASSERT(node.listState == LIST_BUCKET);
			TETRAFLOW_DEBUG(node.listState = LIST_NONE);
			bucketHead[L] = node.next;
			if (node.next != NO_NODE)
				nodes[node.next].prev = NO_NODE;
		}
		return x;
	}


private:
	std::vector<Node> storage;      // the nodes (empty in the blocks, which work on the nodes of the entire graph)
	Node* nodes = nullptr;          // node array, indexed by node id
	size_t first = 0, last = 0;     // range of node ids to solve
	std::vector<CutArc> cutArcs;    // arcs entering the range from outside, grouped by node
	std::vector<NodeID> frontierS;  // nodes of the deepest S level, to be scanned by the next S growth
	std::vector<NodeID> frontierT;  // same for T
	std::vector<NodeID> scan;       // the level being scanned by the current growth pass
	std::vector<NodeID> bucketHead; // head of the bucket of each absolute label (three-pass adoption)
	std::vector<NodeID> pathT;      // the T side of the augmenting path recorded by the bottleneck walk
	std::vector<std::vector<NodeID>> deficitQueue; // S nodes holding a deficit, by level (may hold stale entries)
	Label maxDeficitLevel = 0;                     // deepest possibly non-empty level of deficitQueue
	std::vector<NodeID> pendingFree;               // free nodes holding a deficit (may hold stale entries)
	NodeID orphanHead = NO_NODE, orphanTail = NO_NODE;
	Label bucketMaxLevel = 0;       // deepest non-empty bucket
	Label levelS = 1, levelT = 1;   // depth of the deepest level created so far in each tree
	uint64_t uniqOrphansS = 0, uniqOrphansT = 0; // unique orphans produced by each tree (growth heuristic)
	uint32_t augTs = 0;             // push-phase timestamp (incremented twice per augmentation)
	double flow = 0;
};
/*----------------------------------------------------------------*/

} // namespace SEACAVE

#endif // _MATH_TETRAFLOW_H_
