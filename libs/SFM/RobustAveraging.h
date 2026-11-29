/*
 * RobustAveraging.h
 *
 * Copyright (c) 2014-2025 SEACAVE
 */

#ifndef _SFM_ROBUST_AVERAGING_H_
#define _SFM_ROBUST_AVERAGING_H_


// I N C L U D E S /////////////////////////////////////////////////

#include "Camera.h"


// D E F I N E S ///////////////////////////////////////////////////


// S T R U C T S ///////////////////////////////////////////////////

namespace SFM {

// Reweighting rounds of every averaging of the seam graph and of the view graph's contradiction cut.
constexpr unsigned kRobustRounds = 10;

// Iteratively reweighted averaging around any weighted least-squares solve over pairs that carry a
// float `weight`:
//  solve(activePairs, solution) -> bool   the plain solver over the pairs with weight > 0
//  residual(i, solution) -> REAL          pair i's signed error, in the units the caller's factor takes
//  factor(r) -> float                     the weight of a pair with error r, in units of its initial weight
// Every round each pair's weight is recomputed as its initial weight times factor(|residual|) of the
// current solution; a pair under 1e-3 of its initial weight sits the next round out, never permanently
// (it is weighed again from the next solution). Stops after maxRounds or when no weight moved by more
// than 1e-3 of its initial value. Returns false when the first solve fails; a later failure keeps the
// previous solution. residuals[i] = |residual(i, solution)| against the returned solution.
// The optional endRound() is called after every round but the last: false keeps the rounds going whatever
// the weights did (a factor that still changes from round to round, RobustAverageGraduated).
template <typename Pair, typename Solution, typename SolveFn, typename ResidualFn, typename FactorFn, typename EndRoundFn = bool(*)()>
bool RobustAverageWith(const std::vector<Pair>& pairs, unsigned maxRounds, SolveFn solve, ResidualFn residual, FactorFn factor, Solution& solution, std::vector<REAL>& residuals,
	EndRoundFn endRound = []() { return true; })
{
	if (pairs.empty())
		return false;
	std::vector<Pair> weighted(pairs);
	residuals.assign(pairs.size(), REAL(0));
	for (unsigned round = 0; ; ++round) {
		std::vector<Pair> active;
		active.reserve(weighted.size());
		for (const Pair& p : weighted)
			if (p.weight > 0)
				active.push_back(p);
		Solution current;
		if (active.empty() || !solve(active, current)) {
			if (round == 0)
				return false;
			break; // keep the previous round's solution and residuals
		}
		solution = std::move(current);
		// every pair's weight for the next round comes from its initial weight and this solution
		REAL maxChange = 0;
		for (size_t i = 0; i < pairs.size(); ++i) {
			ASSERT(pairs[i].weight > 0.f);
			const REAL r = residuals[i] = ABS(residual(i, solution));
			const float w = pairs[i].weight * factor(r);
			maxChange = MAXF(maxChange, REAL(ABS(w - weighted[i].weight)) / pairs[i].weight);
			weighted[i].weight = (w < 1e-3f * pairs[i].weight ? 0.f : w);
		}
		if (round + 1 >= maxRounds || (endRound() && maxChange < REAL(1e-3)))
			break;
	}
	return true;
}

// The Geman-McClure factor (sigma^2 / (sigma^2 + r^2))^2: a pair at an error of sigma keeps a quarter of its weight
inline float GemanMcClureFactor(REAL sigma, REAL r)
{
	const REAL sigma2 = sigma * sigma;
	return (float)SQUARE(sigma2 / (sigma2 + r * r));
}
// The error at which the Geman-McClure factor falls to the 1e-3 under which RobustAverageWith sits a pair out:
// what a robust averaging at sigma leaves as its inliers
inline REAL GemanMcClureInlierError(REAL sigma)
{
	return sigma * SQRT(REAL(1) / SQRT(REAL(1e-3)) - REAL(1));
}

// RobustAverageWith with the Geman-McClure factor (sigma^2 / (sigma^2 + r^2))^2, residual(i, solution)
// and sigma in the same units (a pair at an error of sigma keeps a quarter of its weight)
template <typename Pair, typename Solution, typename SolveFn, typename ResidualFn>
bool RobustAverage(const std::vector<Pair>& pairs, REAL sigma, unsigned maxRounds, SolveFn solve, ResidualFn residual, Solution& solution, std::vector<REAL>& residuals)
{
	return RobustAverageWith(pairs, maxRounds, solve, residual,
		[sigma](REAL r) { return GemanMcClureFactor(sigma, r); }, solution, residuals);
}

// RobustAverage with a graduated sigma: the first round weighs at sigmaStart, every next one at half the
// previous sigma down to sigma, and the rounds stop on convergence only once there; maxRoundsAtSigma
// caps the rounds at sigma, after the halvings. A wide sigma first keeps every pair in the solve, so a
// start that is off (the unweighted first solution, pulled by the outliers) does not throw out the inliers
// with them; the narrowing sigma then lets go of the pairs that stay far from the improving solution.
// E.g. sigmaStart 1, sigma 0.1: rounds at 1, 0.5, 0.25, 0.125, then at 0.1 until the weights settle.
template <typename Pair, typename Solution, typename SolveFn, typename ResidualFn>
bool RobustAverageGraduated(const std::vector<Pair>& pairs, REAL sigmaStart, REAL sigma, unsigned maxRoundsAtSigma, SolveFn solve, ResidualFn residual, Solution& solution, std::vector<REAL>& residuals)
{
	ASSERT(sigma > 0 && sigmaStart >= sigma && maxRoundsAtSigma > 0);
	const unsigned numHalvings = (unsigned)CEIL2INT(LOGN(sigmaStart / sigma) / LOGN(REAL(2)));
	REAL current = sigmaStart;
	return RobustAverageWith(pairs, numHalvings + maxRoundsAtSigma, solve, residual,
		[&current](REAL r) { return GemanMcClureFactor(current, r); }, solution, residuals,
		[&current, sigma]() { const bool atSigma = current <= sigma; current = MAXF(sigma, current / 2); return atSigma; });
}

// Deterministic gauge-node selector for pairwise graphs whose pairs carry {idxA, idxB, weight}.
// Returns preferred if it appears in pairs, otherwise the node with largest incident weight (ties by lower index).
template <typename Pair>
uint32_t SelectGaugeNode(const std::vector<Pair>& pairs, uint32_t preferred = NO_ID)
{
	std::unordered_map<uint32_t, double> nodeWeights;
	for (const Pair& p : pairs) {
		nodeWeights[p.idxA] += p.weight;
		nodeWeights[p.idxB] += p.weight;
	}
	if (preferred != NO_ID && nodeWeights.count(preferred))
		return preferred;
	uint32_t bestNode = NO_ID;
	double maxWeight = -1.0;
	for (const auto& kv : nodeWeights) {
		if (kv.second > maxWeight || (kv.second == maxWeight && kv.first < bestNode)) {
			maxWeight = kv.second;
			bestNode = kv.first;
		}
	}
	return bestNode;
}
/*----------------------------------------------------------------*/

} // namespace SFM

#endif // _SFM_ROBUST_AVERAGING_H_
