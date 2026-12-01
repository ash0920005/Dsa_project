#include <routingkit/graph_util.h>
#include <routingkit/constants.h>
#include <routingkit/sort.h>
#include <routingkit/permutation.h>

#include <assert.h>
#include <algorithm>

namespace RoutingKit{

std::vector<unsigned>compute_inverse_sort_permutation_first_by_left_then_by_right_and_apply_sort_to_left(
	unsigned a_count,
	std::vector<unsigned>&a,
	unsigned b_count,
	const std::vector<unsigned>&b
){
	auto p = compute_inverse_stable_sort_permutation_using_key(b, b_count, [](unsigned x){return x;});
	a = apply_inverse_permutation(p, std::move(a));
	auto q = compute_inverse_stable_sort_permutation_using_key(a, a_count, [](unsigned x){return x;});
	a = apply_inverse_permutation(q, std::move(a));
	assert(is_sorted_using_less(a));
	return chain_permutation_first_left_then_right(q, p);
}

std::vector<unsigned>compute_inverse_sort_permutation_first_by_tail_then_by_head_and_apply_sort_to_tail(
	unsigned node_count,
	std::vector<unsigned>&tail,
	const std::vector<unsigned>&head
){
	return compute_inverse_sort_permutation_first_by_left_then_by_right_and_apply_sort_to_left(node_count, tail, node_count, head);
}

} // RoutingKit

