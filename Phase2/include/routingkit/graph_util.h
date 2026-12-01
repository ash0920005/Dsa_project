#ifndef ROUTING_KIT_GRAPH_UTIL_H
#define ROUTING_KIT_GRAPH_UTIL_H

#include <vector>

namespace RoutingKit{


std::vector<unsigned>compute_inverse_sort_permutation_first_by_left_then_by_right_and_apply_sort_to_left(
	unsigned a_count,
	std::vector<unsigned>&a,
	unsigned b_count,
	const std::vector<unsigned>&b
);

std::vector<unsigned>compute_inverse_sort_permutation_first_by_tail_then_by_head_and_apply_sort_to_tail(
	unsigned node_count,
	std::vector<unsigned>&tail,
	const std::vector<unsigned>&head
);


} // RoutingKit

#endif
