#ifndef ROUTING_KIT_CONTRACTION_HIERARCHY_H
#define ROUTING_KIT_CONTRACTION_HIERARCHY_H

#include <routingkit/id_queue.h>
#include <routingkit/timestamp_flag.h>
#include <routingkit/permutation.h>

#include <vector>
#include <string>
#include <functional>
#include <cassert>
#include <type_traits>
#include <limits.h>

namespace RoutingKit{

class ContractionHierarchy{
public:
	static const unsigned default_max_pop_count = 500;

	static ContractionHierarchy build(
		unsigned node_count, std::vector<unsigned>tail, std::vector<unsigned>head, std::vector<double>weight,
		unsigned max_pop_count = default_max_pop_count
	);

	unsigned node_count()const{
		return rank.size();
	}

	struct Side{
		std::vector<unsigned>first_out;
		std::vector<unsigned>head;
		std::vector<double>weight;
	};

	std::vector<unsigned>rank, order;
	Side forward, backward;
};

class ContractionHierarchyQuery{
public:
	ContractionHierarchyQuery():ch(0){}
	explicit ContractionHierarchyQuery(const ContractionHierarchy&ch);

	ContractionHierarchyQuery&reset();

	ContractionHierarchyQuery&add_source(unsigned s, double dist_to_s = 0);
	ContractionHierarchyQuery&add_target(unsigned t, double dist_to_t = 0);

	ContractionHierarchyQuery&run();
	double get_distance();
	
//private:
	const ContractionHierarchy*ch;

	TimestampFlags was_forward_pushed, was_backward_pushed;
	MinIDQueue forward_queue, backward_queue;
	std::vector<double> forward_tentative_distance, backward_tentative_distance;
	unsigned shortest_path_meeting_node;

	enum class InternalState:unsigned{
		initialized,
		run
	}state;
};

} // namespace RoutingKit

#endif
