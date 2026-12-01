#include <routingkit/contraction_hierarchy.h>
#include <routingkit/id_queue.h>
#include <routingkit/sort.h>
#include <routingkit/inverse_vector.h>
#include <routingkit/graph_util.h>

#include <vector>
#include <stdexcept>

namespace RoutingKit{

namespace{

	void sort_arcs_and_remove_multi_and_loop_arcs(
		unsigned node_count, std::vector<unsigned>&tail, std::vector<unsigned>&head, std::vector<double>&weight, std::vector<unsigned>&input_arc_id
	){
		{
			auto p = compute_inverse_sort_permutation_first_by_tail_then_by_head_and_apply_sort_to_tail(node_count, tail, head);
			head = apply_inverse_permutation(p, std::move(head));
			weight = apply_inverse_permutation(p, std::move(weight));
			input_arc_id = apply_inverse_permutation(p, std::move(input_arc_id));
		}

		unsigned arc_count = head.size();

		if(arc_count != 0){

			unsigned out = 0;
			for(unsigned in = 0; in < arc_count; ++in){
				if(tail[in] != head[in]){
					tail[out] = tail[in];
					head[out] = head[in];
					weight[out] = weight[in];
					input_arc_id[out] = input_arc_id[in];
					++out;
				}
			}
			arc_count = out;
		}

		if(arc_count != 0)
		{
			unsigned out = 1;
			for(unsigned in = 1; in < arc_count; ++in){
				if(tail[in-1] != tail[in] || head[in-1] != head[in]){
					tail[out] = tail[in];
					head[out] = head[in];
					weight[out] = weight[in];
					input_arc_id[out] = input_arc_id[in];
					++out;
				}else{
					if(weight[in] < weight[out-1]){
						weight[out-1] = weight[in];
						input_arc_id[out-1] = input_arc_id[in];
					}
				}
			}
			arc_count = out;
		}

		tail.erase(tail.begin()+arc_count, tail.end());
		head.erase(head.begin()+arc_count, head.end());
		weight.erase(weight.begin()+arc_count, weight.end());
		input_arc_id.erase(input_arc_id.begin()+arc_count, input_arc_id.end());
	}

	class Graph{
	public:
		Graph(){}

		Graph(unsigned node_count, const std::vector<unsigned>&tail, const std::vector<unsigned>&head, const std::vector<double>&weight):
			out_(node_count),
			in_(node_count),
			level_(node_count, 0){

			for(unsigned a=0; a<head.size(); ++a){
				unsigned x = tail[a];
				unsigned y = head[a];
				double w = weight[a];


				if(x != y){
					out_[x].push_back({y, w, 1, invalid_id});
					in_[y].push_back({x, w, 1, invalid_id});
				}
			}
		}

		void add_arc_or_reduce_arc_weight(unsigned x, unsigned mid_node, unsigned y, double weight, unsigned hop_length){
			assert(x != y);

			assert(x < node_count());
			assert(y < node_count());

			auto reduce_arc_if_exists = [weight, hop_length, mid_node](
				unsigned x, std::vector<Arc>&x_out,
				unsigned y, std::vector<Arc>&y_in
			){

				// Does arc exist?
				for(unsigned out_arc = 0; out_arc < x_out.size(); ++out_arc){
					if(x_out[out_arc].node == y){

						// Is the existing arc longer?
						if(x_out[out_arc].weight <= weight)
							return true;

						// We need to adjust the weights
						for(unsigned in_arc = 0; in_arc < y_in.size(); ++in_arc){
							if(y_in[in_arc].node == x){
								x_out[out_arc].weight = weight;
								x_out[out_arc].hop_length = hop_length;
								x_out[out_arc].mid_node = mid_node;
								y_in[in_arc].weight = weight;
								y_in[in_arc].hop_length = hop_length;
								y_in[in_arc].mid_node = mid_node;
								return true;
							}
						}
						assert(false && "arc only exists in one direction");
					}
				}
				return false;
			};

			if(out_[x].size() <= in_[y].size()){
				if(reduce_arc_if_exists(x, out_[x], y, in_[y]))
					return;
			} else {
				if(reduce_arc_if_exists(y, in_[y], x, out_[x]))
					return;
			}

			// The edges does not exist -> add the edge
			out_[x].push_back({y,weight,hop_length,mid_node});
			in_[y].push_back({x,weight,hop_length,mid_node});
		}

		void remove_all_incident_arcs(unsigned x){
			assert(x < node_count());

			auto remove_back_arcs = [&](unsigned x, const std::vector<Arc>&x_out, std::vector<std::vector<Arc>>&in){
				for(unsigned out_arc = 0; out_arc < x_out.size(); ++out_arc){
					unsigned y = x_out[out_arc].node;
					for(auto in_arc = in[y].begin(); ; ++in_arc){
						assert(in_arc != in[y].end());
						if(in_arc->node == x){
							in[y].erase(in_arc);
							break;
						}
					}
				}
			};

			remove_back_arcs(x, out_[x], in_);
			remove_back_arcs(x, in_[x], out_);

			in_[x].clear();
			out_[x].clear();
			in_[x].shrink_to_fit();
			out_[x].shrink_to_fit();
		}

		struct Arc{
			unsigned node;
			double weight;
			unsigned hop_length;
			unsigned mid_node;
		};

		unsigned out_deg(unsigned node)const{
			assert(node < node_count());
			return out_[node].size();
		}

		unsigned in_deg(unsigned node)const{
			assert(node < node_count());
			return in_[node].size();
		}

		Arc out(unsigned node, unsigned out_arc)const{
			assert(node < node_count());
			assert(out_arc < out_[node].size());
			return out_[node][out_arc];
		}

		Arc in(unsigned node, unsigned in_arc)const{
			assert(node < node_count());
			assert(in_arc < in_[node].size());
			return in_[node][in_arc];
		}

		unsigned node_count()const{
			assert(in_.size() == out_.size());
			return out_.size();
		}

		unsigned level(unsigned node)const{
			assert(node < node_count());
			return level_[node];
		}

		void raise_level(unsigned node, unsigned level){
			assert(node < node_count());
			if(level >= level_[node]){
				level_[node] = level;
			}
		}
	private:
		std::vector<std::vector<Arc>>out_, in_;
		std::vector<unsigned>level_;
	};

	class ShorterPathTest{
	public:
		ShorterPathTest(){}
		ShorterPathTest(const Graph&graph, unsigned max_pop_count):
			max_pop_count(max_pop_count), graph(&graph),
			forward_tentative_distance(graph.node_count()), backward_tentative_distance(graph.node_count()),
			forward_queue(graph.node_count()), backward_queue(graph.node_count()),
			was_forward_pushed(graph.node_count()), was_backward_pushed(graph.node_count())
		{}

	private:
		template<class GetOutDeg, class GetOutArc>
		bool forward_settle(
			MinIDQueue&forward_queue,
			TimestampFlags&was_forward_pushed,
			const TimestampFlags&was_backward_pushed,
			std::vector<double>&forward_tentative_distance,
			const std::vector<double>&backward_tentative_distance,
			const GetOutDeg&graph_out_deg,
			const GetOutArc&graph_out,
			unsigned bypass,
			double len
		){
			auto p = forward_queue.pop();

			unsigned popped_node = p.id;
			double distance_to_popped_node = p.key;

			assert(forward_tentative_distance[popped_node] == distance_to_popped_node);
			assert(was_forward_pushed.is_set(popped_node));

			if(was_backward_pushed.is_set(popped_node)){
				if(distance_to_popped_node + backward_tentative_distance[popped_node] <= len){
					return true;
				}
			}

			bool witness_found = false;

			for(unsigned out_arc = 0; out_arc < graph_out_deg(popped_node); ++out_arc){
				unsigned next_node = graph_out(popped_node, out_arc).node;

				if(next_node == bypass)
					continue;

				double next_node_distance = distance_to_popped_node + graph_out(popped_node, out_arc).weight;

				if(was_forward_pushed.is_set(next_node)){
					if(next_node_distance < forward_tentative_distance[next_node]){
						forward_queue.decrease_key({next_node, next_node_distance});
						forward_tentative_distance[next_node] = next_node_distance;

						if(was_backward_pushed.is_set(next_node)){
							if(next_node_distance + backward_tentative_distance[next_node] <= len){
								witness_found = true;
							}
						}
					}
				} else {
					was_forward_pushed.set(next_node);
					forward_tentative_distance[next_node] = next_node_distance;
					forward_queue.push({next_node, next_node_distance});

					if(was_backward_pushed.is_set(next_node)){
						if(next_node_distance + backward_tentative_distance[next_node] <= len){
							witness_found = true;
						}
					}

				}
			}
			return witness_found;
		}

		unsigned bypass_node;
	public:
		void pin_source(unsigned s, unsigned new_bypass_node){
			was_forward_pushed.reset_all();
			forward_queue.clear();
			forward_queue.push({s, 0});
			forward_tentative_distance[s] = 0;
			was_forward_pushed.set(s);
			bypass_node = new_bypass_node;
		}

		bool does_shorter_or_equal_path_to_target_exist(unsigned t, double len){
			was_backward_pushed.reset_all();
			backward_queue.clear();
			backward_queue.push({t, 0});
			backward_tentative_distance[t] = 0;
			was_backward_pushed.set(t);

			unsigned pop_count = 0;

			if(was_forward_pushed.is_set(t))
				if(forward_tentative_distance[t] <= len)
					return true;


			while(!forward_queue.empty() && !backward_queue.empty()){
				if(forward_queue.peek().key + backward_queue.peek().key > len){
						return false;
				}

				if(forward_queue.peek().key <= backward_queue.peek().key){
					if(
						forward_settle(
							forward_queue,
							was_forward_pushed, was_backward_pushed,
							forward_tentative_distance, backward_tentative_distance,
							[&](unsigned x){return graph->out_deg(x);},
							[&](unsigned x, unsigned a){return graph->out(x, a);},
							bypass_node,
							len
						)
					){
						return true;
					} 
				} else {
					if(
						forward_settle(
							backward_queue,
							was_backward_pushed, was_forward_pushed,
							backward_tentative_distance, forward_tentative_distance,
							[&](unsigned x){return graph->in_deg(x);},
							[&](unsigned x, unsigned a){return graph->in(x, a);},
							bypass_node,
							len
						)
					){
						return true;
					}
				}

				++pop_count;

				if(pop_count > max_pop_count){
					return false;
				}
			}
			return false;
		}

		bool does_shorter_or_equal_path_exist(unsigned s, unsigned t, double len, unsigned bypass){
			if(s == t)
				return true;

			was_forward_pushed.reset_all();
			was_backward_pushed.reset_all();

			forward_queue.clear();
			backward_queue.clear();

			forward_queue.push({s, 0});
			backward_queue.push({t, 0});

			forward_tentative_distance[s] = 0;
			backward_tentative_distance[t] = 0;

			was_forward_pushed.set(s);
			was_backward_pushed.set(t);

			unsigned pop_count = 0;


			while(!forward_queue.empty() && !backward_queue.empty()){

				if(forward_queue.peek().key + backward_queue.peek().key > len){
					return false;
				}

				if(forward_queue.peek().key <= backward_queue.peek().key){
					if(
						forward_settle(
							forward_queue,
							was_forward_pushed, was_backward_pushed,
							forward_tentative_distance, backward_tentative_distance,
							[&](unsigned x){return graph->out_deg(x);},
							[&](unsigned x, unsigned a){return graph->out(x, a);},
							bypass,
							len
						)
					){
						return true;
					}
				} else {
					if(
						forward_settle(
							backward_queue,
							was_backward_pushed, was_forward_pushed,
							backward_tentative_distance, forward_tentative_distance,
							[&](unsigned x){return graph->in_deg(x);},
							[&](unsigned x, unsigned a){return graph->in(x, a);},
							bypass,
							len
						)
					){
						return true;
					}
				}

				++pop_count;

				if(pop_count > max_pop_count)
					return false;
			}
			return false;
		}

		unsigned get_max_pop_count()const{
			return max_pop_count;
		}
	private:
		unsigned max_pop_count;
		const Graph*graph;
		std::vector<double>forward_tentative_distance;
		std::vector<double>backward_tentative_distance;
		MinIDQueue forward_queue;
		MinIDQueue backward_queue;
		TimestampFlags was_forward_pushed;
		TimestampFlags was_backward_pushed;
	};

	double estimate_node_importance(const Graph&graph, ShorterPathTest&shorter_path_test, unsigned node){
		unsigned level = graph.level(node);

		unsigned added_arc_count = 0;
		unsigned added_hop_count = 0;

		for(unsigned in_arc = 0; in_arc < graph.in_deg(node); ++in_arc){
			unsigned in_node = graph.in(node, in_arc).node;
			shorter_path_test.pin_source(in_node, node);
			for(unsigned out_arc = 0; out_arc < graph.out_deg(node); ++out_arc){
				unsigned out_node = graph.out(node, out_arc).node;
				if(in_node != out_node){
					if(
						!shorter_path_test.does_shorter_or_equal_path_to_target_exist(
							out_node,
							graph.in(node, in_arc).weight + graph.out(node, out_arc).weight
						)
					){
						++added_arc_count;
						added_hop_count += graph.in(node, in_arc).hop_length;
						added_hop_count += graph.out(node, out_arc).hop_length;
					}
				}
			}
		}

		unsigned removed_arc_count = 1;
		removed_arc_count += graph.in_deg(node);
		removed_arc_count += graph.out_deg(node);

		unsigned removed_hop_count = 1;
		for(unsigned in_arc = 0; in_arc < graph.in_deg(node); ++in_arc)
			removed_hop_count += graph.in(node, in_arc).hop_length;
		for(unsigned out_arc = 0; out_arc < graph.out_deg(node); ++out_arc)
			removed_hop_count += graph.out(node, out_arc).hop_length;

		return 1 + 1000*level + (1000*added_arc_count) / removed_arc_count + (1000*added_hop_count) / removed_hop_count;
	}

	void contract_node(Graph&graph, ShorterPathTest&shorter_path_test, unsigned node_being_contracted){
		for(unsigned in_arc = 0; in_arc < graph.in_deg(node_being_contracted); ++in_arc){
			unsigned in_node = graph.in(node_being_contracted, in_arc).node;
			shorter_path_test.pin_source(in_node, node_being_contracted);
			for(unsigned out_arc = 0; out_arc < graph.out_deg(node_being_contracted); ++out_arc){
				unsigned out_node = graph.out(node_being_contracted, out_arc).node;
				if(in_node != out_node){
					if(
						!shorter_path_test.does_shorter_or_equal_path_to_target_exist(
							out_node,
							graph.in(node_being_contracted, in_arc).weight + graph.out(node_being_contracted, out_arc).weight
						)
					){
						graph.add_arc_or_reduce_arc_weight(
							in_node, node_being_contracted, out_node,
							graph.in(node_being_contracted, in_arc).weight     + graph.out(node_being_contracted, out_arc).weight,
							graph.in(node_being_contracted, in_arc).hop_length + graph.out(node_being_contracted, out_arc).hop_length
						);
					}
				}
			}
		}

		graph.remove_all_incident_arcs(node_being_contracted);

		assert(graph.out_deg(node_being_contracted) == 0);
		assert(graph.in_deg(node_being_contracted) == 0);
	}

}

namespace {

	struct ContractionHierarchyExtraInfo{
		struct Side{
			std::vector<unsigned>mid_node;
			std::vector<unsigned>tail;
		};

		Side forward, backward;
	};

	void build_ch_and_order(
		Graph&graph,
		ContractionHierarchy&ch,
		ContractionHierarchyExtraInfo&ch_extra,
		unsigned max_pop_count
	){

		const unsigned node_count = graph.node_count();

		ShorterPathTest shorter_path_test(graph, max_pop_count);

		ch.rank.resize(node_count);
		ch.order.resize(node_count);
		MinIDQueue queue(node_count);


		for(unsigned i=0; i<node_count; ++i){
			queue.push({i, estimate_node_importance(graph, shorter_path_test, i)});
		}

		std::vector<unsigned>neighbor_list;
		std::vector<bool>is_neighbor(node_count, false);

		unsigned contracted_node_count = 0;

		while(!queue.empty()){
			unsigned node_being_contracted = queue.pop().id;

			ch.rank[node_being_contracted] = contracted_node_count;
			ch.order[contracted_node_count] = node_being_contracted;

			// Mark the neighbors
			for(unsigned in_arc = 0; in_arc < graph.in_deg(node_being_contracted); ++in_arc){
				unsigned x = graph.in(node_being_contracted, in_arc).node;
				assert(node_being_contracted != x);
				if(!is_neighbor[x]){
					neighbor_list.push_back(x);
					is_neighbor[x] = true;
				}
			}

			for(unsigned out_arc = 0; out_arc < graph.out_deg(node_being_contracted); ++out_arc){
				unsigned x = graph.out(node_being_contracted, out_arc).node;
				assert(node_being_contracted != x);
				if(!is_neighbor[x]){
					neighbor_list.push_back(x);
					is_neighbor[x] = true;
				}
			}

			// Add the arcs to the search graph

			for(unsigned out_arc = 0; out_arc < graph.out_deg(node_being_contracted); ++out_arc){
				ch_extra.forward.tail.push_back(node_being_contracted);

				const auto&a = graph.out(node_being_contracted, out_arc);
				if(ch.forward.head.size() == invalid_id)
					throw std::runtime_error("CH may contain at most 2^32-1 shortcuts per direction");
				ch.forward.head.push_back(a.node);
				ch.forward.weight.push_back(a.weight);
				ch_extra.forward.mid_node.push_back(a.mid_node);
			}

			for(unsigned in_arc = 0; in_arc < graph.in_deg(node_being_contracted); ++in_arc){
				ch_extra.backward.tail.push_back(node_being_contracted);

				const auto&a = graph.in(node_being_contracted, in_arc);
				if(ch.backward.head.size() == invalid_id)
					throw std::runtime_error("CH may contain at most 2^32-1 shortcuts per direction");
				ch.backward.head.push_back(a.node);
				ch.backward.weight.push_back(a.weight);
				ch_extra.backward.mid_node.push_back(a.mid_node);
			}

			unsigned neighbor_level = graph.level(node_being_contracted)+1;
			contract_node(graph, shorter_path_test, node_being_contracted);

			for(auto x:neighbor_list){
				is_neighbor[x] = false;
				graph.raise_level(x, neighbor_level);
				double new_key = estimate_node_importance(graph, shorter_path_test, x);
				assert(queue.contains_id(x));
				double old_key = queue.get_key(x);
				if(old_key < new_key)
					queue.increase_key({x, new_key});
				else if(old_key > new_key)
					queue.decrease_key({x, new_key});
			}

			neighbor_list.clear();

			++contracted_node_count;
		}

		ch.forward.head.shrink_to_fit();
		ch.forward.weight.shrink_to_fit();
		ch_extra.forward.mid_node.shrink_to_fit();
		ch_extra.forward.tail.shrink_to_fit();

		ch.backward.head.shrink_to_fit();
		ch.backward.weight.shrink_to_fit();
		ch_extra.backward.mid_node.shrink_to_fit();
		ch_extra.backward.tail.shrink_to_fit();

	}

	void make_internal_nodes_and_rank_coincide(
		ContractionHierarchy&ch,
		ContractionHierarchyExtraInfo&ch_extra
	){
		inplace_apply_permutation_to_elements_of(ch.rank, ch.forward.head);
		inplace_apply_permutation_to_elements_of(ch.rank, ch_extra.forward.tail);
		inplace_apply_permutation_to_possibly_invalid_elements_of(ch.rank, ch_extra.forward.mid_node);
		inplace_apply_permutation_to_elements_of(ch.rank, ch.backward.head);
		inplace_apply_permutation_to_elements_of(ch.rank, ch_extra.backward.tail);
		inplace_apply_permutation_to_possibly_invalid_elements_of(ch.rank, ch_extra.backward.mid_node);
	}

	void sort_ch_arcs_and_build_first_out_arrays(
		ContractionHierarchy&ch,
		ContractionHierarchyExtraInfo&ch_extra
	){
		unsigned node_count = ch.rank.size();

		{
			auto r = compute_inverse_sort_permutation_first_by_tail_then_by_head_and_apply_sort_to_tail(node_count, ch_extra.forward.tail, ch.forward.head);

			ch.forward.head = apply_inverse_permutation(r, ch.forward.head);
			ch.forward.weight = apply_inverse_permutation(r, ch.forward.weight);
			ch_extra.forward.mid_node = apply_inverse_permutation(r, ch_extra.forward.mid_node);

			ch.forward.first_out = invert_vector(ch_extra.forward.tail, node_count);
		}

		{
			auto r = compute_inverse_sort_permutation_first_by_tail_then_by_head_and_apply_sort_to_tail(node_count, ch_extra.backward.tail, ch.backward.head);
			ch.backward.head = apply_inverse_permutation(r, ch.backward.head);
			ch.backward.weight = apply_inverse_permutation(r, ch.backward.weight);
			ch_extra.backward.mid_node = apply_inverse_permutation(r,ch_extra.backward.mid_node);

			ch.backward.first_out = invert_vector(ch_extra.backward.tail, node_count);
		}
	}

}


ContractionHierarchy ContractionHierarchy::build(
	unsigned node_count, std::vector<unsigned>tail, std::vector<unsigned>head, std::vector<double>weight,
	unsigned max_pop_count
){
	assert(tail.size() == head.size());
	assert(tail.size() == weight.size());
	assert(max_element_of(tail) < node_count);
	assert(max_element_of(head) < node_count);


	ContractionHierarchy ch;
	ContractionHierarchyExtraInfo ch_extra;

	

	std::vector<unsigned>input_arc_id = identity_permutation(head.size());

	{
		sort_arcs_and_remove_multi_and_loop_arcs(node_count, tail, head, weight, input_arc_id);
	}

	{
		Graph graph(node_count, tail, head, weight);
		build_ch_and_order(graph, ch, ch_extra, max_pop_count);
	}

	{
		make_internal_nodes_and_rank_coincide(ch, ch_extra);
		sort_ch_arcs_and_build_first_out_arrays(ch, ch_extra);
	}

	return ch;
}


ContractionHierarchyQuery::ContractionHierarchyQuery(const ContractionHierarchy&ch):
	ch(&ch),
	was_forward_pushed(ch.node_count()), was_backward_pushed(ch.node_count()),
	forward_queue(ch.node_count()), backward_queue(ch.node_count()),
	forward_tentative_distance(ch.node_count()), backward_tentative_distance(ch.node_count()),
	shortest_path_meeting_node(invalid_id),
	state(ContractionHierarchyQuery::InternalState::initialized)

{}

ContractionHierarchyQuery&ContractionHierarchyQuery::reset(){
	was_forward_pushed.reset_all();
	forward_queue.clear();
	was_backward_pushed.reset_all();
	backward_queue.clear();

	shortest_path_meeting_node = invalid_id;

	state = ContractionHierarchyQuery::InternalState::initialized;
	return *this;
}

ContractionHierarchyQuery&ContractionHierarchyQuery::add_source(unsigned external_s, double dist_to_s){
	unsigned s = ch->rank[external_s];

	if(!forward_queue.contains_id(s)){
		forward_queue.push({s, dist_to_s});
		forward_tentative_distance[s] = dist_to_s;
	}else{
		if(dist_to_s < forward_tentative_distance[s]){
			forward_tentative_distance[s] = dist_to_s;
			forward_queue.decrease_key({s, dist_to_s});
		}
	}

	was_forward_pushed.set(s);
	return *this;
}

ContractionHierarchyQuery&ContractionHierarchyQuery::add_target(unsigned external_t, double dist_to_t){
	unsigned t = ch->rank[external_t];
	if(!backward_queue.contains_id(t)){
		backward_queue.push({t, dist_to_t});
		backward_tentative_distance[t] = dist_to_t;
	}else{
		if(dist_to_t < backward_tentative_distance[t]){
			backward_tentative_distance[t] = dist_to_t;
			backward_queue.decrease_key({t, dist_to_t});
		}
	}

	was_backward_pushed.set(t);
	return *this;
}

namespace{

	void forward_expand_upward_ch_arcs_of_node(
		unsigned node,
		double distance_to_node,
		const std::vector<unsigned>&forward_first_out,
		const std::vector<unsigned>&forward_head,
		const std::vector<double>&forward_weight,
		TimestampFlags&was_forward_pushed,
		MinIDQueue&forward_queue,
		std::vector<double>&forward_tentative_distance
	){
		for(unsigned arc = forward_first_out[node]; arc < forward_first_out[node+1]; ++arc){
			unsigned h = forward_head[arc];
			double d = distance_to_node + forward_weight[arc];
			if(was_forward_pushed.is_set(h)){
				if(d < forward_tentative_distance[h]){
					forward_queue.decrease_key({h, d});
					forward_tentative_distance[h] = d;
				}
			} else if(d < inf_weight){
				forward_queue.push({h, d});
				forward_tentative_distance[h] = d;
				was_forward_pushed.set(h);
			}
		}
	}

	bool forward_can_stall_at_node(
		unsigned node,
		const std::vector<unsigned>&backward_first_out, const std::vector<unsigned>&backward_head, const std::vector<double>&backward_weight,
		const TimestampFlags&was_forward_pushed,
		std::vector<double>&forward_tentative_distance, const std::vector<double>&backward_tentative_distance
	){
		for(unsigned arc = backward_first_out[node]; arc < backward_first_out[node+1]; ++arc){
			unsigned x = backward_head[arc];
			if(was_forward_pushed.is_set(x)){
				if(forward_tentative_distance[x] + backward_weight[arc] <= forward_tentative_distance[node])
					return true;
			}
		}
		return false;
	}


	void forward_settle_node(
		double&shortest_path_length,
		unsigned&shortest_path_meeting_node,
		const std::vector<unsigned>&forward_first_out, const std::vector<unsigned>&forward_head, const std::vector<double>&forward_weight,
		const std::vector<unsigned>&backward_first_out, const std::vector<unsigned>&backward_head, const std::vector<double>&backward_weight,
		TimestampFlags&was_forward_pushed, const TimestampFlags&was_backward_pushed,
		MinIDQueue&forward_queue,
		std::vector<double>&forward_tentative_distance, const std::vector<double>&backward_tentative_distance
	){


		auto p = forward_queue.pop();
		auto popped_node = p.id;
		double distance_to_popped_node = p.key;

		if(was_backward_pushed.is_set(popped_node)){
			if(shortest_path_length > distance_to_popped_node + backward_tentative_distance[popped_node]){
				shortest_path_length = distance_to_popped_node + backward_tentative_distance[popped_node];
				shortest_path_meeting_node = popped_node;
			}
		}

		if(
			!forward_can_stall_at_node(
				popped_node,
				backward_first_out, backward_head, backward_weight,
				was_forward_pushed,
				forward_tentative_distance, backward_tentative_distance
			)
		)
			forward_expand_upward_ch_arcs_of_node(
				popped_node, distance_to_popped_node,
				forward_first_out, forward_head, forward_weight,
				was_forward_pushed, forward_queue,
				forward_tentative_distance
			);
	}

}

ContractionHierarchyQuery& ContractionHierarchyQuery::run(){
	assert(ch && "query object must have an attached CH");
	assert(!forward_queue.empty() && "must add at least one source before calling run");
	assert(!backward_queue.empty() && "must add at least one target before calling run");
	assert(state == ContractionHierarchyQuery::InternalState::initialized);

	double shortest_path_length = inf_weight;
	shortest_path_meeting_node = invalid_id;

	bool forward_next = true;

	for(;;){
		bool forward_finished = false;
		if(forward_queue.empty())
			forward_finished = true;
		else if(forward_queue.peek().key >= shortest_path_length)
			forward_finished = true;

		bool backward_finished = false;
		if(backward_queue.empty())
			backward_finished = true;
		else if(backward_queue.peek().key >= shortest_path_length)
			backward_finished = true;

		if(forward_finished && backward_finished)
			break;

		if(forward_finished)
			forward_next = false;
		if(backward_finished)
			forward_next = true;

		if(forward_next){
			forward_settle_node(
				shortest_path_length, shortest_path_meeting_node,
				ch->forward.first_out, ch->forward.head, ch->forward.weight,
				ch->backward.first_out, ch->backward.head, ch->backward.weight,
				was_forward_pushed, was_backward_pushed,
				forward_queue,
				forward_tentative_distance, backward_tentative_distance
			);
			forward_next = false;
		} else {
			forward_settle_node(
				shortest_path_length, shortest_path_meeting_node,
				ch->backward.first_out, ch->backward.head, ch->backward.weight,
				ch->forward.first_out, ch->forward.head, ch->forward.weight,
				was_backward_pushed, was_forward_pushed,
				backward_queue,
				backward_tentative_distance, forward_tentative_distance
			);
			forward_next = true;
		}
	}

	state = ContractionHierarchyQuery::InternalState::run;
	return *this;
}

double ContractionHierarchyQuery::get_distance() {
	assert(state == ContractionHierarchyQuery::InternalState::run);

	if(shortest_path_meeting_node == invalid_id)
		return -1;
	else
		return forward_tentative_distance[shortest_path_meeting_node] + backward_tentative_distance[shortest_path_meeting_node];
}

} // namespace RoutingKit
