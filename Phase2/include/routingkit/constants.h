#ifndef ROUTING_KIT_CONSTANTS_H
#define ROUTING_KIT_CONSTANTS_H

namespace RoutingKit{

const unsigned invalid_id = 4294967295u;
constexpr double inf_weight = 1e10;

static_assert(inf_weight + inf_weight > inf_weight, "inf_weight is too large");
static_assert(sizeof(unsigned)==4, "code base assumes that unsigned is 32 bit wide");

} // namespace RoutingKit

#endif
