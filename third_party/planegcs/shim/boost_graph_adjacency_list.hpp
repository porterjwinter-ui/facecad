// Shim for FreeCAD's boost wrapper header, which only exists upstream to
// silence warnings from Boost.Graph. Include the real header directly.
#pragma once
#include <boost/graph/adjacency_list.hpp>
