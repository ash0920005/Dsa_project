CXX = g++
CXXFLAGS = -std=c++17 -O2 -g \
           -Iinclude \
           -Iinclude/Algorithms \
           -Iinclude/routingkit

LDFLAGS =
TARGET = phase2

# -----------------------------
# Source files
# -----------------------------

SRC = \
    main.cpp \
    src/Graph.cpp \
    src/Algorithms/KShortestPaths.cpp \
    src/contraction_hierarchy.cpp \
    src/graph_util.cpp

OBJ = $(SRC:.cpp=.o)

# -----------------------------
# Build target
# -----------------------------

$(TARGET): $(OBJ)
	$(CXX) $(CXXFLAGS) $(OBJ) -o $@ $(LDFLAGS)

# -----------------------------
# Explicit dependencies
# -----------------------------

main.o: main.cpp \
        include/Graph.hpp \
        include/Node.hpp

src/Graph.o: src/Graph.cpp \
             include/Graph.hpp \
             include/Node.hpp 

src/Algorithms/KShortestPaths.o: src/Algorithms/KShortestPaths.cpp \
                                 include/Algorithms/KShortestPaths.hpp \
                                 include/Graph.hpp

src/Algorithms/KShortestPaths_heuristic.o: src/Algorithms/KShortestPaths_heuristic.cpp \
                                           include/Algorithms/KShortestPaths_heuristic.hpp \
                                           include/Graph.hpp

src/contraction_hierarchy.o: src/contraction_hierarchy.cpp \
                             src/graph_util.cpp \
                             include/routingkit/contraction_hierarchy.h \
                             include/routingkit/graph_util.h

src/graph_util.o: src/graph_util.cpp \
                  include/routingkit/graph_util.h \
                  include/routingkit/id_queue.h \
                  include/routingkit/inverse_vector.h \
                  include/routingkit/constants.h

# -----------------------------
# Generic compile rule
# -----------------------------

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

# -----------------------------
# Cleaning
# -----------------------------

clean:
	rm -f $(OBJ) $(TARGET)
