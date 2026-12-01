CXX = g++
CXXFLAGS = -std=c++17 -g -Iinclude -Iinclude/Algorithms
LDFLAGS =
TARGET = phase1

# -------- Phase 1 ---------

SRC= \
    main.cpp \
    src/Graph.cpp \
    src/Node.cpp \
    src/Algorithms/ShortestPath.cpp \
    src/Algorithms/KNN.cpp

OBJ = $(SRC:.cpp=.o)

phase1: $(OBJ)
	$(CXX) $(CXXFLAGS) -O2 $(OBJ) -o $@ $(LDFLAGS)

debug: $(OBJ_1)
	$(CXX) $(CXXFLAGS) -O0 $(OBJ_1) -o $@ $(LDFLAGS)

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -O2 -c $< -o $@

clean:
	rm -f $(OBJ) $(TARGET)
