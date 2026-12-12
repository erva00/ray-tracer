CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O3 -Wall -Wextra
CPPFLAGS += -Iexternal
LDFLAGS  += -pthread

SRC = src/main.cpp src/scene.cpp src/bvh.cpp src/renderer.cpp src/stb_impl.cpp external/tinyxml2.cpp
OBJ = $(SRC:%.cpp=build/%.o)

raytracer: $(OBJ)
	$(CXX) $(CXXFLAGS) -o $@ $(OBJ) $(LDFLAGS)

build/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@

-include $(OBJ:.o=.d)

clean:
	rm -rf build raytracer

.PHONY: clean
