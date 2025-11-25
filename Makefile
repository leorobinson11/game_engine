CXX = g++
CXXFLAGS = -Wall -std=c++17 $(shell sdl2-config --cflags)
LDFLAGS = $(shell sdl2-config --libs) -lSDL2_ttf

SRC = $(wildcard *.cpp utils/*.cpp narrowphase/*.cpp)
OBJ = $(SRC:.cpp=.o)
OUT = start

all: $(OUT)

$(OUT): $(OBJ)
	$(CXX) $(OBJ) -o $(OUT) $(LDFLAGS)

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

clean:
	rm -f $(OBJ) $(OUT)
