CXX = g++
CXXFLAGS = -std=c++11 -O2 -Wall

all: auton_sim

auton_sim: auton_sim.cpp
	$(CXX) $(CXXFLAGS) -o auton_sim auton_sim.cpp

run: auton_sim
	./auton_sim

clean:
	rm -f auton_sim

.PHONY: all run clean
