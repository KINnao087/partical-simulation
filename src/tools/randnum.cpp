#include "randnum.h"

#include <random>

std::random_device rd;
std::mt19937 gen(rd());

int getRandInt(int l, int r) {
	std::uniform_int_distribution<int> dist(l, r);

	return dist(gen);
}
