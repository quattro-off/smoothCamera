#ifndef RANDOM__H_
#define RANDOM__H_

#include <random>

// Случайное число типа float из диапазона [_min, _max).
inline float random_float(std::mt19937& _rng, float _min, float _max)
{
    return std::uniform_real_distribution<float>(_min, _max)(_rng);
}

#endif
