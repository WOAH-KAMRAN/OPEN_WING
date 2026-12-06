#pragma once
#include <cmath>
#include <cstdint>
#include <random>

// Deterministic RNG: one seed -> identical run.
class Rng {
public:
    explicit Rng(uint64_t seed = 1) : gen_(seed) {}
    void seed(uint64_t s) { gen_.seed(s); }
    double uniform(double lo = 0.0, double hi = 1.0) { return std::uniform_real_distribution<double>(lo, hi)(gen_); }
    double gauss(double sigma = 1.0) { return sigma == 0.0 ? 0.0 : std::normal_distribution<double>(0.0, sigma)(gen_); }
    uint64_t next() { return gen_(); }
private:
    std::mt19937_64 gen_;
};

// First-order Gauss-Markov process: stationary std-dev sigma, correlation time tau.
struct GaussMarkov {
    double sigma = 0, tau = 1, x = 0;
    void init(Rng &r) { x = r.gauss(sigma); }
    double step(Rng &r, double dt) {
        if (sigma <= 0) return x = 0;
        double a = std::exp(-dt / tau);
        x = a * x + std::sqrt(1 - a * a) * r.gauss(sigma);
        return x;
    }
};
