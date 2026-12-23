#ifndef MISSION__VORTEX_AUTONOMY__MOCK__RNG_HPP_
#define MISSION__VORTEX_AUTONOMY__MOCK__RNG_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace vortex::autonomy::mock {

/** Same numbers as Python's random.Random(seed), on every machine: a seed means
 * the same course everywhere, also the ones in doc/ab_tests.md. */
class Rng {
   public:
    explicit Rng(uint32_t seed) {
        fill(19650218u);
        uint32_t i = 1;
        for (uint32_t k = kN; k; --k) {
            s_[i] =
                (s_[i] ^ ((s_[i - 1] ^ (s_[i - 1] >> 30)) * 1664525u)) + seed;
            next_index(i);
        }
        for (uint32_t k = kN - 1; k; --k) {
            s_[i] =
                (s_[i] ^ ((s_[i - 1] ^ (s_[i - 1] >> 30)) * 1566083941u)) - i;
            next_index(i);
        }
        s_[0] = 0x80000000u;
    }

    /** [0, 1) */
    double random() {
        const uint32_t a = bits() >> 5, b = bits() >> 6;
        return (a * 67108864.0 + b) / 9007199254740992.0;
    }
    double uniform(double a, double b) { return a + (b - a) * random(); }
    double gauss(double mean, double sigma) {
        if (spare_) {
            return mean + *std::exchange(spare_, std::nullopt) * sigma;
        }
        const double angle = random() * 2 * M_PI;
        const double r = std::sqrt(-2.0 * std::log(1.0 - random()));
        spare_ = std::sin(angle) * r;
        return mean + std::cos(angle) * r * sigma;
    }
    /** 0 to n - 1 */
    size_t below(size_t n) {
        int width = 0;
        for (size_t k = n; k; k >>= 1) {
            ++width;
        }
        size_t r = n;
        while (r >= n) {
            r = bits() >> (32 - width);
        }
        return r;
    }
    /** a to b, both included */
    int randint(int a, int b) { return a + static_cast<int>(below(b - a + 1)); }
    template <typename T>
    T choice(const std::vector<T>& v) {
        return v[below(v.size())];
    }
    template <typename T>
    void shuffle(std::vector<T>& v) {
        for (size_t i = v.size() - 1; i > 0; --i) {
            std::swap(v[i], v[below(i + 1)]);
        }
    }
    /** k different ones, in random order */
    template <typename T>
    std::vector<T> sample(std::vector<T> v, size_t k) {
        std::vector<T> out;
        for (size_t i = 0; i < k; ++i) {
            const size_t j = below(v.size() - i);
            out.push_back(v[j]);
            v[j] = v[v.size() - i - 1];
        }
        return out;
    }

   private:
    static constexpr uint32_t kN = 624, kM = 397;

    void fill(uint32_t seed) {
        s_[0] = seed;
        for (uint32_t i = 1; i < kN; ++i) {
            s_[i] = 1812433253u * (s_[i - 1] ^ (s_[i - 1] >> 30)) + i;
        }
    }
    void next_index(uint32_t& i) {
        if (++i >= kN) {
            s_[0] = s_[kN - 1];
            i = 1;
        }
    }
    uint32_t bits() {
        if (at_ >= kN) {
            for (uint32_t k = 0; k < kN; ++k) {
                const uint32_t y =
                    (s_[k] & 0x80000000u) | (s_[(k + 1) % kN] & 0x7fffffffu);
                s_[k] = s_[(k + kM) % kN] ^ (y >> 1) ^
                        ((y & 1u) ? 0x9908b0dfu : 0u);
            }
            at_ = 0;
        }
        uint32_t y = s_[at_++];
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c5680u;
        y ^= (y << 15) & 0xefc60000u;
        return y ^ (y >> 18);
    }

    std::array<uint32_t, kN> s_;
    uint32_t at_{kN};
    std::optional<double> spare_;
};

}  // namespace vortex::autonomy::mock

#endif  // MISSION__VORTEX_AUTONOMY__MOCK__RNG_HPP_
