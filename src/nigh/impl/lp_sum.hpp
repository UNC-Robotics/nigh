// Software License Agreement (BSD-3-Clause)
//
// Copyright 2018 The University of North Carolina at Chapel Hill
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above
//    copyright notice, this list of conditions and the following
//    disclaimer in the documentation and/or other materials provided
//    with the distribution.
//
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived
//    from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT,
// INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
// HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
// STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED
// OF THE POSSIBILITY OF SUCH DAMAGE.

//! @author Jeff Ichnowski

#pragma once
#ifndef NIGH_METRIC_IMPL_LP_SUM_HPP
#define NIGH_METRIC_IMPL_LP_SUM_HPP

#include <cmath>
#include <cstddef>
#include <algorithm>
#include <type_traits>
#if defined(__AVX2__)
#include <immintrin.h>
#endif

namespace unc::robotics::nigh::impl {
    template <int p, typename Scalar>
    class LPSum {
        static_assert(p > 0, "p must be postitive or -1 for infinity");
        Scalar sum_;

    public:
        LPSum(Scalar d)
            : sum_(std::pow(std::abs(d), p))
        {
        }

        LPSum& operator += (Scalar d) {
            sum_ += std::pow(std::abs(d), p);
            return *this;
        }

        operator Scalar () const {
            return std::pow(sum_, 1/Scalar(p));
        }
    };

    template <typename Scalar>
    class LPSum<1, Scalar> {
        Scalar sum_;

    public:
        LPSum(Scalar d) : sum_(std::abs(d)) {}
        LPSum& operator += (Scalar d) {
            sum_ += std::abs(d);
            return *this;
        }
        operator Scalar () const {
            return sum_;
        }
    };

    template <typename Scalar>
    class LPSum<-1, Scalar> : public LPSum<1, Scalar> {
        using Base = LPSum<1, Scalar>;
        using Base::Base;

        LPSum& operator += (Scalar d) override {
            Base::sum_ = std::max(Base::sum_, std::abs(d));
            return *this;
        }
    };

    template <typename Scalar>
    class LPSum<2, Scalar> {
        Scalar sum_;

    public:
        LPSum(Scalar d) : sum_(d*d) {}
        LPSum& operator += (Scalar d) {
            sum_ += d*d;
            return *this;
        }
        operator Scalar () const {
            return std::sqrt(sum_);
        }
    };

#if defined(__AVX2__)
    inline float hsum256_ps(__m256 v) {
        __m128 lo = _mm256_castps256_ps128(v);
        __m128 hi = _mm256_extractf128_ps(v, 1);
        __m128 sum = _mm_add_ps(lo, hi);
        __m128 shuf = _mm_movehdup_ps(sum);
        sum = _mm_add_ps(sum, shuf);
        shuf = _mm_movehl_ps(shuf, sum);
        sum = _mm_add_ss(sum, shuf);
        return _mm_cvtss_f32(sum);
    }

    inline double hsum256_pd(__m256d v) {
        __m128d lo = _mm256_castpd256_pd128(v);
        __m128d hi = _mm256_extractf128_pd(v, 1);
        __m128d sum = _mm_add_pd(lo, hi);
        __m128d shuf = _mm_unpackhi_pd(sum, sum);
        sum = _mm_add_sd(sum, shuf);
        return _mm_cvtsd_f64(sum);
    }

    inline __m256 sqr_add_ps(__m256 d, __m256 acc) {
#if defined(__FMA__)
        return _mm256_fmadd_ps(d, d, acc);
#else
        return _mm256_add_ps(acc, _mm256_mul_ps(d, d));
#endif
    }

    inline __m256d sqr_add_pd(__m256d d, __m256d acc) {
#if defined(__FMA__)
        return _mm256_fmadd_pd(d, d, acc);
#else
        return _mm256_add_pd(acc, _mm256_mul_pd(d, d));
#endif
    }
#endif

    inline float l2Distance(const float* a, const float* b, std::size_t n) {
        std::size_t i = 0;
        float sum = 0.0f;
#if defined(__AVX2__)
        if (n >= 8) {
            __m256 acc0 = _mm256_setzero_ps();
            if (n >= 32) {
                __m256 acc1 = _mm256_setzero_ps();
                __m256 acc2 = _mm256_setzero_ps();
                __m256 acc3 = _mm256_setzero_ps();
                for (; i + 32 <= n; i += 32) {
                    __m256 d0 = _mm256_sub_ps(_mm256_loadu_ps(a + i), _mm256_loadu_ps(b + i));
                    __m256 d1 = _mm256_sub_ps(_mm256_loadu_ps(a + i + 8), _mm256_loadu_ps(b + i + 8));
                    __m256 d2 = _mm256_sub_ps(_mm256_loadu_ps(a + i + 16), _mm256_loadu_ps(b + i + 16));
                    __m256 d3 = _mm256_sub_ps(_mm256_loadu_ps(a + i + 24), _mm256_loadu_ps(b + i + 24));
                    acc0 = sqr_add_ps(d0, acc0);
                    acc1 = sqr_add_ps(d1, acc1);
                    acc2 = sqr_add_ps(d2, acc2);
                    acc3 = sqr_add_ps(d3, acc3);
                }
                acc0 = _mm256_add_ps(_mm256_add_ps(acc0, acc1), _mm256_add_ps(acc2, acc3));
            }
            for (; i + 8 <= n; i += 8) {
                __m256 d = _mm256_sub_ps(_mm256_loadu_ps(a + i), _mm256_loadu_ps(b + i));
                acc0 = sqr_add_ps(d, acc0);
            }
            sum = hsum256_ps(acc0);
        }
#else
        if (n >= 8) {
            float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
            for (; i + 4 <= n; i += 4) {
                float d0 = a[i] - b[i];
                float d1 = a[i + 1] - b[i + 1];
                float d2 = a[i + 2] - b[i + 2];
                float d3 = a[i + 3] - b[i + 3];
                s0 += d0 * d0;
                s1 += d1 * d1;
                s2 += d2 * d2;
                s3 += d3 * d3;
            }
            sum = (s0 + s1) + (s2 + s3);
        }
#endif
        for (; i < n; ++i) {
            float d = a[i] - b[i];
            sum += d * d;
        }
        return std::sqrt(sum);
    }

    inline double l2Distance(const double* a, const double* b, std::size_t n) {
        std::size_t i = 0;
        double sum = 0.0;
#if defined(__AVX2__)
        if (n >= 4) {
            __m256d acc0 = _mm256_setzero_pd();
            if (n >= 16) {
                __m256d acc1 = _mm256_setzero_pd();
                __m256d acc2 = _mm256_setzero_pd();
                __m256d acc3 = _mm256_setzero_pd();
                for (; i + 16 <= n; i += 16) {
                    __m256d d0 = _mm256_sub_pd(_mm256_loadu_pd(a + i), _mm256_loadu_pd(b + i));
                    __m256d d1 = _mm256_sub_pd(_mm256_loadu_pd(a + i + 4), _mm256_loadu_pd(b + i + 4));
                    __m256d d2 = _mm256_sub_pd(_mm256_loadu_pd(a + i + 8), _mm256_loadu_pd(b + i + 8));
                    __m256d d3 = _mm256_sub_pd(_mm256_loadu_pd(a + i + 12), _mm256_loadu_pd(b + i + 12));
                    acc0 = sqr_add_pd(d0, acc0);
                    acc1 = sqr_add_pd(d1, acc1);
                    acc2 = sqr_add_pd(d2, acc2);
                    acc3 = sqr_add_pd(d3, acc3);
                }
                acc0 = _mm256_add_pd(_mm256_add_pd(acc0, acc1), _mm256_add_pd(acc2, acc3));
            }
            for (; i + 4 <= n; i += 4) {
                __m256d d = _mm256_sub_pd(_mm256_loadu_pd(a + i), _mm256_loadu_pd(b + i));
                acc0 = sqr_add_pd(d, acc0);
            }
            sum = hsum256_pd(acc0);
        }
#else
        if (n >= 8) {
            double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0;
            for (; i + 4 <= n; i += 4) {
                double d0 = a[i] - b[i];
                double d1 = a[i + 1] - b[i + 1];
                double d2 = a[i + 2] - b[i + 2];
                double d3 = a[i + 3] - b[i + 3];
                s0 += d0 * d0;
                s1 += d1 * d1;
                s2 += d2 * d2;
                s3 += d3 * d3;
            }
            sum = (s0 + s1) + (s2 + s3);
        }
#endif
        for (; i < n; ++i) {
            double d = a[i] - b[i];
            sum += d * d;
        }
        return std::sqrt(sum);
    }

    inline float l1Distance(const float* a, const float* b, std::size_t n) {
        std::size_t i = 0;
        float sum = 0.0f;
#if defined(__AVX2__)
        if (n >= 8) {
            const __m256 sign = _mm256_set1_ps(-0.0f);
            __m256 acc0 = _mm256_setzero_ps();
            if (n >= 32) {
                __m256 acc1 = _mm256_setzero_ps();
                __m256 acc2 = _mm256_setzero_ps();
                __m256 acc3 = _mm256_setzero_ps();
                for (; i + 32 <= n; i += 32) {
                    acc0 = _mm256_add_ps(acc0, _mm256_andnot_ps(sign, _mm256_sub_ps(_mm256_loadu_ps(a + i), _mm256_loadu_ps(b + i))));
                    acc1 = _mm256_add_ps(acc1, _mm256_andnot_ps(sign, _mm256_sub_ps(_mm256_loadu_ps(a + i + 8), _mm256_loadu_ps(b + i + 8))));
                    acc2 = _mm256_add_ps(acc2, _mm256_andnot_ps(sign, _mm256_sub_ps(_mm256_loadu_ps(a + i + 16), _mm256_loadu_ps(b + i + 16))));
                    acc3 = _mm256_add_ps(acc3, _mm256_andnot_ps(sign, _mm256_sub_ps(_mm256_loadu_ps(a + i + 24), _mm256_loadu_ps(b + i + 24))));
                }
                acc0 = _mm256_add_ps(_mm256_add_ps(acc0, acc1), _mm256_add_ps(acc2, acc3));
            }
            for (; i + 8 <= n; i += 8) {
                acc0 = _mm256_add_ps(acc0, _mm256_andnot_ps(sign, _mm256_sub_ps(_mm256_loadu_ps(a + i), _mm256_loadu_ps(b + i))));
            }
            sum = hsum256_ps(acc0);
        }
#else
        if (n >= 8) {
            float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
            for (; i + 4 <= n; i += 4) {
                s0 += std::abs(a[i] - b[i]);
                s1 += std::abs(a[i + 1] - b[i + 1]);
                s2 += std::abs(a[i + 2] - b[i + 2]);
                s3 += std::abs(a[i + 3] - b[i + 3]);
            }
            sum = (s0 + s1) + (s2 + s3);
        }
#endif
        for (; i < n; ++i) {
            sum += std::abs(a[i] - b[i]);
        }
        return sum;
    }

    inline double l1Distance(const double* a, const double* b, std::size_t n) {
        std::size_t i = 0;
        double sum = 0.0;
#if defined(__AVX2__)
        if (n >= 4) {
            const __m256d sign = _mm256_set1_pd(-0.0);
            __m256d acc0 = _mm256_setzero_pd();
            if (n >= 16) {
                __m256d acc1 = _mm256_setzero_pd();
                __m256d acc2 = _mm256_setzero_pd();
                __m256d acc3 = _mm256_setzero_pd();
                for (; i + 16 <= n; i += 16) {
                    acc0 = _mm256_add_pd(acc0, _mm256_andnot_pd(sign, _mm256_sub_pd(_mm256_loadu_pd(a + i), _mm256_loadu_pd(b + i))));
                    acc1 = _mm256_add_pd(acc1, _mm256_andnot_pd(sign, _mm256_sub_pd(_mm256_loadu_pd(a + i + 4), _mm256_loadu_pd(b + i + 4))));
                    acc2 = _mm256_add_pd(acc2, _mm256_andnot_pd(sign, _mm256_sub_pd(_mm256_loadu_pd(a + i + 8), _mm256_loadu_pd(b + i + 8))));
                    acc3 = _mm256_add_pd(acc3, _mm256_andnot_pd(sign, _mm256_sub_pd(_mm256_loadu_pd(a + i + 12), _mm256_loadu_pd(b + i + 12))));
                }
                acc0 = _mm256_add_pd(_mm256_add_pd(acc0, acc1), _mm256_add_pd(acc2, acc3));
            }
            for (; i + 4 <= n; i += 4) {
                acc0 = _mm256_add_pd(acc0, _mm256_andnot_pd(sign, _mm256_sub_pd(_mm256_loadu_pd(a + i), _mm256_loadu_pd(b + i))));
            }
            sum = hsum256_pd(acc0);
        }
#else
        if (n >= 8) {
            double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0;
            for (; i + 4 <= n; i += 4) {
                s0 += std::abs(a[i] - b[i]);
                s1 += std::abs(a[i + 1] - b[i + 1]);
                s2 += std::abs(a[i + 2] - b[i + 2]);
                s3 += std::abs(a[i + 3] - b[i + 3]);
            }
            sum = (s0 + s1) + (s2 + s3);
        }
#endif
        for (; i < n; ++i) {
            sum += std::abs(a[i] - b[i]);
        }
        return sum;
    }
}

#endif
