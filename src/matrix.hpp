// matrix.hpp - tiny fixed-size matrix, just enough for the IMM's 4x4 filters
#pragma once

template <int R, int C>
struct Mat {
    double a[R][C] = {};

    double& operator()(int i, int j) { return a[i][j]; }
    double operator()(int i, int j) const { return a[i][j]; }

    static Mat identity() {
        static_assert(R == C, "identity needs a square matrix");
        Mat m;
        for (int i = 0; i < R; ++i) m.a[i][i] = 1.0;
        return m;
    }
    Mat<C, R> T() const {   // transpose
        Mat<C, R> t;
        for (int i = 0; i < R; ++i)
            for (int j = 0; j < C; ++j) t.a[j][i] = a[i][j];
        return t;
    }
};

template <int R, int C>
Mat<R, C> operator+(Mat<R, C> x, const Mat<R, C>& y) {
    for (int i = 0; i < R; ++i)
        for (int j = 0; j < C; ++j) x.a[i][j] += y.a[i][j];
    return x;
}

template <int R, int C>
Mat<R, C> operator-(Mat<R, C> x, const Mat<R, C>& y) {
    for (int i = 0; i < R; ++i)
        for (int j = 0; j < C; ++j) x.a[i][j] -= y.a[i][j];
    return x;
}

template <int R, int C>
Mat<R, C> operator*(Mat<R, C> x, double s) {
    for (int i = 0; i < R; ++i)
        for (int j = 0; j < C; ++j) x.a[i][j] *= s;
    return x;
}

template <int R, int K, int C>
Mat<R, C> operator*(const Mat<R, K>& x, const Mat<K, C>& y) {
    Mat<R, C> m;
    for (int i = 0; i < R; ++i)
        for (int j = 0; j < C; ++j)
            for (int k = 0; k < K; ++k) m.a[i][j] += x.a[i][k] * y.a[k][j];
    return m;
}

inline double det(const Mat<2, 2>& m) { return m(0, 0) * m(1, 1) - m(0, 1) * m(1, 0); }

inline Mat<2, 2> inverse(const Mat<2, 2>& m) {
    double d = det(m);
    Mat<2, 2> r;
    r(0, 0) =  m(1, 1) / d;  r(0, 1) = -m(0, 1) / d;
    r(1, 0) = -m(1, 0) / d;  r(1, 1) =  m(0, 0) / d;
    return r;
}
