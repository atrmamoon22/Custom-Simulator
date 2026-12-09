#ifndef FINITE_DIFFERENCE_HPP
#define FINITE_DIFFERENCE_HPP


template<int N, typename Function>
Eigen::MatrixXd centralDifference(
    const Eigen::Matrix<double, N, 1>& x,
    Function f
) {
    constexpr int M = 12;

    Eigen::MatrixXd J(M, N);

    const double eps = 1e-5;

    for (int j = 0; j < N; j++) {

        auto x_plus = x;
        auto x_minus = x;

        double h = eps * std::max(1.0, std::abs(x[j]));

        x_plus[j] += h;
        x_minus[j] -= h;

        J.col(j) = (f(x_plus) - f(x_minus)) / (2.0 * h);
    }

    return J;
}
#endif