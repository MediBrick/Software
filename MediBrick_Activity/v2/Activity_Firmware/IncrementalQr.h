#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

template <std::size_t Columns>
class IncrementalQr {
public:
    // A row contributes weight * (row * x - rhs)^2 to the objective.
    void add(const double (&row)[Columns], double rhs, double weight = 1.0) {
        if (weight == 0.0) return;
        const double scale = std::sqrt(weight);
        double incoming[Columns];
        for (std::size_t col = 0; col < Columns; ++col) incoming[col] = scale * row[col];
        rhs *= scale;

        for (std::size_t pivot = 0; pivot < Columns; ++pivot) {
            if (incoming[pivot] == 0.0) continue;
            const double oldDiagonal = r_[pivot][pivot];
            const double diagonal = std::hypot(oldDiagonal, incoming[pivot]);
            const double cosine = oldDiagonal / diagonal;
            const double sine = incoming[pivot] / diagonal;
            r_[pivot][pivot] = diagonal;
            for (std::size_t col = pivot + 1; col < Columns; ++col) {
                const double oldEntry = r_[pivot][col];
                r_[pivot][col] = cosine * oldEntry + sine * incoming[col];
                incoming[col] = cosine * incoming[col] - sine * oldEntry;
            }
            const double oldRhs = transformedRhs_[pivot];
            transformedRhs_[pivot] = cosine * oldRhs + sine * rhs;
            rhs = cosine * rhs - sine * oldRhs;
        }
    }

    // Use the infinity-norm condition number of the small triangular factor.
    bool solve(double (&coefficients)[Columns], double& condition) const {
        condition = std::numeric_limits<double>::infinity();
        double norm = 0.0;
        for (std::size_t row = 0; row < Columns; ++row) {
            double sum = 0.0;
            for (std::size_t col = row; col < Columns; ++col) sum += std::fabs(r_[row][col]);
            norm = std::max(norm, sum);
        }
        const double rankTolerance = norm * Columns * std::numeric_limits<double>::epsilon();
        for (std::size_t row = 0; row < Columns; ++row) {
            if (!(r_[row][row] > rankTolerance)) return false;
        }

        double inverseRowSums[Columns]{};
        for (std::size_t col = 0; col < Columns; ++col) {
            double basis[Columns]{};
            double inverseColumn[Columns];
            basis[col] = 1.0;
            backSubstitute(basis, inverseColumn);
            for (std::size_t row = 0; row < Columns; ++row) {
                inverseRowSums[row] += std::fabs(inverseColumn[row]);
            }
        }
        condition = norm * *std::max_element(inverseRowSums, inverseRowSums + Columns);
        backSubstitute(transformedRhs_, coefficients);
        return std::isfinite(condition);
    }

private:
    void backSubstitute(const double (&rhs)[Columns], double (&solution)[Columns]) const {
        for (std::size_t row = Columns; row-- > 0;) {
            double value = rhs[row];
            for (std::size_t col = row + 1; col < Columns; ++col) value -= r_[row][col] * solution[col];
            solution[row] = value / r_[row][row];
        }
    }

    double r_[Columns][Columns]{};
    double transformedRhs_[Columns]{};
};
