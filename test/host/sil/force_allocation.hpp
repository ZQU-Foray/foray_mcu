#ifndef SIL_FORCE_ALLOCATION_HPP
#define SIL_FORCE_ALLOCATION_HPP

#include <array>
#include <cmath>

namespace chassis
{
using WheelValues = std::array<float, 4>;
using Wrench = std::array<float, 3>;
using Columns = std::array<Wrench, 4>;

// 四变量盒约束二次规划。先试无约束解，再枚举上下界活跃集，最多 3⁴ 个。
// 正则项令自由变量的主子矩阵正定。找到满足一阶最优条件的可行解即可退出。
class ForceAllocation
{
  public:
    static bool solve(const Columns &columns,
                      const Wrench &request,
                      float radius,
                      const WheelValues &previous,
                      const WheelValues &lower,
                      const WheelValues &upper,
                      WheelValues &result)
    {
        constexpr float REGULARIZATION = 0.001F;
        constexpr float SMOOTHING = 0.01F;
        const float moment_weight = 1.0F / (radius * radius);
        auto dot = [moment_weight](const Wrench &a, const Wrench &b)
        { return a[0] * b[0] + a[1] * b[1] + moment_weight * a[2] * b[2]; };
        Matrix h{};
        WheelValues rhs{};
        for (std::size_t i = 0; i < 4; ++i)
        {
            rhs[i] = dot(columns[i], request) + SMOOTHING * previous[i];
            for (std::size_t j = 0; j < 4; ++j)
            {
                h[i][j] = dot(columns[i], columns[j]);
            }
            h[i][i] += REGULARIZATION + SMOOTHING;
        }
        for (unsigned mask = 0; mask < 81; ++mask)
        {
            unsigned code = mask;
            Matrix m = h;
            WheelValues x = rhs;
            std::array<unsigned, 4> bound{};
            for (std::size_t i = 0; i < 4; ++i)
            {
                bound[i] = code % 3;
                code /= 3;
                if (bound[i] == 0)
                {
                    continue;
                }
                x[i] = bound[i] == 1 ? lower[i] : upper[i];
                for (std::size_t j = 0; j < 4; ++j)
                {
                    if (j == i)
                    {
                        continue;
                    }
                    x[j] -= m[j][i] * x[i];
                    m[j][i] = m[i][j] = 0;
                }
                m[i][i] = 1;
            }
            if (!eliminate(m, x))
            {
                return false;
            }
            bool valid = true;
            for (std::size_t i = 0; i < 4; ++i)
            {
                if (!std::isfinite(x[i]) || x[i] < lower[i] || x[i] > upper[i])
                {
                    valid = false;
                    break;
                }
                float gradient = -rhs[i];
                for (std::size_t j = 0; j < 4; ++j)
                {
                    gradient += h[i][j] * x[j];
                }
                constexpr float TOL = 0.0005F;
                if ((bound[i] != 2 && gradient < -TOL) || (bound[i] != 1 && gradient > TOL))
                {
                    valid = false;
                    break;
                }
            }
            if (valid)
            {
                result = x;
                return true;
            }
        }
        return false;
    }

  private:
    using Matrix = std::array<WheelValues, 4>;
    static bool eliminate(Matrix &m, WheelValues &x)
    {
        for (std::size_t i = 0; i < 4; ++i)
        {
            if (!(m[i][i] > 0.0F))
            {
                return false;
            }
            for (std::size_t j = i + 1; j < 4; ++j)
            {
                const float scale = m[j][i] / m[i][i];
                x[j] -= scale * x[i];
                for (std::size_t k = i + 1; k < 4; ++k)
                {
                    m[j][k] -= scale * m[i][k];
                }
            }
        }
        for (std::size_t i = 4; i-- > 0;)
        {
            for (std::size_t j = i + 1; j < 4; ++j)
            {
                x[i] -= m[i][j] * x[j];
            }
            x[i] /= m[i][i];
        }
        return true;
    }
};
} // namespace chassis
#endif
