// four_bar：平面四连杆的正反解、传动比、死点与参数检查。
#include "lib/kinematics/four_bar.hpp"

#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

namespace
{

using kinematics::FourBar;

constexpr float PI{3.14159265359F};

bool near(float actual, float expected, float tolerance = 1.0e-5F)
{
    return std::fabs(actual - expected) <= tolerance;
}

// 平行四边形：O₂ (0, 0)、O₄ (1, 0)，两摇杆 0.5、连杆 1，输出角恒等于输入角，传动比 1。
// 装配位姿两杆都朝上（方向角 π/2）；A = (0, 0.5)，B 是以 A 为圆心半径 1、以 O₄ 为圆心半径 0.5 的交点 (1, 0.5)。
FourBar::Config parallelogram()
{
    FourBar::Config config{};
    config.input_pivot = {0.0F, 0.0F};
    config.output_pivot = {1.0F, 0.0F};
    config.input_length_m = 0.5F;
    config.coupler_length_m = 1.0F;
    config.output_length_m = 0.5F;
    config.input_zero_rad = 0.5F * PI;
    config.output_zero_rad = 0.5F * PI;
    return config;
}

// 选出能复现装配位姿的分支
FourBar::Config with_branches(FourBar::Config config)
{
    for (const float output_branch : {1.0F, -1.0F})
    {
        for (const float input_branch : {1.0F, -1.0F})
        {
            config.output_branch = output_branch;
            config.input_branch = input_branch;
            FourBar linkage;
            assert(linkage.init(config));
            float output = 0.0F;
            float input = 0.0F;
            float ratio = 0.0F;
            if (linkage.output(0.0F, output, ratio) && near(output, 0.0F) && linkage.input(0.0F, input, ratio) &&
                near(input, 0.0F))
            {
                return config;
            }
        }
    }
    assert(false && "没有能复现装配位姿的分支");
    return config;
}

void test_parallelogram()
{
    FourBar linkage;
    assert(linkage.init(with_branches(parallelogram())));
    for (float angle = -1.2F; angle <= 1.2F; angle += 0.1F)
    {
        float output = 0.0F;
        float ratio = 0.0F;
        assert(linkage.output(angle, output, ratio));
        assert(near(output, angle, 2.0e-5F));
        assert(near(ratio, 1.0F, 1.0e-4F));
    }
}

void test_signs()
{
    // 两个关节都取反向：角度关系不变；只把输出取反向：输出角与传动比都变号
    FourBar::Config config = with_branches(parallelogram());
    config.input_sign = -1.0F;
    config.output_sign = -1.0F;
    FourBar both;
    assert(both.init(config));
    float output = 0.0F;
    float ratio = 0.0F;
    assert(both.output(0.3F, output, ratio));
    assert(near(output, 0.3F, 2.0e-5F) && near(ratio, 1.0F, 1.0e-4F));

    config.input_sign = 1.0F;
    FourBar flipped;
    assert(flipped.init(config));
    assert(flipped.output(0.3F, output, ratio));
    assert(near(output, -0.3F, 2.0e-5F) && near(ratio, -1.0F, 1.0e-4F));
}

// 一般的曲柄摇杆：正反解互逆，传动比与数值微分一致，反解给的传动比与正解相同
FourBar::Config crank_rocker()
{
    FourBar::Config config{};
    config.input_pivot = {0.0F, 0.0F};
    config.output_pivot = {0.06F, 0.01F};
    config.input_length_m = 0.02F;
    config.coupler_length_m = 0.065F;
    config.output_length_m = 0.04F;
    config.input_zero_rad = 0.3F;
    config.output_zero_rad = 1.9F;
    config.input_sign = -1.0F;
    config.output_sign = -1.0F;
    // output_zero_rad 不是装配位姿的真实方向时，输出角带一个常数偏移，不影响互逆与传动比
    return config;
}

void test_inverse_and_ratio()
{
    FourBar::Config config = crank_rocker();
    // 用正解的结果定输出零位，使 q_in = 0 ↔ q_out = 0
    for (const float branch : {1.0F, -1.0F})
    {
        config.output_branch = branch;
        FourBar probe;
        assert(probe.init(config));
        float output = 0.0F;
        float ratio = 0.0F;
        if (probe.output(0.0F, output, ratio))
        {
            config.output_zero_rad += config.output_sign * output;
            break;
        }
    }
    config = with_branches(config);
    FourBar linkage;
    assert(linkage.init(config));
    // 正解与传动比：整个能解的范围
    const float step = 1.0e-3F;
    int checked = 0;
    for (float angle = -2.5F; angle <= 2.5F; angle += 0.05F)
    {
        float output = 0.0F;
        float ratio = 0.0F;
        float before = 0.0F;
        float after = 0.0F;
        float unused = 0.0F;
        if (!linkage.output(angle, output, ratio) || !linkage.output(angle - step, before, unused) ||
            !linkage.output(angle + step, after, unused))
        {
            continue;
        }
        assert(near(ratio, (after - before) / (2.0F * step), 2.0e-3F));
        ++checked;
    }
    assert(checked > 20);
    // 反解：只在装配位姿所在的那一段（两侧到输出的极限位为止，过了极限位输入侧换分支）
    float assembly_ratio = 0.0F;
    float unused = 0.0F;
    assert(linkage.output(0.0F, unused, assembly_ratio));
    checked = 0;
    for (const float direction : {1.0F, -1.0F})
    {
        for (float angle = 0.0F; std::fabs(angle) <= 2.5F; angle += direction * 0.05F)
        {
            float output = 0.0F;
            float ratio = 0.0F;
            if (!linkage.output(angle, output, ratio) || ratio * assembly_ratio <= 0.0F)
            {
                break;
            }
            float input = 0.0F;
            float inverse_ratio = 0.0F;
            if (!linkage.input(output, input, inverse_ratio))
            {
                break; // 到了极限位附近
            }
            assert(near(input, angle, 2.0e-4F));
            assert(near(inverse_ratio, ratio, 1.0e-3F));
            ++checked;
        }
    }
    assert(checked > 10);
}

void test_dead_points()
{
    FourBar::Config config = with_branches(parallelogram());
    FourBar linkage;
    assert(linkage.init(config));
    float value = 0.0F;
    float ratio = 0.0F;
    // 平行四边形在两杆都水平（±π/2）时连杆与两杆共线：正反解都退化
    assert(!linkage.output(0.5F * PI, value, ratio));
    assert(!linkage.input(-0.5F * PI, value, ratio));
    // 够不着：输出杆转到连杆够不到的位置
    config.coupler_length_m = 0.2F;
    config.input_length_m = 0.1F;
    config.output_length_m = 0.1F;
    FourBar short_coupler;
    assert(short_coupler.init(config));
    assert(!short_coupler.output(0.0F, value, ratio));
}

void test_invalid()
{
    FourBar linkage;
    float value = 0.0F;
    float ratio = 0.0F;
    assert(!linkage.output(0.0F, value, ratio)); // 未初始化

    FourBar::Config config = parallelogram();
    config.coupler_length_m = 0.0F;
    assert(!linkage.init(config));
    config = parallelogram();
    config.output_pivot = config.input_pivot;
    assert(!linkage.init(config));
    config = parallelogram();
    config.input_sign = 0.5F;
    assert(!linkage.init(config));
    config = parallelogram();
    config.output_branch = 0.0F;
    assert(!linkage.init(config));
    config = parallelogram();
    config.input_zero_rad = std::numeric_limits<float>::quiet_NaN();
    assert(!linkage.init(config));
    config = parallelogram();
    config.minimum_transmission_rad = 0.5F * PI;
    assert(!linkage.init(config));

    assert(linkage.init(with_branches(parallelogram())));
    value = 7.0F;
    ratio = 7.0F;
    assert(!linkage.output(std::numeric_limits<float>::infinity(), value, ratio));
    assert(value == 7.0F && ratio == 7.0F); // 失败时输出不改
}

} // namespace

int main()
{
    test_parallelogram();
    test_signs();
    test_inverse_and_ratio();
    test_dead_points();
    test_invalid();
    return 0;
}
