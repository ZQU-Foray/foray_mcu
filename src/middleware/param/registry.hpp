#ifndef MIDDLEWARE_PARAM_REGISTRY_HPP
#define MIDDLEWARE_PARAM_REGISTRY_HPP

#include "hal/nvs.hpp"
#include "hal/os/clock.hpp"
#include "middleware/param/field.hpp"
#include "middleware/param/group.hpp"
#include "middleware/param/store.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace param
{

/**
 * @brief 参数登记表：组合根的一个全局对象，最多 16 组，每组最多 255 个字段、全部字段不超过 256。
 *
 * - `add(name, group)`：组名由组合根给（同一能力的两个实例用不同的名字），只用小写字母、数字与下划线；
 *   每个字段的键是 "<组名>.<字段名>" 加类型的 32 位 FNV-1a 哈希，`add()` 时查重，冲突返回 false。
 * - `load()`：启动期在全部 `add()` 之后调用，读最新的快照写进各组 `pending_` 并要求生效（`sequence_` 加 1）；
 *   日志写坏或剩下的地方放不下时在这里压缩（整区擦除、重写一份）。
 * - `step()`：参数任务每轮调用，处理保存与恢复默认；每轮最多写一条 32 B。
 * - 给通信口（G4b）留的接口：按名字查字段、按下标列字段、读、写、`commit(组)`、请求保存/恢复默认。
 *
 * 调试器（EmberProbe）的路径：改 `g_xxx.parameters_.pending_.…` 再把 `g_xxx.parameters_.sequence_` 加 1；
 * 要保存就把 `g_param.control.save_request` 加 1。
 *
 * 成员全是 0 初值：组合根里的 `g_param` 是常量初始化、落在 `.bss`，没有全局构造，也不占 flash 的初值副本。
 */
class Registry final
{
  public:
    static constexpr std::size_t MAX_GROUPS{16U};
    static constexpr std::size_t MAX_FIELDS{256U};
    static constexpr std::size_t MAX_GROUP_NAME{15U};

    /** 组合根注入的依赖：参数快照存哪块区（nullptr：不存 Flash）。 */
    struct Config
    {
        hal::nvs::Region *nvs;
    };

    /** 调试器写：加 1 就是请求一次。 */
    struct Control
    {
        std::uint32_t save_request{0U};
        std::uint32_t reset_request{0U};
    };

    using SaveResult = Store::SaveResult;

    /** 统计与诊断，调试器可读（只有运行 step() 的任务写，load() 里也写一部分）。 */
    struct Report
    {
        std::uint32_t groups;
        std::uint32_t fields;
        bool storage_available;
        std::uint32_t capacity_records;     // 这一区能放多少条 32 B
        std::uint32_t used_records;         // 已用（追加位置）
        std::uint32_t snapshot_sequence;    // 最新有效快照的序号（0：还没有）
        std::uint32_t loaded_fields;        // 启动时从快照载入的字段
        std::uint32_t unknown_keys;         // 启动时不认识的键（改名、删掉、改了类型）
        std::uint32_t compactions;          // 启动时压缩的次数（0 或 1）
        std::uint32_t load_rejected_groups; // 位 g：第 g 组载入的值被能力拒绝
        std::uint32_t saves;                // 本次上电保存成功的次数
        SaveResult last_save;               // 最近一次保存的结果
        std::uint32_t busy_retries;         // 写遇 BUSY 推迟的次数
    };

    /** 给通信口用的字段信息：组名与字段名分开（字段名相对组名）。 */
    struct FieldInfo
    {
        const char *group;
        const char *name;
        FieldType type;
        std::uint32_t key;
        std::uint8_t group_index;
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    /** 登记一个组。组名非法、重名、键冲突、超出上限、在 load() 之后调用都返回 false。 */
    template <typename T>
    [[nodiscard]] bool add(const char *name, Group<T> &group) noexcept
    {
        return add_view(name, group.view());
    }

    /**
     * @brief 启动期，全部 add() 之后：读最新的快照写进各组 pending_ 并要求生效；要压缩就在这里做。
     * @return 存储不可用也返回 true（能力照常跑，只是参数不保存）。
     */
    [[nodiscard]] bool load() noexcept;

    /** 参数任务每轮调用：处理保存、恢复默认，每轮最多写一条 32 B。 */
    void step(hal::os::Microseconds now) noexcept;

    [[nodiscard]] std::size_t field_count() const noexcept;
    [[nodiscard]] bool field(std::size_t index, FieldInfo &info) const noexcept;
    [[nodiscard]] bool find(const char *path, std::size_t &index) const noexcept; // "gimbal.yaw.angle.kp"
    [[nodiscard]] bool get(std::size_t index, std::uint32_t &bits) const noexcept;
    [[nodiscard]] bool set(std::size_t index, std::uint32_t bits) noexcept; // 写 pending_，不要求生效
    [[nodiscard]] bool commit(std::size_t group_index) noexcept;            // sequence_ 加 1
    void request_save() noexcept;
    void request_reset() noexcept;
    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

    /** 调试器路径：g_param.control.save_request 加 1。 */
    Control control{};

  private:
    struct FieldEntry
    {
        std::uint32_t key;
        std::uint8_t group; // 组序号
        std::uint8_t field; // 组内字段序号
    };

    struct LoadMark
    {
        bool active;            // 这个组启动时载入过值
        std::uint32_t sequence; // 载入后要求生效的那一次
        std::uint32_t rejected; // 载入时的 rejected_count
    };

    [[nodiscard]] bool add_view(const char *name, const GroupView &view) noexcept;
    [[nodiscard]] Store::Source source() noexcept;
    static void on_entry(void *context, std::uint32_t key, std::uint32_t value) noexcept;
    void load_entry(std::uint32_t key, std::uint32_t value) noexcept;
    void check_load_rejections() noexcept;
    void apply_reset() noexcept;
    [[nodiscard]] bool all_settled() const noexcept;
    void update_report() noexcept;

    hal::nvs::Region *nvs_{nullptr};
    Store store_{};
    std::array<GroupView, MAX_GROUPS> groups_{};
    std::array<const char *, MAX_GROUPS> group_names_{};
    std::array<FieldEntry, MAX_FIELDS> entries_{};
    std::array<std::uint32_t, MAX_FIELDS> keys_{}; // 按拍平顺序的键，给 Store 造快照
    std::array<LoadMark, MAX_GROUPS> load_marks_{};
    Report report_{};
    std::size_t group_count_{0U};
    std::size_t field_count_{0U};
    bool loaded_{false};
    bool save_pending_{false};
    bool save_enabled_{false}; // init() 里置 true；写失败之后本次上电不再保存
    std::uint32_t save_seen_{0U};
    std::uint32_t reset_seen_{0U};
};

// 保存时要记下每个组当时的 sequence：登记表里的组数不能超过快照存的后备数组
static_assert(Registry::MAX_GROUPS <= Store::MAX_SOURCE_GROUPS, "登记表的组数超过 Store 能记的组数");

} // namespace param

#endif // MIDDLEWARE_PARAM_REGISTRY_HPP
