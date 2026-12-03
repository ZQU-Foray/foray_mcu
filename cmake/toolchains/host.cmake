# 宿主机构建（宿主测试、框架独立构建）：使用本机的 GCC 或 Clang，不交叉编译。
# 根 CMakeLists.txt 据 CMAKE_CROSSCOMPILING 区分固件构建与宿主构建；本文件只是显式声明，
# 让 presets 三种构建都经由 cmake/toolchains/ 选择。MSVC 不支持（根 CMakeLists.txt 会检查）。
set(TOOLCHAIN_CPU host)

# Debug 构建打开 libstdc++ 的断言（std::array 下标越界等当场中止）：固件用的 GCC 15 在 -O0 下默认就开，
# 宿主上的 GCC 13 要显式打开，否则固件上会中止的越界在宿主测试里抓不到。libc++ 不认这个宏，无影响。
string(APPEND CMAKE_CXX_FLAGS_DEBUG_INIT " -D_GLIBCXX_ASSERTIONS")
