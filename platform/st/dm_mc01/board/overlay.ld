/* DM-MC01 的主栈，作为第二个 -T 追加在生成的链接脚本之后（生成的 .ld 不改）。
 * 裸机上主循环与全部中断共用主栈，生成脚本只留 1 KB。这里给栈的符号重新赋值（后面的赋值生效），
 * 改用 RAM 顶部的 16 KB：启动代码、newlib 的 _start 与 _sbrk 都从这些符号取栈的位置。
 * 启动代码把 __StackLimit 写进 MSPLIM，栈溢出会触发 UsageFault。 */
STACK_SIZE = 0x4000;
__StackTop = ORIGIN(RAM) + LENGTH(RAM);
__StackLimit = __StackTop - STACK_SIZE;
__stack = __StackTop;
_estack = __StackTop;

ASSERT(ADDR(.stack) + SIZEOF(.stack) <= __StackLimit, "RAM: static data overlaps the main stack")
