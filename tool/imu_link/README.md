# 外挂陀螺仪链路标准帧

改协议先改[协议说明](../../docs/ai/decisions/2026-12-21-外挂陀螺仪链路/协议说明.md)和生成器，再更新两端的编解码。生成器独立实现字节布局和 CRC，不读取 C++ 代码。

在仓库根目录运行

```bash
python3 tool/imu_link/make_golden.py          # 重新生成
python3 tool/imu_link/make_golden.py --check  # 只核对
```

[标准帧](../../test/data/imu_link/golden_v1.txt)每行依次为名称、期望、整帧十六进制字节。以 `#` 开头的行是注释。`crc`、`length` 表示帧层拒收，其余期望对应消息检查结果。保留位在接收时忽略，重新编码时清零。
