# tool/board_link：板间链路标准帧

板间链路（RS485，云台发起、底盘应答）的协议 v1 在本仓只有一处编解码：帧层 `src/driver/protocol/board_link`，
消息与两端的收发 `app/board_link`。字节布局与规则在
[L2 协议说明](../../docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/L2-协议说明.md)，
防止漂移靠两份独立的实现对同一批标准帧（Decision-20261202-02）：

| 文件 | 作用 |
|---|---|
| `make_golden.py` | 只照协议说明的字节表，用逐位 CRC（不读本仓的 C++）生成标准帧 `test/data/board_link/golden_v1.txt` |

MCU 端的宿主测试 `board_link_frame`、`board_link_messages` 逐字节对照标准帧，`board_link_ends` 让两端经替身 UART 对接。

## 改协议

1. 先改协议说明与 `make_golden.py`，重新生成：

   ```bash
   tool/board_link/make_golden.py            # 写 test/data/board_link/golden_v1.txt
   tool/board_link/make_golden.py --check    # 只核对文件与脚本一致
   ```

2. 再改 `src/driver/protocol/board_link` 与 `app/board_link`，直到宿主测试通过。

版本规则：新增附加组的组号不升版本（收端忽略不认识的组）；改已有组或核心字段的布局、含义，升版本——
帧头的布局在任何版本都不变，`VERSION` 在 `app/board_link/messages.hpp`，标准帧文件名跟着版本走。
