# 烧录

| 板 | 工具 | 命令 |
|---|---|---|
| DM-MC02（STM32H723） | OpenOCD 0.12，配置在 `openocd/` | `cmake --build --preset arm-debug --target flash` |
| DM-MC01（STM32C593） | pyOCD + ST 的器件包 | 见下 |

## DM-MC01

调试器仍是 DAPLink，换的只是电脑端软件：OpenOCD 0.12.0 没有 STM32C5 的烧录算法（只读内存可以，见 `tool/debug/dm_mc01_probe.py`）。厂商例程用 pyOCD 0.45.1，器件包是例程 `tools/packs/` 里的 `STMicroelectronics.stm32c5xx_dfp.2.1.0.pack`。参数取自厂商例程的 `pyocd.yaml`，器件名按本板的芯片改成 `stm32c593ret6`。2026-12-08 用 Vllink Basic2 实测：186 KB 约 4 s，读回逐字节一致。

```sh
python3 -m venv ~/.venvs/pyocd && ~/.venvs/pyocd/bin/pip install pyocd==0.45.1
~/.venvs/pyocd/bin/pyocd load --pack <器件包>.pack -t stm32c593ret6 -f 1M -M halt -e sector \
    build/arm-m33-debug/firmware_bringup_dm_mc01.hex
```

接了几个调试器时加 `-u <序列号>`。调试器会换着插，烧录前先认芯片：

```sh
~/.venvs/pyocd/bin/pyocd cmd --pack <器件包>.pack -t stm32c593ret6 -M attach -c "rw 0xE000ED00"   # 410fd214 是 C593
```
