# 烧录

| 板 | 工具 | 命令 |
|---|---|---|
| DM-MC02（STM32H723） | OpenOCD 0.12，配置在 `openocd/` | `cmake --build --preset arm-debug --target flash` |
| DM-MC01（STM32C593） | pyOCD + ST 的器件包 | 见下 |

## DM-MC01

OpenOCD 0.12.0 没有 STM32C5 的配置。厂商例程用 pyOCD 0.45.1，器件包是例程 `tools/packs/` 里的 `STMicroelectronics.stm32c5xx_dfp.2.1.0.pack`。参数取自厂商例程的 `pyocd.yaml`，器件名按本板的芯片改成 `stm32c593ret6`；2026-12-08 写下时还没有上板试过。

```sh
python3 -m venv ~/.venvs/pyocd && ~/.venvs/pyocd/bin/pip install pyocd==0.45.1
~/.venvs/pyocd/bin/pyocd load --pack <器件包>.pack -t stm32c593ret6 -f 1M -M halt \
    build/arm-m33-debug/firmware_bringup_dm_mc01.hex
```

接了几个调试器时加 `-u <序列号>`，免得烧错板。
