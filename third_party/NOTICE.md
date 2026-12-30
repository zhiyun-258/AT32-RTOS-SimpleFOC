# Third-party notices

The original work in this repository is licensed under the terms described in the root `LICENSE` and `NOTICE`. The following third-party components keep their own copyright and license terms; those terms are not replaced by the project's licenses. The original copyright headers are retained in the source files.

## Artery AT32 firmware library and CMSIS

- Files: `2.Firmware/RTOS-SimpleFOC/libraries/drivers/`, `2.Firmware/RTOS-SimpleFOC/libraries/cmsis/` and generated `project/src/` files.
- Copyright: Artery Technology and the respective CMSIS contributors.
- License: the Artery BSP/firmware-library terms and the applicable CMSIS file headers. The Artery headers authorize use, copying and distribution of the BSP in conjunction with Artery microcontrollers; read the full notice in each source file before redistribution.

## FreeRTOS Kernel

- Files: `2.Firmware/RTOS-SimpleFOC/middlewares/freertos/source/`.
- Version: FreeRTOS Kernel V10.4.3.
- Copyright: Copyright (C) 2020 Amazon.com, Inc. or its affiliates. All Rights Reserved.
- License: MIT. The full permission notice is retained at the top of the FreeRTOS source files.

## SguanFOC reference library

- Files: `2.Firmware/RTOS-SimpleFOC/sugan/`.
- Source: [Sguan-ZhouQing/SguanFOC_Library](https://github.com/Sguan-ZhouQing/SguanFOC_Library).
- Copyright: Copyright (c) 2026 星必尘Sguan. Original author and copyright notices are retained in the local files.
- Status: this directory is a reference snapshot and is **not compiled** by the current Keil project. It is excluded from the project's own Apache-2.0 grant.
- Upstream licensing: the upstream repository describes the v3 series as MIT and v4 as Apache-2.0; its GitHub license metadata currently reports Apache-2.0. Check the upstream release matching a reused snapshot and keep the applicable notices.

## Vendor documentation and component names

TI DRV8313, INA240 and TPS54302, Artery AT32F426, MagnTek MT6701 and other component names are used for identification only. Their datasheets, reference designs, firmware and trademarks remain the property of their respective owners.
