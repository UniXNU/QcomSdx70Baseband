# QcomSdx70Baseband

Qualcomm Snapdragon X70 (SM8550 integrated MPSS) baseband stack and dual-SIM AP-IMS CommCenter bridge for UniXNU.

## Attribution

Extracted from **breezeczz** ([unixnu-xigua](https://github.com/breezeczz/unixnu-xigua)), which authored the original Snapdragon X70 (SM8550 / `xigua`) MPSS owner, IPA/QMAPv5 data path, dual-SIM activation, and iOS 27 AP-IMS implementation. The shared `coachz_baseband` bridge foundation builds on `QcomBaseband` by HoshinoYumeka (`@chiba233`). Original licensing (`SPDX-License-Identifier: BSD-2-Clause-Patent`) is preserved in [LICENSE](LICENSE).

## Supported Hardware

- Qualcomm Snapdragon X70 integrated MPSS on SM8550 (Kalama).
- Dual-SIM physical and eSIM configurations (0, 1, or 2 SIMs) with 1:1 logical slot mapping.
- IPA v5.5 / GSI QMAPv5 raw-IP cellular data path (`pdp_ip0`..`pdp_ip3`).

## Layout

| Directory | Contents |
| --- | --- |
| `include/` | Public umbrella header (`QcomSdx70Baseband.h`) for kernel and host integration. |
| `owner/` | SM8550 MPSS PAS cold-boot owner (`XiguaMpssBoot.cpp`), GLINK transport (`QcomGlink.{c,h}`), IMS DCM bearer (`XiguaImsDcmBearer.inc`, `XiguaImsDcmActivation.h`), UIM policy, and baseband worker (`XiguaModemBaseband.inc`). |
| `wds-bridge/` | CommCenter QMUX/ABP/PDP/NAS/WDS/WMS/UIM bridge (`wds-bridge/baseband/`), dual-SIM activation, Skywalk raw-IP PDP (`coachz_bb_pdp.cpp`), PLMN `0x0044->0x0040`, AP-IMS helpers, and 64-bit control-context lifetime checks. |
| `tests/` | Host C and C++ unit tests verifying protocol helpers, dual-SIM activation, queue bounds, AP-IMS, PLMN synthesis, and 64-bit monotonic millisecond deadlines. |

## Refactor Highlights

- **64-bit monotonic ms deadlines**: `XiguaBasebandControlContext.h` and `XiguaNasControlLifetime.h` use 64-bit monotonic millisecond timestamps (`deadline_ms == 0` for unbounded recovery sessions), eliminating 32-bit wrap and overflow rejections when recovery timer is 0.
- **16K CPU page compatibility**: MMIO register windows (`IODeviceMemory::withRange`) preserve sub-page offsets across 16K pages; remaining 4096-byte constants are strictly UFS/RMTFS storage sector sizes.

## Build and Host Tests

Compile and run the host unit tests under both C11 and C++17 with AddressSanitizer and UndefinedBehaviorSanitizer:

```sh
clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I wds-bridge/baseband -I owner tests/test_sdx70_baseband.c -o /tmp/test_sdx70_c && /tmp/test_sdx70_c

clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I wds-bridge/baseband -I owner -x c++ tests/test_sdx70_baseband.c -o /tmp/test_sdx70_cpp && /tmp/test_sdx70_cpp
```

Device builds integrate `owner/` and `wds-bridge/baseband/` into the SM8550 XNU kernel target alongside vendor MPSS firmware and NV/EFS partitions listed in the device repository's `proprietary-files.txt`.
