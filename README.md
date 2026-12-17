# QcomBaseband

Qualcomm baseband bridge for XNU and iOS, with the SC7180 IPA v4.2 data path.

The core implementation is by **HoshinoYumeka ([@chiba233](https://github.com/chiba233))**, extracted from [Trogdor-ipadOS](https://github.com/chiba233/Trogdor-ipadOS) at `58b5bc8bfc04482014ff403078435e581e58a5b0`. The iOS 27, dual-SIM activation, AP-IMS, PLMN operator-name, and Skywalk flowswitch PDP fixes are ported from **breezeczz ([unixnu-xigua](https://github.com/breezeczz/unixnu-xigua))**. Original commits, authors, and licenses are retained. [UPSTREAM.json](UPSTREAM.json) records source paths, hashes, and local compatibility patches.

## Implementation

| Directory | Contents |
| --- | --- |
| `baseband/` | QMUX/QRTR, QMI CTL, SAHARA, AppleBaseband services, configurable IPA data-port setup and WDA readback, dual-SIM activation identity, raw-IP Skywalk PDP interfaces, PLMN `0x0044->0x0040`, AP-IMS helpers, 64-bit control-context deadlines, and eSIM Tape/UIM. |
| `ipa/` | IPA v4.2 configuration, GSI, command/RX channels, QMI startup handshake, and QMAP framing. |
| `platform/coachz/` | SC7180 DMA layout, startup/poll wiring, and the XNU firmware/service integration patch. |
| `tests/` | Host protocol, activation, AP-IMS, PLMN, control-context, and IPA/GSI register models. |

### Highlights

- **Skywalk raw-IP PDP (`pdp_ip0`..`pdp_ip3`)**: Uses modern XNU interface attachment (`init.flags = 0`, `uniqueid = "pdp_ip%u"`, `sndq_maxlen = 128`, `pre_enqueue`/`start`, batched `ifnet_dequeue_multi` TX, `bb_pdp_unplumb`, `SIOCGIFDEVMTU`/`SIOCGIFMEDIA`, `mbuf_pkthdr_setheader`), fixes the `ifnet_input()` double-free, and emits IPv6 DAD completion (`0x5561`).
- **Dual-SIM activation & data-port guards**: Supports two-phase dual-slot BSP `0xb00c` activation (`CBD_CARD_PROVISIONED = 3`, `0x4f` emitted for slot-1 or slot-2-only SIMs), `cbd_uim_read_slot()`, configurable DPM/WDA aggregation and readback verification (`CBD_WDA_READBACK`), and `cbd_board_request_allowed()` guarding DMS operating mode 4 and DPM close.
- **PLMN, AP-IMS, and 64-bit deadlines**: Includes `qcom_nas_plmn_name.h` (`0x0044->0x0040`), `qcom_nas_ims_pref.h` (`0x0073`/`0x0074`/`0x010b`/`0x1007`/`0x00a1->0x00e4`, WDS start-fail `0x0022`, UIM CSIM strip), and `qcom_control_context.h` (64-bit monotonic ms deadlines).
- **eSIM Tape/UIM**: Discovers eUICC slots, preserves capability fields, caches read-only ES10 responses across 4 entries, and maps VINYL requests to ISD-R logical-channel APDUs.

## Build and Test

From a UniXNU resolved target tree with XNU compile records:

```sh
python3 drivers/QcomBaseband/scripts/build.py --tree .
```

Add `--coachz` to include the SC7180 IPA configuration, GSI, and board adapter. A board provides modem power/firmware startup, SMEM/SMP2P, GLINK/QRTR transport, and rmtfs, and connects through [QcomBaseband.h](baseband/QcomBaseband.h).

Run all host models (compiled with `-std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined`):

```sh
python3 scripts/check.py
```

Vendor modem firmware, EFS/NV data, and Apple `.bbfw` files are external build inputs recorded in the device repository's `proprietary-files.txt`.
