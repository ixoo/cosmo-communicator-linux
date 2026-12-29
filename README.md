# Linux 7.4 for the Planet Computers Cosmo Communicator

Mainline Linux 7.4 with what the Cosmo Communicator (MediaTek MT6771, Helio P70) needs on top. It is the kernel of the Cosmo's Arch Linux in [gemini-pda-arch](https://github.com/ixoo/gemini-pda-arch) since v2.6.0. **To
use it, install that;** [what works and what doesn't](https://github.com/ixoo/gemini-pda-arch#on-the-cosmo) is there too.

- `patches/`: one series on Linux v7.4, applied in order. Each patch names its author.
- `modules/`: drivers built outside the kernel's tree: GPS (`gnss`), built-in modem (`modem`), video decoder (`vdec`), FM radio (`fm`).
- `config`: the kernel's configuration.
- `build`: fetches Linux (or unpacks `LINUX_TAR`, an archive of commit 87b69755cfd3), applies the patches and builds. Results in `out/`: `Image.gz`, `cosmo-full.dtb`, `modules.tar`, `config`, `System.map` and
  `Module.symvers`. The source and build directories are `work/linux-7.4` and `work/obj-7.4`.

## Start options

The kernel needs `clk_ignore_unused regulator_ignore_unused` on its command line, and must not get `pd_ignore_unused`. The bootloader asks for slow memory
checks; `slab_debug=- slab_max_order=3` switches them off.

## Different Cosmos

Cosmos have an NT36672 or an SSD2092 screen, and chips of different speed grades. One image fits all: `drivers/soc/mediatek/cosmo-variants.c` reads
what the bootloader found and picks the screen and voltages that are high enough for any chip of that grade. Only a Cosmo with the NT36672 screen has run
this version. The SSD2092 screen worked with Linux 6.18 in cosmo-linux618.

## Firmware

Wi-Fi, Bluetooth, GPS, FM radio and modem need Planet's firmware from the Cosmo's own partitions. It isn't part of this.

## Where it comes from

- Most of the hardware support is from [cosmo-linux618](https://github.com/atzandrew/cosmo-linux618) by atzero, with the SSD2092 screen by Zepa Yang. Comments
  that name files in `docs/` mean files there.
- The Wi-Fi, Bluetooth and GPS drivers, the register tables of the cameras and many values are MediaTek's, from the
  [kernel sources](https://github.com/dguidipc/cosmo-android-kernel) that Planet Computers published under the GPL. MediaTek's factory test tool is left out.
- The rear camera, GPS, modem, FM radio and video decoder drivers, the move to Linux 7.4 and the rest are by Julien Etienne.

Licence: GPL-2.0-only (`LICENSE`), unless a file says otherwise. No warranty.
