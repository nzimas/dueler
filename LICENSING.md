# Dueler licensing

The Dueler **firmware** is free software under the GNU General Public License, version 3 only (`GPL-3.0-only`,
full text in `LICENSE`). If you distribute it, or firmware built from it, give your recipients its complete
corresponding source under the same licence.

| Part | Licence |
| --- | --- |
| Dueler, `firmware/drone_synth.{c,h}` and `firmware/drone_audio.{c,h}` | GPL-3.0-only (`LICENSE`) |
| `platform/open-smc-mixer.patch`, the changes to the platform | MIT (`LICENSES/MIT.txt`), as the platform |
| `build-dueler.sh`, `tools/`, the website in `docs/` and `site/`, the installer scripts, the logo in `assets/` | MIT (`LICENSES/MIT.txt`) |
| `docs/js/smcpad.js` | MIT, from open-smc-pad |
| `docs/firmware/install.bin`, `docs/firmware/boot_area.bin` | MIT: open-smc-mixer's installer and bootloader (`fw/boot`), built for the SMC-Mixer |
| `docs/firmware/dueler.bin` | GPL-3.0-only: Dueler built on open-smc-mixer, linked with the JieLi SDK's libraries under their own terms |
| [open-smc-mixer](https://github.com/blen2r/open-smc-mixer) | MIT (Federico Paglioni and the open-smc-pad contributors); SDK-derived parts Apache-2.0; TinyUSB MIT |
| JieLi SDK libraries linked into the firmware image by the platform build: the AC63 SDK (Apache-2.0) and, for Bluetooth audio, the AC696N SDK V1.7.0's Bluetooth stack, as open-smc-mixer uses them | the SDKs' own terms; no SDK or toolchain file is in this repository |

The plate reverb follows the design of the one in Mutable Instruments Clouds and Rings (Emilie Gillet, MIT).
The phase- and ring-modulation paths were informed by Mutable Instruments Warps (MIT), and the use of post-fader
level for loop gain by Lilliput (Nuno Zimas, GPL-3.0). Nothing of M-VAVE's firmware is in this repository or in the images it
publishes: the installer reads what it needs from the Mixer itself.

M-VAVE and SMC-Mixer are trademarks of their owners, used here only to say which device Dueler runs on.
