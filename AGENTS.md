# RT1064 workspace instructions

## Project

- Keil project: `project/mdk/rt1064.uvprojx`
- Keil target: `nor_sdram_zf_dtcm`
- Device: `MIMXRT1064DVL6A`
- Linker scatter file: `project/mdk/scf/MIMXRT1064xxxxx_flexspi_nor.scf`
- Flash/debug initialization: `project/mdk/ini/evkmimxrt1064_flexspi_nor.ini`

## Editing

- Application code is mainly in `project/code` and `project/user/src`.
- Headers for application code are in `project/user/inc` and beside the source files in `project/code`.
- Keep vendor SDK files under `libraries` unchanged unless the task explicitly requires it.
- Do not edit generated files under `project/mdk/Objects` or `project/mdk/Listings`.

## Build

Use Keil uVision 5 or the VS Code task `Keil: Build RT1064`:

`D:\k5\UV4\UV4.exe -b project\\mdk\\rt1064.uvprojx -t nor_sdram_zf_dtcm -j0 -o project\\mdk\\keil-build.log`

Build and flash are separate operations. Use Keil's configured debug probe and flash algorithm to download only when the board is connected.
